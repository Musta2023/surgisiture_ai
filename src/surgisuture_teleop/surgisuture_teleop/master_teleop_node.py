#!/usr/bin/env python3
"""Optimized 100 Hz ROS 2 Jazzy Physical Master -> Virtual Gazebo Slave Teleoperation Node.

Architecture:
  - Non-blocking serial reader thread draining OS RX buffers (latest-valid-command, zero backlog).
  - Supports compact V2 CRC-8 telemetry frames from ESP32-WROOM:
      T,<seq>,<esp_us>,<a1>..<a6>,<cal_valid>,<flags_hex>*<CRC8>
      R,<seq>,<esp_us>,<adc0>..<adc5>,<mv0>..<mv5>,<raw0>..<raw5>,<scan_us>*<CRC8>
    plus backward-compatible V1 frames (`M,d1..d6*XX` XOR checksum).
  - Exact single-conversion joint mapping (Section 7):
      q_target[i] = clamp(q_home_sim[i] + dir[i] * scale[i] * (delta_deg[src] * pi / 180.0),
                          min_positions[i], max_positions[i])
  - Safe teleoperation state machine (Section 12):
      DISARMED | CALIBRATION | TELEOPERATION | PAUSED | SIMULATION_ERROR
  - Direct low-latency ForwardCommandController streaming (`/forward_position_controller/commands`)
    with optional JointTrajectoryController support and bounded KEEP_LAST(1) QoS.
  - Full Synchronization Telemetry (`/master_teleop/sync_telemetry`, Section 13) strictly
    separating wall-clock time, ROS time, Gazebo simulation `/clock` time, and ESP32 local micros().

Topics Published:
  - /forward_position_controller/commands         (std_msgs/Float64MultiArray, QoS depth=1)
  - /joint_trajectory_controller/joint_trajectory (trajectory_msgs/JointTrajectory, QoS depth=1)
  - /master/joint_states                          (sensor_msgs/JointState, QoS depth=1)
  - /master_teleop/sync_telemetry                 (std_msgs/String JSON, Section 13 full telemetry)
  - /master_teleop/diagnostics                    (std_msgs/String JSON, 2 Hz status summary)

Topics Subscribed:
  - /joint_states                                 (sensor_msgs/JointState, Gazebo Slave feedback)
  - /clock                                        (rosgraph_msgs/Clock, Gazebo sim time & RTF)

Services Provided:
  - /calibrate_master_zero                        (std_srvs/Trigger -> sends 'C' to ESP32)
  - /teleop/arm                                   (std_srvs/Trigger -> validates & enters TELEOPERATION)
  - /teleop/disarm                                (std_srvs/Trigger -> enters DISARMED)
  - /teleop/pause                                 (std_srvs/Trigger -> holds pose & enters PAUSED)
  - /teleop/resume                                (std_srvs/Trigger -> resumes with smooth ramp)
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
from enum import Enum
import glob
import json
import math
import os
import threading
import time
from typing import Deque, Dict, List, Optional, Tuple

from builtin_interfaces.msg import Duration
from rcl_interfaces.msg import SetParametersResult
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
import serial
from std_msgs.msg import Float64MultiArray, String
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


# Exact kinematic order matching surgisuture_arm_macro.xacro & surgisuture_controllers.yaml
DEFAULT_JOINT_NAMES: List[str] = [
    'joint_1', 'joint_2', 'joint_3', 'joint_4', 'joint_5', 'joint_6'
]
# Exact URDF limits from surgisuture_arm_macro.xacro
DEFAULT_MIN_LIMITS_RAD: List[float] = [
    -1.570796, -1.570796, -1.570796, -1.570796, -1.570796, -1.570796
]
DEFAULT_MAX_LIMITS_RAD: List[float] = [
    1.570796, 1.570796, 2.094395, 1.570796, 1.570796, 1.570796
]
# Gazebo HOME joint positions (rad): [0,0,-pi/2,0,0,0] = straight-up vertical perpendicular to ground
DEFAULT_ZERO_OFFSETS_RAD: List[float] = [
    0.0, 0.0, -1.570796, 0.0, 0.0, 0.0
]


class TeleopMode(str, Enum):
    DISARMED = 'DISARMED'
    CALIBRATION = 'CALIBRATION'
    TELEOPERATION = 'TELEOPERATION'
    PAUSED = 'PAUSED'
    SIMULATION_ERROR = 'SIMULATION_ERROR'


@dataclass
class MasterTelemetryFrame:
    protocol: str           # 'v2' or 'v1'
    seq: int
    esp_us: int
    filtered_deg: List[float]
    cal_valid: bool
    flags: int
    rx_mono_ns: int
    rx_wall_ns: int


@dataclass
class MasterRawFrame:
    seq: int
    esp_us: int
    raw_adc: List[int]
    mv: List[int]
    raw_deg: List[float]
    adc_scan_us: int
    rx_mono_ns: int


def compute_xor_checksum(payload: str) -> int:
    """Compute legacy V1 NMEA-style XOR checksum byte over ASCII payload."""
    cs = 0
    for byte in payload.encode('ascii', errors='ignore'):
        cs ^= byte
    return cs


def compute_crc8(payload: str) -> int:
    """Compute SMBus / ITU-T CRC-8 (polynomial 0x07, init 0x00) over ASCII payload."""
    crc = 0x00
    for byte in payload.encode('ascii', errors='ignore'):
        crc ^= byte
        for _ in range(8):
            if crc & 0x80:
                crc = ((crc << 1) ^ 0x07) & 0xFF
            else:
                crc = (crc << 1) & 0xFF
    return crc


def _verify_hex_tag(line: str, fn) -> Tuple[Optional[str], Optional[str]]:
    if '*' not in line:
        return None, 'missing_checksum'
    payload, tag = line.split('*', 1)
    tag = tag.strip()
    if len(tag) != 2:
        return None, 'bad_checksum'
    try:
        expected = int(tag, 16)
    except ValueError:
        return None, 'bad_checksum'
    if fn(payload) != expected:
        return None, 'bad_checksum'
    return payload, None


def parse_v2_control_packet(
    raw_line: str, rx_mono_ns: int = 0, rx_wall_ns: int = 0
) -> Tuple[Optional[MasterTelemetryFrame], Optional[str]]:
    """Parse V2 real-time control packet: T,<seq>,<esp_us>,<a1>..<a6>,<cal>,<flags>*<CRC8>."""
    line = raw_line.strip()
    if not line.startswith('T,'):
        return None, 'non_telemetry'
    payload, err = _verify_hex_tag(line, compute_crc8)
    if err is not None or payload is None:
        return None, 'bad_checksum'

    fields = payload.split(',')
    if len(fields) != 11 or fields[0] != 'T':
        return None, 'malformed'
    try:
        seq = int(fields[1])
        esp_us = int(fields[2])
        angles = [float(v) for v in fields[3:9]]
        cal_valid = int(fields[9]) != 0
        flags = int(fields[10], 16)
    except ValueError:
        return None, 'malformed'

    if not all(math.isfinite(v) for v in angles):
        return None, 'malformed'

    return MasterTelemetryFrame(
        protocol='v2',
        seq=seq,
        esp_us=esp_us,
        filtered_deg=angles,
        cal_valid=cal_valid,
        flags=flags,
        rx_mono_ns=rx_mono_ns,
        rx_wall_ns=rx_wall_ns,
    ), None


def parse_v2_raw_packet(
    raw_line: str, rx_mono_ns: int = 0
) -> Tuple[Optional[MasterRawFrame], Optional[str]]:
    """Parse V2 auxiliary raw telemetry packet: R,<seq>,<esp_us>,6*adc,6*mv,6*raw_deg,<scan_us>*<CRC8>."""
    line = raw_line.strip()
    if not line.startswith('R,'):
        return None, 'non_telemetry'
    payload, err = _verify_hex_tag(line, compute_crc8)
    if err is not None or payload is None:
        return None, 'bad_checksum'

    fields = payload.split(',')
    if len(fields) != 22 or fields[0] != 'R':
        return None, 'malformed'
    try:
        seq = int(fields[1])
        esp_us = int(fields[2])
        raw_adc = [int(v) for v in fields[3:9]]
        mv = [int(v) for v in fields[9:15]]
        raw_deg = [float(v) for v in fields[15:21]]
        scan_us = int(fields[21])
    except ValueError:
        return None, 'malformed'

    if not all(math.isfinite(v) for v in raw_deg):
        return None, 'malformed'

    return MasterRawFrame(
        seq=seq,
        esp_us=esp_us,
        raw_adc=raw_adc,
        mv=mv,
        raw_deg=raw_deg,
        adc_scan_us=scan_us,
        rx_mono_ns=rx_mono_ns,
    ), None


def parse_master_packet(
    raw_line: str, require_checksum: bool = False
) -> Tuple[Optional[List[float]], Optional[str]]:
    """Backward-compatible parser accepting V2 (`T,...*CRC8`) and V1 (`M,d1..d6[*XX]`)."""
    line = raw_line.strip()
    if not line:
        return None, 'non_telemetry'
    if line.startswith('T,'):
        frame, err = parse_v2_control_packet(line)
        return (frame.filtered_deg, None) if frame is not None else (None, err)
    if not line.startswith('M,'):
        return None, 'non_telemetry'

    payload = line
    if '*' in line:
        payload_v, err = _verify_hex_tag(line, compute_xor_checksum)
        if err is not None or payload_v is None:
            return None, 'bad_checksum'
        payload = payload_v
    elif require_checksum:
        return None, 'bad_checksum'

    fields = payload.split(',')
    if len(fields) != 7 or fields[0] != 'M':
        return None, 'malformed'
    try:
        angles_deg = [float(v) for v in fields[1:7]]
    except ValueError:
        return None, 'malformed'
    if not all(math.isfinite(v) for v in angles_deg):
        return None, 'malformed'
    return angles_deg, None


def map_master_deg_to_slave_rad(
    angles_deg: List[float],
    directions: List[float],
    min_limits_rad: List[float],
    max_limits_rad: List[float],
    single_joint_test_index: int = -1,
    zero_offsets_rad: Optional[List[float]] = None,
    scales: Optional[List[float]] = None,
    channel_map: Optional[List[int]] = None,
) -> Tuple[List[float], List[bool]]:
    """Convert Master degree deltas to URDF-clamped Slave radians + per-joint clamp flags.

    Exact Section 7 equation (single deg->rad conversion, zero double HOME subtraction):
      q_raw[i]   = q_home_sim[i] + directions[i] * scales[i] * (angles_deg[src] * pi / 180.0)
      q_slave[i] = clamp(q_raw[i], min_limits_rad[i], max_limits_rad[i])
    """
    offsets = [0.0] * 6 if zero_offsets_rad is None else zero_offsets_rad
    scl = [1.0] * 6 if scales is None else scales
    cmap = [0, 1, 2, 3, 4, 5] if channel_map is None else channel_map

    out: List[float] = []
    clamped: List[bool] = []
    deg2rad = math.pi / 180.0
    for i in range(6):
        if 0 <= single_joint_test_index < 6 and i != single_joint_test_index:
            raw_val = offsets[i]
        else:
            src_idx = cmap[i]
            raw_val = offsets[i] + (directions[i] * scl[i] * (angles_deg[src_idx] * deg2rad))
        val = max(min_limits_rad[i], min(max_limits_rad[i], raw_val))
        out.append(val)
        clamped.append(abs(val - raw_val) > 1e-6)
    return out, clamped


class MasterTeleopNode(Node):
    """Optimized 100 Hz ESP32 Master -> Gazebo Slave teleoperation node with safe modes & telemetry."""

    def __init__(self, **kwargs) -> None:
        super().__init__('master_teleop_node', **kwargs)

        # --- Serial & Timing Parameters ---
        self.declare_parameter('serial_port', '/dev/ttyUSB0')
        self.declare_parameter('baud_rate', 115200)
        self.declare_parameter('publish_rate_hz', 100.0)
        self.declare_parameter('telemetry_rate_hz', 50.0)
        self.declare_parameter('require_checksum', True)
        self.declare_parameter('serial_timeout_sec', 0.02)
        self.declare_parameter('reconnect_interval_sec', 1.0)
        self.declare_parameter('stale_packet_timeout_sec', 0.25)
        self.declare_parameter('slave_feedback_timeout_sec', 1.0)

        # --- Joint Mapping Parameters (Section 7) ---
        self.declare_parameter('joint_names', DEFAULT_JOINT_NAMES)
        self.declare_parameter('channel_map', [0, 1, 2, 3, 4, 5])
        for idx in range(1, 7):
            self.declare_parameter(f'dir_j{idx}', 1.0)
            self.declare_parameter(f'scale_j{idx}', 1.0)
        self.declare_parameter('zero_offsets_rad', DEFAULT_ZERO_OFFSETS_RAD)
        self.declare_parameter('min_positions', DEFAULT_MIN_LIMITS_RAD)
        self.declare_parameter('max_positions', DEFAULT_MAX_LIMITS_RAD)

        # --- Gazebo Controller Interface Parameters (Section 10) ---
        self.declare_parameter('controller_type', 'forward_position')
        self.declare_parameter('forward_position_topic', '/forward_position_controller/commands')
        self.declare_parameter('joint_trajectory_topic', '/joint_trajectory_controller/joint_trajectory')
        self.declare_parameter('master_joint_states_topic', '/master/joint_states')
        self.declare_parameter('slave_joint_states_topic', '/joint_states')
        self.declare_parameter('trajectory_lead_time_sec', 0.04)
        self.declare_parameter('cmd_smoothing_alpha', 1.0)  # 1.0 = no double low-pass filtering
        self.declare_parameter('cmd_deadband_rad', 0.0)

        # --- Safe Teleoperation Mode Parameters (Section 12) ---
        self.declare_parameter('require_operator_arm', True)
        self.declare_parameter('require_calibration', True)
        self.declare_parameter('arm_max_master_offset_deg', 90.0)
        self.declare_parameter('startup_ramp_sec', 1.5)
        self.declare_parameter('max_joint_vel_rad_s', 2.2)
        self.declare_parameter('single_joint_test_index', -1)

        # Read parameters
        self._serial_port_cfg: str = str(self.get_parameter('serial_port').value)
        self._baud_rate: int = int(self.get_parameter('baud_rate').value)
        self._rate_hz: float = max(5.0, float(self.get_parameter('publish_rate_hz').value))
        self._dt: float = 1.0 / self._rate_hz
        self._telem_hz: float = max(1.0, min(self._rate_hz, float(self.get_parameter('telemetry_rate_hz').value)))
        self._telem_div: int = max(1, int(round(self._rate_hz / self._telem_hz)))
        self._require_checksum: bool = bool(self.get_parameter('require_checksum').value)
        self._serial_timeout: float = float(self.get_parameter('serial_timeout_sec').value)
        self._reconnect_interval: float = float(self.get_parameter('reconnect_interval_sec').value)
        self._stale_timeout: float = float(self.get_parameter('stale_packet_timeout_sec').value)
        self._slave_fb_timeout: float = float(self.get_parameter('slave_feedback_timeout_sec').value)

        self._joint_names: List[str] = [str(n) for n in self.get_parameter('joint_names').value]
        self._channel_map: List[int] = [int(i) for i in self.get_parameter('channel_map').value]
        self._directions: List[float] = self._read_vec6_from_scalar_params('dir_j', sign_only=True)
        self._scales: List[float] = self._read_vec6_from_scalar_params('scale_j', sign_only=False)
        self._zero_offsets: List[float] = [float(v) for v in self.get_parameter('zero_offsets_rad').value]
        self._min_limits: List[float] = [float(v) for v in self.get_parameter('min_positions').value]
        self._max_limits: List[float] = [float(v) for v in self.get_parameter('max_positions').value]

        for name, arr in (
            ('joint_names', self._joint_names),
            ('channel_map', self._channel_map),
            ('zero_offsets_rad', self._zero_offsets),
            ('min_positions', self._min_limits),
            ('max_positions', self._max_limits),
        ):
            if len(arr) != 6:
                raise ValueError(f'{name} must have length 6 (got {len(arr)})')
        if sorted(self._channel_map) != [0, 1, 2, 3, 4, 5]:
            raise ValueError(f'channel_map must permute [0..5] (got {self._channel_map})')

        self._controller_type: str = str(self.get_parameter('controller_type').value).strip().lower()
        self._traj_lead_s: float = max(0.02, float(self.get_parameter('trajectory_lead_time_sec').value))
        self._cmd_alpha: float = max(0.05, min(1.0, float(self.get_parameter('cmd_smoothing_alpha').value)))
        self._cmd_deadband_rad: float = max(0.0, float(self.get_parameter('cmd_deadband_rad').value))

        self._require_operator_arm: bool = bool(self.get_parameter('require_operator_arm').value)
        self._require_calibration: bool = bool(self.get_parameter('require_calibration').value)
        self._arm_max_offset_deg: float = float(self.get_parameter('arm_max_master_offset_deg').value)
        self._startup_ramp_sec: float = max(0.0, float(self.get_parameter('startup_ramp_sec').value))
        self._max_joint_vel: float = max(0.1, float(self.get_parameter('max_joint_vel_rad_s').value))
        self._single_joint_idx: int = int(self.get_parameter('single_joint_test_index').value)

        self.add_on_set_parameters_callback(self._on_param_update)

        # --- Bounded Real-Time QoS Profiles (Section 9: zero stale command queue buildup) ---
        rt_cmd_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        sensor_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )

        traj_topic = str(self.get_parameter('joint_trajectory_topic').value)
        fwd_topic = str(self.get_parameter('forward_position_topic').value)
        master_js_topic = str(self.get_parameter('master_joint_states_topic').value)
        slave_js_topic = str(self.get_parameter('slave_joint_states_topic').value)

        self._fwd_pub = self.create_publisher(Float64MultiArray, fwd_topic, rt_cmd_qos)
        self._traj_pub = self.create_publisher(JointTrajectory, traj_topic, rt_cmd_qos)
        self._master_js_pub = self.create_publisher(JointState, master_js_topic, rt_cmd_qos)
        self._sync_telem_pub = self.create_publisher(String, '/master_teleop/sync_telemetry', 10)
        self._diag_pub = self.create_publisher(String, '/master_teleop/diagnostics', 5)

        # --- Subscribers (Actual Gazebo Slave Feedback; sim time & RTF derived from header.stamp) ---
        self._slave_q: Optional[List[float]] = None
        self._slave_vel: List[float] = [0.0] * 6
        self._slave_rx_mono: float = 0.0
        self._gz_sim_time_ns: Optional[int] = None
        self._clock_window: Deque[Tuple[float, float]] = deque(maxlen=100)
        self._gazebo_rtf: float = 0.0
        self.create_subscription(JointState, slave_js_topic, self._on_slave_joint_states, rt_cmd_qos)

        # --- Safe Mode Services (Section 12) ---
        self._mode: TeleopMode = (
            TeleopMode.DISARMED if self._require_operator_arm else TeleopMode.TELEOPERATION
        )
        self._mode_reason: str = 'Initial safe state'
        self._cal_ack_event = threading.Event()
        self._cal_ack_line: str = ''

        self.create_service(Trigger, '/calibrate_master_zero', self._srv_calibrate_zero)
        self.create_service(Trigger, '/teleop/arm', self._srv_arm)
        self.create_service(Trigger, '/teleop/disarm', self._srv_disarm)
        self.create_service(Trigger, '/teleop/pause', self._srv_pause)
        self.create_service(Trigger, '/teleop/resume', self._srv_resume)

        # --- Thread-Safe Serial State ---
        self._lock = threading.Lock()
        self._ser: Optional[serial.Serial] = None
        self._connected_port: str = ''
        self._latest_frame: Optional[MasterTelemetryFrame] = None
        self._latest_raw: Optional[MasterRawFrame] = None
        self._rx_valid_count: int = 0
        self._rx_raw_count: int = 0
        self._rx_bad_cs_count: int = 0
        self._rx_malformed_count: int = 0
        self._last_seq: int = -1
        self._seq_drops: int = 0

        # --- Control & Ramp State ---
        self._ramp_active: bool = self._startup_ramp_sec > 0.0
        self._ramp_started_at: Optional[float] = None
        self._ramp_start_q: List[float] = list(self._zero_offsets)
        self._last_cmd_q: Optional[List[float]] = None
        self._last_fwd_cmd_q: Optional[List[float]] = None
        self._last_published_traj_q: Optional[List[float]] = None
        self._filtered_target_q: Optional[List[float]] = None
        self._last_master_rad: Optional[List[float]] = None
        self._last_clamped: List[bool] = [False] * 6
        self._tick_times: Deque[float] = deque(maxlen=200)
        self._telem_counter: int = 0
        self._diag_counter: int = 0

        # --- Background Non-Blocking Serial Reader Thread ---
        self._stop_event = threading.Event()
        self._serial_thread = threading.Thread(
            target=self._serial_reader_loop, name='esp32_serial_reader', daemon=True
        )
        self._serial_thread.start()

        # --- Wall-Clock Real-Time Control Timer (50-100 Hz) ---
        self._timer = self.create_timer(self._dt, self._on_control_timer)

        self.get_logger().info(
            f'MasterTeleopNode ready @ {self._rate_hz:.1f} Hz | mode={self._mode.value} '
            f'| ctrl={self._controller_type} | port={self._serial_port_cfg} '
            f'| q_home_sim={[round(v, 3) for v in self._zero_offsets]}'
        )

    # ------------------------------------------------------------------
    # Helpers & Live Parameter Tuning
    # ------------------------------------------------------------------
    def _read_vec6_from_scalar_params(self, prefix: str, sign_only: bool) -> List[float]:
        out: List[float] = []
        for idx in range(1, 7):
            val = float(self.get_parameter(f'{prefix}{idx}').value)
            out.append((-1.0 if val < 0.0 else 1.0) if sign_only else val)
        return out

    def _set_mode(self, new_mode: TeleopMode, reason: str) -> None:
        if new_mode != self._mode:
            self.get_logger().info(f'Teleop mode: {self._mode.value} -> {new_mode.value} ({reason})')
        self._mode = new_mode
        self._mode_reason = reason

    def _on_param_update(self, params) -> SetParametersResult:
        for p in params:
            if p.name.startswith('dir_j') and len(p.name) == 6 and p.name[5].isdigit():
                idx = int(p.name[5]) - 1
                if 0 <= idx < 6:
                    self._directions[idx] = -1.0 if float(p.value) < 0.0 else 1.0
                    self._arm_startup_ramp(f'{p.name} updated')
            elif p.name.startswith('scale_j') and len(p.name) == 8 and p.name[7].isdigit():
                idx = int(p.name[7]) - 1
                if 0 <= idx < 6:
                    self._scales[idx] = max(0.05, float(p.value))
                    self._arm_startup_ramp(f'{p.name} updated')
            elif p.name == 'zero_offsets_rad':
                vals = [float(v) for v in p.value]
                if len(vals) != 6:
                    return SetParametersResult(successful=False, reason='zero_offsets_rad must have length 6')
                self._zero_offsets = vals
                self._arm_startup_ramp('zero_offsets_rad updated')
            elif p.name == 'channel_map':
                vals = [int(v) for v in p.value]
                if sorted(vals) != [0, 1, 2, 3, 4, 5]:
                    return SetParametersResult(successful=False, reason='channel_map must permute 0..5')
                self._channel_map = vals
                self._arm_startup_ramp('channel_map updated')
            elif p.name == 'single_joint_test_index':
                self._single_joint_idx = int(p.value)
                self._arm_startup_ramp('single_joint_test_index updated')
            elif p.name == 'controller_type':
                self._controller_type = str(p.value).strip().lower()
            elif p.name == 'cmd_smoothing_alpha':
                self._cmd_alpha = max(0.05, min(1.0, float(p.value)))
            elif p.name == 'max_joint_vel_rad_s':
                self._max_joint_vel = max(0.1, float(p.value))
            elif p.name == 'require_calibration':
                self._require_calibration = bool(p.value)
        return SetParametersResult(successful=True)

    # ------------------------------------------------------------------
    # Serial Reader Thread (Latest-Valid-Command + Corrupt-Frame Recovery)
    # ------------------------------------------------------------------
    def _resolve_serial_port(self) -> Optional[str]:
        cfg = self._serial_port_cfg.strip()
        if cfg.lower() != 'auto':
            return cfg if os.path.exists(cfg) else None
        candidates = sorted(glob.glob('/dev/ttyUSB*') + glob.glob('/dev/ttyACM*'))
        return candidates[0] if candidates else None

    def _close_serial_locked(self) -> None:
        if self._ser is not None:
            try:
                self._ser.close()
            except Exception:
                pass
            self._ser = None
            self._connected_port = ''

    def _process_serial_line(self, line: str, rx_mono_ns: int, rx_wall_ns: int) -> None:
        if not line:
            return
        if line.startswith('ACK,CAL_OK') or line.startswith('ERR,CAL_'):
            self._cal_ack_line = line
            self._cal_ack_event.set()
            self.get_logger().info(f'ESP32 calibration response: {line}')
            return
        if line.startswith('INFO,') or line.startswith('ACK,') or line.startswith('ERR,'):
            self.get_logger().info(f'ESP32: {line}')
            return

        if line.startswith('T,'):
            frame, err = parse_v2_control_packet(line, rx_mono_ns=rx_mono_ns, rx_wall_ns=rx_wall_ns)
            if frame is not None:
                with self._lock:
                    if self._last_seq >= 0 and frame.seq > self._last_seq + 1:
                        self._seq_drops += (frame.seq - self._last_seq - 1)
                    self._last_seq = frame.seq
                    self._latest_frame = frame
                    self._rx_valid_count += 1
            elif err == 'bad_checksum':
                with self._lock:
                    self._rx_bad_cs_count += 1
            elif err == 'malformed':
                with self._lock:
                    self._rx_malformed_count += 1
            return

        if line.startswith('R,'):
            raw_frame, err = parse_v2_raw_packet(line, rx_mono_ns=rx_mono_ns)
            if raw_frame is not None:
                with self._lock:
                    self._latest_raw = raw_frame
                    self._rx_raw_count += 1
            elif err == 'bad_checksum':
                with self._lock:
                    self._rx_bad_cs_count += 1
            return

        # Backward-compatible V1 fallback (M,d1..d6*XX)
        if line.startswith('M,'):
            deg, err = parse_master_packet(line, require_checksum=self._require_checksum)
            if deg is not None:
                with self._lock:
                    self._rx_valid_count += 1
                    self._latest_frame = MasterTelemetryFrame(
                        protocol='v1',
                        seq=self._rx_valid_count,
                        esp_us=0,
                        filtered_deg=deg,
                        cal_valid=True,
                        flags=0x01,
                        rx_mono_ns=rx_mono_ns,
                        rx_wall_ns=rx_wall_ns,
                    )
            elif err == 'bad_checksum':
                with self._lock:
                    self._rx_bad_cs_count += 1
            elif err == 'malformed':
                with self._lock:
                    self._rx_malformed_count += 1

    def _serial_reader_loop(self) -> None:
        last_warn_t = 0.0
        rx_buf = bytearray()
        while not self._stop_event.is_set():
            with self._lock:
                ser = self._ser
            if ser is None or not ser.is_open:
                port = self._resolve_serial_port()
                if port is None:
                    now = time.monotonic()
                    if now - last_warn_t > 5.0:
                        self.get_logger().warn(f'Waiting for ESP32 serial device ({self._serial_port_cfg})...')
                        last_warn_t = now
                    self._stop_event.wait(self._reconnect_interval)
                    continue
                try:
                    new_ser = serial.Serial(
                        port=port,
                        baudrate=self._baud_rate,
                        timeout=self._serial_timeout,
                        write_timeout=0.2,
                    )
                    new_ser.reset_input_buffer()
                    rx_buf.clear()
                    with self._lock:
                        self._ser = new_ser
                        self._connected_port = port
                        self._last_seq = -1
                    self._arm_startup_ramp(f'serial connected ({port})')
                    self.get_logger().info(f'Connected to ESP32 Master on {port} @ {self._baud_rate} baud')
                except Exception as exc:
                    now = time.monotonic()
                    if now - last_warn_t > 5.0:
                        self.get_logger().warn(f'Cannot open {port}: {exc}')
                        last_warn_t = now
                    self._stop_event.wait(self._reconnect_interval)
                    continue

            try:
                with self._lock:
                    active_ser = self._ser
                if active_ser is None:
                    continue

                # Drain all immediately available bytes in one read so we never accumulate backlog
                waiting = active_ser.in_waiting
                chunk = active_ser.read(waiting if waiting > 0 else 1)
                if not chunk:
                    continue
                rx_mono_ns = time.monotonic_ns()
                rx_wall_ns = time.time_ns()
                rx_buf.extend(chunk)
                # Guard against corrupted stream without newlines
                if len(rx_buf) > 4096:
                    del rx_buf[:-512]

                while True:
                    nl = rx_buf.find(b'\n')
                    if nl < 0:
                        break
                    raw_line = bytes(rx_buf[:nl])
                    del rx_buf[:nl + 1]
                    line = raw_line.decode('ascii', errors='ignore').strip()
                    self._process_serial_line(line, rx_mono_ns, rx_wall_ns)

            except (serial.SerialException, OSError) as exc:
                self.get_logger().warn(f'ESP32 serial connection lost ({exc}); reconnecting...')
                with self._lock:
                    self._close_serial_locked()
                rx_buf.clear()
                self._stop_event.wait(self._reconnect_interval)
            except Exception as exc:
                self.get_logger().error(f'Unexpected serial reader error: {exc}')
                self._stop_event.wait(0.1)

    # ------------------------------------------------------------------
    # ROS 2 Feedback Callbacks & Safe Mode Services (Section 12)
    # ------------------------------------------------------------------
    def _on_slave_joint_states(self, msg: JointState) -> None:
        name_to_pos: Dict[str, float] = dict(zip(msg.name, msg.position))
        name_to_vel: Dict[str, float] = dict(zip(msg.name, msg.velocity)) if msg.velocity else {}
        if all(j in name_to_pos for j in self._joint_names):
            self._slave_q = [float(name_to_pos[j]) for j in self._joint_names]
            self._slave_vel = [float(name_to_vel.get(j, 0.0)) for j in self._joint_names]
            now_m = time.monotonic()
            self._slave_rx_mono = now_m
            # Extract Gazebo sim time & RTF from /joint_states header.stamp (50-100 Hz)
            # instead of subscribing to 1 kHz /clock which costs ~85% Python CPU!
            sim_ns = int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec)
            if sim_ns > 0:
                self._gz_sim_time_ns = sim_ns
                self._clock_window.append((now_m, sim_ns * 1e-9))
                if len(self._clock_window) >= 10:
                    dt_wall = self._clock_window[-1][0] - self._clock_window[0][0]
                    dt_sim = self._clock_window[-1][1] - self._clock_window[0][1]
                    if dt_wall > 0.05 and dt_sim >= 0.0:
                        self._gazebo_rtf = dt_sim / dt_wall

    def _arm_startup_ramp(self, reason: str) -> None:
        self._ramp_active = self._startup_ramp_sec > 0.0
        self._ramp_started_at = None
        self._filtered_target_q = None
        self._last_fwd_cmd_q = None
        self._last_published_traj_q = None
        if self._slave_q is not None:
            self._ramp_start_q = list(self._slave_q)
        elif self._last_cmd_q is not None:
            self._ramp_start_q = list(self._last_cmd_q)
        else:
            self._ramp_start_q = list(self._zero_offsets)
        self.get_logger().info(f'Armed smooth {self._startup_ramp_sec:.2f}s ramp ({reason})')

    def _srv_calibrate_zero(
        self, _request: Trigger.Request, response: Trigger.Response
    ) -> Trigger.Response:
        with self._lock:
            ser = self._ser
        if ser is None or not ser.is_open:
            response.success = False
            response.message = f'ESP32 not connected on {self._serial_port_cfg}'
            return response

        prev_mode = self._mode
        self._set_mode(TeleopMode.CALIBRATION, 'operator requested HOME calibration')
        self._cal_ack_event.clear()
        self._cal_ack_line = ''
        try:
            ser.write(b'C\n')
            ser.flush()
        except Exception as exc:
            self._set_mode(TeleopMode.SIMULATION_ERROR, f'serial write error: {exc}')
            response.success = False
            response.message = f'Failed to send C to ESP32: {exc}'
            return response

        if self._cal_ack_event.wait(timeout=2.5):
            if self._cal_ack_line.startswith('ACK,CAL_OK'):
                self._arm_startup_ramp('post-HOME calibration')
                next_mode = TeleopMode.PAUSED if prev_mode == TeleopMode.TELEOPERATION else TeleopMode.DISARMED
                self._set_mode(next_mode, 'HOME calibration succeeded (safe hold until armed/resumed)')
                response.success = True
                response.message = f'HOME calibrated and saved to NVS ({self._cal_ack_line})'
            else:
                self._set_mode(TeleopMode.DISARMED, f'calibration rejected: {self._cal_ack_line}')
                response.success = False
                response.message = f'Calibration rejected — hold Master stationary ({self._cal_ack_line})'
        else:
            self._set_mode(TeleopMode.SIMULATION_ERROR, 'calibration ACK timeout')
            response.success = False
            response.message = 'Timed out waiting for ESP32 ACK,CAL_OK'
        return response

    def _srv_arm(self, _req: Trigger.Request, res: Trigger.Response) -> Trigger.Response:
        now_m = time.monotonic()
        with self._lock:
            frame = self._latest_frame
            port = self._connected_port

        if not port or frame is None:
            res.success = False
            res.message = 'Cannot arm: ESP32 serial telemetry not active'
            return res
        rx_age = now_m - (frame.rx_mono_ns * 1e-9)
        if rx_age > self._stale_timeout:
            res.success = False
            res.message = f'Cannot arm: ESP32 telemetry stale ({rx_age*1000:.0f} ms)'
            return res
        if self._require_calibration and not frame.cal_valid:
            res.success = False
            res.message = 'Cannot arm: ESP32 HOME calibration invalid — call /calibrate_master_zero first'
            return res
        if self._slave_q is None or (now_m - self._slave_rx_mono) > self._slave_fb_timeout:
            res.success = False
            res.message = 'Cannot arm: Gazebo /joint_states feedback unavailable'
            return res
        max_off = max(abs(a) for a in frame.filtered_deg)
        if max_off > self._arm_max_offset_deg:
            res.success = False
            res.message = (
                f'Cannot arm: Master offset {max_off:.1f} deg > arm_max_master_offset_deg '
                f'({self._arm_max_offset_deg:.1f} deg). Return near HOME or recalibrate.'
            )
            return res

        self._arm_startup_ramp('operator armed TELEOPERATION')
        self._set_mode(TeleopMode.TELEOPERATION, 'operator authorized')
        res.success = True
        res.message = (
            f'TELEOPERATION armed ({self._controller_type} @ {self._rate_hz:.0f} Hz, '
            f'smooth {self._startup_ramp_sec:.1f}s ramp active)'
        )
        return res

    def _srv_disarm(self, _req: Trigger.Request, res: Trigger.Response) -> Trigger.Response:
        self._set_mode(TeleopMode.DISARMED, 'operator disarmed')
        res.success = True
        res.message = 'Teleoperation DISARMED'
        return res

    def _srv_pause(self, _req: Trigger.Request, res: Trigger.Response) -> Trigger.Response:
        self._set_mode(TeleopMode.PAUSED, 'operator paused')
        res.success = True
        res.message = 'Teleoperation PAUSED (holding last safe Gazebo pose)'
        return res

    def _srv_resume(self, _req: Trigger.Request, res: Trigger.Response) -> Trigger.Response:
        if self._mode not in (TeleopMode.PAUSED, TeleopMode.DISARMED, TeleopMode.SIMULATION_ERROR):
            res.success = True
            res.message = f'Already in {self._mode.value}'
            return res
        return self._srv_arm(_req, res)

    # ------------------------------------------------------------------
    # Smooth Ramp, Slew Limiter & Real-Time 100 Hz Loop
    # ------------------------------------------------------------------
    def _apply_ramp_and_slew(
        self, target_q: List[float], now_mono: float
    ) -> Tuple[List[float], List[float]]:
        if self._cmd_alpha >= 0.999 or self._filtered_target_q is None:
            self._filtered_target_q = list(target_q)
        else:
            a = self._cmd_alpha
            self._filtered_target_q = [
                a * target_q[i] + (1.0 - a) * self._filtered_target_q[i] for i in range(6)
            ]

        if self._ramp_active:
            if self._ramp_started_at is None:
                self._ramp_started_at = now_mono
                if self._slave_q is not None:
                    self._ramp_start_q = list(self._slave_q)
                elif self._last_cmd_q is not None:
                    self._ramp_start_q = list(self._last_cmd_q)
                else:
                    self._ramp_start_q = list(self._zero_offsets)
            s = min(1.0, (now_mono - self._ramp_started_at) / max(1e-3, self._startup_ramp_sec))
            tau = (10.0 * s**3) - (15.0 * s**4) + (6.0 * s**5)
            blended = [
                self._ramp_start_q[i] + tau * (self._filtered_target_q[i] - self._ramp_start_q[i])
                for i in range(6)
            ]
            if s >= 1.0:
                self._ramp_active = False
                self.get_logger().info('Startup ramp complete — direct 1:1 Master-Slave tracking active.')
        else:
            blended = list(self._filtered_target_q)

        if self._last_cmd_q is None:
            cmd = blended
            cmd_vel = [0.0] * 6
        else:
            max_step = self._max_joint_vel * self._dt
            cmd = []
            cmd_vel = []
            for i in range(6):
                delta = max(-max_step, min(max_step, blended[i] - self._last_cmd_q[i]))
                val = max(self._min_limits[i], min(self._max_limits[i], self._last_cmd_q[i] + delta))
                cmd.append(val)
                cmd_vel.append((val - self._last_cmd_q[i]) / self._dt)

        self._last_cmd_q = list(cmd)
        return cmd, cmd_vel

    def _on_control_timer(self) -> None:
        now_mono_ns = time.monotonic_ns()
        now_mono = now_mono_ns * 1e-9
        now_wall_ns = time.time_ns()
        self._tick_times.append(now_mono)

        with self._lock:
            frame = self._latest_frame
            raw_frame = self._latest_raw
            valid_cnt = self._rx_valid_count
            bad_cs_cnt = self._rx_bad_cs_count
            malformed_cnt = self._rx_malformed_count
            seq_drops = self._seq_drops
            port = self._connected_port

        now_ros_time = self.get_clock().now()
        now_msg = now_ros_time.to_msg()
        rx_age_s = (now_mono_ns - frame.rx_mono_ns) * 1e-9 if frame is not None else 999.0
        slave_age_s = (now_mono - self._slave_rx_mono) if self._slave_rx_mono > 0.0 else 999.0

        # Comm-loss & feedback safety transitions (Section 12)
        if self._mode == TeleopMode.TELEOPERATION:
            if frame is None or rx_age_s > self._stale_timeout:
                self._set_mode(
                    TeleopMode.SIMULATION_ERROR,
                    f'ESP32 comm loss ({rx_age_s*1000:.0f} ms > {self._stale_timeout*1000:.0f} ms)',
                )
            elif self._require_calibration and not frame.cal_valid:
                self._set_mode(TeleopMode.SIMULATION_ERROR, 'ESP32 calibration invalidated')
            elif self._slave_q is not None and slave_age_s > self._slave_fb_timeout:
                self._set_mode(
                    TeleopMode.SIMULATION_ERROR,
                    f'Gazebo /joint_states stale ({slave_age_s*1000:.0f} ms)',
                )

        target_rad: Optional[List[float]] = None
        cmd_rad: Optional[List[float]] = None
        pub_mono_ns = now_mono_ns

        if frame is not None and rx_age_s <= self._stale_timeout:
            target_rad, clamped = map_master_deg_to_slave_rad(
                frame.filtered_deg,
                self._directions,
                self._min_limits,
                self._max_limits,
                single_joint_test_index=self._single_joint_idx,
                zero_offsets_rad=self._zero_offsets,
                scales=self._scales,
                channel_map=self._channel_map,
            )
            self._last_clamped = clamped

            # Always publish /master/joint_states for RViz & EpisodeRecorder observation
            js = JointState()
            js.header.stamp = now_msg
            js.name = list(self._joint_names)
            js.position = list(target_rad)
            if self._last_master_rad is not None:
                js.velocity = [(target_rad[i] - self._last_master_rad[i]) / self._dt for i in range(6)]
            else:
                js.velocity = [0.0] * 6
            self._last_master_rad = list(target_rad)
            self._master_js_pub.publish(js)

            # Command virtual Gazebo Slave ONLY in active TELEOPERATION mode
            if self._mode == TeleopMode.TELEOPERATION:
                cmd_rad, cmd_vel = self._apply_ramp_and_slew(target_rad, now_mono)
                pub_mono_ns = time.monotonic_ns()

                if self._controller_type in ('forward_position', 'both'):
                    if self._last_fwd_cmd_q is None or self._ramp_active or self._cmd_deadband_rad <= 0.0:
                        fwd_out = list(cmd_rad)
                    else:
                        fwd_out = [
                            cmd_rad[i]
                            if abs(cmd_rad[i] - self._last_fwd_cmd_q[i]) >= self._cmd_deadband_rad
                            else self._last_fwd_cmd_q[i]
                            for i in range(6)
                        ]
                    self._last_fwd_cmd_q = list(fwd_out)
                    arr = Float64MultiArray()
                    arr.data = fwd_out
                    self._fwd_pub.publish(arr)

                if self._controller_type in ('joint_trajectory', 'both'):
                    should_pub = (
                        self._last_published_traj_q is None
                        or self._ramp_active
                        or self._cmd_deadband_rad <= 0.0
                        or max(abs(cmd_rad[i] - self._last_published_traj_q[i]) for i in range(6))
                        >= self._cmd_deadband_rad
                    )
                    if should_pub:
                        traj = JointTrajectory()
                        traj.header.stamp.sec = 0
                        traj.header.stamp.nanosec = 0
                        traj.joint_names = list(self._joint_names)
                        pt = JointTrajectoryPoint()
                        pt.positions = list(cmd_rad)
                        pt.velocities = [
                            0.0 if abs(v) < 0.02 else max(-self._max_joint_vel, min(self._max_joint_vel, 0.5 * v))
                            for v in cmd_vel
                        ]
                        lead_s = int(self._traj_lead_s)
                        lead_ns = int((self._traj_lead_s - lead_s) * 1e9)
                        pt.time_from_start = Duration(sec=lead_s, nanosec=lead_ns)
                        traj.points.append(pt)
                        self._traj_pub.publish(traj)
                        self._last_published_traj_q = list(cmd_rad)

        # --- Section 13: Synchronization Telemetry (Independent Clocks Kept Separate) ---
        self._telem_counter += 1
        if self._telem_counter >= self._telem_div:
            self._telem_counter = 0
            actual_q = list(self._slave_q) if self._slave_q is not None else None
            track_err_rad = (
                [target_rad[i] - actual_q[i] for i in range(6)]
                if (target_rad is not None and actual_q is not None)
                else None
            )
            sw_lat_ms = (
                (pub_mono_ns - frame.rx_mono_ns) * 1e-6
                if frame is not None
                else None
            )
            data_valid = bool(
                frame is not None
                and rx_age_s <= self._stale_timeout
                and actual_q is not None
                and slave_age_s <= self._slave_fb_timeout
                and (frame.cal_valid or not self._require_calibration)
            )
            telem = {
                'mode': self._mode.value,
                'seq': frame.seq if frame is not None else -1,
                'cal_valid': frame.cal_valid if frame is not None else False,
                'flags_hex': f'{frame.flags:02X}' if frame is not None else '00',
                'adc_scan_us': raw_frame.adc_scan_us if raw_frame is not None else None,
                'raw_adc': raw_frame.raw_adc if raw_frame is not None else None,
                'voltage_v': [round(m * 0.001, 4) for m in raw_frame.mv] if raw_frame is not None else None,
                'raw_master_deg': [round(v, 3) for v in raw_frame.raw_deg] if raw_frame is not None else None,
                'filtered_master_deg': [round(v, 3) for v in frame.filtered_deg] if frame is not None else None,
                'target_slave_rad': [round(v, 5) for v in target_rad] if target_rad is not None else None,
                'cmd_slave_rad': [round(v, 5) for v in cmd_rad] if cmd_rad is not None else None,
                'actual_slave_rad': [round(v, 5) for v in actual_q] if actual_q is not None else None,
                'actual_slave_vel_rad_s': [round(v, 5) for v in self._slave_vel] if actual_q is not None else None,
                'tracking_error_rad': [round(v, 5) for v in track_err_rad] if track_err_rad is not None else None,
                'tracking_error_deg': [round(math.degrees(v), 3) for v in track_err_rad] if track_err_rad is not None else None,
                'clamped_joints': self._last_clamped,
                'clocks': {
                    'wall_time_ns': now_wall_ns,
                    'ros_time_ns': int(now_ros_time.nanoseconds),
                    'gazebo_sim_time_ns': self._gz_sim_time_ns,
                    'esp32_local_us': frame.esp_us if frame is not None else None,
                },
                'sw_comm_latency_ms': round(sw_lat_ms, 3) if sw_lat_ms is not None else None,
                'serial_rx_age_ms': round(rx_age_s * 1000.0, 3) if frame is not None else None,
                'gazebo_rtf': round(self._gazebo_rtf, 4),
                'data_valid': data_valid,
            }
            self._sync_telem_pub.publish(String(data=json.dumps(telem)))

        # --- 2 Hz Human-Readable Diagnostics Summary ---
        self._diag_counter += 1
        if self._diag_counter >= max(1, int(self._rate_hz / 2.0)):
            self._diag_counter = 0
            meas_hz = 0.0
            if len(self._tick_times) >= 2:
                span = self._tick_times[-1] - self._tick_times[0]
                if span > 1e-6:
                    meas_hz = (len(self._tick_times) - 1) / span
            self._diag_pub.publish(String(data=json.dumps({
                'mode': self._mode.value,
                'mode_reason': self._mode_reason,
                'connected_port': port,
                'protocol': frame.protocol if frame is not None else None,
                'loop_rate_hz': round(meas_hz, 2),
                'rx_valid_packets': valid_cnt,
                'rx_raw_packets': self._rx_raw_count,
                'rx_bad_checksum': bad_cs_cnt,
                'rx_malformed': malformed_cnt,
                'seq_drops': seq_drops,
                'cal_valid': frame.cal_valid if frame is not None else False,
                'rx_age_ms': round(rx_age_s * 1000.0, 2) if frame is not None else None,
                'gazebo_rtf': round(self._gazebo_rtf, 4),
                'controller_type': self._controller_type,
                'ramp_active': self._ramp_active,
                'single_joint_test_index': self._single_joint_idx,
                'directions': self._directions,
                'scales': self._scales,
                'zero_offsets_rad': [round(v, 4) for v in self._zero_offsets],
                'channel_map': self._channel_map,
            })))

    def destroy_node(self) -> None:
        self._stop_event.set()
        if self._serial_thread.is_alive():
            self._serial_thread.join(timeout=1.0)
        with self._lock:
            self._close_serial_locked()
        super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MasterTeleopNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
