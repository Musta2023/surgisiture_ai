#!/usr/bin/env python3
"""Jetson ROS 2 Physical 3-DOF Slave Serial Bridge Node.

Interfaces with ESP32_Slave_PCA9685_3DOF.ino over USB Serial (115200 baud, CRC16-CCITT).
Enforces explicit device identification (HARDWARE_STATUS,SLAVE) and zero-motion startup.
Converts between firmware servo-shaft degrees and ROS 2 URDF joint radians using
joint_calibration.yaml while preserving the distinction between servo shaft coordinates
and URDF robot joint coordinates.

Published Topics (strictly J1, J2, J3 — never fabricates J4..J6):
  - /physical_slave/joint_states               (sensor_msgs/JointState, actual measured rad)
  - /physical_slave/telemetry                  (std_msgs/String JSON, 50 Hz full diagnostics)
  - /hardware/esp32_slave/status               (surgisuture_interfaces/HardwareStatus, 10 Hz)
  - /hardware/esp32_slave/pose_report          (std_msgs/String JSON, Stage 3 statistics)
  - /hardware/esp32_slave/calibration_status   (std_msgs/String JSON)
  - /hardware/esp32_slave/fault_events         (std_msgs/String JSON)
  - /hardware/joint_feedback                   (surgisuture_interfaces/JointFeedbackState)

Subscribed Topics:
  - /physical_slave/command_deg                (std_msgs/String JSON target angles in servo deg)
  - /physical_slave/raw_command                (std_msgs/String protocol command from Safety Manager)

Services:
  - /physical_slave/hardware_check             (std_srvs/Trigger)
  - /physical_slave/read_current_pose          (std_srvs/Trigger)
  - /physical_slave/capture_home               (std_srvs/Trigger)
  - /physical_slave/disarm                     (std_srvs/Trigger)
  - /physical_slave/clear_fault                (std_srvs/Trigger)
  - /physical_slave/set_teleop_enable          (std_srvs/SetBool)
  - /physical_slave/trigger_estop              (surgisuture_interfaces/TriggerEStop)
"""

from __future__ import annotations

import json
import math
import os
import threading
import time
from typing import Any, Dict, List, Optional

from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
import serial
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger
from surgisuture_interfaces.msg import HardwareStatus, JointFeedbackState
from surgisuture_interfaces.srv import TriggerEStop
import yaml

from surgisuture_teleop.serial_protocol import (
    HardwareStatusFrame,
    PoseReportFrame,
    SafetyStateId,
    SlaveFeedbackFrame,
    SpeedProfileId,
    build_slave_command_frame,
    decode_fault_bits,
    decode_frame,
    encode_frame,
    parse_hardware_status,
    parse_pose_report,
    parse_slave_feedback,
    resolve_serial_port,
)

ACTIVE_JOINTS: List[str] = ['joint_1', 'joint_2', 'joint_3']


def servo_deg_to_robot_rad(
    servo_deg: float,
    servo_to_joint_sign: float,
    transmission_ratio: float,
    servo_zero_ref_deg: float,
    joint_zero_offset_deg: float,
) -> float:
    """Transform physical servo shaft angle (deg) to URDF robot joint coordinate (rad)."""
    if not math.isfinite(servo_deg):
        return math.nan
    ratio = transmission_ratio if abs(transmission_ratio) > 1e-6 else 1.0
    joint_deg = (
        servo_to_joint_sign * (servo_deg - servo_zero_ref_deg) / ratio
        + joint_zero_offset_deg
    )
    return math.radians(joint_deg)


def servo_vel_deg_s_to_robot_rad_s(
    servo_vel_deg_s: float,
    servo_to_joint_sign: float,
    transmission_ratio: float,
) -> float:
    if not math.isfinite(servo_vel_deg_s):
        return 0.0
    ratio = transmission_ratio if abs(transmission_ratio) > 1e-6 else 1.0
    return math.radians(servo_to_joint_sign * servo_vel_deg_s / ratio)


class SlaveSerialBridge(Node):
    """Non-blocking ROS 2 driver for ESP32_Slave_PCA9685_3DOF.ino."""

    def __init__(self, **kwargs) -> None:
        super().__init__('physical_slave_serial_bridge', **kwargs)

        self.declare_parameter('slave_serial_port', '/dev/ttyUSB1')
        self.declare_parameter(
            'slave_persistent_port',
            '/dev/serial/by-path/platform-3610000.usb-usb-0:2.3:1.0-port0',
        )
        self.declare_parameter('baud_rate', 115200)
        self.declare_parameter('control_rate_hz', 50.0)
        self.declare_parameter('require_device_id_verification', True)
        self.declare_parameter('reconnect_interval_sec', 1.0)
        self.declare_parameter('slave_feedback_timeout_ms', 350)
        self.declare_parameter('command_timeout_ms', 250)
        self.declare_parameter('watchdog_safe_action', 'HOLD_CURRENT_POSE')
        self.declare_parameter('joint_calibration_file', '')

        self._fallback_port = str(self.get_parameter('slave_serial_port').value)
        self._persistent_port = str(self.get_parameter('slave_persistent_port').value)
        self._baud_rate = int(self.get_parameter('baud_rate').value)
        self._rate_hz = max(10.0, min(100.0, float(self.get_parameter('control_rate_hz').value)))
        self._require_id = bool(self.get_parameter('require_device_id_verification').value)
        self._reconnect_sec = float(self.get_parameter('reconnect_interval_sec').value)
        self._fb_timeout_sec = max(0.05, float(self.get_parameter('slave_feedback_timeout_ms').value) / 1000.0)
        self._watchdog_ms = int(self.get_parameter('command_timeout_ms').value)
        self._watchdog_action_str = str(self.get_parameter('watchdog_safe_action').value).upper()

        self._cal_cfg = self._load_calibration_yaml(
            str(self.get_parameter('joint_calibration_file').value)
        )

        rt_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        status_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
        )

        self._js_pub = self.create_publisher(JointState, '/physical_slave/joint_states', rt_qos)
        self._telem_pub = self.create_publisher(String, '/physical_slave/telemetry', rt_qos)
        self._status_pub = self.create_publisher(HardwareStatus, '/hardware/esp32_slave/status', status_qos)
        self._pose_pub = self.create_publisher(String, '/hardware/esp32_slave/pose_report', status_qos)
        self._cal_pub = self.create_publisher(String, '/hardware/esp32_slave/calibration_status', status_qos)
        self._fault_pub = self.create_publisher(String, '/hardware/esp32_slave/fault_events', status_qos)
        self._fb_pub = self.create_publisher(JointFeedbackState, '/hardware/joint_feedback', rt_qos)

        self.create_subscription(String, '/physical_slave/command_deg', self._on_command_deg, rt_qos)
        self.create_subscription(String, '/physical_slave/raw_command', self._on_raw_command, status_qos)

        self.create_service(Trigger, '/physical_slave/hardware_check', self._srv_hw_check)
        self.create_service(Trigger, '/physical_slave/read_current_pose', self._srv_read_pose)
        self.create_service(Trigger, '/physical_slave/capture_home', self._srv_capture_home)
        self.create_service(Trigger, '/physical_slave/disarm', self._srv_disarm)
        self.create_service(Trigger, '/physical_slave/clear_fault', self._srv_clear_fault)
        self.create_service(SetBool, '/physical_slave/set_teleop_enable', self._srv_set_teleop)
        self.create_service(TriggerEStop, '/physical_slave/trigger_estop', self._srv_estop)

        self._lock = threading.Lock()
        self._ser: Optional[serial.Serial] = None
        self._connected_port: str = ''
        self._id_verified: bool = False
        self._wrong_device_role: str = ''
        self._latest_fb: Optional[SlaveFeedbackFrame] = None
        self._latest_hw: Optional[HardwareStatusFrame] = None
        self._latest_pose: Optional[PoseReportFrame] = None
        self._session_home_deg: List[float] = [math.nan, math.nan, math.nan]
        self._home_valid: bool = False

        # Latest requested target from Teleop Mapper / Calibration Tool (latest-valid-only)
        self._pending_targets_deg: Optional[List[float]] = None
        self._pending_active_mask: int = 0
        self._pending_profile_id: int = int(SpeedProfileId.ULTRA_SLOW)
        self._pending_control_mode: int = 0
        self._pending_cmd_mono: float = 0.0

        self._tx_seq: int = 0
        self._last_rx_seq: int = -1
        self._dropped_frames: int = 0
        self._crc_errors: int = 0
        self._meas_rate_hz: float = 0.0
        self._prev_rx_mono: float = 0.0

        self._pose_event = threading.Event()
        self._cal_event = threading.Event()
        self._hw_event = threading.Event()

        self._stop_event = threading.Event()
        self._reader_thread = threading.Thread(
            target=self._serial_loop, name='slave_serial_reader', daemon=True
        )
        self._reader_thread.start()

        self._tx_timer = self.create_timer(1.0 / self._rate_hz, self._on_tx_tick)
        self._status_timer = self.create_timer(0.1, self._publish_status)

        self.get_logger().info(
            f'SlaveSerialBridge started (persistent={self._persistent_port}, fallback={self._fallback_port}, '
            f'rate={self._rate_hz:.1f} Hz, ZERO-MOTION passive startup)'
        )

    def _load_calibration_yaml(self, path_param: str) -> Dict[str, Any]:
        candidate = path_param.strip()
        if not candidate:
            try:
                share = get_package_share_directory('surgisuture_bringup')
                candidate = os.path.join(share, 'config', 'joint_calibration.yaml')
            except Exception:
                candidate = ''
        if candidate and os.path.exists(candidate):
            try:
                with open(candidate, 'r', encoding='utf-8') as f:
                    data = yaml.safe_load(f) or {}
                self.get_logger().info(f'Loaded joint calibration from {candidate}')
                return data
            except Exception as exc:
                self.get_logger().warn(f'Failed to parse {candidate}: {exc}')
        return {}

    def _joint_cal(self, idx: int) -> Dict[str, float]:
        jname = ACTIVE_JOINTS[idx]
        default_ratios = [1.0, 4.0, 7.0]
        joints = self._cal_cfg.get('slave_servos', {}).get('joints', {})
        jcfg = joints.get(jname, {}) if isinstance(joints, dict) else {}
        return {
            'sign': float(jcfg.get('servo_to_joint_sign', 1.0)),
            'ratio': float(jcfg.get('transmission_ratio', default_ratios[idx])),
            'servo_zero_ref_deg': float(jcfg.get('servo_zero_ref_deg', 90.0)),
            'joint_zero_offset_deg': float(jcfg.get('joint_zero_offset_deg', 0.0)),
        }

    def _next_seq(self) -> int:
        with self._lock:
            self._tx_seq += 1
            return self._tx_seq

    def _send_payload(self, payload: str) -> bool:
        frame = encode_frame(payload).encode('ascii')
        with self._lock:
            ser = self._ser
            if ser is None or not ser.is_open:
                return False
            try:
                ser.write(frame)
                ser.flush()
                return True
            except Exception as exc:
                self.get_logger().error(f'Slave serial write error: {exc}')
                return False

    def _close_locked(self) -> None:
        if self._ser is not None:
            try:
                self._ser.close()
            except Exception:
                pass
            self._ser = None
            self._connected_port = ''
            self._id_verified = False

    def _on_command_deg(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
            targets = [float(v) for v in data['targets_deg']]
            if len(targets) != 3 or not all(math.isfinite(v) for v in targets):
                return
            mask = int(data.get('active_mask', 0)) & 0x07
            prof = int(data.get('profile_id', int(SpeedProfileId.COMMISSIONING)))
            mode = int(data.get('control_mode', 0))
        except Exception:
            return
        with self._lock:
            self._pending_targets_deg = targets
            self._pending_active_mask = mask
            self._pending_profile_id = prof
            self._pending_control_mode = mode
            self._pending_cmd_mono = time.monotonic()

    def _on_raw_command(self, msg: String) -> None:
        payload = msg.data.strip()
        if payload:
            self._send_payload(payload)

    def _on_tx_tick(self) -> None:
        with self._lock:
            if not self._id_verified or self._ser is None or not self._ser.is_open:
                return
            fb = self._latest_fb
            targets = list(self._pending_targets_deg) if self._pending_targets_deg is not None else None
            mask = self._pending_active_mask
            prof = self._pending_profile_id
            mode = self._pending_control_mode
            cmd_age = time.monotonic() - self._pending_cmd_mono

        if fb is None:
            return

        # Only stream SLAVE_COMMAND when Slave is in TELEOPERATION and we have a fresh command;
        # otherwise send HEARTBEAT while armed/ready/paused so watchdog stays alive without motion.
        if fb.state_id == SafetyStateId.TELEOPERATION and targets is not None and cmd_age <= (self._watchdog_ms / 1000.0):
            frame_str = build_slave_command_frame(
                seq=self._next_seq(),
                active_mask=mask,
                targets_deg=targets,
                profile_id=prof,
                control_mode=mode,
            )
            with self._lock:
                if self._ser is not None and self._ser.is_open:
                    try:
                        self._ser.write(frame_str.encode('ascii'))
                    except Exception:
                        pass
        elif fb.state_id in (SafetyStateId.ARMING, SafetyStateId.READY, SafetyStateId.PAUSED):
            self._send_payload(f'HEARTBEAT,{self._next_seq()},{int(time.monotonic() * 1000)}')

    def _handle_payload(self, payload: str, rx_mono_ns: int, rx_wall_ns: int) -> None:
        if payload.startswith('HARDWARE_STATUS,'):
            hw = parse_hardware_status(payload)
            if hw is not None:
                with self._lock:
                    if hw.role == 'SLAVE':
                        self._id_verified = True
                        self._wrong_device_role = ''
                        self._latest_hw = hw
                    else:
                        self._id_verified = False
                        self._wrong_device_role = hw.role
                        self.get_logger().error(
                            f'DEVICE MISMATCH on Slave port ({self._connected_port}): '
                            f'received role={hw.role} instead of SLAVE! Refusing control.'
                        )
                self._hw_event.set()
            return

        if payload.startswith('POSE_REPORT,'):
            report = parse_pose_report(payload)
            if report is not None:
                with self._lock:
                    self._latest_pose = report
                out = {
                    'seq': report.seq,
                    'valid': report.valid,
                    'joint_names': ACTIVE_JOINTS,
                    'mean_v': report.mean_v,
                    'median_v': report.median_v,
                    'std_v': report.std_v,
                    'est_angle_deg': [None if math.isnan(a) else a for a in report.est_angle_deg],
                }
                msg = String()
                msg.data = json.dumps(out)
                self._pose_pub.publish(msg)
                self._pose_event.set()
            return

        if payload.startswith('CALIBRATION_STATUS,SLAVE,'):
            parts = payload.split(',')
            cal_json: Dict[str, Any] = {'raw': payload}
            if len(parts) >= 16:
                try:
                    home_vals = [
                        math.nan if parts[i].upper() == 'NAN' else float(parts[i])
                        for i in (4, 5, 6)
                    ]
                    with self._lock:
                        self._home_valid = int(parts[3]) != 0
                        self._session_home_deg = home_vals
                    cal_json = {
                        'role': 'SLAVE',
                        'cal_mask': int(parts[2]),
                        'home_valid': int(parts[3]) != 0,
                        'session_home_deg': [None if math.isnan(v) else v for v in home_vals],
                        'envelope_half_deg': [float(parts[7]), float(parts[8]), float(parts[9])],
                        'v_at_0_deg': [float(parts[10]), float(parts[12]), float(parts[14])],
                        'v_at_180_deg': [float(parts[11]), float(parts[13]), float(parts[15])],
                    }
                except ValueError:
                    pass
            msg = String()
            msg.data = json.dumps(cal_json)
            self._cal_pub.publish(msg)
            self._cal_event.set()
            return

        if payload.startswith('FAULT,SLAVE,'):
            self.get_logger().error(f'Slave ESP32 FAULT: {payload}')
            msg = String()
            msg.data = json.dumps({'raw': payload, 'wall_ns': rx_wall_ns})
            self._fault_pub.publish(msg)
            return

        if payload.startswith('SLAVE_FEEDBACK,'):
            if self._require_id and not self._id_verified:
                return
            fb = parse_slave_feedback(payload, rx_mono_ns=rx_mono_ns, rx_wall_ns=rx_wall_ns)
            if fb is None:
                with self._lock:
                    self._crc_errors += 1
                return
            now_m = rx_mono_ns * 1e-9
            with self._lock:
                if self._last_rx_seq >= 0 and fb.seq > self._last_rx_seq + 1:
                    self._dropped_frames += (fb.seq - self._last_rx_seq - 1)
                self._last_rx_seq = fb.seq
                if self._prev_rx_mono > 0.0:
                    dt = now_m - self._prev_rx_mono
                    if dt > 1e-4:
                        inst = 1.0 / dt
                        self._meas_rate_hz = inst if self._meas_rate_hz <= 0.0 else (0.85 * self._meas_rate_hz + 0.15 * inst)
                self._prev_rx_mono = now_m
                self._latest_fb = fb
                req_targets = list(self._pending_targets_deg) if self._pending_targets_deg is not None else [math.nan] * 3
                home_deg = list(self._session_home_deg)

            self._publish_slave_feedback(fb, req_targets, home_deg)

    def _publish_slave_feedback(
        self,
        fb: SlaveFeedbackFrame,
        req_targets_deg: List[float],
        home_deg: List[float],
    ) -> None:
        stamp = self.get_clock().now().to_msg()

        robot_meas_rad: List[float] = []
        robot_set_rad: List[float] = []
        robot_req_rad: List[float] = []
        robot_vel_rad_s: List[float] = []
        tracking_err_deg: List[Optional[float]] = []
        total_follow_err_deg: List[Optional[float]] = []

        all_meas_valid = True
        for i in range(3):
            c = self._joint_cal(i)
            m_rad = servo_deg_to_robot_rad(
                fb.meas_deg[i], c['sign'], c['ratio'], c['servo_zero_ref_deg'], c['joint_zero_offset_deg']
            )
            s_rad = servo_deg_to_robot_rad(
                fb.setpoint_deg[i], c['sign'], c['ratio'], c['servo_zero_ref_deg'], c['joint_zero_offset_deg']
            )
            r_rad = servo_deg_to_robot_rad(
                req_targets_deg[i], c['sign'], c['ratio'], c['servo_zero_ref_deg'], c['joint_zero_offset_deg']
            )
            v_rad_s = servo_vel_deg_s_to_robot_rad_s(fb.vel_deg_s[i], c['sign'], c['ratio'])

            if not math.isfinite(m_rad):
                all_meas_valid = False
            robot_meas_rad.append(m_rad)
            robot_set_rad.append(s_rad)
            robot_req_rad.append(r_rad)
            robot_vel_rad_s.append(v_rad_s)

            if math.isfinite(fb.setpoint_deg[i]) and math.isfinite(fb.meas_deg[i]):
                tracking_err_deg.append(round(fb.setpoint_deg[i] - fb.meas_deg[i], 3))
            else:
                tracking_err_deg.append(None)

            if math.isfinite(req_targets_deg[i]) and math.isfinite(fb.meas_deg[i]):
                total_follow_err_deg.append(round(req_targets_deg[i] - fb.meas_deg[i], 3))
            else:
                total_follow_err_deg.append(None)

        # Publish /physical_slave/joint_states ONLY when feedback is physically valid (never fabricated!)
        if all_meas_valid:
            js = JointState()
            js.header.stamp = stamp
            js.name = list(ACTIVE_JOINTS)
            js.position = robot_meas_rad
            js.velocity = robot_vel_rad_s
            self._js_pub.publish(js)

        # Publish surgisuture_interfaces/JointFeedbackState (3 active joints ONLY)
        jfb = JointFeedbackState()
        jfb.header.stamp = stamp
        jfb.joint_names = list(ACTIVE_JOINTS)
        jfb.master_measured_positions = []
        jfb.follower_commanded_positions = [v if math.isfinite(v) else 0.0 for v in robot_req_rad] if all(math.isfinite(v) for v in robot_req_rad) else []
        jfb.follower_estimated_positions = [v for v in robot_set_rad] if all(math.isfinite(v) for v in robot_set_rad) else []
        jfb.follower_measured_positions = robot_meas_rad if all_meas_valid else []
        jfb.has_master_feedback = False
        jfb.has_follower_physical_feedback = all_meas_valid
        self._fb_pub.publish(jfb)

        def _clean(arr: List[float]) -> List[Optional[float]]:
            return [None if not math.isfinite(x) else round(x, 4) for x in arr]

        telem = {
            'seq': fb.seq,
            'esp_us': fb.esp_us,
            'rx_mono_ns': fb.rx_mono_ns,
            'rx_wall_ns': fb.rx_wall_ns,
            'state_id': int(fb.state_id),
            'state_name': fb.state_id.name,
            'armed_mask': fb.armed_mask,
            'fault_mask': fb.fault_mask,
            'active_faults': decode_fault_bits(fb.fault_mask),
            'joint_names': ACTIVE_JOINTS,
            'feedback_mv': fb.mv,
            'feedback_v': [round(v * 0.001, 4) for v in fb.mv],
            'servo_meas_deg': _clean(fb.meas_deg),
            'servo_setpoint_deg': _clean(fb.setpoint_deg),
            'servo_requested_deg': _clean(req_targets_deg),
            'slave_home_deg': _clean(home_deg),
            'robot_meas_rad': _clean(robot_meas_rad),
            'robot_setpoint_rad': _clean(robot_set_rad),
            'robot_vel_rad_s': [round(v, 4) for v in robot_vel_rad_s],
            'servo_vel_deg_s': [round(v, 3) for v in fb.vel_deg_s],
            'pwm_us': fb.pwm_us,
            'tracking_error_deg': tracking_err_deg,
            'total_following_error_deg': total_follow_err_deg,
            'cal_mask': fb.cal_mask,
            'has_valid_feedback': all_meas_valid,
        }
        msg = String()
        msg.data = json.dumps(telem)
        self._telem_pub.publish(msg)

    def _serial_loop(self) -> None:
        rx_buf = bytearray()
        last_warn = 0.0
        while not self._stop_event.is_set():
            with self._lock:
                ser = self._ser
            if ser is None or not ser.is_open:
                port = resolve_serial_port(self._persistent_port, self._fallback_port)
                if port is None:
                    now = time.monotonic()
                    if now - last_warn > 5.0:
                        self.get_logger().warn(
                            f'Waiting for Slave ESP32 ({self._persistent_port} / {self._fallback_port})...'
                        )
                        last_warn = now
                    self._stop_event.wait(self._reconnect_sec)
                    continue
                try:
                    new_ser = serial.Serial(
                        port=port,
                        baudrate=self._baud_rate,
                        timeout=0.02,
                        write_timeout=0.2,
                    )
                    new_ser.reset_input_buffer()
                    rx_buf.clear()
                    with self._lock:
                        self._ser = new_ser
                        self._connected_port = port
                        self._id_verified = not self._require_id
                        self._wrong_device_role = ''
                        self._last_rx_seq = -1
                    self.get_logger().info(f'Opened Slave serial port {port} @ {self._baud_rate}; requesting ID...')
                    time.sleep(0.15)
                    self._send_payload(f'ID_REQ,{self._next_seq()}')
                    wd_action = 1 if self._watchdog_action_str == 'INHIBIT_PWM' else 0
                    self._send_payload(f'SET_WATCHDOG,{self._next_seq()},{self._watchdog_ms},{wd_action}')
                except Exception as exc:
                    now = time.monotonic()
                    if now - last_warn > 5.0:
                        self.get_logger().warn(f'Cannot open Slave port {port}: {exc}')
                        last_warn = now
                    self._stop_event.wait(self._reconnect_sec)
                    continue

            try:
                with self._lock:
                    active_ser = self._ser
                if active_ser is None:
                    continue
                waiting = active_ser.in_waiting
                chunk = active_ser.read(waiting if waiting > 0 else 1)
                if not chunk:
                    continue
                rx_mono_ns = time.monotonic_ns()
                rx_wall_ns = time.time_ns()
                rx_buf.extend(chunk)
                if len(rx_buf) > 4096:
                    del rx_buf[:-512]
                while True:
                    nl = rx_buf.find(b'\n')
                    if nl < 0:
                        break
                    raw_line = bytes(rx_buf[:nl]).decode('ascii', errors='ignore').strip()
                    del rx_buf[:nl + 1]
                    if not raw_line:
                        continue
                    payload, err = decode_frame(raw_line)
                    if payload is not None:
                        self._handle_payload(payload, rx_mono_ns, rx_wall_ns)
                    elif err != 'empty':
                        with self._lock:
                            self._crc_errors += 1
            except (serial.SerialException, OSError) as exc:
                self.get_logger().warn(f'Slave serial lost ({exc}); reconnecting (stays DISARMED)...')
                with self._lock:
                    self._close_locked()
                rx_buf.clear()
                self._stop_event.wait(self._reconnect_sec)
            except Exception as exc:
                self.get_logger().error(f'Slave serial reader error: {exc}')
                self._stop_event.wait(0.1)

    def _publish_status(self) -> None:
        now_m = time.monotonic()
        with self._lock:
            is_open = self._ser is not None and self._ser.is_open
            port = self._connected_port
            id_ok = self._id_verified
            wrong_role = self._wrong_device_role
            fb = self._latest_fb
            dropped = self._dropped_frames
            crc_err = self._crc_errors
            rate = self._meas_rate_hz

        hw = HardwareStatus()
        hw.header.stamp = self.get_clock().now().to_msg()
        hw.device_id = f'esp32_slave_pca9685_3dof:{port}' if port else 'esp32_slave_pca9685_3dof'
        hw.role = HardwareStatus.ROLE_SLAVE
        hw.servos_armed = (fb is not None and fb.armed_mask != 0)
        hw.last_sequence_id = fb.seq if fb is not None else 0
        hw.dropped_frames = dropped
        hw.crc_errors = crc_err
        hw.round_trip_ms = 0.0
        hw.update_rate_hz = float(rate)

        if not is_open:
            hw.state = HardwareStatus.STATE_DISCONNECTED
            hw.watchdog_triggered = True
            hw.status_message = 'Slave serial port disconnected'
        elif wrong_role:
            hw.state = HardwareStatus.STATE_FAULT
            hw.watchdog_triggered = True
            hw.status_message = f'Wrong device connected (role={wrong_role}, expected SLAVE)'
        elif not id_ok:
            hw.state = HardwareStatus.STATE_CONNECTED
            hw.watchdog_triggered = False
            hw.status_message = 'Waiting for SLAVE device ID verification'
        elif fb is None or (now_m - fb.rx_mono_ns * 1e-9) > self._fb_timeout_sec:
            hw.state = HardwareStatus.STATE_FAULT
            hw.watchdog_triggered = True
            hw.status_message = 'Slave feedback stream stale/timeout'
        elif fb.state_id == SafetyStateId.ESTOP:
            hw.state = HardwareStatus.STATE_ESTOP
            hw.watchdog_triggered = False
            hw.status_message = 'Slave E-STOP latched'
        elif fb.state_id == SafetyStateId.FAULT or fb.fault_mask != 0:
            hw.state = HardwareStatus.STATE_FAULT
            hw.watchdog_triggered = bool(fb.fault_mask & 0x0010)
            hw.status_message = f'Slave FAULT ({",".join(decode_fault_bits(fb.fault_mask))})'
        elif fb.state_id in (SafetyStateId.READ_CURRENT_POSE, SafetyStateId.CALIBRATION):
            hw.state = HardwareStatus.STATE_CALIBRATING
            hw.watchdog_triggered = False
            hw.status_message = f'Slave {fb.state_id.name}'
        else:
            hw.state = HardwareStatus.STATE_READY
            hw.watchdog_triggered = False
            hw.status_message = f'Slave {fb.state_id.name} (armed_mask=0x{fb.armed_mask:X})'

        self._status_pub.publish(hw)

    # ------------------------------------------------------------------
    # Services
    # ------------------------------------------------------------------
    def _srv_hw_check(self, _req: Trigger.Request, res: Trigger.Response) -> Trigger.Response:
        self._hw_event.clear()
        if not self._send_payload(f'HW_CHECK,{self._next_seq()}'):
            res.success = False
            res.message = 'Slave ESP32 not connected'
            return res
        self._hw_event.wait(timeout=1.5)
        with self._lock:
            hw = self._latest_hw
        if hw is None:
            res.success = False
            res.message = 'No HARDWARE_STATUS response from Slave'
            return res
        res.success = hw.pca_ok and (hw.fault_mask == 0)
        res.message = (
            f'PCA9685(0x{hw.i2c_addr:02X})={"OK" if hw.pca_ok else "MISSING"}, '
            f'state={SafetyStateId(hw.state_id).name}, faults={decode_fault_bits(hw.fault_mask)}'
        )
        return res

    def _srv_read_pose(self, _req: Trigger.Request, res: Trigger.Response) -> Trigger.Response:
        self._pose_event.clear()
        if not self._send_payload(f'READ_POSE,{self._next_seq()}'):
            res.success = False
            res.message = 'Slave ESP32 not connected'
            return res
        if not self._pose_event.wait(timeout=3.0):
            res.success = False
            res.message = 'Timed out waiting for Stage 3 POSE_REPORT'
            return res
        with self._lock:
            rep = self._latest_pose
        if rep is None:
            res.success = False
            res.message = 'Empty POSE_REPORT'
            return res
        res.success = rep.valid
        res.message = (
            f'valid={rep.valid} mean_v={[round(v, 4) for v in rep.mean_v]} '
            f'std_v={[round(v, 4) for v in rep.std_v]} '
            f'est_deg={[None if math.isnan(a) else round(a, 2) for a in rep.est_angle_deg]}'
        )
        return res

    def _srv_capture_home(self, _req: Trigger.Request, res: Trigger.Response) -> Trigger.Response:
        self._cal_event.clear()
        if not self._send_payload(f'CAPTURE_SLAVE_HOME,{self._next_seq()}'):
            res.success = False
            res.message = 'Slave ESP32 not connected'
            return res
        self._cal_event.wait(timeout=1.5)
        with self._lock:
            ok = self._home_valid
            h = list(self._session_home_deg)
        res.success = ok
        res.message = (
            f'Captured session q_slave_home={[round(v, 2) for v in h]} deg'
            if ok else 'Slave HOME capture failed — run read_current_pose first'
        )
        return res

    def _srv_disarm(self, _req: Trigger.Request, res: Trigger.Response) -> Trigger.Response:
        ok = self._send_payload(f'DISARM_REQUEST,{self._next_seq()}')
        res.success = ok
        res.message = 'Sent DISARM_REQUEST (all PCA9685 PWM inhibited)' if ok else 'Slave not connected'
        return res

    def _srv_clear_fault(self, _req: Trigger.Request, res: Trigger.Response) -> Trigger.Response:
        ok = self._send_payload(f'FAULT_CLEAR,{self._next_seq()}')
        res.success = ok
        res.message = 'Sent FAULT_CLEAR (remains DISARMED)' if ok else 'Slave not connected'
        return res

    def _srv_set_teleop(self, req: SetBool.Request, res: Trigger.Response) -> SetBool.Response:
        val = 1 if req.data else 0
        ok = self._send_payload(f'ENABLE_TELEOP,{self._next_seq()},{val}')
        res.success = ok
        res.message = f'Sent ENABLE_TELEOP={val}' if ok else 'Slave not connected'
        return res

    def _srv_estop(self, req: TriggerEStop.Request, res: TriggerEStop.Response) -> TriggerEStop.Response:
        val = 1 if req.engage else 0
        ok = self._send_payload(f'ESTOP,{self._next_seq()},{val}')
        res.success = ok
        res.current_mode = 5 if req.engage else 0
        res.message = f'Sent ESTOP={val} ({req.reason})' if ok else 'Slave not connected'
        return res

    def destroy_node(self) -> None:
        # Always send safe DISARM on node shutdown
        self._send_payload(f'DISARM_REQUEST,{self._next_seq()}')
        time.sleep(0.05)
        self._stop_event.set()
        if self._reader_thread.is_alive():
            self._reader_thread.join(timeout=1.0)
        with self._lock:
            self._close_locked()
        super().destroy_node()


def main(args: Optional[List[str]] = None) -> None:
    rclpy.init(args=args)
    node = SlaveSerialBridge()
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
