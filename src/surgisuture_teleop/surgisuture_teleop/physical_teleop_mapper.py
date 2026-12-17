#!/usr/bin/env python3
"""Physical 3-DOF Joint-Space Master-Slave Teleoperation Mapping & Digital Twin Sync Node.

Explicitly separates Master potentiometer/joint coordinates, Slave robot articulation
coordinates, and Slave MG996R servo shaft coordinates (Sections 5, 6, 8, 9, 12, 14, 15):

  master_delta[i]       = master_rel_pot_deg[i] / master_gear_ratio[i]
  slave_joint_target[i] = slave_joint_home[i] + direction[i] * motion_scale[i] * master_delta[i]
  servo_target_raw[i]   = servo_home[i]
                          + transmission_direction[i] * gear_ratio[i]
                            * (slave_joint_target[i] - slave_joint_home[i])

Where (verified from SURGISUTURE_Assemblage_V2.step / joint_limits.yaml):
  - J1: gear_ratio = 1.0 (direct drive)
  - J2: gear_ratio = 4.0 (planetary 20T/60T -> Master +1 deg = +4 deg servo shaft)
  - J3: gear_ratio = 7.0 (planetary 12T/72T -> Master +1 deg = +7 deg servo shaft)

Safety & Honesty Invariants:
  - Gearbox ratio is applied EXACTLY ONCE in mapping (and divided once on feedback).
  - Permanent mechanical limits [servo_mech_min, servo_mech_max] are NEVER bypassed.
  - Temporary commissioning envelopes are enforced separately and reported explicitly.
  - Every saturation event reports the exact limiting parameter.
  - Single-joint Master ADC rail saturation holds ONLY the saturated joint with an explicit
    diagnostic flag instead of starving the watchdog and freezing healthy joints.
  - ROS 2 JointState and JointFeedbackState publish ROBOT ARTICULATION angles in radians,
    NEVER raw servo shaft angles.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import json
import math
import os
import time
from typing import Any, Dict, List, Optional, Tuple

from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from surgisuture_interfaces.msg import JointFeedbackState
import yaml

from surgisuture_teleop.serial_protocol import (
    SafetyStateId,
    SpeedProfileId,
)
from surgisuture_teleop.slave_serial_bridge import servo_deg_to_robot_rad

ACTIVE_JOINTS: List[str] = ['joint_1', 'joint_2', 'joint_3']
CANONICAL_4DOF_JOINTS: List[str] = ['joint_1', 'joint_2', 'joint_3', 'joint_6']
VALID_COMMAND_SOURCES = ('NONE', 'SINGLE_JOINT_TEST', 'PHYSICAL_TELEOP')


@dataclass
class JointWorkspace:
    """Available servo shaft and robot articulation travel from current physical HOME."""

    joint_name: str
    gear_ratio: float
    transmission_direction: float
    servo_home_deg: float
    servo_mech_min_deg: float
    servo_mech_max_deg: float
    envelope_half_servo_deg: float
    # Permanent mechanical limits (servo shaft & robot articulation)
    avail_neg_servo_mech_deg: float
    avail_pos_servo_mech_deg: float
    avail_neg_joint_mech_deg: float
    avail_pos_joint_mech_deg: float
    # Effective limits including temporary commissioning envelope
    eff_servo_min_deg: float
    eff_servo_max_deg: float
    avail_neg_joint_eff_deg: float
    avail_pos_joint_eff_deg: float


@dataclass
class JointMappingResult:
    """Complete per-tick mapping output with explicit coordinate separation & saturation reasons."""

    master_joint_delta_deg: List[float]
    slave_joint_home_deg: List[float]
    slave_joint_target_unclamped_deg: List[float]
    slave_joint_target_clamped_deg: List[float]
    servo_target_unclamped_deg: List[float]
    servo_target_clamped_deg: List[float]
    clamped: List[bool]
    saturation_reasons: List[str]
    workspaces: List[JointWorkspace] = field(default_factory=list)


def compute_joint_workspace(
    joint_name: str,
    servo_home_deg: float,
    servo_mech_min_deg: float,
    servo_mech_max_deg: float,
    envelope_half_servo_deg: float,
    gear_ratio: float,
    transmission_direction: float = 1.0,
) -> JointWorkspace:
    """Calculate available positive/negative servo & robot joint travel (Section 9).

    Handles both positive and negative transmission directions and asymmetric limits.
    """
    r = abs(float(gear_ratio)) if abs(float(gear_ratio)) > 1e-6 else 1.0
    tdir = 1.0 if float(transmission_direction) >= 0.0 else -1.0

    neg_s_mech = servo_mech_min_deg - servo_home_deg  # <= 0 when inside limits
    pos_s_mech = servo_mech_max_deg - servo_home_deg  # >= 0 when inside limits

    eff_lo = max(servo_mech_min_deg, servo_home_deg - abs(envelope_half_servo_deg))
    eff_hi = min(servo_mech_max_deg, servo_home_deg + abs(envelope_half_servo_deg))
    neg_s_eff = eff_lo - servo_home_deg
    pos_s_eff = eff_hi - servo_home_deg

    if tdir > 0.0:
        avail_neg_j_mech = neg_s_mech / r
        avail_pos_j_mech = pos_s_mech / r
        avail_neg_j_eff = neg_s_eff / r
        avail_pos_j_eff = pos_s_eff / r
    else:
        # Negative transmission: +joint movement corresponds to -servo shaft movement
        avail_neg_j_mech = -pos_s_mech / r
        avail_pos_j_mech = -neg_s_mech / r
        avail_neg_j_eff = -pos_s_eff / r
        avail_pos_j_eff = -neg_s_eff / r

    return JointWorkspace(
        joint_name=joint_name,
        gear_ratio=r,
        transmission_direction=tdir,
        servo_home_deg=servo_home_deg,
        servo_mech_min_deg=servo_mech_min_deg,
        servo_mech_max_deg=servo_mech_max_deg,
        envelope_half_servo_deg=abs(envelope_half_servo_deg),
        avail_neg_servo_mech_deg=neg_s_mech,
        avail_pos_servo_mech_deg=pos_s_mech,
        avail_neg_joint_mech_deg=avail_neg_j_mech,
        avail_pos_joint_mech_deg=avail_pos_j_mech,
        eff_servo_min_deg=eff_lo,
        eff_servo_max_deg=eff_hi,
        avail_neg_joint_eff_deg=avail_neg_j_eff,
        avail_pos_joint_eff_deg=avail_pos_j_eff,
    )


def compute_joint_space_mapping(
    master_rel_pot_deg: List[float],
    servo_home_deg: List[float],
    directions: List[float],
    motion_scales: List[float],
    gear_ratios: List[float],
    transmission_directions: List[float],
    servo_mech_min_deg: List[float],
    servo_mech_max_deg: List[float],
    envelope_half_servo_deg: List[float],
    servo_zero_ref_deg: Optional[List[float]] = None,
    joint_zero_offset_deg: Optional[List[float]] = None,
    master_gear_ratios: Optional[List[float]] = None,
    master_sat_mask: int = 0,
    prev_valid_servo_targets_deg: Optional[List[float]] = None,
) -> JointMappingResult:
    """Compute exact joint-space -> servo-shaft Master->Slave mapping with saturation diagnostics.

    Equations (Section 6):
      master_delta[i]       = master_rel_pot_deg[i] / master_gear_ratio[i]
      slave_joint_target[i] = slave_joint_home[i] + direction[i] * motion_scale[i] * master_delta[i]
      servo_target_raw[i]   = servo_home[i] + transmission_direction[i] * gear_ratio[i]
                              * (slave_joint_target[i] - slave_joint_home[i])
    """
    n = len(master_rel_pot_deg)
    if n not in (3, 4) or len(servo_home_deg) != n:
        raise ValueError(f'Expected 3- or 4-element joint vectors, got {n} and {len(servo_home_deg)}')

    joint_names = ACTIVE_JOINTS if n == 3 else CANONICAL_4DOF_JOINTS
    z_ref = servo_zero_ref_deg if servo_zero_ref_deg is not None else [90.0] * n
    j_off = joint_zero_offset_deg if joint_zero_offset_deg is not None else [0.0] * n
    m_rat = master_gear_ratios if master_gear_ratios is not None else [1.0] * n

    master_deltas: List[float] = []
    slave_j_homes: List[float] = []
    slave_j_unclamped: List[float] = []
    slave_j_clamped: List[float] = []
    servo_unclamped: List[float] = []
    servo_clamped: List[float] = []
    clamped_flags: List[bool] = []
    sat_reasons: List[str] = []
    workspaces: List[JointWorkspace] = []

    for i in range(n):
        if gear_ratios[i] is None or not math.isfinite(float(gear_ratios[i])) or float(gear_ratios[i]) <= 1e-6:
            raise ValueError(
                f'Unconfirmed or invalid transmission ratio for {joint_names[i]} ({gear_ratios[i]!r}): '
                f'physical mapping blocked until gear ratio is confirmed!'
            )
        r_slave = abs(float(gear_ratios[i]))
        r_master = abs(float(m_rat[i])) if abs(float(m_rat[i])) > 1e-6 else 1.0
        tdir = 1.0 if float(transmission_directions[i]) >= 0.0 else -1.0

        ws = compute_joint_workspace(
            joint_name=joint_names[i],
            servo_home_deg=servo_home_deg[i],
            servo_mech_min_deg=servo_mech_min_deg[i],
            servo_mech_max_deg=servo_mech_max_deg[i],
            envelope_half_servo_deg=envelope_half_servo_deg[i],
            gear_ratio=r_slave,
            transmission_direction=tdir,
        )
        workspaces.append(ws)

        # Slave robot articulation HOME angle (deg)
        j_home = tdir * (servo_home_deg[i] - z_ref[i]) / r_slave + j_off[i]
        slave_j_homes.append(j_home)

        m_delta = float(master_rel_pot_deg[i]) / r_master
        master_deltas.append(m_delta)

        # Requested Slave articulation target (unclamped)
        j_req_raw = j_home + float(directions[i]) * float(motion_scales[i]) * m_delta
        slave_j_unclamped.append(j_req_raw)

        # Convert articulation displacement -> MG996R servo shaft target (applied ONCE!)
        s_req_raw = servo_home_deg[i] + tdir * r_slave * (j_req_raw - j_home)
        servo_unclamped.append(s_req_raw)

        # Per-joint Master ADC rail saturation: hold ONLY this joint at its last valid target
        if (master_sat_mask & (1 << i)) != 0:
            held_s = (
                float(prev_valid_servo_targets_deg[i])
                if (prev_valid_servo_targets_deg is not None and math.isfinite(prev_valid_servo_targets_deg[i]))
                else servo_home_deg[i]
            )
            held_s = max(ws.eff_servo_min_deg, min(ws.eff_servo_max_deg, held_s))
            held_j = tdir * (held_s - z_ref[i]) / r_slave + j_off[i]
            servo_clamped.append(held_s)
            slave_j_clamped.append(held_j)
            clamped_flags.append(True)
            j_label = joint_names[i].replace('joint_', 'J')
            sat_reasons.append(f'MASTER_ADC_SATURATED_{j_label}')
            continue

        # Enforce BOTH permanent mechanical stops and temporary commissioning envelope,
        # explicitly distinguishing which limit triggered!
        env_lo = servo_home_deg[i] - abs(envelope_half_servo_deg[i])
        env_hi = servo_home_deg[i] + abs(envelope_half_servo_deg[i])
        mech_lo = servo_mech_min_deg[i]
        mech_hi = servo_mech_max_deg[i]

        if ws.eff_servo_min_deg > ws.eff_servo_max_deg:
            val_s = servo_home_deg[i]
            reason = 'INVALID_LIMIT_WINDOW'
            is_clamped = True
        elif s_req_raw < ws.eff_servo_min_deg - 1e-6:
            val_s = ws.eff_servo_min_deg
            is_clamped = True
            reason = 'SERVO_MECH_MIN' if mech_lo >= env_lo else 'COMMISSIONING_ENVELOPE_MIN'
        elif s_req_raw > ws.eff_servo_max_deg + 1e-6:
            val_s = ws.eff_servo_max_deg
            is_clamped = True
            reason = 'SERVO_MECH_MAX' if mech_hi <= env_hi else 'COMMISSIONING_ENVELOPE_MAX'
        else:
            val_s = s_req_raw
            is_clamped = False
            reason = 'NONE'

        val_j = tdir * (val_s - z_ref[i]) / r_slave + j_off[i]
        servo_clamped.append(val_s)
        slave_j_clamped.append(val_j)
        clamped_flags.append(is_clamped)
        sat_reasons.append(reason)

    return JointMappingResult(
        master_joint_delta_deg=master_deltas,
        slave_joint_home_deg=slave_j_homes,
        slave_joint_target_unclamped_deg=slave_j_unclamped,
        slave_joint_target_clamped_deg=slave_j_clamped,
        servo_target_unclamped_deg=servo_unclamped,
        servo_target_clamped_deg=servo_clamped,
        clamped=clamped_flags,
        saturation_reasons=sat_reasons,
        workspaces=workspaces,
    )


def compute_relative_slave_targets_deg(
    master_rel_deg: List[float],
    slave_home_deg: List[float],
    directions: List[float],
    scales: List[float],
    mech_min_deg: List[float],
    mech_max_deg: List[float],
    envelope_half_deg: List[float],
    gear_ratios: Optional[List[float]] = None,
    transmission_directions: Optional[List[float]] = None,
) -> Tuple[List[float], List[bool]]:
    """Backward-compatible wrapper around compute_joint_space_mapping()."""
    res = compute_joint_space_mapping(
        master_rel_pot_deg=master_rel_deg,
        servo_home_deg=slave_home_deg,
        directions=directions,
        motion_scales=scales,
        gear_ratios=gear_ratios if gear_ratios is not None else [1.0, 1.0, 1.0],
        transmission_directions=transmission_directions if transmission_directions is not None else [1.0, 1.0, 1.0],
        servo_mech_min_deg=mech_min_deg,
        servo_mech_max_deg=mech_max_deg,
        envelope_half_servo_deg=envelope_half_deg,
    )
    return res.servo_target_clamped_deg, res.clamped


def apply_hysteresis_deadband(
    raw_deltas_deg: List[float],
    latched_deltas_deg: List[float],
    deadband_deg: float,
) -> List[float]:
    """Smooth per-joint hysteresis deadband (zero rest oscillation, zero step-jump on exit).

    - When |raw - latched| <= deadband_deg: holds latched value completely frozen (0.000 deg jitter).
    - When |raw - latched| >  deadband_deg: drags latched smoothly along raw +/- deadband_deg
      (continuous C0 tracking with ZERO staircase jumps!).
    """
    db = max(0.0, float(deadband_deg))
    if db <= 1e-6:
        return [float(v) for v in raw_deltas_deg]
    out: List[float] = []
    for raw_v, lat_v in zip(raw_deltas_deg, latched_deltas_deg):
        diff = float(raw_v) - float(lat_v)
        if abs(diff) <= db:
            out.append(float(lat_v))
        elif diff > db:
            out.append(float(raw_v) - db)
        else:
            out.append(float(raw_v) + db)
    return out


class PhysicalTeleopMapper(Node):
    """Maps physical 3-DOF Master articulation deltas to physical 3-DOF Slave servo targets safely."""

    def __init__(self, **kwargs) -> None:
        super().__init__('physical_teleop_mapper', **kwargs)

        self.declare_parameter('joint_calibration_file', '')
        self.declare_parameter('control_rate_hz', 50.0)
        self.declare_parameter('dashboard_sync_rate_hz', 20.0)
        self.declare_parameter('default_command_source', 'NONE')
        self.declare_parameter('commissioning_envelope_deg', [45.0, 60.0, 60.0])
        self.declare_parameter('active_joint_mask', 7)
        self.declare_parameter('default_speed_profile', 'NORMAL_TEST')
        self.declare_parameter('master_deadband_deg', 1.0)
        self.declare_parameter('master_stale_timeout_ms', 600)
        self.declare_parameter('publish_gazebo_joint_states_sync', False)

        self._rate_hz = max(10.0, float(self.get_parameter('control_rate_hz').value))
        self._twin_hz = max(1.0, float(self.get_parameter('dashboard_sync_rate_hz').value))
        self._cmd_source = str(self.get_parameter('default_command_source').value).upper()
        if self._cmd_source not in VALID_COMMAND_SOURCES:
            self._cmd_source = 'NONE'
        self._envelope = [float(v) for v in self.get_parameter('commissioning_envelope_deg').value]
        self._active_mask = int(self.get_parameter('active_joint_mask').value) & 0x07
        self._master_deadband_deg = max(0.0, float(self.get_parameter('master_deadband_deg').value))
        self._master_timeout_s = float(self.get_parameter('master_stale_timeout_ms').value) / 1000.0
        self._pub_gz_sync = bool(self.get_parameter('publish_gazebo_joint_states_sync').value)

        prof_name = str(self.get_parameter('default_speed_profile').value).upper()
        self._profile_id = int(getattr(SpeedProfileId, prof_name, SpeedProfileId.COMMISSIONING))

        self._cal_cfg = self._load_calibration_yaml(
            str(self.get_parameter('joint_calibration_file').value)
        )
        (
            self._directions,
            self._scales,
            self._gear_ratios,
            self._trans_dirs,
            self._master_ratios,
            self._mech_min,
            self._mech_max,
            self._servo_zero_ref,
            self._joint_zero_off,
        ) = self._extract_mapping_params()

        rt_qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.RELIABLE)
        status_qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=10, reliability=ReliabilityPolicy.RELIABLE)

        self._cmd_pub = self.create_publisher(String, '/physical_slave/command_deg', rt_qos)
        self._diag_pub = self.create_publisher(String, '/commissioning/mapping_diagnostics', rt_qos)
        self._joint_fb_pub = self.create_publisher(JointFeedbackState, '/teleop/joint_feedback', rt_qos)
        self._twin_pub = self.create_publisher(String, '/physical_twin/telemetry', status_qos)
        self._gz_js_pub = self.create_publisher(JointState, '/joint_states', rt_qos) if self._pub_gz_sync else None

        self.create_subscription(String, '/physical_master/telemetry', self._on_master_telem, rt_qos)
        self.create_subscription(String, '/physical_slave/telemetry', self._on_slave_telem, rt_qos)
        self.create_subscription(String, '/hardware/safety_state_detail', self._on_safety_detail, status_qos)
        self.create_subscription(String, '/commissioning/single_joint_target_deg', self._on_single_joint_target, rt_qos)
        self.create_subscription(String, '/commissioning/set_command_source', self._on_set_command_source, status_qos)

        self._master_telem: Optional[Dict[str, Any]] = None
        self._master_rx_mono: float = 0.0
        self._slave_telem: Optional[Dict[str, Any]] = None
        self._slave_rx_mono: float = 0.0
        self._safety_detail: Dict[str, Any] = {}
        self._single_joint_target: Optional[Dict[str, Any]] = None
        self._single_joint_mono: float = 0.0
        self._last_targets_deg: Optional[List[float]] = None
        self._latched_master_deg: List[float] = [0.0, 0.0, 0.0]
        self._last_clamped: List[bool] = [False, False, False]
        self._last_sat_reasons: List[str] = ['NONE', 'NONE', 'NONE']
        self._last_warn_mono: float = 0.0
        self._workspace_logged: bool = False
        self._twin_seq: int = 0
        self._cmd_tx_seq: int = 0

        self.create_timer(1.0 / self._rate_hz, self._on_control_tick)
        self.create_timer(1.0 / self._twin_hz, self._on_twin_tick)

        self.get_logger().info(
            f'PhysicalTeleopMapper ready @ {self._rate_hz:.1f} Hz | source={self._cmd_source} '
            f'| gear_ratios={self._gear_ratios} | trans_dirs={self._trans_dirs} '
            f'| dirs={self._directions} | motion_scales={self._scales} | servo_envelope={self._envelope} deg'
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
                    return yaml.safe_load(f) or {}
            except Exception:
                pass
        return {}

    def _extract_mapping_params(
        self,
    ) -> Tuple[
        List[float], List[float], List[float], List[float], List[float],
        List[float], List[float], List[float], List[float]
    ]:
        m_joints = self._cal_cfg.get('master_potentiometers', {}).get('joints', {})
        s_joints = self._cal_cfg.get('slave_servos', {}).get('joints', {})
        dirs, scales, ratios, tdirs, mratios, mmin, mmax, zref, joff = (
            [], [], [], [], [], [], [], [], []
        )
        for j in ACTIVE_JOINTS:
            mj = m_joints.get(j, {}) if isinstance(m_joints, dict) else {}
            sj = s_joints.get(j, {}) if isinstance(s_joints, dict) else {}
            dirs.append(float(mj.get('direction', 1.0)) * float(sj.get('rotation_direction', 1.0)))
            scales.append(float(mj.get('motion_scale', mj.get('scale', 1.0))))
            ratios.append(float(sj.get('transmission_ratio', 1.0)))
            tdirs.append(float(sj.get('servo_to_joint_sign', 1.0)))
            mratios.append(float(mj.get('master_transmission_ratio', 1.0)))
            mmin.append(float(sj.get('servo_mech_min_deg', 15.0)))
            mmax.append(float(sj.get('servo_mech_max_deg', 165.0)))
            zref.append(float(sj.get('servo_zero_ref_deg', 90.0)))
            joff.append(float(sj.get('joint_zero_offset_deg', 0.0)))
        return dirs, scales, ratios, tdirs, mratios, mmin, mmax, zref, joff

    def _on_master_telem(self, msg: String) -> None:
        try:
            self._master_telem = json.loads(msg.data)
            self._master_rx_mono = time.monotonic()
        except Exception:
            pass

    def _on_slave_telem(self, msg: String) -> None:
        try:
            self._slave_telem = json.loads(msg.data)
            self._slave_rx_mono = time.monotonic()
        except Exception:
            pass

    def _on_safety_detail(self, msg: String) -> None:
        try:
            self._safety_detail = json.loads(msg.data)
            if 'command_source' in self._safety_detail:
                src = str(self._safety_detail['command_source']).upper()
                if src in VALID_COMMAND_SOURCES:
                    self._cmd_source = src
            if 'active_joint_mask' in self._safety_detail:
                self._active_mask = int(self._safety_detail['active_joint_mask']) & 0x07
            if 'profile_id' in self._safety_detail:
                self._profile_id = int(self._safety_detail['profile_id'])
        except Exception:
            pass

    def _on_single_joint_target(self, msg: String) -> None:
        try:
            self._single_joint_target = json.loads(msg.data)
            self._single_joint_mono = time.monotonic()
        except Exception:
            pass

    def _on_set_command_source(self, msg: String) -> None:
        src = msg.data.strip().upper()
        if src in VALID_COMMAND_SOURCES:
            self._cmd_source = src
            self.get_logger().info(f'Command source switched to: {self._cmd_source}')
        else:
            self.get_logger().warn(f'Rejected invalid command source "{src}" (allowed: {VALID_COMMAND_SOURCES})')

    def _publish_mapping_diag(
        self,
        res: JointMappingResult,
        status: str,
        cmd_age_ms: float,
        master_sat_mask: int,
    ) -> None:
        diag = {
            'wall_time_s': round(time.time(), 6),
            'cmd_tx_seq': self._cmd_tx_seq,
            'status': status,
            'command_source': self._cmd_source,
            'active_mask': self._active_mask,
            'profile_id': self._profile_id,
            'cmd_age_ms': round(cmd_age_ms, 2),
            'master_sat_mask': master_sat_mask,
            'gear_ratios': self._gear_ratios,
            'motion_scales': self._scales,
            'directions': self._directions,
            'transmission_directions': self._trans_dirs,
            'master_joint_delta_deg': [round(v, 3) for v in res.master_joint_delta_deg],
            'slave_joint_home_deg': [round(v, 3) for v in res.slave_joint_home_deg],
            'slave_joint_target_unclamped_deg': [round(v, 3) for v in res.slave_joint_target_unclamped_deg],
            'slave_joint_target_clamped_deg': [round(v, 3) for v in res.slave_joint_target_clamped_deg],
            'servo_target_unclamped_deg': [round(v, 3) for v in res.servo_target_unclamped_deg],
            'servo_target_clamped_deg': [round(v, 3) for v in res.servo_target_clamped_deg],
            'clamped': res.clamped,
            'saturation_reasons': res.saturation_reasons,
            'workspace': [
                {
                    'joint': w.joint_name,
                    'servo_home_deg': round(w.servo_home_deg, 2),
                    'avail_servo_mech_deg': [round(w.avail_neg_servo_mech_deg, 2), round(w.avail_pos_servo_mech_deg, 2)],
                    'avail_joint_mech_deg': [round(w.avail_neg_joint_mech_deg, 2), round(w.avail_pos_joint_mech_deg, 2)],
                    'avail_joint_eff_deg': [round(w.avail_neg_joint_eff_deg, 2), round(w.avail_pos_joint_eff_deg, 2)],
                }
                for w in res.workspaces
            ],
        }
        m = String()
        m.data = json.dumps(diag)
        self._diag_pub.publish(m)

    def _on_control_tick(self) -> None:
        now_m = time.monotonic()
        st = self._slave_telem
        if st is None:
            return

        slave_state = int(st.get('state_id', int(SafetyStateId.DISARMED)))
        home_raw = st.get('slave_home_deg', [None, None, None])
        has_home = all(v is not None and math.isfinite(float(v)) for v in home_raw)

        # Publish combined JointFeedbackState (strictly ROBOT ARTICULATION radians, 3 active joints!)
        jfb = JointFeedbackState()
        jfb.header.stamp = self.get_clock().now().to_msg()
        jfb.joint_names = list(ACTIVE_JOINTS)
        if self._master_telem is not None and (now_m - self._master_rx_mono) <= self._master_timeout_s:
            jfb.master_measured_positions = [float(v) for v in self._master_telem.get('rel_rad', [])]
            jfb.has_master_feedback = len(jfb.master_measured_positions) == 3
        else:
            jfb.master_measured_positions = []
            jfb.has_master_feedback = False

        if st.get('has_valid_feedback', False):
            jfb.follower_measured_positions = [float(v) for v in st['robot_meas_rad']]
            jfb.has_follower_physical_feedback = True
        else:
            jfb.follower_measured_positions = []
            jfb.has_follower_physical_feedback = False

        set_rad = st.get('robot_setpoint_rad', [None, None, None])
        if all(v is not None for v in set_rad):
            jfb.follower_estimated_positions = [float(v) for v in set_rad]
        if self._last_targets_deg is not None:
            # Convert clamped servo shaft target -> robot articulation radians (NEVER raw shaft rad!)
            jfb.follower_commanded_positions = [
                servo_deg_to_robot_rad(
                    self._last_targets_deg[i],
                    self._trans_dirs[i],
                    self._gear_ratios[i],
                    self._servo_zero_ref[i],
                    self._joint_zero_off[i],
                )
                for i in range(3)
            ]
        self._joint_fb_pub.publish(jfb)

        # Log available articulation workspace once HOME is captured (Section 9)
        if has_home and not self._workspace_logged:
            slave_home_tmp = [float(v) for v in home_raw]
            lines = ['Available articulation workspace from captured physical HOME:']
            for i in range(3):
                ws = compute_joint_workspace(
                    ACTIVE_JOINTS[i],
                    slave_home_tmp[i],
                    self._mech_min[i],
                    self._mech_max[i],
                    self._envelope[i],
                    self._gear_ratios[i],
                    self._trans_dirs[i],
                )
                lines.append(
                    f'  {ws.joint_name} (R={ws.gear_ratio:.1f}:1, home={ws.servo_home_deg:.1f} deg): '
                    f'servo_mech=[{ws.avail_neg_servo_mech_deg:+.1f}, {ws.avail_pos_servo_mech_deg:+.1f}] deg | '
                    f'joint_mech=[{ws.avail_neg_joint_mech_deg:+.1f}, {ws.avail_pos_joint_mech_deg:+.1f}] deg | '
                    f'joint_eff_env=[{ws.avail_neg_joint_eff_deg:+.1f}, {ws.avail_pos_joint_eff_deg:+.1f}] deg'
                )
            self.get_logger().info('\n'.join(lines))
            self._workspace_logged = True
        elif not has_home:
            self._workspace_logged = False

        # Emit physical Slave targets ONLY when Slave is in TELEOPERATION and authorized
        if slave_state != int(SafetyStateId.TELEOPERATION) or not has_home:
            self._latched_master_deg = [0.0, 0.0, 0.0]
            return
        slave_home = [float(v) for v in home_raw]

        if self._cmd_source == 'PHYSICAL_TELEOP':
            mt = self._master_telem
            if mt is None:
                return
            cmd_age_ms = (now_m - self._master_rx_mono) * 1000.0
            if (now_m - self._master_rx_mono) > self._master_timeout_s:
                return
            if not mt.get('cal_valid', False):
                return
            sat_mask = int(mt.get('sat_mask', 0)) & 0x07
            # Only halt ALL joints if EVERY active joint is simultaneously saturated!
            if self._active_mask != 0 and (sat_mask & self._active_mask) == self._active_mask:
                if (now_m - self._last_warn_mono) > 1.0:
                    self.get_logger().warn(
                        f'ALL active Master joints ADC-saturated (sat_mask=0x{sat_mask:02X}); withholding command!'
                    )
                    self._last_warn_mono = now_m
                return

            master_rel_raw = [float(v) for v in mt['rel_deg']]
            self._latched_master_deg = apply_hysteresis_deadband(
                master_rel_raw, self._latched_master_deg, self._master_deadband_deg
            )
            master_rel = self._latched_master_deg
            res = compute_joint_space_mapping(
                master_rel_pot_deg=master_rel,
                servo_home_deg=slave_home,
                directions=self._directions,
                motion_scales=self._scales,
                gear_ratios=self._gear_ratios,
                transmission_directions=self._trans_dirs,
                servo_mech_min_deg=self._mech_min,
                servo_mech_max_deg=self._mech_max,
                envelope_half_servo_deg=self._envelope,
                servo_zero_ref_deg=self._servo_zero_ref,
                joint_zero_offset_deg=self._joint_zero_off,
                master_gear_ratios=self._master_ratios,
                master_sat_mask=sat_mask,
                prev_valid_servo_targets_deg=self._last_targets_deg,
            )

            # Explicitly log saturation transitions / active clamping (rate-limited to 1 Hz)
            if any(res.clamped) and (
                res.saturation_reasons != self._last_sat_reasons or (now_m - self._last_warn_mono) > 2.0
            ):
                active_sats = [
                    f'{ACTIVE_JOINTS[i]}={res.saturation_reasons[i]} '
                    f'(req_s={res.servo_target_unclamped_deg[i]:.1f}->clamped={res.servo_target_clamped_deg[i]:.1f} deg)'
                    for i in range(3) if res.clamped[i]
                ]
                self.get_logger().warn('Mapping saturation active: ' + ', '.join(active_sats))
                self._last_warn_mono = now_m

            self._last_targets_deg = res.servo_target_clamped_deg
            self._last_clamped = res.clamped
            self._last_sat_reasons = res.saturation_reasons
            self._cmd_tx_seq += 1

            self._publish_mapping_diag(
                res,
                status='SATURATED' if any(res.clamped) else 'OK',
                cmd_age_ms=cmd_age_ms,
                master_sat_mask=sat_mask,
            )

            cmd_msg = String()
            cmd_msg.data = json.dumps({
                'source': 'PHYSICAL_TELEOP',
                'active_mask': self._active_mask,
                'targets_deg': res.servo_target_clamped_deg,
                'profile_id': self._profile_id,
                'control_mode': 0,  # Mode A: POSITION_WITH_FEEDBACK
            })
            self._cmd_pub.publish(cmd_msg)

        elif self._cmd_source == 'SINGLE_JOINT_TEST':
            sjt = self._single_joint_target
            if sjt is None or (now_m - self._single_joint_mono) > 0.5:
                return
            raw_targets = [float(v) for v in sjt.get('targets_deg', slave_home)]
            mask = int(sjt.get('active_mask', 0)) & self._active_mask
            targets: List[float] = []
            clamped = []
            for i in range(3):
                lo = max(self._mech_min[i], slave_home[i] - self._envelope[i])
                hi = min(self._mech_max[i], slave_home[i] + self._envelope[i])
                val = max(lo, min(hi, raw_targets[i]))
                targets.append(val)
                clamped.append(abs(val - raw_targets[i]) > 1e-6)
            self._last_targets_deg = targets
            self._last_clamped = clamped
            cmd_msg = String()
            cmd_msg.data = json.dumps({
                'source': 'SINGLE_JOINT_TEST',
                'active_mask': mask,
                'targets_deg': targets,
                'profile_id': self._profile_id,
                'control_mode': 0,
            })
            self._cmd_pub.publish(cmd_msg)

    def _on_twin_tick(self) -> None:
        """20 Hz Read-Only Digital Twin & Dashboard Synchronization Frame (Section 14 & 18)."""
        st = self._slave_telem
        if st is None or not st.get('has_valid_feedback', False):
            return

        self._twin_seq += 1
        now_ns = time.time_ns()
        ros_ns = self.get_clock().now().nanoseconds

        # Strictly publish ONLY measured robot articulation angles for J1, J2, J3 (never raw shaft!)
        twin_frame = {
            'message_type': 'physical_robot_telemetry_frame',
            'source': 'surgisuture_physical_3dof_bridge',
            'architecture_mode': 'HARDWARE_MASTER_TO_PHYSICAL_SLAVE_3DOF',
            'dashboard_read_only': True,
            'sequence_number': self._twin_seq,
            'timestamp': {
                'wall_time_ns': now_ns,
                'ros_time_ns': ros_ns,
                'esp32_slave_us': st.get('esp_us', 0),
                'esp32_master_us': self._master_telem.get('esp_us', 0) if self._master_telem else 0,
            },
            'angular_unit': 'rad',
            'active_joint_names': ACTIVE_JOINTS,
            'inactive_joint_names': ['joint_4', 'joint_5', 'joint_6', 'gripper'],
            'gear_ratios': self._gear_ratios,
            'joint_positions': {
                'master_relative_rad': self._master_telem.get('rel_rad', []) if self._master_telem else [],
                'slave_measured_physical_rad': st.get('robot_meas_rad', []),
                'slave_setpoint_rad': st.get('robot_setpoint_rad', []),
                'slave_measured_vel_rad_s': st.get('robot_vel_rad_s', []),
                'tracking_error_deg': st.get('tracking_error_deg', []),
                'total_following_error_deg': st.get('total_following_error_deg', []),
            },
            'system_status': {
                'safety_state': st.get('state_name', 'UNKNOWN'),
                'command_source': self._cmd_source,
                'armed_mask': st.get('armed_mask', 0),
                'active_faults': st.get('active_faults', []),
                'clamped_joints': self._last_clamped,
                'saturation_reasons': self._last_sat_reasons,
            },
            'data_valid': True,
        }
        msg = String()
        msg.data = json.dumps(twin_frame)
        self._twin_pub.publish(msg)

        if self._gz_js_pub is not None:
            js = JointState()
            js.header.stamp = self.get_clock().now().to_msg()
            js.name = list(ACTIVE_JOINTS)
            js.position = [float(v) for v in st['robot_meas_rad']]
            js.velocity = [float(v) for v in st['robot_vel_rad_s']]
            self._gz_js_pub.publish(js)


def main(args: Optional[List[str]] = None) -> None:
    rclpy.init(args=args)
    node = PhysicalTeleopMapper()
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
