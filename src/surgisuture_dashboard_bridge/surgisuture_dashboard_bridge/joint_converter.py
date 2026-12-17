"""Joint coordinate conversion adapter for SURGISUTURE AI Digital Twin synchronization.

Explicitly separates three coordinate frames and guarantees gearbox reduction is
NEVER applied twice:
  1. Servo shaft angle (`theta_servo_measured`, deg): raw filtered MG996R analog feedback.
  2. Robot articulation / URDF joint angle (`q_robot`, deg or rad):
         q_robot = q_robot_home + direction * (theta_servo_measured - theta_servo_home) / gear_ratio
     Confirmed CAD mechanical reduction ratios (from joint_calibration.yaml / joint_limits.yaml):
       - J1: 1:1 (direct drive)
       - J2: 4:1 (planetary 20T/60T)
       - J3: 7:1 (planetary 12T/72T)
  3. Dashboard Digital Twin ordered 6-DOF array (`joints_deg`, length 6):
     Applies optional Dashboard URDF sign/offset alignment and populates inactive
     joints J4, J5, J6 with explicitly tagged static visualization references.

Strict honesty invariants:
  - Uses ONLY physical Slave analog feedback (`servo_meas_deg` / `/physical_slave/joint_states`).
  - NEVER uses Master positions or requested Slave commands as physical feedback.
  - NEVER fabricates valid readings when feedback is NaN, Inf, or invalid.
  - Clearly distinguishes physically active joints [J1, J2, J3] from static inactive
    visualization joints [J4, J5, J6] in diagnostics metadata.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import math
import os
from typing import Any, Dict, List, Optional, Sequence
import yaml

ACTIVE_PHYSICAL_JOINTS: List[str] = ['joint_1', 'joint_2', 'joint_3']
CANONICAL_4DOF_JOINTS: List[str] = ['joint_1', 'joint_2', 'joint_3', 'joint_6']
REMOVED_LEGACY_JOINTS: List[str] = ['joint_4', 'joint_5']
ALL_ROBOT_JOINTS: List[str] = ['joint_1', 'joint_2', 'joint_3', 'joint_4', 'joint_5', 'joint_6']
DEFAULT_GEAR_RATIOS: Dict[str, float] = {
    'joint_1': 1.0,  # Direct drive
    'joint_2': 4.0,  # Planetary 20T/60T (confirmed)
    'joint_3': 7.0,  # Planetary 12T/72T (CAD verified)
}


@dataclass(frozen=True)
class JointCalibrationEntry:
    """Single-joint mechanical calibration parameters."""

    joint_name: str
    gear_ratio: float
    direction: float               # servo_to_joint_sign (+1 or -1)
    servo_zero_ref_deg: float      # theta_servo_home in calibration_ref mode
    joint_zero_offset_deg: float   # q_robot_home (deg)
    urdf_min_deg: float
    urdf_max_deg: float
    active: bool = True
    gravity_loaded: bool = False


@dataclass
class ConvertedTwinState:
    """Validated Digital Twin state with explicit provenance metadata."""

    joints_deg: List[float]              # Exactly 6 ordered articulation angles (deg)
    joints_rad: List[float]              # Exactly 6 ordered articulation angles (rad)
    joint_order: List[str]               # Ordered 6 joint names
    gripper: float                       # [0.0, 1.0]
    suture_progress: float               # [0.0, 9.0]
    is_physical_measurement: List[bool]  # Length 6: True for J1-J3 in physical mode, False for J4-J6
    gripper_is_measured: bool
    suture_progress_is_measured: bool
    source_kind: str                     # 'physical_servo_feedback' | 'physical_urdf_joint_state' | 'simulation_joint_state'
    crosscheck_max_diff_deg: Optional[float] = None
    warnings: List[str] = field(default_factory=list)
    # Native 4-DOF projection [J1, J2, J3, J6] & explicit provenance (J4, J5 permanently removed)
    joints_4dof_names: List[str] = field(default_factory=lambda: ['J1', 'J2', 'J3', 'J6'])
    joints_4dof_deg: List[float] = field(default_factory=lambda: [0.0, 0.0, 0.0, 0.0])
    joints_4dof_is_physical: List[bool] = field(default_factory=lambda: [False, False, False, False])
    gripper_source: str = 'unavailable'
    static_placeholder_joints: List[str] = field(default_factory=lambda: ['joint_4', 'joint_5'])


def load_joint_calibration_entries(yaml_path: str = '') -> Dict[str, JointCalibrationEntry]:
    """Load J1, J2, J3 mechanical transmission & calibration parameters from joint_calibration.yaml."""
    candidate = yaml_path.strip()
    if not candidate:
        try:
            from ament_index_python.packages import get_package_share_directory
            share = get_package_share_directory('surgisuture_bringup')
            candidate = os.path.join(share, 'config', 'joint_calibration.yaml')
        except Exception:
            candidate = ''

    raw: Dict[str, Any] = {}
    if candidate and os.path.exists(candidate):
        with open(candidate, 'r', encoding='utf-8') as f:
            raw = yaml.safe_load(f) or {}

    s_joints = raw.get('slave_servos', {}).get('joints', {})
    entries: Dict[str, JointCalibrationEntry] = {}
    for jname in ACTIVE_PHYSICAL_JOINTS:
        jcfg = s_joints.get(jname, {}) if isinstance(s_joints, dict) else {}
        ratio = float(jcfg.get('transmission_ratio', DEFAULT_GEAR_RATIOS[jname]))
        if abs(ratio) <= 1e-6:
            raise ValueError(f'Invalid zero gear_ratio for {jname}')
        entries[jname] = JointCalibrationEntry(
            joint_name=jname,
            gear_ratio=ratio,
            direction=float(jcfg.get('servo_to_joint_sign', 1.0)),
            servo_zero_ref_deg=float(jcfg.get('servo_zero_ref_deg', 90.0)),
            joint_zero_offset_deg=float(jcfg.get('joint_zero_offset_deg', 0.0)),
            urdf_min_deg=math.degrees(float(jcfg.get('urdf_min_rad', -math.pi / 2.0))),
            urdf_max_deg=math.degrees(float(jcfg.get('urdf_max_rad', math.pi / 2.0))),
            active=bool(jcfg.get('active', True)),
            gravity_loaded=bool(jcfg.get('gravity_loaded', jname in ('joint_2', 'joint_3'))),
        )
    # Load J6 ONLY when its physical transmission_ratio is explicitly confirmed (non-null, > 0)
    j6_cfg = s_joints.get('joint_6', {}) if isinstance(s_joints, dict) else {}
    j6_ratio_raw = j6_cfg.get('transmission_ratio') if isinstance(j6_cfg, dict) else None
    if j6_ratio_raw is not None:
        j6_ratio = float(j6_ratio_raw)
        if math.isfinite(j6_ratio) and abs(j6_ratio) > 1e-6:
            entries['joint_6'] = JointCalibrationEntry(
                joint_name='joint_6',
                gear_ratio=j6_ratio,
                direction=float(j6_cfg.get('servo_to_joint_sign', 1.0)),
                servo_zero_ref_deg=float(j6_cfg.get('servo_zero_ref_deg', 90.0)),
                joint_zero_offset_deg=float(j6_cfg.get('joint_zero_offset_deg', 0.0)),
                urdf_min_deg=math.degrees(float(j6_cfg.get('urdf_min_rad', -math.pi / 2.0))),
                urdf_max_deg=math.degrees(float(j6_cfg.get('urdf_max_rad', math.pi / 2.0))),
                active=bool(j6_cfg.get('active', False)),
                gravity_loaded=False,
            )
    return entries


def servo_shaft_to_robot_deg(
    theta_servo_measured_deg: float,
    theta_servo_home_deg: float,
    gear_ratio: float,
    direction: float = 1.0,
    q_robot_home_deg: float = 0.0,
) -> float:
    """Linear mechanical transmission transform:
        q_robot = q_robot_home + direction * (theta_servo_measured - theta_servo_home) / gear_ratio
    """
    if not (math.isfinite(theta_servo_measured_deg) and math.isfinite(theta_servo_home_deg)):
        raise ValueError('Servo angle and home angle must be finite')
    if abs(gear_ratio) <= 1e-6:
        raise ValueError(f'gear_ratio must be non-zero, got {gear_ratio}')
    return float(q_robot_home_deg) + float(direction) * (
        float(theta_servo_measured_deg) - float(theta_servo_home_deg)
    ) / float(gear_ratio)


def derive_arm_state_label(
    robot_mode: str,
    safety_state_name: Optional[str] = None,
    command_source: Optional[str] = None,
    software_estop: bool = False,
    hardware_estop: bool = False,
    active_faults: Optional[Sequence[str]] = None,
    data_stale: bool = False,
    mission_stage_name: Optional[str] = None,
) -> str:
    """Return an honest, accurate arm_state_label reflecting actual robot execution status.

    NEVER reports an active suture point during physical 3-DOF Master-Slave commissioning.
    """
    if hardware_estop:
        return "Arrêt d'urgence matériel actif"
    if software_estop or (safety_state_name == 'ESTOP'):
        return "Arrêt d'urgence logiciel actif"
    if data_stale:
        return 'Télémétrie obsolète — dernière pose conservée'
    if active_faults or (safety_state_name == 'FAULT'):
        return 'Défaut matériel détecté'

    if robot_mode == 'simulation':
        if mission_stage_name:
            return f'Simulation Gazebo — {mission_stage_name}'
        return 'Simulation Gazebo — Prêt'

    # Physical commissioning labels (never claim active suturing during commissioning!)
    dof_tag = '4-DOF' if robot_mode == 'physical_4dof' else '3-DOF'
    state_map = {
        'BOOT': f'Commissioning {dof_tag} — Initialisation',
        'HARDWARE_CHECK': f'Commissioning {dof_tag} — Vérification matérielle',
        'DISARMED': f'Commissioning {dof_tag} — Désarmé',
        'READ_CURRENT_POSE': f'Commissioning {dof_tag} — Lecture pose passive',
        'CALIBRATION': f'Commissioning {dof_tag} — Calibration',
        'HOME_CAPTURED': f'Commissioning {dof_tag} — HOME capturé',
        'WAIT_FOR_ARMING': f"Commissioning {dof_tag} — En attente d'armement",
        'ARMING': f'Commissioning {dof_tag} — Armement en cours',
        'READY': f'Commissioning {dof_tag} — Armé (prêt)',
        'TELEOPERATION': (
            f'Commissioning {dof_tag} — Test axe individuel'
            if command_source == 'SINGLE_JOINT_TEST'
            else f'Commissioning {dof_tag} — Téléopération Maître-Esclave'
        ),
        'PAUSED': f'Commissioning {dof_tag} — En pause (maintien pose)',
    }
    if safety_state_name and safety_state_name in state_map:
        return state_map[safety_state_name]
    return f'Commissioning {dof_tag} — Surveillance passive'


class JointCoordinateConverter:
    """Converts physical servo feedback or URDF JointStates into Dashboard 6-DOF joints_deg."""

    def __init__(
        self,
        calibration: Dict[str, JointCalibrationEntry],
        dashboard_joint_order: Optional[Sequence[str]] = None,
        inactive_joints_deg: Sequence[float] = (0.0, 0.0, 0.0),
        dashboard_joint_directions: Sequence[float] = (1.0, 1.0, 1.0, 1.0, 1.0, 1.0),
        dashboard_joint_offsets_deg: Sequence[float] = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
        home_reference_mode: str = 'calibration_ref',
        neutral_gripper_value: float = 0.0,
        neutral_suture_progress: float = 0.0,
    ) -> None:
        self.calibration = dict(calibration)
        self.joint_order = list(dashboard_joint_order or ALL_ROBOT_JOINTS)
        if len(self.joint_order) != 6 or set(self.joint_order) != set(ALL_ROBOT_JOINTS):
            raise ValueError(f'dashboard_joint_order must be a permutation of {ALL_ROBOT_JOINTS}')
        if len(inactive_joints_deg) != 3:
            raise ValueError('inactive_joints_deg must have 3 elements for joint_4, joint_5, joint_6')
        self.inactive_ref_map: Dict[str, float] = {
            'joint_4': float(inactive_joints_deg[0]),
            'joint_5': float(inactive_joints_deg[1]),
            'joint_6': float(inactive_joints_deg[2]),
        }
        self.dashboard_directions = [float(v) for v in dashboard_joint_directions]
        self.dashboard_offsets_deg = [float(v) for v in dashboard_joint_offsets_deg]
        self.home_reference_mode = home_reference_mode
        self.neutral_gripper_value = float(neutral_gripper_value)
        self.neutral_suture_progress = float(neutral_suture_progress)

    def _assemble_dashboard_vector(
        self,
        urdf_deg_by_name: Dict[str, float],
        measured_by_name: Dict[str, bool],
        gripper: float,
        suture_progress: float,
        gripper_measured: bool,
        suture_progress_measured: bool,
        source_kind: str,
        crosscheck_max_diff_deg: Optional[float] = None,
        warnings: Optional[List[str]] = None,
    ) -> ConvertedTwinState:
        joints_deg: List[float] = []
        joints_rad: List[float] = []
        is_phys: List[bool] = []

        aligned_by_name: Dict[str, float] = {}
        for out_idx, jname in enumerate(self.joint_order):
            base_deg = urdf_deg_by_name[jname]
            aligned_deg = (
                self.dashboard_directions[out_idx] * base_deg
                + self.dashboard_offsets_deg[out_idx]
            )
            if not math.isfinite(aligned_deg):
                raise ValueError(f'Non-finite aligned joint angle for {jname}: {aligned_deg}')
            r_deg = round(aligned_deg, 4)
            aligned_by_name[jname] = r_deg
            joints_deg.append(r_deg)
            joints_rad.append(round(math.radians(aligned_deg), 6))
            is_phys.append(bool(measured_by_name[jname]))

        joints_4dof_deg = [aligned_by_name[jn] for jn in CANONICAL_4DOF_JOINTS]
        joints_4dof_is_phys = [bool(measured_by_name[jn]) for jn in CANONICAL_4DOF_JOINTS]
        static_placeholders = [jn for jn in self.joint_order if not measured_by_name[jn]]
        grip_src = 'simulation' if (gripper_measured and source_kind == 'simulation_joint_state') else (
            'estimated' if gripper_measured else 'unavailable'
        )

        return ConvertedTwinState(
            joints_deg=joints_deg,
            joints_rad=joints_rad,
            joint_order=list(self.joint_order),
            gripper=round(max(0.0, min(1.0, float(gripper))), 4),
            suture_progress=round(max(0.0, min(9.0, float(suture_progress))), 4),
            is_physical_measurement=is_phys,
            gripper_is_measured=gripper_measured,
            suture_progress_is_measured=suture_progress_measured,
            source_kind=source_kind,
            crosscheck_max_diff_deg=crosscheck_max_diff_deg,
            warnings=list(warnings or []),
            joints_4dof_names=['J1', 'J2', 'J3', 'J6'],
            joints_4dof_deg=joints_4dof_deg,
            joints_4dof_is_physical=joints_4dof_is_phys,
            gripper_source=grip_src,
            static_placeholder_joints=static_placeholders,
        )

    def convert_from_physical_telemetry(
        self,
        telemetry: Dict[str, Any],
    ) -> Optional[ConvertedTwinState]:
        """Convert `/physical_slave/telemetry` JSON into 6-DOF Dashboard articulation angles.

        Uses `servo_meas_deg` (MG996R analog feedback) and applies each joint's gear ratio
        EXACTLY ONCE (J1=1:1, J2=4:1, J3=7:1). Never uses `servo_requested_deg` or Master data.
        Returns None if physical feedback is invalid or missing.
        """
        if not telemetry.get('has_valid_feedback', False):
            return None

        servo_meas = telemetry.get('servo_meas_deg')
        if not isinstance(servo_meas, list) or len(servo_meas) not in (3, 4):
            return None
        # Require at least J1, J2, J3 to be finite; J6 (index 3, if present) may be None/NaN when uncommissioned
        if any(servo_meas[i] is None or not math.isfinite(float(servo_meas[i])) for i in range(3)):
            return None

        n_phys = len(servo_meas)
        slave_home = telemetry.get('slave_home_deg')
        has_session_home = (
            isinstance(slave_home, list)
            and len(slave_home) >= 3
            and all(slave_home[i] is not None and math.isfinite(float(slave_home[i])) for i in range(3))
        )

        urdf_deg_by_name: Dict[str, float] = {}
        measured_by_name: Dict[str, bool] = {}
        warnings: List[str] = []

        for idx, jname in enumerate(ACTIVE_PHYSICAL_JOINTS):
            cal = self.calibration[jname]
            theta_meas = float(servo_meas[idx])
            if self.home_reference_mode == 'session_home' and has_session_home:
                theta_home = float(slave_home[idx])
            else:
                theta_home = cal.servo_zero_ref_deg
                if self.home_reference_mode == 'session_home' and not has_session_home:
                    warnings.append(f'{jname}: session_home unavailable, using calibration_ref={theta_home} deg')

            q_deg = servo_shaft_to_robot_deg(
                theta_servo_measured_deg=theta_meas,
                theta_servo_home_deg=theta_home,
                gear_ratio=cal.gear_ratio,
                direction=cal.direction,
                q_robot_home_deg=cal.joint_zero_offset_deg,
            )
            urdf_deg_by_name[jname] = q_deg
            measured_by_name[jname] = True

        # Optional 4-DOF J6 physical feedback ONLY when confirmed in calibration & finite
        j6_measured = False
        if (
            n_phys == 4
            and 'joint_6' in self.calibration
            and self.calibration['joint_6'].active
            and servo_meas[3] is not None
            and math.isfinite(float(servo_meas[3]))
        ):
            cal6 = self.calibration['joint_6']
            has_h6 = (
                isinstance(slave_home, list)
                and len(slave_home) == 4
                and slave_home[3] is not None
                and math.isfinite(float(slave_home[3]))
            )
            theta_h6 = float(slave_home[3]) if (self.home_reference_mode == 'session_home' and has_h6) else cal6.servo_zero_ref_deg
            urdf_deg_by_name['joint_6'] = servo_shaft_to_robot_deg(
                theta_servo_measured_deg=float(servo_meas[3]),
                theta_servo_home_deg=theta_h6,
                gear_ratio=cal6.gear_ratio,
                direction=cal6.direction,
                q_robot_home_deg=cal6.joint_zero_offset_deg,
            )
            measured_by_name['joint_6'] = True
            j6_measured = True

        # Cross-check against bridge's pre-converted robot_meas_rad when in calibration_ref mode
        # to catch calibration drift or accidental double-gearbox-reduction immediately!
        crosscheck_diff: Optional[float] = None
        robot_meas_rad = telemetry.get('robot_meas_rad')
        if (
            self.home_reference_mode == 'calibration_ref'
            and isinstance(robot_meas_rad, list)
            and len(robot_meas_rad) >= 3
            and all(robot_meas_rad[i] is not None and math.isfinite(float(robot_meas_rad[i])) for i in range(3))
        ):
            diffs = [
                abs(urdf_deg_by_name[ACTIVE_PHYSICAL_JOINTS[i]] - math.degrees(float(robot_meas_rad[i])))
                for i in range(3)
            ]
            crosscheck_diff = round(max(diffs), 4)
            if crosscheck_diff > 0.25:
                warnings.append(
                    f'Conversion cross-check divergence={crosscheck_diff:.3f} deg vs slave_serial_bridge robot_meas_rad'
                )

        # J4 and J5 are PERMANENTLY REMOVED static compatibility placeholders (never physical measurements!).
        # J6 also uses static placeholder when uncommissioned / gear ratio unconfirmed.
        for inactive_name, ref_deg in self.inactive_ref_map.items():
            if inactive_name == 'joint_6' and j6_measured:
                continue
            urdf_deg_by_name[inactive_name] = ref_deg
            measured_by_name[inactive_name] = False

        return self._assemble_dashboard_vector(
            urdf_deg_by_name=urdf_deg_by_name,
            measured_by_name=measured_by_name,
            gripper=self.neutral_gripper_value,
            suture_progress=self.neutral_suture_progress,
            gripper_measured=False,
            suture_progress_measured=False,
            source_kind='physical_servo_feedback',
            crosscheck_max_diff_deg=crosscheck_diff,
            warnings=warnings,
        )

    def convert_from_urdf_joint_state(
        self,
        joint_names: Sequence[str],
        positions_rad: Sequence[float],
        is_simulation: bool = False,
        suture_progress: Optional[float] = None,
    ) -> Optional[ConvertedTwinState]:
        """Convert ALREADY-CONVERTED URDF JointState radians (never divides by gear_ratio again!).

        Used for:
          - `/physical_slave/joint_states` fallback (J1, J2, J3 physical URDF rad)
          - Gazebo `/joint_states` in simulation mode (J1..J6 + gripper_left_finger_joint)
        """
        if len(joint_names) != len(positions_rad):
            return None
        pos_map = {name: float(pos) for name, pos in zip(joint_names, positions_rad)}

        # Require all 3 active physical joints at minimum
        for req_joint in ACTIVE_PHYSICAL_JOINTS:
            if req_joint not in pos_map or not math.isfinite(pos_map[req_joint]):
                return None

        urdf_deg_by_name: Dict[str, float] = {}
        measured_by_name: Dict[str, bool] = {}

        for jname in ALL_ROBOT_JOINTS:
            if jname in ACTIVE_PHYSICAL_JOINTS:
                # Pure rad -> deg conversion ONLY (no gearbox division!)
                urdf_deg_by_name[jname] = math.degrees(pos_map[jname])
                measured_by_name[jname] = True
            elif jname == 'joint_6' and jname in pos_map and math.isfinite(pos_map[jname]):
                # 4-DOF J6 present in either simulation or commissioned physical 4-DOF JointState
                urdf_deg_by_name[jname] = math.degrees(pos_map[jname])
                measured_by_name[jname] = True
            elif is_simulation and jname in pos_map and math.isfinite(pos_map[jname]):
                # Legacy 6-DOF simulation fallback if J4/J5 are still present in a legacy bag/test
                urdf_deg_by_name[jname] = math.degrees(pos_map[jname])
                measured_by_name[jname] = True
            else:
                # Static compatibility placeholder (J4, J5 permanently removed in 4-DOF)
                urdf_deg_by_name[jname] = self.inactive_ref_map[jname]
                measured_by_name[jname] = False

        # Gripper normalization ONLY in simulation mode when gripper_left_finger_joint is present
        gripper_val = self.neutral_gripper_value
        gripper_measured = False
        if is_simulation and 'gripper_left_finger_joint' in pos_map:
            jaw_m = pos_map['gripper_left_finger_joint']
            if math.isfinite(jaw_m):
                # URDF prismatic limits: [0.0, 0.006] m -> [0.0 closed, 1.0 open]
                gripper_val = max(0.0, min(1.0, jaw_m / 0.006))
                gripper_measured = True

        sp_val = self.neutral_suture_progress
        sp_measured = False
        if is_simulation and suture_progress is not None and math.isfinite(suture_progress):
            sp_val = max(0.0, min(9.0, float(suture_progress)))
            sp_measured = True

        return self._assemble_dashboard_vector(
            urdf_deg_by_name=urdf_deg_by_name,
            measured_by_name=measured_by_name,
            gripper=gripper_val,
            suture_progress=sp_val,
            gripper_measured=gripper_measured,
            suture_progress_measured=sp_measured,
            source_kind='simulation_joint_state' if is_simulation else 'physical_urdf_joint_state',
        )
