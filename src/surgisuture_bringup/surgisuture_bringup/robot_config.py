"""Centralized 4-DOF robot configuration loader and safety validation helpers.

Loads `surgisuture_bringup/config/robot_config.yaml` as the single source of truth for:
  - Canonical 4-DOF arm joint list: ['joint_1', 'joint_2', 'joint_3', 'joint_6']
  - Removed joints: ['joint_4', 'joint_5']
  - Physical transmission ratios (enforcing that `null` blocks physical activation of J6)
  - Gripper specification and provisional CAD geometry flags
"""

from __future__ import annotations

from dataclasses import dataclass
import os
from typing import Any, Dict, List, Optional, Tuple
import yaml

try:
    from ament_index_python.packages import get_package_share_directory
except ImportError:  # pragma: no cover
    get_package_share_directory = None  # type: ignore[assignment]


CANONICAL_4DOF_ARM_JOINTS: Tuple[str, ...] = ('joint_1', 'joint_2', 'joint_3', 'joint_6')
REMOVED_ARM_JOINTS: Tuple[str, ...] = ('joint_4', 'joint_5')


def default_robot_config_path() -> str:
    """Resolve authoritative path to `robot_config.yaml`."""
    if get_package_share_directory is not None:
        try:
            cand = os.path.join(
                get_package_share_directory('surgisuture_bringup'),
                'config',
                'robot_config.yaml',
            )
            if os.path.isfile(cand):
                return cand
        except Exception:
            pass
    here = os.path.dirname(os.path.realpath(__file__))
    cand = os.path.abspath(os.path.join(here, '..', 'config', 'robot_config.yaml'))
    if os.path.isfile(cand):
        return cand
    return '/home/team/surgisuture_ws/src/surgisuture_bringup/config/robot_config.yaml'


@dataclass(frozen=True)
class RobotArchitectureConfig:
    model: str
    architecture_version: str
    arm_dof: int
    active_arm_joints: Tuple[str, ...]
    logical_joint_ids: Dict[str, str]
    removed_joints: Tuple[str, ...]
    gripper_enabled: bool
    gripper_primary_joint: str
    gripper_mimic_joint: str
    gripper_has_physical_sensor: bool
    transmission_ratios: Dict[str, Optional[float]]
    simulation_nominal_transmission_ratios: Dict[str, float]
    cad_geometry_validated: bool
    j6_adapter_length_m: float
    j6_adapter_mass_kg: float
    joint_limits_rad: Dict[str, Tuple[float, float]]

    def is_joint_removed(self, joint_name: str) -> bool:
        return joint_name in self.removed_joints

    def is_joint_physically_activatable(self, joint_name: str) -> Tuple[bool, str]:
        """Return (allowed, reason). Rejects removed joints and any joint with null/invalid gear ratio."""
        if joint_name in self.removed_joints:
            return False, f'{joint_name} was permanently removed in the 4-DOF migration'
        if joint_name not in self.active_arm_joints:
            return False, f'{joint_name} is not in active_arm_joints={list(self.active_arm_joints)}'
        ratio = self.transmission_ratios.get(joint_name)
        if ratio is None:
            return False, (
                f'{joint_name} transmission_ratio is null (unconfirmed) — '
                'physical activation blocked until transmission ratio is verified'
            )
        if not isinstance(ratio, (int, float)) or float(ratio) <= 0.0:
            return False, f'{joint_name} has invalid transmission_ratio={ratio!r}'
        return True, 'OK'

    def physical_transmission_ratio(self, joint_name: str) -> Optional[float]:
        return self.transmission_ratios.get(joint_name)

    def validate(self) -> None:
        if self.arm_dof != len(self.active_arm_joints):
            raise ValueError(
                f'arm_dof ({self.arm_dof}) != len(active_arm_joints) ({len(self.active_arm_joints)})'
            )
        if tuple(self.active_arm_joints) != CANONICAL_4DOF_ARM_JOINTS:
            raise ValueError(
                f'Expected canonical 4-DOF ordering {CANONICAL_4DOF_ARM_JOINTS}, '
                f'got {self.active_arm_joints}'
            )
        overlap = set(self.active_arm_joints).intersection(self.removed_joints)
        if overlap:
            raise ValueError(f'Joints cannot be both active and removed: {sorted(overlap)}')


def load_robot_config(path: Optional[str] = None) -> RobotArchitectureConfig:
    """Load and validate the centralized 4-DOF robot configuration YAML."""
    cfg_path = path or default_robot_config_path()
    with open(cfg_path, 'r', encoding='utf-8') as fh:
        raw: Dict[str, Any] = yaml.safe_load(fh) or {}
    r = raw.get('robot') or {}
    grip = r.get('gripper_joints') or {}
    kin = r.get('kinematics') or {}

    raw_ratios = r.get('transmission_ratios') or {}
    ratios: Dict[str, Optional[float]] = {
        str(k): (None if v is None else float(v)) for k, v in raw_ratios.items()
    }
    raw_sim_ratios = r.get('simulation_nominal_transmission_ratios') or {}
    sim_ratios: Dict[str, float] = {str(k): float(v) for k, v in raw_sim_ratios.items()}

    raw_limits = kin.get('joint_limits_rad') or {}
    limits: Dict[str, Tuple[float, float]] = {
        str(k): (float(v[0]), float(v[1])) for k, v in raw_limits.items()
    }

    cfg = RobotArchitectureConfig(
        model=str(r.get('model', 'surgisuture_4dof')),
        architecture_version=str(r.get('architecture_version', '4dof_v1')),
        arm_dof=int(r.get('arm_dof', 4)),
        active_arm_joints=tuple(str(j) for j in r.get('active_arm_joints', CANONICAL_4DOF_ARM_JOINTS)),
        logical_joint_ids={str(k): str(v) for k, v in (r.get('logical_joint_ids') or {}).items()},
        removed_joints=tuple(str(j) for j in r.get('removed_joints', REMOVED_ARM_JOINTS)),
        gripper_enabled=bool(r.get('gripper_enabled', True)),
        gripper_primary_joint=str(grip.get('primary', 'gripper_left_finger_joint')),
        gripper_mimic_joint=str(grip.get('mimic', 'gripper_right_finger_joint')),
        gripper_has_physical_sensor=bool(grip.get('has_physical_position_sensor', False)),
        transmission_ratios=ratios,
        simulation_nominal_transmission_ratios=sim_ratios,
        cad_geometry_validated=bool(kin.get('cad_geometry_validated', False)),
        j6_adapter_length_m=float(kin.get('j6_adapter_length_m', 0.0)),
        j6_adapter_mass_kg=float(kin.get('j6_adapter_mass_kg', 0.0)),
        joint_limits_rad=limits,
    )
    cfg.validate()
    return cfg
