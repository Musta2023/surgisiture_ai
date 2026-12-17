"""Unit tests for centralized 4-DOF robot configuration single source of truth."""

from surgisuture_bringup.robot_config import (
    CANONICAL_4DOF_ARM_JOINTS,
    REMOVED_ARM_JOINTS,
    load_robot_config,
)


def test_robot_config_4dof_canonical_structure() -> None:
    cfg = load_robot_config()
    assert cfg.model == 'surgisuture_4dof'
    assert cfg.arm_dof == 4
    assert cfg.active_arm_joints == CANONICAL_4DOF_ARM_JOINTS
    assert cfg.active_arm_joints == ('joint_1', 'joint_2', 'joint_3', 'joint_6')
    assert cfg.removed_joints == REMOVED_ARM_JOINTS
    assert cfg.logical_joint_ids['joint_6'] == 'J6'
    assert cfg.gripper_enabled is True
    assert cfg.gripper_has_physical_sensor is False
    assert cfg.cad_geometry_validated is False


def test_robot_config_blocks_unconfirmed_j6_and_removed_joints() -> None:
    cfg = load_robot_config()
    # Confirmed joints J1, J2, J3 are activatable
    for j, expected_ratio in (('joint_1', 1.0), ('joint_2', 4.0), ('joint_3', 7.0)):
        ok, _ = cfg.is_joint_physically_activatable(j)
        assert ok is True
        assert cfg.physical_transmission_ratio(j) == expected_ratio

    # J6 MUST be blocked while transmission_ratio is null
    assert cfg.physical_transmission_ratio('joint_6') is None
    ok_j6, reason_j6 = cfg.is_joint_physically_activatable('joint_6')
    assert ok_j6 is False
    assert 'null' in reason_j6.lower()

    # Removed joints J4 and J5 MUST be rejected
    for removed in ('joint_4', 'joint_5'):
        assert cfg.is_joint_removed(removed) is True
        ok_rm, _ = cfg.is_joint_physically_activatable(removed)
        assert ok_rm is False
