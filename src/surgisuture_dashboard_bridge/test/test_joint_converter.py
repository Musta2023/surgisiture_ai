"""Unit tests for mechanical gearbox conversion, URDF alignment, and physical honesty invariants."""

import math
import os

import pytest

from surgisuture_dashboard_bridge.joint_converter import (
    JointCalibrationEntry,
    JointCoordinateConverter,
    derive_arm_state_label,
    load_joint_calibration_entries,
    servo_shaft_to_robot_deg,
)


def _sample_cal() -> dict:
    return {
        'joint_1': JointCalibrationEntry('joint_1', gear_ratio=1.0, direction=1.0, servo_zero_ref_deg=90.0, joint_zero_offset_deg=0.0, urdf_min_deg=-90.0, urdf_max_deg=90.0),
        'joint_2': JointCalibrationEntry('joint_2', gear_ratio=4.0, direction=1.0, servo_zero_ref_deg=90.0, joint_zero_offset_deg=0.0, urdf_min_deg=-90.0, urdf_max_deg=90.0, gravity_loaded=True),
        'joint_3': JointCalibrationEntry('joint_3', gear_ratio=7.0, direction=1.0, servo_zero_ref_deg=90.0, joint_zero_offset_deg=0.0, urdf_min_deg=-90.0, urdf_max_deg=120.0, gravity_loaded=True),
    }


def test_load_real_workspace_joint_calibration_yaml() -> None:
    yaml_path = os.path.abspath(
        os.path.join(
            os.path.dirname(__file__),
            '..', '..', 'surgisuture_bringup', 'config', 'joint_calibration.yaml',
        )
    )
    entries = load_joint_calibration_entries(yaml_path)
    assert entries['joint_1'].gear_ratio == pytest.approx(1.0)
    assert entries['joint_2'].gear_ratio == pytest.approx(4.0)
    assert entries['joint_3'].gear_ratio == pytest.approx(7.0)
    assert entries['joint_2'].gravity_loaded is True
    assert entries['joint_3'].gravity_loaded is True


def test_linear_transmission_formula_exact_ratios() -> None:
    # J1 (1:1): 110 - 90 = +20 deg
    assert servo_shaft_to_robot_deg(110.0, 90.0, gear_ratio=1.0, direction=1.0, q_robot_home_deg=0.0) == pytest.approx(20.0)
    # J2 (4:1): (130 - 90) / 4 = +10 deg
    assert servo_shaft_to_robot_deg(130.0, 90.0, gear_ratio=4.0, direction=1.0, q_robot_home_deg=0.0) == pytest.approx(10.0)
    # J3 (7:1) with inverted direction and home offset
    assert servo_shaft_to_robot_deg(125.0, 90.0, gear_ratio=7.0, direction=-1.0, q_robot_home_deg=15.0) == pytest.approx(10.0)


def test_no_double_gearbox_reduction_between_telemetry_and_joint_state() -> None:
    conv = JointCoordinateConverter(
        calibration=_sample_cal(),
        inactive_joints_deg=[0.0, -7.61, 0.0],
    )
    # Servo shaft measured: J1=105 (+15 deg arm), J2=130 (+10 deg arm via 4:1), J3=125 (+5 deg arm via 7:1)
    telem = {
        'has_valid_feedback': True,
        'servo_meas_deg': [105.0, 130.0, 125.0],
        # Deliberately put totally different requested targets to prove they are NEVER used!
        'servo_requested_deg': [160.0, 20.0, 160.0],
        'robot_meas_rad': [math.radians(15.0), math.radians(10.0), math.radians(5.0)],
    }
    res_from_servo = conv.convert_from_physical_telemetry(telem)
    assert res_from_servo is not None
    assert res_from_servo.joints_deg == pytest.approx([15.0, 10.0, 5.0, 0.0, -7.61, 0.0], abs=1e-3)
    assert res_from_servo.is_physical_measurement == [True, True, True, False, False, False]
    assert res_from_servo.gripper_is_measured is False
    assert res_from_servo.suture_progress_is_measured is False
    assert res_from_servo.crosscheck_max_diff_deg == pytest.approx(0.0, abs=1e-3)
    assert res_from_servo.warnings == []

    # Now feed ALREADY-CONVERTED URDF JointState radians: MUST NOT divide by 4 or 7 again!
    res_from_urdf = conv.convert_from_urdf_joint_state(
        joint_names=['joint_1', 'joint_2', 'joint_3'],
        positions_rad=[math.radians(15.0), math.radians(10.0), math.radians(5.0)],
        is_simulation=False,
    )
    assert res_from_urdf is not None
    assert res_from_urdf.joints_deg == pytest.approx(res_from_servo.joints_deg, abs=1e-3)


def test_crosscheck_detects_double_reduction_or_calibration_mismatch() -> None:
    conv = JointCoordinateConverter(calibration=_sample_cal())
    telem = {
        'has_valid_feedback': True,
        'servo_meas_deg': [90.0, 130.0, 90.0],
        # Suppose upstream accidentally applied 4:1 twice (2.5 deg instead of 10.0 deg)
        'robot_meas_rad': [0.0, math.radians(2.5), 0.0],
    }
    res = conv.convert_from_physical_telemetry(telem)
    assert res is not None
    assert res.joints_deg[1] == pytest.approx(10.0)
    assert res.crosscheck_max_diff_deg == pytest.approx(7.5, abs=1e-3)
    assert len(res.warnings) == 1


def test_invalid_or_nan_feedback_never_fabricated() -> None:
    conv = JointCoordinateConverter(calibration=_sample_cal())
    assert conv.convert_from_physical_telemetry({'has_valid_feedback': False, 'servo_meas_deg': [90, 90, 90]}) is None
    assert conv.convert_from_physical_telemetry({'has_valid_feedback': True, 'servo_meas_deg': [90, None, 90]}) is None
    assert conv.convert_from_physical_telemetry({'has_valid_feedback': True, 'servo_meas_deg': [90, math.nan, 90]}) is None


def test_session_home_and_dashboard_order_and_alignment() -> None:
    conv = JointCoordinateConverter(
        calibration=_sample_cal(),
        home_reference_mode='session_home',
        dashboard_joint_order=['joint_3', 'joint_2', 'joint_1', 'joint_4', 'joint_5', 'joint_6'],
        dashboard_joint_directions=[-1.0, 1.0, 1.0, 1.0, 1.0, 1.0],
        dashboard_joint_offsets_deg=[10.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    )
    telem = {
        'has_valid_feedback': True,
        'servo_meas_deg': [100.0, 136.0, 118.0],
        'slave_home_deg': [95.0, 120.0, 104.0],
    }
    # J1 delta = +5/1 = +5; J2 delta = +16/4 = +4; J3 delta = +14/7 = +2 -> flipped & +10 = +8
    res = conv.convert_from_physical_telemetry(telem)
    assert res is not None
    assert res.joints_deg == pytest.approx([8.0, 4.0, 5.0, 0.0, 0.0, 0.0], abs=1e-3)


def test_simulation_mode_reads_6dof_and_gripper_honestly() -> None:
    conv = JointCoordinateConverter(calibration=_sample_cal())
    res = conv.convert_from_urdf_joint_state(
        joint_names=['joint_1', 'joint_2', 'joint_3', 'joint_4', 'joint_5', 'joint_6', 'gripper_left_finger_joint'],
        positions_rad=[0.1, -0.2, 0.3, 0.4, -0.5, 0.6, 0.003],
        is_simulation=True,
        suture_progress=2.0,
    )
    assert res is not None
    assert res.is_physical_measurement == [True] * 6
    assert res.gripper == pytest.approx(0.5, abs=1e-3)
    assert res.gripper_is_measured is True
    assert res.suture_progress == pytest.approx(2.0)
    assert res.suture_progress_is_measured is True


def test_arm_state_label_honesty_during_commissioning() -> None:
    label_disarmed = derive_arm_state_label('physical_3dof', safety_state_name='DISARMED')
    label_teleop = derive_arm_state_label('physical_3dof', safety_state_name='TELEOPERATION', command_source='PHYSICAL_TELEOP')
    label_stale = derive_arm_state_label('physical_3dof', safety_state_name='TELEOPERATION', data_stale=True)
    assert 'Point 1' not in label_disarmed
    assert 'Point 1' not in label_teleop
    assert 'Désarmé' in label_disarmed
    assert 'Téléopération' in label_teleop
    assert 'obsolète' in label_stale


def test_4dof_simulation_and_physical_compatibility_keeps_j4_j5_static() -> None:
    """Verify 4-DOF [J1, J2, J3, J6] maps cleanly into [J1, J2, J3, 0.0, 0.0, J6] with J4/J5 strictly static."""
    cal = {
        'joint_1': JointCalibrationEntry('joint_1', 1.0, 1.0, 90.0, 0.0, -90.0, 90.0, active=True),
        'joint_2': JointCalibrationEntry('joint_2', 4.0, 1.0, 90.0, 0.0, -90.0, 90.0, active=True),
        'joint_3': JointCalibrationEntry('joint_3', 7.0, 1.0, 90.0, 0.0, -90.0, 120.0, active=True),
        'joint_6': JointCalibrationEntry('joint_6', 1.0, 1.0, 90.0, 0.0, -90.0, 90.0, active=True),
    }
    conv = JointCoordinateConverter(calibration=cal, inactive_joints_deg=[0.0, 0.0, 0.0])

    # 1. 4-DOF Gazebo JointState (no joint_4, no joint_5!)
    sim_state = conv.convert_from_urdf_joint_state(
        joint_names=['joint_1', 'joint_2', 'joint_3', 'joint_6', 'gripper_left_finger_joint'],
        positions_rad=[math.radians(10.0), math.radians(-15.0), math.radians(20.0), math.radians(30.0), 0.003],
        is_simulation=True,
    )
    assert sim_state is not None
    assert sim_state.joints_deg == pytest.approx([10.0, -15.0, 20.0, 0.0, 0.0, 30.0], abs=1e-3)
    assert sim_state.is_physical_measurement == [True, True, True, False, False, True]
    assert sim_state.joints_4dof_names == ['J1', 'J2', 'J3', 'J6']
    assert sim_state.joints_4dof_deg == pytest.approx([10.0, -15.0, 20.0, 30.0], abs=1e-3)
    assert sim_state.static_placeholder_joints == ['joint_4', 'joint_5']
    assert sim_state.gripper == pytest.approx(0.5, abs=1e-3)
    assert sim_state.gripper_source == 'simulation'

    # 2. 4-DOF physical telemetry with J6 active & confirmed
    phys4 = conv.convert_from_physical_telemetry({
        'has_valid_feedback': True,
        'servo_meas_deg': [100.0, 110.0, 125.0, 115.0],
    })
    assert phys4 is not None
    # J1=+10/1=+10, J2=+20/4=+5, J3=+35/7=+5, J4=0(static), J5=0(static), J6=+25/1=+25
    assert phys4.joints_deg == pytest.approx([10.0, 5.0, 5.0, 0.0, 0.0, 25.0], abs=1e-3)
    assert phys4.is_physical_measurement == [True, True, True, False, False, True]
    assert phys4.joints_4dof_deg == pytest.approx([10.0, 5.0, 5.0, 25.0], abs=1e-3)
    assert phys4.gripper_is_measured is False
    assert phys4.gripper_source == 'unavailable'

    # 3. Real workspace joint_calibration.yaml keeps joint_6 ratio=null -> NOT physically active yet!
    real_cal = load_joint_calibration_entries(
        '/home/team/surgisuture_ws/src/surgisuture_bringup/config/joint_calibration.yaml'
    )
    assert 'joint_6' not in real_cal
    label4 = derive_arm_state_label('physical_4dof', safety_state_name='DISARMED')
    assert '4-DOF' in label4 and 'Point 1' not in label4

