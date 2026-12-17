"""Automated tests for SURGISUTURE AI 4-DOF versioned episode schema (`surgisuture_lerobot_v3_4dof`)."""

import json
import os

import numpy as np
import pytest

from surgisuture_learning.episode_schema import (
    DEFAULT_4DOF_JOINT_NAMES,
    SCHEMA_VERSION_4DOF,
    EpisodeFrame,
    EpisodeWriter,
)


def test_4dof_episode_writer_schema_and_no_6dof_mixing(tmp_path):
    writer = EpisodeWriter(
        base_dir=str(tmp_path),
        mission_id='mission_4dof_test',
        episode_id='ep_001_4dof',
        sample_rate_hz=20.0,
    )
    assert writer.arm_dof == 4
    assert writer.joint_names == ['joint_1', 'joint_2', 'joint_3', 'joint_6']

    # Attempting to append a legacy 6-DOF frame into a 4-DOF episode MUST raise ValueError!
    bad_frame = EpisodeFrame(
        timestamp_ns=1_000_000_000,
        mission_id='mission_4dof_test',
        episode_id='ep_001_4dof',
        fsm_state_id=1,
        fsm_state_name='GO_HOME',
        master_joint_positions_rad=[0.0] * 6,
        slave_measured_joint_positions_rad=[0.0] * 6,
        gripper_has_position_sensor=False,
        gripper_measured_position=0.5,
        ee_pose_world=[0.2, 0.0, 0.2, 0.0, 0.0, 0.0, 1.0],
        estimated_needle_pose_world=[0.2, 0.0, 0.2, 0.0, 0.0, 0.0, 1.0],
        camera_frame_ref=None,
        target_entry_xyz=[0.22, -0.04, 0.08],
        target_exit_xyz=[0.22, -0.02, 0.08],
        pwm_commands_us=[1500, 1500, 1500, 1500],
        gripper_command=0.0,
        collision_event=False,
        contact_distance_mm=20.0,
    )
    with pytest.raises(ValueError):
        writer.append(bad_frame)

    # Append 3 valid 4-DOF frames; verify gripper_measured_position is strictly forced to None
    for k in range(3):
        fr = EpisodeFrame(
            timestamp_ns=(k + 1) * 50_000_000,
            mission_id='mission_4dof_test',
            episode_id='ep_001_4dof',
            fsm_state_id=2,
            fsm_state_name='APPROACH_ENTRY',
            master_joint_positions_rad=[0.1, -0.2, 0.5, 0.3],
            slave_measured_joint_positions_rad=[0.09, -0.19, 0.49, 0.29],
            gripper_has_position_sensor=False,
            gripper_measured_position=0.99,  # MUST be stripped to None!
            ee_pose_world=[0.22, -0.04, 0.12, 0.0, 0.0, 0.0, 1.0],
            estimated_needle_pose_world=[0.22, -0.04, 0.10, 0.0, 0.0, 0.0, 1.0],
            camera_frame_ref=f'cam_{k}.raw',
            target_entry_xyz=[0.22, -0.04, 0.08],
            target_exit_xyz=[0.22, -0.02, 0.08],
            pwm_commands_us=[1500, 1520, 1480, 1510],
            gripper_command=0.0055,
            collision_event=False,
            contact_distance_mm=18.5,
            slave_target_action_rad=[0.1, -0.2, 0.5, 0.3],
            slave_measured_joint_velocities_rad_s=[0.01, -0.01, 0.02, 0.0],
            tracking_error_rad=[0.01, -0.01, 0.01, 0.01],
            servo_shaft_commands_deg=[95.0, 82.0, 110.0, 105.0],
            servo_shaft_feedback_deg=[94.5, 82.2, 109.8, 104.9],
            safety_state_name='TELEOPERATION',
            saturation_flags=[False, False, False, False],
            comm_latency_ms=4.2,
        )
        writer.append(fr)
        assert fr.gripper_measured_position is None

    meta = writer.finalize(status='SUCCESS')
    assert meta['schema_version'] == SCHEMA_VERSION_4DOF
    assert meta['arm_dof'] == 4
    assert meta['joint_names'] == DEFAULT_4DOF_JOINT_NAMES
    assert meta['episode_success'] is True
    assert meta['observation_state_dim'] == 25  # 4 + 7 + 7 + 6 + 1
    assert meta['action_dim'] == 5              # 4 + 1

    npz = np.load(meta['files']['episode_arrays_npz'])
    assert list(npz['joint_names']) == ['joint_1', 'joint_2', 'joint_3', 'joint_6']
    assert npz['observation_state'].shape == (3, 25)
    assert npz['action'].shape == (3, 5)
    assert npz['servo_shaft_feedback_deg'].shape == (3, 4)
    assert npz['saturation_flags'].shape == (3, 4)
    assert npz['comm_latency_ms'].shape == (3,)
    assert os.path.exists(os.path.join(writer.ep_dir, 'metadata.json'))
    with open(os.path.join(writer.ep_dir, 'metadata.json'), 'r', encoding='utf-8') as fh:
        meta_disk = json.load(fh)
    assert meta_disk['schema_version'] == 'surgisuture_lerobot_v3_4dof'
