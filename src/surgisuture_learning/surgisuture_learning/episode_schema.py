
"""Data schema & synchronized episode writer compatible with LeRobot / BC / ACT / Diffusion Policy."""

from dataclasses import asdict, dataclass
import json
import os
from typing import Dict, List, Optional
import numpy as np


@dataclass
class EpisodeFrame:
    timestamp_ns: int
    mission_id: str
    episode_id: str
    fsm_state_id: int
    fsm_state_name: str
    # Observations (strictly measured / estimated — NO fabricated gripper position!)
    master_joint_positions_rad: Optional[List[float]]
    slave_measured_joint_positions_rad: List[float]
    gripper_has_position_sensor: bool
    gripper_measured_position: Optional[float]
    ee_pose_world: List[float]                # [x, y, z, qx, qy, qz, qw]
    estimated_needle_pose_world: List[float]  # [x, y, z, qx, qy, qz, qw]
    camera_frame_ref: Optional[str]
    target_entry_xyz: List[float]
    target_exit_xyz: List[float]
    # Actions (commands explicitly separated from observations!)
    pwm_commands_us: Optional[List[int]]
    gripper_command: float
    # Safety, deformable FEM interaction & supervision
    collision_event: bool
    contact_distance_mm: Optional[float]
    interaction_regime: str = 'FREE_SPACE'
    punctured: bool = False
    penetration_depth_mm: float = 0.0
    reaction_wrench_n_nm: Optional[List[float]] = None  # [Fx, Fy, Fz, Tx, Ty, Tz]
    max_silicone_deformation_mm: float = 0.0
    incision_opening_mm: float = 0.0
    operator_intervention: bool = False
    # Teleoperation synchronization fields (Section 16: distinct obs/action/error/sim_time/validity)
    slave_target_action_rad: Optional[List[float]] = None
    slave_measured_joint_velocities_rad_s: Optional[List[float]] = None
    tracking_error_rad: Optional[List[float]] = None
    gazebo_sim_time_ns: Optional[int] = None
    data_valid: bool = True


class EpisodeWriter:
    """Buffers synchronized frames and exports JSONL + aligned NumPy (.npz) + metadata.json."""

    def __init__(self, base_dir: str, mission_id: str, episode_id: str, sample_rate_hz: float) -> None:
        self.mission_id = mission_id
        self.episode_id = episode_id
        self.sample_rate_hz = float(sample_rate_hz)
        self.ep_dir = os.path.join(base_dir, mission_id, episode_id)
        os.makedirs(self.ep_dir, exist_ok=True)
        self.frames: List[EpisodeFrame] = []

    def append(self, frame: EpisodeFrame) -> None:
        # Enforce strict hardware honesty: if no gripper sensor exists, measured position MUST be None
        if not frame.gripper_has_position_sensor:
            frame.gripper_measured_position = None
        self.frames.append(frame)

    def finalize(self, status: str = 'SUCCESS') -> Dict[str, object]:
        jsonl_path = os.path.join(self.ep_dir, 'trajectory.jsonl')
        with open(jsonl_path, 'w', encoding='utf-8') as f:
            for fr in self.frames:
                f.write(json.dumps(asdict(fr)) + '\n')

        ts_ns = np.array([fr.timestamp_ns for fr in self.frames], dtype=np.int64)
        obs_q = np.array([fr.slave_measured_joint_positions_rad for fr in self.frames], dtype=np.float32) if self.frames else np.zeros((0, 6), dtype=np.float32)
        obs_ee = np.array([fr.ee_pose_world for fr in self.frames], dtype=np.float32) if self.frames else np.zeros((0, 7), dtype=np.float32)
        obs_ndl = np.array([fr.estimated_needle_pose_world for fr in self.frames], dtype=np.float32) if self.frames else np.zeros((0, 7), dtype=np.float32)
        act_grip = np.array([[fr.gripper_command] for fr in self.frames], dtype=np.float32) if self.frames else np.zeros((0, 1), dtype=np.float32)
        act_master = np.array(
            [fr.master_joint_positions_rad if fr.master_joint_positions_rad else fr.slave_measured_joint_positions_rad for fr in self.frames],
            dtype=np.float32,
        ) if self.frames else np.zeros((0, 6), dtype=np.float32)

        obs_wrench = np.array(
            [fr.reaction_wrench_n_nm if fr.reaction_wrench_n_nm else [0.0] * 6 for fr in self.frames],
            dtype=np.float32,
        ) if self.frames else np.zeros((0, 6), dtype=np.float32)
        obs_def = np.array([[fr.max_silicone_deformation_mm] for fr in self.frames], dtype=np.float32) if self.frames else np.zeros((0, 1), dtype=np.float32)
        obs_vel = np.array(
            [fr.slave_measured_joint_velocities_rad_s if fr.slave_measured_joint_velocities_rad_s else [0.0] * 6 for fr in self.frames],
            dtype=np.float32,
        ) if self.frames else np.zeros((0, 6), dtype=np.float32)
        act_target = np.array(
            [fr.slave_target_action_rad if fr.slave_target_action_rad else (fr.master_joint_positions_rad if fr.master_joint_positions_rad else fr.slave_measured_joint_positions_rad) for fr in self.frames],
            dtype=np.float32,
        ) if self.frames else np.zeros((0, 6), dtype=np.float32)
        track_err = np.array(
            [fr.tracking_error_rad if fr.tracking_error_rad else [0.0] * 6 for fr in self.frames],
            dtype=np.float32,
        ) if self.frames else np.zeros((0, 6), dtype=np.float32)
        gz_ts_ns = np.array(
            [fr.gazebo_sim_time_ns if fr.gazebo_sim_time_ns is not None else -1 for fr in self.frames],
            dtype=np.int64,
        )
        valid_arr = np.array([1 if fr.data_valid else 0 for fr in self.frames], dtype=np.uint8)

        # Standard LeRobot / ACT aligned arrays:
        # observation_state (T, 27) = [q_slave(6), ee_pose(7), needle_pose(7), reaction_wrench(6), max_def_mm(1)]
        obs_state = np.concatenate([obs_q, obs_ee, obs_ndl, obs_wrench, obs_def], axis=1) if len(self.frames) > 0 else np.zeros((0, 27), dtype=np.float32)
        action = np.concatenate([act_target[:, :6], act_grip], axis=1) if len(self.frames) > 0 else np.zeros((0, 7), dtype=np.float32)

        npz_path = os.path.join(self.ep_dir, 'episode_arrays.npz')
        np.savez_compressed(
            npz_path,
            timestamp_ns=ts_ns,
            gazebo_sim_time_ns=gz_ts_ns,
            observation_state=obs_state,
            action=action,
            master_observation_q=act_master,
            slave_target_action_q=act_target,
            slave_measured_q=obs_q,
            slave_measured_vel=obs_vel,
            tracking_error_rad=track_err,
            ee_pose_world=obs_ee,
            needle_pose_world=obs_ndl,
            reaction_wrench_n_nm=obs_wrench,
            max_silicone_deformation_mm=obs_def,
            gripper_command=act_grip,
            data_valid=valid_arr,
        )

        # Compute synchronization jitter metrics
        if len(ts_ns) >= 2:
            dts_ms = np.diff(ts_ns) / 1e6
            expected_ms = 1000.0 / self.sample_rate_hz
            mean_dt_ms = float(np.mean(dts_ms))
            max_jitter_ms = float(np.max(np.abs(dts_ms - expected_ms)))
        else:
            mean_dt_ms, max_jitter_ms = 0.0, 0.0

        meta = {
            'schema_version': 'surgisuture_lerobot_v2_fem',
            'mission_id': self.mission_id,
            'episode_id': self.episode_id,
            'status': status,
            'num_frames': len(self.frames),
            'target_rate_hz': self.sample_rate_hz,
            'mean_dt_ms': round(mean_dt_ms, 3),
            'max_sync_jitter_ms': round(max_jitter_ms, 3),
            'gripper_has_position_sensor': False,
            'observation_state_dim': int(obs_state.shape[1]),
            'action_dim': int(action.shape[1]),
            'max_reaction_force_n': round(float(np.max(np.linalg.norm(obs_wrench[:, :3], axis=1))), 4) if len(self.frames) > 0 else 0.0,
            'max_silicone_deformation_mm': round(float(np.max(obs_def)), 3) if len(self.frames) > 0 else 0.0,
            'puncture_occurred': any(fr.punctured for fr in self.frames),
            'collision_detected': any(fr.collision_event for fr in self.frames),
            'operator_intervention': any(fr.operator_intervention for fr in self.frames),
            'files': {
                'trajectory_jsonl': jsonl_path,
                'episode_arrays_npz': npz_path,
            },
        }
        with open(os.path.join(self.ep_dir, 'metadata.json'), 'w', encoding='utf-8') as f:
            json.dump(meta, f, indent=2)
        return meta
