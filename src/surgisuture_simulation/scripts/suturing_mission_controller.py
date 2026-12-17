#!/usr/bin/env python3
"""Deterministic Closed-Loop 15-Stage Surgical Suturing Mission Controller
with Dynamic Physical Needle Release, Emergence Detection, Regrasp, and Curved Extraction.

15 Mission Stages:
   1. GO_HOME
   2. APPROACH_NEEDLE_HOLDER
   3. ALIGN_GRIPPER
   4. GRASP_NEEDLE
   5. VERIFY_GRASP
   6. RETRACT_FROM_HOLDER
   7. APPROACH_SILICONE
   8. ALIGN_WITH_FIRST_SUTURE_PAIR
   9. EXECUTE_FIRST_SUTURE_PAIR   (12-substate dynamic release/regrasp pipeline!)
  10. VERIFY_SUTURE_RESULT
  11. REPOSITION_NEEDLE           (live dynamic seating + swage regrasp in Zone D)
  12. VERIFY_NEW_GRASP
  13. EXECUTE_NEXT_SUTURE_PAIR    (12-substate dynamic release/regrasp pipeline!)
  14. DEPOSIT_NEEDLE              (live seating in Zone B)
  15. RETURN_HOME

12 Suture-Pair Execution Substates (inside Stages 09 and 13):
   1. NEEDLE_INSERTION
   2. NEEDLE_ROTATION
   3. DETECT_TIP_EMERGENCE
   4. VERIFY_REGRASP_FEASIBILITY
   5. RELEASE_NEEDLE
   6. RETRACT_GRIPPER
   7. PLAN_REGRASP
   8. APPROACH_EXIT_SIDE
   9. REGRASP_NEEDLE
  10. VERIFY_GRASP
  11. PULL_NEEDLE_THROUGH
  12. VERIFY_PAIR_COMPLETION
"""

import json
import math
import os
import sys
import time
from typing import Dict, List, Optional, Tuple
import yaml

from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import PoseStamped
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool, Trigger
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

_SCRIPT_DIR = os.path.dirname(os.path.realpath(__file__))
for _cand in (
    os.path.join(os.path.dirname(_SCRIPT_DIR), 'surgisuture_simulation'),
    os.path.join(get_package_share_directory('surgisuture_simulation'), 'python'),
):
    if os.path.isdir(_cand) and _cand not in sys.path:
        sys.path.insert(0, _cand)

from kinematics import (  # noqa: E402
    GRASP_PITCH_ZONE_BD,
    GRASP_ROLL_ZONE_B,
    HOME_POSE_RAD,
    JOINT_LOWER,
    JOINT_NAMES,
    JOINT_UPPER,
    NEEDLE_GRASP_OFFSET_IN_NEEDLE,
    NEEDLE_TIP_IN_NEEDLE,
    NEEDLE_TIP_IN_TOOL0,
    check_pose_safety,
    compute_tool0_to_needle,
    forward_kinematics,
    interpolate_trajectory,
    plan_curved_extraction_trajectory,
    pose_to_matrix,
    solve_ik_dynamic_regrasp,
    solve_ik_linear_retract,
    solve_ik_needle_tip,
    solve_ik_seat_needle_pose,
    solve_ik_tool0,
    transform_difference,
)

GRIPPER_OPEN_M = 0.0055
GRIPPER_CLOSED_M = 0.0008

STAGES = [
    'GO_HOME',
    'APPROACH_NEEDLE_HOLDER',
    'ALIGN_GRIPPER',
    'GRASP_NEEDLE',
    'VERIFY_GRASP',
    'RETRACT_FROM_HOLDER',
    'APPROACH_SILICONE',
    'ALIGN_WITH_FIRST_SUTURE_PAIR',
    'EXECUTE_FIRST_SUTURE_PAIR',
    'VERIFY_SUTURE_RESULT',
    'REPOSITION_NEEDLE',
    'VERIFY_NEW_GRASP',
    'EXECUTE_NEXT_SUTURE_PAIR',
    'DEPOSIT_NEEDLE',
    'RETURN_HOME',
]

PAIR_SUBSTATES = [
    'NEEDLE_INSERTION',
    'NEEDLE_ROTATION',
    'DETECT_TIP_EMERGENCE',
    'VERIFY_REGRASP_FEASIBILITY',
    'RELEASE_NEEDLE',
    'RETRACT_GRIPPER',
    'PLAN_REGRASP',
    'APPROACH_EXIT_SIDE',
    'REGRASP_NEEDLE',
    'VERIFY_GRASP',
    'PULL_NEEDLE_THROUGH',
    'VERIFY_PAIR_COMPLETION',
]


def _quat_angle_deg(q1: np.ndarray, q2: np.ndarray) -> float:
    dot = abs(float(np.dot(q1, q2))) / max(1e-9, float(np.linalg.norm(q1) * np.linalg.norm(q2)))
    return math.degrees(2.0 * math.acos(min(1.0, max(0.0, dot))))


class SuturingMissionController(Node):
    def __init__(self) -> None:
        super().__init__('suturing_mission_controller')
        sim_share = get_package_share_directory('surgisuture_simulation')
        default_zones = os.path.join(sim_share, 'config', 'workstation_zones.yaml')
        default_fem_cfg = os.path.join(sim_share, 'config', 'deformable_silicone_fem.yaml')

        self.declare_parameter('zones_file', default_zones)
        self.declare_parameter('fem_config', default_fem_cfg)
        self.declare_parameter('auto_start', True)
        self.declare_parameter('stop_after_stage', '')
        self.declare_parameter('publish_kinematic_joint_states', False)
        self.declare_parameter('max_joint_vel_rad_s', 0.45)
        self.declare_parameter('stage_timeout_sec', 110.0)
        self.declare_parameter('substate_timeout_sec', 22.0)

        with open(str(self.get_parameter('zones_file').value), 'r', encoding='utf-8') as f:
            self._zones = yaml.safe_load(f)['zones']
        with open(str(self.get_parameter('fem_config').value), 'r', encoding='utf-8') as f:
            self._fem_cfg = yaml.safe_load(f)['silicone_fem']
        self._regrasp_cfg = self._fem_cfg.get('needle_emergence_regrasp', {})

        self._auto_start = bool(self.get_parameter('auto_start').value)
        self._stop_after_stage = str(self.get_parameter('stop_after_stage').value).strip()
        self._kinematic_mode = bool(self.get_parameter('publish_kinematic_joint_states').value)
        self._max_vel = max(0.15, float(self.get_parameter('max_joint_vel_rad_s').value))
        self._stage_timeout = float(self.get_parameter('stage_timeout_sec').value)
        self._substate_timeout = float(self.get_parameter('substate_timeout_sec').value)

        # Zone coordinates
        zb = self._zones['zone_b_needle_holder']
        zd = self._zones['zone_d_reposition_station']
        zc = self._zones['zone_c_silicone_pad']

        self._holder_needle_center = np.array([
            zb['base_xyz_m'][i] + zb['needle_center_offset_m'][i] for i in range(3)
        ])
        self._holder_grasp_xyz = self._holder_needle_center + NEEDLE_GRASP_OFFSET_IN_NEEDLE
        self._holder_hover_xyz = self._holder_grasp_xyz + np.array([0.0, 0.0, 0.052])

        self._repo_needle_center = np.array([zd['base_xyz_m'][0], zd['base_xyz_m'][1], 0.106])
        self._repo_grasp_xyz = self._repo_needle_center + NEEDLE_GRASP_OFFSET_IN_NEEDLE
        self._repo_hover_xyz = self._repo_grasp_xyz + np.array([0.0, 0.0, 0.052])

        self._pair0_entry = np.array(zc['suture_pairs'][0]['entry_xyz_m'], dtype=float)
        self._pair0_exit = np.array(zc['suture_pairs'][0]['exit_xyz_m'], dtype=float)
        self._pair1_entry = np.array(zc['suture_pairs'][1]['entry_xyz_m'], dtype=float)
        self._pair1_exit = np.array(zc['suture_pairs'][1]['exit_xyz_m'], dtype=float)

        # Live closed-loop feedback state
        self._actual_q: Optional[np.ndarray] = HOME_POSE_RAD.copy() if self._kinematic_mode else None
        self._actual_gripper: float = GRIPPER_OPEN_M
        self._needle_owner_info: Dict[str, object] = {}
        self._needle_attached: bool = False
        self._needle_world_xyz: Optional[np.ndarray] = None
        self._needle_world_quat: np.ndarray = np.array([0.0, 0.0, 0.0, 1.0], dtype=float)
        self._emergence_info: Dict[str, object] = {}
        self._contact_count: int = 0
        self._error_halted: bool = False
        self._last_error: str = ''

        # Live dynamic grasp transform tracking (updated at every grasp & regrasp!)
        self._current_T_tool0_to_needle: Optional[np.ndarray] = None
        self._active_tip_in_tool0: np.ndarray = NEEDLE_TIP_IN_TOOL0.copy()

        # Active 12-substate suture-pair state machine context (for Stages 09 & 13)
        self._pair_ctx: Optional[Dict[str, object]] = None
        self._completed_pairs: List[Dict[str, object]] = []

        # Publishers
        self._arm_pub = self.create_publisher(
            JointTrajectory, '/joint_trajectory_controller/joint_trajectory', 10
        )
        self._grip_pub = self.create_publisher(
            JointTrajectory, '/gripper_controller/joint_trajectory', 10
        )
        self._status_pub = self.create_publisher(String, '/suturing/mission_status', 10)
        self._fsm_state_pub = self.create_publisher(String, '/suturing/fsm/state', 10)
        self._fsm_ep_pub = self.create_publisher(String, '/suturing/fsm/episode_event', 10)
        self._regrasp_pub = self.create_publisher(String, '/suturing/regrasping_telemetry', 10)
        self._js_pub = self.create_publisher(JointState, '/joint_states', 10) if self._kinematic_mode else None

        # Subscribers
        if not self._kinematic_mode:
            self.create_subscription(JointState, '/joint_states', self._on_joint_states, 20)
        self.create_subscription(String, '/suturing/needle_owner', self._on_needle_owner, 10)
        self.create_subscription(Bool, '/suturing/needle_attached', self._on_needle_attached, 10)
        self.create_subscription(PoseStamped, '/suturing/needle_pose', self._on_needle_pose, 20)
        self.create_subscription(String, '/suturing/contact_state', self._on_contact, 10)
        self.create_subscription(String, '/cosim/emergence_state', self._on_emergence, 20)

        # Services
        self._cli_attach = self.create_client(SetBool, '/suturing/needle/attach')
        self._cli_release = self.create_client(Trigger, '/suturing/needle/release')
        self._cli_to_holder = self.create_client(Trigger, '/suturing/needle/handoff_to_holder')
        self._cli_to_repo = self.create_client(Trigger, '/suturing/needle/handoff_to_reposition')
        self.create_service(Trigger, '/suturing/mission/abort', self._srv_abort)

        # Mission execution state
        self._stage_idx: int = -1
        self._substep_queue: List[Tuple[str, object]] = []
        self._active_action: Optional[Tuple[str, object]] = None
        self._action_started_at: float = 0.0
        self._stage_started_at: float = time.monotonic()
        self._kin_traj_buffer: List[np.ndarray] = []
        self._completed: bool = False
        self._mission_id: str = 'suturing_mission_15stage_dynamic_regrasp'

        self._timer = self.create_timer(0.05, self._tick)  # 20 Hz closed-loop supervision
        self.get_logger().info(
            'Deterministic 15-Stage + 12-Substate Dynamic Release/Regrasp Controller initialized '
            f'(holder_grasp={np.round(self._holder_grasp_xyz, 4).tolist()})'
        )

    # ------------------------------------------------------------------
    # Feedback callbacks
    # ------------------------------------------------------------------
    def _on_joint_states(self, msg: JointState) -> None:
        m = dict(zip(msg.name, msg.position))
        if all(j in m for j in JOINT_NAMES):
            self._actual_q = np.array([float(m[j]) for j in JOINT_NAMES], dtype=float)
        if 'gripper_left_finger_joint' in m:
            self._actual_gripper = float(m['gripper_left_finger_joint'])

    def _on_needle_owner(self, msg: String) -> None:
        try:
            self._needle_owner_info = json.loads(msg.data)
        except Exception:
            pass

    def _on_needle_attached(self, msg: Bool) -> None:
        self._needle_attached = bool(msg.data)

    def _on_needle_pose(self, msg: PoseStamped) -> None:
        p = msg.pose.position
        q = msg.pose.orientation
        self._needle_world_xyz = np.array([p.x, p.y, p.z], dtype=float)
        if abs(q.x) + abs(q.y) + abs(q.z) + abs(q.w) > 1e-6:
            self._needle_world_quat = np.array([q.x, q.y, q.z, q.w], dtype=float)

    def _on_contact(self, msg: String) -> None:
        try:
            d = json.loads(msg.data)
            self._contact_count = max(self._contact_count, int(d.get('contact_event_count', 0)))
        except Exception:
            pass

    def _on_emergence(self, msg: String) -> None:
        try:
            self._emergence_info = json.loads(msg.data)
        except Exception:
            pass

    def _srv_abort(self, _req: Trigger.Request, res: Trigger.Response) -> Trigger.Response:
        self._enter_error('Operator requested emergency mission abort')
        res.success = True
        res.message = 'Mission halted safely.'
        return res

    # ------------------------------------------------------------------
    # Motion, handoff & live transform helpers
    # ------------------------------------------------------------------
    def _send_arm_smooth(self, q_target: np.ndarray, min_duration: float = 0.9) -> float:
        assert self._actual_q is not None
        q0 = self._actual_q.copy()
        q1 = np.clip(np.asarray(q_target, dtype=float), JOINT_LOWER, JOINT_UPPER)
        max_dq = float(np.max(np.abs(q1 - q0)))
        duration = max(min_duration, max_dq / self._max_vel)
        steps = max(8, int(duration * 12))
        pts = interpolate_trajectory([q0, q1], steps_per_segment=steps)

        if self._kinematic_mode:
            self._kin_traj_buffer = pts[1:]

        msg = JointTrajectory()
        msg.joint_names = list(JOINT_NAMES)
        for k, q in enumerate(pts[1:], start=1):
            pt = JointTrajectoryPoint()
            pt.positions = [float(v) for v in q]
            t_s = duration * (k / float(len(pts) - 1))
            pt.time_from_start = Duration(sec=int(t_s), nanosec=int((t_s % 1.0) * 1e9))
            msg.points.append(pt)
        self._arm_pub.publish(msg)
        return duration

    def _stop_arm_immediately(self) -> None:
        if self._actual_q is None:
            return
        msg = JointTrajectory()
        msg.joint_names = list(JOINT_NAMES)
        pt = JointTrajectoryPoint()
        pt.positions = [float(v) for v in self._actual_q]
        pt.time_from_start = Duration(sec=0, nanosec=150000000)
        msg.points.append(pt)
        self._arm_pub.publish(msg)

    def _send_gripper(self, pos_m: float, duration_s: float = 0.7) -> None:
        if self._kinematic_mode:
            self._actual_gripper = pos_m
        msg = JointTrajectory()
        msg.joint_names = ['gripper_left_finger_joint', 'gripper_right_finger_joint']
        pt = JointTrajectoryPoint()
        pt.positions = [float(pos_m), float(pos_m)]
        pt.time_from_start = Duration(sec=int(duration_s), nanosec=int((duration_s % 1.0) * 1e9))
        msg.points.append(pt)
        self._grip_pub.publish(msg)

    def _capture_live_grasp_transform(self) -> Optional[np.ndarray]:
        if self._actual_q is None or self._needle_world_xyz is None:
            return None
        T_t2n = compute_tool0_to_needle(self._actual_q, self._needle_world_xyz, self._needle_world_quat)
        self._current_T_tool0_to_needle = T_t2n
        self._active_tip_in_tool0 = (T_t2n @ np.array([*NEEDLE_TIP_IN_NEEDLE, 1.0]))[:3]
        return T_t2n

    def _enter_error(self, reason: str) -> None:
        self._error_halted = True
        self._last_error = reason
        self._substep_queue.clear()
        self._active_action = None
        self._pair_ctx = None
        self._stop_arm_immediately()
        self.get_logger().error(f'ERROR_RECOVERY: {reason}')
        self._publish_telemetry('ERROR_RECOVERY', reason)
        self._fsm_ep_pub.publish(String(data=json.dumps({
            'mission_id': self._mission_id,
            'episode_id': 'ERROR_RECOVERY',
            'state_id': 19,
            'state_name': 'ERROR_RECOVERY',
            'status': 'OPERATOR_ABORT',
        })))

    def _publish_telemetry(self, stage_name: str, detail: str, substate: str = '') -> None:
        idx = max(0, self._stage_idx + 1)
        payload = {
            'mission_id': self._mission_id,
            'stage_number': idx,
            'phase': stage_name,
            'substate': substate,
            'state_id': idx,
            'state_name': stage_name,
            'detail': detail,
            'progress': round(min(1.0, max(0.0, (self._stage_idx + 1) / float(len(STAGES)))), 3),
            'needle_attached': self._needle_attached,
            'needle_owner': self._needle_owner_info.get('owner', 'unknown'),
            'contact_count': self._contact_count,
            'motion_halted': self._error_halted,
            'last_error': self._last_error,
        }
        s = json.dumps(payload)
        self._status_pub.publish(String(data=s))
        self._fsm_state_pub.publish(String(data=s))

    def _publish_regrasp_event(self, pair_idx: int, substate: str, data: Dict[str, object]) -> None:
        payload = {'pair_index': pair_idx, 'substate': substate, **data}
        self._regrasp_pub.publish(String(data=json.dumps(payload)))

    # ------------------------------------------------------------------
    # IK wrappers
    # ------------------------------------------------------------------
    def _ik_tool(self, xyz: np.ndarray, pitch: float, roll: float = 0.0, seed: Optional[np.ndarray] = None) -> np.ndarray:
        if seed is None:
            seed = self._actual_q.copy() if self._actual_q is not None else HOME_POSE_RAD.copy()
            seed[0] = float(np.clip(math.atan2(xyz[1] + 0.03, xyz[0]), JOINT_LOWER[0], JOINT_UPPER[0]))
        q, err = solve_ik_tool0(xyz, desired_pitch=pitch, desired_roll=roll, q_seed=seed)
        if err > 0.005:
            raise RuntimeError(f'Tool0 IK error too large ({err*1000:.2f} mm) for target {xyz.tolist()}')
        return q

    def _ik_tip(
        self,
        xyz: np.ndarray,
        j6_roll: float,
        pitch: float = 0.90,
        seed: Optional[np.ndarray] = None,
        j4_roll: float = -0.80,
    ) -> np.ndarray:
        q, err = solve_ik_needle_tip(
            xyz,
            desired_j6=j6_roll,
            desired_pitch=pitch,
            q_seed=seed,
            desired_j4=j4_roll,
            tip_in_tool0=self._active_tip_in_tool0,
        )
        if err > 0.004:
            raise RuntimeError(f'Needle-Tip IK error too large ({err*1000:.2f} mm) for target {xyz.tolist()}')
        return q

    # ------------------------------------------------------------------
    # 12-Substate Dynamic Release, Regrasp & Suture Completion Engine
    # ------------------------------------------------------------------
    def _start_pair_state_machine(self, pair_idx: int, x_pair: float) -> None:
        assert self._actual_q is not None
        # Snapshot initial grasp transform BEFORE insertion so VERIFY_GRASP proves NEW transform!
        T_init = self._capture_live_grasp_transform()
        if T_init is None:
            raise RuntimeError('Cannot start suture pair without live needle pose.')

        # Substate 1 waypoints: NEEDLE_INSERTION (Entry -> Pierce -> Sub-incision)
        q_pre = self._ik_tip(np.array([x_pair, -0.040, 0.0980]), j6_roll=-1.50, seed=self._actual_q)
        q_entry = self._ik_tip(np.array([x_pair, -0.040, 0.0800]), j6_roll=-1.50, seed=q_pre)
        q_pierce = self._ik_tip(np.array([x_pair, -0.038, 0.0765]), j6_roll=-1.35, seed=q_entry)
        q_sub = self._ik_tip(np.array([x_pair, -0.030, 0.0745]), j6_roll=-1.10, seed=q_pierce)

        # Substate 2 waypoints: NEEDLE_ROTATION (curved rotation up through exit until emergence triggers!)
        q_asc = self._ik_tip(np.array([x_pair, -0.022, 0.0770]), j6_roll=-0.80, seed=q_sub)
        q_ex0 = self._ik_tip(np.array([x_pair, -0.019, 0.0815]), j6_roll=-0.45, seed=q_asc)
        q_em1 = self._ik_tip(np.array([x_pair, -0.017, 0.0855]), j6_roll=+0.05, seed=q_ex0)
        q_em2 = self._ik_tip(np.array([x_pair, -0.016, 0.0885]), j6_roll=+0.55, seed=q_em1)
        q_em3 = self._ik_tip(np.array([x_pair, -0.016, 0.0905]), j6_roll=+0.95, seed=q_em2)

        insert_queue = [q_entry, q_pierce, q_sub] if pair_idx == 0 else [q_pre, q_entry, q_pierce, q_sub]
        rotate_queue = [q_asc, q_ex0, q_em1, q_em2, q_em3]

        self._pair_ctx = {
            'pair_idx': pair_idx,
            'x_pair': x_pair,
            'substate': 'NEEDLE_INSERTION',
            'substate_started_at': time.monotonic(),
            'substates_visited': [],
            'T_init': T_init.copy(),
            'T_new': None,
            'insert_queue': insert_queue,
            'rotate_queue': rotate_queue,
            'motion_queue': [],
            'active_q': None,
            'active_q_started_at': 0.0,
            'release_ref_xyz': None,
            'release_ref_quat': None,
            'release_detached_at': None,
            'max_release_drift_mm': 0.0,
            'max_release_rot_deg': 0.0,
            'regrasp_plan': None,
            'regrasp_cand_xyz': None,
            'regrasp_cand_phi': None,
            'transform_shift_mm': 0.0,
            'transform_shift_deg': 0.0,
            'emergence_snapshot': None,
            'gripper_cmd_sent': False,
            'service_sent': False,
            'settle_started_at': None,
        }
        self._enter_pair_substate('NEEDLE_INSERTION', f'Pair {pair_idx}: driving tip through Entry -> Sub-Incision')

    def _enter_pair_substate(self, name: str, detail: str) -> None:
        assert self._pair_ctx is not None
        self._pair_ctx['substate'] = name
        self._pair_ctx['substate_started_at'] = time.monotonic()
        self._pair_ctx['active_q'] = None
        self._pair_ctx['gripper_cmd_sent'] = False
        self._pair_ctx['service_sent'] = False
        self._pair_ctx['settle_started_at'] = None
        if name not in self._pair_ctx['substates_visited']:
            self._pair_ctx['substates_visited'].append(name)
        stage = STAGES[self._stage_idx]
        self.get_logger().info(f'  [{stage}] SUBSTATE -> {name}: {detail}')
        self._publish_telemetry(stage, f'{name}: {detail}', substate=name)
        self._publish_regrasp_event(int(self._pair_ctx['pair_idx']), name, {'detail': detail})

    def _check_released_needle_stability(self, ctx: Dict[str, object], context_label: str) -> bool:
        """Continuously monitor released needle displacement & rotation under gravity + FEM support."""
        if self._needle_world_xyz is None or ctx['release_ref_xyz'] is None:
            return True
        drift_m = float(np.linalg.norm(self._needle_world_xyz - ctx['release_ref_xyz']))
        rot_deg = _quat_angle_deg(self._needle_world_quat, ctx['release_ref_quat'])
        ctx['max_release_drift_mm'] = max(float(ctx['max_release_drift_mm']), drift_m * 1000.0)
        ctx['max_release_rot_deg'] = max(float(ctx['max_release_rot_deg']), rot_deg)

        max_drift = float(self._regrasp_cfg.get('max_release_drift_m', 0.0045))
        max_rot = float(self._regrasp_cfg.get('max_release_rot_deg', 12.0))
        if drift_m > max_drift or rot_deg > max_rot:
            self._enter_error(
                f'Released needle instability in {context_label}: '
                f'drift={drift_m*1000:.2f} mm (max {max_drift*1000:.1f}), '
                f'rot={rot_deg:.1f} deg (max {max_rot:.1f})'
            )
            return False
        return True

    def _step_motion_queue(self, ctx: Dict[str, object], queue_key: str, tol: float = 0.035) -> bool:
        """Advance a list of joint waypoints cleanly; returns True when all waypoints reached."""
        assert self._actual_q is not None
        if ctx['active_q'] is None:
            qlist = ctx[queue_key]
            if not qlist:
                return True
            q_next = qlist.pop(0)
            ctx['active_q'] = q_next
            ctx['active_q_started_at'] = time.monotonic()
            self._send_arm_smooth(q_next, min_duration=0.85)
            return False
        err = float(np.max(np.abs(self._actual_q - ctx['active_q'])))
        elapsed = time.monotonic() - float(ctx['active_q_started_at'])
        if err < tol and elapsed >= 0.35:
            ctx['active_q'] = None
            return len(ctx[queue_key]) == 0
        return False

    def _tick_pair_state_machine(self) -> bool:
        """Execute one 20 Hz closed-loop tick of the 12-substate suture pair pipeline.
        Returns True when VERIFY_PAIR_COMPLETION finishes cleanly.
        """
        assert self._pair_ctx is not None and self._actual_q is not None
        ctx = self._pair_ctx
        sub = str(ctx['substate'])
        sub_elapsed = time.monotonic() - float(ctx['substate_started_at'])
        em = self._emergence_info

        if sub_elapsed > self._substate_timeout:
            self._enter_error(f'Substate timeout ({self._substate_timeout:.1f}s) in {sub} (pair {ctx["pair_idx"]})')
            return False

        # ------------------------------------------------------------------
        # 1. NEEDLE_INSERTION
        # ------------------------------------------------------------------
        if sub == 'NEEDLE_INSERTION':
            if not self._needle_attached:
                self._enter_error('Needle grasp lost during NEEDLE_INSERTION')
                return False
            if self._step_motion_queue(ctx, 'insert_queue'):
                emb_mm = float(em.get('embedded_arc_mm', 0.0))
                if not self._kinematic_mode and emb_mm < 5.0:
                    self._enter_error(f'NEEDLE_INSERTION failed: needle not embedded in silicone (emb={emb_mm:.1f} mm)')
                    return False
                self._enter_pair_substate(
                    'NEEDLE_ROTATION',
                    f'Needle embedded ({emb_mm:.1f} mm); rotating along curvature until tip emergence',
                )
            return False

        # ------------------------------------------------------------------
        # 2. NEEDLE_ROTATION (event-driven halt upon live FEM emergence!)
        # ------------------------------------------------------------------
        if sub == 'NEEDLE_ROTATION':
            if not self._needle_attached:
                self._enter_error('Needle grasp lost during NEEDLE_ROTATION')
                return False
            # Event-driven live emergence check — NOT time-based or fixed waypoint-index!
            if (
                bool(em.get('tip_emerged_sufficiently', False))
                and bool(em.get('tissue_support_stable', False))
                and bool(em.get('candidate_regrasp_valid', False))
            ):
                self._stop_arm_immediately()
                ctx['rotate_queue'] = []
                ctx['active_q'] = None
                self._enter_pair_substate(
                    'DETECT_TIP_EMERGENCE',
                    f'Live emergence triggered (tip_above={em.get("tip_above_deformed_surface_mm")}mm, '
                    f'emerged={em.get("emerged_exit_arc_mm")}mm, embedded={em.get("embedded_arc_mm")}mm)',
                )
                return False
            if self._step_motion_queue(ctx, 'rotate_queue'):
                # Reached end of rotation sweep; check if emergence conditions are satisfied now
                if bool(em.get('tip_emerged_sufficiently', False)) and bool(em.get('tissue_support_stable', False)):
                    self._enter_pair_substate('DETECT_TIP_EMERGENCE', 'Emergence criteria met at rotation end')
                else:
                    self._enter_error(
                        f'NEEDLE_ROTATION completed without sufficient emergence: '
                        f'tip_above={em.get("tip_above_deformed_surface_mm")}mm, '
                        f'emerged={em.get("emerged_exit_arc_mm")}mm, emb={em.get("embedded_arc_mm")}mm'
                    )
            return False

        # ------------------------------------------------------------------
        # 3. DETECT_TIP_EMERGENCE (confirm settled live deformable-surface emergence)
        # ------------------------------------------------------------------
        if sub == 'DETECT_TIP_EMERGENCE':
            if sub_elapsed < 0.25:
                return False
            if not (
                bool(em.get('tip_emerged_sufficiently', False))
                and bool(em.get('tissue_support_stable', False))
                and bool(em.get('candidate_regrasp_valid', False))
            ):
                self._enter_error(
                    f'DETECT_TIP_EMERGENCE validation failed: '
                    f'tip_above={em.get("tip_above_deformed_surface_mm")}mm, '
                    f'emerged={em.get("emerged_exit_arc_mm")}mm, emb={em.get("embedded_arc_mm")}mm'
                )
                return False
            ctx['emergence_snapshot'] = dict(em)
            self._publish_regrasp_event(int(ctx['pair_idx']), 'DETECT_TIP_EMERGENCE', {
                'local_deformed_surface_z_m': em.get('local_deformed_surface_z_m'),
                'tip_above_deformed_surface_mm': em.get('tip_above_deformed_surface_mm'),
                'emerged_exit_arc_mm': em.get('emerged_exit_arc_mm'),
                'embedded_arc_mm': em.get('embedded_arc_mm'),
                'candidate_regrasp_phi_deg': em.get('candidate_regrasp_phi_deg'),
                'candidate_regrasp_clearance_mm': em.get('candidate_regrasp_clearance_mm'),
            })
            self._enter_pair_substate(
                'VERIFY_REGRASP_FEASIBILITY',
                f'Verifying tissue support & collision-free exit regrasp before opening gripper',
            )
            return False

        # ------------------------------------------------------------------
        # 4. VERIFY_REGRASP_FEASIBILITY (MUST succeed BEFORE releasing needle!)
        # ------------------------------------------------------------------
        if sub == 'VERIFY_REGRASP_FEASIBILITY':
            if not self._kinematic_mode and not bool(em.get('tissue_support_engaged', False)):
                self._enter_error('VERIFY_REGRASP_FEASIBILITY failed: 1 kHz FEM tissue support not engaged!')
                return False
            cand_xyz = em.get('candidate_regrasp_xyz_m')
            cand_tan = em.get('candidate_regrasp_tangent')
            z_surf = float(em.get('local_deformed_surface_z_m', 0.080))
            if cand_xyz is None or cand_tan is None:
                self._enter_error('VERIFY_REGRASP_FEASIBILITY failed: no valid candidate regrasp point on emerged shaft')
                return False
            q_feas, info = solve_ik_dynamic_regrasp(
                np.array(cand_xyz, dtype=float),
                np.array(cand_tan, dtype=float),
                min_surface_z=z_surf,
            )
            if q_feas is None:
                self._enter_error(f'VERIFY_REGRASP_FEASIBILITY rejected: {info.get("reason")}')
                return False
            # Also verify safe zero-twist longitudinal retraction along -tool0_x (slides open jaws off needle)
            q_ret, ret_err = solve_ik_linear_retract(self._actual_q, retract_along_x_m=0.030, lift_z_m=0.008)
            ok_ret, msg_ret, _ = check_pose_safety(q_ret, min_l6_center_z=0.120, min_tool0_z=z_surf + 0.008)
            if ret_err > 0.012 or not ok_ret:
                self._enter_error(f'VERIFY_REGRASP_FEASIBILITY retraction infeasible: err={ret_err*1000:.1f}mm {msg_ret}')
                return False

            # Capture exact pre-release world pose of needle for drift/rotation monitoring
            assert self._needle_world_xyz is not None
            ctx['release_ref_xyz'] = self._needle_world_xyz.copy()
            ctx['release_ref_quat'] = self._needle_world_quat.copy()
            self._publish_regrasp_event(int(ctx['pair_idx']), 'VERIFY_REGRASP_FEASIBILITY', info)
            self._enter_pair_substate(
                'RELEASE_NEEDLE',
                f'Feasible (err={info["pos_err_mm"]}mm, smin={info["sigma_min"]}); opening jaws & detaching',
            )
            return False

        # ------------------------------------------------------------------
        # 5. RELEASE_NEEDLE (open jaws, remove DetachableJoint, verify physical support!)
        # ------------------------------------------------------------------
        if sub == 'RELEASE_NEEDLE':
            if not ctx['gripper_cmd_sent']:
                self._stop_arm_immediately()
                self._send_gripper(GRIPPER_OPEN_M, 0.55)
                ctx['gripper_cmd_sent'] = True
                return False
            jaws_open = abs(self._actual_gripper - GRIPPER_OPEN_M) < 0.0012
            # Detach DetachableJoint AFTER jaws clear the needle wire so zero jaw impulse kicks the needle
            if not ctx['service_sent'] and (jaws_open or sub_elapsed >= 0.55):
                # Refresh exact pre-detach needle pose reference right before releasing constraint
                if self._needle_world_xyz is not None:
                    ctx['release_ref_xyz'] = self._needle_world_xyz.copy()
                    ctx['release_ref_quat'] = self._needle_world_quat.copy()
                if self._cli_release.service_is_ready():
                    self._cli_release.call_async(Trigger.Request())
                ctx['service_sent'] = True
                return False
            # Wait for Gazebo verified_free + jaws open
            is_free = bool(self._needle_owner_info.get('verified_free', False))
            if not (ctx['service_sent'] and is_free and jaws_open):
                return False
            if ctx['settle_started_at'] is None:
                ctx['settle_started_at'] = time.monotonic()
                return False
            # Monitor gravity settling under 1 kHz FEM tissue support for 0.45 s!
            if not self._check_released_needle_stability(ctx, 'RELEASE_NEEDLE'):
                return False
            if (time.monotonic() - float(ctx['settle_started_at'])) >= 0.45:
                # Zero-twist longitudinal pull-back along -tool0_x slides open jaws cleanly off curved needle!
                q_back, _ = solve_ik_linear_retract(self._actual_q, retract_along_x_m=0.030, lift_z_m=0.008)
                q_lift, _ = solve_ik_linear_retract(q_back, retract_along_x_m=0.012, lift_z_m=0.025)
                ctx['motion_queue'] = [q_back, q_lift]
                self._publish_regrasp_event(int(ctx['pair_idx']), 'RELEASE_NEEDLE', {
                    'verified_free': True,
                    'settle_drift_mm': round(float(ctx['max_release_drift_mm']), 3),
                    'settle_rot_deg': round(float(ctx['max_release_rot_deg']), 3),
                })
                self._enter_pair_substate(
                    'RETRACT_GRIPPER',
                    f'Needle stably supported by silicone (drift={ctx["max_release_drift_mm"]:.2f}mm, '
                    f'rot={ctx["max_release_rot_deg"]:.2f}deg); retracting jaws',
                )
            return False

        # ------------------------------------------------------------------
        # 6. RETRACT_GRIPPER (retract open jaws without disturbing needle)
        # ------------------------------------------------------------------
        if sub == 'RETRACT_GRIPPER':
            if not self._check_released_needle_stability(ctx, 'RETRACT_GRIPPER'):
                return False
            if self._step_motion_queue(ctx, 'motion_queue'):
                self._enter_pair_substate('PLAN_REGRASP', 'Re-reading live needle pose & planning exit-side regrasp')
            return False

        # ------------------------------------------------------------------
        # 7. PLAN_REGRASP (plan dynamically from LIVE post-release needle pose!)
        # ------------------------------------------------------------------
        if sub == 'PLAN_REGRASP':
            if not self._check_released_needle_stability(ctx, 'PLAN_REGRASP'):
                return False
            cand_xyz = em.get('candidate_regrasp_xyz_m')
            cand_tan = em.get('candidate_regrasp_tangent')
            cand_phi = em.get('candidate_regrasp_phi_deg')
            z_surf = float(em.get('local_deformed_surface_z_m', 0.080))
            if cand_xyz is None or cand_tan is None:
                self._enter_error('PLAN_REGRASP failed: emerged needle segment no longer valid')
                return False
            p_grasp = np.array(cand_xyz, dtype=float)
            t_grasp = np.array(cand_tan, dtype=float)
            q_grasp, info = solve_ik_dynamic_regrasp(p_grasp, t_grasp, min_surface_z=z_surf)
            if q_grasp is None:
                self._enter_error(f'PLAN_REGRASP rejected: {info.get("reason")}')
                return False

            # Free-space transfer (+46 mm above exit) -> Zero-twist longitudinal pre-grasp (-22 mm along -tool0_x) -> Final grasp
            q_pregrasp, pr_err = solve_ik_linear_retract(q_grasp, retract_along_x_m=0.022, lift_z_m=0.008)
            q_transfer, tr_info = solve_ik_dynamic_regrasp(
                p_grasp + np.array([0.0, 0.0, 0.046]), t_grasp, q_seed=q_pregrasp, min_surface_z=z_surf
            )
            ok_pr, msg_pr, _ = check_pose_safety(q_pregrasp, min_l6_center_z=0.120, min_tool0_z=z_surf + 0.006)
            if q_transfer is None or pr_err > 0.010 or not ok_pr:
                self._enter_error(f'PLAN_REGRASP approach infeasible (tr={tr_info}, pr_err={pr_err*1000:.1f}mm {msg_pr})')
                return False

            ctx['regrasp_plan'] = info
            ctx['regrasp_cand_xyz'] = p_grasp
            ctx['regrasp_cand_phi'] = cand_phi
            ctx['motion_queue'] = [q_transfer, q_pregrasp, q_grasp]
            self._publish_regrasp_event(int(ctx['pair_idx']), 'PLAN_REGRASP', {
                'candidate_phi_deg': cand_phi,
                'candidate_xyz_m': p_grasp.tolist(),
                **info,
            })
            self._enter_pair_substate(
                'APPROACH_EXIT_SIDE',
                f'Transferring to emerged shaft phi={cand_phi}deg (err={info["pos_err_mm"]}mm, smin={info["sigma_min"]})',
            )
            return False

        # ------------------------------------------------------------------
        # 8. APPROACH_EXIT_SIDE (collision-free transfer -> pre-grasp -> grasp)
        # ------------------------------------------------------------------
        if sub == 'APPROACH_EXIT_SIDE':
            if not self._check_released_needle_stability(ctx, 'APPROACH_EXIT_SIDE'):
                return False
            if self._step_motion_queue(ctx, 'motion_queue', tol=0.032):
                self._enter_pair_substate('REGRASP_NEEDLE', 'Aligned with emerged exit shaft; closing jaws & reattaching')
            return False

        # ------------------------------------------------------------------
        # 9. REGRASP_NEEDLE (close jaws, verify alignment, reattach with NEW transform!)
        # ------------------------------------------------------------------
        if sub == 'REGRASP_NEEDLE':
            if not ctx['gripper_cmd_sent']:
                # Verify live alignment between tool0 and live emerged regrasp point BEFORE closing
                t0_xyz = forward_kinematics(self._actual_q)['tool0'][:3, 3]
                live_cand = em.get('candidate_regrasp_xyz_m')
                ref_cand = np.array(live_cand, dtype=float) if live_cand is not None else ctx['regrasp_cand_xyz']
                align_err = float(np.linalg.norm(t0_xyz - ref_cand))
                tol_align = float(self._regrasp_cfg.get('regrasp_align_pos_tol_m', 0.006))
                if align_err > tol_align:
                    self._enter_error(f'REGRASP_NEEDLE alignment error too large ({align_err*1000:.2f} mm > {tol_align*1000:.1f} mm)')
                    return False
                self._send_gripper(GRIPPER_CLOSED_M, 0.70)
                ctx['gripper_cmd_sent'] = True
                return False
            # Wait for jaws to close onto needle wire (contact equilibrium or closed target)
            closed_ok = (
                (abs(self._actual_gripper - GRIPPER_CLOSED_M) < 0.0012 and sub_elapsed >= 0.35)
                or (sub_elapsed >= 1.05 and self._actual_gripper < 0.0048)
            )
            if not closed_ok:
                return False
            if not ctx['service_sent']:
                assert self._needle_world_xyz is not None
                ctx['pre_reattach_xyz'] = self._needle_world_xyz.copy()
                if self._cli_attach.service_is_ready():
                    self._cli_attach.call_async(SetBool.Request(data=True))
                ctx['service_sent'] = True
                ctx['settle_started_at'] = time.monotonic()
                return False
            if self._needle_attached and (time.monotonic() - float(ctx['settle_started_at'])) >= 0.25:
                self._enter_pair_substate('VERIFY_GRASP', 'Verifying new regrasp transform & zero duplicate constraints')
            return False

        # ------------------------------------------------------------------
        # 10. VERIFY_GRASP (prove NEW T_tool0_to_needle != T_init, no teleportation!)
        # ------------------------------------------------------------------
        if sub == 'VERIFY_GRASP':
            if not self._needle_attached:
                self._enter_error('VERIFY_GRASP failed: gripper DetachableJoint not attached')
                return False
            # Ensure no duplicate holder/reposition constraints
            if (
                not self._kinematic_mode
                and (
                    self._needle_owner_info.get('gz_holder') != 'detached'
                    or self._needle_owner_info.get('gz_reposition') != 'detached'
                )
            ):
                self._enter_error(f'VERIFY_GRASP duplicate constraint detected: {self._needle_owner_info}')
                return False
            # Verify needle world pose preserved across reattach (no teleportation!)
            assert self._needle_world_xyz is not None
            reattach_jump_mm = float(np.linalg.norm(self._needle_world_xyz - ctx['pre_reattach_xyz'])) * 1000.0
            if reattach_jump_mm > 3.0:
                self._enter_error(f'VERIFY_GRASP detected needle jump across reattach ({reattach_jump_mm:.2f} mm)')
                return False
            T_new = self._capture_live_grasp_transform()
            assert T_new is not None
            dt_m, drot_deg = transform_difference(ctx['T_init'], T_new)
            min_shift = float(self._regrasp_cfg.get('min_grasp_transform_shift_m', 0.005))
            if dt_m < min_shift:
                self._enter_error(
                    f'VERIFY_GRASP failed: new grasp transform did not differ sufficiently from initial '
                    f'({dt_m*1000:.2f} mm < {min_shift*1000:.1f} mm)'
                )
                return False
            ctx['T_new'] = T_new.copy()
            ctx['transform_shift_mm'] = round(dt_m * 1000.0, 2)
            ctx['transform_shift_deg'] = round(drot_deg, 2)

            # Plan remaining curved extraction trajectory using LIVE needle pose + NEW transform!
            T_ndl_curr = pose_to_matrix(self._needle_world_xyz, self._needle_world_quat)
            z_surf = float(em.get('local_deformed_surface_z_m', 0.080))
            pull_wps, pull_info = plan_curved_extraction_trajectory(
                T_ndl_curr, T_new, self._actual_q, z_surf_deformed=z_surf
            )
            if not pull_info.get('feasible', False) or not pull_wps:
                self._enter_error(f'Curved extraction planning failed: {pull_info}')
                return False
            ctx['motion_queue'] = pull_wps
            self._publish_regrasp_event(int(ctx['pair_idx']), 'VERIFY_GRASP', {
                'transform_shift_mm': ctx['transform_shift_mm'],
                'transform_shift_deg': ctx['transform_shift_deg'],
                'reattach_jump_mm': round(reattach_jump_mm, 3),
                'pull_plan': pull_info,
            })
            self._enter_pair_substate(
                'PULL_NEEDLE_THROUGH',
                f'Verified NEW grasp (delta={ctx["transform_shift_mm"]}mm, {ctx["transform_shift_deg"]}deg); '
                f'extracting along needle curvature ({len(pull_wps)} waypoints)',
            )
            return False

        # ------------------------------------------------------------------
        # 11. PULL_NEEDLE_THROUGH (curved extraction with NEW grasp transform)
        # ------------------------------------------------------------------
        if sub == 'PULL_NEEDLE_THROUGH':
            if not self._needle_attached:
                self._enter_error('Needle grasp lost during PULL_NEEDLE_THROUGH')
                return False
            if self._step_motion_queue(ctx, 'motion_queue'):
                self._enter_pair_substate('VERIFY_PAIR_COMPLETION', 'Verifying complete needle extraction from silicone')
            return False

        # ------------------------------------------------------------------
        # 12. VERIFY_PAIR_COMPLETION
        # ------------------------------------------------------------------
        if sub == 'VERIFY_PAIR_COMPLETION':
            if not self._needle_attached:
                self._enter_error('VERIFY_PAIR_COMPLETION failed: needle not held by gripper')
                return False
            if sub_elapsed < 0.25:
                return False
            extracted = bool(em.get('all_needle_extracted', False)) or self._kinematic_mode
            emb_mm = float(em.get('embedded_arc_mm', 0.0))
            if not extracted or emb_mm > 1.5:
                self._enter_error(
                    f'VERIFY_PAIR_COMPLETION failed: needle not fully extracted '
                    f'(all_extracted={extracted}, embedded={emb_mm:.2f} mm)'
                )
                return False
            pair_summary = {
                'pair_index': int(ctx['pair_idx']),
                'substates_completed': list(ctx['substates_visited']),
                'release_max_drift_mm': round(float(ctx['max_release_drift_mm']), 3),
                'release_max_rot_deg': round(float(ctx['max_release_rot_deg']), 3),
                'regrasp_phi_deg': ctx['regrasp_cand_phi'],
                'transform_shift_mm': ctx['transform_shift_mm'],
                'transform_shift_deg': ctx['transform_shift_deg'],
                'final_min_arc_z_m': em.get('min_arc_z_m'),
                'all_needle_extracted': True,
            }
            self._completed_pairs.append(pair_summary)
            self._publish_regrasp_event(int(ctx['pair_idx']), 'VERIFY_PAIR_COMPLETION', pair_summary)
            self.get_logger().info(
                f'  === PAIR {ctx["pair_idx"]} COMPLETED WITH PHYSICAL RELEASE & REGRASP '
                f'(drift={pair_summary["release_max_drift_mm"]}mm, '
                f'shift={pair_summary["transform_shift_mm"]}mm/{pair_summary["transform_shift_deg"]}deg) ==='
            )
            self._pair_ctx = None
            return True

        return False

    # ------------------------------------------------------------------
    # Standard Mission Stage Plan Builder (Stages 01-08, 10-12, 14-15)
    # ------------------------------------------------------------------
    def _build_stage_substeps(self, stage: str) -> List[Tuple[str, object]]:
        if stage == 'GO_HOME':
            return [
                ('gripper', GRIPPER_OPEN_M),
                ('arm', HOME_POSE_RAD.copy()),
            ]

        if stage == 'APPROACH_NEEDLE_HOLDER':
            q_hover = self._ik_tool(self._holder_hover_xyz, pitch=GRASP_PITCH_ZONE_BD, roll=GRASP_ROLL_ZONE_B)
            return [
                ('gripper', GRIPPER_OPEN_M),
                ('arm', q_hover),
            ]

        if stage == 'ALIGN_GRIPPER':
            q_grasp = self._ik_tool(
                self._holder_grasp_xyz, pitch=GRASP_PITCH_ZONE_BD, roll=GRASP_ROLL_ZONE_B, seed=self._actual_q
            )
            return [('arm', q_grasp)]

        if stage == 'GRASP_NEEDLE':
            return [
                ('gripper', GRIPPER_CLOSED_M),
                ('handoff', 'gripper'),
            ]

        if stage == 'VERIFY_GRASP':
            return [
                ('verify_grasp', True),
                ('capture_transform', True),
            ]

        if stage == 'RETRACT_FROM_HOLDER':
            q_lift = self._ik_tool(
                self._holder_hover_xyz, pitch=GRASP_PITCH_ZONE_BD, roll=GRASP_ROLL_ZONE_B, seed=self._actual_q
            )
            return [
                ('arm', q_lift),
                ('verify_grasp', True),
            ]

        if stage == 'APPROACH_SILICONE':
            p_above = self._pair0_entry + np.array([0.0, 0.0, 0.045])
            q_above = self._ik_tip(p_above, j6_roll=-1.50, pitch=0.90)
            return [
                ('arm', q_above),
                ('verify_grasp', True),
            ]

        if stage == 'ALIGN_WITH_FIRST_SUTURE_PAIR':
            p_pre = self._pair0_entry + np.array([0.0, 0.0, 0.018])
            q_pre = self._ik_tip(p_pre, j6_roll=-1.50, pitch=0.90, seed=self._actual_q)
            return [
                ('arm', q_pre),
                ('verify_grasp', True),
            ]

        if stage == 'VERIFY_SUTURE_RESULT':
            return [('verify_grasp', True)]

        if stage == 'REPOSITION_NEEDLE':
            # Seat needle in Zone D using LIVE post-regrasp T_tool0_to_needle, release to reposition,
            # then dynamically re-grasp the swage half of the live Zone D needle for Pair 1!
            T_cur = self._capture_live_grasp_transform()
            if T_cur is not None:
                q_d_seat, _ = solve_ik_seat_needle_pose(self._repo_needle_center, T_cur)
                p_seat_tool = forward_kinematics(q_d_seat)['tool0'][:3, 3]
                q_d_hover = self._ik_tool(
                    p_seat_tool + np.array([0.0, 0.0, 0.052]), pitch=0.80, roll=float(q_d_seat[-1]), seed=q_d_seat
                )
            else:
                q_d_hover = self._ik_tool(self._repo_hover_xyz, pitch=GRASP_PITCH_ZONE_BD, roll=GRASP_ROLL_ZONE_B)
                q_d_seat = self._ik_tool(
                    self._repo_grasp_xyz, pitch=GRASP_PITCH_ZONE_BD, roll=GRASP_ROLL_ZONE_B, seed=q_d_hover
                )
            return [
                ('arm', q_d_hover),
                ('arm', q_d_seat),
                ('handoff', 'reposition'),
                ('verify_owner', 'reposition'),
                ('gripper', GRIPPER_OPEN_M),
                ('arm', q_d_hover),
                ('plan_live_zone_d_swage_regrasp', True),
            ]

        if stage == 'VERIFY_NEW_GRASP':
            t0_curr = forward_kinematics(self._actual_q)['tool0'][:3, 3]
            q_d_lift = self._ik_tool(
                t0_curr + np.array([0.0, 0.0, 0.052]),
                pitch=GRASP_PITCH_ZONE_BD,
                roll=GRASP_ROLL_ZONE_B,
                seed=self._actual_q,
            )
            return [
                ('verify_grasp', True),
                ('capture_transform', True),
                ('arm', q_d_lift),
                ('verify_grasp', True),
            ]

        if stage == 'DEPOSIT_NEEDLE':
            T_cur = self._capture_live_grasp_transform()
            if T_cur is not None:
                q_b_seat, _ = solve_ik_seat_needle_pose(self._holder_needle_center, T_cur)
                p_seat_tool = forward_kinematics(q_b_seat)['tool0'][:3, 3]
                q_b_hover = self._ik_tool(
                    p_seat_tool + np.array([0.0, 0.0, 0.055]), pitch=0.80, roll=float(q_b_seat[-1]), seed=q_b_seat
                )
            else:
                q_b_hover = self._ik_tool(self._holder_hover_xyz, pitch=GRASP_PITCH_ZONE_BD, roll=GRASP_ROLL_ZONE_B)
                q_b_seat = self._ik_tool(
                    self._holder_grasp_xyz, pitch=GRASP_PITCH_ZONE_BD, roll=GRASP_ROLL_ZONE_B, seed=q_b_hover
                )
            return [
                ('arm', q_b_hover),
                ('arm', q_b_seat),
                ('handoff', 'holder'),
                ('verify_owner', 'holder'),
                ('gripper', GRIPPER_OPEN_M),
                ('arm', q_b_hover),
            ]

        if stage == 'RETURN_HOME':
            return [
                ('arm', HOME_POSE_RAD.copy()),
                ('verify_owner', 'holder'),
            ]

        return []

    def _start_stage(self, idx: int) -> None:
        self._stage_idx = idx
        stage = STAGES[idx]
        self._stage_started_at = time.monotonic()
        self._active_action = None
        self._pair_ctx = None
        self._substep_queue = []

        self.get_logger().info(f'=== STAGE {idx + 1:02d}/15: {stage} ===')
        self._publish_telemetry(stage, f'Started stage {idx + 1}/15')
        self._fsm_ep_pub.publish(String(data=json.dumps({
            'mission_id': self._mission_id,
            'episode_id': f'Stage_{idx + 1:02d}_{stage}',
            'state_id': idx + 1,
            'state_name': stage,
            'status': 'TRANSITION',
        })))

        try:
            if stage == 'EXECUTE_FIRST_SUTURE_PAIR':
                self._start_pair_state_machine(0, float(self._pair0_entry[0]))
            elif stage == 'EXECUTE_NEXT_SUTURE_PAIR':
                self._start_pair_state_machine(1, float(self._pair1_entry[0]))
            else:
                self._substep_queue = self._build_stage_substeps(stage)
        except Exception as exc:
            self._enter_error(f'Stage {stage} planning failed: {exc}')

    def _begin_next_substep(self) -> None:
        if not self._substep_queue:
            return
        act, arg = self._substep_queue.pop(0)
        self._active_action = (act, arg)
        self._action_started_at = time.monotonic()

        if act == 'arm':
            self._send_arm_smooth(arg)
        elif act == 'gripper':
            self._send_gripper(float(arg), 0.7)
        elif act == 'handoff':
            if arg == 'gripper' and self._cli_attach.service_is_ready():
                self._cli_attach.call_async(SetBool.Request(data=True))
            elif arg == 'holder' and self._cli_to_holder.service_is_ready():
                self._cli_to_holder.call_async(Trigger.Request())
            elif arg == 'reposition' and self._cli_to_repo.service_is_ready():
                self._cli_to_repo.call_async(Trigger.Request())
        elif act == 'capture_transform':
            self._capture_live_grasp_transform()
        elif act == 'plan_live_zone_d_swage_regrasp':
            # Compute live swage grasp point directly from actual Zone D needle pose!
            if self._needle_world_xyz is not None:
                T_ndl_zd = pose_to_matrix(self._needle_world_xyz, self._needle_world_quat)
                p_swage_zd = (T_ndl_zd @ np.array([*NEEDLE_GRASP_OFFSET_IN_NEEDLE, 1.0]))[:3]
            else:
                p_swage_zd = self._repo_grasp_xyz.copy()
            q_pre = self._ik_tool(
                p_swage_zd + np.array([0.0, 0.0, 0.032]), pitch=GRASP_PITCH_ZONE_BD, roll=GRASP_ROLL_ZONE_B,
                seed=self._actual_q,
            )
            q_reg = self._ik_tool(
                p_swage_zd, pitch=GRASP_PITCH_ZONE_BD, roll=GRASP_ROLL_ZONE_B, seed=q_pre
            )
            self._substep_queue = [
                ('arm', q_pre),
                ('arm', q_reg),
                ('gripper', GRIPPER_CLOSED_M),
                ('handoff', 'gripper'),
            ] + self._substep_queue

    def _check_active_substep_done(self) -> bool:
        assert self._active_action is not None
        act, arg = self._active_action
        elapsed = time.monotonic() - self._action_started_at

        if act == 'arm':
            assert self._actual_q is not None
            err = float(np.max(np.abs(self._actual_q - np.asarray(arg))))
            return err < 0.035 and elapsed >= 0.4

        if act == 'gripper':
            target_g = float(arg)
            err = abs(self._actual_gripper - target_g)
            if target_g < 0.002:
                return (err < 0.0012 and elapsed >= 0.3) or (elapsed >= 1.1 and self._actual_gripper < 0.0048)
            return err < 0.0012 and elapsed >= 0.3

        if act == 'handoff':
            return elapsed >= 0.35

        if act == 'verify_grasp':
            return self._needle_attached is True

        if act == 'verify_owner':
            owner = self._needle_owner_info.get('owner')
            if self._kinematic_mode:
                return owner == arg
            gz_key = f'gz_{arg}'
            return (
                owner == arg
                and self._needle_owner_info.get(gz_key) == 'attached'
                and self._needle_owner_info.get('gz_gripper') == 'detached'
            )

        return True

    def _finish_current_stage(self) -> None:
        stage = STAGES[self._stage_idx]
        self.get_logger().info(f'--- STAGE {self._stage_idx + 1:02d}/15 VERIFIED: {stage} ---')
        if self._stop_after_stage and stage == self._stop_after_stage:
            self._completed = True
            self._publish_telemetry(f'STOPPED_AFTER_{stage}', 'Single-stage verification complete')
            return
        if self._stage_idx + 1 < len(STAGES):
            self._start_stage(self._stage_idx + 1)
        else:
            self._completed = True
            self._publish_telemetry('MISSION_COMPLETE', 'All 15 stages + dynamic release/regrasp verified!')
            self._fsm_ep_pub.publish(String(data=json.dumps({
                'mission_id': self._mission_id,
                'episode_id': 'MISSION_COMPLETE',
                'state_id': 18,
                'state_name': 'MISSION_COMPLETE',
                'status': 'SUCCESS',
            })))
            self.get_logger().info('=== ALL 15 STAGES + DYNAMIC REGRASP COMPLETED & VERIFIED ===')

    def _tick(self) -> None:
        if self._kinematic_mode and self._actual_q is not None:
            if self._kin_traj_buffer:
                self._actual_q = self._kin_traj_buffer.pop(0)
            js = JointState()
            js.header.stamp = self.get_clock().now().to_msg()
            js.name = list(JOINT_NAMES) + ['gripper_left_finger_joint', 'gripper_right_finger_joint']
            js.position = [float(v) for v in self._actual_q] + [self._actual_gripper, self._actual_gripper]
            self._js_pub.publish(js)

        if self._error_halted or self._completed or not self._auto_start:
            return

        if self._stage_idx == -1:
            if self._actual_q is None:
                self._publish_telemetry('WAITING_JOINT_STATES', 'Waiting for /joint_states')
                return
            if not self._kinematic_mode:
                if self._arm_pub.get_subscription_count() == 0 or self._grip_pub.get_subscription_count() == 0:
                    self._publish_telemetry('WAITING_CONTROLLERS', 'Waiting for arm & gripper controllers')
                    return
                gz_h = self._needle_owner_info.get('gz_holder')
                gz_g = self._needle_owner_info.get('gz_gripper')
                if gz_h != 'attached' or gz_g != 'detached':
                    self._publish_telemetry(
                        'WAITING_NEEDLE_HOLDER_LOCK',
                        f'Confirming needle locked in Zone B holder (holder={gz_h}, gripper={gz_g})'
                    )
                    return
            self._start_stage(0)
            return

        stage = STAGES[self._stage_idx]
        if (time.monotonic() - self._stage_started_at) > self._stage_timeout:
            self._enter_error(f'Timeout ({self._stage_timeout:.1f}s) in stage {stage}')
            return

        # Dedicated 12-substate dynamic release/regrasp engine for Stages 09 and 13
        if self._pair_ctx is not None:
            if self._tick_pair_state_machine():
                self._finish_current_stage()
            return

        if self._active_action is None:
            if self._substep_queue:
                self._begin_next_substep()
            else:
                self._finish_current_stage()
            return

        if self._check_active_substep_done():
            self._active_action = None
            if self._substep_queue:
                self._begin_next_substep()


def main() -> None:
    rclpy.init()
    node = SuturingMissionController()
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
