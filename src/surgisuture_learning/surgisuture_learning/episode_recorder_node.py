"""ROS 2 Synchronized Multi-Modal Episode Recorder Node for SURGISUTURE AI.

Records Master/Slave demonstrations and FSM episodes into LeRobot/ACT/Diffusion-ready format,
strictly separating gripper command (action) from measured observations (no fabricated sensor).
"""

import json
import os
from typing import List, Optional
import yaml

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, WrenchStamped
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import Image, JointState
from std_msgs.msg import Bool, Int32MultiArray, String
from std_srvs.srv import Trigger
from surgisuture_interfaces.msg import JointFeedbackState, SuturingPointPair
from tf2_ros import Buffer, TransformListener
from trajectory_msgs.msg import JointTrajectory

from surgisuture_learning.episode_schema import EpisodeFrame, EpisodeWriter


class EpisodeRecorderNode(Node):
    def __init__(self) -> None:
        super().__init__('surgisuture_episode_recorder')
        share = get_package_share_directory('surgisuture_learning')
        default_cfg = os.path.join(share, 'config', 'episode_recorder.yaml')

        self.declare_parameter('config_file', default_cfg)
        self.declare_parameter('output_dir', '')
        self.declare_parameter('mission_id', '')
        self.declare_parameter('auto_record', True)

        with open(str(self.get_parameter('config_file').value), 'r', encoding='utf-8') as f:
            cfg = yaml.safe_load(f)['recorder']

        self._output_dir = str(self.get_parameter('output_dir').value) or cfg['output_dir']
        self._mission_id = str(self.get_parameter('mission_id').value) or cfg['mission_id']
        self._arch_version = str(cfg.get('robot_architecture_version', 'surgisuture_4dof_v1'))
        self._cal_version = str(cfg.get('calibration_version', 'joint_calibration_4dof_v1'))
        self._rate_hz = float(cfg.get('sample_rate_hz', 20.0))
        self._arm_joints: List[str] = list(cfg['arm_joint_names'])
        self._arm_dof: int = len(self._arm_joints)
        self._gripper_has_sensor = bool(cfg.get('gripper_has_position_sensor', False))

        # Latest cached synchronized state (dynamic length = self._arm_dof, zero hardcoded 6!)
        self._fsm_state_id = 0
        self._fsm_state_name = 'INITIALIZATION'
        self._safety_state_name = 'UNKNOWN'
        self._operator_intervention = False
        self._master_q: Optional[List[float]] = None
        self._slave_q: List[float] = [0.0] * self._arm_dof
        self._slave_vel: List[float] = [0.0] * self._arm_dof
        self._slave_target_q: Optional[List[float]] = None
        self._servo_cmd_deg: Optional[List[float]] = None
        self._servo_fb_deg: Optional[List[float]] = None
        self._saturation_flags: Optional[List[bool]] = None
        self._comm_latency_ms: Optional[float] = None
        self._tracking_err: Optional[List[float]] = None
        self._gz_sim_time_ns: Optional[int] = None
        self._data_valid: bool = True
        self._pwm_us: Optional[List[int]] = None
        self._gripper_cmd: float = 0.0
        self._gripper_source: str = 'commanded_open_loop'
        self._needle_pose: List[float] = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0]
        self._entry_xyz: List[float] = [0.350, -0.040, 0.080]
        self._exit_xyz: List[float] = [0.350, -0.020, 0.080]
        self._collision_event = False
        self._contact_dist_mm: Optional[float] = None
        self._reaction_wrench: List[float] = [0.0] * 6
        self._interaction_regime: str = 'FREE_SPACE'
        self._punctured: bool = False
        self._penetration_depth_mm: float = 0.0
        self._max_def_mm: float = 0.0
        self._incision_opening_mm: float = 0.0
        self._latest_cam_stamp: Optional[str] = None

        self._tf_buf = Buffer()
        self._tf_lis = TransformListener(self._tf_buf, self)

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, '/suturing/fsm/state', self._on_fsm_state, 10)
        self.create_subscription(String, '/suturing/fsm/episode_event', self._on_episode_event, 10)
        self.create_subscription(JointState, '/joint_states', self._on_joint_states, 20)
        self.create_subscription(JointState, '/master/joint_states', self._on_master_joint_states, 10)
        self.create_subscription(String, '/master_teleop/sync_telemetry', self._on_sync_telemetry, 10)
        self.create_subscription(String, '/physical_slave/telemetry', self._on_physical_slave_telemetry, 10)
        self.create_subscription(String, '/hardware/safety_state_detail', self._on_safety_detail, 10)
        self.create_subscription(String, '/commissioning/mapping_diagnostics', self._on_mapping_diag, 10)
        self.create_subscription(JointFeedbackState, '/teleop/joint_feedback', self._on_teleop_fb, 10)
        self.create_subscription(Int32MultiArray, '/hardware/pca9685/pwm_commands', self._on_pwm, 10)
        self.create_subscription(JointTrajectory, '/gripper_controller/joint_trajectory', self._on_gripper_cmd, 10)
        self.create_subscription(PoseStamped, '/suturing/needle_pose', self._on_needle_pose, 10)
        self.create_subscription(SuturingPointPair, '/suturing/target_points', self._on_targets, latched)
        self.create_subscription(String, '/suturing/contact_state', self._on_contact, 10)
        self.create_subscription(WrenchStamped, '/cosim/reaction_wrench', self._on_wrench, 10)
        self.create_subscription(String, '/cosim/interaction_state', self._on_interaction_state, 10)
        self.create_subscription(Bool, '/suturing/collision_alarm', self._on_collision, 10)
        self.create_subscription(Image, str(cfg.get('camera_topic', '/camera/image_raw')), self._on_image, 5)

        self._status_pub = self.create_publisher(String, '/learning/recorder_status', 10)
        self.create_service(Trigger, '/learning/start_episode', self._srv_start)
        self.create_service(Trigger, '/learning/stop_episode', self._srv_stop)

        self._ep_seq = 0
        self._writer: Optional[EpisodeWriter] = None
        if bool(self.get_parameter('auto_record').value):
            self._start_new_episode('Episode_001_Go_Home')

        self._timer = self.create_timer(1.0 / self._rate_hz, self._on_sample_tick)
        self.get_logger().info(
            f'EpisodeRecorderNode ready ({self._rate_hz:.1f} Hz, output={self._output_dir})'
        )

    def _start_new_episode(self, tag: str) -> str:
        if self._writer is not None:
            meta = self._writer.finalize('SUCCESS' if not self._operator_intervention else 'ABORTED')
            self.get_logger().info(f"Closed episode {meta['episode_id']} ({meta['num_frames']} frames)")
        self._ep_seq += 1
        ep_id = f'ep_{self._ep_seq:03d}_{tag}'
        self._writer = EpisodeWriter(
            self._output_dir,
            self._mission_id,
            ep_id,
            self._rate_hz,
            joint_names=self._arm_joints,
            robot_architecture_version=self._arch_version,
            calibration_version=self._cal_version,
        )
        return ep_id

    def _on_fsm_state(self, msg: String) -> None:
        try:
            d = json.loads(msg.data)
            self._fsm_state_id = int(d.get('state_id', 0))
            self._fsm_state_name = str(d.get('state_name', 'UNKNOWN'))
            self._operator_intervention = bool(d.get('motion_halted', False))
        except Exception:
            pass

    def _on_episode_event(self, msg: String) -> None:
        try:
            d = json.loads(msg.data)
            tag = str(d.get('episode_id', f'state_{self._fsm_state_id:02d}'))
            status = str(d.get('status', 'TRANSITION'))
            if status in ('OPERATOR_ABORT', 'FAILED_COLLISION', 'TIMEOUT_ERROR'):
                if self._writer is not None:
                    self._writer.finalize('FAILED')
                    self._writer = None
            elif self._fsm_state_name == 'MISSION_COMPLETE':
                if self._writer is not None:
                    self._writer.finalize('SUCCESS')
                    self._writer = None
            else:
                self._start_new_episode(tag)
        except Exception:
            pass

    def _on_joint_states(self, msg: JointState) -> None:
        name_map = dict(zip(msg.name, msg.position))
        vel_map = dict(zip(msg.name, msg.velocity)) if msg.velocity else {}
        self._slave_q = [float(name_map.get(j, self._slave_q[i])) for i, j in enumerate(self._arm_joints)]
        self._slave_vel = [float(vel_map.get(j, self._slave_vel[i])) for i, j in enumerate(self._arm_joints)]

    def _on_master_joint_states(self, msg: JointState) -> None:
        if msg.name:
            nmap = dict(zip(msg.name, msg.position))
            if all(j in nmap for j in self._arm_joints):
                self._master_q = [float(nmap[j]) for j in self._arm_joints]
                return
        if len(msg.position) >= self._arm_dof:
            self._master_q = [float(x) for x in msg.position[: self._arm_dof]]

    def _on_physical_slave_telemetry(self, msg: String) -> None:
        try:
            d = json.loads(msg.data)
            self._safety_state_name = str(d.get('state_name', self._safety_state_name))
            fb = d.get('servo_meas_deg')
            if isinstance(fb, list):
                self._servo_fb_deg = [float(v) if v is not None else float('nan') for v in fb]
            req = d.get('servo_requested_deg')
            if isinstance(req, list):
                self._servo_cmd_deg = [float(v) if v is not None else float('nan') for v in req]
            self._data_valid = bool(d.get('has_valid_feedback', self._data_valid))
        except Exception:
            pass

    def _on_safety_detail(self, msg: String) -> None:
        try:
            d = json.loads(msg.data)
            if d.get('state_name'):
                self._safety_state_name = str(d['state_name'])
        except Exception:
            pass

    def _on_mapping_diag(self, msg: String) -> None:
        try:
            d = json.loads(msg.data)
            cl = d.get('clamped')
            if isinstance(cl, list):
                self._saturation_flags = [bool(x) for x in cl]
        except Exception:
            pass

    def _on_sync_telemetry(self, msg: String) -> None:
        try:
            d = json.loads(msg.data)
            if d.get('target_slave_rad'):
                self._slave_target_q = [float(x) for x in d['target_slave_rad']]
            if d.get('tracking_error_rad'):
                self._tracking_err = [float(x) for x in d['tracking_error_rad']]
            clocks = d.get('clocks') or {}
            if clocks.get('gazebo_sim_time_ns') is not None:
                self._gz_sim_time_ns = int(clocks['gazebo_sim_time_ns'])
            if d.get('sw_comm_latency_ms') is not None:
                self._comm_latency_ms = float(d['sw_comm_latency_ms'])
            self._data_valid = bool(d.get('data_valid', True))
        except Exception:
            pass

    def _on_teleop_fb(self, msg: JointFeedbackState) -> None:
        if msg.master_measured_positions:
            self._master_q = [float(x) for x in msg.master_measured_positions]

    def _on_pwm(self, msg: Int32MultiArray) -> None:
        self._pwm_us = [int(x) for x in msg.data]

    def _on_gripper_cmd(self, msg: JointTrajectory) -> None:
        if msg.points and msg.points[-1].positions:
            self._gripper_cmd = float(msg.points[-1].positions[0])

    def _on_needle_pose(self, msg: PoseStamped) -> None:
        p, q = msg.pose.position, msg.pose.orientation
        self._needle_pose = [p.x, p.y, p.z, q.x, q.y, q.z, q.w]

    def _on_targets(self, msg: SuturingPointPair) -> None:
        self._entry_xyz = [msg.entry_point.x, msg.entry_point.y, msg.entry_point.z]
        self._exit_xyz = [msg.exit_point.x, msg.exit_point.y, msg.exit_point.z]

    def _on_contact(self, msg: String) -> None:
        try:
            d = json.loads(msg.data)
            self._contact_dist_mm = float(d.get('distance_to_surface_mm', 0.0))
        except Exception:
            pass

    def _on_wrench(self, msg: WrenchStamped) -> None:
        f, t = msg.wrench.force, msg.wrench.torque
        self._reaction_wrench = [f.x, f.y, f.z, t.x, t.y, t.z]

    def _on_interaction_state(self, msg: String) -> None:
        try:
            d = json.loads(msg.data)
            self._interaction_regime = str(d.get('regime', 'FREE_SPACE'))
            self._punctured = bool(d.get('punctured', False))
            self._penetration_depth_mm = float(d.get('penetration_depth_mm', 0.0))
            self._max_def_mm = float(d.get('max_deformation_mm', 0.0))
            self._incision_opening_mm = float(d.get('incision_opening_mm', 0.0))
        except Exception:
            pass

    def _on_collision(self, msg: Bool) -> None:
        self._collision_event = bool(msg.data)

    def _on_image(self, msg: Image) -> None:
        self._latest_cam_stamp = f'cam_{msg.header.stamp.sec}_{msg.header.stamp.nanosec}.raw'

    def _lookup_ee_pose(self) -> List[float]:
        try:
            tf = self._tf_buf.lookup_transform('base_link', 'tool0', rclpy.time.Time())
            t, r = tf.transform.translation, tf.transform.rotation
            return [t.x, t.y, t.z, r.x, r.y, r.z, r.w]
        except Exception:
            return [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0]

    def _on_sample_tick(self) -> None:
        if self._writer is None:
            return
        fr = EpisodeFrame(
            timestamp_ns=int(self.get_clock().now().nanoseconds),
            mission_id=self._mission_id,
            episode_id=self._writer.episode_id,
            fsm_state_id=self._fsm_state_id,
            fsm_state_name=self._fsm_state_name,
            master_joint_positions_rad=self._master_q,
            slave_measured_joint_positions_rad=list(self._slave_q),
            gripper_has_position_sensor=self._gripper_has_sensor,
            gripper_measured_position=None,  # Strictly None: no gripper sensor on MG996R 360
            ee_pose_world=self._lookup_ee_pose(),
            estimated_needle_pose_world=list(self._needle_pose),
            camera_frame_ref=self._latest_cam_stamp,
            target_entry_xyz=list(self._entry_xyz),
            target_exit_xyz=list(self._exit_xyz),
            pwm_commands_us=self._pwm_us,
            gripper_command=self._gripper_cmd,
            collision_event=self._collision_event,
            contact_distance_mm=self._contact_dist_mm,
            interaction_regime=self._interaction_regime,
            punctured=self._punctured,
            penetration_depth_mm=self._penetration_depth_mm,
            reaction_wrench_n_nm=list(self._reaction_wrench),
            max_silicone_deformation_mm=self._max_def_mm,
            incision_opening_mm=self._incision_opening_mm,
            operator_intervention=self._operator_intervention,
            slave_target_action_rad=list(self._slave_target_q) if self._slave_target_q else None,
            slave_measured_joint_velocities_rad_s=list(self._slave_vel),
            tracking_error_rad=list(self._tracking_err) if self._tracking_err else None,
            gazebo_sim_time_ns=self._gz_sim_time_ns,
            data_valid=self._data_valid,
            joint_names=list(self._arm_joints),
            servo_shaft_commands_deg=list(self._servo_cmd_deg) if self._servo_cmd_deg else None,
            servo_shaft_feedback_deg=list(self._servo_fb_deg) if self._servo_fb_deg else None,
            gripper_source=self._gripper_source,
            safety_state_name=self._safety_state_name,
            saturation_flags=list(self._saturation_flags) if self._saturation_flags else None,
            comm_latency_ms=self._comm_latency_ms,
            calibration_version=self._cal_version,
            robot_architecture_version=self._arch_version,
        )
        self._writer.append(fr)
        self._status_pub.publish(String(data=json.dumps({
            'recording': True,
            'episode_id': self._writer.episode_id,
            'frames': len(self._writer.frames),
        })))

    def _srv_start(self, _req: Trigger.Request, res: Trigger.Response) -> Trigger.Response:
        ep_id = self._start_new_episode(f'state_{self._fsm_state_id:02d}_{self._fsm_state_name}')
        res.success = True
        res.message = f'Started recording {ep_id}'
        return res

    def _srv_stop(self, _req: Trigger.Request, res: Trigger.Response) -> Trigger.Response:
        if self._writer is None:
            res.success = False
            res.message = 'No active episode.'
            return res
        meta = self._writer.finalize('SUCCESS')
        self._writer = None
        res.success = True
        res.message = json.dumps(meta)
        return res

    def shutdown_flush(self) -> None:
        if self._writer is not None:
            self._writer.finalize('SUCCESS')
            self._writer = None


def main() -> None:
    rclpy.init()
    node = EpisodeRecorderNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown_flush()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
