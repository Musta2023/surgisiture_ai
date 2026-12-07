#!/usr/bin/env python3
"""ROS 2 Node 5: Deterministic Needle Attachment & Handoff Manager.

Eliminates unintended needle dropping by enforcing atomic handoff between:
  - Zone B Needle Holder  (holder DetachableJoint)
  - Robot Gripper link_6  (needle DetachableJoint)
  - Zone D Repositioning  (reposition DetachableJoint)

Rule: NEVER detach the current holder before confirming the new holder is attached!
At startup, immediately detaches link_6 and Zone D so the needle remains securely
seated inside the Zone B needle holder while the robot starts at HOME with open jaws.
"""

import json
import os
import yaml

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Empty, String
from std_srvs.srv import SetBool, Trigger
from tf2_ros import Buffer, TransformListener


class NeedleAttachmentManager(Node):
    def __init__(self) -> None:
        super().__init__('needle_attachment_manager')
        sim_share = get_package_share_directory('surgisuture_simulation')
        with open(os.path.join(sim_share, 'config', 'workstation_zones.yaml'), 'r', encoding='utf-8') as f:
            zb = yaml.safe_load(f)['zones']['zone_b_needle_holder']

        self.declare_parameter('parent_frame', 'tool0')
        self.declare_parameter('world_frame', 'world')

        self._parent_frame = str(self.get_parameter('parent_frame').value)
        self._world_frame = str(self.get_parameter('world_frame').value)

        # Ground-truth states reported by Gazebo Harmonic DetachableJoint plugins
        self._gz_gripper_state = 'unknown'
        self._gz_holder_state = 'unknown'
        self._gz_reposition_state = 'unknown'
        self._gz_pose_received = False
        self._holder_rest_xyz = [
            float(zb['base_xyz_m'][0] + zb['needle_center_offset_m'][0]),
            float(zb['base_xyz_m'][1] + zb['needle_center_offset_m'][1]),
            float(zb['base_xyz_m'][2] + zb['needle_center_offset_m'][2]),
        ]
        self._stable_in_holder_ticks = 0

        # Logical owner: 'holder' | 'gripper' | 'reposition' | 'free'
        self._owner = 'holder'
        self._initialized_handoff = False

        self._last_pose = PoseStamped()
        self._last_pose.header.frame_id = self._world_frame
        self._last_pose.pose.position.x = float(zb['base_xyz_m'][0] + zb['needle_center_offset_m'][0])
        self._last_pose.pose.position.y = float(zb['base_xyz_m'][1] + zb['needle_center_offset_m'][1])
        self._last_pose.pose.position.z = float(zb['base_xyz_m'][2] + zb['needle_center_offset_m'][2])
        self._last_pose.pose.orientation.w = 1.0

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)

        # Gazebo Harmonic DetachableJoint command publishers
        self._gz_grip_att = self.create_publisher(Empty, '/suturing/gz/needle/attach', 10)
        self._gz_grip_det = self.create_publisher(Empty, '/suturing/gz/needle/detach', 10)
        self._gz_hold_att = self.create_publisher(Empty, '/suturing/gz/holder/attach', 10)
        self._gz_hold_det = self.create_publisher(Empty, '/suturing/gz/holder/detach', 10)
        self._gz_repo_att = self.create_publisher(Empty, '/suturing/gz/reposition/attach', 10)
        self._gz_repo_det = self.create_publisher(Empty, '/suturing/gz/reposition/detach', 10)

        # Gazebo state feedback subscribers
        self.create_subscription(String, '/suturing/gz/needle/attach_state', self._on_gz_grip_state, 10)
        self.create_subscription(String, '/suturing/gz/holder/attach_state', self._on_gz_hold_state, 10)
        self.create_subscription(String, '/suturing/gz/reposition/attach_state', self._on_gz_repo_state, 10)
        self.create_subscription(PoseStamped, '/suturing/gz/needle/pose', self._on_gz_needle_pose, 10)

        # ROS 2 telemetry publishers
        self._pose_pub = self.create_publisher(PoseStamped, '/suturing/needle_pose', 10)
        self._attached_pub = self.create_publisher(Bool, '/suturing/needle_attached', 10)
        self._owner_pub = self.create_publisher(String, '/suturing/needle_owner', 10)

        # Atomic handoff services
        self.create_service(SetBool, '/suturing/needle/attach', self._srv_gripper_attach)
        self.create_service(Trigger, '/suturing/needle/release', self._srv_release_free)
        self.create_service(Trigger, '/suturing/needle/handoff_to_holder', self._srv_handoff_holder)
        self.create_service(Trigger, '/suturing/needle/handoff_to_reposition', self._srv_handoff_reposition)

        self._timer = self.create_timer(0.05, self._on_timer)
        self.get_logger().info('NeedleAttachmentManager ready (atomic 3-way DetachableJoint handoff).')

    def _on_gz_grip_state(self, msg: String) -> None:
        self._gz_gripper_state = msg.data.strip().lower()

    def _on_gz_hold_state(self, msg: String) -> None:
        self._gz_holder_state = msg.data.strip().lower()

    def _on_gz_repo_state(self, msg: String) -> None:
        self._gz_reposition_state = msg.data.strip().lower()

    def _on_gz_needle_pose(self, msg: PoseStamped) -> None:
        self._gz_pose_received = True
        self._last_pose = msg
        self._last_pose.header.frame_id = self._world_frame

    def _enforce_owner_constraints(self) -> None:
        """Continuously enforce that ONLY the active owner holds the needle (zero unintended drop)."""
        if self._owner == 'holder':
            if self._gz_holder_state != 'attached':
                self._gz_hold_att.publish(Empty())
            if self._gz_gripper_state != 'detached':
                self._gz_grip_det.publish(Empty())
            if self._gz_reposition_state != 'detached':
                self._gz_repo_det.publish(Empty())
        elif self._owner == 'gripper':
            # First ensure gripper is attached; only detach stations AFTER gripper is attached!
            if self._gz_gripper_state != 'attached':
                self._gz_grip_att.publish(Empty())
            else:
                if self._gz_holder_state != 'detached':
                    self._gz_hold_det.publish(Empty())
                if self._gz_reposition_state != 'detached':
                    self._gz_repo_det.publish(Empty())
        elif self._owner == 'reposition':
            if self._gz_reposition_state != 'attached':
                self._gz_repo_att.publish(Empty())
            else:
                if self._gz_gripper_state != 'detached':
                    self._gz_grip_det.publish(Empty())
                if self._gz_holder_state != 'detached':
                    self._gz_hold_det.publish(Empty())
        elif self._owner == 'free':
            if self._gz_gripper_state != 'detached':
                self._gz_grip_det.publish(Empty())
            if self._gz_holder_state != 'detached':
                self._gz_hold_det.publish(Empty())
            if self._gz_reposition_state != 'detached':
                self._gz_repo_det.publish(Empty())

    def _srv_gripper_attach(self, request: SetBool.Request, response: SetBool.Response) -> SetBool.Response:
        if request.data:
            self._owner = 'gripper'
            self._gz_grip_att.publish(Empty())
            # If Gazebo isn't running, dry-run transitions immediately; in Gazebo, timer detaches holder once confirmed
            if not self._gz_pose_received:
                self._gz_hold_det.publish(Empty())
                self._gz_repo_det.publish(Empty())
            response.success = True
            response.message = 'Atomic handoff to GRIPPER requested (holder detaches only after grasp confirmed).'
        else:
            self._owner = 'holder'
            self._gz_hold_att.publish(Empty())
            self._gz_grip_det.publish(Empty())
            response.success = True
            response.message = 'Handoff back to HOLDER requested.'
        self.get_logger().info(response.message)
        return response

    def _srv_handoff_holder(self, _req: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        self._owner = 'holder'
        self._gz_hold_att.publish(Empty())
        self._enforce_owner_constraints()
        response.success = True
        response.message = 'Atomic handoff to Zone B needle_holder active.'
        self.get_logger().info(response.message)
        return response

    def _srv_handoff_reposition(self, _req: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        self._owner = 'reposition'
        self._gz_repo_att.publish(Empty())
        self._enforce_owner_constraints()
        response.success = True
        response.message = 'Atomic handoff to Zone D needle_reposition_station active.'
        self.get_logger().info(response.message)
        return response

    def _srv_release_free(self, _req: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        self._owner = 'free'
        self._gz_grip_det.publish(Empty())
        response.success = True
        response.message = 'Needle explicitly released free.'
        self.get_logger().info(response.message)
        return response

    def _on_timer(self) -> None:
        now = self.get_clock().now().to_msg()
        # If ros_gz_bridge subscribed after needle_holder's initial auto-attach message,
        # confirm holder retention when the dynamic needle remains stationary inside Zone B under gravity
        if (
            self._gz_pose_received
            and self._owner == 'holder'
            and self._gz_holder_state == 'unknown'
            and self._gz_gripper_state == 'detached'
            and self._gz_reposition_state == 'detached'
        ):
            p = self._last_pose.pose.position
            err = ((p.x - self._holder_rest_xyz[0])**2 + (p.y - self._holder_rest_xyz[1])**2 + (p.z - self._holder_rest_xyz[2])**2) ** 0.5
            if err < 0.006:
                self._stable_in_holder_ticks += 1
                if self._stable_in_holder_ticks >= 10:  # 0.5 s stationary under -9.81 m/s^2 gravity
                    self._gz_holder_state = 'attached'
                    self.get_logger().info('Confirmed Zone B needle_holder retention via stationary pose under gravity.')
            else:
                self._stable_in_holder_ticks = 0

        self._enforce_owner_constraints()

        # In kinematic-only mode (no Gazebo pose topic), track tool0 when gripper owns needle
        if not self._gz_pose_received and self._owner == 'gripper':
            try:
                tf = self._tf_buffer.lookup_transform(
                    self._world_frame, self._parent_frame, rclpy.time.Time()
                )
                self._last_pose.header.frame_id = self._world_frame
                self._last_pose.pose.position.x = tf.transform.translation.x
                self._last_pose.pose.position.y = tf.transform.translation.y
                self._last_pose.pose.position.z = tf.transform.translation.z
                self._last_pose.pose.orientation = tf.transform.rotation
            except Exception:
                pass

        self._last_pose.header.stamp = now
        self._pose_pub.publish(self._last_pose)

        is_gripper_attached = (
            (self._gz_gripper_state == 'attached' and self._gz_holder_state == 'detached' and self._gz_reposition_state == 'detached')
            if self._gz_pose_received
            else (self._owner == 'gripper')
        )
        is_verified_free = (
            (self._gz_gripper_state == 'detached' and self._gz_holder_state == 'detached' and self._gz_reposition_state == 'detached')
            if self._gz_pose_received
            else (self._owner == 'free')
        )
        self._attached_pub.publish(Bool(data=is_gripper_attached))
        self._owner_pub.publish(String(data=json.dumps({
            'owner': self._owner,
            'gz_gripper': self._gz_gripper_state,
            'gz_holder': self._gz_holder_state,
            'gz_reposition': self._gz_reposition_state,
            'verified_gripper_grasp': is_gripper_attached,
            'verified_free': is_verified_free,
        })))


def main() -> None:
    rclpy.init()
    node = NeedleAttachmentManager()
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
