#!/usr/bin/env python3
"""Publishes all 9 surgical workstation TF frames aligned with the existing URDF tree.

Frames published (in addition to existing robot URDF base_link..link_6/tool0):
  - gripper_link             (child of link_6 at gripper guide face x=0.08022 m)
  - needle_holder_frame      (child of base_link, Zone B)
  - needle_grasp_frame       (child of needle_holder_frame)
  - needle_reposition_frame  (child of base_link, Zone D)
  - silicone_frame           (child of base_link, Zone C surface)
  - incision_frame           (child of silicone_frame)
  - suture_target_frame      (child of base_link, dynamic from /suturing/target_points)
  - needle_frame             (child of base_link, dynamic: tracks tool0 when attached else holder)
"""

import os
import yaml

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import TransformStamped
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool
from surgisuture_interfaces.msg import SuturingPointPair
from tf2_ros import Buffer, StaticTransformBroadcaster, TransformBroadcaster, TransformListener


def _make_tf(parent: str, child: str, xyz, stamp) -> TransformStamped:
    t = TransformStamped()
    t.header.stamp = stamp
    t.header.frame_id = parent
    t.child_frame_id = child
    t.transform.translation.x = float(xyz[0])
    t.transform.translation.y = float(xyz[1])
    t.transform.translation.z = float(xyz[2])
    t.transform.rotation.w = 1.0
    return t


class WorkstationTFBroadcaster(Node):
    def __init__(self) -> None:
        super().__init__('workstation_tf_broadcaster')
        sim_share = get_package_share_directory('surgisuture_simulation')
        default_cfg = os.path.join(sim_share, 'config', 'workstation_zones.yaml')
        self.declare_parameter('zones_file', default_cfg)

        with open(str(self.get_parameter('zones_file').value), 'r', encoding='utf-8') as f:
            self._zones = yaml.safe_load(f)['zones']

        self._static_bc = StaticTransformBroadcaster(self)
        self._dyn_bc = TransformBroadcaster(self)
        self._tf_buf = Buffer()
        self._tf_lis = TransformListener(self._tf_buf, self)

        self._attached = False
        zb = self._zones['zone_b_needle_holder']
        zc = self._zones['zone_c_silicone_pad']
        zd = self._zones['zone_d_reposition_station']

        self._needle_rest_xyz = [
            zb['base_xyz_m'][i] + zb['needle_center_offset_m'][i] for i in range(3)
        ]
        p0 = zc['suture_pairs'][0]['entry_xyz_m']
        self._target_xyz = [float(p0[0]), float(p0[1]), float(p0[2])]

        now = self.get_clock().now().to_msg()
        static_tfs = [
            _make_tf('link_6', 'gripper_link', [0.08022, 0.0, 0.0], now),
            _make_tf('base_link', 'needle_holder_frame', zb['base_xyz_m'], now),
            _make_tf('needle_holder_frame', 'needle_grasp_frame', zb['needle_grasp_offset_m'], now),
            _make_tf('base_link', 'needle_reposition_frame', [zd['base_xyz_m'][0], zd['base_xyz_m'][1], zd['reposition_z_m']], now),
            _make_tf('base_link', 'silicone_frame', zc['surface_xyz_m'], now),
            _make_tf('silicone_frame', 'incision_frame', [0.0, 0.0, 0.0], now),
            _make_tf('needle_frame', 'needle_tip_frame', [0.0, 0.015608, -0.003520], now),
        ]
        self._static_bc.sendTransform(static_tfs)

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(SuturingPointPair, '/suturing/target_points', self._on_target, latched)
        self.create_subscription(Bool, '/suturing/needle_attached', self._on_attached, 10)
        self._timer = self.create_timer(0.05, self._on_timer)
        self.get_logger().info('WorkstationTFBroadcaster active (all 9 surgical TF frames published).')

    def _on_target(self, msg: SuturingPointPair) -> None:
        self._target_xyz = [
            0.5 * (msg.entry_point.x + msg.exit_point.x),
            0.5 * (msg.entry_point.y + msg.exit_point.y),
            0.5 * (msg.entry_point.z + msg.exit_point.z),
        ]

    def _on_attached(self, msg: Bool) -> None:
        self._attached = bool(msg.data)

    def _on_timer(self) -> None:
        if not rclpy.ok():
            return
        now = self.get_clock().now().to_msg()
        t_target = _make_tf('base_link', 'suture_target_frame', self._target_xyz, now)
        t_needle = _make_tf('base_link', 'needle_frame', self._needle_rest_xyz, now)

        if self._attached:
            try:
                tf_tool = self._tf_buf.lookup_transform('base_link', 'tool0', rclpy.time.Time())
                t_needle.transform = tf_tool.transform
            except Exception:
                pass
        self._dyn_bc.sendTransform([t_target, t_needle])


def main() -> None:
    rclpy.init()
    node = WorkstationTFBroadcaster()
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
