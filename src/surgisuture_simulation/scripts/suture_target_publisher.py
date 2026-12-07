#!/usr/bin/env python3
"""ROS 2 Node 4: Publishes configurable suture entry/exit targets and RViz/Gazebo visualization markers."""

import os
import yaml

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Point
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from surgisuture_interfaces.msg import SuturingPointPair
from visualization_msgs.msg import Marker, MarkerArray


class SutureTargetPublisher(Node):
    def __init__(self) -> None:
        super().__init__('suture_target_publisher')
        sim_share = get_package_share_directory('surgisuture_simulation')
        default_yaml = os.path.join(sim_share, 'config', 'suture_targets.yaml')
        self.declare_parameter('targets_file', default_yaml)
        self.declare_parameter('publish_rate_hz', 2.0)

        with open(str(self.get_parameter('targets_file').value), 'r', encoding='utf-8') as f:
            self._cfg = yaml.safe_load(f)

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._pair_pub = self.create_publisher(SuturingPointPair, '/suturing/target_points', latched)
        self._marker_pub = self.create_publisher(MarkerArray, '/suturing/target_markers', latched)

        rate = max(0.2, float(self.get_parameter('publish_rate_hz').value))
        self._timer = self.create_timer(1.0 / rate, self._publish)
        self._publish()
        self.get_logger().info('SutureTargetPublisher active on /suturing/target_points and /suturing/target_markers')

    def _publish(self) -> None:
        now = self.get_clock().now().to_msg()
        frame = str(self._cfg.get('frame_id', 'world'))
        ep = self._cfg['entry_point']
        xp = self._cfg['exit_point']
        surf = self._cfg['silicone_surface']

        pair = SuturingPointPair()
        pair.header.stamp = now
        pair.header.frame_id = frame
        pair.pair_index = int(self._cfg.get('pair_index', 0))
        pair.entry_point.x, pair.entry_point.y, pair.entry_point.z = float(ep['x']), float(ep['y']), float(ep['z'])
        pair.exit_point.x, pair.exit_point.y, pair.exit_point.z = float(xp['x']), float(xp['y']), float(xp['z'])
        norm = surf['surface_normal']
        pair.surface_normal.x, pair.surface_normal.y, pair.surface_normal.z = float(norm[0]), float(norm[1]), float(norm[2])
        pair.confidence = 1.0
        pair.operator_approved = True
        self._pair_pub.publish(pair)

        markers = MarkerArray()
        # Green Entry Sphere
        m_in = Marker()
        m_in.header.frame_id = frame
        m_in.header.stamp = now
        m_in.ns = 'suture_targets'
        m_in.id = 0
        m_in.type = Marker.SPHERE
        m_in.action = Marker.ADD
        m_in.pose.position = pair.entry_point
        m_in.pose.orientation.w = 1.0
        r_in = float(ep.get('marker_radius_m', 0.0025)) * 2.0
        m_in.scale.x = m_in.scale.y = m_in.scale.z = r_in
        m_in.color.r, m_in.color.g, m_in.color.b, m_in.color.a = [float(c) for c in ep['color_rgba']]
        markers.markers.append(m_in)

        # Red Exit Sphere
        m_out = Marker()
        m_out.header.frame_id = frame
        m_out.header.stamp = now
        m_out.ns = 'suture_targets'
        m_out.id = 1
        m_out.type = Marker.SPHERE
        m_out.action = Marker.ADD
        m_out.pose.position = pair.exit_point
        m_out.pose.orientation.w = 1.0
        r_out = float(xp.get('marker_radius_m', 0.0025)) * 2.0
        m_out.scale.x = m_out.scale.y = m_out.scale.z = r_out
        m_out.color.r, m_out.color.g, m_out.color.b, m_out.color.a = [float(c) for c in xp['color_rgba']]
        markers.markers.append(m_out)

        # Blue Desired Needle Trajectory Line Strip
        m_traj = Marker()
        m_traj.header.frame_id = frame
        m_traj.header.stamp = now
        m_traj.ns = 'suture_trajectory'
        m_traj.id = 2
        m_traj.type = Marker.LINE_STRIP
        m_traj.action = Marker.ADD
        m_traj.pose.orientation.w = 1.0
        m_traj.scale.x = 0.0015
        tc = self._cfg['trajectory']['color_rgba']
        m_traj.color.r, m_traj.color.g, m_traj.color.b, m_traj.color.a = [float(c) for c in tc]
        for wp in self._cfg['trajectory']['waypoints_xyz']:
            p = Point(x=float(wp['xyz'][0]), y=float(wp['xyz'][1]), z=float(wp['xyz'][2]))
            m_traj.points.append(p)
        markers.markers.append(m_traj)

        # Linear Incision Line Marker
        m_inc = Marker()
        m_inc.header.frame_id = frame
        m_inc.header.stamp = now
        m_inc.ns = 'silicone_incision'
        m_inc.id = 3
        m_inc.type = Marker.LINE_STRIP
        m_inc.action = Marker.ADD
        m_inc.pose.orientation.w = 1.0
        m_inc.scale.x = 0.003
        m_inc.color.r, m_inc.color.g, m_inc.color.b, m_inc.color.a = 0.65, 0.08, 0.10, 1.0
        s0, s1 = surf['incision_start'], surf['incision_end']
        m_inc.points = [
            Point(x=float(s0[0]), y=float(s0[1]), z=float(s0[2])),
            Point(x=float(s1[0]), y=float(s1[1]), z=float(s1[2])),
        ]
        markers.markers.append(m_inc)

        self._marker_pub.publish(markers)


def main() -> None:
    rclpy.init()
    node = SutureTargetPublisher()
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
