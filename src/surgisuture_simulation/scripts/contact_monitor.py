#!/usr/bin/env python3
"""ROS 2 Node 6: Monitors needle-silicone surface contact events and publishes /suturing/contact_state."""

import json
import os
import yaml

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class ContactMonitor(Node):
    def __init__(self) -> None:
        super().__init__('contact_monitor')
        sim_share = get_package_share_directory('surgisuture_simulation')
        default_sil = os.path.join(
            sim_share, 'models', 'silicone_skin', 'materials', 'silicone_skin.yaml'
        )
        self.declare_parameter('silicone_config', default_sil)
        self.declare_parameter('needle_radius_m', 0.016)
        self.declare_parameter('contact_tolerance_m', 0.0025)

        with open(str(self.get_parameter('silicone_config').value), 'r', encoding='utf-8') as f:
            scfg = yaml.safe_load(f)['silicone_skin']

        pose = scfg['world_pose']
        dims = scfg['pad_dimensions_m']
        self._cx = float(pose['x'])
        self._cy = float(pose['y'])
        self._hx = float(dims['length_x']) / 2.0
        self._hy = float(dims['width_y']) / 2.0
        self._z_surface = float(scfg['top_surface_world_z_m'])
        self._needle_r = float(self.get_parameter('needle_radius_m').value)
        self._tol = float(self.get_parameter('contact_tolerance_m').value)

        self._gz_contact_active = False
        self._contact_events = 0
        self._was_in_contact = False

        self._pose_sub = self.create_subscription(
            PoseStamped, '/suturing/needle_pose', self._on_needle_pose, 10
        )
        self._state_pub = self.create_publisher(String, '/suturing/contact_state', 10)

        # Optional Gazebo Harmonic bridged contact topic if ros_gz_interfaces is installed
        try:
            from ros_gz_interfaces.msg import Contacts  # type: ignore
            self._gz_sub = self.create_subscription(
                Contacts, '/suturing/gz/needle/contact', self._on_gz_contacts, 10
            )
            self.get_logger().info('Subscribed to Gazebo Harmonic /suturing/gz/needle/contact')
        except Exception:
            self.get_logger().info(
                'ros_gz_interfaces not installed; using geometric needle-to-silicone surface contact monitor'
            )

    def _on_gz_contacts(self, msg) -> None:
        self._gz_contact_active = len(getattr(msg, 'contacts', [])) > 0

    def _on_needle_pose(self, msg: PoseStamped) -> None:
        px = msg.pose.position.x
        py = msg.pose.position.y
        # Needle arc bottom is at z - needle_radius_m in world frame (approx when needle curves downward)
        pz_tip = msg.pose.position.z - self._needle_r

        within_xy = (abs(px - self._cx) <= self._hx) and (abs(py - self._cy) <= self._hy)
        signed_dist = pz_tip - self._z_surface
        geom_contact = within_xy and (signed_dist <= self._tol)
        in_contact = bool(self._gz_contact_active or geom_contact)

        if in_contact and not self._was_in_contact:
            self._contact_events += 1
            self.get_logger().info(
                f'Needle-silicone contact event #{self._contact_events} at '
                f'({px:.4f}, {py:.4f}, {pz_tip:.4f}) m (dist={signed_dist*1000:.2f} mm)'
            )
        self._was_in_contact = in_contact

        payload = {
            'in_contact': in_contact,
            'source': 'gazebo_contact_sensor' if self._gz_contact_active else 'geometric_surface_check',
            'distance_to_surface_mm': round(signed_dist * 1000.0, 3),
            'within_silicone_pad_xy': within_xy,
            'needle_lowest_xyz_m': [round(px, 5), round(py, 5), round(pz_tip, 5)],
            'surface_z_m': self._z_surface,
            'contact_event_count': self._contact_events,
        }
        self._state_pub.publish(String(data=json.dumps(payload)))


def main() -> None:
    rclpy.init()
    node = ContactMonitor()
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
