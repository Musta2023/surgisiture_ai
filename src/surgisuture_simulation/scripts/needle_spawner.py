#!/usr/bin/env python3
"""ROS 2 Node 3: Spawns the curved surgical needle securely INSIDE the Zone B needle holder."""

import os
import shutil
import subprocess
import sys
import yaml

from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.node import Node


class NeedleSpawner(Node):
    def __init__(self) -> None:
        super().__init__('needle_spawner')
        sim_share = get_package_share_directory('surgisuture_simulation')
        default_sdf = os.path.join(sim_share, 'models', 'surgical_needle', 'model.sdf')
        default_zones = os.path.join(sim_share, 'config', 'workstation_zones.yaml')

        with open(default_zones, 'r', encoding='utf-8') as f:
            zb = yaml.safe_load(f)['zones']['zone_b_needle_holder']
        def_x = float(zb['base_xyz_m'][0] + zb['needle_center_offset_m'][0])
        def_y = float(zb['base_xyz_m'][1] + zb['needle_center_offset_m'][1])
        def_z = float(zb['base_xyz_m'][2] + zb['needle_center_offset_m'][2])

        self.declare_parameter('sdf_path', default_sdf)
        self.declare_parameter('world_name', 'surgisuture_training')
        self.declare_parameter('entity_name', 'surgical_needle')
        # Spawns directly inside Zone B needle_holder V-cradle (0.310, +0.165, 0.106)
        self.declare_parameter('x', def_x)
        self.declare_parameter('y', def_y)
        self.declare_parameter('z', def_z)
        self.declare_parameter('use_gazebo', True)

    def spawn(self) -> int:
        sdf_path = str(self.get_parameter('sdf_path').value)
        world = str(self.get_parameter('world_name').value)
        name = str(self.get_parameter('entity_name').value)
        x = float(self.get_parameter('x').value)
        y = float(self.get_parameter('y').value)
        z = float(self.get_parameter('z').value)
        use_gz = bool(self.get_parameter('use_gazebo').value)

        if not use_gz or shutil.which('gz') is None:
            self.get_logger().info(
                f'[dry-run/no-gz] Surgical needle "{name}" configured inside Zone B holder at '
                f'({x:.4f}, {y:.4f}, {z:.4f})'
            )
            return 0

        cmd = [
            'ros2', 'run', 'ros_gz_sim', 'create',
            '-world', world,
            '-file', sdf_path,
            '-name', name,
            '-x', str(x), '-y', str(y), '-z', str(z),
        ]
        self.get_logger().info(f'Spawning surgical needle inside Zone B holder: {" ".join(cmd)}')
        return subprocess.run(cmd, check=False).returncode


def main() -> None:
    rclpy.init()
    node = NeedleSpawner()
    rc = node.spawn()
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(rc)


if __name__ == '__main__':
    main()
