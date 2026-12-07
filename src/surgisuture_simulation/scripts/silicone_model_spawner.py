#!/usr/bin/env python3
"""ROS 2 Node 2: Spawns the silicone skin training pad + linear incision into Gazebo Harmonic."""

import os
import shutil
import subprocess
import sys
import yaml

from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.node import Node


class SiliconeModelSpawner(Node):
    def __init__(self) -> None:
        super().__init__('silicone_model_spawner')
        sim_share = get_package_share_directory('surgisuture_simulation')
        default_sdf = os.path.join(sim_share, 'models', 'silicone_skin', 'model.sdf')
        default_cosim_sdf = os.path.join(sim_share, 'models', 'silicone_skin', 'model_cosim.sdf')
        default_cfg = os.path.join(
            sim_share, 'models', 'silicone_skin', 'materials', 'silicone_skin.yaml'
        )
        self.declare_parameter('sdf_path', '')
        self.declare_parameter('use_fem_cosim', True)
        self.declare_parameter('default_rigid_sdf', default_sdf)
        self.declare_parameter('default_cosim_sdf', default_cosim_sdf)
        self.declare_parameter('config_path', default_cfg)
        self.declare_parameter('world_name', 'surgisuture_training')
        self.declare_parameter('entity_name', 'silicone_skin')
        self.declare_parameter('use_gazebo', True)

    def spawn(self) -> int:
        explicit_sdf = str(self.get_parameter('sdf_path').value)
        use_fem = bool(self.get_parameter('use_fem_cosim').value)
        sdf_path = explicit_sdf or str(
            self.get_parameter('default_cosim_sdf' if use_fem else 'default_rigid_sdf').value
        )
        cfg_path = str(self.get_parameter('config_path').value)
        world = str(self.get_parameter('world_name').value)
        name = str(self.get_parameter('entity_name').value)
        use_gz = bool(self.get_parameter('use_gazebo').value)

        with open(cfg_path, 'r', encoding='utf-8') as f:
            pose = yaml.safe_load(f)['silicone_skin']['world_pose']

        if not use_gz or shutil.which('gz') is None:
            self.get_logger().info(
                f'[dry-run/no-gz] Silicone pad "{name}" configured at '
                f'({pose["x"]}, {pose["y"]}, {pose["z"]}) from {sdf_path}'
            )
            return 0

        cmd = [
            'ros2', 'run', 'ros_gz_sim', 'create',
            '-world', world,
            '-file', sdf_path,
            '-name', name,
            '-x', str(pose['x']), '-y', str(pose['y']), '-z', str(pose['z']),
            '-R', str(pose['roll']), '-P', str(pose['pitch']), '-Y', str(pose['yaw']),
        ]
        self.get_logger().info(f'Spawning silicone model: {" ".join(cmd)}')
        return subprocess.run(cmd, check=False).returncode


def main() -> None:
    rclpy.init()
    node = SiliconeModelSpawner()
    rc = node.spawn()
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(rc)


if __name__ == '__main__':
    main()
