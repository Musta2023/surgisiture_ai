#!/usr/bin/env python3
"""ROS 2 Node 1: Spawns the SURGISUTURE AI 4-DOF (J1, J2, J3, J6) + Gripper robot into Gazebo Harmonic."""

import shutil
import subprocess
import sys

import rclpy
from rclpy.node import Node


class RobotSpawner(Node):
    def __init__(self) -> None:
        super().__init__('robot_spawner')
        self.declare_parameter('entity_name', 'surgisuture_arm')
        self.declare_parameter('robot_description_topic', 'robot_description')
        self.declare_parameter('world_name', 'surgisuture_training')
        self.declare_parameter('use_gazebo', True)

        self.entity_name = str(self.get_parameter('entity_name').value)
        self.topic = str(self.get_parameter('robot_description_topic').value)
        self.world_name = str(self.get_parameter('world_name').value)
        self.use_gazebo = bool(self.get_parameter('use_gazebo').value)

    def spawn(self) -> int:
        if not self.use_gazebo or shutil.which('gz') is None:
            self.get_logger().info(
                f'[dry-run/no-gz] Robot "{self.entity_name}" ready on /{self.topic} '
                f'(target world: {self.world_name}).'
            )
            return 0
        cmd = [
            'ros2', 'run', 'ros_gz_sim', 'create',
            '-world', self.world_name,
            '-topic', self.topic,
            '-name', self.entity_name,
            '-allow_renaming', 'true',
        ]
        self.get_logger().info(f'Spawning robot: {" ".join(cmd)}')
        res = subprocess.run(cmd, check=False)
        return res.returncode


def main() -> None:
    rclpy.init()
    node = RobotSpawner()
    rc = node.spawn()
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(rc)


if __name__ == '__main__':
    main()
