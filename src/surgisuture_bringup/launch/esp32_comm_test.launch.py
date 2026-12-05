"""Isolated launch file to test ROS 2 <-> ESP32 serial communication on 1 servo (GPIO 12)."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    pkg_share = get_package_share_directory('surgisuture_bringup')
    default_params = os.path.join(pkg_share, 'config', 'esp32_comm_test.yaml')

    return LaunchDescription([
        DeclareLaunchArgument(
            'namespace',
            default_value='surgisuture',
            description='ROS 2 namespace.',
        ),
        DeclareLaunchArgument(
            'serial_port',
            default_value='/dev/ttyUSB0',
            description='Serial device path connected to the ESP32.',
        ),
        DeclareLaunchArgument(
            'baud_rate',
            default_value='115200',
            description='USB serial baud rate (must match ESP32 firmware).',
        ),
        DeclareLaunchArgument(
            
            'params_file',
            default_value=default_params,
            description='YAML parameter file for esp32_comm_test_bridge.',
        ),
        Node(
            package='surgisuture_hardware',
            executable='esp32_comm_test_bridge',
            name='esp32_comm_test_bridge',
            namespace=LaunchConfiguration('namespace'),
            output='screen',
            parameters=[
                LaunchConfiguration('params_file'),
                {
                    'serial_port': LaunchConfiguration('serial_port'),
                    'baud_rate': LaunchConfiguration('baud_rate'),
                },
            ],
        ),
    ])
