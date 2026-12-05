"""Launch 1-axis Master (ESP32 A GPIO 25) -> Jetson ROS 2 -> Slave (ESP32 B GPIO 12) orchestration."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    pkg_share = get_package_share_directory('surgisuture_bringup')
    default_params = os.path.join(pkg_share, 'config', 'master_slave_test.yaml')

    namespace = LaunchConfiguration('namespace')
    params_file = LaunchConfiguration('params_file')
    master_port = LaunchConfiguration('master_port')
    slave_port = LaunchConfiguration('slave_port')
    baud_rate = LaunchConfiguration('baud_rate')

    return LaunchDescription([
        DeclareLaunchArgument(
            'namespace',
            default_value='surgisuture',
            description='Root ROS 2 namespace.',
        ),
        DeclareLaunchArgument(
            'master_port',
            default_value='/dev/ttyUSB0',
            description='USB serial port for ESP32 A (Master potentiometer on GPIO 25).',
        ),
        DeclareLaunchArgument(
            'slave_port',
            default_value='/dev/ttyUSB1',
            description='USB serial port for ESP32 B (Slave servo on GPIO 12).',
        ),
        DeclareLaunchArgument(
            'baud_rate',
            default_value='115200',
            description='Serial baud rate shared with both ESP32 firmwares.',
        ),
        DeclareLaunchArgument(
            'params_file',
            default_value=default_params,
            description='YAML parameter file for Master, Teleop, and Slave nodes.',
        ),
        # Layer C: ESP32 A Master serial driver
        Node(
            package='surgisuture_hardware',
            executable='esp32_master_bridge',
            name='esp32_master_bridge',
            namespace=namespace,
            output='screen',
            parameters=[
                params_file,
                {'serial_port': master_port, 'baud_rate': baud_rate},
            ],
        ),
        # Layer B: Jetson Master-Slave calibration, filtering & kinematic limiter
        Node(
            package='surgisuture_teleop',
            executable='master_slave_teleop_node',
            name='master_slave_teleop_node',
            namespace=namespace,
            output='screen',
            parameters=[params_file],
        ),
        # Layer C: ESP32 B Slave serial driver (starts DISARMED by default)
        Node(
            package='surgisuture_hardware',
            executable='esp32_comm_test_bridge',
            name='esp32_comm_test_bridge',
            namespace=namespace,
            output='screen',
            parameters=[
                params_file,
                {'serial_port': slave_port, 'baud_rate': baud_rate},
            ],
        ),
    ])
