"""Launch Stage 1-4 PASSIVE hardware inspection & HOME capture stack (ZERO MOTION).

Launches ONLY:
  - physical_master_bridge  (USB0 / persistent path -> 3-DOF Master potentiometers)
  - physical_slave_bridge   (USB1 / persistent path -> PCA9685 FULL-OFF + analog feedback)
  - hardware_safety_manager (13-state FSM supervising passive initialization)
  - Optional physical_telemetry_logger (CSV recording)

Does NOT launch physical_teleop_mapper; no streaming motion targets are generated.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    bringup_share = get_package_share_directory('surgisuture_bringup')
    default_comm_cfg = os.path.join(bringup_share, 'config', 'hardware_commissioning.yaml')
    default_cal_cfg = os.path.join(bringup_share, 'config', 'joint_calibration.yaml')

    master_port = LaunchConfiguration('master_port')
    slave_port = LaunchConfiguration('slave_port')
    comm_cfg = LaunchConfiguration('commissioning_config')
    cal_cfg = LaunchConfiguration('calibration_config')
    record_csv = LaunchConfiguration('record_csv')

    return LaunchDescription([
        DeclareLaunchArgument(
            'master_port',
            default_value='/dev/ttyUSB0',
            description='Fallback serial port for ESP32 Master (persistent by-path preferred automatically).',
        ),
        DeclareLaunchArgument(
            'slave_port',
            default_value='/dev/ttyUSB1',
            description='Fallback serial port for ESP32 Slave (persistent by-path preferred automatically).',
        ),
        DeclareLaunchArgument(
            'commissioning_config',
            default_value=default_comm_cfg,
            description='Path to hardware_commissioning.yaml.',
        ),
        DeclareLaunchArgument(
            'calibration_config',
            default_value=default_cal_cfg,
            description='Path to joint_calibration.yaml.',
        ),
        DeclareLaunchArgument(
            'record_csv',
            default_value='true',
            description='Start CSV telemetry recorder automatically during passive commissioning.',
        ),
        Node(
            package='surgisuture_teleop',
            executable='physical_master_bridge',
            name='physical_master_serial_bridge',
            output='screen',
            parameters=[
                comm_cfg,
                {'master_serial_port': master_port},
            ],
        ),
        Node(
            package='surgisuture_teleop',
            executable='physical_slave_bridge',
            name='physical_slave_serial_bridge',
            output='screen',
            parameters=[
                comm_cfg,
                {
                    'slave_serial_port': slave_port,
                    'joint_calibration_file': cal_cfg,
                },
            ],
        ),
        Node(
            package='surgisuture_teleop',
            executable='hardware_safety_manager',
            name='hardware_safety_manager',
            output='screen',
            parameters=[comm_cfg],
        ),
        Node(
            package='surgisuture_teleop',
            executable='physical_telemetry_logger',
            name='physical_telemetry_logger',
            output='screen',
            condition=IfCondition(record_csv),
            parameters=[{'session_prefix': 'passive_init'}],
        ),
    ])
