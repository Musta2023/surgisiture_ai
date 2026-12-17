"""Launch Isolated Individual J6 Commissioning Mode for SURGISUTURE AI 4-DOF Hardware.

STRICT SAFETY INVARIANTS:
  - Starts strictly DISARMED (arm_joint_mask=0, command_source=NONE, PCA9685 ALL FULL-OFF).
  - Enforces ULTRA_SLOW conservative commissioning profile (2.0 deg/s, 5.0 deg/s^2, 10.0 deg/s^3).
  - Physical J6 activation remains strictly blocked in firmware (`S4DOF_2.0.0`) and `robot_config.yaml`
    until J6 mechanical transmission ratio is confirmed, analog feedback on GPIO32 is verified
    passively, and independent per-joint calibration is saved.
  - Preserves gravity-safe HOLD_CURRENT_POSE for J2/J3.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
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
        DeclareLaunchArgument('master_port', default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument('slave_port', default_value='/dev/ttyUSB1'),
        DeclareLaunchArgument('commissioning_config', default_value=default_comm_cfg),
        DeclareLaunchArgument('calibration_config', default_value=default_cal_cfg),
        DeclareLaunchArgument('record_csv', default_value='true'),
        LogInfo(
            msg=(
                '[SURGISUTURE 4-DOF J6 COMMISSIONING] Starting strictly DISARMED (ULTRA_SLOW profile). '
                'Verify J6 feedback on GPIO32 passively and confirm J6 transmission ratio before arming CH3.'
            )
        ),
        Node(
            package='surgisuture_teleop',
            executable='physical_master_bridge',
            name='physical_master_serial_bridge',
            output='screen',
            parameters=[comm_cfg, {'master_serial_port': master_port}],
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
                    'default_speed_profile': 'ULTRA_SLOW',
                },
            ],
        ),
        Node(
            package='surgisuture_teleop',
            executable='hardware_safety_manager',
            name='hardware_safety_manager',
            output='screen',
            parameters=[
                comm_cfg,
                {
                    'arm_joint_mask': 0,
                    'default_speed_profile': 'ULTRA_SLOW',
                    'default_command_source': 'NONE',
                },
            ],
        ),
        Node(
            package='surgisuture_teleop',
            executable='physical_telemetry_logger',
            name='physical_telemetry_logger',
            output='screen',
            condition=IfCondition(record_csv),
            parameters=[{'session_prefix': 'j6_commissioning'}],
        ),
    ])
