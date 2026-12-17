"""Launch Physical 4-DOF Master-Slave Commissioning Stack + Remote Tailscale Dashboard Bridge.

STRICT SAFETY INVARIANTS:
  - Starts strictly DISARMED with ZERO automatic arming and ZERO automatic HOME motion.
  - Enforces robot_mode=physical_4dof and execution_mode=disabled on Dashboard Bridge.
  - Maintains 6-element compatibility contract `[J1, J2, J3, 0.0, 0.0, J6]` (J4/J5 static 0.0;
    `twin_pose_v2` disabled until Dashboard backend confirms v2 support).
  - Network disconnections NEVER interrupt the local 50 Hz physical control loop.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description() -> LaunchDescription:
    bringup_share = get_package_share_directory('surgisuture_bringup')
    bridge_share = get_package_share_directory('surgisuture_dashboard_bridge')

    return LaunchDescription([
        DeclareLaunchArgument('master_port', default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument('slave_port', default_value='/dev/ttyUSB1'),
        DeclareLaunchArgument(
            'arm_joint_mask',
            default_value='1',
            description='Bitmask of joints authorized on explicit operator arm (1=J1, 7=J1..J3, 15=J1..J3+J6 after cal).',
        ),
        DeclareLaunchArgument('record_csv', default_value='true'),
        DeclareLaunchArgument('dashboard_base_url', default_value='http://100.74.181.15:8000'),
        DeclareLaunchArgument('dashboard_ws_url', default_value='ws://100.74.181.15:8000/ws/twin'),
        DeclareLaunchArgument('dashboard_robot_ws_url', default_value='ws://100.74.181.15:8000/ws/robot'),
        DeclareLaunchArgument('ws_transport', default_value='robot'),
        DeclareLaunchArgument('jetson_api_port', default_value='8000'),
        DeclareLaunchArgument('telemetry_rate_hz', default_value='20.0'),
        DeclareLaunchArgument('stop_strategy', default_value='hold_pose'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(bringup_share, 'launch', 'physical_master_slave_3dof.launch.py')
            ),
            launch_arguments={
                'master_port': LaunchConfiguration('master_port'),
                'slave_port': LaunchConfiguration('slave_port'),
                'arm_joint_mask': LaunchConfiguration('arm_joint_mask'),
                'record_csv': LaunchConfiguration('record_csv'),
            }.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(bridge_share, 'launch', 'dashboard_bridge.launch.py')
            ),
            launch_arguments={
                'dashboard_base_url': LaunchConfiguration('dashboard_base_url'),
                'dashboard_ws_url': LaunchConfiguration('dashboard_ws_url'),
                'dashboard_robot_ws_url': LaunchConfiguration('dashboard_robot_ws_url'),
                'ws_transport': LaunchConfiguration('ws_transport'),
                'jetson_api_port': LaunchConfiguration('jetson_api_port'),
                'telemetry_rate_hz': LaunchConfiguration('telemetry_rate_hz'),
                'robot_mode': 'physical_4dof',
                'execution_mode': 'disabled',
                'stop_strategy': LaunchConfiguration('stop_strategy'),
            }.items(),
        ),
    ])
