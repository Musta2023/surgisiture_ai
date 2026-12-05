"""Milestone 1 foundation launch file for SURGISUTURE AI."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description() -> LaunchDescription:
    pkg_share = get_package_share_directory('surgisuture_bringup')
    diagnostics_launch = os.path.join(pkg_share, 'launch', 'diagnostics.launch.py')

    return LaunchDescription([
        DeclareLaunchArgument(
            'namespace',
            default_value='surgisuture',
            description='Root ROS 2 namespace for this SURGISUTURE arm instance.',
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation clock when true.',
        ),
        DeclareLaunchArgument(
            'enable_aggregator',
            default_value='false',
            description='Enable diagnostic_aggregator when installed.',
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(diagnostics_launch),
            launch_arguments={
                'namespace': LaunchConfiguration('namespace'),
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'enable_aggregator': LaunchConfiguration('enable_aggregator'),
            }.items(),
        ),
    ])
