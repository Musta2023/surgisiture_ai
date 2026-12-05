"""Launch SURGISUTURE AI host diagnostics node (and optional aggregator)."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    pkg_share = get_package_share_directory('surgisuture_bringup')
    default_params = os.path.join(pkg_share, 'config', 'system_diagnostics.yaml')
    default_agg = os.path.join(pkg_share, 'config', 'diagnostics_analyzers.yaml')

    return LaunchDescription([
        DeclareLaunchArgument(
            'namespace',
            default_value='surgisuture',
            description='ROS 2 namespace for multi-arm scalability.',
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation clock when true.',
        ),
        DeclareLaunchArgument(
            'params_file',
            default_value=default_params,
            description='YAML parameter file for system_diagnostics_node.',
        ),
        DeclareLaunchArgument(
            'enable_aggregator',
            default_value='false',
            description='Start diagnostic_aggregator (requires ros-jazzy-diagnostic-aggregator).',
        ),
        Node(
            package='surgisuture_bringup',
            executable='system_diagnostics_node',
            name='system_diagnostics_node',
            namespace=LaunchConfiguration('namespace'),
            output='screen',
            parameters=[
                LaunchConfiguration('params_file'),
                {'use_sim_time': LaunchConfiguration('use_sim_time')},
            ],
        ),
        Node(
            package='diagnostic_aggregator',
            executable='aggregator_node',
            name='diagnostic_aggregator',
            output='screen',
            parameters=[default_agg],
            condition=IfCondition(LaunchConfiguration('enable_aggregator')),
        ),
    ])
