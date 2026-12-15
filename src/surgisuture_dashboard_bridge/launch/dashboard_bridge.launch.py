"""Standalone ROS 2 launch file for surgisuture_dashboard_bridge.

Runs the asynchronous Dashboard & Digital Twin bridge independently of the
50 Hz physical Master-Slave control stack. Environment variables (e.g.
DASHBOARD_BASE_URL, DASHBOARD_WS_URL, JETSON_API_TOKEN) override YAML defaults.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    pkg_share = get_package_share_directory('surgisuture_dashboard_bridge')
    default_cfg = os.path.join(pkg_share, 'config', 'dashboard_bridge.yaml')

    config_file = LaunchConfiguration('config_file')
    dashboard_base_url = LaunchConfiguration('dashboard_base_url')
    dashboard_ws_url = LaunchConfiguration('dashboard_ws_url')
    dashboard_robot_ws_url = LaunchConfiguration('dashboard_robot_ws_url')
    ws_transport = LaunchConfiguration('ws_transport')
    jetson_api_port = LaunchConfiguration('jetson_api_port')
    telemetry_rate_hz = LaunchConfiguration('telemetry_rate_hz')
    robot_mode = LaunchConfiguration('robot_mode')
    execution_mode = LaunchConfiguration('execution_mode')
    stop_strategy = LaunchConfiguration('stop_strategy')
    require_tailscale_source = LaunchConfiguration('require_tailscale_source')

    return LaunchDescription([
        DeclareLaunchArgument(
            'config_file',
            default_value=default_cfg,
            description='Path to dashboard_bridge.yaml parameter file.',
        ),
        DeclareLaunchArgument(
            'dashboard_base_url',
            default_value='http://100.74.181.15:8000',
            description='Remote Dashboard HTTP/HTTPS base URL (Tailscale IP or MagicDNS).',
        ),
        DeclareLaunchArgument(
            'dashboard_ws_url',
            default_value='ws://100.74.181.15:8000/ws/twin',
            description='Legacy Remote Dashboard Digital Twin WebSocket URL (/ws/twin).',
        ),
        DeclareLaunchArgument(
            'dashboard_robot_ws_url',
            default_value='ws://100.74.181.15:8000/ws/robot',
            description='Latest bidirectional Remote Dashboard Robot WebSocket URL (/ws/robot).',
        ),
        DeclareLaunchArgument(
            'ws_transport',
            default_value='robot',
            description='Single active WS transport: robot (/ws/robot), twin (legacy /ws/twin), or auto.',
        ),
        DeclareLaunchArgument(
            'jetson_api_port',
            default_value='8000',
            description='Port for the Jetson FastAPI command server.',
        ),
        DeclareLaunchArgument(
            'telemetry_rate_hz',
            default_value='20.0',
            description='Digital Twin WebSocket pose transmission rate (Hz).',
        ),
        DeclareLaunchArgument(
            'robot_mode',
            default_value='physical_3dof',
            description='Operating mode: physical_3dof (default) or simulation (Gazebo only).',
        ),
        DeclareLaunchArgument(
            'execution_mode',
            default_value='disabled',
            description='Stitch execution mode: disabled (mandatory for 3-DOF physical) or simulation.',
        ),
        DeclareLaunchArgument(
            'stop_strategy',
            default_value='hold_pose',
            description='Software stop strategy: hold_pose (gravity-safe default) or estop_inhibit.',
        ),
        DeclareLaunchArgument(
            'require_tailscale_source',
            default_value='false',
            description='Restrict command endpoints strictly to Tailscale CGNAT/ULA + loopback IPs.',
        ),
        Node(
            package='surgisuture_dashboard_bridge',
            executable='dashboard_bridge_node',
            name='surgisuture_dashboard_bridge',
            output='screen',
            respawn=True,
            respawn_delay=2.0,
            parameters=[
                config_file,
                {
                    'dashboard_base_url': dashboard_base_url,
                    'dashboard_ws_url': dashboard_ws_url,
                    'dashboard_robot_ws_url': dashboard_robot_ws_url,
                    'ws_transport': ws_transport,
                    'jetson_api_port': jetson_api_port,
                    'telemetry_rate_hz': telemetry_rate_hz,
                    'robot_mode': robot_mode,
                    'execution_mode': execution_mode,
                    'stop_strategy': stop_strategy,
                    'require_tailscale_source': require_tailscale_source,
                },
            ],
        ),
    ])
