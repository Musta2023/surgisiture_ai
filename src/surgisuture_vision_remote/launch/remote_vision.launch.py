"""Launch file for surgisuture_vision_remote (Jetson RGB -> NVIDIA Spark Inference -> ROS 2).

Runs completely isolated from the 50 Hz physical Master-Slave control loop.
Never loads a neural network locally on Jetson; inference executes remotely on Spark.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    pkg_share = get_package_share_directory('surgisuture_vision_remote')
    default_cfg = os.path.join(pkg_share, 'config', 'remote_vision.yaml')

    config_file = LaunchConfiguration('config_file')
    spark_base_url = LaunchConfiguration('spark_base_url')
    spark_protocol = LaunchConfiguration('spark_protocol')
    spark_session_token = LaunchConfiguration('spark_session_token')
    camera_acquisition_mode = LaunchConfiguration('camera_acquisition_mode')
    inference_rate_hz = LaunchConfiguration('inference_rate_hz')
    camera_calibration_file = LaunchConfiguration('camera_calibration_file')
    calibration_validated = LaunchConfiguration('calibration_validated')

    return LaunchDescription([
        DeclareLaunchArgument(
            'config_file',
            default_value=default_cfg,
            description='Path to remote_vision.yaml.',
        ),
        DeclareLaunchArgument(
            'spark_base_url',
            default_value='https://spark-20d1.taild68166.ts.net/CHANGE_ME_SPARK_PREFIX',
            description='NVIDIA Spark Tailscale HTTPS base URL (override via SPARK_BASE_URL env var).',
        ),
        DeclareLaunchArgument(
            'spark_protocol',
            default_value='spark_phone_poll',
            description='Spark protocol: spark_phone_poll (phone camera default), spark_live_session, or fastapi_predict.',
        ),
        DeclareLaunchArgument(
            'spark_session_token',
            default_value='',
            description='Active phone session token from Spark QR/link (or embed /phone/<token> in spark_base_url).',
        ),
        DeclareLaunchArgument(
            'camera_acquisition_mode',
            default_value='spark_stream',
            description='spark_stream (default: phone camera on Spark) or jetson_rgb.',
        ),
        DeclareLaunchArgument(
            'inference_rate_hz',
            default_value='3.0',
            description='Target remote inference rate (Hz).',
        ),
        DeclareLaunchArgument(
            'camera_calibration_file',
            default_value='',
            description='Path to validated RGB camera calibration YAML.',
        ),
        DeclareLaunchArgument(
            'calibration_validated',
            default_value='false',
            description='Set true ONLY after checkerboard + silicone support plane calibration is validated.',
        ),
        Node(
            package='surgisuture_vision_remote',
            executable='remote_vision_node',
            name='surgisuture_remote_vision',
            output='screen',
            respawn=True,
            respawn_delay=2.0,
            parameters=[
                config_file,
                {
                    'spark_base_url': spark_base_url,
                    'spark_protocol': spark_protocol,
                    'spark_session_token': spark_session_token,
                    'camera_acquisition_mode': camera_acquisition_mode,
                    'inference_rate_hz': inference_rate_hz,
                    'camera_calibration_file': camera_calibration_file,
                    'calibration_validated': calibration_validated,
                },
            ],
        ),
    ])
