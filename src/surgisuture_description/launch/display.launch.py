"""Visualize the SURGISUTURE AI 6-DOF + Gripper URDF in RViz2."""

import os
import shutil

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    desc_share = get_package_share_directory('surgisuture_description')
    xacro_path = os.path.join(desc_share, 'urdf', 'surgisuture_arm.urdf.xacro')
    urdf_path = os.path.join(desc_share, 'urdf', 'surgisuture_arm.urdf')
    rviz_config = os.path.join(desc_share, 'config', 'display.rviz')

    use_rviz_arg = DeclareLaunchArgument(
        'use_rviz', default_value='true', description='Launch RViz2 visualization'
    )
    use_gui_arg = DeclareLaunchArgument(
        'use_gui', default_value='true', description='Open interactive joint slider GUI'
    )
    pose_arg = DeclareLaunchArgument(
        'pose',
        default_value='cad',
        description="Initial arm posture: 'cad' (matches STEP assembly) or 'zero' (L-shaped home)",
    )

    if shutil.which('xacro'):
        robot_description = ParameterValue(
            Command(['xacro ', xacro_path, ' use_gazebo:=false use_ros2_control:=false']),
            value_type=str,
        )
    else:
        with open(urdf_path, 'r', encoding='utf-8') as urdf_file:
            robot_description = urdf_file.read()

    return LaunchDescription([
        use_rviz_arg,
        use_gui_arg,
        pose_arg,
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': robot_description}],
        ),
        Node(
            package='surgisuture_description',
            executable='joint_state_gui.py',
            name='surgisuture_joint_state_publisher',
            output='screen',
            parameters=[{
                'initial_pose': LaunchConfiguration('pose'),
                'use_gui': LaunchConfiguration('use_gui'),
            }],
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            arguments=['-d', rviz_config],
            condition=IfCondition(LaunchConfiguration('use_rviz')),
        ),
    ])
