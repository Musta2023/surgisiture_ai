"""Launch full Physical 3-DOF Master-Slave Commissioning & Ultra-Low-Speed Control Stack.

STRICT SAFETY INVARIANTS:
  - Starts in DISARMED state with command_source=NONE and all PCA9685 outputs FULL-OFF.
  - Active joints strictly limited to J1, J2, J3 (J4, J5, J6 and gripper inactive).
  - External PID strictly OFF (Mode A: POSITION_WITH_FEEDBACK).
  - Operator MUST complete Stage 2-6 checks and explicitly authorize arming before motion.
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
    arm_joint_mask = LaunchConfiguration('arm_joint_mask')
    record_csv = LaunchConfiguration('record_csv')
    gazebo_sync = LaunchConfiguration('publish_gazebo_joint_states_sync')

    return LaunchDescription([
        DeclareLaunchArgument(
            'master_port',
            default_value='/dev/ttyUSB0',
            description='Fallback serial port for ESP32 Master.',
        ),
        DeclareLaunchArgument(
            'slave_port',
            default_value='/dev/ttyUSB1',
            description='Fallback serial port for ESP32 Slave.',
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
            'arm_joint_mask',
            default_value='1',
            description='Bitmask of joints to arm on operator authorization (1=J1, 2=J2, 4=J3, 7=J1+J2+J3).',
        ),
        DeclareLaunchArgument(
            'record_csv',
            default_value='true',
            description='Record 50 Hz experimental CSV telemetry log.',
        ),
        DeclareLaunchArgument(
            'publish_gazebo_joint_states_sync',
            default_value='false',
            description='Mirror actual measured J1-J3 positions to /joint_states for read-only Digital Twin.',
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
            parameters=[
                comm_cfg,
                {'arm_joint_mask': arm_joint_mask},
            ],
        ),
        Node(
            package='surgisuture_teleop',
            executable='physical_teleop_mapper',
            name='physical_teleop_mapper',
            output='screen',
            parameters=[
                comm_cfg,
                {
                    'joint_calibration_file': cal_cfg,
                    'publish_gazebo_joint_states_sync': gazebo_sync,
                },
            ],
        ),
        Node(
            package='surgisuture_teleop',
            executable='physical_telemetry_logger',
            name='physical_telemetry_logger',
            output='screen',
            condition=IfCondition(record_csv),
            parameters=[{'session_prefix': 'master_slave_3dof'}],
        ),
    ])
