"""Launch optimized 100 Hz ESP32 Master-to-Gazebo Slave teleoperation.

Examples:
  # 1. Robot-only calibration world with low-latency ForwardCommandController (default):
  ros2 launch surgisuture_teleop teleop_gazebo.launch.py sim_mode:=empty serial_port:=/dev/ttyUSB0

  # 2. Full surgical training world + FEM co-simulation + Behavior Learning episode recorder:
  ros2 launch surgisuture_teleop teleop_gazebo.launch.py sim_mode:=training record_episodes:=true

  # 3. Single-joint sign verification (isolate joint_1 = index 0):
  ros2 launch surgisuture_teleop teleop_gazebo.launch.py sim_mode:=empty single_joint_test_index:=0

  # 4. Attach teleop node to an already-running Gazebo simulation:
  ros2 launch surgisuture_teleop teleop_gazebo.launch.py launch_gazebo:=false serial_port:=auto
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    teleop_share = get_package_share_directory('surgisuture_teleop')
    sim_share = get_package_share_directory('surgisuture_simulation')

    default_params_file = os.path.join(teleop_share, 'config', 'master_params.yaml')
    training_launch = os.path.join(sim_share, 'launch', 'surgical_training.launch.py')
    empty_gz_launch = os.path.join(sim_share, 'launch', 'gazebo.launch.py')

    # --- Launch Arguments ---
    launch_gazebo_arg = DeclareLaunchArgument(
        'launch_gazebo',
        default_value='true',
        description='Start Gazebo Harmonic simulation alongside master_teleop_node',
    )
    sim_mode_arg = DeclareLaunchArgument(
        'sim_mode',
        default_value='empty',
        description='Gazebo profile: "empty" (robot-only calibration) or "training" (workstation + silicone + FEM)',
    )
    headless_arg = DeclareLaunchArgument(
        'headless',
        default_value='false',
        description='Run Gazebo server-only (-s)',
    )
    use_fem_cosim_arg = DeclareLaunchArgument(
        'use_fem_cosim',
        default_value='true',
        description='Enable 3D tetrahedral FEM co-simulation (when sim_mode:=training)',
    )
    use_rviz_arg = DeclareLaunchArgument(
        'use_rviz',
        default_value='false',
        description='Launch RViz2 alongside Gazebo (when sim_mode:=training)',
    )
    record_episodes_arg = DeclareLaunchArgument(
        'record_episodes',
        default_value='false',
        description='Record synchronized Behavior Learning episodes at 20 Hz (when sim_mode:=training)',
    )
    params_file_arg = DeclareLaunchArgument(
        'params_file',
        default_value=default_params_file,
        description='Path to master_params.yaml',
    )
    serial_port_arg = DeclareLaunchArgument(
        'serial_port',
        default_value='/dev/ttyUSB0',
        description='ESP32 USB Serial port (/dev/ttyUSB0, /dev/ttyACM0, or auto)',
    )
    baud_rate_arg = DeclareLaunchArgument(
        'baud_rate',
        default_value='115200',
        description='ESP32 USB Serial baud rate',
    )
    controller_type_arg = DeclareLaunchArgument(
        'controller_type',
        default_value='forward_position',
        description='Slave controller interface: forward_position (low-latency default) | joint_trajectory | both',
    )
    require_operator_arm_arg = DeclareLaunchArgument(
        'require_operator_arm',
        default_value='true',
        description='Start safely in DISARMED mode until operator calls /teleop/arm',
    )
    single_joint_arg = DeclareLaunchArgument(
        'single_joint_test_index',
        default_value='-1',
        description='-1 = all 6 joints active; 0..5 = isolate single joint for safe sign verification',
    )

    arm_ctrl_name = PythonExpression([
        "'forward_position_controller' if '",
        LaunchConfiguration('controller_type'),
        "' == 'forward_position' else 'joint_trajectory_controller'",
    ])

    # --- Option A: Full Surgical Training Simulation (auto_start:=false so Master owns the arm) ---
    gazebo_training = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(training_launch),
        launch_arguments={
            'use_gazebo': 'true',
            'headless': LaunchConfiguration('headless'),
            'use_rviz': LaunchConfiguration('use_rviz'),
            'auto_start': 'false',
            'record_episodes': LaunchConfiguration('record_episodes'),
            'use_fem_cosim': LaunchConfiguration('use_fem_cosim'),
            'arm_controller': arm_ctrl_name,
        }.items(),
        condition=IfCondition(
            PythonExpression([
                "'", LaunchConfiguration('launch_gazebo'), "' == 'true' and '",
                LaunchConfiguration('sim_mode'), "' == 'training'",
            ])
        ),
    )

    # --- Option B: Robot-Only Calibration World ---
    gazebo_empty = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(empty_gz_launch),
        launch_arguments={
            'headless': LaunchConfiguration('headless'),
            'arm_controller': arm_ctrl_name,
        }.items(),
        condition=IfCondition(
            PythonExpression([
                "'", LaunchConfiguration('launch_gazebo'), "' == 'true' and '",
                LaunchConfiguration('sim_mode'), "' == 'empty'",
            ])
        ),
    )

    # --- Optimized 100 Hz ESP32 Master Teleoperation Bridge Node ---
    master_teleop_node = Node(
        package='surgisuture_teleop',
        executable='master_teleop_node',
        name='master_teleop_node',
        output='screen',
        parameters=[
            LaunchConfiguration('params_file'),
            {
                'serial_port': LaunchConfiguration('serial_port'),
                'baud_rate': LaunchConfiguration('baud_rate'),
                'controller_type': LaunchConfiguration('controller_type'),
                'require_operator_arm': LaunchConfiguration('require_operator_arm'),
                'single_joint_test_index': LaunchConfiguration('single_joint_test_index'),
                # Wall-clock timer prevents 1 kHz /clock DDS spam from starving Python executor
                'use_sim_time': False,
            },
        ],
    )

    return LaunchDescription([
        launch_gazebo_arg,
        sim_mode_arg,
        headless_arg,
        use_fem_cosim_arg,
        use_rviz_arg,
        record_episodes_arg,
        params_file_arg,
        serial_port_arg,
        baud_rate_arg,
        controller_type_arg,
        require_operator_arm_arg,
        single_joint_arg,
        gazebo_training,
        gazebo_empty,
        master_teleop_node,
    ])
