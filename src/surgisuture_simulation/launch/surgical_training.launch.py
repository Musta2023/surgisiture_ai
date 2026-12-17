"""Launch the complete SURGISUTURE AI surgical suturing training environment.

Supports both:
  - Full Gazebo Harmonic physics simulation (use_gazebo:=true, default when gz is installed)
  - Standalone ROS 2 kinematic/RViz validation mode (use_gazebo:=false)
"""

import os
import shutil

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    RegisterEventHandler,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    desc_share = get_package_share_directory('surgisuture_description')
    sim_share = get_package_share_directory('surgisuture_simulation')

    xacro_path = os.path.join(desc_share, 'urdf', 'surgisuture_arm.urdf.xacro')
    sim_urdf_path = os.path.join(desc_share, 'urdf', 'surgisuture_arm_4dof_sim.urdf')
    controllers_yaml = os.path.join(sim_share, 'config', 'surgisuture_controllers.yaml')
    bridge_yaml = os.path.join(sim_share, 'config', 'ros_gz_bridge.yaml')
    world_path = os.path.join(sim_share, 'worlds', 'surgisuture_training.world.sdf')
    rviz_config = os.path.join(desc_share, 'config', 'display.rviz')

    # Gazebo resource path for package://surgisuture_description and package://surgisuture_simulation
    share_paths = [os.path.dirname(desc_share), os.path.dirname(sim_share)]
    if os.environ.get('GZ_SIM_RESOURCE_PATH'):
        share_paths.append(os.environ['GZ_SIM_RESOURCE_PATH'])
    gz_resource_path = ':'.join(dict.fromkeys(share_paths))

    gz_installed = shutil.which('gz') is not None
    default_use_gz = 'true' if gz_installed else 'false'

    use_gazebo_arg = DeclareLaunchArgument(
        'use_gazebo', default_value=default_use_gz, description='Launch Gazebo Harmonic simulator'
    )
    headless_arg = DeclareLaunchArgument(
        'headless', default_value='false', description='Run Gazebo Harmonic server-only (-s)'
    )
    use_rviz_arg = DeclareLaunchArgument(
        'use_rviz', default_value='false', description='Launch RViz2 visualization'
    )
    auto_start_arg = DeclareLaunchArgument(
        'auto_start', default_value='true', description='Automatically run the 15-stage suturing sequence'
    )
    stop_after_arg = DeclareLaunchArgument(
        'stop_after_stage', default_value='', description='Optional stage name to stop after for stage-by-stage testing'
    )
    record_episodes_arg = DeclareLaunchArgument(
        'record_episodes', default_value='false', description='Record each stage separately for Behavior Learning'
    )
    use_fem_cosim_arg = DeclareLaunchArgument(
        'use_fem_cosim', default_value='true', description='Enable 3D tetrahedral FEM deformable silicone co-simulation'
    )
    arm_controller_arg = DeclareLaunchArgument(
        'arm_controller',
        default_value='joint_trajectory_controller',
        description='Active arm ros2_control controller (joint_trajectory_controller or forward_position_controller)',
    )
    adapter_len_arg = DeclareLaunchArgument(
        'j6_adapter_length_m',
        default_value='0.0',
        description='Provisional fixed mechanical adapter length between link_3 and joint_6 (m)',
    )
    adapter_mass_arg = DeclareLaunchArgument(
        'j6_adapter_mass_kg',
        default_value='0.0',
        description='Provisional fixed mechanical adapter mass (kg)',
    )

    if shutil.which('xacro'):
        robot_description = ParameterValue(
            Command([
                'xacro ', xacro_path,
                ' use_gazebo:=', LaunchConfiguration('use_gazebo'),
                ' use_ros2_control:=true',
                ' controllers_file:=', controllers_yaml,
                ' j6_adapter_length_m:=', LaunchConfiguration('j6_adapter_length_m'),
                ' j6_adapter_mass_kg:=', LaunchConfiguration('j6_adapter_mass_kg'),
            ]),
            value_type=str,
        )
    else:
        with open(sim_urdf_path, 'r', encoding='utf-8') as f:
            urdf_xml = f.read()
        gz_ctrl_plugin = (
            '  <gazebo>\n'
            '    <plugin filename="gz_ros2_control-system" '
            'name="gz_ros2_control::GazeboSimROS2ControlPlugin">\n'
            f'      <parameters>{controllers_yaml}</parameters>\n'
            '    </plugin>\n'
            '  </gazebo>\n'
            '</robot>'
        )
        robot_description = urdf_xml.replace('</robot>', gz_ctrl_plugin)

    # Gazebo system plugin path for libsurgisuture_silicone_tissue_support.so
    sim_prefix = os.path.dirname(os.path.dirname(sim_share))
    plugin_paths = [os.path.join(sim_prefix, 'lib')]
    if os.environ.get('GZ_SIM_SYSTEM_PLUGIN_PATH'):
        plugin_paths.append(os.environ['GZ_SIM_SYSTEM_PLUGIN_PATH'])
    gz_plugin_path = ':'.join(dict.fromkeys(plugin_paths))

    actions = [
        SetEnvironmentVariable(name='GZ_SIM_RESOURCE_PATH', value=gz_resource_path),
        SetEnvironmentVariable(name='GZ_SIM_SYSTEM_PLUGIN_PATH', value=gz_plugin_path),
    ]

    # When launched from an SSH terminal without DISPLAY, attach automatically to the Jetson desktop X11 display
    if not os.environ.get('DISPLAY'):
        for disp_num in ('1', '0'):
            if os.path.exists(f'/tmp/.X11-unix/X{disp_num}'):
                actions.append(SetEnvironmentVariable(name='DISPLAY', value=f':{disp_num}'))
                gdm_xauth = f'/run/user/{os.getuid()}/gdm/Xauthority'
                if not os.environ.get('XAUTHORITY') and os.path.exists(gdm_xauth):
                    actions.append(SetEnvironmentVariable(name='XAUTHORITY', value=gdm_xauth))
                break

    actions.extend([
        use_gazebo_arg,
        headless_arg,
        use_rviz_arg,
        auto_start_arg,
        stop_after_arg,
        record_episodes_arg,
        use_fem_cosim_arg,
        arm_controller_arg,
        adapter_len_arg,
        adapter_mass_arg,
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{
                'robot_description': robot_description,
                'use_sim_time': LaunchConfiguration('use_gazebo'),
            }],
        ),
        Node(
            package='surgisuture_simulation',
            executable='suture_target_publisher.py',
            name='suture_target_publisher',
            output='screen',
        ),
        Node(
            package='surgisuture_simulation',
            executable='needle_attachment_manager.py',
            name='needle_attachment_manager',
            output='screen',
        ),
        Node(
            package='surgisuture_simulation',
            executable='silicone_fem_cosim_node.py',
            name='silicone_fem_cosim_node',
            output='screen',
            condition=IfCondition(LaunchConfiguration('use_fem_cosim')),
        ),
        Node(
            package='surgisuture_simulation',
            executable='contact_monitor.py',
            name='contact_monitor',
            output='screen',
            condition=IfCondition(
                PythonExpression(["'", LaunchConfiguration('use_fem_cosim'), "' != 'true'"])
            ),
        ),
        Node(
            package='surgisuture_simulation',
            executable='workstation_tf_broadcaster.py',
            name='workstation_tf_broadcaster',
            output='screen',
        ),
        Node(
            package='surgisuture_simulation',
            executable='suturing_mission_controller.py',
            name='suturing_mission_controller',
            output='screen',
            parameters=[{
                'auto_start': LaunchConfiguration('auto_start'),
                'stop_after_stage': LaunchConfiguration('stop_after_stage'),
                'publish_kinematic_joint_states': PythonExpression(
                    ["'", LaunchConfiguration('use_gazebo'), "' != 'true'"]
                ),
            }],
        ),
        Node(
            package='surgisuture_learning',
            executable='episode_recorder_node',
            name='surgisuture_episode_recorder',
            output='screen',
            condition=IfCondition(LaunchConfiguration('record_episodes')),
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

    # Add Gazebo Harmonic simulator, spawners, bridge, and ros2_control spawners when installed
    if gz_installed:
        ros_gz_sim_share = get_package_share_directory('ros_gz_sim')
        gz_sim = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(ros_gz_sim_share, 'launch', 'gz_sim.launch.py')
            ),
            launch_arguments={
                'gz_args': [
                    PythonExpression(
                        ["'-s -r ' if '", LaunchConfiguration('headless'), "' == 'true' else '-r '"]
                    ),
                    world_path,
                ],
                'on_exit_shutdown': 'true',
            }.items(),
            condition=IfCondition(LaunchConfiguration('use_gazebo')),
        )
        bridge = Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='ros_gz_bridge',
            output='screen',
            parameters=[{'config_file': bridge_yaml}],
            condition=IfCondition(LaunchConfiguration('use_gazebo')),
        )
        robot_spawner = Node(
            package='surgisuture_simulation',
            executable='robot_spawner.py',
            name='robot_spawner',
            output='screen',
            condition=IfCondition(LaunchConfiguration('use_gazebo')),
        )
        silicone_spawner = Node(
            package='surgisuture_simulation',
            executable='silicone_model_spawner.py',
            name='silicone_model_spawner',
            output='screen',
            parameters=[{'use_fem_cosim': LaunchConfiguration('use_fem_cosim')}],
            condition=IfCondition(LaunchConfiguration('use_gazebo')),
        )
        needle_spawner = Node(
            package='surgisuture_simulation',
            executable='needle_spawner.py',
            name='needle_spawner',
            output='screen',
            condition=IfCondition(LaunchConfiguration('use_gazebo')),
        )
        jsb = Node(
            package='controller_manager',
            executable='spawner',
            arguments=[
                'joint_state_broadcaster',
                '--controller-manager', '/controller_manager',
                '--controller-manager-timeout', '30',
            ],
            output='screen',
            condition=IfCondition(LaunchConfiguration('use_gazebo')),
        )
        arm_ctrl = Node(
            package='controller_manager',
            executable='spawner',
            arguments=[
                LaunchConfiguration('arm_controller'),
                '--controller-manager', '/controller_manager',
                '--controller-manager-timeout', '30',
            ],
            output='screen',
            condition=IfCondition(LaunchConfiguration('use_gazebo')),
        )
        grip_ctrl = Node(
            package='controller_manager',
            executable='spawner',
            arguments=[
                'gripper_controller',
                '--controller-manager', '/controller_manager',
                '--controller-manager-timeout', '30',
            ],
            output='screen',
            condition=IfCondition(LaunchConfiguration('use_gazebo')),
        )
        actions.extend([
            gz_sim,
            bridge,
            robot_spawner,
            silicone_spawner,
            needle_spawner,
            RegisterEventHandler(
                OnProcessExit(target_action=robot_spawner, on_exit=[TimerAction(period=2.5, actions=[jsb])])
            ),
            RegisterEventHandler(OnProcessExit(target_action=jsb, on_exit=[arm_ctrl, grip_ctrl])),
        ])

    return LaunchDescription(actions)
