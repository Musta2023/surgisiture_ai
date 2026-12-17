"""Launch SURGISUTURE AI 4-DOF (J1, J2, J3, J6) + Gripper in Gazebo Harmonic with gz_ros2_control.

Strictly isolated from physical hardware: launching Gazebo never touches ESP32 serial ports or servos.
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
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    desc_share = get_package_share_directory('surgisuture_description')
    sim_share = get_package_share_directory('surgisuture_simulation')
    ros_gz_sim_share = get_package_share_directory('ros_gz_sim')

    xacro_path = os.path.join(desc_share, 'urdf', 'surgisuture_arm.urdf.xacro')
    urdf_path = os.path.join(desc_share, 'urdf', 'surgisuture_arm_4dof.urdf')
    controllers_yaml = os.path.join(sim_share, 'config', 'surgisuture_controllers.yaml')
    bridge_yaml = os.path.join(sim_share, 'config', 'ros_gz_bridge.yaml')
    default_world = os.path.join(sim_share, 'worlds', 'surgisuture_empty.sdf')

    # Ensure Gazebo Harmonic resolves package://surgisuture_description/meshes/...
    share_parent = os.path.dirname(desc_share)
    existing_gz_path = os.environ.get('GZ_SIM_RESOURCE_PATH', '')
    gz_resource_path = (
        f'{share_parent}:{existing_gz_path}' if existing_gz_path else share_parent
    )

    world_arg = DeclareLaunchArgument(
        'world', default_value=default_world, description='Path to Gazebo Harmonic SDF world'
    )
    headless_arg = DeclareLaunchArgument(
        'headless', default_value='false', description='Run Gazebo server-only (-s)'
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
                ' use_gazebo:=true use_ros2_control:=true',
                ' controllers_file:=', controllers_yaml,
                ' j6_adapter_length_m:=', LaunchConfiguration('j6_adapter_length_m'),
                ' j6_adapter_mass_kg:=', LaunchConfiguration('j6_adapter_mass_kg'),
            ]),
            value_type=str,
        )
    else:
        with open(urdf_path, 'r', encoding='utf-8') as urdf_file:
            urdf_xml = urdf_file.read()
        gz_plugin = (
            '  <gazebo>\n'
            '    <plugin filename="gz_ros2_control-system" '
            'name="gz_ros2_control::GazeboSimROS2ControlPlugin">\n'
            f'      <parameters>{controllers_yaml}</parameters>\n'
            '    </plugin>\n'
            '  </gazebo>\n'
            '</robot>'
        )
        robot_description = urdf_xml.replace('</robot>', gz_plugin)

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim_share, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={
            'gz_args': [
                PythonExpression(["'-s -r ' if '", LaunchConfiguration('headless'), "' == 'true' else '-r '"]),
                LaunchConfiguration('world'),
            ],
            'on_exit_shutdown': 'true',
        }.items(),
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': True,
        }],
    )

    clock_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='clock_bridge',
        output='screen',
        parameters=[{'config_file': bridge_yaml}],
    )

    spawn_entity = Node(
        package='ros_gz_sim',
        executable='create',
        name='spawn_surgisuture_arm',
        output='screen',
        arguments=[
            '-topic', 'robot_description',
            '-name', 'surgisuture_arm',
            '-allow_renaming', 'true',
        ],
    )

    jsb_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager'],
        output='screen',
    )

    arm_ctrl_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[LaunchConfiguration('arm_controller'), '--controller-manager', '/controller_manager'],
        output='screen',
    )

    gripper_ctrl_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['gripper_controller', '--controller-manager', '/controller_manager'],
        output='screen',
    )

    actions = [
        SetEnvironmentVariable(name='GZ_SIM_RESOURCE_PATH', value=gz_resource_path),
    ]

    # Auto-attach to Jetson desktop X11 display when launched from an SSH terminal without DISPLAY
    if not os.environ.get('DISPLAY'):
        for disp_num in ('1', '0'):
            if os.path.exists(f'/tmp/.X11-unix/X{disp_num}'):
                actions.append(SetEnvironmentVariable(name='DISPLAY', value=f':{disp_num}'))
                gdm_xauth = f'/run/user/{os.getuid()}/gdm/Xauthority'
                if not os.environ.get('XAUTHORITY') and os.path.exists(gdm_xauth):
                    actions.append(SetEnvironmentVariable(name='XAUTHORITY', value=gdm_xauth))
                break

    actions.extend([
        world_arg,
        headless_arg,
        arm_controller_arg,
        adapter_len_arg,
        adapter_mass_arg,
        gz_sim,
        robot_state_publisher,
        clock_bridge,
        spawn_entity,
        RegisterEventHandler(
            event_handler=OnProcessExit(
                target_action=spawn_entity,
                on_exit=[TimerAction(period=2.5, actions=[jsb_spawner])],
            )
        ),
        RegisterEventHandler(
            event_handler=OnProcessExit(
                target_action=jsb_spawner,
                on_exit=[arm_ctrl_spawner, gripper_ctrl_spawner],
            )
        ),
    ])

    return LaunchDescription(actions)
