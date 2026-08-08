from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    ExecuteProcess,
    IncludeLaunchDescription,
    RegisterEventHandler,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.event_handlers import OnProcessExit
from launch.conditions import IfCondition, UnlessCondition
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    gazebo_share = Path(get_package_share_directory('sentry_gazebo'))
    gazebo_ros_share = Path(get_package_share_directory('gazebo_ros'))
    quadruped_share = Path(get_package_share_directory('sentry_quadruped_control'))
    xacro_file = gazebo_share / 'urdf' / 'sentry_gazebo.urdf.xacro'
    default_world = gazebo_share / 'worlds' / 'sentry_room.world'
    runtime_script = gazebo_share.parents[1] / 'lib' / 'sentry_gazebo' / 'runtime_limit.py'

    robot_description = ParameterValue(
        Command([
            'xacro ', str(xacro_file),
            ' lidar_horizontal_samples:=',
            LaunchConfiguration('lidar_horizontal_samples'),
            ' lidar_vertical_samples:=',
            LaunchConfiguration('lidar_vertical_samples'),
            ' lidar_rate_hz:=', LaunchConfiguration('lidar_rate_hz'),
            ' lidar_visualize:=', LaunchConfiguration('lidar_visualize'),
            ' x30_base_elevation:=', LaunchConfiguration('x30_base_elevation'),
        ]),
        value_type=str,
    )
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(gazebo_ros_share / 'launch' / 'gazebo.launch.py')
        ),
        launch_arguments={
            'world': LaunchConfiguration('world'),
            'gui': LaunchConfiguration('gui'),
            'pause': LaunchConfiguration('paused'),
            'server_required': 'true',
            'record': 'false',
            'verbose': LaunchConfiguration('verbose'),
        }.items(),
    )
    state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[
            {'robot_description': robot_description},
            {'use_sim_time': True},
        ],
        output='screen',
    )
    spawn = ExecuteProcess(
        cmd=[
            '/usr/bin/python3',
            str(Path('/opt/ros/humble/lib/gazebo_ros/spawn_entity.py')),
            '-entity', 'sentry',
            '-topic', 'robot_description',
            '-x', '0.0', '-y', '0.0', '-z', LaunchConfiguration('spawn_z'),
        ],
        output='screen',
    )
    quadruped_control = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(quadruped_share / 'launch' / 'quadruped_control.launch.py')
        ),
        launch_arguments={
            'use_sim_time': 'true',
            'policy_enabled': LaunchConfiguration('quadruped_policy_enabled'),
            'control_rate_hz': LaunchConfiguration('quadruped_control_rate_hz'),
            'control_mode': LaunchConfiguration('quadruped_control_mode'),
            'command_interface': 'position',
            'policy_residual_scale': LaunchConfiguration(
                'quadruped_policy_residual_scale'
            ),
            'position_kp': LaunchConfiguration('quadruped_position_kp'),
            'position_kd': LaunchConfiguration('quadruped_position_kd'),
            'joint_command_rate_limit': LaunchConfiguration(
                'quadruped_joint_command_rate_limit'
            ),
        }.items(),
    )
    ground_truth_odometry = Node(
        package='sentry_gazebo',
        executable='ground_truth_odometry.py',
        parameters=[
            {'use_sim_time': True},
            {
                'base_elevation': ParameterValue(
                    LaunchConfiguration('x30_base_elevation'), value_type=float
                )
            },
        ],
        output='screen',
    )
    runtime_limit = ExecuteProcess(
        cmd=[
            '/usr/bin/python3', str(runtime_script),
            '--seconds', LaunchConfiguration('max_runtime_sec'),
        ],
        output='screen',
    )
    unpause = ExecuteProcess(
        cmd=['/opt/ros/humble/bin/ros2', 'service', 'call',
             '/unpause_physics', 'std_srvs/srv/Empty', '{}'],
        output='screen',
    )
    start_control_after_unpause = RegisterEventHandler(
        OnProcessExit(
            target_action=unpause,
            on_exit=[quadruped_control],
        )
    )
    start_control_without_unpause = RegisterEventHandler(
        OnProcessExit(
            target_action=spawn,
            on_exit=[quadruped_control],
        ),
        condition=UnlessCondition(LaunchConfiguration('auto_unpause')),
    )

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value=str(default_world)),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('paused', default_value='false'),
        DeclareLaunchArgument(
            'spawn_z',
            default_value='0.0',
            description='Root-link height above the simulated ground plane.'
        ),
        DeclareLaunchArgument(
            'auto_unpause',
            default_value='true',
            description='Automatically resume physics after controllers initialize.'
        ),
        DeclareLaunchArgument('unpause_delay_sec', default_value='1.0'),
        DeclareLaunchArgument('verbose', default_value='false'),
        DeclareLaunchArgument('max_runtime_sec', default_value='1200.0'),
        DeclareLaunchArgument('lidar_rate_hz', default_value='4.0'),
        DeclareLaunchArgument('lidar_horizontal_samples', default_value='240'),
        DeclareLaunchArgument('lidar_vertical_samples', default_value='12'),
        DeclareLaunchArgument('lidar_visualize', default_value='false'),
        DeclareLaunchArgument('x30_base_elevation', default_value='0.52'),
        DeclareLaunchArgument('quadruped_policy_enabled', default_value='true'),
        DeclareLaunchArgument('quadruped_control_rate_hz', default_value='50.0'),
        DeclareLaunchArgument('quadruped_control_mode', default_value='physical_walk'),
        DeclareLaunchArgument('quadruped_policy_residual_scale', default_value='0.0'),
        DeclareLaunchArgument('quadruped_position_kp', default_value='100.0'),
        DeclareLaunchArgument('quadruped_position_kd', default_value='2.5'),
        DeclareLaunchArgument(
            'quadruped_joint_command_rate_limit', default_value='6.0'
        ),
        SetEnvironmentVariable(
            name='GAZEBO_MODEL_DATABASE_URI',
            value='',
        ),
        SetEnvironmentVariable(
            name='GAZEBO_PLUGIN_PATH',
            value=[
                str(gazebo_share.parents[1] / 'lib'),
                ':',
                EnvironmentVariable('GAZEBO_PLUGIN_PATH', default_value=''),
            ],
        ),
        gazebo,
        state_publisher,
        ground_truth_odometry,
        spawn,
        start_control_after_unpause,
        start_control_without_unpause,
        TimerAction(
            period=LaunchConfiguration('unpause_delay_sec'),
            actions=[unpause],
            condition=IfCondition(LaunchConfiguration('auto_unpause')),
        ),
        runtime_limit,
        RegisterEventHandler(
            OnProcessExit(
                target_action=runtime_limit,
                on_exit=[EmitEvent(event=Shutdown(reason='Gazebo runtime limit reached'))],
            )
        ),
    ])
