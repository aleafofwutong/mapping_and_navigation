from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    ExecuteProcess,
    IncludeLaunchDescription,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    gazebo_share = Path(get_package_share_directory('sentry_gazebo'))
    gazebo_ros_share = Path(get_package_share_directory('gazebo_ros'))
    xacro_file = gazebo_share / 'urdf' / 'sentry_gazebo.urdf.xacro'
    default_world = gazebo_share / 'worlds' / 'sentry_room.world'
    runtime_script = gazebo_share.parents[1] / 'lib' / 'sentry_gazebo' / 'runtime_limit.py'

    robot_description = ParameterValue(
        Command(['xacro ', str(xacro_file)]), value_type=str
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
            '-x', '0.0', '-y', '0.0', '-z', '0.0',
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

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value=str(default_world)),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('paused', default_value='false'),
        DeclareLaunchArgument('verbose', default_value='false'),
        DeclareLaunchArgument('max_runtime_sec', default_value='1200.0'),
        gazebo,
        state_publisher,
        spawn,
        runtime_limit,
        RegisterEventHandler(
            OnProcessExit(
                target_action=runtime_limit,
                on_exit=[EmitEvent(event=Shutdown(reason='Gazebo runtime limit reached'))],
            )
        ),
    ])
