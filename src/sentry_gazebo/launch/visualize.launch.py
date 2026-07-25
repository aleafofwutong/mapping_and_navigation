from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    gazebo_share = Path(get_package_share_directory('sentry_gazebo'))
    description_share = Path(get_package_share_directory('sentry_description'))
    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(gazebo_share / 'launch' / 'gazebo.launch.py')
        ),
        launch_arguments={
            'world': LaunchConfiguration('world'),
            'gui': LaunchConfiguration('gazebo_gui'),
            'max_runtime_sec': LaunchConfiguration('max_runtime_sec'),
        }.items(),
    )
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', str(description_share / 'rviz' / 'sentry.rviz')],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('use_rviz')),
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'world', default_value=str(gazebo_share / 'worlds' / 'sentry_room.world')
        ),
        DeclareLaunchArgument('gazebo_gui', default_value='true'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        DeclareLaunchArgument(
            'rviz_delay_sec',
            default_value='4.0',
            description='Wait for the Gazebo model and wheel TF before starting RViz.',
        ),
        DeclareLaunchArgument('max_runtime_sec', default_value='1200.0'),
        gazebo_launch,
        TimerAction(
            period=LaunchConfiguration('rviz_delay_sec'),
            actions=[rviz],
        ),
    ])
