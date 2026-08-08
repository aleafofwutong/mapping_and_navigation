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
            'lidar_rate_hz': LaunchConfiguration('lidar_rate_hz'),
            'lidar_horizontal_samples': LaunchConfiguration(
                'lidar_horizontal_samples'
            ),
            'lidar_vertical_samples': LaunchConfiguration(
                'lidar_vertical_samples'
            ),
            'lidar_visualize': LaunchConfiguration('lidar_visualize'),
        }.items(),
    )
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=[
            '-d', str(description_share / 'rviz' / 'sentry.rviz'),
            '-f', LaunchConfiguration('fixed_frame'),
        ],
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
            'fixed_frame',
            default_value='odom',
            description='RViz fixed frame; standalone visualization has no map frame.',
        ),
        DeclareLaunchArgument(
            'rviz_delay_sec',
            default_value='4.0',
            description='Wait for the Gazebo model and odometry TF before starting RViz.',
        ),
        DeclareLaunchArgument('max_runtime_sec', default_value='1200.0'),
        DeclareLaunchArgument('lidar_rate_hz', default_value='4.0'),
        DeclareLaunchArgument('lidar_horizontal_samples', default_value='240'),
        DeclareLaunchArgument('lidar_vertical_samples', default_value='12'),
        DeclareLaunchArgument('lidar_visualize', default_value='false'),
        gazebo_launch,
        TimerAction(
            period=LaunchConfiguration('rviz_delay_sec'),
            actions=[rviz],
        ),
    ])
