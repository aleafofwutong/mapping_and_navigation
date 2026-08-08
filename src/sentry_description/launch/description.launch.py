# Copyright (c) 2026 TsingYun RoboMaster

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    description_share = Path(get_package_share_directory('sentry_description'))
    xacro_file = description_share / 'urdf' / 'sentry.urdf.xacro'

    use_sim_time = LaunchConfiguration('use_sim_time')
    dimensions_and_pose = (
        'base_length',
        'base_width',
        'base_height',
        'x30_base_elevation',
        'lidar_x',
        'lidar_y',
        'lidar_z',
        'lidar_roll',
        'lidar_pitch',
        'lidar_yaw',
    )

    robot_description = ParameterValue(
        Command(
            [
                'xacro ',
                str(xacro_file),
                *[
                    token
                    for argument in dimensions_and_pose
                    for token in (
                        f' {argument}:=',
                        LaunchConfiguration(argument),
                    )
                ],
            ]
        ),
        value_type=str,
    )

    arguments = [
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='Use the ROS simulation clock.'),
        DeclareLaunchArgument('base_length', default_value='0.60'),
        DeclareLaunchArgument('base_width', default_value='0.50'),
        DeclareLaunchArgument('base_height', default_value='0.30'),
        DeclareLaunchArgument('x30_base_elevation', default_value='0.646'),
        DeclareLaunchArgument('lidar_x', default_value='0.0'),
        DeclareLaunchArgument('lidar_y', default_value='0.0'),
        DeclareLaunchArgument('lidar_z', default_value='0.18'),
        DeclareLaunchArgument('lidar_roll', default_value='0.0'),
        DeclareLaunchArgument('lidar_pitch', default_value='0.0'),
        DeclareLaunchArgument('lidar_yaw', default_value='0.0'),
    ]

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[
            {'robot_description': robot_description},
            {'use_sim_time': use_sim_time},
        ],
    )

    return LaunchDescription(arguments + [robot_state_publisher])
