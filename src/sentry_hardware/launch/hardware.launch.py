# Copyright (c) 2026 TsingYun RoboMaster

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    default_params = PathJoinSubstitution([
        FindPackageShare("sentry_hardware"),
        "config",
        "params.yaml",
    ])

    return LaunchDescription([
        DeclareLaunchArgument("params_file", default_value=default_params),
        DeclareLaunchArgument("msg_source", default_value="1"),
        DeclareLaunchArgument("pcap_path", default_value=""),
        DeclareLaunchArgument("pcap_repeat", default_value="false"),
        DeclareLaunchArgument("log_level", default_value="info"),
        Node(
            package="sentry_hardware",
            executable="lidar_node",
            name="lidar_node",
            output="screen",
            respawn=False,
            parameters=[
                LaunchConfiguration("params_file"),
                {
                    "msg_source": LaunchConfiguration("msg_source"),
                    "pcap_path": LaunchConfiguration("pcap_path"),
                    "pcap_repeat": LaunchConfiguration("pcap_repeat"),
                },
            ],
            arguments=[
                "--ros-args",
                "--log-level",
                LaunchConfiguration("log_level"),
            ],
        ),
    ])
