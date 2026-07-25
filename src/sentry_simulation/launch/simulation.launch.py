from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    config = PathJoinSubstitution([
        FindPackageShare("sentry_simulation"),
        "config",
        "sim_world.yaml",
    ])
    simulator = Node(
        package="sentry_simulation",
        executable="planar_sim_node",
        name="planar_sim_node",
        parameters=[
            config,
            {
                "use_sim_time": LaunchConfiguration("use_sim_time"),
                "max_runtime_sec": LaunchConfiguration("max_runtime_sec"),
            },
        ],
        arguments=[
            "--ros-args",
            "--log-level",
            LaunchConfiguration("log_level"),
        ],
        output="screen",
    )

    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("max_runtime_sec", default_value="1200.0"),
        DeclareLaunchArgument("log_level", default_value="info"),
        simulator,
        RegisterEventHandler(
            OnProcessExit(
                target_action=simulator,
                on_exit=[EmitEvent(event=Shutdown(reason="simulator exited"))],
            )
        ),
    ])
