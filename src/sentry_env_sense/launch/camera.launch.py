import launch
import launch_ros.actions
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return launch.LaunchDescription([
        launch_ros.actions.Node(
            package="sentry_env_sense",
            executable="camera_node",
            name="camera_node",
            namespace="sentry_env_sense",
            parameters=[
                PathJoinSubstitution([
                    FindPackageShare("sentry_env_sense"),
                    "config",
                    "camera_params.yaml",
                ]),
            ],
            output="screen",
        ),
    ])
