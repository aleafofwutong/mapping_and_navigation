from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    package_share = Path(get_package_share_directory('sentry_quadruped_control'))

    joint_state_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'joint_state_broadcaster',
            '--controller-manager', LaunchConfiguration('controller_manager'),
            '--controller-manager-timeout', '30',
            '--service-call-timeout', '10',
        ],
        output='screen',
    )
    leg_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'x30_leg_controller',
            '--controller-manager', LaunchConfiguration('controller_manager'),
            '--controller-manager-timeout', '30',
            '--service-call-timeout', '10',
        ],
        output='screen',
    )
    policy_node = Node(
        package='sentry_quadruped_control',
        executable='x30_policy_node',
        name='x30_policy_controller',
        output='screen',
        parameters=[{
            'use_sim_time': ParameterValue(
                LaunchConfiguration('use_sim_time'), value_type=bool
            ),
            'model_path': str(package_share / 'models' / 'lite3_policy.onnx'),
            'policy_enabled': ParameterValue(
                LaunchConfiguration('policy_enabled'), value_type=bool
            ),
            'control_rate_hz': ParameterValue(
                LaunchConfiguration('control_rate_hz'), value_type=float
            ),
            'control_mode': LaunchConfiguration('control_mode'),
            'command_interface': LaunchConfiguration('command_interface'),
            'policy_residual_scale': ParameterValue(
                LaunchConfiguration('policy_residual_scale'), value_type=float
            ),
            'position_kp': ParameterValue(
                LaunchConfiguration('position_kp'), value_type=float
            ),
            'position_kd': ParameterValue(
                LaunchConfiguration('position_kd'), value_type=float
            ),
            'joint_command_rate_limit': ParameterValue(
                LaunchConfiguration('joint_command_rate_limit'), value_type=float
            ),
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument('controller_manager', default_value='/controller_manager'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('policy_enabled', default_value='true'),
        DeclareLaunchArgument('control_rate_hz', default_value='50.0'),
        DeclareLaunchArgument('control_mode', default_value='physical_walk'),
        DeclareLaunchArgument('command_interface', default_value='position'),
        DeclareLaunchArgument('policy_residual_scale', default_value='0.0'),
        DeclareLaunchArgument('position_kp', default_value='100.0'),
        DeclareLaunchArgument('position_kd', default_value='2.5'),
        DeclareLaunchArgument('joint_command_rate_limit', default_value='6.0'),
        joint_state_spawner,
        RegisterEventHandler(
            OnProcessExit(
                target_action=joint_state_spawner,
                on_exit=[leg_controller_spawner],
            )
        ),
        RegisterEventHandler(
            OnProcessExit(
                target_action=leg_controller_spawner,
                on_exit=[policy_node],
            )
        ),
    ])
