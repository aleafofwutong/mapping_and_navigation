# Copyright (c) 2026 TsingYun RoboMaster

import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch.actions import ExecuteProcess


def _as_bool(value, name):
    normalized = value.strip().lower()
    if normalized in ('1', 'true', 'yes', 'on'):
        return True
    if normalized in ('0', 'false', 'no', 'off'):
        return False
    raise RuntimeError(f'{name} must be true or false, got: {value}')


def _include(package, launch_file, arguments, condition=None):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory(package), 'launch', launch_file)
        ),
        launch_arguments=arguments.items(),
        condition=condition,
    )


def _prepare_runtime(context):
    monitor_path = Path(LaunchConfiguration('monitor_path').perform(context)).expanduser().resolve()
    runtime_log_dir = Path(
        LaunchConfiguration('runtime_log_dir').perform(context)
    ).expanduser().resolve()
    if not monitor_path.exists():
        raise RuntimeError(f'monitor path does not exist: {monitor_path}')
    runtime_log_dir.mkdir(parents=True, exist_ok=True)
    return []


def _configure(context):
    mode = LaunchConfiguration('mode').perform(context)
    platform = LaunchConfiguration('platform').perform(context)
    simulator = LaunchConfiguration('simulator').perform(context)
    map_path = LaunchConfiguration('map').perform(context)
    use_rviz = _as_bool(LaunchConfiguration('use_rviz').perform(context), 'use_rviz')
    use_camera = _as_bool(LaunchConfiguration('use_camera').perform(context), 'use_camera')
    log_level = LaunchConfiguration('log_level').perform(context)
    max_runtime = LaunchConfiguration('max_runtime_sec').perform(context)

    if mode not in ('mapping', 'navigation'):
        raise RuntimeError(f'mode must be mapping or navigation, got: {mode}')
    if platform not in ('sim', 'hardware'):
        raise RuntimeError(f'platform must be sim or hardware, got: {platform}')
    if simulator not in ('planar', 'gazebo'):
        raise RuntimeError(f'simulator must be planar or gazebo, got: {simulator}')
    use_sim_time = 'true' if platform == 'sim' and simulator == 'gazebo' else 'false'
    if mode == 'navigation':
        if not map_path:
            map_path = os.path.join(
                get_package_share_directory('sentry_navigation'),
                'maps',
                'sim_room.yaml',
            )
        map_file = Path(map_path).expanduser().resolve()
        if map_file.suffix not in ('.yaml', '.yml') or not map_file.is_file():
            raise RuntimeError(f'navigation map must be a readable YAML file: {map_file}')
        map_path = str(map_file)

    actions = [
        LogInfo(
            msg=f'Starting sentry mode={mode}, platform={platform}, simulator={simulator}'
        ),
    ]

    if platform == 'sim' and simulator == 'planar':
        actions.append(
            LogInfo(
                msg=(
                    'The planar simulator uses a fixed-leg X30 model. '
                    'Use simulator:=gazebo to animate the quadruped gait.'
                )
            )
        )

    if not (platform == 'sim' and simulator == 'gazebo'):
        actions.append(
            _include(
                'sentry_description',
                'description.launch.py',
                {'use_sim_time': use_sim_time},
            )
        )

    if platform == 'sim' and simulator == 'planar':
        actions.append(
            _include(
                'sentry_simulation',
                'simulation.launch.py',
                {
                    'use_sim_time': 'false',
                    'max_runtime_sec': max_runtime,
                    'lidar_rate_hz': LaunchConfiguration('lidar_rate_hz'),
                    'lidar_horizontal_samples': LaunchConfiguration(
                        'lidar_horizontal_samples'
                    ),
                    'lidar_vertical_samples': LaunchConfiguration(
                        'lidar_vertical_samples'
                    ),
                    'log_level': log_level,
                },
            )
        )
    elif platform == 'sim':
        actions.append(
            _include(
                'sentry_gazebo',
                'gazebo.launch.py',
                {
                    'world': LaunchConfiguration('world'),
                    'gui': LaunchConfiguration('gazebo_gui'),
                    'paused': LaunchConfiguration('gazebo_paused'),
                    'spawn_z': LaunchConfiguration('spawn_z'),
                    'x30_base_elevation': LaunchConfiguration('x30_base_elevation'),
                    'auto_unpause': LaunchConfiguration('auto_unpause'),
                    'unpause_delay_sec': LaunchConfiguration('unpause_delay_sec'),
                    'max_runtime_sec': max_runtime,
                    'lidar_rate_hz': LaunchConfiguration('lidar_rate_hz'),
                    'lidar_horizontal_samples': LaunchConfiguration(
                        'lidar_horizontal_samples'
                    ),
                    'lidar_vertical_samples': LaunchConfiguration(
                        'lidar_vertical_samples'
                    ),
                    'lidar_visualize': LaunchConfiguration(
                        'gazebo_lidar_visualize'
                    ),
                    'quadruped_policy_enabled': LaunchConfiguration(
                        'quadruped_policy_enabled'
                    ),
                    'quadruped_control_rate_hz': LaunchConfiguration(
                        'quadruped_control_rate_hz'
                    ),
                    'quadruped_control_mode': LaunchConfiguration(
                        'quadruped_control_mode'
                    ),
                    'quadruped_policy_residual_scale': LaunchConfiguration(
                        'quadruped_policy_residual_scale'
                    ),
                    'quadruped_position_kp': LaunchConfiguration(
                        'quadruped_position_kp'
                    ),
                    'quadruped_position_kd': LaunchConfiguration(
                        'quadruped_position_kd'
                    ),
                    'quadruped_joint_command_rate_limit': LaunchConfiguration(
                        'quadruped_joint_command_rate_limit'
                    ),
                },
            )
        )
    else:
        actions.append(
            _include(
                'sentry_hardware',
                'hardware.launch.py',
                {'log_level': log_level},
            )
        )

    if use_camera:
        actions.append(_include('sentry_env_sense', 'camera.launch.py', {}))

    actions.append(
        _include(
            'sentry_navigation',
            'navigation.launch.py',
            {
                'mode': mode,
                'map': map_path,
                'use_sim_time': use_sim_time,
                'use_rviz': 'true' if use_rviz else 'false',
                'auto_initial_pose': (
                    'true' if platform == 'sim' and mode == 'navigation' else 'false'
                ),
                'use_trajectory_filter': LaunchConfiguration(
                    'use_trajectory_filter'
                ),
                'use_path_smoothing': LaunchConfiguration(
                    'use_path_smoothing'
                ),
                'log_level': log_level,
            },
        )
    )
    return actions


def generate_launch_description():
    bringup_share = Path(get_package_share_directory('sentry_bringup'))
    workspace_root = bringup_share.parents[3]
    default_log_dir = workspace_root / 'runtime_logs'
    guard = ExecuteProcess(
        cmd=[
            os.path.join(
                str(bringup_share.parents[1]),
                'lib',
                'sentry_bringup',
                'resource_guard.py',
            ),
            '--monitor-path', LaunchConfiguration('monitor_path'),
            '--log-dir', LaunchConfiguration('runtime_log_dir'),
            '--disk-warning-gib', LaunchConfiguration('disk_warning_gib'),
            '--disk-stop-gib', LaunchConfiguration('disk_stop_gib'),
            '--memory-stop-mib', LaunchConfiguration('memory_stop_mib'),
            '--log-stop-mib', LaunchConfiguration('log_stop_mib'),
        ],
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='mapping'),
        DeclareLaunchArgument('platform', default_value='sim'),
        DeclareLaunchArgument('simulator', default_value='gazebo'),
        DeclareLaunchArgument('map', default_value=''),
        DeclareLaunchArgument(
            'world',
            default_value=os.path.join(
                get_package_share_directory('sentry_gazebo'),
                'worlds',
                'sentry_room.world',
            ),
        ),
        DeclareLaunchArgument('gazebo_gui', default_value='true'),
        DeclareLaunchArgument('gazebo_paused', default_value='true'),
        DeclareLaunchArgument('spawn_z', default_value='0.0'),
        DeclareLaunchArgument('x30_base_elevation', default_value='0.52'),
        DeclareLaunchArgument('auto_unpause', default_value='true'),
        DeclareLaunchArgument('unpause_delay_sec', default_value='1.0'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        DeclareLaunchArgument('use_camera', default_value='false'),
        DeclareLaunchArgument('use_trajectory_filter', default_value='false'),
        DeclareLaunchArgument('use_path_smoothing', default_value='true'),
        DeclareLaunchArgument('lidar_rate_hz', default_value='4.0'),
        DeclareLaunchArgument('lidar_horizontal_samples', default_value='240'),
        DeclareLaunchArgument('lidar_vertical_samples', default_value='12'),
        DeclareLaunchArgument('gazebo_lidar_visualize', default_value='false'),
        DeclareLaunchArgument('quadruped_policy_enabled', default_value='true'),
        DeclareLaunchArgument('quadruped_control_rate_hz', default_value='50.0'),
        DeclareLaunchArgument('quadruped_control_mode', default_value='physical_walk'),
        DeclareLaunchArgument('quadruped_policy_residual_scale', default_value='0.0'),
        DeclareLaunchArgument('quadruped_position_kp', default_value='100.0'),
        DeclareLaunchArgument('quadruped_position_kd', default_value='2.5'),
        DeclareLaunchArgument('quadruped_joint_command_rate_limit', default_value='6.0'),
        DeclareLaunchArgument('max_runtime_sec', default_value='1200.0'),
        DeclareLaunchArgument('log_level', default_value='info'),
        DeclareLaunchArgument('monitor_path', default_value=str(workspace_root)),
        DeclareLaunchArgument('runtime_log_dir', default_value=str(default_log_dir)),
        DeclareLaunchArgument('disk_warning_gib', default_value='15.0'),
        DeclareLaunchArgument('disk_stop_gib', default_value='10.0'),
        DeclareLaunchArgument('memory_stop_mib', default_value='1024.0'),
        DeclareLaunchArgument('log_stop_mib', default_value='256.0'),
        OpaqueFunction(function=_prepare_runtime),
        SetEnvironmentVariable('ROS_LOG_DIR', LaunchConfiguration('runtime_log_dir')),
        guard,
        RegisterEventHandler(
            OnProcessExit(
                target_action=guard,
                on_exit=[
                    EmitEvent(event=Shutdown(reason='resource guard exited')),
                ],
            )
        ),
        OpaqueFunction(function=_configure),
    ])
