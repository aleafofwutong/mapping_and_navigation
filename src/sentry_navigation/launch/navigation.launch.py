# Copyright (c) 2026 TsingYun RoboMaster

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml


def _retry_lifecycle_transition(node_name, transition):
    # The map server can take longer than the launch timer to create its
    # lifecycle service when Gazebo is loading the robot at the same time.
    command = (
        'for attempt in $(seq 1 60); do '
        f'/opt/ros/humble/bin/ros2 lifecycle set {node_name} {transition} '
        '&& exit 0; sleep 0.5; '
        'done; echo "lifecycle transition timed out" >&2; exit 1'
    )
    return ExecuteProcess(
        cmd=['/bin/bash', '-c', command],
        output='screen',
    )


def _launch_setup(context):
    mode = LaunchConfiguration('mode').perform(context).strip().lower()
    if mode not in ('mapping', 'navigation'):
        raise RuntimeError(
            "Invalid mode {!r}; expected 'mapping' or 'navigation'.".format(mode)
        )

    map_path = Path(LaunchConfiguration('map').perform(context)).expanduser()
    auto_initial_pose = LaunchConfiguration('auto_initial_pose').perform(context).lower()
    if auto_initial_pose not in ('true', 'false'):
        raise RuntimeError("auto_initial_pose must be true or false")
    if mode == 'navigation':
        if not map_path.is_absolute():
            raise RuntimeError(
                "The 'map' argument must be an absolute YAML path in navigation mode."
            )
        if map_path.suffix.lower() not in ('.yaml', '.yml'):
            raise RuntimeError("The 'map' argument must point to a .yaml or .yml file.")
        if not map_path.is_file():
            raise RuntimeError('Map YAML does not exist: {}'.format(map_path))

    nav2_share = Path(get_package_share_directory('nav2_bringup'))
    bt_navigator_share = Path(get_package_share_directory('nav2_bt_navigator'))
    navigation_share = Path(get_package_share_directory('sentry_navigation'))
    use_sim_time = LaunchConfiguration('use_sim_time')
    use_path_smoothing = (
        LaunchConfiguration('use_path_smoothing').perform(context).lower()
    )
    if use_path_smoothing not in ('true', 'false'):
        raise RuntimeError("use_path_smoothing must be true or false")
    if use_path_smoothing == 'true':
        behavior_tree_dir = navigation_share / 'behavior_trees'
        nav_to_pose_bt = behavior_tree_dir / 'navigate_to_pose_with_smoothing.xml'
        nav_through_poses_bt = (
            behavior_tree_dir / 'navigate_through_poses_with_smoothing.xml'
        )
    else:
        behavior_tree_dir = bt_navigator_share / 'behavior_trees'
        nav_to_pose_bt = (
            behavior_tree_dir / 'navigate_to_pose_w_replanning_and_recovery.xml'
        )
        nav_through_poses_bt = (
            behavior_tree_dir
            / 'navigate_through_poses_w_replanning_and_recovery.xml'
        )
    navigation_param_rewrites = {
        'use_sim_time': use_sim_time,
        'default_nav_to_pose_bt_xml': str(nav_to_pose_bt),
        'default_nav_through_poses_bt_xml': str(nav_through_poses_bt),
    }
    params_file = RewrittenYaml(
        source_file=LaunchConfiguration('params'),
        param_rewrites=navigation_param_rewrites,
        convert_types=True,
    )
    localization_param_rewrites = {
        'use_sim_time': use_sim_time,
        'yaml_filename': str(map_path),
    }
    # The Gazebo world and reference map share the same origin.  Keep the
    # simulator's odometry as the authoritative pose so AMCL cannot introduce
    # a second, drifting map->odom correction during a long run.
    if use_sim_time.perform(context).lower() == 'true':
        localization_param_rewrites['tf_broadcast'] = 'false'
    localization_params_file = RewrittenYaml(
        source_file=LaunchConfiguration('params'),
        param_rewrites=localization_param_rewrites,
        convert_types=True,
    )
    slam_params_file = RewrittenYaml(
        source_file=LaunchConfiguration('slam_params'),
        param_rewrites={'use_sim_time': use_sim_time},
        convert_types=True,
    )
    log_level = LaunchConfiguration('log_level')

    pointcloud_to_laserscan = Node(
        package='pointcloud_to_laserscan',
        executable='pointcloud_to_laserscan_node',
        name='pointcloud_to_laserscan',
        output='screen',
        parameters=[
            LaunchConfiguration('pointcloud_params'),
            {'use_sim_time': use_sim_time},
        ],
        remappings=[
            ('cloud_in', '/lidar/points'),
            ('scan', '/scan'),
        ],
        arguments=['--ros-args', '--log-level', log_level],
    )

    map_marker_publisher = Node(
        package='sentry_navigation',
        executable='map_marker_publisher.py',
        name='map_marker_publisher',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
    )

    actions = [pointcloud_to_laserscan, map_marker_publisher]

    if mode == 'mapping':
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    str(nav2_share / 'launch' / 'slam_launch.py')
                ),
                launch_arguments={
                    'params_file': slam_params_file,
                    'use_sim_time': use_sim_time,
                    'autostart': 'true',
                    'log_level': log_level,
                }.items(),
            )
        )
    else:
        common_arguments = {
            'params_file': params_file,
            'use_sim_time': use_sim_time,
            'autostart': 'true',
            'use_composition': 'False',
            'log_level': log_level,
        }
        # Start localization explicitly so map_server receives the map path in the
        # same parameter file as AMCL. Activate the lifecycle nodes in order; the
        # Humble lifecycle manager can race map_server's bond during startup.
        localization_remappings = [('/tf', 'tf'), ('/tf_static', 'tf_static')]
        map_configure = _retry_lifecycle_transition('/map_server', 'configure')
        map_activate = _retry_lifecycle_transition('/map_server', 'activate')
        amcl_configure = _retry_lifecycle_transition('/amcl', 'configure')
        amcl_activate = _retry_lifecycle_transition('/amcl', 'activate')
        localization_nodes = [
            Node(
                package='nav2_map_server',
                executable='map_server',
                name='map_server',
                output='screen',
                parameters=[localization_params_file],
                remappings=localization_remappings,
                arguments=['--ros-args', '--log-level', log_level],
            ),
            Node(
                package='nav2_amcl',
                executable='amcl',
                name='amcl',
                output='screen',
                parameters=[localization_params_file],
                remappings=localization_remappings,
                arguments=['--ros-args', '--log-level', log_level],
            ),
            TimerAction(period=1.5, actions=[map_configure]),
            RegisterEventHandler(
                OnProcessExit(target_action=map_configure, on_exit=[map_activate])
            ),
            RegisterEventHandler(
                OnProcessExit(target_action=map_activate, on_exit=[amcl_configure])
            ),
            RegisterEventHandler(
                OnProcessExit(target_action=amcl_configure, on_exit=[amcl_activate])
            ),
        ]
        if use_sim_time.perform(context).lower() == 'true':
            localization_nodes.insert(
                0,
                Node(
                    package='tf2_ros',
                    executable='static_transform_publisher',
                    name='sim_map_to_odom',
                    arguments=[
                        '--x', '0', '--y', '0', '--z', '0',
                        '--roll', '0', '--pitch', '0', '--yaw', '0',
                        '--frame-id', 'map', '--child-frame-id', 'odom',
                    ],
                    output='screen',
                ),
            )
        actions.extend(localization_nodes)
        actions.append(
            TimerAction(
                period=1.5,
                actions=[
                    ExecuteProcess(
                        cmd=[
                            '/usr/bin/python3',
                            str(
                                navigation_share.parents[1]
                                / 'lib'
                                / 'sentry_navigation'
                                / 'sim_initial_pose.py'
                            ),
                            '--ros-args',
                            '-p', ['use_sim_time:=', use_sim_time],
                        ],
                        output='screen',
                        additional_env={'RCUTILS_LOGGING_BUFFERED_STREAM': '1'},
                        condition=IfCondition(
                            LaunchConfiguration('auto_initial_pose')
                        ),
                    )
                ],
            )
        )
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    str(nav2_share / 'launch' / 'navigation_launch.py')
                ),
                launch_arguments=common_arguments.items(),
            )
        )
        actions.append(
            Node(
                package='sentry_navigation',
                executable='robust_path_filter_node.py',
                name='robust_path_filter',
                output='screen',
                parameters=[
                    LaunchConfiguration('trajectory_filter_params'),
                    {'use_sim_time': use_sim_time},
                ],
                arguments=['--ros-args', '--log-level', log_level],
                condition=IfCondition(LaunchConfiguration('use_trajectory_filter')),
            )
        )

    return actions


def generate_launch_description():
    navigation_share = Path(get_package_share_directory('sentry_navigation'))
    description_share = Path(get_package_share_directory('sentry_description'))

    defaults = {
        'map': navigation_share / 'maps' / 'sim_room.yaml',
        'params': navigation_share / 'config' / 'nav2' / 'params.yaml',
        'slam_params': navigation_share / 'config' / 'slam_toolbox.yaml',
        'pointcloud_params': (
            navigation_share / 'config' / 'pointcloud_to_laserscan.yaml'
        ),
        'trajectory_filter_params': (
            navigation_share / 'config' / 'trajectory_filter.yaml'
        ),
        'rviz_config': description_share / 'rviz' / 'sentry.rviz',
    }

    declarations = [
        DeclareLaunchArgument(
            'mode', default_value='navigation',
            description="Operating mode: 'mapping' or 'navigation'."),
        DeclareLaunchArgument(
            'map', default_value=str(defaults['map']),
            description='Absolute map YAML path used in navigation mode.'),
        DeclareLaunchArgument(
            'auto_initial_pose', default_value='false',
            description='Publish the origin pose automatically for simulation only.'),
        DeclareLaunchArgument(
            'use_rviz', default_value='true',
            description='Start RViz with the sentry navigation configuration.'),
        DeclareLaunchArgument(
            'params', default_value=str(defaults['params']),
            description='Nav2 parameter file.'),
        DeclareLaunchArgument(
            'slam_params', default_value=str(defaults['slam_params']),
            description='slam_toolbox parameter file used in mapping mode.'),
        DeclareLaunchArgument(
            'pointcloud_params', default_value=str(defaults['pointcloud_params']),
            description='pointcloud_to_laserscan parameter file.'),
        DeclareLaunchArgument(
            'trajectory_filter_params',
            default_value=str(defaults['trajectory_filter_params']),
            description='Robust path-filter parameter file.'),
        DeclareLaunchArgument(
            'use_trajectory_filter', default_value='false',
            description='Publish collision-checked /plan_filtered for preview.'),
        DeclareLaunchArgument(
            'use_path_smoothing', default_value='true',
            description='Execute collision-checked smoothed paths in Nav2.'),
        DeclareLaunchArgument(
            'rviz_config', default_value=str(defaults['rviz_config']),
            description='RViz configuration file.'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='Use the ROS simulation clock.'),
        DeclareLaunchArgument(
            'log_level', default_value='info',
            description='Logging level for launched nodes.'),
    ]

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', LaunchConfiguration('rviz_config')],
        parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}],
        condition=IfCondition(LaunchConfiguration('use_rviz')),
    )

    return LaunchDescription(
        declarations + [
            DeclareLaunchArgument(
                'rviz_delay_sec',
                default_value='4.0',
                description='Wait for simulation model and TF before starting RViz.',
            ),
            OpaqueFunction(function=_launch_setup),
            TimerAction(
                period=LaunchConfiguration('rviz_delay_sec'),
                actions=[rviz],
            ),
        ]
    )
