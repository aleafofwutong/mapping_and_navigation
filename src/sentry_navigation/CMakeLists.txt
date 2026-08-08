cmake_minimum_required(VERSION 3.8)
project(sentry_navigation)

find_package(ament_cmake REQUIRED)

install(DIRECTORY
  behavior_trees
  config
  docs
  launch
  maps
  DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE
  PATTERN "*.pyc" EXCLUDE
)

install(PROGRAMS
  scripts/filter_route.py
  scripts/map_marker_publisher.py
  scripts/robust_path_filter_node.py
  scripts/safe_save_map.py
  scripts/sim_initial_pose.py
  DESTINATION lib/${PROJECT_NAME}
)

install(FILES
  scripts/trajectory_filter_core.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(
    test_trajectory_filter
    test/test_trajectory_filter.py
  )
  ament_add_pytest_test(
    test_robust_path_filter_helpers
    test/test_robust_path_filter_helpers.py
  )
  ament_add_pytest_test(
    test_navigation_behavior_trees
    test/test_navigation_behavior_trees.py
  )
endif()

ament_package()
