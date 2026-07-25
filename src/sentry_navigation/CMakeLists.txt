cmake_minimum_required(VERSION 3.8)
project(sentry_navigation)

find_package(ament_cmake REQUIRED)

install(DIRECTORY
  config
  launch
  maps
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/map_marker_publisher.py
  scripts/safe_save_map.py
  scripts/sim_initial_pose.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
