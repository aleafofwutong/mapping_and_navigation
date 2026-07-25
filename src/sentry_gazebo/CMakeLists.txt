cmake_minimum_required(VERSION 3.8)
project(sentry_gazebo)

find_package(ament_cmake REQUIRED)

install(DIRECTORY
  launch
  urdf
  worlds
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/runtime_limit.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
