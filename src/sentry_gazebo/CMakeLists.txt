cmake_minimum_required(VERSION 3.8)
project(sentry_gazebo)

find_package(ament_cmake REQUIRED)
find_package(gazebo REQUIRED)
find_package(gazebo_ros REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp REQUIRED)

add_library(x30_initial_pose_plugin SHARED
  src/x30_initial_pose_plugin.cpp
)
target_include_directories(x30_initial_pose_plugin PRIVATE ${GAZEBO_INCLUDE_DIRS})
target_link_libraries(x30_initial_pose_plugin ${GAZEBO_LIBRARIES})
ament_target_dependencies(x30_initial_pose_plugin gazebo_ros geometry_msgs rclcpp)
target_compile_options(x30_initial_pose_plugin PRIVATE -Wall -Wextra -Wpedantic)

install(DIRECTORY
  launch
  urdf
  worlds
  DESTINATION share/${PROJECT_NAME}
)

install(TARGETS x30_initial_pose_plugin
  LIBRARY DESTINATION lib
)

install(PROGRAMS
  scripts/ground_truth_odometry.py
  scripts/runtime_limit.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
