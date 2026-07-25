cmake_minimum_required(VERSION 3.8)
project(sentry_policy)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)

# add_executable(policy_node src/policy_node.cpp)
# ament_target_dependencies(policy_node rclcpp std_msgs)
#
# install(TARGETS
#   policy_node
#   DESTINATION lib/${PROJECT_NAME}
# )

install(DIRECTORY
  launch
  config
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
