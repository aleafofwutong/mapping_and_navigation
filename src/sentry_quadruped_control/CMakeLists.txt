cmake_minimum_required(VERSION 3.8)
project(sentry_quadruped_control)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)

if(NOT CMAKE_SYSTEM_PROCESSOR MATCHES "^(x86_64|amd64|AMD64)$")
  message(FATAL_ERROR "The vendored ONNX Runtime binary currently supports x86_64 only")
endif()

set(ONNXRUNTIME_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/third_party/onnxruntime")
set(ONNXRUNTIME_LIBRARY "${ONNXRUNTIME_ROOT}/lib/libonnxruntime.so")

add_library(lite3_policy STATIC
  src/lite3_policy.cpp
)
target_include_directories(lite3_policy
  PUBLIC include
  PRIVATE "${ONNXRUNTIME_ROOT}/include"
)
target_link_libraries(lite3_policy PUBLIC "${ONNXRUNTIME_LIBRARY}")
target_compile_options(lite3_policy PRIVATE -Wall -Wextra -Wpedantic)

add_library(x30_trot_gait STATIC
  src/x30_trot_gait.cpp
)
target_include_directories(x30_trot_gait PUBLIC include)
target_compile_options(x30_trot_gait PRIVATE -Wall -Wextra -Wpedantic)

add_executable(x30_policy_node
  src/x30_policy_node.cpp
)
target_include_directories(x30_policy_node PRIVATE include)
ament_target_dependencies(x30_policy_node
  geometry_msgs
  rclcpp
  sensor_msgs
  std_msgs
  tf2
)
target_link_libraries(x30_policy_node lite3_policy x30_trot_gait)
target_compile_options(x30_policy_node PRIVATE -Wall -Wextra -Wpedantic)
set_target_properties(x30_policy_node PROPERTIES
  INSTALL_RPATH "\$ORIGIN"
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_x30_trot_gait test/test_x30_trot_gait.cpp)
  target_include_directories(test_x30_trot_gait PRIVATE include)
  target_link_libraries(test_x30_trot_gait x30_trot_gait)
endif()

install(TARGETS x30_policy_node
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY
  config
  launch
  licenses
  models
  DESTINATION share/${PROJECT_NAME}
)
install(FILES README.md
  DESTINATION share/${PROJECT_NAME}
)
install(DIRECTORY third_party/onnxruntime/lib/
  DESTINATION lib/${PROJECT_NAME}
  FILES_MATCHING PATTERN "libonnxruntime.so*"
)

ament_package()
