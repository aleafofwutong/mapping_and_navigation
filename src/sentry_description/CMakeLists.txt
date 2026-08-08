cmake_minimum_required(VERSION 3.8)
project(sentry_description)

find_package(ament_cmake REQUIRED)
install(DIRECTORY
  launch
  rviz
  urdf
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY meshes/
  DESTINATION share/${PROJECT_NAME}/meshes
  FILES_MATCHING PATTERN "*.dae"
)

ament_package()
