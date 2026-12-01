cmake_minimum_required(VERSION 3.8)
project(anymal_c_simple_description)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY
    config
    doc
    meshes
    urdf
  DESTINATION share/${PROJECT_NAME}
)

install(
  DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
  FILES_MATCHING PATTERN "*.launch.py"
)

ament_package()