cmake_minimum_required(VERSION 3.8)
project(b2w_description)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY config launch meshes urdf xacro worlds
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
