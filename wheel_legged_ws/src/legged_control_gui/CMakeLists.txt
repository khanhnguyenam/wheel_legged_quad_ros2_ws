cmake_minimum_required(VERSION 3.8)
project(legged_control_gui)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(Boost REQUIRED COMPONENTS filesystem log log_setup system)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(ocs2_core REQUIRED)
find_package(ocs2_legged_robot REQUIRED)
find_package(ocs2_legged_robot_ros REQUIRED)
find_package(ocs2_ros2_msgs REQUIRED)

add_executable(
  command_bridge
  src/CommandBridge.cpp
)

ament_target_dependencies(
  command_bridge
  ament_index_cpp
  geometry_msgs
  std_msgs
  rclcpp
  ocs2_core
  ocs2_legged_robot
  ocs2_legged_robot_ros
  ocs2_ros2_msgs
)

ament_python_install_package(${PROJECT_NAME})

install(
  TARGETS command_bridge
  DESTINATION lib/${PROJECT_NAME}
)

install(
  PROGRAMS scripts/legged_control_web
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY launch web
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)

  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)

  ament_lint_auto_find_test_dependencies()
endif()

ament_package()