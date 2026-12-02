cmake_minimum_required(VERSION 3.8)
project(legged_gazebo)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(angles REQUIRED)
find_package(gz_ros2_control REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(legged_common REQUIRED)
find_package(ignition-msgs8 REQUIRED)
find_package(ignition-transport11 REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)

if("$ENV{GZ_VERSION}" STREQUAL "harmonic")
  find_package(gz-sim8 REQUIRED)
  set(GZ_SIM gz-sim8::core)
  add_compile_definitions(GZ_HEADERS)
else()
  find_package(ignition-gazebo6 REQUIRED)
  set(GZ_SIM ignition-gazebo6::core)
endif()

add_library(legged_hw_sim SHARED src/LeggedHWSim.cpp)
target_include_directories(legged_hw_sim PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(legged_hw_sim ${GZ_SIM} ignition-msgs8::core ignition-transport11::core)
ament_target_dependencies(legged_hw_sim
  angles gz_ros2_control hardware_interface legged_common pluginlib rclcpp rclcpp_lifecycle)

pluginlib_export_plugin_description_file(gz_ros2_control legged_hw_sim_plugins.xml)

install(TARGETS legged_hw_sim
  EXPORT export_legged_hw_sim
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch worlds DESTINATION share/${PROJECT_NAME})

ament_export_targets(export_legged_hw_sim HAS_LIBRARY_TARGET)
ament_export_dependencies(angles gz_ros2_control hardware_interface legged_common rclcpp rclcpp_lifecycle)
find_package(geometry_msgs REQUIRED)
find_package(legged_interface REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
add_library(b2w_actuator_system SHARED src/B2WActuatorSystem.cpp)
target_link_libraries(b2w_actuator_system ${GZ_SIM} ignition-msgs8::core
  legged_interface::legged_interface__rosidl_typesupport_cpp)
ament_target_dependencies(b2w_actuator_system geometry_msgs legged_common nav_msgs rclcpp sensor_msgs)
install(TARGETS b2w_actuator_system LIBRARY DESTINATION lib)
ament_package()
