cmake_minimum_required(VERSION 3.8)
project(legged_controllers)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(ament_index_cpp REQUIRED)
set(COAL_DISABLE_HPP_FCL_WARNINGS ON)
find_package(coal CONFIG REQUIRED)
find_package(Boost REQUIRED COMPONENTS filesystem log log_setup system)
find_package(angles REQUIRED)
find_package(controller_interface REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(realtime_tools REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(legged_common REQUIRED)
find_package(legged_estimation REQUIRED)
find_package(legged_interface REQUIRED)
find_package(legged_wbc REQUIRED)
find_package(ocs2_centroidal_model REQUIRED)
find_package(ocs2_legged_robot REQUIRED)
find_package(ocs2_legged_robot_ros REQUIRED)
find_package(ocs2_mpc REQUIRED)
find_package(ocs2_ros2_msgs REQUIRED)
find_package(ocs2_ros2_interfaces REQUIRED)
find_package(ocs2_robotic_tools REQUIRED)
find_package(ocs2_sqp REQUIRED)
find_package(ocs2_self_collision_visualization REQUIRED)

add_library(${PROJECT_NAME} SHARED src/LeggedController.cpp src/JointCommandController.cpp
  src/WheelLeggedController.cpp src/gait/HybridLocomotion.cpp)
target_compile_features(${PROJECT_NAME} PRIVATE cxx_std_20)
target_compile_definitions(${PROJECT_NAME} PRIVATE LEGGED_WBC_COMPONENT)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(${PROJECT_NAME}
  legged_common::legged_common
  legged_estimation::legged_estimation
  legged_interface::legged_interface
  legged_wbc::legged_wbc
)
ament_target_dependencies(${PROJECT_NAME}
  ament_index_cpp
  angles
  controller_interface
  hardware_interface
  legged_interface
  legged_estimation
  legged_wbc
  std_msgs
  pluginlib
  rclcpp
  rclcpp_lifecycle
  realtime_tools
  sensor_msgs
  geometry_msgs
  nav_msgs
  rcl_interfaces
  ocs2_centroidal_model
  ocs2_legged_robot
  ocs2_legged_robot_ros
  ocs2_mpc
  ocs2_ros2_interfaces
  ocs2_ros2_msgs
  ocs2_robotic_tools
  ocs2_sqp
  ocs2_self_collision_visualization
)
pluginlib_export_plugin_description_file(controller_interface legged_controllers_plugins.xml)

add_executable(legged_mpc src/LeggedMpcNode.cpp)
target_include_directories(legged_mpc PRIVATE include)
target_link_libraries(legged_mpc legged_interface::legged_interface)
ament_target_dependencies(legged_mpc
  ament_index_cpp
  rclcpp
  ocs2_legged_robot_ros
  ocs2_ros2_interfaces
  ocs2_sqp
)

add_executable(legged_dummy src/LeggedDummyNode.cpp)
target_include_directories(legged_dummy PRIVATE include)
target_link_libraries(legged_dummy legged_interface::legged_interface)
ament_target_dependencies(legged_dummy
  ament_index_cpp
  rclcpp
  ocs2_legged_robot
  ocs2_ros2_msgs
  ocs2_ros2_interfaces
)

add_executable(legged_target_trajectories_publisher src/TargetTrajectoriesPublisher.cpp)
target_include_directories(legged_target_trajectories_publisher PRIVATE include)
ament_target_dependencies(legged_target_trajectories_publisher
  ament_index_cpp
  geometry_msgs
  legged_common
  rclcpp
  tf2
  tf2_geometry_msgs
  tf2_ros
  ocs2_mpc
  ocs2_ros2_interfaces
  ocs2_ros2_msgs
  ocs2_robotic_tools
)

add_executable(legged_gait_command src/GaitCommandNode.cpp)
ament_target_dependencies(legged_gait_command
  ament_index_cpp ocs2_legged_robot_ros rclcpp)

install(TARGETS ${PROJECT_NAME} legged_mpc legged_dummy legged_target_trajectories_publisher legged_gait_command
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_joint_command_validation test/test_joint_command_validation.cpp)
  target_include_directories(test_joint_command_validation PRIVATE include)
  ament_target_dependencies(test_joint_command_validation sensor_msgs)
  ament_add_gtest(test_brake_target test/test_brake_target.cpp)
  target_include_directories(test_brake_target PRIVATE include)
  target_link_libraries(test_brake_target Eigen3::Eigen)
endif()

include(b2w.cmake)
ament_package()
