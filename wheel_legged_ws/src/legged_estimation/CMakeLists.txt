cmake_minimum_required(VERSION 3.10)
project(legged_estimation)

set(CMAKE_POSITION_INDEPENDENT_CODE ON)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(ament_cmake REQUIRED)
find_package(Boost REQUIRED COMPONENTS filesystem log log_setup system)
find_package(pinocchio REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(realtime_tools REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(legged_common REQUIRED)
find_package(ocs2_legged_robot REQUIRED)

add_library(${PROJECT_NAME}
  src/StateEstimateBase.cpp
  src/FromTopicEstimate.cpp
  src/GroundTruthOdometry.cpp
  src/LinearKalmanFilter.cpp
  src/NormalizedContactDetector.cpp
  src/PointFootContactEstimator.cpp
)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_include_directories(${PROJECT_NAME} PRIVATE ${pinocchio_INCLUDE_DIRS})
ament_target_dependencies(${PROJECT_NAME}
  rclcpp
  rclcpp_lifecycle
  geometry_msgs
  nav_msgs
  realtime_tools
  tf2
  tf2_geometry_msgs
  tf2_ros
  legged_common
  ocs2_legged_robot
)

install(TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY include/ DESTINATION include)

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(rclcpp rclcpp_lifecycle geometry_msgs nav_msgs realtime_tools tf2 tf2_geometry_msgs tf2_ros
                          legged_common ocs2_legged_robot)
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(ground_truth_odometry_test test/GroundTruthOdometry_test.cpp)
  target_link_libraries(ground_truth_odometry_test ${PROJECT_NAME})
  ament_target_dependencies(ground_truth_odometry_test nav_msgs rclcpp realtime_tools)
endif()
ament_package()
