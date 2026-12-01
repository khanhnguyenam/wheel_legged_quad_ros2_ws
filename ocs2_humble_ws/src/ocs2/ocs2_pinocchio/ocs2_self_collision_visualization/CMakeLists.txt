cmake_minimum_required(VERSION 3.10.2)
project(ocs2_self_collision_visualization)

set(CMAKE_POSITION_INDEPENDENT_CODE ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

set(AMENT_DEPENDENCIES
  coal
  ocs2_core
  ocs2_pinocchio_interface
  ocs2_ros2_interfaces
  ocs2_self_collision
  rclcpp
  visualization_msgs
)

find_package(ament_cmake REQUIRED)
set(COAL_DISABLE_HPP_FCL_WARNINGS ON)
foreach(dependency IN LISTS AMENT_DEPENDENCIES)
  find_package(${dependency} REQUIRED)
endforeach()
find_package(Eigen3 3.3 REQUIRED NO_MODULE)
find_package(Boost REQUIRED COMPONENTS filesystem log log_setup system)
find_package(urdfdom REQUIRED)
find_package(pinocchio REQUIRED)

add_library(${PROJECT_NAME} src/GeometryInterfaceVisualization.cpp)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${EIGEN3_INCLUDE_DIRS}
  ${pinocchio_INCLUDE_DIRS}
)
target_compile_definitions(${PROJECT_NAME} PUBLIC
  COAL_BACKWARD_COMPATIBILITY_WITH_HPP_FCL
  COAL_DISABLE_HPP_FCL_WARNINGS
  PINOCCHIO_URDFDOM_TYPEDEF_SHARED_PTR
  PINOCCHIO_URDFDOM_USE_STD_SHARED_PTR
)
target_compile_options(${PROJECT_NAME} PUBLIC
  ${OCS2_CXX_FLAGS}
  ${pinocchio_CFLAGS_OTHER}
  -Wno-ignored-attributes
)
ament_target_dependencies(${PROJECT_NAME} ${AMENT_DEPENDENCIES})
target_link_libraries(${PROJECT_NAME} coal::coal ${pinocchio_LIBRARIES})

install(TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY include/ DESTINATION include)

ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME})
ament_export_targets(export_${PROJECT_NAME})
ament_export_dependencies(${AMENT_DEPENDENCIES})
ament_package()
