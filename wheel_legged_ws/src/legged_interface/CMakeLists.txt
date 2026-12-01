cmake_minimum_required(VERSION 3.8)
project(legged_interface)

set(CMAKE_POSITION_INDEPENDENT_CODE ON)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(Boost REQUIRED COMPONENTS filesystem log log_setup system)
find_package(Eigen3 3.3 REQUIRED NO_MODULE)
find_package(Threads REQUIRED)
set(COAL_DISABLE_HPP_FCL_WARNINGS ON)
find_package(coal CONFIG REQUIRED)
find_package(pinocchio REQUIRED)
find_package(ocs2_legged_robot REQUIRED)
find_package(ocs2_self_collision REQUIRED)
find_package(ocs2_sqp REQUIRED)

add_library(legged_interface_model
  src/constraint/EndEffectorLinearConstraint.cpp
  src/constraint/FrictionConeConstraint.cpp
  src/constraint/NormalVelocityConstraintCppAd.cpp
  src/constraint/SwingTrajectoryPlanner.cpp
  src/constraint/ZeroForceConstraint.cpp
  src/constraint/ZeroVelocityConstraintCppAd.cpp
  src/initialization/LeggedRobotInitializer.cpp
  src/LeggedInterface.cpp
  src/LeggedRobotPreComputation.cpp
  src/SwitchedModelReferenceManager.cpp
)
set_target_properties(legged_interface_model PROPERTIES EXPORT_NAME legged_interface OUTPUT_NAME legged_interface)
target_include_directories(legged_interface_model PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(legged_interface_model ament_index_cpp ocs2_legged_robot ocs2_self_collision)

add_executable(legged_interface_smoke_test src/legged_interface_smoke_test.cpp)
target_link_libraries(legged_interface_smoke_test legged_interface_model)
ament_target_dependencies(legged_interface_smoke_test ament_index_cpp ocs2_sqp)

install(TARGETS legged_interface_model
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)
install(TARGETS legged_interface_smoke_test RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(ament_index_cpp coal ocs2_legged_robot ocs2_self_collision)
include(b2w.cmake)
ament_package()
