cmake_minimum_required(VERSION 3.10)
project(legged_wbc)

set(CMAKE_POSITION_INDEPENDENT_CODE ON)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_gtest REQUIRED)
find_package(Boost REQUIRED COMPONENTS filesystem log log_setup system)
find_package(Eigen3 3.3 REQUIRED NO_MODULE)
find_package(pinocchio REQUIRED)
find_package(ocs2_legged_robot REQUIRED)
find_package(legged_common REQUIRED)
find_package(qpoases_catkin REQUIRED)

add_library(${PROJECT_NAME}
  src/HoQp.cpp
  src/WbcBase.cpp
  src/HierarchicalWbc.cpp
  src/WeightedWbc.cpp
)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_include_directories(${PROJECT_NAME} PRIVATE ${pinocchio_INCLUDE_DIRS})
ament_target_dependencies(${PROJECT_NAME} legged_common ocs2_legged_robot qpoases_catkin)

if(BUILD_TESTING)
  ament_add_gtest(legged_wbc_test test/HoQp_test.cpp)
  target_link_libraries(legged_wbc_test ${PROJECT_NAME})
endif()

install(TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY include/ DESTINATION include)

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(ocs2_legged_robot qpoases_catkin)
include(b2w.cmake)
ament_package()
