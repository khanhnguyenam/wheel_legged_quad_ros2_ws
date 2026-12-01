option(WQL_WARNINGS_AS_ERRORS "Treat compiler warnings as errors" OFF)
find_package(ament_cmake REQUIRED)
find_package(Eigen3 3.4 REQUIRED NO_MODULE)
find_package(legged_common REQUIRED)
find_package(legged_interface REQUIRED)
find_package(qpoases_catkin REQUIRED)

add_library(wheel_legged_wbc SHARED
  src/QPSolver.cpp
  src/HierarchicalQP.cpp
  src/WholeBodyController.cpp
  src/constraint/WholeBodyConstraints.cpp
  src/constraint/JointMotionConstraint.cpp
  src/cost/TrackingCosts.cpp)
target_compile_features(wheel_legged_wbc PUBLIC cxx_std_20)
target_include_directories(wheel_legged_wbc PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(wheel_legged_wbc PUBLIC legged_common legged_interface)
target_include_directories(wheel_legged_wbc SYSTEM PRIVATE ${qpoases_catkin_INCLUDE_DIRS})
target_link_libraries(wheel_legged_wbc PUBLIC Eigen3::Eigen PRIVATE ${qpoases_catkin_LIBRARIES})
target_compile_options(wheel_legged_wbc PRIVATE -Wall -Wextra -Wpedantic)
if(WQL_WARNINGS_AS_ERRORS)
  target_compile_options(wheel_legged_wbc PRIVATE -Werror)
endif()

install(TARGETS wheel_legged_wbc EXPORT export_wheel_legged_wbc LIBRARY DESTINATION lib)
ament_export_targets(export_wheel_legged_wbc HAS_LIBRARY_TARGET)
ament_export_dependencies(Eigen3 legged_common legged_interface qpoases_catkin)
if(BUILD_TESTING)
  enable_testing()
  find_package(GTest REQUIRED)
  include(GoogleTest)
  add_executable(test_optimization_wbc test/test_optimization_wbc.cpp test/test_hybrid_trajectory.cpp test/test_gait_dynamics.cpp
    test/test_physical_constraints.cpp test/test_planar_commands.cpp test/test_wheel_legged_trajectory.cpp)
  target_link_libraries(test_optimization_wbc PRIVATE wheel_legged_wbc GTest::gtest_main)
  target_compile_definitions(test_optimization_wbc PRIVATE
    B2W_WBC_TEST_URDF="${CMAKE_CURRENT_SOURCE_DIR}/../legged_examples/wheel_legged_unitree/b2w_description/urdf/b2w_description.urdf")
  gtest_discover_tests(test_optimization_wbc DISCOVERY_MODE PRE_TEST)
endif()
