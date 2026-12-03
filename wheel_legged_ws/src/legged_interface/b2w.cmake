find_package(Eigen3 3.4 REQUIRED NO_MODULE)
find_package(geometry_msgs REQUIRED)
find_package(legged_common REQUIRED)
find_package(pinocchio REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/WheelContactProbabilities.msg"
  "msg/ContactProbabilities.msg"
  "msg/WbcOutput.msg"
  DEPENDENCIES geometry_msgs std_msgs
)

add_library(${PROJECT_NAME}_core SHARED
  src/WheelLeggedInterface.cpp
  src/optimization/QPProblem.cpp
  src/trajectory/QuinticSpline.cpp
  src/trajectory/PlanarArc.cpp
  src/trajectory/BaseTrajectoryOptimizer.cpp
  src/trajectory/CentroidalMpc.cpp
  src/trajectory/WheelTrajectoryOptimizer.cpp
  src/trajectory/WheelLeggedWheelTrajectory.cpp
  src/trajectory/WheelLeggedBaseTrajectory.cpp
  src/trajectory/WheelLeggedLocomotion.cpp
  src/cost/TrajectoryCost.cpp
  src/cost/BaseTrajectoryCost.cpp
  src/cost/CentroidalTrackingCost.cpp
  src/cost/WheelTrajectoryCost.cpp
  src/constraint/TrajectoryConstraints.cpp
  src/constraint/SupportSegment.cpp
  src/constraint/CentroidalContactConstraint.cpp
  src/constraint/WheelWorkspaceConstraint.cpp
  src/initialization/GaitSchedule.cpp
  src/initialization/ContactSequence.cpp
  src/RobotModel.cpp
  src/SyntheticRobotModel.cpp
  src/PinocchioRobotModel.cpp
  src/TerrainPlane.cpp
  src/constraint/ContactFrames.cpp
  src/constraint/FrictionCone.cpp
)

target_compile_features(${PROJECT_NAME}_core PRIVATE cxx_std_20)

target_include_directories(${PROJECT_NAME}_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(${PROJECT_NAME}_core legged_common)

target_link_libraries(${PROJECT_NAME}_core
  Eigen3::Eigen
  pinocchio::pinocchio
)

target_compile_options(${PROJECT_NAME}_core PRIVATE
  -Wall -Wextra -Wpedantic
)

install(TARGETS ${PROJECT_NAME}_core
  EXPORT export_${PROJECT_NAME}_core
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
  INCLUDES DESTINATION include
)


if(BUILD_TESTING)
  find_package(GTest REQUIRED)
  include(GoogleTest)

  add_executable(
    legged_interface_test_contact_frames
    test/test_contact_frames.cpp
  )

  target_link_libraries(
    legged_interface_test_contact_frames
    PRIVATE
    ${PROJECT_NAME}_core
    GTest::gtest_main
  )

  target_compile_features(legged_interface_test_contact_frames PRIVATE cxx_std_20)
  gtest_discover_tests(
    legged_interface_test_contact_frames
    DISCOVERY_TIMEOUT 30
  )

  add_executable(legged_interface_test_pinocchio_robot_model
    test/test_pinocchio_robot_model.cpp
  )
  target_compile_definitions(legged_interface_test_pinocchio_robot_model PRIVATE
    B2W_TEST_URDF="${CMAKE_CURRENT_SOURCE_DIR}/../legged_examples/wheel_legged_unitree/b2w_description/urdf/b2w_description.urdf"
  )
  target_link_libraries(legged_interface_test_pinocchio_robot_model PRIVATE
    ${PROJECT_NAME}_core GTest::gtest_main pinocchio::pinocchio
  )
  target_compile_features(legged_interface_test_pinocchio_robot_model PRIVATE cxx_std_20)
  gtest_discover_tests(legged_interface_test_pinocchio_robot_model DISCOVERY_TIMEOUT 30)
endif()

ament_export_targets(
  export_${PROJECT_NAME}_core HAS_LIBRARY_TARGET
)

ament_export_dependencies(
  Eigen3
  legged_common
  pinocchio
  rosidl_default_runtime
)

ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME}_core)

