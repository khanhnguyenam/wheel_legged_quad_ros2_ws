cmake_minimum_required(VERSION 3.10.2)
project(ocs2_ipm)

find_package(ament_cmake REQUIRED)
find_package(ocs2_core REQUIRED)
find_package(ocs2_mpc REQUIRED)
find_package(ocs2_oc REQUIRED)
find_package(blasfeo_catkin REQUIRED)
find_package(hpipm_catkin REQUIRED)
find_package(Boost REQUIRED COMPONENTS system filesystem log log_setup)
find_package(Eigen3 3.3 REQUIRED NO_MODULE)

set(AMENT_DEPENDENCIES
  ocs2_core
  ocs2_mpc
  ocs2_oc
  blasfeo_catkin
  hpipm_catkin
)

add_library(${PROJECT_NAME}
  src/IpmHelpers.cpp
  src/IpmInitialization.cpp
  src/IpmPerformanceIndexComputation.cpp
  src/IpmSettings.cpp
  src/IpmSolver.cpp
)

target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(${PROJECT_NAME}
  ${AMENT_DEPENDENCIES}
)
target_link_libraries(${PROJECT_NAME}
  Boost::filesystem
  Boost::system
)
target_compile_options(${PROJECT_NAME} PUBLIC ${OCS2_CXX_FLAGS})

find_package(cmake_clang_tools QUIET)
if(cmake_clang_tools_FOUND)
  add_clang_tooling(
    TARGETS ${PROJECT_NAME}
    SOURCE_DIRS ${CMAKE_CURRENT_SOURCE_DIR}/src ${CMAKE_CURRENT_SOURCE_DIR}/include ${CMAKE_CURRENT_SOURCE_DIR}/test
    CT_HEADER_DIRS ${CMAKE_CURRENT_SOURCE_DIR}/include
    CF_WERROR
  )
endif()

install(
  TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY include/
  DESTINATION include
)

ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME})
ament_export_targets(export_${PROJECT_NAME})
ament_export_dependencies(${AMENT_DEPENDENCIES})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ocs2_qp_solver REQUIRED)
  ament_lint_auto_find_test_dependencies()

  ament_add_gtest(test_${PROJECT_NAME}
    test/Exp0Test.cpp
    test/Exp1Test.cpp
    test/testCircularKinematics.cpp
    test/testSwitchedProblem.cpp
    test/testUnconstrained.cpp
    test/testValuefunction.cpp
  )
  ament_target_dependencies(test_${PROJECT_NAME} ocs2_qp_solver)
  target_link_libraries(test_${PROJECT_NAME} ${PROJECT_NAME})
endif()

ament_package()
