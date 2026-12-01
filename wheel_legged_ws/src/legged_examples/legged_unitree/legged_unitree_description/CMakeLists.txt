cmake_minimum_required(VERSION 3.8)
project(legged_unitree_description)

find_package(ament_cmake REQUIRED)
find_program(XACRO_EXECUTABLE xacro REQUIRED)

# Generate plain URDF files for consumers such as Pinocchio.
set(GENERATED_URDF_DIR "${CMAKE_CURRENT_BINARY_DIR}/urdf")
set(ROBOT_PROFILES a1 aliengo go1)
set(GENERATED_URDFS)
file(GLOB_RECURSE XACRO_SOURCES CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/urdf/*.xacro")

foreach(ROBOT_PROFILE IN LISTS ROBOT_PROFILES)
  set(GENERATED_URDF "${GENERATED_URDF_DIR}/${ROBOT_PROFILE}.urdf")
  add_custom_command(
    OUTPUT "${GENERATED_URDF}"
    COMMAND "${CMAKE_COMMAND}" -E make_directory "${GENERATED_URDF_DIR}"
    COMMAND "${XACRO_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/urdf/robot.xacro"
            "robot_type:=${ROBOT_PROFILE}" -o "${GENERATED_URDF}"
    DEPENDS ${XACRO_SOURCES}
    COMMENT "Generating ${ROBOT_PROFILE}.urdf"
    VERBATIM
  )
  list(APPEND GENERATED_URDFS "${GENERATED_URDF}")
endforeach()

add_custom_target(generate_legged_urdfs ALL DEPENDS ${GENERATED_URDFS})

install(DIRECTORY meshes DESTINATION share/${PROJECT_NAME})
install(DIRECTORY urdf/ DESTINATION share/${PROJECT_NAME}/urdf FILES_MATCHING PATTERN "*.xacro")
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(FILES ${GENERATED_URDFS} DESTINATION share/${PROJECT_NAME}/urdf)

ament_package()
