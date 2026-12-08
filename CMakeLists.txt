cmake_minimum_required(VERSION 3.16)
project(piper_control)
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(control_msgs REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)

get_filename_component(PIPER_SOURCE_ROOT "${CMAKE_CURRENT_SOURCE_DIR}" ABSOLUTE)
ament_python_install_package(piper_control PACKAGE_DIR "${PIPER_SOURCE_ROOT}/piper_control")
file(RELATIVE_PATH PIPER_SOURCE_RELATIVE "${CMAKE_INSTALL_PREFIX}" "${PIPER_SOURCE_ROOT}")
file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/source_path.txt" "${PIPER_SOURCE_RELATIVE}\n")
get_filename_component(PIPER_CONTROL_MSGS_PREFIX "${control_msgs_DIR}/../../.." ABSOLUTE)
file(RELATIVE_PATH PIPER_CONTROL_MSGS_RELATIVE "${CMAKE_INSTALL_PREFIX}" "${PIPER_CONTROL_MSGS_PREFIX}")
file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/control_msgs_path.txt" "${PIPER_CONTROL_MSGS_RELATIVE}\n")
install(FILES "${CMAKE_CURRENT_BINARY_DIR}/source_path.txt" DESTINATION share/${PROJECT_NAME})
install(FILES "${CMAKE_CURRENT_BINARY_DIR}/control_msgs_path.txt" DESTINATION share/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(DIRECTORY "${PIPER_SOURCE_ROOT}/config/"
  DESTINATION share/${PROJECT_NAME}/config
  PATTERN "local" EXCLUDE
  PATTERN "*.lock" EXCLUDE
  PATTERN "*.tmp" EXCLUDE)
ament_environment_hooks(environment/control_msgs.sh)
ament_package()
