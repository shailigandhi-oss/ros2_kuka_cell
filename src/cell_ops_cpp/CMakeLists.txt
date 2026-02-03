cmake_minimum_required(VERSION 3.8)
project(cell_ops_cpp)

# -----------------------------
# Compiler / build settings
# -----------------------------
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# -----------------------------
# Dependencies
# -----------------------------
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(control_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)

# yaml-cpp (system package)
find_package(yaml-cpp REQUIRED)

# -----------------------------
# Library: cell_ops_core
# -----------------------------
include_directories(include)

add_library(cell_ops_core
  src/config_loader.cpp
  src/gripper_client.cpp
  src/scenario_ptp.cpp
  src/scenario_pick_place.cpp
  src/pick_place_math.cpp
)

ament_target_dependencies(cell_ops_core
  rclcpp
  rclcpp_action
  moveit_ros_planning_interface
  moveit_msgs
  geometry_msgs
  tf2
  tf2_geometry_msgs
  control_msgs
  trajectory_msgs
)

target_link_libraries(cell_ops_core
  yaml-cpp
)

# -----------------------------
# Executable: cell_ops_node
# -----------------------------
add_executable(cell_ops_node
  src/cell_ops_node.cpp
)

target_link_libraries(cell_ops_node
  cell_ops_core
)

ament_target_dependencies(cell_ops_node
  rclcpp
)

# -----------------------------
# Install
# -----------------------------
install(TARGETS
  cell_ops_core
  cell_ops_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include/
)

install(DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config
)

# -----------------------------
# Doxygen (optional)
# -----------------------------
find_package(Doxygen QUIET)
if(DOXYGEN_FOUND)
  set(DOXYGEN_IN ${CMAKE_CURRENT_SOURCE_DIR}/Doxyfile.in)
  set(DOXYGEN_OUT ${CMAKE_CURRENT_BINARY_DIR}/Doxyfile)
  configure_file(${DOXYGEN_IN} ${DOXYGEN_OUT} @ONLY)
  doxygen_add_docs(doc
    ${CMAKE_CURRENT_SOURCE_DIR}/doc/mainpage.dox
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    CONFIG_FILE ${DOXYGEN_OUT}
    COMMENT "Generating API documentation with Doxygen")
endif()

# -----------------------------
# Testing (optional)
# -----------------------------
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  # Example (add when you have tests):
  # ament_add_gtest(test_config_loader test/test_config_loader.cpp)
  # target_link_libraries(test_config_loader cell_ops_core)
  # ament_target_dependencies(test_config_loader rclcpp)

  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
