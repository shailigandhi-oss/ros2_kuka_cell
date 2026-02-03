cmake_minimum_required(VERSION 3.8)
project(cell_scene_cpp)

set(CMAKE_CXX_STANDARD 17)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(shape_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(urdfdom REQUIRED)

find_package(yaml-cpp REQUIRED)
find_package(ament_cmake_gtest REQUIRED)

include_directories(include)

add_library(cell_scene_core
  src/yaml_loader.cpp
  src/collision_object_factory.cpp
  src/mesh_loader.cpp
  src/urdf_collision_loader.cpp
)
ament_target_dependencies(cell_scene_core
  rclcpp moveit_msgs geometry_msgs shape_msgs tf2 tf2_geometry_msgs
)
target_link_libraries(cell_scene_core yaml-cpp urdfdom::urdfdom_model)

add_executable(scene_loader_node src/scene_loader_node.cpp)
target_link_libraries(scene_loader_node cell_scene_core)
ament_target_dependencies(scene_loader_node rclcpp moveit_ros_planning_interface)

install(TARGETS cell_scene_core scene_loader_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

ament_add_gtest(test_cell_scene
  test/test_yaml_and_factory.cpp
  test/test_shapes.cpp
  test/test_mesh_loader.cpp
  test/test_urdf_loader.cpp
)
if(TARGET test_cell_scene)
  target_link_libraries(test_cell_scene cell_scene_core)
  ament_target_dependencies(test_cell_scene
    moveit_msgs geometry_msgs shape_msgs tf2 tf2_geometry_msgs
  )
endif()

ament_package()
