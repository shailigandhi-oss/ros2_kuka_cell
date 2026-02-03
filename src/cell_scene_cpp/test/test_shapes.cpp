#include <gtest/gtest.h>
#include "cell_scene_cpp/yaml_loader.hpp"
#include "cell_scene_cpp/collision_object_factory.hpp"
#include <fstream>
#include <string>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include "shape_msgs/msg/solid_primitive.hpp"

using namespace cell_scene_cpp;

static std::string write_temp_yaml(const std::string& content) {
  const std::string path = "/tmp/cell_scene_test_shapes.yaml";
  std::ofstream ofs(path);
  ofs << content;
  ofs.close();
  return path;
}

TEST(ShapeTypesTest, YamlLoadBox) {
  std::string yaml = R"(
frame_id: world
collision_objects:
  - id: box1
    type: box
    size: [1.0, 2.0, 3.0]
    pose:
      xyz: [0, 0, 0]
      rpy: [0, 0, 0]
)";
  auto path = write_temp_yaml(yaml);
  SceneConfig cfg = loadSceneYaml(path);
  ASSERT_EQ(cfg.collision_objects.size(), 1u);
  const auto& o = cfg.collision_objects[0];
  EXPECT_EQ(o.type, ShapeType::BOX);
  EXPECT_NEAR(o.size[0], 1.0, 1e-9);
  EXPECT_NEAR(o.size[1], 2.0, 1e-9);
  EXPECT_NEAR(o.size[2], 3.0, 1e-9);
}

TEST(ShapeTypesTest, YamlLoadSphere) {
  std::string yaml = R"(
frame_id: world
collision_objects:
  - id: sphere1
    type: sphere
    radius: 0.5
    pose:
      xyz: [1, 2, 3]
      rpy: [0, 0, 0]
)";
  auto path = write_temp_yaml(yaml);
  SceneConfig cfg = loadSceneYaml(path);
  ASSERT_EQ(cfg.collision_objects.size(), 1u);
  const auto& o = cfg.collision_objects[0];
  EXPECT_EQ(o.type, ShapeType::SPHERE);
  EXPECT_NEAR(o.size[0], 0.5, 1e-9);
}

TEST(ShapeTypesTest, YamlLoadCylinder) {
  std::string yaml = R"(
frame_id: world
collision_objects:
  - id: cyl1
    type: cylinder
    radius: 0.2
    height: 1.0
    pose:
      xyz: [0, 0, 0]
      rpy: [0, 0, 0]
)";
  auto path = write_temp_yaml(yaml);
  SceneConfig cfg = loadSceneYaml(path);
  ASSERT_EQ(cfg.collision_objects.size(), 1u);
  const auto& o = cfg.collision_objects[0];
  EXPECT_EQ(o.type, ShapeType::CYLINDER);
  EXPECT_NEAR(o.size[0], 0.2, 1e-9);
  EXPECT_NEAR(o.size[1], 1.0, 1e-9);
}

TEST(ShapeTypesTest, YamlLoadCone) {
  std::string yaml = R"(
frame_id: world
collision_objects:
  - id: cone1
    type: cone
    radius: 0.3
    height: 0.8
    pose:
      xyz: [0, 0, 0]
      rpy: [0, 0, 0]
)";
  auto path = write_temp_yaml(yaml);
  SceneConfig cfg = loadSceneYaml(path);
  ASSERT_EQ(cfg.collision_objects.size(), 1u);
  const auto& o = cfg.collision_objects[0];
  EXPECT_EQ(o.type, ShapeType::CONE);
  EXPECT_NEAR(o.size[0], 0.3, 1e-9);
  EXPECT_NEAR(o.size[1], 0.8, 1e-9);
}

TEST(ShapeTypesTest, YamlLoadMesh) {
  std::string yaml = R"(
frame_id: world
collision_objects:
  - id: mesh1
    type: mesh
    mesh_file: /some/path/to/file.stl
    pose:
      xyz: [0, 0, 0]
      rpy: [0, 0, 0]
)";
  auto path = write_temp_yaml(yaml);
  SceneConfig cfg = loadSceneYaml(path);
  ASSERT_EQ(cfg.collision_objects.size(), 1u);
  const auto& o = cfg.collision_objects[0];
  EXPECT_EQ(o.type, ShapeType::MESH);
  EXPECT_EQ(o.mesh_file, "/some/path/to/file.stl");
}

TEST(ShapeTypesTest, YamlLoadUrdf) {
  std::string yaml = R"(
frame_id: world
collision_objects:
  - id: urdf1
    type: urdf
    urdf_file: /path/to/robot.urdf
    link_name: base_link
    pose:
      xyz: [0, 0, 0]
      rpy: [0, 0, 0]
)";
  auto path = write_temp_yaml(yaml);
  SceneConfig cfg = loadSceneYaml(path);
  ASSERT_EQ(cfg.collision_objects.size(), 1u);
  const auto& o = cfg.collision_objects[0];
  EXPECT_EQ(o.type, ShapeType::URDF);
  EXPECT_EQ(o.urdf_file, "/path/to/robot.urdf");
  EXPECT_EQ(o.link_name, "base_link");
}

TEST(ShapeTypesTest, FactorySphere) {
  ObjectSpec s;
  s.id = "sphere_obj";
  s.type = ShapeType::SPHERE;
  s.size[0] = 0.25;
  s.pose.x = 1.0;
  s.pose.y = 2.0;
  s.pose.z = 0.5;
  auto obj = makeCollisionObject("world", s);
  EXPECT_EQ(obj.id, "sphere_obj");
  ASSERT_EQ(obj.primitives.size(), 1u);
  EXPECT_EQ(obj.primitives[0].type, shape_msgs::msg::SolidPrimitive::SPHERE);
  EXPECT_EQ(obj.primitives[0].dimensions.size(), 1u);
  EXPECT_NEAR(obj.primitives[0].dimensions[shape_msgs::msg::SolidPrimitive::SPHERE_RADIUS],
              0.25, 1e-9);
  EXPECT_NEAR(obj.primitive_poses[0].position.x, 1.0, 1e-9);
  EXPECT_NEAR(obj.primitive_poses[0].position.y, 2.0, 1e-9);
  EXPECT_NEAR(obj.primitive_poses[0].position.z, 0.5, 1e-9);
}

TEST(ShapeTypesTest, FactoryCylinder) {
  ObjectSpec s;
  s.id = "cyl_obj";
  s.type = ShapeType::CYLINDER;
  s.size[0] = 0.1;
  s.size[1] = 0.5;
  s.pose.x = 0; s.pose.y = 0; s.pose.z = 0;
  auto obj = makeCollisionObject("world", s);
  EXPECT_EQ(obj.id, "cyl_obj");
  ASSERT_EQ(obj.primitives.size(), 1u);
  EXPECT_EQ(obj.primitives[0].type, shape_msgs::msg::SolidPrimitive::CYLINDER);
  EXPECT_EQ(obj.primitives[0].dimensions.size(), 2u);
  EXPECT_NEAR(obj.primitives[0].dimensions[shape_msgs::msg::SolidPrimitive::CYLINDER_RADIUS],
              0.1, 1e-9);
  EXPECT_NEAR(obj.primitives[0].dimensions[shape_msgs::msg::SolidPrimitive::CYLINDER_HEIGHT],
              0.5, 1e-9);
}

TEST(ShapeTypesTest, FactoryCone) {
  ObjectSpec s;
  s.id = "cone_obj";
  s.type = ShapeType::CONE;
  s.size[0] = 0.2;
  s.size[1] = 0.4;
  s.pose.z = 0.1;
  auto obj = makeCollisionObject("world", s);
  EXPECT_EQ(obj.id, "cone_obj");
  ASSERT_EQ(obj.primitives.size(), 1u);
  EXPECT_EQ(obj.primitives[0].type, shape_msgs::msg::SolidPrimitive::CONE);
  EXPECT_EQ(obj.primitives[0].dimensions.size(), 2u);
  EXPECT_NEAR(obj.primitives[0].dimensions[shape_msgs::msg::SolidPrimitive::CONE_RADIUS],
              0.2, 1e-9);
  EXPECT_NEAR(obj.primitives[0].dimensions[shape_msgs::msg::SolidPrimitive::CONE_HEIGHT],
              0.4, 1e-9);
}

TEST(ShapeTypesTest, YamlSphereSizeFormat) {
  std::string yaml = R"(
frame_id: world
collision_objects:
  - id: s1
    type: sphere
    size: [0.7]
    pose:
      xyz: [0, 0, 0]
      rpy: [0, 0, 0]
)";
  auto path = write_temp_yaml(yaml);
  SceneConfig cfg = loadSceneYaml(path);
  ASSERT_EQ(cfg.collision_objects.size(), 1u);
  EXPECT_NEAR(cfg.collision_objects[0].size[0], 0.7, 1e-9);
}

TEST(ShapeTypesTest, YamlCylinderSizeFormat) {
  std::string yaml = R"(
frame_id: world
collision_objects:
  - id: c1
    type: cylinder
    size: [0.1, 0.2]
    pose:
      xyz: [0, 0, 0]
      rpy: [0, 0, 0]
)";
  auto path = write_temp_yaml(yaml);
  SceneConfig cfg = loadSceneYaml(path);
  ASSERT_EQ(cfg.collision_objects.size(), 1u);
  EXPECT_NEAR(cfg.collision_objects[0].size[0], 0.1, 1e-9);
  EXPECT_NEAR(cfg.collision_objects[0].size[1], 0.2, 1e-9);
}

TEST(ShapeTypesTest, YamlInvalidTypeThrows) {
  std::string yaml = R"(
collision_objects:
  - id: bad
    type: pyramid
    size: [1, 1, 1]
    pose:
      xyz: [0, 0, 0]
      rpy: [0, 0, 0]
)";
  auto path = write_temp_yaml(yaml);
  EXPECT_THROW(loadSceneYaml(path), std::runtime_error);
}

TEST(ShapeTypesTest, YamlMeshMissingMeshFileThrows) {
  std::string yaml = R"(
collision_objects:
  - id: m1
    type: mesh
    pose:
      xyz: [0, 0, 0]
      rpy: [0, 0, 0]
)";
  auto path = write_temp_yaml(yaml);
  EXPECT_THROW(loadSceneYaml(path), std::runtime_error);
}

TEST(ShapeTypesTest, YamlUrdfMissingUrdfFileThrows) {
  std::string yaml = R"(
collision_objects:
  - id: u1
    type: urdf
    pose:
      xyz: [0, 0, 0]
      rpy: [0, 0, 0]
)";
  auto path = write_temp_yaml(yaml);
  EXPECT_THROW(loadSceneYaml(path), std::runtime_error);
}

TEST(ShapeTypesTest, FactoryMeshEmptyPathThrows) {
  ObjectSpec s;
  s.id = "m1";
  s.type = ShapeType::MESH;
  s.mesh_file.clear();
  s.pose = {};
  EXPECT_THROW(makeCollisionObject("world", s), std::runtime_error);
}

TEST(ShapeTypesTest, FactoryUrdfEmptyPathThrows) {
  ObjectSpec s;
  s.id = "u1";
  s.type = ShapeType::URDF;
  s.urdf_file.clear();
  s.pose = {};
  EXPECT_THROW(makeCollisionObject("world", s), std::runtime_error);
}
