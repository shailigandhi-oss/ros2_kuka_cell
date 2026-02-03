#include <gtest/gtest.h>
#include "cell_scene_cpp/yaml_loader.hpp"
#include "cell_scene_cpp/collision_object_factory.hpp"
#include <fstream>
#include <string>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include "shape_msgs/msg/solid_primitive.hpp"

using namespace cell_scene_cpp;

static std::string write_temp_yaml(const std::string &content) {
  const std::string path = "/tmp/cell_scene_test_scene.yaml";
  std::ofstream ofs(path);
  ofs << content;
  ofs.close();
  return path;
}

TEST(YamlLoaderTest, LoadSceneSuccess) {
  std::string yaml = R"(
frame_id: myframe
collision_objects:
  - id: table_top
    type: box
    size: [1.2, 0.8, 0.05]
    pose:
      xyz: [0.8, 0.0, 0.725]
      rpy: [0.0, 0.0, 0.0]
)";
  auto path = write_temp_yaml(yaml);
  SceneConfig cfg = loadSceneYaml(path);
  EXPECT_EQ(cfg.frame_id, "myframe");
  ASSERT_EQ(cfg.collision_objects.size(), 1u);
  const auto &o = cfg.collision_objects[0];
  EXPECT_EQ(o.id, "table_top");
  EXPECT_NEAR(o.size[0], 1.2, 1e-9);
  EXPECT_NEAR(o.pose.x, 0.8, 1e-9);
}

TEST(YamlLoaderTest, MissingPoseThrows) {
  std::string yaml = R"(
collision_objects:
  - id: bad
    type: box
    size: [1,1,1]
)";
  auto path = write_temp_yaml(yaml);
  EXPECT_THROW(loadSceneYaml(path), std::runtime_error);
}

TEST(CollisionFactoryTest, MakeCollisionObjectMatchesSpec) {
  ObjectSpec s;
  s.id = "foo";
  s.size = {0.1, 0.2, 0.3};
  s.pose.x = 0.5; s.pose.y = -0.1; s.pose.z = 0.2;
  s.pose.roll = 0.1; s.pose.pitch = -0.2; s.pose.yaw = 0.3;

  auto obj = makeCollisionObject("world", s);
  EXPECT_EQ(obj.id, s.id);
  ASSERT_EQ(obj.primitives.size(), 1u);
  EXPECT_NEAR(obj.primitives[0].dimensions[shape_msgs::msg::SolidPrimitive::BOX_X], s.size[0], 1e-9);
  EXPECT_NEAR(obj.primitive_poses[0].position.x, s.pose.x, 1e-9);

  tf2::Quaternion q;
  q.setRPY(s.pose.roll, s.pose.pitch, s.pose.yaw);
  auto msg_q = tf2::toMsg(q);
  EXPECT_NEAR(obj.primitive_poses[0].orientation.x, msg_q.x, 1e-9);
  EXPECT_NEAR(obj.primitive_poses[0].orientation.y, msg_q.y, 1e-9);
  EXPECT_NEAR(obj.primitive_poses[0].orientation.z, msg_q.z, 1e-9);
  EXPECT_NEAR(obj.primitive_poses[0].orientation.w, msg_q.w, 1e-9);
}
