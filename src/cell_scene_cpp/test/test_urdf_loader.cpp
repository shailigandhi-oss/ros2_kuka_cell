#include <gtest/gtest.h>
#include "cell_scene_cpp/urdf_collision_loader.hpp"
#include "cell_scene_cpp/collision_object_factory.hpp"
#include <fstream>
#include <string>
#include "shape_msgs/msg/solid_primitive.hpp"

using namespace cell_scene_cpp;

static std::string write_temp_urdf(const std::string& content) {
  const std::string path = "/tmp/cell_scene_test_urdf.urdf";
  std::ofstream ofs(path);
  ofs << content;
  ofs.close();
  return path;
}

TEST(UrdfLoaderTest, LoadBoxFromUrdf) {
  std::string urdf = R"(<?xml version="1.0"?>
<robot name="test">
  <link name="base_link">
    <collision>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry>
        <box size="0.5 0.3 0.2"/>
      </geometry>
    </collision>
  </link>
</robot>
)";
  auto path = write_temp_urdf(urdf);
  PoseRPY pose;
  pose.x = 1.0;
  pose.y = 0.0;
  pose.z = 0.0;
  auto objs = makeCollisionObjectsFromUrdf("world", path, pose, "urdf_box", "");
  ASSERT_EQ(objs.size(), 1u);
  const auto& obj = objs[0];
  EXPECT_EQ(obj.id, "urdf_box");
  EXPECT_EQ(obj.header.frame_id, "world");
  ASSERT_EQ(obj.primitives.size(), 1u);
  EXPECT_EQ(obj.primitives[0].type, shape_msgs::msg::SolidPrimitive::BOX);
  EXPECT_NEAR(obj.primitives[0].dimensions[shape_msgs::msg::SolidPrimitive::BOX_X], 0.5, 1e-9);
  EXPECT_NEAR(obj.primitives[0].dimensions[shape_msgs::msg::SolidPrimitive::BOX_Y], 0.3, 1e-9);
  EXPECT_NEAR(obj.primitives[0].dimensions[shape_msgs::msg::SolidPrimitive::BOX_Z], 0.2, 1e-9);
  EXPECT_NEAR(obj.primitive_poses[0].position.x, 1.0, 1e-9);
}

TEST(UrdfLoaderTest, LoadSphereFromUrdf) {
  std::string urdf = R"(<?xml version="1.0"?>
<robot name="test">
  <link name="link1">
    <collision>
      <geometry>
        <sphere radius="0.15"/>
      </geometry>
    </collision>
  </link>
</robot>
)";
  auto path = write_temp_urdf(urdf);
  auto objs = makeCollisionObjectsFromUrdf("world", path, {}, "s", "");
  ASSERT_EQ(objs.size(), 1u);
  ASSERT_EQ(objs[0].primitives.size(), 1u);
  EXPECT_EQ(objs[0].primitives[0].type, shape_msgs::msg::SolidPrimitive::SPHERE);
  EXPECT_NEAR(objs[0].primitives[0].dimensions[shape_msgs::msg::SolidPrimitive::SPHERE_RADIUS],
              0.15, 1e-9);
}

TEST(UrdfLoaderTest, LoadCylinderFromUrdf) {
  std::string urdf = R"(<?xml version="1.0"?>
<robot name="test">
  <link name="link1">
    <collision>
      <geometry>
        <cylinder radius="0.1" length="0.5"/>
      </geometry>
    </collision>
  </link>
</robot>
)";
  auto path = write_temp_urdf(urdf);
  auto objs = makeCollisionObjectsFromUrdf("world", path, {}, "c", "");
  ASSERT_EQ(objs.size(), 1u);
  ASSERT_EQ(objs[0].primitives.size(), 1u);
  EXPECT_EQ(objs[0].primitives[0].type, shape_msgs::msg::SolidPrimitive::CYLINDER);
  EXPECT_NEAR(objs[0].primitives[0].dimensions[shape_msgs::msg::SolidPrimitive::CYLINDER_RADIUS],
              0.1, 1e-9);
  EXPECT_NEAR(objs[0].primitives[0].dimensions[shape_msgs::msg::SolidPrimitive::CYLINDER_HEIGHT],
              0.5, 1e-9);
}

TEST(UrdfLoaderTest, LoadByLinkName) {
  std::string urdf = R"(<?xml version="1.0"?>
<robot name="test">
  <link name="base_link"/>
  <link name="collision_link">
    <collision>
      <geometry>
        <box size="0.1 0.1 0.1"/>
      </geometry>
    </collision>
  </link>
  <joint name="j1" type="fixed">
    <parent link="base_link"/>
    <child link="collision_link"/>
    <origin xyz="0 0 0" rpy="0 0 0"/>
  </joint>
</robot>
)";
  auto path = write_temp_urdf(urdf);
  auto objs = makeCollisionObjectsFromUrdf("world", path, {}, "o", "collision_link");
  ASSERT_EQ(objs.size(), 1u);
  EXPECT_EQ(objs[0].primitives.size(), 1u);
  EXPECT_EQ(objs[0].primitives[0].type, shape_msgs::msg::SolidPrimitive::BOX);
}

TEST(UrdfLoaderTest, NonexistentLinkThrows) {
  std::string urdf = R"(<?xml version="1.0"?>
<robot name="test">
  <link name="base_link"/>
</robot>
)";
  auto path = write_temp_urdf(urdf);
  EXPECT_THROW(
      makeCollisionObjectsFromUrdf("world", path, {}, "o", "nonexistent_link"),
      std::runtime_error);
}

TEST(UrdfLoaderTest, NonexistentFileThrows) {
  EXPECT_THROW(
      makeCollisionObjectsFromUrdf("world", "/nonexistent.urdf", {}, "o", ""),
      std::runtime_error);
}

TEST(UrdfLoaderTest, FactoryMakeCollisionObjectFromUrdfSpec) {
  std::string urdf = R"(<?xml version="1.0"?>
<robot name="test">
  <link name="base_link">
    <collision>
      <geometry>
        <box size="0.2 0.2 0.2"/>
      </geometry>
    </collision>
  </link>
</robot>
)";
  auto path = write_temp_urdf(urdf);
  ObjectSpec spec;
  spec.id = "urdf_obj";
  spec.type = ShapeType::URDF;
  spec.urdf_file = path;
  spec.pose = {};
  auto obj = makeCollisionObject("world", spec);
  EXPECT_EQ(obj.id, "urdf_obj");
  ASSERT_EQ(obj.primitives.size(), 1u);
  EXPECT_EQ(obj.primitives[0].type, shape_msgs::msg::SolidPrimitive::BOX);
}
