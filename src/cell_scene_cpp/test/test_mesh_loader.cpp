#include <gtest/gtest.h>
#include "cell_scene_cpp/mesh_loader.hpp"
#include "moveit_msgs/msg/collision_object.hpp"
#include <fstream>
#include <string>
#include <cmath>
#include <cstring>

using namespace cell_scene_cpp;

static std::string write_temp_stl_ascii(const std::string& content) {
  const std::string path = "/tmp/cell_scene_test_mesh.stl";
  std::ofstream ofs(path);
  ofs << content;
  ofs.close();
  return path;
}

TEST(MeshLoaderTest, LoadAsciiStl) {
  std::string stl = R"(solid test
  facet normal 0 0 1
    outer loop
      vertex 0 0 0
      vertex 1 0 0
      vertex 0 1 0
    endloop
  endfacet
  facet normal 0 0 1
    outer loop
      vertex 1 0 0
      vertex 1 1 0
      vertex 0 1 0
    endloop
  endfacet
endsolid test
)";
  auto path = write_temp_stl_ascii(stl);
  auto mesh_opt = loadMeshFromFile(path);
  ASSERT_TRUE(mesh_opt.has_value());
  const auto& mesh = *mesh_opt;
  EXPECT_EQ(mesh.vertices.size(), 6u);
  EXPECT_EQ(mesh.triangles.size(), 2u);
  EXPECT_NEAR(mesh.vertices[0].x, 0.0, 1e-9);
  EXPECT_NEAR(mesh.vertices[0].y, 0.0, 1e-9);
  EXPECT_NEAR(mesh.vertices[0].z, 0.0, 1e-9);
  EXPECT_NEAR(mesh.vertices[1].x, 1.0, 1e-9);
  EXPECT_NEAR(mesh.vertices[2].y, 1.0, 1e-9);
  EXPECT_EQ(mesh.triangles[0].vertex_indices[0], 0u);
  EXPECT_EQ(mesh.triangles[0].vertex_indices[1], 1u);
  EXPECT_EQ(mesh.triangles[0].vertex_indices[2], 2u);
}

TEST(MeshLoaderTest, LoadNonexistentReturnsNullopt) {
  auto mesh_opt = loadMeshFromFile("/nonexistent/path/mesh.stl");
  EXPECT_FALSE(mesh_opt.has_value());
}

TEST(MeshLoaderTest, MakeCollisionObjectFromMesh) {
  std::string stl = R"(solid t
  facet normal 0 0 1
    outer loop
      vertex 0 0 0
      vertex 1 0 0
      vertex 0 1 0
    endloop
  endfacet
endsolid t
)";
  auto path = write_temp_stl_ascii(stl);
  PoseRPY pose;
  pose.x = 1.0;
  pose.y = 2.0;
  pose.z = 0.5;
  auto obj_opt = makeCollisionObjectFromMesh("world", "mesh_obj", path, pose);
  ASSERT_TRUE(obj_opt.has_value());
  const auto& obj = *obj_opt;
  EXPECT_EQ(obj.id, "mesh_obj");
  EXPECT_EQ(obj.header.frame_id, "world");
  EXPECT_EQ(obj.operation, moveit_msgs::msg::CollisionObject::ADD);
  EXPECT_EQ(obj.meshes.size(), 1u);
  EXPECT_EQ(obj.mesh_poses.size(), 1u);
  EXPECT_NEAR(obj.mesh_poses[0].position.x, 1.0, 1e-9);
  EXPECT_NEAR(obj.mesh_poses[0].position.y, 2.0, 1e-9);
  EXPECT_NEAR(obj.mesh_poses[0].position.z, 0.5, 1e-9);
}

TEST(MeshLoaderTest, MakeCollisionObjectFromMeshInvalidPath) {
  auto obj_opt = makeCollisionObjectFromMesh("world", "m", "/nonexistent.stl", {});
  EXPECT_FALSE(obj_opt.has_value());
}

TEST(MeshLoaderTest, BinaryStlDetection) {
  std::string path = "/tmp/cell_scene_test_binary.stl";
  std::ofstream ofs(path, std::ios::binary);
  char header[80] = {};
  std::strcpy(header, "binary stl");
  ofs.write(header, 80);
  uint32_t num_tri = 0;
  ofs.write(reinterpret_cast<const char*>(&num_tri), 4);
  ofs.close();
  auto mesh_opt = loadMeshFromFile(path);
  ASSERT_TRUE(mesh_opt.has_value()) << "Binary STL with 0 triangles should be detected and return empty mesh";
  EXPECT_TRUE(mesh_opt->vertices.empty());
  EXPECT_TRUE(mesh_opt->triangles.empty());
}
