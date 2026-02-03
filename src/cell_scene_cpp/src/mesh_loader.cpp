#include "cell_scene_cpp/mesh_loader.hpp"
#include <fstream>
#include <sstream>
#include <array>
#include <cstring>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include "geometry_msgs/msg/point.hpp"

namespace cell_scene_cpp {

namespace {

struct StlTriangle {
  std::array<float, 3> n;
  std::array<std::array<float, 3>, 3> v;
};

bool readStlBinary(std::ifstream& in, shape_msgs::msg::Mesh& mesh) {
  char header[80];
  if (!in.read(header, 80)) return false;
  uint32_t num_tri = 0;
  if (!in.read(reinterpret_cast<char*>(&num_tri), 4)) return false;
  mesh.triangles.resize(static_cast<size_t>(num_tri));
  std::vector<geometry_msgs::msg::Point> verts;
  verts.reserve(static_cast<size_t>(num_tri) * 3);
  for (uint32_t i = 0; i < num_tri; ++i) {
    StlTriangle t;
    if (!in.read(reinterpret_cast<char*>(&t), 48)) return false;
    char attr[2];
    if (!in.read(attr, 2)) return false;
    size_t base = verts.size();
    for (int j = 0; j < 3; ++j) {
      geometry_msgs::msg::Point p;
      p.x = static_cast<double>(t.v[j][0]);
      p.y = static_cast<double>(t.v[j][1]);
      p.z = static_cast<double>(t.v[j][2]);
      verts.push_back(p);
    }
    shape_msgs::msg::MeshTriangle tri;
    tri.vertex_indices[0] = static_cast<uint32_t>(base);
    tri.vertex_indices[1] = static_cast<uint32_t>(base + 1);
    tri.vertex_indices[2] = static_cast<uint32_t>(base + 2);
    mesh.triangles[i] = tri;
  }
  mesh.vertices = verts;
  return true;
}

bool readStlAscii(std::ifstream& in, shape_msgs::msg::Mesh& mesh) {
  std::string line;
  std::vector<geometry_msgs::msg::Point> verts;
  while (std::getline(in, line)) {
    std::istringstream iss(line);
    std::string tok;
    if (!(iss >> tok)) continue;
    if (tok == "vertex") {
      double x, y, z;
      if (!(iss >> x >> y >> z)) return false;
      geometry_msgs::msg::Point p;
      p.x = x; p.y = y; p.z = z;
      verts.push_back(p);
    } else if (tok == "endfacet") {
      if (verts.size() < 3) return false;
      size_t base = verts.size() - 3;
      shape_msgs::msg::MeshTriangle tri;
      tri.vertex_indices[0] = static_cast<uint32_t>(base);
      tri.vertex_indices[1] = static_cast<uint32_t>(base + 1);
      tri.vertex_indices[2] = static_cast<uint32_t>(base + 2);
      mesh.triangles.push_back(tri);
    }
  }
  mesh.vertices = verts;
  return !verts.empty();
}

}  // namespace

std::optional<shape_msgs::msg::Mesh> loadMeshFromFile(const std::string& path) {
  std::ifstream in(path, std::ios::binary);
  if (!in) return std::nullopt;
  shape_msgs::msg::Mesh mesh;
  char header[6] = {};
  in.read(header, 5);
  in.seekg(0);
  bool ascii = (std::strstr(header, "solid") != nullptr);
  bool ok = ascii ? readStlAscii(in, mesh) : readStlBinary(in, mesh);
  if (!ok) return std::nullopt;
  if (mesh.vertices.empty() && !mesh.triangles.empty()) return std::nullopt;
  return mesh;
}

std::optional<moveit_msgs::msg::CollisionObject> makeCollisionObjectFromMesh(
    const std::string& frame_id,
    const std::string& object_id,
    const std::string& mesh_path,
    const PoseRPY& pose) {
  auto mesh_opt = loadMeshFromFile(mesh_path);
  if (!mesh_opt) return std::nullopt;
  moveit_msgs::msg::CollisionObject obj;
  obj.id = object_id;
  obj.header.frame_id = frame_id;
  obj.operation = moveit_msgs::msg::CollisionObject::ADD;
  obj.meshes.push_back(*mesh_opt);
  geometry_msgs::msg::Pose p;
  p.position.x = pose.x; p.position.y = pose.y; p.position.z = pose.z;
  tf2::Quaternion q;
  q.setRPY(pose.roll, pose.pitch, pose.yaw);
  p.orientation = tf2::toMsg(q);
  obj.mesh_poses.push_back(p);
  return obj;
}

}  // namespace cell_scene_cpp
