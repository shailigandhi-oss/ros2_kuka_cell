#include "cell_scene_cpp/urdf_collision_loader.hpp"
#include "cell_scene_cpp/mesh_loader.hpp"
#include <urdf_parser/urdf_parser.h>
#include <urdf_model/model.h>
#include <urdf_model/link.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include "shape_msgs/msg/solid_primitive.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include <algorithm>
#include <filesystem>
#include <fstream>
#include <stdexcept>

namespace cell_scene_cpp {

namespace {

std::string resolveMeshPath(const std::string& urdf_path, const std::string& mesh_filename) {
  if (mesh_filename.empty()) return "";
  if (mesh_filename.size() >= 9 && mesh_filename.substr(0, 9) == "package://") {
    return mesh_filename;
  }
  if (mesh_filename[0] == '/') return mesh_filename;
  std::filesystem::path urdf(urdf_path);
  std::filesystem::path base = urdf.parent_path();
  std::filesystem::path combined = base / mesh_filename;
  return combined.lexically_normal().string();
}

geometry_msgs::msg::Pose poseFromUrdfOrigin(const urdf::Pose& o, double bx, double by, double bz,
                                            double br, double bp, double byaw) {
  tf2::Quaternion q_origin(o.rotation.x, o.rotation.y, o.rotation.z, o.rotation.w);
  tf2::Quaternion q_base;
  q_base.setRPY(br, bp, byaw);
  tf2::Vector3 orig(o.position.x, o.position.y, o.position.z);
  tf2::Vector3 base_pos(bx, by, bz);
  tf2::Vector3 rotated_orig = tf2::quatRotate(q_base, orig);
  tf2::Vector3 world_pos = base_pos + rotated_orig;
  tf2::Quaternion q = q_base * q_origin;
  geometry_msgs::msg::Pose p;
  p.position.x = world_pos.x();
  p.position.y = world_pos.y();
  p.position.z = world_pos.z();
  p.orientation = tf2::toMsg(q);
  return p;
}

void addPrimitiveToObject(moveit_msgs::msg::CollisionObject& obj,
                          const shape_msgs::msg::SolidPrimitive& prim,
                          const geometry_msgs::msg::Pose& pose) {
  obj.primitives.push_back(prim);
  obj.primitive_poses.push_back(pose);
}

void addBox(moveit_msgs::msg::CollisionObject& obj, const urdf::Box& box,
            const geometry_msgs::msg::Pose& pose) {
  shape_msgs::msg::SolidPrimitive prim;
  prim.type = shape_msgs::msg::SolidPrimitive::BOX;
  prim.dimensions.resize(3);
  prim.dimensions[shape_msgs::msg::SolidPrimitive::BOX_X] = box.dim.x;
  prim.dimensions[shape_msgs::msg::SolidPrimitive::BOX_Y] = box.dim.y;
  prim.dimensions[shape_msgs::msg::SolidPrimitive::BOX_Z] = box.dim.z;
  addPrimitiveToObject(obj, prim, pose);
}

void addCylinder(moveit_msgs::msg::CollisionObject& obj, const urdf::Cylinder& cyl,
                 const geometry_msgs::msg::Pose& pose) {
  shape_msgs::msg::SolidPrimitive prim;
  prim.type = shape_msgs::msg::SolidPrimitive::CYLINDER;
  prim.dimensions.resize(2);
  prim.dimensions[shape_msgs::msg::SolidPrimitive::CYLINDER_HEIGHT] = cyl.length;
  prim.dimensions[shape_msgs::msg::SolidPrimitive::CYLINDER_RADIUS] = cyl.radius;
  addPrimitiveToObject(obj, prim, pose);
}

void addSphere(moveit_msgs::msg::CollisionObject& obj, const urdf::Sphere& sph,
               const geometry_msgs::msg::Pose& pose) {
  shape_msgs::msg::SolidPrimitive prim;
  prim.type = shape_msgs::msg::SolidPrimitive::SPHERE;
  prim.dimensions.resize(1);
  prim.dimensions[shape_msgs::msg::SolidPrimitive::SPHERE_RADIUS] = sph.radius;
  addPrimitiveToObject(obj, prim, pose);
}

bool addCollisionToObject(moveit_msgs::msg::CollisionObject& obj,
                          urdf::CollisionSharedPtr coll,
                          const PoseRPY& base_pose,
                          const std::string& urdf_path) {
  if (!coll || !coll->geometry) return false;
  geometry_msgs::msg::Pose pose = poseFromUrdfOrigin(
      coll->origin, base_pose.x, base_pose.y, base_pose.z,
      base_pose.roll, base_pose.pitch, base_pose.yaw);
  urdf::GeometrySharedPtr geom = coll->geometry;
  switch (geom->type) {
    case urdf::Geometry::BOX: {
      auto box = std::dynamic_pointer_cast<urdf::Box>(geom);
      if (box) addBox(obj, *box, pose);
      return true;
    }
    case urdf::Geometry::CYLINDER: {
      auto cyl = std::dynamic_pointer_cast<urdf::Cylinder>(geom);
      if (cyl) addCylinder(obj, *cyl, pose);
      return true;
    }
    case urdf::Geometry::SPHERE: {
      auto sph = std::dynamic_pointer_cast<urdf::Sphere>(geom);
      if (sph) addSphere(obj, *sph, pose);
      return true;
    }
    case urdf::Geometry::MESH: {
      auto mesh_urdf = std::dynamic_pointer_cast<urdf::Mesh>(geom);
      if (!mesh_urdf || mesh_urdf->filename.empty()) return false;
      std::string path = resolveMeshPath(urdf_path, mesh_urdf->filename);
      if (path.empty()) return false;
      auto mesh_opt = loadMeshFromFile(path);
      if (!mesh_opt) return false;
      obj.meshes.push_back(*mesh_opt);
      obj.mesh_poses.push_back(pose);
      return true;
    }
    default:
      return false;
  }
}

}  // namespace

std::vector<moveit_msgs::msg::CollisionObject> makeCollisionObjectsFromUrdf(
    const std::string& frame_id,
    const std::string& urdf_path,
    const PoseRPY& base_pose,
    const std::string& object_id_prefix,
    const std::string& link_name) {
  std::ifstream ifs(urdf_path);
  if (!ifs) {
    throw std::runtime_error("makeCollisionObjectsFromUrdf: cannot open URDF: " + urdf_path);
  }
  std::string xml((std::istreambuf_iterator<char>(ifs)), std::istreambuf_iterator<char>());
  ifs.close();
  urdf::ModelInterfaceSharedPtr model = urdf::parseURDF(xml);
  if (!model) {
    throw std::runtime_error("makeCollisionObjectsFromUrdf: failed to parse URDF: " + urdf_path);
  }

  std::vector<urdf::LinkConstSharedPtr> links_to_process;
  if (!link_name.empty()) {
    urdf::LinkConstSharedPtr link = model->getLink(link_name);
    if (!link) {
      throw std::runtime_error("makeCollisionObjectsFromUrdf: link not found: " + link_name);
    }
    links_to_process.push_back(link);
  } else {
    std::vector<urdf::LinkSharedPtr> all_links;
    model->getLinks(all_links);
    for (urdf::LinkSharedPtr link : all_links) {
      if (!link->collision_array.empty() || link->collision) {
        links_to_process.push_back(link);
      }
    }
  }

  std::vector<moveit_msgs::msg::CollisionObject> result;
  for (const auto& link : links_to_process) {
    moveit_msgs::msg::CollisionObject obj;
    obj.id = object_id_prefix.empty() ? link->name : object_id_prefix;
    if (links_to_process.size() > 1u) {
      obj.id = object_id_prefix + "_" + link->name;
    }
    obj.header.frame_id = frame_id;
    obj.operation = moveit_msgs::msg::CollisionObject::ADD;

    bool added = false;
    if (!link->collision_array.empty()) {
      for (const auto& coll : link->collision_array) {
        added = addCollisionToObject(obj, coll, base_pose, urdf_path) || added;
      }
    } else if (link->collision) {
      added = addCollisionToObject(obj, link->collision, base_pose, urdf_path) || added;
    }
    if (added) {
      result.push_back(std::move(obj));
    }
  }
  return result;
}

}  // namespace cell_scene_cpp
