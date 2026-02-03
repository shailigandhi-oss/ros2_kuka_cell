#include "cell_scene_cpp/collision_object_factory.hpp"
#include "cell_scene_cpp/urdf_collision_loader.hpp"
#include "cell_scene_cpp/mesh_loader.hpp"
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include "shape_msgs/msg/solid_primitive.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include <stdexcept>

namespace cell_scene_cpp {

namespace {

geometry_msgs::msg::Pose poseFromSpec(const ObjectSpec& spec) {
  geometry_msgs::msg::Pose pose;
  pose.position.x = spec.pose.x;
  pose.position.y = spec.pose.y;
  pose.position.z = spec.pose.z;
  tf2::Quaternion q;
  q.setRPY(spec.pose.roll, spec.pose.pitch, spec.pose.yaw);
  pose.orientation = tf2::toMsg(q);
  return pose;
}

moveit_msgs::msg::CollisionObject makePrimitiveObject(const std::string& frame_id,
                                                      const ObjectSpec& spec) {
  moveit_msgs::msg::CollisionObject obj;
  obj.id = spec.id;
  obj.header.frame_id = frame_id;
  obj.operation = moveit_msgs::msg::CollisionObject::ADD;

  shape_msgs::msg::SolidPrimitive prim;
  prim.dimensions.clear();

  switch (spec.type) {
    case ShapeType::BOX:
      prim.type = shape_msgs::msg::SolidPrimitive::BOX;
      prim.dimensions.resize(3);
      prim.dimensions[shape_msgs::msg::SolidPrimitive::BOX_X] = spec.size[0];
      prim.dimensions[shape_msgs::msg::SolidPrimitive::BOX_Y] = spec.size[1];
      prim.dimensions[shape_msgs::msg::SolidPrimitive::BOX_Z] = spec.size[2];
      break;
    case ShapeType::SPHERE:
      prim.type = shape_msgs::msg::SolidPrimitive::SPHERE;
      prim.dimensions.resize(1);
      prim.dimensions[shape_msgs::msg::SolidPrimitive::SPHERE_RADIUS] = spec.size[0];
      break;
    case ShapeType::CYLINDER:
      prim.type = shape_msgs::msg::SolidPrimitive::CYLINDER;
      prim.dimensions.resize(2);
      prim.dimensions[shape_msgs::msg::SolidPrimitive::CYLINDER_HEIGHT] = spec.size[1];
      prim.dimensions[shape_msgs::msg::SolidPrimitive::CYLINDER_RADIUS] = spec.size[0];
      break;
    case ShapeType::CONE:
      prim.type = shape_msgs::msg::SolidPrimitive::CONE;
      prim.dimensions.resize(2);
      prim.dimensions[shape_msgs::msg::SolidPrimitive::CONE_HEIGHT] = spec.size[1];
      prim.dimensions[shape_msgs::msg::SolidPrimitive::CONE_RADIUS] = spec.size[0];
      break;
    default:
      throw std::runtime_error("makeCollisionObject: unsupported primitive type");
  }

  obj.primitives.push_back(prim);
  obj.primitive_poses.push_back(poseFromSpec(spec));
  return obj;
}

}  // namespace

moveit_msgs::msg::CollisionObject makeCollisionObject(const std::string& frame_id,
                                                      const ObjectSpec& spec) {
  switch (spec.type) {
    case ShapeType::BOX:
    case ShapeType::SPHERE:
    case ShapeType::CYLINDER:
    case ShapeType::CONE:
      return makePrimitiveObject(frame_id, spec);

    case ShapeType::MESH: {
      if (spec.mesh_file.empty()) {
        throw std::runtime_error("makeCollisionObject: mesh_file required for MESH type");
      }
      auto obj = makeCollisionObjectFromMesh(frame_id, spec.id, spec.mesh_file, spec.pose);
      if (!obj) {
        throw std::runtime_error("makeCollisionObject: failed to load mesh: " + spec.mesh_file);
      }
      return *obj;
    }

    case ShapeType::URDF: {
      if (spec.urdf_file.empty()) {
        throw std::runtime_error("makeCollisionObject: urdf_file required for URDF type");
      }
      auto objs = makeCollisionObjectsFromUrdf(
          frame_id, spec.urdf_file, spec.pose, spec.id, spec.link_name);
      if (objs.empty()) {
        throw std::runtime_error("makeCollisionObject: no collision geometry from URDF: " + spec.urdf_file);
      }
      if (objs.size() == 1u) {
        return objs.front();
      }
      moveit_msgs::msg::CollisionObject merged;
      merged.id = spec.id;
      merged.header.frame_id = frame_id;
      merged.operation = moveit_msgs::msg::CollisionObject::ADD;
      for (auto& o : objs) {
        for (auto& p : o.primitives) merged.primitives.push_back(std::move(p));
        for (auto& p : o.primitive_poses) merged.primitive_poses.push_back(std::move(p));
        for (auto& m : o.meshes) merged.meshes.push_back(std::move(m));
        for (auto& m : o.mesh_poses) merged.mesh_poses.push_back(std::move(m));
      }
      return merged;
    }
  }

  throw std::runtime_error("makeCollisionObject: unknown shape type");
}

}  // namespace cell_scene_cpp
