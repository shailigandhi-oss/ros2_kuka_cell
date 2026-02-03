/** \file types.hpp
 *  \brief Core data types for scene and collision object specification.
 *
 *  Requires C++17.
 */

#pragma once

#include <array>
#include <string>
#include <vector>

namespace cell_scene_cpp {

/** \brief Pose specified as position (x,y,z) and RPY orientation (roll, pitch, yaw). */
struct PoseRPY {
  double x{0}, y{0}, z{0};
  double roll{0}, pitch{0}, yaw{0};
};

/** \brief Supported collision shape types. */
enum class ShapeType {
  BOX,     /**< Box: size[0]=x, size[1]=y, size[2]=z */
  SPHERE,  /**< Sphere: size[0]=radius */
  CYLINDER,/**< Cylinder: size[0]=radius, size[1]=height (Z axis) */
  CONE,    /**< Cone: size[0]=radius, size[1]=height (Z axis) */
  MESH,    /**< Mesh from file (e.g. STL): mesh_file path */
  URDF     /**< Geometry from URDF link: urdf_file path, optional link_name */
};

/** \brief Specification for a single collision or scene object.
 *
 *  For BOX: size[0..2] = x, y, z extents.
 *  For SPHERE: size[0] = radius.
 *  For CYLINDER/CONE: size[0] = radius, size[1] = height.
 *  For MESH: mesh_file must be set (path to mesh file, e.g. .stl).
 *  For URDF: urdf_file must be set; link_name optionally restricts to one link.
 */
struct ObjectSpec {
  std::string id;
  ShapeType type{ShapeType::BOX};
  std::array<double, 3> size{0, 0, 0};
  PoseRPY pose;
  /** Path to mesh file for ShapeType::MESH (e.g. .stl). */
  std::string mesh_file;
  /** Path to URDF file for ShapeType::URDF. */
  std::string urdf_file;
  /** Optional link name when type is URDF; if empty, first link with collision is used. */
  std::string link_name;
};

/** \brief Full scene configuration (frame and lists of objects). */
struct SceneConfig {
  std::string frame_id{"world"};
  std::vector<ObjectSpec> collision_objects;
  std::vector<ObjectSpec> objects;
};

}  // namespace cell_scene_cpp
