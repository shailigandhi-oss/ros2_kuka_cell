/** \file mesh_loader.hpp
 *  \brief Load mesh files (STL) into shape_msgs::Mesh for collision objects.
 */

#pragma once

#include "cell_scene_cpp/types.hpp"
#include "moveit_msgs/msg/collision_object.hpp"
#include "shape_msgs/msg/mesh.hpp"
#include <optional>
#include <string>

namespace cell_scene_cpp {

/** \brief Load mesh from file (STL ASCII or binary) into shape_msgs::Mesh.
 *  \param path Path to .stl file.
 *  \return Mesh message with vertices and triangles, or std::nullopt on failure.
 */
std::optional<shape_msgs::msg::Mesh> loadMeshFromFile(const std::string& path);

/** \brief Create a MoveIt CollisionObject from a mesh file and pose.
 *  \param frame_id Reference frame id.
 *  \param object_id Collision object id.
 *  \param mesh_path Path to mesh file (e.g. .stl).
 *  \param pose Pose of the mesh in frame_id.
 *  \return CollisionObject or std::nullopt if mesh could not be loaded.
 */
std::optional<moveit_msgs::msg::CollisionObject> makeCollisionObjectFromMesh(
    const std::string& frame_id,
    const std::string& object_id,
    const std::string& mesh_path,
    const PoseRPY& pose);

}  // namespace cell_scene_cpp
