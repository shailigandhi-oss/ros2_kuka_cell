/** \file urdf_collision_loader.hpp
 *  \brief Load collision geometry from URDF into MoveIt CollisionObjects.
 */

#pragma once

#include "cell_scene_cpp/types.hpp"
#include "moveit_msgs/msg/collision_object.hpp"
#include <string>
#include <vector>

namespace cell_scene_cpp {

/** \brief Create MoveIt CollisionObject(s) from a URDF file.
 *
 *  Extracts collision geometry (primitives and meshes) from the URDF.
 *  If \p link_name is non-empty, only that link's collision is used;
 *  otherwise the first link with collision geometry is used, or all links
 *  are merged into a single object with id \p object_id_prefix.
 *
 *  \param frame_id Reference frame for the collision objects.
 *  \param urdf_path Path to the URDF file.
 *  \param base_pose Pose to apply to the loaded geometry.
 *  \param object_id_prefix Id for the resulting collision object(s).
 *  \param link_name Optional link name; if empty, first link with collision is used.
 *  \return Vector of collision objects (one per link if multiple, or one merged).
 */
std::vector<moveit_msgs::msg::CollisionObject> makeCollisionObjectsFromUrdf(
    const std::string& frame_id,
    const std::string& urdf_path,
    const PoseRPY& base_pose,
    const std::string& object_id_prefix,
    const std::string& link_name = "");

}  // namespace cell_scene_cpp
