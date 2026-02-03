/** \file collision_object_factory.hpp
 *  \brief Build MoveIt CollisionObjects from ObjectSpec (primitives, mesh, URDF).
 */

#pragma once

#include <string>
#include "cell_scene_cpp/types.hpp"
#include "moveit_msgs/msg/collision_object.hpp"

namespace cell_scene_cpp {

/** \brief Create a MoveIt CollisionObject from an ObjectSpec.
 *
 *  Supports all ShapeType values: BOX, SPHERE, CYLINDER, CONE, MESH, URDF.
 *  For MESH, \p spec.mesh_file must be set; for URDF, \p spec.urdf_file must be set.
 *
 *  \param frame_id Reference frame for the collision object.
 *  \param spec Object specification (type, dimensions/path, pose).
 *  \return CollisionObject ready for PlanningSceneInterface::applyCollisionObjects.
 *  \throws std::runtime_error if type is unsupported or required path is missing/invalid.
 */
moveit_msgs::msg::CollisionObject makeCollisionObject(const std::string& frame_id,
                                                      const ObjectSpec& spec);
}
