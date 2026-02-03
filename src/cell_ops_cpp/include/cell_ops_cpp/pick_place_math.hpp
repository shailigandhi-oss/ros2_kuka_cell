/**
 * @file pick_place_math.hpp
 * @brief Pick/place pose computation for box objects and surfaces.
 */

#pragma once

#include <optional>
#include <string>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <moveit_msgs/msg/collision_object.hpp>

#include "cell_ops_cpp/types.hpp"

namespace cell_ops_cpp {

/** Sequence of poses for a pick: approach above object, grasp, retreat. */
struct PickPlan {
  geometry_msgs::msg::PoseStamped approach;
  geometry_msgs::msg::PoseStamped grasp;
  geometry_msgs::msg::PoseStamped retreat;
  /** Grasp pose (position + orientation) only; used by keep_grasp_rpy place strategy. */
  geometry_msgs::msg::Pose grasp_pose_only;
};

/** Sequence of poses for a place: approach above surface, place, retreat. */
struct PlacePlan {
  geometry_msgs::msg::PoseStamped approach;
  geometry_msgs::msg::PoseStamped place;
  geometry_msgs::msg::PoseStamped retreat;
};

/** Axis-aligned box dimensions and center pose (from collision object + pose). */
struct BoxInfo {
  double sx{0}, sy{0}, sz{0};
  geometry_msgs::msg::Pose center;
};

/**
 * @brief Extract box size and center from a BOX primitive collision object.
 * @param obj Collision object (must have one BOX primitive).
 * @param pose Pose of the object in the planning frame.
 * @return BoxInfo if the object is a valid box, std::nullopt otherwise.
 */
std::optional<BoxInfo> getBoxInfo(const moveit_msgs::msg::CollisionObject& obj, const geometry_msgs::msg::Pose& pose);

/**
 * @brief Compute top-down pick poses (approach, grasp, retreat) from object and config.
 * @param world_frame Frame id for stamped poses.
 * @param obj Object box (center + size).
 * @param cfg Grasp parameters (clearance, offsets, yaw).
 * @return PickPlan with approach above grasp, grasp above object top, retreat above grasp.
 */
PickPlan computePickTopDown(const std::string& world_frame,
                            const BoxInfo& obj,
                            const Config& cfg);

/**
 * @brief Compute place poses on a support surface (approach, place, retreat).
 * @param world_frame Frame id for stamped poses.
 * @param obj Object box (for height when placing on surface).
 * @param surface Surface box (top Z used for place height).
 * @param cfg Place parameters (XY, clearance, strategy, RPY).
 * @param grasp_pose Grasp pose; used when strategy is kKeepGraspRPY.
 * @return PlacePlan with Z derived from surface top + object half-height + clearance.
 */
PlacePlan computePlaceOnSurface(const std::string& world_frame,
                                const BoxInfo& obj,
                                const BoxInfo& surface,
                                const Config& cfg,
                                const geometry_msgs::msg::Pose& grasp_pose);

}  // namespace cell_ops_cpp
