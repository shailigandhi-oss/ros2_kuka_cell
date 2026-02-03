/**
 * @file types.hpp
 * @brief Core data types and configuration structures for cell_ops_cpp.
 */

#pragma once
#include <string>
#include <vector>
#include <array>

namespace cell_ops_cpp {

/** Grasp strategy for pick operations. */
enum class GraspStrategy {
  /** EE approaches along world -Z with fixed yaw from config. */
  kTopDown = 0,
  /** Top-down with yaw aligned to the object's orientation. */
  kTopDownAlignObj
};

/** Place strategy for placing objects on a surface. */
enum class PlaceStrategy {
  /** Z from surface top + object half-height + clearance; XY and RPY from config. */
  kOnSurfaceXY = 0,
  /** Same as on_surface_xy but yaw aligned to surface yaw. */
  kOnSurfaceXYAlign,
  /** Keep grasp orientation; only XY and Z are updated for placement. */
  kKeepGraspRPY
};

/** Grasp parameters for a pick (approach, grasp pose, retreat). */
struct GraspSpec {
  GraspStrategy strategy{GraspStrategy::kTopDown};
  /** Height (m) above grasp pose for approach/retreat. */
  double approach_offset{0.20};
  double retreat_offset{0.20};
  /** Clearance (m) above object top for grasp pose. */
  double grasp_clearance{0.01};
  /** Extra EE offset (m) along world Z (e.g. if ee_link is not at fingertips). */
  double tcp_z_offset{0.0};
  /** Yaw (rad) for top-down grasp; ignored if strategy aligns to object. */
  double yaw{0.0};
};

/** Place parameters (surface, XY target, approach/retreat, orientation). */
struct PlaceSpec {
  PlaceStrategy strategy{PlaceStrategy::kOnSurfaceXY};
  /** Collision object ID of the support surface. */
  std::string surface_id{""};
  /** Target placement X, Y in world frame. */
  double x{0.0};
  double y{0.0};
  double approach_offset{0.20};
  double retreat_offset{0.20};
  /** Clearance (m) above surface for place pose. */
  double place_clearance{0.002};
  /** Fixed orientation (rad) when strategy uses fixed RPY. */
  double roll{3.14159}, pitch{0.0}, yaw{0.0};
};

/** Position and orientation in roll-pitch-yaw (radians). */
struct PoseRPY {
  double x{0}, y{0}, z{0};
  double roll{0}, pitch{0}, yaw{0};
};

/** Gripper action client configuration. */
struct GripperConfig {
  std::string action_name;   /**< FollowJointTrajectory action name. */
  std::string driver_joint;  /**< Joint name driven by the gripper controller. */
  double open{0.0};          /**< Joint value for open gripper. */
  double close{0.79};        /**< Joint value for closed gripper. */
  double seconds{1.0};       /**< Duration for open/close motion. */
};

/** Full task configuration (arm, PTP, pick/place, gripper). */
struct Config {
  std::string arm_group{"arm"};
  std::string ee_link{"lbr_link_ee"};
  std::string world_frame{"world"};

  /** Home joint positions (7-DOF arm). */
  std::vector<double> home;

  /** Goal pose for PTP (point-to-point) task. */
  PoseRPY ptp_goal;

  std::string pick_object_id{""};
  GraspSpec grasp;
  PlaceSpec place;

  GripperConfig gripper;
};

}  // namespace cell_ops_cpp
