/**
 * @file moveit_context.hpp
 * @brief MoveIt planning context (node, move group, planning scene).
 */

#pragma once
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>

namespace cell_ops_cpp {

/**
 * @brief Holds shared MoveIt and ROS state for scenario execution.
 *
 * Scenarios receive a reference to MoveItContext to plan and execute
 * motions and to query/update the planning scene (e.g. attached objects).
 */
struct MoveItContext {
  rclcpp::Node::SharedPtr node;
  std::unique_ptr<moveit::planning_interface::MoveGroupInterface> arm;
  moveit::planning_interface::PlanningSceneInterface psi;

  std::string arm_group;
  std::string ee_link;
  std::string world_frame;
};

/**
 * @brief Build a MoveItContext from node and group/link/frame names.
 * @param node Shared ROS 2 node (used for MoveGroupInterface and logging).
 * @param arm_group MoveIt planning group name (e.g. "arm").
 * @param ee_link End-effector link name for pose targets.
 * @param world_frame Planning frame (e.g. "world").
 * @return Configured MoveItContext with arm interface and planning scene.
 */
inline MoveItContext makeContext(const rclcpp::Node::SharedPtr& node,
                                 const std::string& arm_group,
                                 const std::string& ee_link,
                                 const std::string& world_frame) {
  MoveItContext ctx;
  ctx.node = node;
  ctx.arm_group = arm_group;
  ctx.ee_link = ee_link;
  ctx.world_frame = world_frame;
  ctx.arm = std::make_unique<moveit::planning_interface::MoveGroupInterface>(node, arm_group);
  return ctx;
}

}  // namespace cell_ops_cpp
