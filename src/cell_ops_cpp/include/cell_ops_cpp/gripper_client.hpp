/**
 * @file gripper_client.hpp
 * @brief ROS 2 action client for gripper open/close via FollowJointTrajectory.
 */

#pragma once
#include <string>
#include <memory>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <control_msgs/action/follow_joint_trajectory.hpp>

namespace cell_ops_cpp {

/**
 * @brief Client for commanding gripper position over FollowJointTrajectory.
 *
 * Sends a single-point trajectory to the configured joint (e.g. knuckle joint)
 * and waits for the action to complete. Used for open/close during pick-and-place.
 */
class GripperClient {
public:
  using FJT = control_msgs::action::FollowJointTrajectory;
  using GoalHandle = rclcpp_action::ClientGoalHandle<FJT>;

  /**
   * @param node ROS 2 node for creating the action client and spinning.
   * @param action_name Action name (e.g. /gripper_trajectory_controller/follow_joint_trajectory).
   * @param driver_joint Joint name in the trajectory (e.g. rq_robotiq_85_left_knuckle_joint).
   */
  GripperClient(rclcpp::Node::SharedPtr node,
                std::string action_name,
                std::string driver_joint)
      : node_(std::move(node)), action_name_(std::move(action_name)), driver_joint_(std::move(driver_joint)) {
    client_ = rclcpp_action::create_client<FJT>(node_, action_name_);
  }

  /**
   * Send the gripper to a target position over a given duration.
   * @param pos Target joint position (e.g. 0 = open, 0.79 = close).
   * @param seconds Time from start for the trajectory point.
   * @return true if the action succeeded, false on server unavailable, goal rejected, or execution failure.
   */
  bool sendPosition(double pos, double seconds);

private:
  rclcpp::Node::SharedPtr node_;
  std::string action_name_;
  std::string driver_joint_;
  rclcpp_action::Client<FJT>::SharedPtr client_;
};

}  // namespace cell_ops_cpp
