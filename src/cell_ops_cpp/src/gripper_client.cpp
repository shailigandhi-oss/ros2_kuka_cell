#include "cell_ops_cpp/gripper_client.hpp"
#include <trajectory_msgs/msg/joint_trajectory_point.hpp>

namespace cell_ops_cpp {

bool GripperClient::sendPosition(double pos, double seconds) {
  if (!client_->wait_for_action_server(std::chrono::seconds(2))) {
    RCLCPP_ERROR(node_->get_logger(), "Gripper action server not available: %s", action_name_.c_str());
    return false;
  }

  FJT::Goal goal;
  goal.trajectory.joint_names = {driver_joint_};

  trajectory_msgs::msg::JointTrajectoryPoint pt;
  pt.positions = {pos};
  pt.time_from_start = rclcpp::Duration::from_seconds(seconds);
  goal.trajectory.points = {pt};

  auto future = client_->async_send_goal(goal);
  if (rclcpp::spin_until_future_complete(node_, future) != rclcpp::FutureReturnCode::SUCCESS) return false;

  auto gh = future.get();
  if (!gh) {
    RCLCPP_ERROR(node_->get_logger(), "Gripper goal rejected");
    return false;
  }

  auto res_fut = client_->async_get_result(gh);
  if (rclcpp::spin_until_future_complete(node_, res_fut) != rclcpp::FutureReturnCode::SUCCESS) return false;

  auto res = res_fut.get();
  return res.code == rclcpp_action::ResultCode::SUCCEEDED;
}

}  // namespace cell_ops_cpp
