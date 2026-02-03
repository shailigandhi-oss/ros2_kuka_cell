#include "cell_ops_cpp/scenario_factory.hpp"

static geometry_msgs::msg::PoseStamped makePose(const std::string& frame, const cell_ops_cpp::PoseRPY& p) {
  geometry_msgs::msg::PoseStamped out;
  out.header.frame_id = frame;
  out.pose.position.x = p.x;
  out.pose.position.y = p.y;
  out.pose.position.z = p.z;
  tf2::Quaternion q; q.setRPY(p.roll, p.pitch, p.yaw);
  out.pose.orientation = tf2::toMsg(q);
  return out;
}

namespace cell_ops_cpp {

  ScenarioPTP::ScenarioPTP(MoveItContext& ctx, const Config& cfg) : ctx_(ctx), cfg_(cfg) {}
  std::string ScenarioPTP::name() const { return "ptp"; }

  bool ScenarioPTP::run() {
    ctx_.arm->setStartStateToCurrentState();

    auto goal = makePose(cfg_.world_frame, cfg_.ptp_goal);
    ctx_.arm->setPoseTarget(goal, cfg_.ee_link);

    moveit::planning_interface::MoveGroupInterface::Plan plan;
    auto ok = (ctx_.arm->plan(plan) == moveit::core::MoveItErrorCode::SUCCESS);
    RCLCPP_INFO(ctx_.node->get_logger(), "A->B plan: %s", ok ? "SUCCESS" : "FAIL");
    if (!ok) return false;

    auto ex = (ctx_.arm->execute(plan) == moveit::core::MoveItErrorCode::SUCCESS);
    RCLCPP_INFO(ctx_.node->get_logger(), "A->B exec: %s", ex ? "SUCCESS" : "FAIL");
    return ex;
  }

}  // namespace cell_ops_cpp
