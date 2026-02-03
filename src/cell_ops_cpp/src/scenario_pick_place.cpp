#include "cell_ops_cpp/scenario_factory.hpp"

#include <cell_ops_cpp/pick_place_math.hpp>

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

static bool planExec(moveit::planning_interface::MoveGroupInterface& arm, rclcpp::Logger log) {
  moveit::planning_interface::MoveGroupInterface::Plan plan;
  auto ok = (arm.plan(plan) == moveit::core::MoveItErrorCode::SUCCESS);
  RCLCPP_INFO(log, "Plan: %s", ok ? "SUCCESS" : "FAIL");
  if (!ok) return false;
  auto ex = (arm.execute(plan) == moveit::core::MoveItErrorCode::SUCCESS);
  RCLCPP_INFO(log, "Exec: %s", ex ? "SUCCESS" : "FAIL");
  return ex;
}

static bool executePlan(moveit::planning_interface::MoveGroupInterface& arm,
                        const moveit::planning_interface::MoveGroupInterface::Plan& plan,
                        rclcpp::Logger log) {
  auto ex = (arm.execute(plan) == moveit::core::MoveItErrorCode::SUCCESS);
  RCLCPP_INFO(log, "Exec: %s", ex ? "SUCCESS" : "FAIL");
  return ex;
}

static bool planExecOMPL(moveit::planning_interface::MoveGroupInterface& arm,
                         const geometry_msgs::msg::PoseStamped& target,
                         const std::string& ee_link,
                         rclcpp::Logger log) {
  arm.setStartStateToCurrentState();
  arm.setPoseTarget(target, ee_link);

  moveit::planning_interface::MoveGroupInterface::Plan plan;
  auto ok = (arm.plan(plan) == moveit::core::MoveItErrorCode::SUCCESS);
  RCLCPP_INFO(log, "Plan(OMPL): %s", ok ? "SUCCESS" : "FAIL");
  if (!ok) return false;
  return executePlan(arm, plan, log);
}

static bool execCartesian(moveit::planning_interface::MoveGroupInterface& arm,
                          const geometry_msgs::msg::PoseStamped& target,
                          const std::string& ee_link,
                          rclcpp::Logger log,
                          double eef_step = 0.01,
                          double jump_thresh = 0.0,
                          double min_fraction = 0.01) {
  // Cartesian path uses Pose (no header), but frame is assumed to be the planning frame.
  // Ensure target is expressed in the same frame MoveGroup is using (usually "world" here).
  std::vector<geometry_msgs::msg::Pose> waypoints;

  auto start = arm.getCurrentPose(ee_link).pose;   // current EE pose at approach
  auto goal  = target.pose;

  const int N = 10;
  for (int i = 1; i <= N; ++i) {
    geometry_msgs::msg::Pose p = goal;
    double t = static_cast<double>(i) / N;
    p.position.z = start.position.z + t * (goal.position.z - start.position.z);
    waypoints.push_back(p);
  }

  moveit_msgs::msg::RobotTrajectory traj;
  arm.setStartStateToCurrentState();

  double fraction = arm.computeCartesianPath(waypoints, eef_step, jump_thresh, traj);
  RCLCPP_INFO(log, "Cartesian fraction: %.3f", fraction);

  // if (fraction < min_fraction) {
  //   RCLCPP_ERROR(log, "Cartesian path too low (%.3f < %.3f)", fraction, min_fraction);
  //   return false;
  // }

  // Execute robot trajectory
  auto ex = (arm.execute(traj) == moveit::core::MoveItErrorCode::SUCCESS);
  RCLCPP_INFO(log, "Exec(Cartesian): %s", ex ? "SUCCESS" : "FAIL");
  return ex;
}

static bool goHome(moveit::planning_interface::MoveGroupInterface& arm,
                   const std::vector<double>& home,
                   rclcpp::Logger log) {
  if (home.size() != 7) {
    RCLCPP_ERROR(log, "home must have 7 joints, got %zu", home.size());
    return false;
  }

  arm.setStartStateToCurrentState();
  arm.setJointValueTarget(home);

  moveit::planning_interface::MoveGroupInterface::Plan plan;
  auto ok = (arm.plan(plan) == moveit::core::MoveItErrorCode::SUCCESS);
  RCLCPP_INFO(log, "Plan(Home): %s", ok ? "SUCCESS" : "FAIL");
  if (!ok) return false;

  auto ex = (arm.execute(plan) == moveit::core::MoveItErrorCode::SUCCESS);
  RCLCPP_INFO(log, "Exec(Home): %s", ex ? "SUCCESS" : "FAIL");
  return ex;
}

namespace cell_ops_cpp {



  ScenarioPickPlace::ScenarioPickPlace(MoveItContext& ctx, const Config& cfg)
      : ctx_(ctx), cfg_(cfg),
        gripper_(ctx.node, cfg.gripper.action_name, cfg.gripper.driver_joint) {}

  std::string ScenarioPickPlace::name() const { return "pick_place"; }

bool ScenarioPickPlace::run() {
  auto log = ctx_.node->get_logger();
  auto& arm = *ctx_.arm;

  arm.setPlanningTime(10.0);
  arm.setNumPlanningAttempts(10);

  // 0) Wait for required objects in planning scene (same as your current code)
  moveit_msgs::msg::CollisionObject obj_collision_msg;
  moveit_msgs::msg::CollisionObject surface_collision_msg;
  geometry_msgs::msg::Pose obj_pose_msg;
  geometry_msgs::msg::Pose surf_pose_msg;

  {
    const std::string obj_id = cfg_.pick_object_id;
    const std::string surf_id = cfg_.place.surface_id;

    bool found = false;
    for (int i = 0; i < 25; ++i) {
      auto objects = ctx_.psi.getObjects({obj_id, surf_id});
      auto it_obj = objects.find(obj_id);
      auto it_surf = objects.find(surf_id);
      if (it_obj != objects.end() && it_surf != objects.end()) {
        obj_collision_msg = it_obj->second;
        surface_collision_msg = it_surf->second;

        auto poses = ctx_.psi.getObjectPoses({obj_id, surf_id});
        obj_pose_msg = poses[obj_id];
        surf_pose_msg = poses[surf_id];
        found = true;
        break;
      }
      rclcpp::sleep_for(std::chrono::milliseconds(100));
    }

    if (!found) {
      RCLCPP_ERROR(log, "Missing objects in scene: '%s' and/or '%s'",
                   obj_id.c_str(), surf_id.c_str());
      return false;
    }
  }

  // 1) Extract geometry
  const auto obj_info_opt = cell_ops_cpp::getBoxInfo(obj_collision_msg, obj_pose_msg);
  const auto surf_info_opt = cell_ops_cpp::getBoxInfo(surface_collision_msg, surf_pose_msg);
  if (!obj_info_opt || !surf_info_opt) {
    RCLCPP_ERROR(log, "Object/surface is not BOX primitive");
    return false;
  }
  const auto obj_info = *obj_info_opt;
  const auto surf_info = *surf_info_opt;

  // 2) Compute pick/place plans (same as your current code)
  cell_ops_cpp::PickPlan pick_plan;
  if (cfg_.grasp.strategy == cell_ops_cpp::GraspStrategy::kTopDown) {
    pick_plan = cell_ops_cpp::computePickTopDown(cfg_.world_frame, obj_info, cfg_);
  } else if (cfg_.grasp.strategy == cell_ops_cpp::GraspStrategy::kTopDownAlignObj) {
    cell_ops_cpp::Config tmp = cfg_;
    tf2::Quaternion q;
    tf2::fromMsg(obj_info.center.orientation, q);
    double r, p, y;
    tf2::Matrix3x3(q).getRPY(r, p, y);
    tmp.grasp.yaw = y;
    pick_plan = cell_ops_cpp::computePickTopDown(cfg_.world_frame, obj_info, tmp);
  } else {
    RCLCPP_ERROR(log, "Unsupported grasp strategy");
    return false;
  }

  const auto place_plan = cell_ops_cpp::computePlaceOnSurface(
      cfg_.world_frame, obj_info, surf_info, cfg_, pick_plan.grasp_pose_only);

  // 3) Open gripper
  (void)gripper_.sendPosition(cfg_.gripper.open, cfg_.gripper.seconds);

  // 4) Move to pick approach (OMPL)
  if (!planExecOMPL(arm, pick_plan.approach, cfg_.ee_link, log)) return false;

  // 5) Move to pick grasp (Cartesian DOWN)
  // This is the critical refactor.
  if (!execCartesian(arm, pick_plan.grasp, cfg_.ee_link, log, 0.005, 0.0)) return false;

  // 6) Close gripper
  (void)gripper_.sendPosition(cfg_.gripper.close, cfg_.gripper.seconds);

  // 7) Attach object (keep your touch links)
  {
    moveit_msgs::msg::AttachedCollisionObject aco;
    aco.link_name = cfg_.ee_link;
    aco.object.id = cfg_.pick_object_id;
    aco.object.operation = moveit_msgs::msg::CollisionObject::ADD;
    aco.touch_links = {
      cfg_.ee_link,
      "rq_robotiq_85_base_link",
      "rq_robotiq_85_left_finger_link",
      "rq_robotiq_85_right_finger_link",
      "rq_robotiq_85_left_finger_tip_link",
      "rq_robotiq_85_right_finger_tip_link"
    };
    ctx_.psi.applyAttachedCollisionObject(aco);
  }

  // 8) Retreat from grasp (Cartesian UP)
  if (!execCartesian(arm, pick_plan.retreat, cfg_.ee_link, log, 0.005, 0.0)) return false;

  // 9) Move to place approach (OMPL)
  if (!planExecOMPL(arm, place_plan.approach, cfg_.ee_link, log)) return false;

  // 10) Move to place (Cartesian DOWN)
  if (!execCartesian(arm, place_plan.place, cfg_.ee_link, log, 0.005, 0.0)) return false;

  // 11) Open gripper
  (void)gripper_.sendPosition(cfg_.gripper.open, cfg_.gripper.seconds);

  // 12) Detach
  {
    moveit_msgs::msg::AttachedCollisionObject detach;
    detach.link_name = cfg_.ee_link;
    detach.object.id = cfg_.pick_object_id;
    detach.object.operation = moveit_msgs::msg::CollisionObject::REMOVE;
    ctx_.psi.applyAttachedCollisionObject(detach);
  }
  
  // 13) Retreat (Cartesian UP)
  if (!execCartesian(arm, place_plan.retreat, cfg_.ee_link, log, 0.005, 0.0)) return false;

  // After place retreat, return to home
  if (!goHome(arm, cfg_.home, log)) return false;

  return true;
}




}  // namespace cell_ops_cpp
