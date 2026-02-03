#include "cell_ops_cpp/pick_place_math.hpp"

#include <shape_msgs/msg/solid_primitive.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

namespace cell_ops_cpp {

std::optional<BoxInfo> getBoxInfo(const moveit_msgs::msg::CollisionObject& obj, const geometry_msgs::msg::Pose& pose) {
  if (obj.primitives.empty()) return std::nullopt;
  const auto& prim = obj.primitives[0];
  if (prim.type != shape_msgs::msg::SolidPrimitive::BOX) return std::nullopt;
  if (prim.dimensions.size() < 3) return std::nullopt;

  BoxInfo out;
  out.sx = prim.dimensions[shape_msgs::msg::SolidPrimitive::BOX_X];
  out.sy = prim.dimensions[shape_msgs::msg::SolidPrimitive::BOX_Y];
  out.sz = prim.dimensions[shape_msgs::msg::SolidPrimitive::BOX_Z];
  out.center = pose;
  return out;
}

static geometry_msgs::msg::PoseStamped makePose(const std::string& frame,
                                                double x, double y, double z,
                                                double roll, double pitch, double yaw) {
  geometry_msgs::msg::PoseStamped ps;
  ps.header.frame_id = frame;
  ps.pose.position.x = x;
  ps.pose.position.y = y;
  ps.pose.position.z = z;
  tf2::Quaternion q;
  q.setRPY(roll, pitch, yaw);
  ps.pose.orientation = tf2::toMsg(q);
  return ps;
}

PickPlan computePickTopDown(const std::string& world_frame,
                            const BoxInfo& obj,
                            const Config& cfg) {
  const double obj_top_z = obj.center.position.z + 0.5 * obj.sz;

  // grasp z: above top surface by clearance (+ optional tcp offset)
  const double grasp_z = obj_top_z + cfg.grasp.grasp_clearance + cfg.grasp.tcp_z_offset;
  const double approach_z = grasp_z + cfg.grasp.approach_offset;
  const double retreat_z  = grasp_z + cfg.grasp.retreat_offset;

  // Top-down: roll = pi, pitch = 0, yaw from cfg (or later align-to-object)
  double yaw = cfg.grasp.yaw;

  PickPlan plan;
  plan.grasp   = makePose(world_frame, obj.center.position.x, obj.center.position.y, grasp_z,
                          3.14159, 0.0, yaw);
  plan.approach = plan.grasp;
  plan.approach.pose.position.z = approach_z;

  plan.retreat = plan.grasp;
  plan.retreat.pose.position.z = retreat_z;

  plan.grasp_pose_only = plan.grasp.pose;
  return plan;
}

PlacePlan computePlaceOnSurface(const std::string& world_frame,
                                const BoxInfo& obj,
                                const BoxInfo& surface,
                                const Config& cfg,
                                const geometry_msgs::msg::Pose& grasp_pose) {
  const double surface_top_z = surface.center.position.z + 0.5 * surface.sz;

  // place object center z so it sits on surface
  const double obj_half_h = 0.5 * obj.sz;
  const double place_center_z = surface_top_z + obj_half_h + cfg.place.place_clearance;

  // orientation based on strategy
  geometry_msgs::msg::PoseStamped place;
  if (cfg.place.strategy == PlaceStrategy::kKeepGraspRPY) {
    place.header.frame_id = world_frame;
    place.pose = grasp_pose;
    place.pose.position.x = cfg.place.x;
    place.pose.position.y = cfg.place.y;
    place.pose.position.z = place_center_z;
  } else {
    // fixed rpy (for on_surface_xy / on_surface_xy_align we’ll fill yaw below)
    double yaw = cfg.place.yaw;
    if (cfg.place.strategy == PlaceStrategy::kOnSurfaceXYAlign) {
      // align yaw to surface yaw
      tf2::Quaternion q;
      tf2::fromMsg(surface.center.orientation, q);
      double r, p, y;
      tf2::Matrix3x3(q).getRPY(r, p, y);
      yaw = y;
    }
    place = makePose(world_frame, cfg.place.x, cfg.place.y, place_center_z,
                     cfg.place.roll, cfg.place.pitch, yaw);
  }

  PlacePlan plan;
  plan.place = place;

  plan.approach = place;
  plan.approach.pose.position.z = place.pose.position.z + cfg.place.approach_offset;

  plan.retreat = place;
  plan.retreat.pose.position.z = place.pose.position.z + cfg.place.retreat_offset;

  return plan;
}

}  // namespace cell_ops_cpp
