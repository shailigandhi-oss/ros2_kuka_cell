#include "cell_ops_cpp/config_loader.hpp"

#include <yaml-cpp/yaml.h>

#include <stdexcept>
#include <string>
#include <vector>

namespace cell_ops_cpp {

static void require(bool cond, const std::string& msg) {
  if (!cond) throw std::runtime_error("cell_ops_cpp config error: " + msg);
}

static void require_defined(const YAML::Node& n, const std::string& key) {
  require(n.IsDefined(), "missing key: " + key);
}

static std::vector<double> readDoubleList(const YAML::Node& n,
                                          size_t expected_len,
                                          const std::string& key) {
  require_defined(n, key);
  require(n.IsSequence(), key + " must be a YAML list");
  require(n.size() == expected_len, key + " must have length " + std::to_string(expected_len));

  std::vector<double> v;
  v.reserve(expected_len);
  for (size_t i = 0; i < expected_len; ++i) {
    v.push_back(n[i].as<double>());
  }
  return v;
}

static PoseRPY readPoseRPY(const YAML::Node& xyz_node,
                           const YAML::Node& rpy_node,
                           const std::string& xyz_key,
                           const std::string& rpy_key) {
  auto xyz = readDoubleList(xyz_node, 3, xyz_key);
  auto rpy = readDoubleList(rpy_node, 3, rpy_key);

  PoseRPY p;
  p.x = xyz[0]; p.y = xyz[1]; p.z = xyz[2];
  p.roll = rpy[0]; p.pitch = rpy[1]; p.yaw = rpy[2];
  return p;
}

static PoseRPY readPoseBlock(const YAML::Node& pose_block, const std::string& prefix) {
  require_defined(pose_block, prefix);
  return readPoseRPY(pose_block["xyz"], pose_block["rpy"],
                     prefix + ".xyz", prefix + ".rpy");
}

static GraspStrategy parseGraspStrategy(const std::string& s) {
  if (s == "top_down") {
    return GraspStrategy::kTopDown;
  } else if (s == "top_down_align_obj") {
    return GraspStrategy::kTopDownAlignObj;
  } else {
    throw std::runtime_error("invalid grasp strategy: " + s);
  }
}

static PlaceStrategy parsePlaceStrategy(const std::string& s) {
  if (s == "on_surface_xy") {
    return PlaceStrategy::kOnSurfaceXY;
  } else if (s == "on_surface_xy_align") {
    return PlaceStrategy::kOnSurfaceXYAlign;
  } else if (s == "keep_grasp_rpy") {
    return PlaceStrategy::kKeepGraspRPY;
  } else {
    throw std::runtime_error("invalid place strategy: " + s);
  }
}

Config loadConfig(const std::string& path) {
  YAML::Node root = YAML::LoadFile(path);
  require(root.IsDefined(), "failed to load file: " + path);
  require(root.IsMap(), "root must be a YAML map");

  Config cfg;

  // Basic fields (optional with defaults)
  if (root["arm_group"].IsDefined())   cfg.arm_group = root["arm_group"].as<std::string>();
  if (root["ee_link"].IsDefined())     cfg.ee_link = root["ee_link"].as<std::string>();
  if (root["world_frame"].IsDefined()) cfg.world_frame = root["world_frame"].as<std::string>();

  // Named poses (required)
  {
    auto named = root["named_poses"];
    require_defined(named, "named_poses");
    cfg.home = readDoubleList(named["home"], 7, "named_poses.home");
  }

  // A->B (required)
  {
    auto ab = root["ptp"];
    require_defined(ab, "ptp");

    // start (currently only supports "home")
    std::string start = "home";
    if (ab["start"].IsDefined()) start = ab["start"].as<std::string>();
    require(start == "home", "ptp.start currently must be 'home'");

    cfg.ptp_goal = readPoseBlock(ab["goal_pose"], "ptp.goal_pose");
  }

  // Pick/Place (required)
  {
    auto pp = root["pick_place"];
    require_defined(pp, "pick_place");

    if (pp["object_id"].IsDefined()) cfg.pick_object_id = pp["object_id"].as<std::string>();

    // grasp sub-block
    auto g = pp["grasp"];
    require_defined(g, "pick_place.grasp");

    {
      require_defined(g["strategy"], "pick_place.grasp.strategy");
      cfg.grasp.strategy = parseGraspStrategy(g["strategy"].as<std::string>());

      if (g["approach_offset"].IsDefined()) 
        cfg.grasp.approach_offset = g["approach_offset"].as<double>();
      if (g["retreat_offset"].IsDefined()) 
        cfg.grasp.retreat_offset = g["retreat_offset"].as<double>();
      if (g["grasp_clearance"].IsDefined()) 
        cfg.grasp.grasp_clearance = g["grasp_clearance"].as<double>();
      if (g["tcp_z_offset"].IsDefined()) 
        cfg.grasp.tcp_z_offset = g["tcp_z_offset"].as<double>();
      if (g["yaw"].IsDefined()) 
        cfg.grasp.yaw = g["yaw"].as<double>();
    }

    // place sub-block
    auto p = pp["place"];
    require_defined(p, "pick_place.place");

    {
      require_defined(p["strategy"], "pick_place.place.strategy");
      cfg.place.strategy = parsePlaceStrategy(p["strategy"].as<std::string>());

      require_defined(p["surface_id"], "pick_place.place.surface_id");
      cfg.place.surface_id = p["surface_id"].as<std::string>();

      auto xy = p["xy"];
      require_defined(xy, "pick_place.place.xy");
      auto vxy = readDoubleList(xy, 2, "pick_place.place.xy");
      cfg.place.x = vxy[0];
      cfg.place.y = vxy[1];

      if (p["approach_offset"].IsDefined()) 
        cfg.place.approach_offset = p["approach_offset"].as<double>();
      if (p["retreat_offset"].IsDefined()) 
        cfg.place.retreat_offset = p["retreat_offset"].as<double>();
      if (p["place_clearance"].IsDefined()) 
        cfg.place.place_clearance = p["place_clearance"].as<double>();

      if (p["rpy"].IsDefined()) {
        auto rpy = readDoubleList(p["rpy"], 3, "pick_place.place.rpy");
        cfg.place.roll = rpy[0];
        cfg.place.pitch = rpy[1];
        cfg.place.yaw = rpy[2];
      }
    }
  }

  // Gripper (required)
  {
    auto g = root["gripper"];
    require_defined(g, "gripper");

    require_defined(g["controller_action"], "gripper.controller_action");
    require_defined(g["driver_joint"], "gripper.driver_joint");

    cfg.gripper.action_name = g["controller_action"].as<std::string>();
    cfg.gripper.driver_joint = g["driver_joint"].as<std::string>();

    if (g["open"].IsDefined())    cfg.gripper.open = g["open"].as<double>();
    if (g["close"].IsDefined())   cfg.gripper.close = g["close"].as<double>();
    if (g["seconds"].IsDefined()) cfg.gripper.seconds = g["seconds"].as<double>();

    require(!cfg.gripper.action_name.empty(), "gripper.controller_action must be non-empty");
    require(!cfg.gripper.driver_joint.empty(), "gripper.driver_joint must be non-empty");
    require(cfg.gripper.seconds > 0.0, "gripper.seconds must be > 0");
  }

  return cfg;
}

}  // namespace cell_ops_cpp
