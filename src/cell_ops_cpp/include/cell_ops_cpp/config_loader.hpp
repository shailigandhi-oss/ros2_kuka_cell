/**
 * @file config_loader.hpp
 * @brief Load task configuration from YAML files.
 */

#pragma once
#include <string>
#include "cell_ops_cpp/types.hpp"

namespace cell_ops_cpp {

/**
 * @brief Load and parse a YAML config file into a Config struct.
 *
 * Expected top-level keys: arm_group, ee_link, world_frame (optional),
 * named_poses (with home), ptp (with goal_pose), pick_place (object_id,
 * grasp, place), gripper (controller_action, driver_joint, open, close, seconds).
 * @param path Filesystem path to the YAML file.
 * @return Populated Config.
 * @throws std::runtime_error on parse error or missing required keys.
 */
Config loadConfig(const std::string& path);
}
