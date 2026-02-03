/**
 * @file scenario_factory.hpp
 * @brief Concrete scenarios (PTP, pick-place) and factory to create them.
 */

#pragma once

#include <memory>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <moveit_msgs/msg/attached_collision_object.hpp>
#include "cell_ops_cpp/moveit_context.hpp"
#include "cell_ops_cpp/types.hpp"
#include "cell_ops_cpp/gripper_client.hpp"
#include "cell_ops_cpp/scenario.hpp"

namespace cell_ops_cpp {

/** Point-to-point scenario: move EE to a single goal pose (from config). */
class ScenarioPTP final : public IScenario {
public:
  explicit ScenarioPTP(MoveItContext& ctx, const Config& cfg);

  std::string name() const override;
  bool run() override;

private:
  MoveItContext& ctx_;
  const Config& cfg_;
};

/** Pick-and-place scenario: pick object from scene, place on configured surface, return home. */
class ScenarioPickPlace final : public IScenario {
public:
  explicit ScenarioPickPlace(MoveItContext& ctx, const Config& cfg);
  std::string name() const override;
  bool run() override;

private:
  MoveItContext& ctx_;
  const Config& cfg_;
  GripperClient gripper_;
};

/**
 * @brief Create a scenario instance for the given task name.
 * @param ctx MoveIt context (node, move group, planning scene).
 * @param cfg Loaded task configuration.
 * @param task Task identifier: "ptp" or "pick_place".
 * @return Owning pointer to the scenario.
 * @throws std::runtime_error if task is unknown.
 */
static inline std::unique_ptr<IScenario> makeScenario(MoveItContext& ctx, const Config& cfg, const std::string& task) {
  if (task == "ptp") {
    return std::make_unique<ScenarioPTP>(ctx, cfg);
  } else if (task == "pick_place") {
    return std::make_unique<ScenarioPickPlace>(ctx, cfg);
  } else {
    throw std::runtime_error("Unknown task: " + task);
  }
}

}  // namespace cell_ops_cpp

