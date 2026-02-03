/**
 * @file scenario.hpp
 * @brief Abstract scenario interface for cell manipulation tasks.
 */

#pragma once
#include <string>

namespace cell_ops_cpp {

/**
 * @brief Abstract base for executable robot cell scenarios.
 *
 * Implementations (e.g. ScenarioPTP, ScenarioPickPlace) perform a single
 * task such as point-to-point motion or pick-and-place. The node loads
 * config, creates the appropriate scenario via makeScenario(), and runs it.
 */
class IScenario {
public:
  virtual ~IScenario() = default;

  /** @return Short task identifier (e.g. "ptp", "pick_place"). */
  virtual std::string name() const = 0;

  /**
   * Execute the scenario.
   * @return true on success, false on planning/execution failure.
   */
  virtual bool run() = 0;
};

}  // namespace cell_ops_cpp
