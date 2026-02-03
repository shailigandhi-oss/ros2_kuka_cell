#include <rclcpp/rclcpp.hpp>
#include "cell_ops_cpp/moveit_context.hpp"
#include "cell_ops_cpp/config_loader.hpp"
#include "cell_ops_cpp/types.hpp"

// scenarios
#include "cell_ops_cpp/scenario_factory.hpp"

// forward declare from cpp files
namespace cell_ops_cpp {
class ScenarioPTP;
class ScenarioPickPlace;
}

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("cell_ops");

  node->declare_parameter<std::string>("task", "ptp");
  node->declare_parameter<std::string>("config", "");

  const auto cfg_path = node->get_parameter("config").as_string();
  if (cfg_path.empty()) {
    RCLCPP_ERROR(node->get_logger(), "Parameter 'config' is required");
    return 1;
  }

  auto cfg = cell_ops_cpp::loadConfig(cfg_path);
  auto ctx = cell_ops_cpp::makeContext(node, cfg.arm_group, cfg.ee_link, cfg.world_frame);

  const auto task = node->get_parameter("task").as_string();
  RCLCPP_INFO(node->get_logger(), "Running task: %s", task.c_str());

  std::unique_ptr<cell_ops_cpp::IScenario> scenario = cell_ops_cpp::makeScenario(ctx, cfg, task);
  bool ok = scenario->run();
  RCLCPP_INFO(node->get_logger(), "Task %s result: %s", task.c_str(), ok ? "SUCCESS" : "FAIL");
  rclcpp::shutdown();
  return ok ? 0 : 3;
}
