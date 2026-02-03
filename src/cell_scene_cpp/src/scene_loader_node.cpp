#include <rclcpp/rclcpp.hpp>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include "cell_scene_cpp/yaml_loader.hpp"
#include "cell_scene_cpp/collision_object_factory.hpp"

class SceneLoaderNode final : public rclcpp::Node {
public:
  SceneLoaderNode() : Node("cell_scene_loader") {
    declare_parameter<std::string>("scene_yaml", "");
    declare_parameter<bool>("apply_on_start", true);

    const auto yaml = get_parameter("scene_yaml").as_string();
    if (yaml.empty()) {
      throw std::runtime_error("scene_yaml parameter is required");
    }

    cfg_ = cell_scene_cpp::loadSceneYaml(yaml);

    if (get_parameter("apply_on_start").as_bool()) {
      applyOnce();
    }
  }

private:
  void applyOnce() {
    std::vector<moveit_msgs::msg::CollisionObject> objects;

    for (const auto& s : cfg_.collision_objects) {
      objects.push_back(cell_scene_cpp::makeCollisionObject(cfg_.frame_id, s));
    }
    for (const auto& s : cfg_.objects) {
      objects.push_back(cell_scene_cpp::makeCollisionObject(cfg_.frame_id, s));
    }

    moveit::planning_interface::PlanningSceneInterface psi;
    psi.applyCollisionObjects(objects);

    RCLCPP_INFO(get_logger(), "Applied %zu collision objects to PlanningScene.", objects.size());
  }

  cell_scene_cpp::SceneConfig cfg_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SceneLoaderNode>());
  rclcpp::shutdown();
  return 0;
}
