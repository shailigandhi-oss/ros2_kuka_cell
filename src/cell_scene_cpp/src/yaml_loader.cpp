#include "cell_scene_cpp/yaml_loader.hpp"
#include <stdexcept>
#include <algorithm>
#include <cctype>
#include <yaml-cpp/yaml.h>

namespace cell_scene_cpp {

namespace {

std::string toLower(std::string s) {
  std::transform(s.begin(), s.end(), s.begin(),
                 [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  return s;
}

PoseRPY parsePose(const YAML::Node& n) {
  PoseRPY p;
  auto xyz = n["xyz"];
  auto rpy = n["rpy"];
  if (!xyz || xyz.size() != 3) throw std::runtime_error("pose.xyz must be [x,y,z]");
  if (!rpy || rpy.size() != 3) throw std::runtime_error("pose.rpy must be [r,p,y]");
  p.x = xyz[0].as<double>();
  p.y = xyz[1].as<double>();
  p.z = xyz[2].as<double>();
  p.roll = rpy[0].as<double>();
  p.pitch = rpy[1].as<double>();
  p.yaw = rpy[2].as<double>();
  return p;
}

ObjectSpec parseObject(const YAML::Node& n) {
  ObjectSpec o;
  if (!n["id"]) throw std::runtime_error("object missing id");
  o.id = n["id"].as<std::string>();

  std::string type_str = n["type"].as<std::string>("box");
  type_str = toLower(type_str);

  if (type_str == "box") {
    o.type = ShapeType::BOX;
    auto size = n["size"];
    if (!size || size.size() != 3) throw std::runtime_error("object type box requires size [x,y,z]");
    o.size = {size[0].as<double>(), size[1].as<double>(), size[2].as<double>()};
  } else if (type_str == "sphere") {
    o.type = ShapeType::SPHERE;
    if (n["radius"]) {
      o.size[0] = n["radius"].as<double>();
    } else if (n["size"] && n["size"].size() >= 1) {
      o.size[0] = n["size"][0].as<double>();
    } else {
      throw std::runtime_error("object type sphere requires radius or size[0]");
    }
  } else if (type_str == "cylinder") {
    o.type = ShapeType::CYLINDER;
    if (n["radius"]) o.size[0] = n["radius"].as<double>();
    else if (n["size"] && n["size"].size() >= 1) o.size[0] = n["size"][0].as<double>();
    else throw std::runtime_error("object type cylinder requires radius or size[0]");
    if (n["height"]) o.size[1] = n["height"].as<double>();
    else if (n["size"] && n["size"].size() >= 2) o.size[1] = n["size"][1].as<double>();
    else throw std::runtime_error("object type cylinder requires height or size[1]");
  } else if (type_str == "cone") {
    o.type = ShapeType::CONE;
    if (n["radius"]) o.size[0] = n["radius"].as<double>();
    else if (n["size"] && n["size"].size() >= 1) o.size[0] = n["size"][0].as<double>();
    else throw std::runtime_error("object type cone requires radius or size[0]");
    if (n["height"]) o.size[1] = n["height"].as<double>();
    else if (n["size"] && n["size"].size() >= 2) o.size[1] = n["size"][1].as<double>();
    else throw std::runtime_error("object type cone requires height or size[1]");
  } else if (type_str == "mesh") {
    o.type = ShapeType::MESH;
    if (!n["mesh_file"]) throw std::runtime_error("object type mesh requires mesh_file");
    o.mesh_file = n["mesh_file"].as<std::string>();
  } else if (type_str == "urdf") {
    o.type = ShapeType::URDF;
    if (!n["urdf_file"]) throw std::runtime_error("object type urdf requires urdf_file");
    o.urdf_file = n["urdf_file"].as<std::string>();
    if (n["link_name"]) o.link_name = n["link_name"].as<std::string>();
  } else {
    throw std::runtime_error("unsupported object type: " + type_str);
  }

  if (!n["pose"]) throw std::runtime_error("object missing pose");
  o.pose = parsePose(n["pose"]);
  return o;
}

}  // namespace

SceneConfig loadSceneYaml(const std::string& path) {
  YAML::Node root = YAML::LoadFile(path);
  SceneConfig cfg;
  cfg.frame_id = root["frame_id"].as<std::string>("world");

  auto coll = root["collision_objects"];
  if (coll) {
    for (const auto& it : coll) cfg.collision_objects.push_back(parseObject(it));
  }

  auto objs = root["objects"];
  if (objs) {
    for (const auto& it : objs) cfg.objects.push_back(parseObject(it));
  }

  return cfg;
}

}  // namespace cell_scene_cpp
