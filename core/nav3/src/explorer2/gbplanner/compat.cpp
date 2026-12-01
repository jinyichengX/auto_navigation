#include "compat.h"

namespace {
std::unordered_map<std::string, YAML::Node> g_params;
YAML::Node g_root;
std::mutex g_mutex;

void flatten(const YAML::Node& node, const std::string& prefix) {
  if (!node.IsMap()) {
    g_params[prefix] = node;
    return;
  }
  for (auto it = node.begin(); it != node.end(); ++it) {
    const std::string key = it->first.as<std::string>();
    const std::string path = prefix.empty() ? key : prefix + "/" + key;
    flatten(it->second, path);
  }
}

std::string normalizeKey(const std::string& key) {
  std::string k = key;
  while (!k.empty() && k.front() == '/') k.erase(k.begin());
  return k;
}

bool findNode(const std::string& key, YAML::Node& out) {
  const std::string k = normalizeKey(key);
  std::lock_guard<std::mutex> lock(g_mutex);
  auto it = g_params.find(k);
  if (it == g_params.end()) return false;
  out = it->second;
  return true;
}
}  // namespace

namespace gbp {

bool loadParamFile(const std::string& path) {
  try {
    g_root = YAML::LoadFile(path);
  } catch (const std::exception& e) {
    RCLCPP_ERROR(rclcpp::get_logger("gbplanner"), "加载参数文件失败 %s: %s",
                 path.c_str(), e.what());
    return false;
  }
  std::lock_guard<std::mutex> lock(g_mutex);
  g_params.clear();
  flatten(g_root, "");
  return true;
}

void setParamOverride(const std::string& key, const std::string& value) {
  std::lock_guard<std::mutex> lock(g_mutex);
  g_params[normalizeKey(key)] = YAML::Node(value);
}

}  // namespace gbp

namespace ros {

namespace param {

bool get(const std::string& key, std::string& value) {
  YAML::Node node;
  if (!findNode(key, node)) return false;
  try {
    value = node.as<std::string>();
    return true;
  } catch (...) {
    return false;
  }
}

bool get(const std::string& key, double& value) {
  YAML::Node node;
  if (!findNode(key, node)) return false;
  try {
    value = node.as<double>();
    return true;
  } catch (...) {
    return false;
  }
}

bool get(const std::string& key, float& value) {
  double tmp = 0.0;
  if (!get(key, tmp)) return false;
  value = static_cast<float>(tmp);
  return true;
}

bool get(const std::string& key, int& value) {
  YAML::Node node;
  if (!findNode(key, node)) return false;
  try {
    value = node.as<int>();
    return true;
  } catch (...) {
  }
  try {
    value = static_cast<int>(node.as<double>());
    return true;
  } catch (...) {
    return false;
  }
}

bool get(const std::string& key, bool& value) {
  YAML::Node node;
  if (!findNode(key, node)) return false;
  try {
    value = node.as<bool>();
    return true;
  } catch (...) {
    return false;
  }
}

bool get(const std::string& key, std::vector<double>& value) {
  YAML::Node node;
  if (!findNode(key, node)) return false;
  try {
    value = node.as<std::vector<double>>();
    return true;
  } catch (...) {
    return false;
  }
}

bool get(const std::string& key, std::vector<int>& value) {
  YAML::Node node;
  if (!findNode(key, node)) return false;
  try {
    value = node.as<std::vector<int>>();
    return true;
  } catch (...) {
  }
  try {
    const auto tmp = node.as<std::vector<double>>();
    value.clear();
    for (double v : tmp) value.push_back(static_cast<int>(v));
    return true;
  } catch (...) {
    return false;
  }
}

bool get(const std::string& key, std::vector<std::string>& value) {
  YAML::Node node;
  if (!findNode(key, node)) return false;
  try {
    value = node.as<std::vector<std::string>>();
    return true;
  } catch (...) {
    return false;
  }
}

}  // namespace param

namespace this_node {
std::string getName() { return "/gbplanner"; }
}  // namespace this_node

}  // namespace ros
