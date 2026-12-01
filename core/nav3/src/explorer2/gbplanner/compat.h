// ROS2 兼容层：让 GBP1 官方算法源码（ROS1 风格）可以在 ROS2 Humble 下编译运行。
//
// 仅替换“外壳”API：日志、时间、参数读取、tf 姿态转换、可视化。
// 算法本体（RRG 建图、增益、Dijkstra、路径优化）保持官方实现不变。
#ifndef GBP_COMPAT_H_
#define GBP_COMPAT_H_

#include <chrono>
#include <cmath>
#include <cstdio>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#include <Eigen/Dense>

#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/quaternion.hpp>
#include <rclcpp/rclcpp.hpp>
#include <yaml-cpp/yaml.h>

// ===== 日志 =====
#define ROS_INFO(...) \
  RCLCPP_INFO(rclcpp::get_logger("gbplanner"), __VA_ARGS__)
#define ROS_WARN(...) \
  RCLCPP_WARN(rclcpp::get_logger("gbplanner"), __VA_ARGS__)
#define ROS_ERROR(...) \
  RCLCPP_ERROR(rclcpp::get_logger("gbplanner"), __VA_ARGS__)
#define ROS_DEBUG(...) \
  RCLCPP_DEBUG(rclcpp::get_logger("gbplanner"), __VA_ARGS__)
#define ROS_INFO_STREAM(msg) \
  RCLCPP_INFO_STREAM(rclcpp::get_logger("gbplanner"), msg)
#define ROS_WARN_STREAM(msg) \
  RCLCPP_WARN_STREAM(rclcpp::get_logger("gbplanner"), msg)

namespace gbp {
inline rclcpp::Clock& throttleClock() {
  static rclcpp::Clock clock(RCL_STEADY_TIME);
  return clock;
}
}  // namespace gbp

#define ROS_INFO_THROTTLE(period, ...)                    \
  RCLCPP_INFO_THROTTLE(rclcpp::get_logger("gbplanner"),   \
                       gbp::throttleClock(), (period) * 1000, __VA_ARGS__)
#define ROS_WARN_THROTTLE(period, ...)                    \
  RCLCPP_WARN_THROTTLE(rclcpp::get_logger("gbplanner"),   \
                       gbp::throttleClock(), (period) * 1000, __VA_ARGS__)
#define ROS_ERROR_THROTTLE(period, ...)                   \
  RCLCPP_ERROR_THROTTLE(rclcpp::get_logger("gbplanner"),  \
                        gbp::throttleClock(), (period) * 1000, __VA_ARGS__)

// ===== 参数（YAML 驱动，命名与原版 ROS1 参数完全一致）=====
namespace gbp {
// 载入官方格式的 yaml（根节点建议为 gbplanner: {...}）。
bool loadParamFile(const std::string& path);
// 直接用字符串覆盖单个参数（调试用）。
void setParamOverride(const std::string& key, const std::string& value);
}  // namespace gbp

namespace ros {

class Duration {
 public:
  Duration() : sec_(0.0) {}
  explicit Duration(double sec) : sec_(sec) {}
  double toSec() const { return sec_; }
  void sleep() const {
    if (sec_ > 0.0)
      std::this_thread::sleep_for(std::chrono::duration<double>(sec_));
  }

 private:
  double sec_;
};

class Time {
 public:
  Time() : sec_(0.0) {}
  explicit Time(double sec) : sec_(sec) {}
  static Time now() {
    return Time(std::chrono::duration<double>(
                    std::chrono::system_clock::now().time_since_epoch())
                    .count());
  }
  double toSec() const { return sec_; }
  Duration operator-(const Time& other) const {
    return Duration(sec_ - other.sec_);
  }
  bool operator==(const Time& other) const { return sec_ == other.sec_; }

 private:
  double sec_;
};

namespace param {

bool get(const std::string& key, std::string& value);
bool get(const std::string& key, double& value);
bool get(const std::string& key, float& value);
bool get(const std::string& key, int& value);
bool get(const std::string& key, bool& value);
bool get(const std::string& key, std::vector<double>& value);
bool get(const std::string& key, std::vector<std::string>& value);
bool get(const std::string& key, std::vector<int>& value);

}  // namespace param

namespace this_node {
// 与原版一致：参数命名空间前缀。
std::string getName();
}  // namespace this_node

}  // namespace ros

// ===== tf 姿态转换（只支持 yaw，GBP1 的 StateVec 也只有 yaw）=====
inline double gbpYawFromQuaternion(const geometry_msgs::msg::Quaternion& q) {
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y),
                    1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

inline geometry_msgs::msg::Quaternion gbpQuaternionFromYaw(double yaw) {
  geometry_msgs::msg::Quaternion q;
  q.x = 0.0;
  q.y = 0.0;
  q.z = std::sin(0.5 * yaw);
  q.w = std::cos(0.5 * yaw);
  return q;
}

inline geometry_msgs::msg::Pose gbpMakePose(double x, double y, double z,
                                           double yaw) {
  geometry_msgs::msg::Pose pose;
  pose.position.x = x;
  pose.position.y = y;
  pose.position.z = z;
  pose.orientation = gbpQuaternionFromYaw(yaw);
  return pose;
}

// ===== 可视化桩 =====
// 官方实现依赖 ROS1 rviz 插件（gbplanner_rviz）。移植版先把可视化解耦，
// 规划调试通过节点发布的 nav_msgs/Path 与 Marker 完成。
class Visualization {
 public:
  template <typename... Args>
  explicit Visualization(Args&&...) {}
  template <typename... Args>
  void visualizeRobotState(Args&&...) {}
  template <typename... Args>
  void visualizeSensorFOV(Args&&...) {}
  template <typename... Args>
  void visualizeWorkspace(Args&&...) {}
  template <typename... Args>
  void visualizeGeofence(Args&&...) {}
  template <typename... Args>
  void visualizeSampler(Args&&...) {}
  template <typename... Args>
  void visualizeGraph(Args&&...) {}
  template <typename... Args>
  void visualizeFailedEdges(Args&&...) {}
  template <typename... Args>
  void visualizeShortestPaths(Args&&...) {}
  template <typename... Args>
  void visualizeBestPaths(Args&&...) {}
  template <typename... Args>
  void visualizeGlobalGraph(Args&&...) {}
  template <typename... Args>
  void visualizeGlobalPaths(Args&&...) {}
  template <typename... Args>
  void visualizeHomingPaths(Args&&...) {}
  template <typename... Args>
  void visualizeHyperplanes(Args&&...) {}
  template <typename... Args>
  void visualizeRobotStateHistory(Args&&...) {}
  template <typename... Args>
  void visualizeClusteredPaths(Args&&...) {}
  template <typename... Args>
  void visualizeVolumetricGain(Args&&...) {}
  template <typename... Args>
  void visualizeRays(Args&&...) {}
  template <typename... Args>
  void visualizeModPath(Args&&...) {}
  template <typename... Args>
  void visualizeRefPath(Args&&...) {}
  template <typename... Args>
  void visualizePCL(Args&&...) {}
  template <typename... Args>
  void setGlobalFrame(Args&&...) {}
};

#endif  // GBP_COMPAT_H_
