#include "pci_manager_mav.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <thread>

#include "compat.h"

namespace explorer {

namespace {
Eigen::Vector3d poseToEigen(const geometry_msgs::msg::Pose& p) {
  return Eigen::Vector3d(p.position.x, p.position.y, p.position.z);
}
}  // namespace

PCIManagerMav::PCIManagerMav(rclcpp::Node* node,
                             const std::string& target_topic,
                             const std::string& frame_id)
    : node_(node), frame_id_(frame_id) {
  target_pub_ =
      node_->create_publisher<geometry_msgs::msg::PoseStamped>(
          target_topic, rclcpp::QoS(10));
}

bool PCIManagerMav::loadParams(const std::string ns) {
  ROS_INFO("Loading: %s", ns.c_str());
  std::string parse_str;

  parse_str = "";
  ros::param::get(ns + "/run_mode", parse_str);
  if (!parse_str.compare("kSim"))
    run_mode_ = RunModeType::kSim;
  else if (!parse_str.compare("kReal"))
    run_mode_ = RunModeType::kReal;
  else {
    run_mode_ = RunModeType::kSim;
    ROS_WARN("No run_mode setting, set it to kSim.");
  }

  if (!ros::param::get(ns + "/init_motion_enable", init_motion_enable_)) {
    init_motion_enable_ = false;
    ROS_WARN("No init_motion_enable setting, set it to false.");
  }
  if (!ros::param::get(ns + "/planner_trigger_lead_time",
                       planner_trigger_lead_time_)) {
    planner_trigger_lead_time_ = 1.5;
    ROS_WARN("No planner_trigger_lead_time setting, set it to 1.5.");
  }
  if (!ros::param::get(ns + "/smooth_heading_enable",
                       smooth_heading_enable_)) {
    smooth_heading_enable_ = true;
    ROS_WARN("No smooth_heading_enable setting, set it to true.");
  }
  if (!ros::param::get(ns + "/init_motion/z_takeoff", z_takeoff_)) {
    z_takeoff_ = 2.0;
    ROS_WARN("Param is not set: %s. Default: %f", (ns + "/init_motion/z_takeoff").c_str(), z_takeoff_);
  }
  if (!ros::param::get(ns + "/init_motion/z_drop", z_drop_)) {
    z_drop_ = 0.5;
    ROS_WARN("Param is not set: %s. Default: %f", (ns + "/init_motion/z_drop").c_str(), z_drop_);
  }
  if (!ros::param::get(ns + "/init_motion/x_forward", x_forward_)) {
    x_forward_ = 3.0;
    ROS_WARN("Param is not set: %s. Default: %f", (ns + "/init_motion/x_forward").c_str(), x_forward_);
  }
  if (!ros::param::get(ns + "/RobotDynamics/v_max", v_max_)) {
    v_max_ = 1.0;
    ROS_WARN("Param is not set: %s. Default: %f", (ns + "/RobotDynamics/v_max").c_str(), v_max_);
  }
  if (!ros::param::get(ns + "/RobotDynamics/v_init_max", v_init_max_)) {
    v_init_max_ = 0.5;
    ROS_WARN("Param is not set: %s. Default: %f", (ns + "/RobotDynamics/v_init_max").c_str(), v_init_max_);
  }
  if (!ros::param::get(ns + "/RobotDynamics/v_homing_max", v_homing_max_)) {
    v_homing_max_ = 1.5;
    ROS_WARN("Param is not set: %s. Default: %f", (ns + "/RobotDynamics/v_homing_max").c_str(), v_homing_max_);
  }
  if (!ros::param::get(ns + "/RobotDynamics/yaw_rate_max", yaw_rate_max_)) {
    yaw_rate_max_ = 0.1;
    ROS_WARN("Param is not set: %s. Default: %f", (ns + "/RobotDynamics/yaw_rate_max").c_str(), yaw_rate_max_);
  }
  if (!ros::param::get(ns + "/RobotDynamics/dt", dt_)) {
    dt_ = 0.05;
    ROS_WARN("Param is not set: %s. Default: %f", (ns + "/RobotDynamics/dt").c_str(), dt_);
  }
  current_vel_ = v_max_;

  // 控制器线程：与 pci_mav 一样按 RobotDynamics/dt 跟踪路径。
  // 独立 callback group，保证规划阻塞时仍持续发布 setpoint。
  control_group_ =
      node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  control_timer_ = node_->create_wall_timer(
      std::chrono::duration<double>(dt_),
      std::bind(&PCIManagerMav::controlLoop, this), control_group_);

  ROS_INFO("Done.");
  return true;
}

bool PCIManagerMav::initialize() {
  publishTarget(current_pose_);
  pci_status_ = PCIStatus::kReady;
  return true;
}

bool PCIManagerMav::initMotion() {
  if (!init_motion_enable_) return true;
  init_motion_running_ = true;

  ROS_INFO("Init motion: takeoff %.2f m, forward %.2f m.", z_takeoff_,
           x_forward_);
  const Eigen::Vector3d p0 = poseToEigen(current_pose_);
  const auto wait_reach = [this](const geometry_msgs::msg::Pose& target_msg,
                                 const Eigen::Vector3d& target,
                                 double timeout) {
    const auto t0 = std::chrono::steady_clock::now();
    while (rclcpp::ok() &&
           std::chrono::duration<double>(std::chrono::steady_clock::now() - t0)
                   .count() < timeout) {
      publishTarget(target_msg);
      if ((poseToEigen(current_pose_) - target).norm() < 0.3) return true;
      std::this_thread::sleep_for(std::chrono::duration<double>(dt_));
    }
    return false;
  };

  const Eigen::Vector3d p_takeoff =
      p0 + Eigen::Vector3d(0.0, 0.0, z_takeoff_);
  geometry_msgs::msg::Pose target_msg = current_pose_;
  target_msg.position.x = p_takeoff.x();
  target_msg.position.y = p_takeoff.y();
  target_msg.position.z = p_takeoff.z();
  publishTarget(target_msg);
  if (!wait_reach(target_msg, p_takeoff, 30.0))
    ROS_WARN("Init motion: takeoff timeout.");

  const Eigen::Vector3d p_forward =
      p_takeoff + Eigen::Vector3d(x_forward_, 0.0, 0.0);
  target_msg.position.x = p_forward.x();
  target_msg.position.y = p_forward.y();
  target_msg.position.z = p_forward.z();
  publishTarget(target_msg);
  if (!wait_reach(target_msg, p_forward, 30.0))
    ROS_WARN("Init motion: forward timeout.");

  // 官方 init_motion 的 z_drop 在 pci_mav 内部使用，这里仅保留参数。
  (void)z_drop_;
  init_motion_running_ = false;
  return true;
}

bool PCIManagerMav::goToWaypoint(geometry_msgs::msg::Pose& pose) {
  std::lock_guard<std::mutex> lock(mutex_);
  current_path_.clear();
  current_path_.push_back(pose);
  path_index_ = 0;
  setpoint_ = poseToEigen(current_pose_);
  setpoint_valid_ = true;
  current_vel_ = getVelocity(ExecutionPathType::kManualPath);
  publishTarget(pose);
  return true;
}

bool PCIManagerMav::executePath(
    const std::vector<geometry_msgs::msg::Pose>& path,
    std::vector<geometry_msgs::msg::Pose>& modified_path,
    ExecutionPathType path_type) {
  modified_path = path;
  if (modified_path.empty()) {
    ROS_WARN("PCI: empty path is passed in.");
    return false;
  }

  if (smooth_heading_enable_)
    allocateYawAlongPath(modified_path);
  else
    allocateYawAlongFistSegment(modified_path);

  std::lock_guard<std::mutex> lock(mutex_);
  current_path_ = modified_path;
  current_vel_ = getVelocity(path_type);

  // 保持 setpoint 连续：规划以当前机体位置为根，若每次重规划都把 setpoint 拉回机体，
  // 位置控制器永远建立不起速度（实测每 1.2 s 回退约 1 m，前进与回退互相抵消）。
  // 这里把索引对齐到距离现有 setpoint 最近的新航点，让参考点沿新路径继续前进。
  if (!setpoint_valid_) {
    setpoint_ = poseToEigen(current_pose_);
    setpoint_valid_ = true;
    path_index_ = 0;
  } else if (current_path_.size() < 2) {
    path_index_ = 0;
  } else {
    // 把现有 setpoint 投影到新路径折线上，从投影点之后继续，避免在稀疏航点之间来回跳。
    size_t best_seg = 0;
    double best_d = std::numeric_limits<double>::max();
    Eigen::Vector3d best_pt = setpoint_;
    for (size_t i = 0; i + 1 < current_path_.size(); ++i) {
      const Eigen::Vector3d a = poseToEigen(current_path_[i]);
      const Eigen::Vector3d b = poseToEigen(current_path_[i + 1]);
      const Eigen::Vector3d ab = b - a;
      const double ab2 = ab.squaredNorm();
      const double t = ab2 > 1e-9
                           ? std::min(1.0, std::max(0.0, (setpoint_ - a).dot(ab) / ab2))
                           : 0.0;
      const Eigen::Vector3d p = a + t * ab;
      const double d = (p - setpoint_).norm();
      if (d < best_d) {
        best_d = d;
        best_seg = i;
        best_pt = p;
      }
    }
    // 新路径离参考点太远（例如全局规划/返航）时回退到机体位置重新开始。
    if (best_d > 3.0) {
      setpoint_ = poseToEigen(current_pose_);
      path_index_ = 0;
    } else {
      setpoint_ = best_pt;
      path_index_ = best_seg + 1;
    }
  }
  return true;
}

void PCIManagerMav::setState(const geometry_msgs::msg::Pose& pose) {
  std::lock_guard<std::mutex> lock(mutex_);
  current_pose_ = pose;
}

void PCIManagerMav::setVelocity(double v) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (v > 0.0) {
    v_max_ = v;
    current_vel_ = v;
  }
}

bool PCIManagerMav::planAhead() {
  std::lock_guard<std::mutex> lock(mutex_);
  if (current_path_.empty()) return false;
  return pathRemainingLength() < planner_trigger_lead_time_ * current_vel_;
}

void PCIManagerMav::allocateYawAlongPath(
    std::vector<geometry_msgs::msg::Pose>& path) const {
  // GBP 规划出的路径已按切向设置 yaw，这里保持官方"固定根节点朝向"的语义。
  (void)path;
}

void PCIManagerMav::allocateYawAlongFistSegment(
    std::vector<geometry_msgs::msg::Pose>& path) const {
  if (path.size() < 2) return;
  const double yaw = std::atan2(path[1].position.y - path[0].position.y,
                                path[1].position.x - path[0].position.x);
  for (auto& p : path) p.orientation = gbpQuaternionFromYaw(yaw);
}

double PCIManagerMav::getVelocity(ExecutionPathType path_type) {
  switch (path_type) {
    case ExecutionPathType::kHomingPath:
      return v_homing_max_;
    case ExecutionPathType::kManualPath:
      return v_init_max_;
    case ExecutionPathType::kLocalPath:
    case ExecutionPathType::kGlobalPath:
    case ExecutionPathType::kNarrowEnvPath:
    default:
      return v_max_;
  }
}

double PCIManagerMav::pathRemainingLength() const {
  if (current_path_.empty() || path_index_ >= current_path_.size()) return 0.0;
  double len = 0.0;
  Eigen::Vector3d prev = poseToEigen(current_pose_);
  for (size_t i = path_index_; i < current_path_.size(); ++i) {
    const Eigen::Vector3d cur = poseToEigen(current_path_[i]);
    len += (cur - prev).norm();
    prev = cur;
  }
  return len;
}

void PCIManagerMav::controlLoop() {
  std::lock_guard<std::mutex> lock(mutex_);
  if (init_motion_running_) return;  // initMotion 自己发布目标
  if (current_path_.empty() || path_index_ >= current_path_.size()) {
    publishTarget(current_pose_);
    return;
  }

  const auto& wp = current_path_[path_index_];
  const Eigen::Vector3d target = poseToEigen(wp);
  const Eigen::Vector3d dir = target - setpoint_;
  const double dist = dir.norm();
  const double step = std::max(1e-3, current_vel_ * dt_);

  if (dist <= step) {
    setpoint_ = target;
    ++path_index_;
  } else {
    setpoint_ += dir * (step / dist);
  }

  geometry_msgs::msg::Pose out = wp;
  out.position.x = setpoint_.x();
  out.position.y = setpoint_.y();
  out.position.z = setpoint_.z();
  publishTarget(out);
}

void PCIManagerMav::publishTarget(const geometry_msgs::msg::Pose& pose) {
  geometry_msgs::msg::PoseStamped msg;
  msg.header.frame_id = frame_id_;
  msg.header.stamp = node_->now();
  msg.pose = pose;
  target_pub_->publish(msg);
}

}  // namespace explorer
