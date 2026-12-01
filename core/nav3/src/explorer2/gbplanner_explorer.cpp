// GBPlanner 1.0 官方外层的 ROS2 移植。
//
// 结构完全对应官方：
//   gbplanner.cpp                    -> gbplanner_ros.{h,cpp}   （规划服务逻辑）
//   planner_control_interface.cpp    -> 本文件                   （10Hz 调度状态机）
//   pci_mav                          -> pci_manager_mav.{h,cpp}  （路径跟踪控制器）
//
// 唯一替换：ROS1 service 调用改成同签名的直接函数调用；消息类型改成 ROS2。
#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <memory>
#include <mutex>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <octomap/OcTree.h>
#include <octomap_msgs/conversions.h>
#include <octomap_msgs/msg/octomap.hpp>
#include <rclcpp/rclcpp.hpp>

#include "compat.h"
#include "gbplanner_ros.h"
#include "pci_manager.h"
#include "pci_manager_mav.h"

namespace explorer {

class PlannerControlInterface {
 public:
  enum struct PlannerTriggerModeType {
    kManual = 0,  // Manually trigger the control interface each time.
    kAuto = 1     // Automatic exploration.
  };

  PlannerControlInterface(rclcpp::Node* node, Gbplanner* planner,
                          std::shared_ptr<PCIManager> pci_manager)
      : node_(node),
        gbplanner_(planner),
        pci_manager_(pci_manager),
        bound_mode_(0),
        trigger_mode_(PlannerTriggerModeType::kManual),
        v_current_(0.0),
        run_en_(false),
        exe_path_en_(true),
        force_forward_(true),
        homing_request_(false),
        pose_is_ready_(false),
        init_request_(false),
        global_request_(false),
        stop_planner_request_(false),
        go_to_waypoint_request_(false),
        frontier_id_(0),
        planner_iteration_(0),
        use_current_state_(true) {}

  bool loadParams() {
    std::string ns = "/planner_control_interface";
    ROS_INFO("Loading: %s", ns.c_str());

    // Required params for robot interface.
    if (!pci_manager_->loadParams(ns)) return false;

    // Other params.
    std::string parse_str;
    ros::param::get(ns + "/trigger_mode", parse_str);
    if (!parse_str.compare("kManual"))
      trigger_mode_ = PlannerTriggerModeType::kManual;
    else if (!parse_str.compare("kAuto"))
      trigger_mode_ = PlannerTriggerModeType::kAuto;
    else {
      trigger_mode_ = PlannerTriggerModeType::kManual;
      ROS_WARN("No trigger mode setting, set it to kManual.");
    }

    if (!ros::param::get(ns + "/world_frame_id", world_frame_id_)) {
      world_frame_id_ = "world";
      ROS_WARN("No world_frame_id setting, set it to: %s.",
               world_frame_id_.c_str());
    }

    // 自动全局规划（模拟官方操作员按 "Run Global"）。
    if (!ros::param::get(ns + "/auto_global_enable", auto_global_enable_)) {
      auto_global_enable_ = true;
    }
    if (!ros::param::get(ns + "/auto_global_stall_time",
                         auto_global_stall_time_)) {
      auto_global_stall_time_ = 15.0;
    }
    if (!ros::param::get(ns + "/auto_global_cooldown",
                         auto_global_cooldown_)) {
      auto_global_cooldown_ = 20.0;
    }
    if (!ros::param::get(ns + "/auto_global_min_new_cells",
                         auto_global_min_new_cells_)) {
      auto_global_min_new_cells_ = 5;
    }

    ROS_INFO("Done.");
    return true;
  }

  bool init() {
    planner_iteration_ = 0;
    homing_request_ = false;
    run_en_ = false;
    exe_path_en_ = true;
    pose_is_ready_ = false;
    bound_mode_ = 0;  // kExtendedBound
    force_forward_ = true;
    init_request_ = false;
    global_request_ = false;
    stop_planner_request_ = false;
    go_to_waypoint_request_ = false;
    global_mode_ = false;
    coverage_initialized_ = false;
    visited_cells_.clear();
    coverage_history_.clear();
    last_new_cell_time_ = 0.0;
    last_coverage_sample_time_ = 0.0;
    last_global_request_time_ = -1e9;
    return pci_manager_->initialize();
  }

  // 官方 run() 主循环（10Hz），由节点定时器驱动。
  void run() {
    if (!pose_is_ready_) {
      ROS_WARN("Waiting for odometry.");
      return;
    }

    const double now_sec = NowSec();
    UpdateCoverage(now_sec);

    // 官方在空路径/服务失败后会 sleep 0.5 s；ROS2 里用时间戳退避，避免 10 Hz 刷屏。
    if (now_sec < planning_backoff_until_) return;

    // 全局路径接近走完 → 回到 kAuto 局部探索。
    if (global_mode_ &&
        (current_path_.empty() || pci_manager_->planAhead())) {
      global_mode_ = false;
      trigger_mode_ = PlannerTriggerModeType::kAuto;
      last_new_cell_time_ = now_sec;
      last_global_request_time_ = now_sec;
      // 重新开始统计 60 s 覆盖窗口，避免刚走完全局路径就再次误判停滞。
      coverage_history_.clear();
      last_coverage_sample_time_ = now_sec;
      ROS_INFO("Global path finished, back to kAuto.");
    }

    // 局部探索停滞 → 模拟官方 "Run Global"，让 GBP 自动挑最优前沿。
    if (!global_mode_ && auto_global_enable_ &&
        trigger_mode_ == PlannerTriggerModeType::kAuto &&
        planner_iteration_ >= 3 &&
        ((now_sec - last_new_cell_time_ > auto_global_stall_time_) ||
         CoverageStalled(now_sec)) &&
        (now_sec - last_global_request_time_ > auto_global_cooldown_)) {
      global_mode_ = true;
      trigger_mode_ = PlannerTriggerModeType::kManual;
      global_request_ = true;
      pci_global_request_params_.id = 0;  // 0 = 自动选择最优前沿
      pci_global_request_params_.not_check_frontier = false;
      pci_global_request_params_.ignore_time = false;
      last_global_request_time_ = now_sec;
      ROS_WARN("Local exploration stalled (%.1f s without new cell, %d new "
               "cells in last 60 s), requesting global frontier.",
               now_sec - last_new_cell_time_, CoverageGrowth(now_sec));
    }

    PCIManager::PCIStatus pci_status = pci_manager_->getStatus();
    if (pci_status == PCIManager::PCIStatus::kReady) {
      // Priority 1: Check if require homing.
      if (homing_request_) {
        homing_request_ = false;
        trigger_mode_ = PlannerTriggerModeType::kManual;  // also unset automode
        ROS_INFO("PlannerControlInterface: Running Homing");
        runHoming(exe_path_en_);
      }  // Priority 2: Check if require initialization step.
      else if (init_request_) {
        init_request_ = false;
        ROS_INFO("PlannerControlInterface: Running Initialization");
        runInitialization();
      }  // Priority 3: Stop.
      else if (stop_planner_request_) {
        stop_planner_request_ = false;
        pci_manager_->goToWaypoint(current_pose_);
      }  // Priority 4: Local Planning.
      else if ((trigger_mode_ == PlannerTriggerModeType::kAuto) || (run_en_)) {
        run_en_ = false;
        ROS_INFO_STREAM(
            "PlannerControlInterface: Running Planner ("
            << std::string(trigger_mode_ == PlannerTriggerModeType::kAuto
                               ? "kAuto"
                               : "kManual")
            << ")");
        runPlanner(exe_path_en_);
      }  // Priority 5: Global Planning.
      else if (global_request_) {
        global_request_ = false;
        ROS_INFO("Request the global planner.");
        runGlobalPlanner(exe_path_en_);
      }  // Priority 6: Go to waypoint.
      else if (go_to_waypoint_request_) {
        go_to_waypoint_request_ = false;
        pci_manager_->goToWaypoint(set_waypoint_);
      }
    } else if (pci_status == PCIManager::PCIStatus::kError) {
      // Reset everything to manual then wait for operator.
      resetPlanner();
    }
  }

  void odometryCallback(const nav_msgs::msg::Odometry& odo) {
    current_pose_.position.x = odo.pose.pose.position.x;
    current_pose_.position.y = odo.pose.pose.position.y;
    current_pose_.position.z = odo.pose.pose.position.z;
    current_pose_.orientation.x = odo.pose.pose.orientation.x;
    current_pose_.orientation.y = odo.pose.pose.orientation.y;
    current_pose_.orientation.z = odo.pose.pose.orientation.z;
    current_pose_.orientation.w = odo.pose.pose.orientation.w;
    pci_manager_->setState(current_pose_);
    gbplanner_->odometryCallback(odo);
    if (!pose_is_ready_) {
      previous_pose_ = current_pose_;
    }
    pose_is_ready_ = true;
  }

  void processPose(const geometry_msgs::msg::Pose& pose) {
    current_pose_.position.x = pose.position.x;
    current_pose_.position.y = pose.position.y;
    current_pose_.position.z = pose.position.z;
    current_pose_.orientation.x = pose.orientation.x;
    current_pose_.orientation.y = pose.orientation.y;
    current_pose_.orientation.z = pose.orientation.z;
    current_pose_.orientation.w = pose.orientation.w;
    pci_manager_->setState(current_pose_);
    gbplanner_->processPose(pose);
    if (!pose_is_ready_) {
      previous_pose_ = current_pose_;
    }
    pose_is_ready_ = true;
  }

  void setInitializeRequest() { init_request_ = true; }

 private:
  struct CoverageSample {
    double t;
    size_t count;
  };

  static double NowSec() {
    return std::chrono::duration<double>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
  }

  // 以 2 m 栅格统计是否进入过新区域，用于判断局部探索是否停滞。
  void UpdateCoverage(double now_sec) {
    if (!coverage_initialized_) {
      coverage_initialized_ = true;
      last_new_cell_time_ = now_sec;
      last_coverage_sample_time_ = now_sec;
    }
    const int cx =
        static_cast<int>(std::floor(current_pose_.position.x / 2.0));
    const int cy =
        static_cast<int>(std::floor(current_pose_.position.y / 2.0));
    if (visited_cells_.insert(std::make_pair(cx, cy)).second) {
      last_new_cell_time_ = now_sec;
    }

    // 每 5 s 记录一次覆盖格数，用于计算最近 60 s 的新增覆盖。
    if (now_sec - last_coverage_sample_time_ >= 5.0) {
      last_coverage_sample_time_ = now_sec;
      coverage_history_.push_back(CoverageSample{now_sec,
                                                 visited_cells_.size()});
      while (!coverage_history_.empty() &&
             coverage_history_.front().t < now_sec - 120.0) {
        coverage_history_.pop_front();
      }
    }
  }

  // 最近 60 s 新增覆盖格数；历史不足时返回 -1。
  int CoverageGrowth(double now_sec) const {
    for (const auto& s : coverage_history_) {
      if (s.t <= now_sec - 60.0) {
        return static_cast<int>(visited_cells_.size() - s.count);
      }
    }
    return -1;
  }

  // 最近 60 s 新增覆盖格数是否低于阈值。
  bool CoverageStalled(double now_sec) const {
    const int grown = CoverageGrowth(now_sec);
    return (grown >= 0) && (grown < auto_global_min_new_cells_);
  }

  void resetPlanner() {
    // Set back to manual mode, and stop all current requests.
    trigger_mode_ = PlannerTriggerModeType::kManual;
    run_en_ = false;
    homing_request_ = false;
    init_request_ = false;
    global_request_ = false;
    go_to_waypoint_request_ = false;
    global_mode_ = false;

    // Remove the last waypoint to prevent the planner starts from that last wp.
    current_path_.clear();
    pci_manager_->setStatus(PCIManager::PCIStatus::kReady);
  }

  void runPlanner(bool exe_path) {
    const int kBBoxLevel = 3;
    bool success = false;
    bool stop = false;

    for (int ind = 0; ind < kBBoxLevel; ++ind) {
      if (stop_planner_request_) return;

      bound_mode_ = ind;
      ROS_INFO("Planning iteration %i", planner_iteration_);

      PlannerSrvRequest req;
      PlannerSrvResponse res;
      req.header.frame_id = world_frame_id_;
      req.bound_mode = bound_mode_;
      req.root_pose = getPoseToStart();

      if (gbplanner_->plannerServiceCallback(req, res)) {
        if (!res.path.empty()) {
          // Execute path.
          if (exe_path) {
            if ((!force_forward_) ||
                (res.status != gbplanner::Rrg::kPathBackward) ||
                (ind == (kBBoxLevel - 1))) {
              if (ind == (kBBoxLevel - 1))
                ROS_WARN(
                    "Using minimum bound, pick the current best one regardless "
                    "the direction.");
              current_path_.clear();
              std::vector<geometry_msgs::msg::Pose> path_to_be_exe;
              PCIManager::ExecutionPathType path_type =
                  PCIManager::ExecutionPathType::kLocalPath;
              if (res.status == gbplanner::Rrg::kPathHoming) {
                // Perform homing step, set back to manual mode, and stop all
                // current requests.
                resetPlanner();
                path_type = PCIManager::ExecutionPathType::kHomingPath;
              }
              v_current_ = pci_manager_->getVelocity(path_type);
              pci_manager_->executePath(res.path, path_to_be_exe, path_type);
              success = true;
              current_path_ = path_to_be_exe;
            } else if (ind < (kBBoxLevel - 1)) {
              ROS_WARN("Attemp to re-plan with smaller bound.");
            }
          }
        } else {
          ROS_WARN_THROTTLE(1, "Planner returned an empty path");
        }
        planner_iteration_++;
        if (success) break;
      } else {
        ROS_WARN_THROTTLE(1, "Planner service failed");
      }
    }

    // 三个 bound 级别都没规划出路径：退避 0.5 s 再试（官方等价行为）。
    if (!success) {
      planning_backoff_until_ = NowSec() + 0.5;
    }

    // Reset default mode again.
    bound_mode_ = 0;
  }

  void runGlobalPlanner(bool exe_path) {
    ROS_INFO("Planning iteration %i", planner_iteration_);
    PlannerGlobalRequest req;
    PlannerGlobalResponse res;
    req.id = pci_global_request_params_.id;
    req.not_check_frontier = pci_global_request_params_.not_check_frontier;
    req.ignore_time = pci_global_request_params_.ignore_time;
    if (gbplanner_->globalPlannerServiceCallback(req, res)) {
      if ((exe_path) && (!res.path.empty())) {
        // Execute path.
        std::vector<geometry_msgs::msg::Pose> path_to_be_exe;
        pci_manager_->executePath(res.path, path_to_be_exe,
                                  PCIManager::ExecutionPathType::kGlobalPath);
        current_path_ = path_to_be_exe;
      } else {
        ROS_WARN_THROTTLE(1, "Will not execute the path.");
      }
      planner_iteration_++;
    } else {
      ROS_WARN_THROTTLE(1, "Planner service failed");
    }
  }

  void runHoming(bool exe_path) {
    ROS_WARN("Start homing ...");
    PlannerHomingRequest req;
    PlannerHomingResponse res;
    req.header.frame_id = world_frame_id_;
    if (gbplanner_->homingServiceCallback(req, res)) {
      if (!res.path.empty()) {
        if (exe_path) {
          std::vector<geometry_msgs::msg::Pose> path_to_be_exe;
          pci_manager_->executePath(res.path, path_to_be_exe,
                                    PCIManager::ExecutionPathType::kHomingPath);
          current_path_ = path_to_be_exe;
        }
      } else {
        ROS_WARN_THROTTLE(1, "Planner Homing returned an empty path");
      }
    } else {
      ROS_WARN_THROTTLE(1, "Planner Homing service failed");
    }
    planner_iteration_++;
  }

  void runInitialization() {
    ROS_WARN("Start initialization ...");
    pci_manager_->initMotion();
  }

  geometry_msgs::msg::Pose getPoseToStart() {
    geometry_msgs::msg::Pose ret;
    // use current state as default
    ret.position.x = 0.0;
    ret.position.y = 0.0;
    ret.position.z = 0.0;
    ret.orientation.x = 0.0;
    ret.orientation.y = 0.0;
    ret.orientation.z = 0.0;
    ret.orientation.w = 1.0;

    // Use the last waypoint as a starting pose if required to plan ahead
    if (pci_manager_->planAhead() && (current_path_.size()))
      ret = current_path_.back();
    return ret;
  }

 private:
  rclcpp::Node* node_;
  Gbplanner* gbplanner_;

  std::shared_ptr<PCIManager> pci_manager_;
  uint8_t bound_mode_;
  PlannerTriggerModeType trigger_mode_;
  double v_current_;
  bool run_en_;
  bool exe_path_en_;
  bool force_forward_;
  bool homing_request_;
  bool pose_is_ready_;
  bool init_request_;
  bool global_request_;
  bool stop_planner_request_;

  geometry_msgs::msg::Pose set_waypoint_;
  bool go_to_waypoint_request_;

  PlannerGlobalRequest pci_global_request_params_;
  int frontier_id_;

  // Current following path.
  std::vector<geometry_msgs::msg::Pose> current_path_;

  int planner_iteration_;
  geometry_msgs::msg::Pose current_pose_;
  geometry_msgs::msg::Pose previous_pose_;
  std::string world_frame_id_;

  bool use_current_state_;

  // 自动全局规划（模拟官方手动 "Run Global"）
  bool auto_global_enable_{true};
  double auto_global_stall_time_{15.0};
  double auto_global_cooldown_{20.0};
  bool global_mode_{false};
  bool coverage_initialized_{false};
  std::set<std::pair<int, int>> visited_cells_;
  std::deque<CoverageSample> coverage_history_;
  double last_new_cell_time_{0.0};
  double last_coverage_sample_time_{0.0};
  double last_global_request_time_{-1e9};
  int auto_global_min_new_cells_{10};
  double planning_backoff_until_{0.0};
};

}  // namespace explorer

// ===== ROS2 节点：输入 /Odometry + /octomap_binary，输出 /target_pose =====
class GbplannerExplorer : public rclcpp::Node {
 public:
  GbplannerExplorer() : Node("gbplanner_explorer") {
    frame_ = declare_parameter<std::string>("tf_frame", "camera_init");
    odom_topic_ = declare_parameter<std::string>("odom_topic", "/Odometry");
    map_topic_ = declare_parameter<std::string>("map_topic", "/octomap_binary");
    target_topic_ =
        declare_parameter<std::string>("target_topic", "/target_pose");
    map_parse_period_ = declare_parameter<double>("map_parse_period", 0.5);
    std::string config_file = declare_parameter<std::string>("config_file", "");
    if (config_file.empty()) {
      config_file = ament_index_cpp::get_package_share_directory("nav3") +
                    "/config/gbplanner.yaml";
    }
    if (!gbp::loadParamFile(config_file)) {
      throw std::runtime_error("无法加载 GBPlanner 参数文件: " + config_file);
    }

    gbplanner_ = std::make_unique<explorer::Gbplanner>(this);
    pci_manager_ = std::make_shared<explorer::PCIManagerMav>(this, target_topic_,
                                                            frame_);
    pci_ = std::make_unique<explorer::PlannerControlInterface>(
        this, gbplanner_.get(), pci_manager_);
    if (!pci_->loadParams()) {
      throw std::runtime_error("PCI 参数不完整，请检查 " + config_file);
    }
    if (!pci_->init()) {
      throw std::runtime_error("PCI 初始化失败");
    }

    const auto sub_group =
        create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    rclcpp::SubscriptionOptions sub_opt;
    sub_opt.callback_group = sub_group;

    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        odom_topic_, rclcpp::QoS(50),
        std::bind(&GbplannerExplorer::odomCallback, this,
                  std::placeholders::_1),
        sub_opt);

    // 官方 PCI 主循环 10Hz。
    run_timer_ = create_wall_timer(std::chrono::milliseconds(100), [this]() {
      pci_->run();
    });

    if (!ros::param::get("/planner_control_interface/init_motion_enable",
                         init_motion_enable_)) {
      init_motion_enable_ = false;
      RCLCPP_WARN(get_logger(), "No init_motion_enable setting, set it to false.");
    }
    if (init_motion_enable_) {
      pci_->setInitializeRequest();
    }

    RCLCPP_INFO(get_logger(), "GBPlanner(官方算法) 已加载参数: %s",
                config_file.c_str());
  }

 private:
  void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg) {
    pci_->odometryCallback(*msg);
  }

  std::string frame_;
  std::string odom_topic_;
  std::string map_topic_;
  std::string target_topic_;
  double map_parse_period_{0.5};
  bool init_motion_enable_{true};
  std::unique_ptr<explorer::Gbplanner> gbplanner_;
  std::shared_ptr<explorer::PCIManagerMav> pci_manager_;
  std::unique_ptr<explorer::PlannerControlInterface> pci_;

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::TimerBase::SharedPtr run_timer_;
  rclcpp::CallbackGroup::SharedPtr rrg_timer_group_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<GbplannerExplorer>();
    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node);
    executor.spin();
  } catch (const std::exception& e) {
    RCLCPP_FATAL(rclcpp::get_logger("gbplanner"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
