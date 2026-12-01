#ifndef PCI_MANAGER_MAV_H_
#define PCI_MANAGER_MAV_H_

// 官方外部包 pci_mav 的替代实现：同样的接口与参数名，
// 负责把规划路径按 v_max 逐点跟踪，并发布到 /target_pose。
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rclcpp/rclcpp.hpp>

#include "pci_manager.h"

namespace explorer {

class PCIManagerMav : public PCIManager {
 public:
  PCIManagerMav(rclcpp::Node* node, const std::string& target_topic,
                const std::string& frame_id);

  bool loadParams(const std::string ns) override;
  bool initialize() override;
  bool initMotion() override;

  bool goToWaypoint(geometry_msgs::msg::Pose& pose) override;

  bool executePath(const std::vector<geometry_msgs::msg::Pose>& path,
                   std::vector<geometry_msgs::msg::Pose>& modified_path,
                   ExecutionPathType path_type) override;

  void setState(const geometry_msgs::msg::Pose& pose) override;
  void setVelocity(double v) override;
  bool planAhead() override;
  void allocateYawAlongPath(
      std::vector<geometry_msgs::msg::Pose>& path) const override;
  void allocateYawAlongFistSegment(
      std::vector<geometry_msgs::msg::Pose>& path) const override;
  double getVelocity(ExecutionPathType path_type) override;

 private:
  void controlLoop();
  void publishTarget(const geometry_msgs::msg::Pose& pose);
  double pathRemainingLength() const;

  rclcpp::Node* node_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr target_pub_;
  rclcpp::TimerBase::SharedPtr control_timer_;
  rclcpp::CallbackGroup::SharedPtr control_group_;
  std::string frame_id_;

  // 官方 pci 参数。
  RunModeType run_mode_;
  bool init_motion_enable_;
  double planner_trigger_lead_time_;
  bool smooth_heading_enable_;
  double z_takeoff_;
  double z_drop_;
  double x_forward_;
  double v_max_;
  double v_init_max_;
  double v_homing_max_;
  double yaw_rate_max_;
  double dt_;

  mutable std::mutex mutex_;
  std::vector<geometry_msgs::msg::Pose> current_path_;
  size_t path_index_{0};
  Eigen::Vector3d setpoint_{Eigen::Vector3d::Zero()};
  bool setpoint_valid_{false};
  double current_vel_{1.0};
  bool init_motion_running_{false};
};

}  // namespace explorer

#endif  // PCI_MANAGER_MAV_H_
