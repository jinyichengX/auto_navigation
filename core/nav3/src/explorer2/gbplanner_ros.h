#ifndef GBPLANNER_ROS_H_
#define GBPLANNER_ROS_H_

// 官方 gbplanner.cpp 的 ROS2 移植：
// 只把 ROS1 的 service/subscribe 外壳换成直接函数调用，内部逻辑与变量名保持一致。
#include <memory>
#include <string>
#include <vector>

#include <geometry_msgs/msg/pose.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/header.hpp>

#include "compat.h"
#include "params.h"
#include "rrg.h"

namespace explorer {

// 官方 planner_msgs/planner_srv 的等价结构（ROS2 无该消息包）。
struct PlannerSrvRequest {
  std_msgs::msg::Header header;
  uint8_t bound_mode{0};
  geometry_msgs::msg::Pose root_pose;
};
struct PlannerSrvResponse {
  std::vector<geometry_msgs::msg::Pose> path;
  int status{0};
};
struct PlannerHomingRequest {
  std_msgs::msg::Header header;
};
struct PlannerHomingResponse {
  std::vector<geometry_msgs::msg::Pose> path;
};
struct PlannerGlobalRequest {
  int id{0};
  bool not_check_frontier{false};
  bool ignore_time{false};
};
struct PlannerGlobalResponse {
  std::vector<geometry_msgs::msg::Pose> path;
};

class Gbplanner {
 public:
  enum PlannerStatus { NOT_READY = 0, READY };
  enum PlanningState { kNull = 0, kStart, kBoxClearance, kExploration, kStop };
  Gbplanner(rclcpp::Node* node);

  gbplanner::Rrg* rrg() { return rrg_; }
  bool loadParams();

  bool plannerServiceCallback(PlannerSrvRequest& req,
                              PlannerSrvResponse& res);
  bool homingServiceCallback(PlannerHomingRequest& req,
                             PlannerHomingResponse& res);
  bool setHomingPosServiceCallback();
  bool globalPlannerServiceCallback(PlannerGlobalRequest& req,
                                    PlannerGlobalResponse& res);
  bool setGlobalBound(gbplanner::PlanningBound& bound, bool reset_to_default);
  bool setExpMode(int mode);

  void odometryCallback(const nav_msgs::msg::Odometry& odo);
  void poseCallback(const geometry_msgs::msg::Pose& pose);
  void processPose(const geometry_msgs::msg::Pose& pose);
  Gbplanner::PlannerStatus getPlannerStatus();

 private:
  gbplanner::Rrg* rrg_;
  PlannerStatus planner_status_;
  PlanningState planning_state_;
};

}  // namespace explorer

#endif  // GBPLANNER_ROS_H_
