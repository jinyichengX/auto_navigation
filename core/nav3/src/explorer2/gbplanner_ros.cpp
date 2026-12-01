#include "gbplanner_ros.h"

namespace explorer {

// 与官方 gbplanner.cpp 一一对应，仅去掉 ROS1 服务注册。
Gbplanner::Gbplanner(rclcpp::Node* node) {
  planner_status_ = Gbplanner::PlannerStatus::NOT_READY;

  rrg_ = new gbplanner::Rrg(node);
  if (!(rrg_->loadParams())) {
    ROS_ERROR("Could not load all required parameters. Shutdown ROS node.");
  }
  planner_status_ = Gbplanner::PlannerStatus::READY;
}

bool Gbplanner::loadParams() { return rrg_ != nullptr; }

bool Gbplanner::plannerServiceCallback(PlannerSrvRequest& req,
                                       PlannerSrvResponse& res) {
  // Extract setting from the request.
  rrg_->setGlobalFrame(req.header.frame_id);
  rrg_->setBoundMode(static_cast<explorer::BoundModeType>(req.bound_mode));
  rrg_->setRootStateForPlanning(req.root_pose);

  // Start the planner.
  res.path.clear();
  if (getPlannerStatus() == Gbplanner::PlannerStatus::NOT_READY) {
    ROS_WARN("The planner is not ready.");
    return false;
  }

  rrg_->reset();
  gbplanner::Rrg::GraphStatus status = rrg_->buildGraph();
  switch (status) {
    case gbplanner::Rrg::GraphStatus::OK:
      break;
    case gbplanner::Rrg::GraphStatus::ERR_KDTREE:
      ROS_WARN("[PLANNER_ERROR] An issue occurred with kdtree data.");
      break;
    case gbplanner::Rrg::GraphStatus::ERR_NO_FEASIBLE_PATH:
      ROS_WARN("[PLANNER_ERROR] No feasible path was found.");
  }

  if (status == gbplanner::Rrg::GraphStatus::OK) {
    status = rrg_->evaluateGraph();
    switch (status) {
      case gbplanner::Rrg::GraphStatus::OK:
        break;
      case gbplanner::Rrg::GraphStatus::NO_GAIN:
        ROS_WARN("[PLANNER_ERROR] No positive gain was found.");
        break;
    }
  }

  if (status == gbplanner::Rrg::GraphStatus::OK) {
    res.path = rrg_->getBestPath(req.header.frame_id, res.status);
  }
  return true;
}

bool Gbplanner::homingServiceCallback(PlannerHomingRequest& req,
                                      PlannerHomingResponse& res) {
  res.path.clear();
  if (getPlannerStatus() == Gbplanner::PlannerStatus::NOT_READY) {
    ROS_WARN("The planner is not ready.");
    return false;
  }
  res.path = rrg_->getHomingPath(req.header.frame_id);
  return true;
}

bool Gbplanner::globalPlannerServiceCallback(PlannerGlobalRequest& req,
                                             PlannerGlobalResponse& res) {
  res.path.clear();
  if (getPlannerStatus() == Gbplanner::PlannerStatus::NOT_READY) {
    ROS_WARN("The planner is not ready.");
    return false;
  }
  res.path = rrg_->runGlobalPlanner(req.id, req.not_check_frontier,
                                    req.ignore_time);
  return true;
}

bool Gbplanner::setHomingPosServiceCallback() {
  if (getPlannerStatus() == Gbplanner::PlannerStatus::NOT_READY) {
    ROS_WARN("The planner is not ready.");
    return false;
  }
  return rrg_->setHomingPos();
}

bool Gbplanner::setGlobalBound(gbplanner::PlanningBound& bound,
                               bool reset_to_default) {
  return rrg_->setGlobalBound(bound, reset_to_default);
}

bool Gbplanner::setExpMode(int mode) { return rrg_->setExpMode(mode); }

void Gbplanner::poseCallback(const geometry_msgs::msg::Pose& pose) {
  processPose(pose);
}

void Gbplanner::processPose(const geometry_msgs::msg::Pose& pose) {
  StateVec state;
  state[0] = pose.position.x;
  state[1] = pose.position.y;
  state[2] = pose.position.z;
  state[3] = gbpYawFromQuaternion(pose.orientation);
  rrg_->setState(state);
}

void Gbplanner::odometryCallback(const nav_msgs::msg::Odometry& odo) {
  StateVec state;
  state[0] = odo.pose.pose.position.x;
  state[1] = odo.pose.pose.position.y;
  state[2] = odo.pose.pose.position.z;
  state[3] = gbpYawFromQuaternion(odo.pose.pose.orientation);
  rrg_->setState(state);
}

Gbplanner::PlannerStatus Gbplanner::getPlannerStatus() {
  if (planner_status_ == Gbplanner::PlannerStatus::READY)
    return Gbplanner::PlannerStatus::READY;
  return Gbplanner::PlannerStatus::READY;
}

}  // namespace explorer
