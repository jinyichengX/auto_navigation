#ifndef RRG_H_
#define RRG_H_

#include <fstream>
#include <iostream>
#include <mutex>
#include <unordered_map>
#include <Eigen/Dense>

#include <geometry_msgs/msg/polygon.hpp>
#include <geometry_msgs/msg/polygon_stamped.hpp>
#include "kdtree.h"

#include "geofence_manager.h"
#include "graph.h"
#include "graph_manager.h"
#include "map_manager.h"
#include "params.h"
#include "random_sampler.h"
#include "rrg_base.h"
#include <sensor_msgs/msg/point_cloud2.hpp>

#include "trajectory.h"
#include "map_manager_octomap.h"

namespace explorer {
namespace gbplanner {

// 对应官方 planner_msgs/PlanningBound：只保留算法用到的字段。
struct PlanningBound {
  geometry_msgs::msg::Point min_val;
  geometry_msgs::msg::Point max_val;
  bool use_z_val = false;
};

/* Keep tracking state of the robot every T seconds.
 * This is useful for the global planner
 */
class RobotStateHistory {
 public:
  RobotStateHistory();
  void addState(StateVec* s);
  bool getNearestState(const StateVec* state, StateVec** s_res);
  bool getNearestStateInRange(const StateVec* state, double range,
                              StateVec** s_res);
  bool getNearestStates(const StateVec* state, double range,
                        std::vector<StateVec*>* s_res);
  void reset();
  std::vector<StateVec*> state_hist_;

 private:
  // Kd-tree for nearest neigbor lookup.
  kdtree* kd_tree_;
};

class Rrg {
 public:
  enum GraphStatus {
    OK = 0,                // Everything is OK.
    ERR_KDTREE,            // Could not search nearest neigbors from kdtree.
    ERR_NO_FEASIBLE_PATH,  // Could not find any path.
    NO_GAIN,               // No non-zero gain found.
    NOT_OK,                // Any other errors.
  };

  // 对应官方 planner_msgs/planner_srv Response 的状态码。
  enum PathStatus {
    kPathOK = 0,
    kPathHoming = 1,
    kPathForward = 2,
    kPathBackward = 3,
  };

  explicit Rrg(rclcpp::Node* node);

  // Initialize the graph to start a new planning session.
  void reset();

  // Clear out old vertices from previous session.
  void clear();

  // Sample points and construct a graph.
  GraphStatus buildGraph();

  // Check collision free and extend graph with this new vertex.
  void expandGraph(std::shared_ptr<GraphManager> graph_manager,
                   StateVec& new_state, ExpandGraphReport& rep,
                   bool allow_short_edge = false);

  // Expand the tree for RRT* algorithm.
  void expandTreeStar(std::shared_ptr<GraphManager> graph_manager,
                      StateVec& new_state, ExpandGraphReport& rep);

  // Add edges only from this vertex with collision checking.
  void expandGraphEdges(std::shared_ptr<GraphManager> graph_manager,
                        Vertex* new_vertex, ExpandGraphReport& rep);

  // Add egdes without collision checking
  void expandGraphEdgesBlindly(std::shared_ptr<GraphManager> graph_manager,
                               Vertex* new_vertex, double radius,
                               ExpandGraphReport& rep);

  // Compute exploration gain for each vertex in the graph/tree.
  void computeExplorationGain(bool only_leaf_vertices = false);

  // Evaluate gains of all vertices and find the best path[s].
  GraphStatus evaluateGraph();

  // Search for a feasible path to go from a src to a tgt.
  bool search(geometry_msgs::msg::Pose source_pose, geometry_msgs::msg::Pose target_pose,
              bool use_current_state,
              std::vector<geometry_msgs::msg::Pose>& path_ret);

  /* A naive approach (build a graph and find shortest path)
   * to search for a path to connect two arbitrary states in the map.
   * This is not a mature feature, for testing only.
   */
  ConnectStatus findPathToConnect(StateVec& source, StateVec& target,
                                  std::shared_ptr<GraphManager> graph_manager,
                                  RandomSamplingParams& params,
                                  int& final_target_id,
                                  std::vector<geometry_msgs::msg::Pose>& path_ret);

  // Trigger global planner.
  std::vector<geometry_msgs::msg::Pose> runGlobalPlanner(int vertex_id,
                                                    bool not_check_frontier,
                                                    bool ignore_time);

  // Modify P0-P1 to center of the free corridor given surrounding obstacle PCL.
  bool modifyPath(pcl::PointCloud<pcl::PointXYZ>* obstacle_pcl,
                  Eigen::Vector3d& p0, Eigen::Vector3d& p1,
                  Eigen::Vector3d& p1_mod);

  // Improve any collision free path.
  bool improveFreePath(const std::vector<geometry_msgs::msg::Pose>& path_orig,
                       std::vector<geometry_msgs::msg::Pose>& path_mod);

  // Return the best path calculated from the planner.
  std::vector<geometry_msgs::msg::Pose> getBestPath(std::string tgt_frame,
                                               int& status);

  // Search for the homing path from the current state.
  std::vector<geometry_msgs::msg::Pose> searchHomingPath(std::string tgt_frame,
                                                    const StateVec& cur_state);

  // Get the homing path calculated by the planner.
  std::vector<geometry_msgs::msg::Pose> getHomingPath(std::string tgt_frame);

  // Set current position as homing location.
  bool setHomingPos();

  // Set the root state for local planning (not necessary the current state).
  void setRootStateForPlanning(const geometry_msgs::msg::Pose& root_pose);

  // Set the remaining flight time estimated from battery's status.
  void setTimeRemaining(double t) { current_battery_time_remaining_ = t; }

  // Allow to change the global bound online.
  bool setGlobalBound(PlanningBound& bound, bool reset_to_default = false);

  // Return the current global bound.
  void getGlobalBound(PlanningBound& bound);

  // Set the Exploration mode.
  bool setExpMode(int mode);

  // Add geofence areas to limit the exploration space.
  void addGeofenceAreas(const geometry_msgs::msg::PolygonStamped& polygon_msgs);

  // Set the current robot's state (e.g. from odometry msg).
  void setState(StateVec& state);

  // Set the bound mode for collision checking.
  void setBoundMode(explorer::BoundModeType bmode);

  // Set the global frame name if it is not "world" (e.g. map).
  void setGlobalFrame(std::string frame_id);

  // Load parameters from the yaml file for the planner.
  bool loadParams();

  // Initialize some variables for later use right after loading parameters.
  void initializeParams();

 private:
  // Randomly sample a vertex from a predefined PDF, used for the local planner.
  bool sampleVertex(StateVec& state);

  // Sample a vertex from a sampler, for others rather than the local planner.
  bool sampleVertex(RandomSampler& random_sampler, StateVec& root_state,
                    StateVec& sampled_state);

  // Volumetric gain calculation using ray casting model.
  void computeVolumetricGainRayModel(StateVec& state, VolumetricGain& vgain,
                                     bool vis_en = false);

  // Volumetric gain calculation without bound checking.
  void computeVolumetricGainRayModelNoBound(StateVec& state,
                                            VolumetricGain& vgain);

  // Volumetric gain calculation, slower than computeVolumetricGainRayModel.
  void computeVolumetricGain(StateVec& state, VolumetricGain& vgain,
                             bool vis_en = false);

  // Correct heading yaw angle following the tangent of each segment.
  void correctYaw();

  // Add frontiers to the global graph.
  void addFrontiers(int best_vertex_id);

  // Add a collision-free path to a graph.
  bool addRefPathToGraph(const std::shared_ptr<GraphManager> graph_manager,
                         const std::vector<Vertex*>& vertices);

  // Another instance to add a collision-free path to a graph.
  bool addRefPathToGraph(const std::shared_ptr<GraphManager> graph_manager,
                         const std::vector<geometry_msgs::msg::Pose>& path);

  // Try to add this state to a graph.
  bool connectStateToGraph(std::shared_ptr<GraphManager> graph,
                           StateVec& cur_state, Vertex*& v_added,
                           double dist_ignore_collision_check);

  // Time passed from the beginning of the misison.
  double getTimeElapsed();

  // Time reamining for the mission.
  double getTimeRemained();

  // Compare if still have enough time.
  bool isRemainingTimeSufficient(const double& time_cost, double& time_spare);

  // Current exploring direction for directionality bias.
  double exploring_direction_;

  // Timer callbacks to call the graph update for the global graph.
  void timerCallback();
  void expandGlobalGraphTimerCallback();

  // Publish a PCL to free the space.
  void freePointCloudtimerCallback();

  // Utilities.
  bool compareAngles(double dir_angle_a, double dir_angle_b, double thres);

  bool comparePathWithDirectionApprioximately(
      const std::vector<geometry_msgs::msg::Pose>& path, double yaw);

  bool reconnectPathBlindly(std::vector<geometry_msgs::msg::Pose>& ref_path,
                            std::vector<geometry_msgs::msg::Pose>& mod_path);

  std::vector<int> performShortestPathsClustering(
      const std::shared_ptr<GraphManager> graph_manager,
      const ShortestPathsReport& graph_rep, std::vector<Vertex*>& vertices,
      double dist_threshold = 1.0, double principle_path_min_length = 1.0,
      bool refinement_enable = true);

  void printShortestPath(int id);

  inline void truncateYaw(double& x) {
    if (x > M_PI)
      x -= 2 * M_PI;
    else if (x < -M_PI)
      x += 2 * M_PI;
  }

  void convertStateToPoseMsg(const StateVec& state, geometry_msgs::msg::Pose& pose) {
    pose.position.x = state[0];
    pose.position.y = state[1];
    pose.position.z = state[2];
    double yawhalf = state[3] * 0.5;
    pose.orientation.x = 0.0;
    pose.orientation.y = 0.0;
    pose.orientation.z = sin(yawhalf);
    pose.orientation.w = cos(yawhalf);
  }

  void convertPoseMsgToState(const geometry_msgs::msg::Pose& pose, StateVec& state) {
    state[0] = pose.position.x;
    state[1] = pose.position.y;
    state[2] = pose.position.z;
    state[3] = gbpYawFromQuaternion(pose.orientation);
  }

///--------------------
  // Local graph.
  std::shared_ptr<GraphManager> local_graph_;

  // A report/result after a planning step from the local planner.
  ShortestPathsReport local_graph_rep_;

  // Global graph for global planner.
  std::shared_ptr<GraphManager> global_graph_;

  // Report from the global planner.
  ShortestPathsReport global_graph_rep_;
  std::queue<StateVec> robot_state_queue_;

  // ROS2 node (对应官方 nh_ / nh_private_)。
  rclcpp::Node* node_;

  // For RVIZ visualization.
  Visualization* visualization_;

  // Params required for planning.
  SensorParams sensor_params_;
  SensorParams free_frustum_params_;
  RobotParams robot_params_;
  BoundedSpaceParams local_space_params_;
  BoundedSpaceParams global_space_params_;
  PlanningParams planning_params_;

  // Random samplers for planning.
  RandomSampler random_sampler_;
  RandomSampler random_sampler_to_search_;  // for the search function.
  // 全局图扩展定时器专用采样器：避免与局部规划线程共用同一个采样器状态。
  RandomSampler random_sampler_expand_;
  BoundedSpaceParams local_search_params_;
  RandomSampler random_sampler_vertical_;   // for vertical exploration mode.
  BoundedSpaceParams local_vertical_params_;
  RobotDynamicsParams robot_dynamics_params_;
  BoundingBoxType global_bound_;

  // Map interface: octomap backend.
  MapManagerOctomap* map_manager_;

  // Geofence areas manager.
  std::shared_ptr<GeofenceManager> geofence_manager_;

  // Flight time tracking
  ros::Time rostime_start_;
  double current_battery_time_remaining_;

  // Special vertices.
  Vertex* root_vertex_;
  Vertex* best_vertex_;

  // Current state of the robot, updated from odometry.
  StateVec current_state_;
  StateVec state_for_planning_;

  // Current waypoint
  StateVec current_waypoint_;

  // Precompute params for planner.
  Eigen::Vector3d robot_box_size_;
  int planning_num_vertices_max_;
  int planning_num_edges_max_;

  // Statistic from the random sampling.
  std::shared_ptr<SampleStatistic> stat_;

  // Number of the planning steps triggered during the mission.
  int planner_trigger_time_;

  // Temporary variable for timing purpose.
  ros::Time ttime;

  // Received the robot's state from the localization module, ready to plan.
  bool odometry_ready;

  // Save a spare set of states from odometry for homing purpose.
  StateVec last_state_marker_;
  StateVec last_state_marker_global_;

  // Robot's history for global planning purposes.
  std::shared_ptr<RobotStateHistory> robot_state_hist_;
  const int backtracking_queue_max_size = 500;
  std::queue<StateVec> robot_backtracking_queue_;
  Vertex* robot_backtracking_prev_;

  // To visualize the feasible corridors in the path refinement step.
  std::shared_ptr<pcl::PointCloud<pcl::PointXYZ>> feasible_corridor_pcl_;

  // Timer for global graph update.
  const double kTimerPeriod = 0.25;
  rclcpp::CallbackGroup::SharedPtr timers_group_;
  rclcpp::TimerBase::SharedPtr periodic_timer_;
  const double kGlobalGraphUpdateTimerPeriod = 0.5;
  const double kGlobalGraphUpdateTimeBudget = 0.1;
  rclcpp::TimerBase::SharedPtr global_graph_update_timer_;

  // 全局图互斥：全局规划在 PCI 线程，odometry/前沿扩展定时器在 timers_group_ 线程，
  // 两者会并发增删全局图的 kd-tree / 顶点表，必须串行化，否则会段错误。
  std::mutex global_graph_mutex_;

  /* This is a hacky way to augment a free PCL to the map to clear out free
   * space for planning in special cases like vertical exploration.
   */
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr free_cloud_pub_;
  const double kFreePointCloudUpdatePeriod = 0.5;
  rclcpp::TimerBase::SharedPtr free_pointcloud_update_timer_;
};

}  // namespace gbplanner
}  // namespace explorer

#endif
