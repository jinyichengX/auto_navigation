// Octomap 后端（对应官方 map_manager_octomap_impl）。
// 官方版依赖 ROS1 volumetric_mapping::OctomapManager；这里直接用 octomap::OcTree
// 实现同样的查询语义，地图来自外部 octomap_server 发布的 /octomap_binary。
#ifndef MAP_MANAGER_OCTOMAP_H_
#define MAP_MANAGER_OCTOMAP_H_

#include <memory>
#include <mutex>
#include <vector>

#include <octomap/OcTree.h>
#include <octomap/octomap.h>
#include <octomap_msgs/msg/octomap.hpp>
#include <rclcpp/rclcpp.hpp>

#include "map_manager.h"
#include "params.h"

namespace explorer {
namespace gbplanner {

class MapManagerOctomap : public MapManager {
 public:
  // 对应官方 MapManagerOctomap(nh, nh_private)：地图在内部接收。
  explicit MapManagerOctomap(rclcpp::Node* node,
                             const std::string& map_topic = "/octomap_binary",
                             double parse_period = 0.5);
  ~MapManagerOctomap() override = default;

  // 由节点在地图更新时调用。
  void setTree(std::shared_ptr<octomap::OcTree> tree);
  bool hasTree() const;

  double getResolution() const override;
  bool getStatus() const override { return hasTree(); }

  VoxelStatus getVoxelStatus(const Eigen::Vector3d& position) const override;
  VoxelStatus getRayStatus(const Eigen::Vector3d& view_point,
                           const Eigen::Vector3d& voxel_to_test,
                           bool stop_at_unknown_voxel) const override;
  VoxelStatus getBoxStatus(const Eigen::Vector3d& center,
                           const Eigen::Vector3d& size,
                           bool stop_at_unknown_voxel) const override;
  VoxelStatus getPathStatus(const Eigen::Vector3d& start,
                            const Eigen::Vector3d& end,
                            const Eigen::Vector3d& box_size,
                            bool stop_at_unknown_voxel) const override;

  bool augmentFreeBox(const Eigen::Vector3d& position,
                      const Eigen::Vector3d& box_size) override;

  void getScanStatus(
      Eigen::Vector3d& pos, std::vector<Eigen::Vector3d>& multiray_endpoints,
      std::tuple<int, int, int>& gain_log,
      std::vector<std::pair<Eigen::Vector3d, VoxelStatus>>& voxel_log) override;

  void augmentFreeFrustum() override {}

  void extractLocalMap(const Eigen::Vector3d& center,
                       const Eigen::Vector3d& bounding_box_size,
                       std::vector<Eigen::Vector3d>& occupied_voxels,
                       std::vector<Eigen::Vector3d>& free_voxels) override;

  void extractLocalMapAlongAxis(
      const Eigen::Vector3d& center, const Eigen::Vector3d& axis,
      const Eigen::Vector3d& bounding_box_size,
      std::vector<Eigen::Vector3d>& occupied_voxels,
      std::vector<Eigen::Vector3d>& free_voxels) override;

  void resetMap() override;

  void getFreeSpacePointCloud(std::vector<Eigen::Vector3d> multiray_endpoints,
                              StateVec state,
                              pcl::PointCloud<pcl::PointXYZ>::Ptr cloud) override;

 private:
  struct FreeBox {
    Eigen::Vector3d center;
    Eigen::Vector3d half;
  };

  std::shared_ptr<octomap::OcTree> treeSnapshot() const;
  std::shared_ptr<const std::vector<FreeBox>> freeBoxesSnapshot() const;
  bool insideFreeBox(const Eigen::Vector3d& p) const;
  bool boxInsideFreeBox(const Eigen::Vector3d& center,
                        const Eigen::Vector3d& half) const;

  rclcpp::Node* node_{nullptr};
  rclcpp::CallbackGroup::SharedPtr map_group_;
  rclcpp::Subscription<octomap_msgs::msg::Octomap>::SharedPtr map_sub_;
  double map_parse_period_{0.5};
  double last_map_parse_{-1.0e9};
  bool have_map_{false};

  mutable std::mutex mutex_;
  std::shared_ptr<octomap::OcTree> tree_;
  std::shared_ptr<const std::vector<FreeBox>> free_boxes_ =
      std::make_shared<const std::vector<FreeBox>>();
};

}  // namespace gbplanner
}  // namespace explorer

#endif  // MAP_MANAGER_OCTOMAP_H_
