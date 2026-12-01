#include "map_manager_octomap.h"

#include <octomap_msgs/conversions.h>

#include <algorithm>
#include <cmath>
#include <limits>

namespace explorer {
namespace gbplanner {

namespace {

inline octomap::point3d toOcto(const Eigen::Vector3d& p) {
  return octomap::point3d(static_cast<float>(p.x()), static_cast<float>(p.y()),
                          static_cast<float>(p.z()));
}

inline Eigen::Vector3d toEigen(const octomap::point3d& p) {
  return Eigen::Vector3d(p.x(), p.y(), p.z());
}

// 采样点数：小盒子 3x3x3（含中心），再大也只加密到 5 个/轴，兼顾漏检与耗时。
inline int samplesPerAxis(double extent, double res) {
  if (extent <= 1.5 * res) return 2;
  if (extent <= 3.0 * res) return 3;
  return 5;
}

}  // namespace

MapManagerOctomap::MapManagerOctomap(rclcpp::Node* node,
                                     const std::string& map_topic,
                                     double parse_period)
    : node_(node), map_parse_period_(parse_period) {
  // 独立 callback group：规划线程阻塞时地图仍要持续更新。
  map_group_ = node_->create_callback_group(
      rclcpp::CallbackGroupType::Reentrant);
  rclcpp::SubscriptionOptions sub_opt;
  sub_opt.callback_group = map_group_;
  map_sub_ = node_->create_subscription<octomap_msgs::msg::Octomap>(
      map_topic, rclcpp::QoS(1),
      [this](const octomap_msgs::msg::Octomap::SharedPtr msg) {
        const double t = node_->now().seconds();
        if (have_map_ && t - last_map_parse_ < map_parse_period_) return;
        last_map_parse_ = t;
        octomap::AbstractOcTree* raw = octomap_msgs::msgToMap(*msg);
        if (!raw) return;
        auto* tree = dynamic_cast<octomap::OcTree*>(raw);
        if (!tree) {
          delete raw;
          return;
        }
        setTree(std::shared_ptr<octomap::OcTree>(tree));
        have_map_ = true;
      },
      sub_opt);
}

void MapManagerOctomap::setTree(std::shared_ptr<octomap::OcTree> tree) {
  std::lock_guard<std::mutex> lock(mutex_);
  tree_ = std::move(tree);
}

bool MapManagerOctomap::hasTree() const { return treeSnapshot() != nullptr; }

std::shared_ptr<octomap::OcTree> MapManagerOctomap::treeSnapshot() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return tree_;
}

std::shared_ptr<const std::vector<MapManagerOctomap::FreeBox>>
MapManagerOctomap::freeBoxesSnapshot() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return free_boxes_;
}

double MapManagerOctomap::getResolution() const {
  auto tree = treeSnapshot();
  return tree ? tree->getResolution() : 0.2;
}

bool MapManagerOctomap::insideFreeBox(const Eigen::Vector3d& p) const {
  auto boxes = freeBoxesSnapshot();
  for (const auto& b : *boxes) {
    if (std::abs(p.x() - b.center.x()) <= b.half.x() &&
        std::abs(p.y() - b.center.y()) <= b.half.y() &&
        std::abs(p.z() - b.center.z()) <= b.half.z()) {
      return true;
    }
  }
  return false;
}

bool MapManagerOctomap::boxInsideFreeBox(const Eigen::Vector3d& center,
                                         const Eigen::Vector3d& half) const {
  auto boxes = freeBoxesSnapshot();
  for (const auto& b : *boxes) {
    if (std::abs(center.x() - b.center.x()) + half.x() <= b.half.x() &&
        std::abs(center.y() - b.center.y()) + half.y() <= b.half.y() &&
        std::abs(center.z() - b.center.z()) + half.z() <= b.half.z()) {
      return true;
    }
  }
  return false;
}

MapManager::VoxelStatus MapManagerOctomap::getVoxelStatus(
    const Eigen::Vector3d& position) const {
  if (insideFreeBox(position)) return kFree;
  auto tree = treeSnapshot();
  if (!tree) return kUnknown;
  const octomap::OcTreeNode* node =
      tree->search(position.x(), position.y(), position.z());
  if (!node) return kUnknown;
  return tree->isNodeOccupied(node) ? kOccupied : kFree;
}

MapManager::VoxelStatus MapManagerOctomap::getRayStatus(
    const Eigen::Vector3d& view_point, const Eigen::Vector3d& voxel_to_test,
    bool stop_at_unknown_voxel) const {
  auto tree = treeSnapshot();
  if (!tree) return kUnknown;
  octomap::KeyRay ray;
  if (!tree->computeRayKeys(toOcto(view_point), toOcto(voxel_to_test), ray)) {
    return kFree;
  }
  for (const auto& key : ray) {
    const octomap::OcTreeNode* node = tree->search(key);
    if (!node) {
      if (stop_at_unknown_voxel) return kUnknown;
      continue;
    }
    if (tree->isNodeOccupied(node)) return kOccupied;
  }
  return kFree;
}

MapManager::VoxelStatus MapManagerOctomap::getBoxStatus(
    const Eigen::Vector3d& center, const Eigen::Vector3d& size,
    bool stop_at_unknown_voxel) const {
  const Eigen::Vector3d half = 0.5 * size;
  if (boxInsideFreeBox(center, half)) return kFree;

  auto tree = treeSnapshot();
  if (!tree) return kUnknown;
  const double res = tree->getResolution();

  // 1) 占据检查：直接遍历包围盒内的叶子，避免按分辨率遍历整盒。
  const octomap::point3d mn(center.x() - half.x() - res,
                            center.y() - half.y() - res,
                            center.z() - half.z() - res);
  const octomap::point3d mx(center.x() + half.x() + res,
                            center.y() + half.y() + res,
                            center.z() + half.z() + res);
  for (auto it = tree->begin_leafs_bbx(mn, mx), end = tree->end_leafs_bbx();
       it != end; ++it) {
    if (!tree->isNodeOccupied(&*it)) continue;
    const double s = 0.5 * it.getSize();
    if (std::abs(it.getX() - center.x()) <= s + half.x() &&
        std::abs(it.getY() - center.y()) <= s + half.y() &&
        std::abs(it.getZ() - center.z()) <= s + half.z()) {
      return kOccupied;
    }
  }
  if (!stop_at_unknown_voxel) return kFree;

  // 2) 未知检查：粗采样，未知区域通常成片，不会漏判。
  const int nx = samplesPerAxis(2.0 * half.x(), res);
  const int ny = samplesPerAxis(2.0 * half.y(), res);
  const int nz = samplesPerAxis(2.0 * half.z(), res);
  for (int ix = 0; ix < nx; ++ix) {
    const double x = center.x() - half.x() + 2.0 * half.x() * ix / (nx - 1);
    for (int iy = 0; iy < ny; ++iy) {
      const double y = center.y() - half.y() + 2.0 * half.y() * iy / (ny - 1);
      for (int iz = 0; iz < nz; ++iz) {
        const double z =
            center.z() - half.z() + 2.0 * half.z() * iz / (nz - 1);
        if (insideFreeBox(Eigen::Vector3d(x, y, z))) continue;
        if (!tree->search(x, y, z)) return kUnknown;
      }
    }
  }
  return kFree;
}

MapManager::VoxelStatus MapManagerOctomap::getPathStatus(
    const Eigen::Vector3d& start, const Eigen::Vector3d& end,
    const Eigen::Vector3d& box_size, bool stop_at_unknown_voxel) const {
  auto tree = treeSnapshot();
  if (!tree) return kUnknown;
  const double res = std::max(1e-3, tree->getResolution());
  const Eigen::Vector3d seg = end - start;
  const double len = seg.norm();
  if (len < 1e-9) return getBoxStatus(start, box_size, stop_at_unknown_voxel);

  const int samples =
      std::max(1, std::min(400, static_cast<int>(std::ceil(len / (0.75 * res)))));
  for (int i = 0; i <= samples; ++i) {
    const double t = static_cast<double>(i) / samples;
    const VoxelStatus st =
        getBoxStatus(start + t * seg, box_size, stop_at_unknown_voxel);
    if (st == kOccupied) return kOccupied;
    if (st == kUnknown && stop_at_unknown_voxel) return kUnknown;
  }
  return kFree;
}

bool MapManagerOctomap::augmentFreeBox(const Eigen::Vector3d& position,
                                       const Eigen::Vector3d& box_size) {
  std::lock_guard<std::mutex> lock(mutex_);
  auto next = std::make_shared<std::vector<FreeBox>>(*free_boxes_);
  const Eigen::Vector3d half = 0.5 * box_size;
  for (const auto& b : *next) {
    if ((b.center - position).norm() < 1e-6 &&
        (b.half - half).norm() < 1e-6) {
      return true;  // 已存在，避免重复膨胀。
    }
  }
  next->push_back(FreeBox{position, half});
  constexpr size_t kFreeBoxMax = 512;
  if (next->size() > kFreeBoxMax) next->erase(next->begin());
  free_boxes_ = next;
  return true;
}

void MapManagerOctomap::getScanStatus(
    Eigen::Vector3d& pos, std::vector<Eigen::Vector3d>& multiray_endpoints,
    std::tuple<int, int, int>& gain_log,
    std::vector<std::pair<Eigen::Vector3d, VoxelStatus>>& voxel_log) {
  int num_unknown = 0, num_free = 0, num_occupied = 0;
  voxel_log.clear();
  voxel_log.reserve(8192);

  auto tree = treeSnapshot();
  if (!tree) {
    gain_log = std::make_tuple(0, 0, 0);
    return;
  }
  const double res = tree->getResolution();

  for (const auto& ep : multiray_endpoints) {
    octomap::KeyRay ray;
    if (!tree->computeRayKeys(toOcto(pos), toOcto(ep), ray)) continue;
    for (const auto& key : ray) {
      const octomap::point3d p = tree->keyToCoord(key);
      const Eigen::Vector3d pe = toEigen(p);
      VoxelStatus st;
      if (insideFreeBox(pe)) {
        st = kFree;
      } else {
        const octomap::OcTreeNode* node = tree->search(key);
        if (!node)
          st = kUnknown;
        else
          st = tree->isNodeOccupied(node) ? kOccupied : kFree;
      }
      voxel_log.emplace_back(pe, st);
      if (st == kUnknown) {
        ++num_unknown;
      } else if (st == kOccupied) {
        ++num_occupied;
        break;  // 射线被挡住，后面的不可见。
      } else {
        ++num_free;
      }
    }
  }
  (void)res;
  gain_log = std::make_tuple(num_unknown, num_free, num_occupied);
}

void MapManagerOctomap::extractLocalMap(
    const Eigen::Vector3d& center, const Eigen::Vector3d& bounding_box_size,
    std::vector<Eigen::Vector3d>& occupied_voxels,
    std::vector<Eigen::Vector3d>& free_voxels) {
  occupied_voxels.clear();
  free_voxels.clear();
  const double resolution = getResolution();

  const int Nx =
      std::ceil(bounding_box_size.x() / (2 * resolution)) * 2;  // 偶数
  const int Ny = std::ceil(bounding_box_size.y() / (2 * resolution)) * 2;
  const int Nz = std::ceil(bounding_box_size.z() / (2 * resolution)) * 2;

  const Eigen::Vector3d center_corrected(
      resolution * std::floor(center.x() / resolution) + resolution / 2.0,
      resolution * std::floor(center.y() / resolution) + resolution / 2.0,
      resolution * std::floor(center.z() / resolution) + resolution / 2.0);
  const Eigen::Vector3d origin_offset =
      center_corrected - Eigen::Vector3d(Nx * resolution / 2, Ny * resolution / 2,
                                         Nz * resolution / 2);

  for (int x_ind = 0; x_ind <= Nx; ++x_ind) {
    for (int y_ind = 0; y_ind <= Ny; ++y_ind) {
      for (int z_ind = 0; z_ind <= Nz; ++z_ind) {
        const Eigen::Vector3d pos =
            Eigen::Vector3d(x_ind * resolution, y_ind * resolution,
                            z_ind * resolution) +
            origin_offset;
        const VoxelStatus vs = getVoxelStatus(pos);
        if (vs == kFree) {
          free_voxels.push_back(pos);
        } else if (vs == kOccupied) {
          occupied_voxels.push_back(pos);
        }
      }
    }
  }
}

void MapManagerOctomap::extractLocalMapAlongAxis(
    const Eigen::Vector3d& center, const Eigen::Vector3d& axis,
    const Eigen::Vector3d& bounding_box_size,
    std::vector<Eigen::Vector3d>& occupied_voxels,
    std::vector<Eigen::Vector3d>& free_voxels) {
  occupied_voxels.clear();
  free_voxels.clear();
  const double resolution = getResolution();

  const int Nx = std::ceil(bounding_box_size.x() / (2 * resolution)) * 2;
  const int Ny = std::ceil(bounding_box_size.y() / (2 * resolution)) * 2;
  const int Nz = std::ceil(bounding_box_size.z() / (2 * resolution)) * 2;

  const Eigen::Vector3d center_corrected(
      resolution * std::floor(center.x() / resolution) + resolution / 2.0,
      resolution * std::floor(center.y() / resolution) + resolution / 2.0,
      resolution * std::floor(center.z() / resolution) + resolution / 2.0);
  const Eigen::Vector3d half_box(Nx * resolution / 2, Ny * resolution / 2,
                                 Nz * resolution / 2);
  const Eigen::Vector3d origin_offset = center_corrected - half_box;

  const Eigen::Vector3d x_axis(1.0, 0.0, 0.0);
  Eigen::Quaternion<double> quat_W2S;
  quat_W2S.setFromTwoVectors(x_axis, axis.normalized());

  for (int x_ind = 0; x_ind <= Nx; ++x_ind) {
    for (int y_ind = 0; y_ind <= Ny; ++y_ind) {
      for (int z_ind = 0; z_ind <= Nz; ++z_ind) {
        Eigen::Vector3d pos(x_ind * resolution, y_ind * resolution,
                            z_ind * resolution);
        pos = pos - half_box;
        pos = quat_W2S * pos + center_corrected;
        const VoxelStatus vs = getVoxelStatus(pos);
        if (vs == kFree) {
          free_voxels.push_back(pos);
        } else if (vs == kOccupied) {
          occupied_voxels.push_back(pos);
        }
      }
    }
  }
  (void)origin_offset;
}

void MapManagerOctomap::resetMap() {
  std::lock_guard<std::mutex> lock(mutex_);
  free_boxes_ = std::make_shared<const std::vector<FreeBox>>();
}

void MapManagerOctomap::getFreeSpacePointCloud(
    std::vector<Eigen::Vector3d> multiray_endpoints, StateVec state,
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud) {
  if (!cloud) return;
  for (const auto& ep : multiray_endpoints) {
    Eigen::Matrix3d rot_W2B;
    rot_W2B = Eigen::AngleAxisd(state[3], Eigen::Vector3d::UnitZ()) *
              Eigen::AngleAxisd(0.0, Eigen::Vector3d::UnitY()) *
              Eigen::AngleAxisd(0.0, Eigen::Vector3d::UnitX());
    const Eigen::Vector3d origin(state[0], state[1], state[2]);
    const Eigen::Vector3d epb = rot_W2B.inverse() * (ep - origin);
    pcl::PointXYZ data;
    data.x = epb(0);
    data.y = epb(1);
    data.z = epb(2);
    cloud->points.push_back(data);
  }
}

}  // namespace gbplanner
}  // namespace explorer
