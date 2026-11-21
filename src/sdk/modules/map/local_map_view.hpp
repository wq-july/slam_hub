#pragma once

#include <Eigen/Geometry>
#include <memory>
#include <vector>

#include "modules/map/voxel_map.hpp"

namespace SLAM::Localization {

struct LocalMapNeighbor {
  uint64_t submap_id;
  MapNeighbor neighbor;
};

// 一次匹配持有同一版本。索引和点云在发布后只读，修正仅更新子图锚点。
struct LocalMapView {
  struct Submap {
    uint64_t id;
    Eigen::Isometry3d enu_from_submap;
    std::shared_ptr<const PointCloud::PclCloud> points;
    std::shared_ptr<const VoxelMap> index;
    Eigen::Vector3d min, max;
  };

  uint64_t generation = 0;
  uint64_t revision = 0;
  uint64_t last_keyframe = 0;
  Eigen::Isometry3d last_keyframe_pose = Eigen::Isometry3d::Identity();
  size_t keyframe_count = 0, submap_count = 0;
  Eigen::Isometry3d navigation = Eigen::Isometry3d::Identity();
  std::shared_ptr<const PointCloud::PclCloud> geometry;
  std::vector<Submap> submaps;
  VoxelMapOptions options;

  bool Empty() const { return submaps.empty(); }
  std::vector<LocalMapNeighbor> NearestK(const Eigen::Vector3d& position,
                                         size_t k, double radius) const;
  std::optional<NeighborhoodCovariance> EstimateCovariance(
      const Eigen::Vector3d& position) const;
};

}  // namespace SLAM::Localization
