#pragma once

#include <Eigen/Core>
#include <cstdint>
#include <memory>
#include <optional>
#include <vector>

#include "common/sensor/point_cloud.hpp"
#include "modules/map/neighborhood_covariance.hpp"

namespace SLAM::Localization {

struct VoxelMapOptions {
  double voxel_size_m = 1.0;
  unsigned max_depth = 3;
  std::size_t split_threshold = 32;
  std::size_t max_points_per_voxel = 256;
  std::size_t max_points_per_leaf = 16;
  std::size_t covariance_neighbors = 20;
  double covariance_radius_m = 1.0;
  NeighborhoodCovarianceOptions covariance;
  bool IsValid() const;
};

struct MapPoint {
  uint64_t id = 0;
  Eigen::Vector3d position = Eigen::Vector3d::Zero();
  float intensity = 0;
};

struct MapNeighbor {
  MapPoint point;
  double squared_distance = 0;
};

// 世界系点地图：外层体素哈希，内部八叉树。调用方负责串行访问。
// 按体素/叶节点容量保留有效输入，不负责运动补偿或坐标变换。
class VoxelMap {
 public:
  explicit VoxelMap(const VoxelMapOptions& options = {});
  ~VoxelMap();
  VoxelMap(const VoxelMap&) = delete;
  VoxelMap& operator=(const VoxelMap&) = delete;

  // 跳过非有限输入及超出 int64 体素索引范围的点；返回插入数量。
  std::size_t Insert(const PointCloud::PclCloud& world_cloud);
  // 返回自有副本；按距离、ID 升序排列。半径边界包含在内。
  // 非法参数返回空；查询半径必须有限且非负。
  std::vector<MapNeighbor> NearestK(const Eigen::Vector3d& position,
                                    std::size_t k, double radius_m) const;
  // 包含查询点自身；不缓存统计，保证使用当前地图的邻域。
  std::optional<NeighborhoodCovariance> EstimateCovariance(uint64_t id) const;
  // 包围盒边界包含在内；非法范围返回 false，地图保持不变。
  bool Crop(const Eigen::Vector3d& min, const Eigen::Vector3d& max);
  // 清空后不复用历史 ID。
  void Clear();
  std::size_t Size() const;
  bool Empty() const { return Size() == 0; }
  // 按 ID 导出自有快照，不暴露内部节点；用于低频显示或保存地图。
  PointCloud::PclCloud Snapshot() const;
  uint64_t revision() const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace SLAM::Localization
