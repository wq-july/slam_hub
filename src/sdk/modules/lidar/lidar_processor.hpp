#pragma once
#include <memory>
#include <vector>

#include "common/config/config.hpp"
#include "common/observation.hpp"
#include "modules/map/local_map_view.hpp"
#include "modules/map/voxel_map.hpp"
#include "modules/lidar/structural_gravity.hpp"
namespace SLAM::Localization {
struct LidarSample {
  Eigen::Vector3d position;
  Eigen::Matrix3d covariance;
  float intensity = 0;
};
struct LidarFrame {
  uint64_t timestamp = 0;
  std::shared_ptr<const PointCloud> raw;
  // 已去畸变至帧末 IMU 系，协方差也在该系下。
  std::vector<LidarSample> points;
  uint64_t scan_begin = 0;
  // 首帧静止参考的全量有效点在 IMU 系内保存，配准可使用独立的稀疏索引。
  std::shared_ptr<const PointCloud::PclCloud> full_reference;
  std::optional<StructuralGravityMeasurement> structural_gravity;
};
struct LidarObservationData {
  std::shared_ptr<const LidarFrame> frame;
  uint64_t generation = 0;
  Eigen::Isometry3d navigation = Eigen::Isometry3d::Identity();
  bool had_map = false;
};
struct GicpMatch {
  LidarSample source, target;
};
class LidarProcessor {
 public:
  explicit LidarProcessor(const LocalizationConfig& config);
  std::optional<LidarFrame> Prepare(std::shared_ptr<const PointCloud> cloud,
                                    const std::vector<Imu>& imus,
                                    const SensorState& end_state) const;
  std::optional<LidarFrame> PrepareStatic(
      std::shared_ptr<const PointCloud> cloud, bool preserve_points = false) const;
  std::vector<GicpMatch> Match(const LidarFrame& frame,
                               const NominalState& pose) const;
  std::vector<GicpMatch> MatchFrames(const LidarFrame& source,
                                     const NominalState& a,
                                     const LidarFrame& target,
                                     const NominalState& b) const;
  bool Align(const LidarFrame& frame, NominalState& state) const;
  void Insert(const LidarFrame& frame, const NominalState& state);
  void Reset();
  // 绝对导航修正作为公共刚体变换，不重新量化或重复插入局部地图点。
  void ApplyWorldCorrection(const Eigen::Isometry3d& correction);
  bool Empty() const { return map_.Empty(); }
  PointCloud::PclCloud MapSnapshot() const;
  // 显示使用存储坐标和公共变换，避免纯导航修正触发点云重传。
  PointCloud::PclCloud StoredMapSnapshot() const { return map_.Snapshot(); }
  const Eigen::Isometry3d& EnuFromMap() const { return enu_from_map_; }
  uint64_t GeometryRevision() const { return map_.revision(); }
  uint64_t MapRevision() const { return map_.revision() + pose_revision_; }
  Observation MakeObservation(const LidarFrame& frame,
                              const NominalState& prediction,
                              const LocalMapView* view = nullptr,
                              double position_std_floor = 0.,
                              double rotation_std_floor = 0.) const;

 private:
  std::optional<LidarFrame> BuildFrame(
      std::shared_ptr<const PointCloud> raw,
      const PointCloud::PclCloud& body_points) const;
  LocalizationConfig config_;
  VoxelMap map_;
  Eigen::Isometry3d enu_from_map_ = Eigen::Isometry3d::Identity();
  uint64_t pose_revision_ = 0;
};
// 两端局部协方差转换到同一坐标系后计算白化矩阵。
Eigen::Matrix3d GicpSqrtInformation(const Eigen::Matrix3d& a,
                                    const Eigen::Matrix3d& b, double sigma);
void RebaseLidarObservation(Observation& observation,
                            const Eigen::Isometry3d& current_from_source);
}  // namespace SLAM::Localization
