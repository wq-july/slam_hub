#pragma once
#include <deque>
#include <utility>

#include "common/running_statistics.hpp"
#include "modules/lidar/lidar_processor.hpp"

namespace SLAM::Localization {

struct StaticLidarSnapshot {
  std::vector<LidarFrame> reference_frames;
  Eigen::Matrix<double, 6, 1> mean = Eigen::Matrix<double, 6, 1>::Zero();
  Eigen::Matrix<double, 6, 1> variance = Eigen::Matrix<double, 6, 1>::Zero();
  double position_std = 0, rotation_std = 0;
  std::optional<StructuralGravityMeasurement> structural_gravity;
  uint64_t gravity_timestamp = 0;
};

class StaticLidarCalibration {
 public:
  explicit StaticLidarCalibration(const LocalizationConfig& config)
      : config_(config.lio), lidar_(config) {}
  void Add(std::shared_ptr<const PointCloud> cloud);
  StaticLidarSnapshot Snapshot() const;
  std::pair<double, double> RegistrationStd() const;
  bool HasReference() const { return !reference_frames_.empty(); }
  void Reset();

 private:
  LioConfig config_;
  LidarProcessor lidar_;
  std::optional<uint64_t> last_cloud_;
  std::vector<LidarFrame> reference_frames_;
  RunningStatistics<6> lidar_pose_;
  size_t lidar_attempts_ = 0;
  std::deque<StructuralGravityMeasurement> gravity_measurements_;
  RunningStatistics<3> gravity_directions_;
  std::optional<StructuralGravityMeasurement> gravity_estimate_;
  uint64_t gravity_timestamp_ = 0;
};

}  // namespace SLAM::Localization
