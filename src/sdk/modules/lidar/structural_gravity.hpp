#pragma once

#include <optional>
#include <vector>

#include "common/config/lio_config.hpp"
#include "common/observation.hpp"

namespace SLAM::Localization {

struct LidarSample;

// 点云在帧末 IMU 系下测得的向上方向，协方差定义在方向切平面。
struct StructuralGravityMeasurement {
  Eigen::Vector3d up = Eigen::Vector3d::UnitZ();
  Eigen::Matrix2d covariance = Eigen::Matrix2d::Identity();
  size_t directions = 0;
  Eigen::Matrix<double, 3, 2> Tangent() const;
};

class StructuralGravity {
 public:
  explicit StructuralGravity(const LioConfig& config) : config_(config) {}
  std::optional<StructuralGravityMeasurement> Estimate(
      const std::vector<LidarSample>& points,
      const Eigen::Vector3d& approximate_up) const;
  static Observation MakeObservation(
      uint64_t timestamp, const StructuralGravityMeasurement& measurement);

 private:
  LioConfig config_;
};

}  // namespace SLAM::Localization
