#pragma once

#include <map>
#include <vector>

#include "modules/lidar/lidar_processor.hpp"
#include "modules/map/map_worker.hpp"

namespace SLAM::Localization {

class Optimization {
 public:
  explicit Optimization(const LocalizationConfig& config)
      : config_(config), lidar_(config) {}

  bool HasSufficientExcitation(
      const std::vector<SensorState>& states,
      const std::multimap<uint64_t, Observation>& observations,
      const std::vector<Imu>& imus) const;

  bool Solve(std::vector<SensorState>& states,
             const std::multimap<uint64_t, Observation>& observations,
             const std::vector<Imu>& imus, const NoiseCovariance& process_noise,
             const LidarFrame* static_reference,
             double lidar_position_std, double lidar_rotation_std,
             std::vector<MapKeyframe>& keyframes,
             const SensorState* propagated_prior = nullptr) const;

 private:
  LocalizationConfig config_;
  LidarProcessor lidar_;
};

}  // namespace SLAM::Localization
