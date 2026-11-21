#pragma once

#include "modules/gnss/static_gnss_calibration.hpp"
#include "modules/imu/stationary_detector.hpp"
#include "modules/initialization/initialization_optimizer.hpp"
#include "modules/lidar/static_lidar_calibration.hpp"

namespace SLAM::Localization {

void SeedWheelCalibration(const LocalizationConfig& config, SensorState& state);

struct StaticInitializationSeed {
  SensorState state;
  InitializationWindow::StaticImuPrior imu_prior;
  std::optional<Gnss> origin_anchor;
  std::vector<LidarFrame> reference_frames;
  std::map<GnssStatus, StaticGnssEstimate> gnss_statistics;
  Eigen::Vector3d gyro_noise_density_squared = Eigen::Vector3d::Zero();
  Eigen::Vector3d accel_noise_density_squared = Eigen::Vector3d::Zero();
  double lidar_position_std = 0, lidar_rotation_std = 0;
};

std::optional<StaticInitializationSeed> MakeStaticSeed(
    const LocalizationConfig& config, const ImuStaticStatistics& stats,
    const StaticGnssSnapshot& gnss, const StaticLidarSnapshot& lidar);

}  // namespace SLAM::Localization
