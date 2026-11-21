#pragma once

#include <Eigen/Core>
#include <cstdint>

namespace SLAM {
namespace Localization {

struct Imu {
  uint64_t frame_id = 0u;

  uint64_t recv_ts_ns = 0u;
  uint64_t meas_ts_ns = 0u;

  double meas_ts_s = 0.0;

  // Algorithm body coordinates (NavINST: FLU after adapter rotation).
  // Specific force [m/s^2], including gravity at rest; angular rate [rad/s].
  Eigen::Vector3d acc = Eigen::Vector3d::Zero();
  Eigen::Vector3d gyr = Eigen::Vector3d::Zero();
};

} // namespace Localization
} // namespace SLAM
