#pragma once

#include <Eigen/Geometry>
#include <cstdint>
#include <limits>

namespace SLAM::Localization {
// Evaluation input only. Never enters the observation queue or initialization.
struct ReferenceState {
  uint64_t timestamp = 0;
  bool geodetic = false;
  bool height_is_ellipsoidal = true;
  // Geodetic: [longitude deg, latitude deg, ellipsoid height m]; otherwise XYZ
  // m.
  Eigen::Vector3d position = Eigen::Vector3d::Zero();
  Eigen::Quaterniond orientation = Eigen::Quaterniond::Identity();
  bool has_velocity = false;
  Eigen::Vector3d velocity =
      Eigen::Vector3d::Constant(std::numeric_limits<double>::quiet_NaN());
};
}  // namespace SLAM::Localization
