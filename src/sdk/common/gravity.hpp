#pragma once

#include <Eigen/Core>
#include <cmath>

namespace SLAM::Localization {
inline constexpr double kStandardGravity = 9.80665;
inline Eigen::Vector3d StandardGravityEnu() {
  return {0, 0, -kStandardGravity};
}

// WGS84 Somigliana 正常重力及一阶高度修正；不是由静止加速度模长反推重力。
// 参考：https://pubs.usgs.gov/of/2006/1204/Gravity/computations.pdf
struct GravityConfig {
  bool use_geodetic = true;
  double magnitude_mps2 = kStandardGravity;
  bool IsValid() const {
    return std::isfinite(magnitude_mps2) && magnitude_mps2 >= 9 &&
           magnitude_mps2 <= 11;
  }
  Eigen::Vector3d At(const Eigen::Vector3d* lla = nullptr) const {
    double magnitude = magnitude_mps2;
    if (use_geodetic && lla && lla->allFinite() && std::abs(lla->y()) <= 90) {
      const double sine = std::sin(lla->y() * std::acos(-1.) / 180);
      const double normal = 9.7803253359 * (1 + .00193185265241 * sine * sine) /
                                std::sqrt(1 - .00669437999013 * sine * sine) -
                            3.086e-6 * lla->z();
      if (std::isfinite(normal) && normal >= 9 && normal <= 11)
        magnitude = normal;
    }
    return {0, 0, -magnitude};
  }
};
}  // namespace SLAM::Localization
