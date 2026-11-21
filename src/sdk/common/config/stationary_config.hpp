#pragma once
#include <cmath>
#include <initializer_list>

namespace SLAM::Localization {
struct StationaryConfig {
  bool enabled = true;
  double gyro_mean_limit_rad_s = .01, gyro_std_limit_rad_s = .015;
  double accel_std_limit_mps2 = .3, accel_norm_tolerance_mps2 = .4;
  // 前端施加静止约束前检查融合速度，IMU 检测器不使用此值。
  double max_fused_speed_mps = .2;
  double update_period_s = .1, velocity_std_mps = .02;
  double gnss_update_period_s = 1.;
  bool IsValid() const {
    for (double v :
         {gyro_mean_limit_rad_s, gyro_std_limit_rad_s,
          accel_std_limit_mps2, accel_norm_tolerance_mps2, max_fused_speed_mps,
          update_period_s, velocity_std_mps, gnss_update_period_s})
      if (!std::isfinite(v) || v <= 0) return false;
    return update_period_s >= .02 && gnss_update_period_s <= 10;
  }
};
}  // namespace SLAM::Localization
