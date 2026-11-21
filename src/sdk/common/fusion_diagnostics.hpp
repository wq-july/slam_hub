#pragma once
#include <Eigen/Core>
#include <cstdint>
#include <limits>

namespace SLAM::Localization {
// 全部量严格对应 GNSS 测量时刻。观测杆臂含 GNSS 噪声，不是在线外参标定。
struct GnssDiagnostics {
  uint64_t timestamp = 0;
  bool accepted = false, stationary = false;
  Eigen::Vector3d measurement_enu = Eigen::Vector3d::Zero();
  Eigen::Vector3d imu_enu = Eigen::Vector3d::Zero();
  Eigen::Vector3d predicted_antenna_enu = Eigen::Vector3d::Zero();
  Eigen::Vector3d residual_enu = Eigen::Vector3d::Zero();
  Eigen::Vector3d observed_lever_imu = Eigen::Vector3d::Zero();
  Eigen::Vector3d lever_error_imu = Eigen::Vector3d::Zero();
  Eigen::Vector3d sigma = Eigen::Vector3d::Zero();
  double nis = std::numeric_limits<double>::quiet_NaN();
};
}  // namespace SLAM::Localization
