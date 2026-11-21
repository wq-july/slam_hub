#include "modules/lidar/static_lidar_calibration.hpp"

#include <algorithm>
#include <cmath>

#include "modules/imu/preintegration.hpp"
#include "modules/imu/stationary_detector.hpp"

namespace SLAM::Localization {
void StaticLidarCalibration::Add(std::shared_ptr<const PointCloud> cloud) {
  if (!cloud ||
      (last_cloud_ && (cloud->meas_ts_ns <= *last_cloud_ ||
                       cloud->meas_ts_ns - *last_cloud_ <
                           uint64_t(config_.keyframe_interval_s * 1e9))))
    return;
  // 运动切换处的跨界扫描不能加入静止地图。
  if (cloud->has_point_time && !cloud->point_time_offsets_s.empty()) {
    const auto offset = *std::min_element(cloud->point_time_offsets_s.begin(),
                                          cloud->point_time_offsets_s.end());
    const long double scan_start =
        static_cast<long double>(cloud->meas_ts_ns) + offset * 1e9L;
    if (!std::isfinite(scan_start) || scan_start < 0 ||
        scan_start > cloud->meas_ts_ns ||
        StationaryDetector::GetInstance().StateAt(uint64_t(scan_start)) !=
            MotionState::kStationary)
      return;
  }
  auto frame = lidar_.PrepareStatic(std::move(cloud), reference_frames_.empty());
  if (!frame) return;
  last_cloud_ = frame->timestamp;
  const auto statistics = StationaryDetector::GetInstance().LastStationaryStatistics();
  if (statistics) {
    if (auto measurement = StructuralGravity(config_).Estimate(
            frame->points, statistics->samples.acc.normalized())) {
      if (!gravity_measurements_.empty() &&
          measurement->up.dot(gravity_measurements_.back().up) < .9986295347545738)
        gravity_measurements_.clear();  // 连续帧方向相差超过 3°，重新确认。
      gravity_measurements_.push_back(*measurement);
      if (gravity_measurements_.size() > 3) gravity_measurements_.pop_front();
      if (gravity_measurements_.size() == 3 &&
          (!gravity_directions_.count ||
           measurement->up.dot(gravity_directions_.mean.normalized()) > .9986295347545738)) {
        gravity_directions_.Add(measurement->up);
        gravity_estimate_ = *measurement;
        gravity_timestamp_ = frame->timestamp;
      }
    } else {
      gravity_measurements_.clear();
    }
  }
  NominalState pose;
  if (reference_frames_.size() < 3) {
    lidar_.Insert(*frame, pose);
    reference_frames_.push_back(std::move(*frame));
    return;
  }
  ++lidar_attempts_;
  if (!lidar_.Align(*frame, pose)) return;
  const auto matches = lidar_.Match(*frame, pose);
  if (matches.size() < config_.min_matches ||
      matches.size() * 2 < frame->points.size())
    return;
  double squared_error = 0;
  for (const auto& pair : matches)
    squared_error +=
        (pose.q() * pair.source.position + pose.p() - pair.target.position)
            .squaredNorm();
  Eigen::Matrix<double, 6, 1> delta;
  delta << pose.p(), RotationLog(pose.q());
  const double rmse = std::sqrt(squared_error / matches.size());
  if (!delta.allFinite() || !std::isfinite(rmse)) return;
  lidar_pose_.Add(delta);
}

StaticLidarSnapshot StaticLidarCalibration::Snapshot() const {
  StaticLidarSnapshot result;
  result.reference_frames = reference_frames_;
  result.mean = lidar_pose_.mean;
  result.variance = lidar_pose_.Variance();
  const auto [position_std, rotation_std] = RegistrationStd();
  result.position_std = position_std;
  result.rotation_std = rotation_std;
  if (gravity_estimate_) {
    result.structural_gravity = gravity_estimate_;
    auto& measurement = *result.structural_gravity;
    measurement.up = gravity_directions_.mean.normalized();
    // 同一静止段流式平滑方向；散布保留在协方差中，不按帧数除小。
    const auto basis = measurement.Tangent();
    measurement.covariance = Eigen::Matrix2d::Identity() *
        std::pow(config_.structural_gravity_std_rad, 2) +
        basis.transpose() * gravity_directions_.Variance().asDiagonal() * basis;
    result.gravity_timestamp = gravity_timestamp_;
  }
  return result;
}
std::pair<double, double> StaticLidarCalibration::RegistrationStd() const {
  if (lidar_pose_.count < 5 || lidar_pose_.count * 5 < lidar_attempts_ * 3)
    return {};
  const auto spread = lidar_pose_.Variance().cwiseSqrt().eval();
  return {spread.head<3>().maxCoeff(), spread.tail<3>().maxCoeff()};
}
void StaticLidarCalibration::Reset() {
  last_cloud_.reset();
  lidar_.Reset();
  reference_frames_.clear();
  lidar_pose_ = {};
  lidar_attempts_ = 0;
  gravity_measurements_.clear();
  gravity_directions_ = {};
  gravity_estimate_.reset();
  gravity_timestamp_ = 0;
}

}  // namespace SLAM::Localization
