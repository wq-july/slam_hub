#include "modules/initialization/static_initializer.hpp"

#include <algorithm>
#include <cmath>
#include <glog/logging.h>

#include "common/transform/coordinate.hpp"
#include "modules/imu/stationary_detector.hpp"

namespace SLAM::Localization {
void SeedWheelCalibration(const LocalizationConfig& config,
                          SensorState& state) {
  state.nominal_state_.set_wheel_scale(config.wheel_speed_scale);
  state.covariance_(StateLayout::ErrorWheelScale,
                    StateLayout::ErrorWheelScale) =
      config.wheel_speed_scale_std * config.wheel_speed_scale_std;
}

std::optional<StaticInitializationSeed> MakeStaticSeed(
    const LocalizationConfig& config, const ImuStaticStatistics& stats,
    const StaticGnssSnapshot& gnss, const StaticLidarSnapshot& lidar) {
  const auto& imu = stats.last;
  const auto& samples = stats.samples;
  const double duration = (imu.meas_ts_ns - stats.begin) * 1e-9;
  const auto& lio = config.lio;
  if (duration < lio.static_duration_s || samples.count < 2) return {};
  const auto& limits = config.gnss_initialization;
  const Eigen::Vector3d gravity =
      config.gravity.At(gnss.origin ? &gnss.origin->position : nullptr);
  if (samples.AccelVariance().sum() >
          lio.static_accel_std_limit * lio.static_accel_std_limit ||
      samples.GyroVariance().sum() >
          std::pow(config.stationary.gyro_std_limit_rad_s, 2) ||
      samples.gyro.norm() > lio.static_gyro_limit ||
      std::abs(samples.acc.norm() - gravity.norm()) >
          lio.static_accel_norm_tolerance)
    return {};
  StaticInitializationSeed seed;
  const double sample_period = duration / double(samples.count - 1);
  // 将单样本散布换算为连续时间白噪声谱密度，随机游走仍取设备标定。
  seed.gyro_noise_density_squared = samples.GyroVariance() * sample_period;
  seed.accel_noise_density_squared = samples.AccelVariance() * sample_period;
  auto& state = seed.state;
  state.timestamp_ = imu.meas_ts_ns;
  state.imu_ = imu;
  state.gravity_ = gravity;
  const bool has_structural_gravity = lidar.structural_gravity &&
      lidar.gravity_timestamp >= stats.begin &&
      lidar.gravity_timestamp <= imu.meas_ts_ns;
  const Eigen::Vector3d observed_up = has_structural_gravity
      ? lidar.structural_gravity->up : samples.acc.normalized().eval();
  const Eigen::Quaterniond tilt = Eigen::Quaterniond::FromTwoVectors(
      observed_up, Eigen::Vector3d::UnitZ());
  const Eigen::Matrix3d rotation = tilt.toRotationMatrix();
  const double yaw = std::atan2(rotation(1, 0), rotation(0, 0));
  state.nominal_state_.set_q(RotationExp({0, 0, -yaw}) * tilt);
  Eigen::Vector3d antenna = Eigen::Vector3d::Zero();
  if (gnss.origin && !CoordinateTrans::GetInstance()->ProjectPosition(
                            gnss.origin->position,
                            gnss.origin->height_is_ellipsoidal, &antenna))
    return {};
  if (gnss.antenna_mean_enu) antenna = *gnss.antenna_mean_enu;
  state.nominal_state_.set_p(antenna - state.nominal_state_.q() *
                                           config.gnss_to_imu.translation());
  state.nominal_state_.set_bg(samples.gyro);
  state.nominal_state_.set_ba(samples.acc + state.nominal_state_.q().conjugate() *
                                              state.gravity_);

  auto& prior = seed.imu_prior;
  prior.timestamp = imu.meas_ts_ns;
  prior.rotation = state.nominal_state_.q();
  prior.bg = samples.gyro;
  prior.ba = state.nominal_state_.ba();
  const Eigen::Vector3d up =
      prior.rotation.conjugate() * Eigen::Vector3d::UnitZ();
  const Eigen::Matrix3d tangent =
      Eigen::Matrix3d::Identity() - up * up.transpose();
  const Eigen::Matrix3d bias_cov =
      Eigen::Matrix3d::Identity() * std::pow(limits.accel_bias_std, 2);
  const Eigen::Matrix3d coupling = SkewMatrix(up) / state.gravity_.norm();
  // 用检测窗口数近似独立样本数，保留配置先验下限。
  const double effective_samples =
      std::max(1., double(samples.count) / StationaryDetector::kWindowSamples);
  const double tilt_variance = std::max(
      std::pow(limits.roll_pitch_std, 2),
      samples.AccelVariance().maxCoeff() / (effective_samples * state.gravity_.squaredNorm()));
  prior.covariance.topLeftCorner<3, 3>() =
      tilt_variance * tangent + coupling * bias_cov * coupling.transpose();
  prior.covariance.block<3, 3>(0, 6) = coupling * bias_cov;
  prior.covariance.block<3, 3>(6, 0) = bias_cov * coupling.transpose();
  prior.covariance.block<3, 3>(3, 3) =
      (samples.GyroVariance() / effective_samples)
          .cwiseMax(std::pow(limits.gyro_bias_std, 2))
          .asDiagonal();
  prior.covariance.bottomRightCorner<3, 3>() = bias_cov;
  if (has_structural_gravity) {
    const auto& measurement = *lidar.structural_gravity;
    const auto basis = measurement.Tangent();
    const Eigen::Matrix3d direction_covariance =
        basis * measurement.covariance * basis.transpose();
    const Eigen::Matrix3d skew = SkewMatrix(up);
    prior.covariance.topLeftCorner<3, 3>() =
        skew * direction_covariance * skew.transpose();
    prior.covariance.bottomRightCorner<3, 3>() =
        gravity.squaredNorm() * direction_covariance;
    prior.covariance.bottomRightCorner<3, 3>().diagonal() +=
        (samples.AccelVariance() / effective_samples).cwiseMax(1e-6);
    prior.covariance.block<3, 3>(0, 6) =
        gravity.norm() * skew * direction_covariance;
    prior.covariance.block<3, 3>(6, 0) =
        prior.covariance.block<3, 3>(0, 6).transpose();
  }
  state.covariance_.setIdentity();
  state.covariance_ *= .1;
  if (gnss.antenna_mean_enu) {
    const Eigen::Vector3d sigma =
        gnss.antenna_std_enu.cwiseMax(limits.position_std);
    state.covariance_.diagonal().head<3>() = sigma.array().square().matrix();
  }
  state.covariance_.block<9, 9>(StateLayout::ErrorRotation,
                                StateLayout::ErrorRotation) = prior.covariance;
  // 静止没有航向信息，沿重力方向保留大方差。
  state.covariance_.block<3, 3>(StateLayout::ErrorRotation,
                                StateLayout::ErrorRotation) +=
      up * up.transpose() * std::pow(std::acos(-1.), 2);
  SeedWheelCalibration(config, state);
  seed.origin_anchor = gnss.origin;
  seed.gnss_statistics = gnss.estimates;
  seed.reference_frames = lidar.reference_frames;
  seed.lidar_position_std = lidar.position_std;
  seed.lidar_rotation_std = lidar.rotation_std;
  LOG_EVERY_T(INFO, 5) << "静止倾角初值: structural_gravity="
                       << has_structural_gravity
                       << " imu_ns=" << imu.meas_ts_ns
                       << " static_begin_ns=" << stats.begin
                       << " structure_ns=" << lidar.gravity_timestamp
                       << " ba_mps2=" << state.nominal_state_.ba().transpose();
  return seed;
}
}  // namespace SLAM::Localization
