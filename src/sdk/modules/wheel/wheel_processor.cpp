#include "modules/wheel/wheel_processor.hpp"

namespace SLAM::Localization {
std::optional<Observation> WheelProcessor::Process(const Can& can) const {
  if (!std::isfinite(can.velocity_rl) || !std::isfinite(can.velocity_rr)) {
    return std::nullopt;
  }
  if (!can.has_wheel_speed) return std::nullopt;
  const double variance =
      config_.wheel_speed_std_dev * config_.wheel_speed_std_dev;
  if (config_.wheel_speed_std_dev <= 0.0 || !std::isfinite(variance) ||
      variance <= 0.0 || !config_.wheel_speed_axis.allFinite() ||
      std::abs(config_.wheel_speed_axis.norm() - 1.0) > 1e-9)
    return std::nullopt;
  const double gate = config_.wheel_innovation_gate;
  if (!config_.WheelCalibrationIsValid()) return std::nullopt;

  const bool nhc = config_.use_nonholonomic_constraints;
  const double lateral_variance =
      config_.lateral_velocity_std * config_.lateral_velocity_std;
  const double vertical_variance =
      config_.vertical_velocity_std * config_.vertical_velocity_std;
  if (nhc &&
      (!config_.wheel_speed_axis.isApprox(Eigen::Vector3d::UnitX(), 1e-9) ||
       !std::isfinite(lateral_variance) || !std::isfinite(vertical_variance) ||
       config_.lateral_velocity_std <= 0 ||
       config_.vertical_velocity_std <= 0 || lateral_variance <= 0 ||
       vertical_variance <= 0))
    return std::nullopt;
  // 在同一时刻联合更新轮速及可选的车体运动约束。
  // 横向和垂向零速度为软运动假设，不是传感器的直接测量。
  const Eigen::Index dimension = nhc ? 3 : 1;
  Observation observation;
  observation.timestamp_ = can.meas_ts_ns;
  observation.type_ = ObservationType::kWheelSpeed;
  observation.max_nis_ = gate * gate;
  observation.measurement_ = Eigen::VectorXd::Zero(dimension);
  observation.measurement_[0] = 0.5 * can.velocity_rl + 0.5 * can.velocity_rr;
  if (config_.wheel_speed_unsigned && observation.measurement_[0] < 0)
    return std::nullopt;
  observation.noise_covariance_ = Eigen::MatrixXd::Zero(dimension, dimension);
  observation.noise_covariance_(0, 0) = variance;
  if (nhc) {
    observation.noise_covariance_(1, 1) = lateral_variance;
    observation.noise_covariance_(2, 2) = vertical_variance;
  }
  observation.linearize_ =
      [axis = config_.wheel_speed_axis,
       unsigned_speed = config_.wheel_speed_unsigned,
       nhc](const NominalState& state, const Eigen::VectorXd& measurement,
            Eigen::VectorXd& residual, ObservationMatrix& h) {
        const Eigen::Index dim = nhc ? 3 : 1;
        if (measurement.size() != dim) return false;
        const Eigen::Matrix3d r_bw = state.q().toRotationMatrix().transpose();
        const Eigen::Vector3d velocity_body = r_bw * state.v();
        const double projected = axis.dot(velocity_body);
        const double sign = unsigned_speed && projected < 0 ? -1.0 : 1.0;
        const double scale = state.wheel_scale();
        if (!state.AllFinite()) return false;
        residual = Eigen::VectorXd::Zero(dim);
        residual[0] = measurement[0] - (scale * sign * projected);
        h = ObservationMatrix::Zero(dim, StateLayout::ErrorStateDim);
        h.block<1, 3>(0, StateLayout::ErrorVelocity) =
            scale * sign * axis.transpose() * r_bw;
        // 右乘姿态误差下：δ(Rᵀv) = Rᵀδv + [Rᵀv]×δθ。
        h.block<1, 3>(0, StateLayout::ErrorRotation) =
            scale * sign * axis.cross(velocity_body).transpose();
        h(0, StateLayout::ErrorWheelScale) = sign * projected;
        if (nhc) {
          residual.tail<2>() = measurement.tail<2>() - velocity_body.tail<2>();
          h.block<2, 3>(1, StateLayout::ErrorVelocity) = r_bw.bottomRows<2>();
          h.block<1, 3>(1, StateLayout::ErrorRotation) << velocity_body.z(), 0,
              -velocity_body.x();
          h.block<1, 3>(2, StateLayout::ErrorRotation) << -velocity_body.y(),
              velocity_body.x(), 0;
        }
        return true;
      };

  // 观测合法性由生产者检查，队列不区分具体观测类型。
  if (!observation.IsMeasurementValid()) return std::nullopt;

  return observation;
}
}  // namespace SLAM::Localization
