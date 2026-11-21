#include "modules/imu/predictor.hpp"

#include <Eigen/Eigenvalues>
#include <cmath>
#include <unsupported/Eigen/MatrixFunctions>

namespace SLAM {
namespace Localization {
namespace {

template <typename Matrix>
bool ValidCovariance(const Matrix& matrix) {
  if (!matrix.allFinite()) return false;
  const double scale = matrix.cwiseAbs().maxCoeff();
  if (scale == 0.0) return true;
  // 先缩放再检查，避免极大或极小数值导致容差和特征值计算失真。
  const Matrix scaled = matrix / scale;
  if ((scaled - scaled.transpose()).cwiseAbs().maxCoeff() > 1e-12) {
    return false;
  }
  const Matrix symmetric = (0.5 * scaled + 0.5 * scaled.transpose()).eval();
  Eigen::SelfAdjointEigenSolver<Matrix> solver(symmetric,
                                               Eigen::EigenvaluesOnly);
  return solver.info() == Eigen::Success &&
         solver.eigenvalues().minCoeff() >= -1e-12;
}

bool ValidImu(const Imu& imu) {
  // meas_ts_ns 是唯一时间基准，meas_ts_s 在保存状态时统一计算。
  return imu.acc.allFinite() && imu.gyr.allFinite();
}

Eigen::Matrix3d Skew(const Eigen::Vector3d& v) {
  Eigen::Matrix3d result;
  result << 0.0, -v.z(), v.y(), v.z(), 0.0, -v.x(), -v.y(), v.x(), 0.0;
  return result;
}

bool IntegrateMidpoint(const NominalState& start, const Imu& first,
                       const Imu& last, double dt,
                       const Eigen::Vector3d& gravity, NominalState& end,
                       Eigen::Quaterniond& midpoint_q) {
  const Eigen::Vector3d rotation =
      (0.5 * first.gyr + 0.5 * last.gyr - start.bg()) * dt;
  const double angle = rotation.stableNorm();
  if (!std::isfinite(angle)) return false;
  Eigen::Quaterniond delta = Eigen::Quaterniond::Identity();
  Eigen::Quaterniond half_delta = Eigen::Quaterniond::Identity();
  if (angle > 0.0) {
    delta = Eigen::AngleAxisd(angle, rotation / angle);
    half_delta = Eigen::AngleAxisd(0.5 * angle, rotation / angle);
  }
  end = start;
  if (!end.set_q(start.q() * delta)) return false;
  midpoint_q = (start.q() * half_delta).normalized();
  const Eigen::Vector3d acceleration =
      0.5 * (start.q() * (first.acc - start.ba())) +
      0.5 * (end.q() * (last.acc - start.ba())) + gravity;
  end.set_p(start.p() + start.v() * dt + 0.5 * acceleration * dt * dt);
  end.set_v(start.v() + acceleration * dt);
  return end.AllFinite();
}

// RK4 的四元数分量采用 xyzw 排列，q_dot = 1/2 q ⊗ [ω, 0]。
// 阶段导数使用未归一化 q，旋转比力时使用归一化 q；最终状态也归一化。
using KinematicVector = Eigen::Matrix<double, 10, 1>;

bool Derivative(const KinematicVector& value, const Eigen::Vector3d& acc,
                const Eigen::Vector3d& gyro, const Eigen::Vector3d& gravity,
                KinematicVector& derivative) {
  const Eigen::Quaterniond q(value.tail<4>());
  const double norm = q.coeffs().stableNorm();
  if (!value.allFinite() || !std::isfinite(norm) || norm == 0.0) return false;
  const Eigen::Quaterniond unit_q(q.coeffs() / norm);
  derivative.head<3>() = value.segment<3>(3);
  derivative.segment<3>(3) = unit_q * acc + gravity;
  derivative.tail<4>() =
      0.5 *
      (q * Eigen::Quaterniond(0.0, gyro.x(), gyro.y(), gyro.z())).coeffs();
  return derivative.allFinite();
}

bool IntegrateRK4(const NominalState& start, const Imu& first, const Imu& last,
                  double dt, const Eigen::Vector3d& gravity,
                  NominalState& end) {
  KinematicVector value;
  value << start.p(), start.v(), start.q().coeffs();
  const Eigen::Vector3d acc0 = first.acc - start.ba();
  const Eigen::Vector3d acc1 = last.acc - start.ba();
  const Eigen::Vector3d gyro0 = first.gyr - start.bg();
  const Eigen::Vector3d gyro1 = last.gyr - start.bg();
  const Eigen::Vector3d acc_mid = 0.5 * acc0 + 0.5 * acc1;
  const Eigen::Vector3d gyro_mid = 0.5 * gyro0 + 0.5 * gyro1;
  KinematicVector k1, k2, k3, k4;
  if (!Derivative(value, acc0, gyro0, gravity, k1) ||
      !Derivative(value + 0.5 * dt * k1, acc_mid, gyro_mid, gravity, k2) ||
      !Derivative(value + 0.5 * dt * k2, acc_mid, gyro_mid, gravity, k3) ||
      !Derivative(value + dt * k3, acc1, gyro1, gravity, k4)) {
    return false;
  }
  const KinematicVector result =
      value + (dt / 6.0) * (k1 + 2 * k2 + 2 * k3 + k4);
  if (!result.allFinite()) return false;
  end = start;
  end.set_p(result.head<3>());
  end.set_v(result.segment<3>(3));
  return end.set_q(Eigen::Quaterniond(result.tail<4>()));
}

bool PropagateCovariance(const Covariance& prior, const NoiseCovariance& noise,
                         const Eigen::Quaterniond& midpoint_q,
                         const Eigen::Vector3d& acc,
                         const Eigen::Vector3d& gyro, double dt,
                         Covariance& covariance) {
  using namespace StateLayout;
  const Eigen::Matrix3d rotation = midpoint_q.toRotationMatrix();
  TransitionMatrix f = TransitionMatrix::Zero();
  f.block<3, 3>(ErrorPosition, ErrorVelocity).setIdentity();
  f.block<3, 3>(ErrorVelocity, ErrorRotation) = -rotation * Skew(acc);
  f.block<3, 3>(ErrorVelocity, ErrorAccelBias) = -rotation;
  f.block<3, 3>(ErrorRotation, ErrorRotation) = -Skew(gyro);
  f.block<3, 3>(ErrorRotation, ErrorGyroBias) = -Eigen::Matrix3d::Identity();

  Eigen::Matrix<double, ErrorStateDim, NoiseDim> g =
      Eigen::Matrix<double, ErrorStateDim, NoiseDim>::Zero();
  g.block<3, 3>(ErrorRotation, GyroNoise) = -Eigen::Matrix3d::Identity();
  g.block<3, 3>(ErrorVelocity, AccelNoise) = -rotation;
  g.block<3, 3>(ErrorGyroBias, GyroBiasNoise).setIdentity();
  g.block<3, 3>(ErrorAccelBias, AccelBiasNoise).setIdentity();
  g(ErrorWheelScale, WheelScaleNoise) = 1;

  // 右乘误差：δx_dot = F δx + G n。
  // exp(dt * [F, G Qc Gᵀ; 0, -Fᵀ]) = [Φ, B; 0, Φ⁻ᵀ]，Qd = B Φᵀ。
  // 对中点冻结的 F/G 精确离散化，包含位置噪声和各状态交叉协方差。
  using VanLoanMatrix =
      Eigen::Matrix<double, 2 * ErrorStateDim, 2 * ErrorStateDim>;
  VanLoanMatrix generator = VanLoanMatrix::Zero();
  generator.topLeftCorner<ErrorStateDim, ErrorStateDim>() = f;
  generator.topRightCorner<ErrorStateDim, ErrorStateDim>() =
      g * noise * g.transpose();
  generator.bottomRightCorner<ErrorStateDim, ErrorStateDim>() = -f.transpose();
  generator *= dt;
  if (!generator.allFinite()) return false;
  const VanLoanMatrix exponential = generator.exp();
  if (!exponential.allFinite()) return false;
  const TransitionMatrix phi =
      exponential.topLeftCorner<ErrorStateDim, ErrorStateDim>();
  const Covariance discrete_noise =
      exponential.topRightCorner<ErrorStateDim, ErrorStateDim>() *
      phi.transpose();
  const Covariance propagated = phi * prior * phi.transpose() + discrete_noise;
  covariance = 0.5 * propagated + 0.5 * propagated.transpose();
  return ValidCovariance(covariance);
}

}  // namespace

bool Predictor::SetState(const SensorState& state) {
  if (state.timestamp_ != state.imu_.meas_ts_ns ||
      !state.nominal_state_.AllFinite() || !ValidImu(state.imu_) ||
      !state.gravity_.allFinite() || state.gravity_.norm() < 9 ||
      state.gravity_.norm() > 11 || !ValidCovariance(state.covariance_)) {
    return false;
  }
  SensorState next = state;
  if (!next.nominal_state_.set_q(state.nominal_state_.q())) return false;
  next.covariance_ =
      0.5 * state.covariance_ + 0.5 * state.covariance_.transpose();
  next.imu_.meas_ts_s = static_cast<double>(next.timestamp_) * 1e-9;
  state_ = next;
  has_state_ = true;
  return true;
}

bool Predictor::SetState(const NominalState& state,
                         const Covariance& covariance, const Imu& imu) {
  SensorState next;
  next.timestamp_ = imu.meas_ts_ns;
  next.nominal_state_ = state;
  next.covariance_ = covariance;
  next.imu_ = imu;
  return SetState(next);
}

bool Predictor::SetNoiseCovariance(const NoiseCovariance& noise) {
  if (!ValidCovariance(noise)) return false;
  noise_ = (0.5 * noise + 0.5 * noise.transpose()).eval();
  return true;
}

bool Predictor::Predict(const Imu& imu, IntegrationMethod method) {
  if (!has_state_ || imu.meas_ts_ns <= state_.timestamp_ || !ValidImu(imu)) {
    return false;
  }
  const double dt =
      static_cast<double>(imu.meas_ts_ns - state_.timestamp_) * 1e-9;
  const auto& previous = state_.nominal_state_;
  SensorState next = state_;
  Eigen::Quaterniond midpoint_q;
  switch (method) {
    case IntegrationMethod::kMidpoint:
      if (!IntegrateMidpoint(previous, state_.imu_, imu, dt, state_.gravity_,
                             next.nominal_state_, midpoint_q))
        return false;
      break;
    case IntegrationMethod::kRK4: {
      Imu midpoint_imu;
      midpoint_imu.acc = 0.5 * state_.imu_.acc + 0.5 * imu.acc;
      midpoint_imu.gyr = 0.5 * state_.imu_.gyr + 0.5 * imu.gyr;
      NominalState midpoint_state;
      // 单独积分半步获取中点姿态，避免把 RK4 的二阶阶段值当成准确中点。
      if (!IntegrateRK4(previous, state_.imu_, midpoint_imu, 0.5 * dt,
                        state_.gravity_, midpoint_state) ||
          !IntegrateRK4(previous, state_.imu_, imu, dt, state_.gravity_,
                        next.nominal_state_)) {
        return false;
      }
      midpoint_q = midpoint_state.q();
      break;
    }
    default:
      return false;
  }
  const Eigen::Vector3d acc =
      0.5 * state_.imu_.acc + 0.5 * imu.acc - previous.ba();
  const Eigen::Vector3d gyro =
      0.5 * state_.imu_.gyr + 0.5 * imu.gyr - previous.bg();
  if (!PropagateCovariance(state_.covariance_, noise_, midpoint_q, acc, gyro,
                           dt, next.covariance_))
    return false;
  next.timestamp_ = imu.meas_ts_ns;
  next.imu_ = imu;
  next.imu_.meas_ts_s = static_cast<double>(imu.meas_ts_ns) * 1e-9;
  state_ = next;
  return true;
}

}  // namespace Localization
}  // namespace SLAM
