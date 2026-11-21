#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <cmath>

#include "common/gravity.hpp"
#include "common/sensor/imu.hpp"

namespace SLAM {
namespace Localization {

namespace StateLayout {

// 误差状态：[δp, δv, δθ, δbg, δba, δk_w]。
inline constexpr int ErrorPosition = 0;
inline constexpr int ErrorVelocity = ErrorPosition + 3;
inline constexpr int ErrorRotation = ErrorVelocity + 3;
inline constexpr int ErrorGyroBias = ErrorRotation + 3;
inline constexpr int ErrorAccelBias = ErrorGyroBias + 3;
inline constexpr int InertialErrorDim = ErrorAccelBias + 3;
inline constexpr int ErrorWheelScale = InertialErrorDim;
inline constexpr int ErrorStateDim = ErrorWheelScale + 1;

// 名义状态：[p, v, q_xyzw, bg, ba, k_w]，四元数存储占 4 维。
inline constexpr int NominalPosition = 0;
inline constexpr int NominalVelocity = NominalPosition + 3;
inline constexpr int NominalQuaternion = NominalVelocity + 3;
inline constexpr int NominalGyroBias = NominalQuaternion + 4;
inline constexpr int NominalAccelBias = NominalGyroBias + 3;
inline constexpr int NominalWheelScale = NominalAccelBias + 3;
inline constexpr int NominalStateDim = NominalWheelScale + 1;

// 连续时间噪声：[n_g(3), n_a(3), n_bg(3), n_ba(3), n_kw(1)]。
inline constexpr int GyroNoise = 0;
inline constexpr int AccelNoise = GyroNoise + 3;
inline constexpr int GyroBiasNoise = AccelNoise + 3;
inline constexpr int AccelBiasNoise = GyroBiasNoise + 3;
inline constexpr int WheelScaleNoise = AccelBiasNoise + 3;
inline constexpr int NoiseDim = WheelScaleNoise + 1;

}  // namespace StateLayout

using Covariance = Eigen::Matrix<double, StateLayout::ErrorStateDim,
                                 StateLayout::ErrorStateDim>;
using TransitionMatrix = Eigen::Matrix<double, StateLayout::ErrorStateDim,
                                       StateLayout::ErrorStateDim>;
// 观测对误差状态的雅可比：行数随观测维度变化，列数由 StateLayout 定义。
using ObservationMatrix =
    Eigen::Matrix<double, Eigen::Dynamic, StateLayout::ErrorStateDim>;

// E[n(t)n(t')^T] = Qc δ(t-t')。对角元素为噪声密度的平方，
// 不是单帧方差，也不预乘 dt；允许各轴、各噪声之间存在相关性。
using NoiseCovariance =
    Eigen::Matrix<double, StateLayout::NoiseDim, StateLayout::NoiseDim>;

// 轮速尺度为无量纲加性误差，其余状态沿用惯性误差约定。
// - δp、δv 在世界系，δθ 为旋转向量（rad，右乘约定），δbg、δba 在 IMU 系。
// - 名义状态（位置/速度/姿态/偏差）与时间戳由滤波器管理，本类只承载误差。
class ErrorState {
 public:
  using ErrorVector = Eigen::Matrix<double, StateLayout::ErrorStateDim, 1>;

  ErrorState() = default;
  explicit ErrorState(const ErrorVector& error) : error_(error) {}

  // 分量访问返回独立副本；修改状态时使用对应的 set_* 方法。
  Eigen::Vector3d dp() const {
    return error_.segment<3>(StateLayout::ErrorPosition);
  }
  void set_dp(const Eigen::Vector3d& value) {
    error_.segment<3>(StateLayout::ErrorPosition) = value;
  }

  Eigen::Vector3d dv() const {
    return error_.segment<3>(StateLayout::ErrorVelocity);
  }
  void set_dv(const Eigen::Vector3d& value) {
    error_.segment<3>(StateLayout::ErrorVelocity) = value;
  }

  Eigen::Vector3d dr() const {
    return error_.segment<3>(StateLayout::ErrorRotation);
  }
  void set_dr(const Eigen::Vector3d& value) {
    error_.segment<3>(StateLayout::ErrorRotation) = value;
  }

  Eigen::Vector3d dbg() const {
    return error_.segment<3>(StateLayout::ErrorGyroBias);
  }
  void set_dbg(const Eigen::Vector3d& value) {
    error_.segment<3>(StateLayout::ErrorGyroBias) = value;
  }

  Eigen::Vector3d dba() const {
    return error_.segment<3>(StateLayout::ErrorAccelBias);
  }
  void set_dba(const Eigen::Vector3d& value) {
    error_.segment<3>(StateLayout::ErrorAccelBias) = value;
  }
  double dwheel_scale() const { return error_[StateLayout::ErrorWheelScale]; }
  void set_dwheel_scale(double value) {
    error_[StateLayout::ErrorWheelScale] = value;
  }

  // 整体访问返回只读引用，其生命周期依赖当前对象。
  const ErrorVector& vector() const { return error_; }
  void set_vector(const ErrorVector& value) { error_ = value; }

  void Reset() { error_.setZero(); }
  bool AllFinite() const { return error_.allFinite(); }

 private:
  ErrorVector error_ = ErrorVector::Zero();
};

// 名义状态：[p_w, v_w, q_wb(x, y, z, w), bg_b, ba_b, k_w]。
// q_wb 使用 Eigen 的 Hamilton 约定，将 IMU 系向量旋转到世界系。
// 时间戳、协方差和重力由滤波器管理。
class NominalState {
 public:
  using StateVector = Eigen::Matrix<double, StateLayout::NominalStateDim, 1>;

  NominalState() { Reset(); }

  // 分量访问返回副本，修改通过 set_* 方法完成。
  Eigen::Vector3d p() const {
    return state_.segment<3>(StateLayout::NominalPosition);
  }
  void set_p(const Eigen::Vector3d& value) {
    state_.segment<3>(StateLayout::NominalPosition) = value;
  }

  Eigen::Vector3d v() const {
    return state_.segment<3>(StateLayout::NominalVelocity);
  }
  void set_v(const Eigen::Vector3d& value) {
    state_.segment<3>(StateLayout::NominalVelocity) = value;
  }

  Eigen::Quaterniond q() const {
    // Eigen 从四维向量构造四元数时使用 xyzw 顺序。
    return Eigen::Quaterniond(
        state_.segment<4>(StateLayout::NominalQuaternion));
  }
  // 接受有限且非零的四元数并归一化；失败时保持原状态。
  bool set_q(const Eigen::Quaterniond& value);

  Eigen::Vector3d bg() const {
    return state_.segment<3>(StateLayout::NominalGyroBias);
  }
  void set_bg(const Eigen::Vector3d& value) {
    state_.segment<3>(StateLayout::NominalGyroBias) = value;
  }

  Eigen::Vector3d ba() const {
    return state_.segment<3>(StateLayout::NominalAccelBias);
  }
  void set_ba(const Eigen::Vector3d& value) {
    state_.segment<3>(StateLayout::NominalAccelBias) = value;
  }
  double wheel_scale() const { return state_[StateLayout::NominalWheelScale]; }
  void set_wheel_scale(double value) {
    state_[StateLayout::NominalWheelScale] = value;
  }

  const StateVector& vector() const { return state_; }
  // 检查整个向量并归一化姿态；失败时保持原状态。
  bool set_vector(const StateVector& value);

  void Reset() {
    state_.setZero();
    state_(StateLayout::NominalQuaternion + 3) = 1.0;
    state_(StateLayout::NominalWheelScale) = 1.0;
  }
  bool AllFinite() const { return state_.allFinite() && wheel_scale() > 0; }

  // 欧氏状态加上对应误差，q <- q * ExpQuat(dr)；尺度必须保持为正。
  // 不清零 error，也不重置协方差；无效输入或非有限结果返回 false，状态不变。
  bool InjectError(const ErrorState& error);

 private:
  StateVector state_;
};

inline bool NominalState::set_q(const Eigen::Quaterniond& value) {
  if (!value.coeffs().allFinite()) return false;
  const double norm = value.coeffs().stableNorm();
  if (!std::isfinite(norm) || norm == 0.0) return false;
  state_.segment<4>(StateLayout::NominalQuaternion) = value.coeffs() / norm;
  return true;
}

inline bool NominalState::set_vector(const StateVector& value) {
  if (!value.allFinite()) return false;
  NominalState updated;
  updated.state_ = value;
  if (!updated.AllFinite() || !updated.set_q(updated.q())) return false;
  state_ = updated.state_;
  return true;
}

inline bool NominalState::InjectError(const ErrorState& error) {
  if (!AllFinite() || !error.AllFinite()) return false;

  const Eigen::Vector3d rotation = error.dr();
  const double angle = rotation.stableNorm();
  if (!std::isfinite(angle)) return false;

  // 零旋转直接使用单位四元数，避免归一化零轴；其余使用完整指数映射。
  Eigen::Quaterniond delta_q = Eigen::Quaterniond::Identity();
  if (angle > 0.0) {
    delta_q = Eigen::AngleAxisd(angle, rotation / angle);
  }

  NominalState updated = *this;
  updated.set_p(p() + error.dp());
  updated.set_v(v() + error.dv());
  updated.set_bg(bg() + error.dbg());
  updated.set_ba(ba() + error.dba());
  updated.set_wheel_scale(wheel_scale() + error.dwheel_scale());
  if (!updated.AllFinite() || !updated.set_q(q() * delta_q)) return false;
  state_ = updated.state_;
  return true;
}

struct SensorState {
  uint64_t timestamp_{0ull};
  NominalState nominal_state_;
  // 完整 16 维误差协方差，包含轮速尺度及其与惯性状态的交叉项。
  // 单位阵仅是占位先验，初始化时应根据测量及零偏先验设置各块。
  Covariance covariance_ = Covariance::Identity();
  Imu imu_;
  // 会话内使用的已知 ENU 正常重力；随状态快照保存，确保回放/去畸变一致。
  // 它是地理模型参数，不是独立在线估计的误差状态。
  Eigen::Vector3d gravity_ = StandardGravityEnu();
};

}  // namespace Localization
}  // namespace SLAM
