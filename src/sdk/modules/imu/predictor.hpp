#pragma once

#include "common/sensor/imu.hpp"
#include "common/state.hpp"

namespace SLAM {
namespace Localization {

// 只做 IMU 名义状态与误差协方差递推；初始估计和观测更新由调用者负责。
// 世界系为 ENU，输入加速度为比力，重力来自 SensorState 的地理模型参数。
class Predictor {
 public:
  enum class IntegrationMethod { kMidpoint, kRK4 };

  // 可在任意时刻重设递推基准（例如观测更新后）。同时替换状态、协方差
  // 和区间起点的 IMU；timestamp_ 必须等于 imu_.meas_ts_ns。
  // 协方差顺序见 StateLayout，包含轮速标定参数；δθ 使用右乘误差。
  bool SetState(const SensorState& state);
  bool SetState(const NominalState& state, const Covariance& covariance,
                const Imu& imu);

  // 要求有限、对称、半正定。默认全零：未设置时只传播已有不确定性。
  // SetState 不会重置噪声；设置失败时保留此前的噪声矩阵。
  bool SetNoiseCovariance(const NoiseCovariance& noise);

  // 使用区间两端的 IMU。中值方案沿用端点世界系加速度平均；RK4 假设
  // 区间内 IMU 测量线性变化，对 p、v、q 联合积分，零偏和轮速参数保持不变。
  // 两种方案的协方差均采用中点冻结 F/G + Van Loan 离散化（二阶）。
  // 尚未 SetState、时间不递增或数值无效时返回 false，当前状态不变。
  bool Predict(const Imu& imu,
               IntegrationMethod method = IntegrationMethod::kMidpoint);

  bool has_state() const { return has_state_; }
  const SensorState& state() const { return state_; }
  const NoiseCovariance& noise_covariance() const { return noise_; }

 private:
  bool has_state_ = false;
  SensorState state_;
  NoiseCovariance noise_ = NoiseCovariance::Zero();
};

}  // namespace Localization
}  // namespace SLAM
