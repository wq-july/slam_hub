#pragma once
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <optional>
#include <vector>

#include "common/sensor/imu.hpp"
#include "common/state.hpp"

namespace SLAM::Localization {
// 公共运动工具统一使用 q_wb、右乘旋转误差和 ENU 重力。
Eigen::Matrix3d SkewMatrix(const Eigen::Vector3d& v);
Eigen::Quaterniond RotationExp(const Eigen::Vector3d& v);
Eigen::Vector3d RotationLog(Eigen::Quaterniond q);
Eigen::Matrix3d RotationRightJacobian(const Eigen::Vector3d& v);
std::optional<Imu> InterpolateImu(const Imu& before, const Imu& at_or_after,
                                 uint64_t time);
std::optional<Imu> InterpolateImu(const std::vector<Imu>& imus, uint64_t time);
// 两个边界都插值，不允许外推或跨越超过 100 ms 的缺口。
std::vector<Imu> SliceImu(const std::vector<Imu>& imus, uint64_t begin,
                          uint64_t end);

struct PreintegratedImu {
  double dt = 0;
  Eigen::Quaterniond rotation = Eigen::Quaterniond::Identity();
  Eigen::Vector3d position = Eigen::Vector3d::Zero();
  Eigen::Vector3d velocity = Eigen::Vector3d::Zero();
  Eigen::Vector3d bg = Eigen::Vector3d::Zero(), ba = Eigen::Vector3d::Zero();
  // 行顺序为位置、速度、右乘旋转；列顺序为 bg、ba。
  Eigen::Matrix<double, 9, 6> bias_jacobian =
      Eigen::Matrix<double, 9, 6>::Zero();
  Eigen::Matrix<double, 9, 9> covariance = Eigen::Matrix<double, 9, 9>::Zero();
  bool Integrate(const std::vector<Imu>& samples,
                 const Eigen::Vector3d& gyro_bias,
                 const Eigen::Vector3d& accel_bias, double gyro_noise,
                 double accel_noise);
  NominalState Predict(
      const NominalState& state,
      const Eigen::Vector3d& gravity = StandardGravityEnu()) const;
};
}  // namespace SLAM::Localization
