#pragma once
#include <limits>
#include <optional>
#include <vector>

#include "modules/filter/filter.hpp"
#include "modules/imu/preintegration.hpp"
#include "modules/lidar/lidar_processor.hpp"
namespace SLAM::Localization {
struct HeadingSeed {
  uint64_t timestamp = 0;
  double yaw = 0;
  double std = 0;
  Eigen::Vector3d velocity = Eigen::Vector3d::Zero();
  bool from_position_difference = false;
};
struct InitializationGnssObservation {
  Eigen::Vector3d position;
  Eigen::Vector3d sigma;
  Eigen::Vector3d reported_sigma = Eigen::Vector3d::Constant(
      std::numeric_limits<double>::quiet_NaN());
};
struct InitializationGnssVelocity {
  Eigen::Vector3d velocity;
  Eigen::Vector3d sigma;
};
// 同一测量时刻可以同时承载激光和 GNSS 观测。
struct InitializationFrame {
  SensorState state;
  std::optional<LidarFrame> lidar;
  std::optional<InitializationGnssObservation> gnss;
  std::optional<InitializationGnssVelocity> gnss_velocity = std::nullopt;
};
struct InitializationWindow {
  Eigen::Vector3d gravity = StandardGravityEnu();
  std::vector<InitializationFrame> frames;
  std::vector<Imu> imus;
  double lidar_static_position_std = 0, lidar_static_rotation_std = 0;
  std::optional<HeadingSeed> heading;
  std::optional<NoiseCovariance> process_noise;
  // 静止标定的零偏先验独立于滑窗保留，不能用滑窗首帧的跟踪零偏替代。
  struct GyroBiasPrior {
    uint64_t timestamp = 0;
    Eigen::Vector3d mean = Eigen::Vector3d::Zero();
    double std = 0;
  };
  std::optional<GyroBiasPrior> gyro_bias_prior;
  // 由静止段独立建立，之后仅用原始陀螺传播；不接受初始化 LIO 的反馈。
  // 协方差顺序为右乘姿态误差、陀螺零偏、加速度计零偏。绝不约束 yaw。
  struct StaticImuPrior {
    uint64_t timestamp = 0;
    Eigen::Quaterniond rotation = Eigen::Quaterniond::Identity();
    Eigen::Vector3d bg = Eigen::Vector3d::Zero(), ba = bg;
    Eigen::Matrix<double, 9, 9> covariance =
        Eigen::Matrix<double, 9, 9>::Zero();
  };
  std::optional<StaticImuPrior> static_imu_prior;
  // 真正静止锚点仍在窗口中时启用零速度约束。
  bool starts_static = true;
};
struct InitializationResult {
  HeadingSeed heading;
  // 优化后的状态和关键帧统一为 ENU。
  SensorState state;
  std::vector<InitializationFrame> frames;
  uint64_t observation_start = 0;
  std::optional<NoiseCovariance> process_noise;
  std::optional<Filter> replayed_filter;
  uint64_t map_generation = 0;
};
class InitializationOptimizer {
 public:
  explicit InitializationOptimizer(const LocalizationConfig& config)
      : config_(config) {}
  bool HasSufficientExcitation(const InitializationWindow& window) const;
  std::optional<InitializationResult> Solve(const InitializationWindow& window,
                                            const LidarProcessor& lidar) const;

 private:
  LocalizationConfig config_;
};
}  // namespace SLAM::Localization
