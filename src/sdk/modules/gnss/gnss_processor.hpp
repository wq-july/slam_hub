#pragma once

#include <deque>
#include <mutex>
#include <optional>

#include "common/config/config.hpp"
#include "common/observation.hpp"
#include "common/sensor/gnss.hpp"
#include "common/timestamp_queue.hpp"
#include "modules/gnss/static_gnss_calibration.hpp"
#include "modules/imu/imu_history.hpp"

namespace SLAM::Localization {

// 按测量时刻将静止定位用于统计，将运动定位发布到公共观测队列。
class GnssProcessor {
 public:
  explicit GnssProcessor(
      const GnssPositionConfig& config = {},
      const Eigen::Vector3d& lever_arm = Eigen::Vector3d::Zero());
  GnssProcessor(const LocalizationConfig& config,
                TimestampQueue<Observation>& observations,
                TimestampQueue<Observation>* graph_observations = nullptr,
                const ImuHistory* imus = nullptr);
  // GNSS 三维位置、协方差和滤波状态统一使用 ENU；杆臂仍在 IMU 系。
  std::optional<Observation> Process(const Gnss& gnss,
                                     bool initializing = false) const;
  // 初始化图和持续位置更新共用状态/标准差噪声模型。
  std::optional<Eigen::Vector3d> PositionStd(const Gnss& gnss) const;
  bool SetGnss(const Gnss& gnss, std::optional<uint64_t> imu_ready);
  void Advance(std::optional<uint64_t> imu_ready);
  void FinishInitialization();
  void Reset();
  StaticGnssSnapshot StaticStatistics() const;
  std::optional<uint64_t> MotionSince() const;

 private:
  void AdvanceLocked(uint64_t imu_ready);
  std::optional<Observation> MakeVelocityObservation(const Gnss& gnss) const;
  GnssPositionConfig config_;
  Eigen::Vector3d lever_arm_;
  InitializationConfig initialization_config_;
  TimestampQueue<Observation>* observations_ = nullptr;
  TimestampQueue<Observation>* graph_observations_ = nullptr;
  const ImuHistory* imus_ = nullptr;
  mutable std::mutex mutex_;
  std::deque<Gnss> inputs_;
  StaticGnssCalibration static_calibration_;
  StaticGnssSnapshot last_static_;
  std::optional<uint64_t> motion_since_;
  uint64_t last_gnss_motion_ = 0;
  bool stationary_segment_ = false;
  bool initializing_ = true;
};

}  // namespace SLAM::Localization
