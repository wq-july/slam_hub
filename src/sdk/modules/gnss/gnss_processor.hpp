#pragma once

#include <deque>
#include <map>
#include <mutex>
#include <optional>
#include <vector>

#include "common/config/config.hpp"
#include "common/observation.hpp"
#include "common/sample_statistics.hpp"
#include "common/sensor/gnss.hpp"
#include "common/sensor/imu.hpp"
#include "common/time_buffer.hpp"

namespace SLAM::Localization {

struct StaticGnssSnapshot {
  std::optional<Gnss> origin;
  std::map<GnssStatus, Eigen::Vector3d> std_by_status;
  std::optional<Eigen::Vector3d> antenna_mean_enu;
  Eigen::Vector3d antenna_std_enu = Eigen::Vector3d::Zero();
};

// 按测量时刻累计静止统计，同时发布合格的位置观测。
class GnssProcessor {
 public:
  explicit GnssProcessor(
      const GnssPositionConfig& config = {},
      const Eigen::Vector3d& lever_arm = Eigen::Vector3d::Zero());
  GnssProcessor(const LocalizationConfig& config,
                TimeBuffer<Observation, std::multimap>& observations,
                const TimeBuffer<Imu, std::deque>* imus = nullptr);
  // GNSS 三维位置、协方差和滤波状态统一使用 ENU；杆臂仍在 IMU 系。
  std::optional<Observation> Process(const Gnss& gnss,
                                     bool initializing = false) const;
  // 初始化图和持续位置更新共用状态/标准差噪声模型。
  std::optional<Eigen::Vector3d> PositionStd(const Gnss& gnss) const;
  bool IsInitializationFix(const Gnss& fix) const;
  bool SetGnss(const Gnss& gnss, std::optional<uint64_t> imu_ready);
  void Advance(std::optional<uint64_t> imu_ready);
  void FinishInitialization();
  void Reset();
  StaticGnssSnapshot StaticStatistics() const;

 private:
  void AdvanceLocked(uint64_t imu_ready);
  std::optional<Observation> MakeVelocityObservation(const Gnss& gnss) const;
  // 静止统计由调用方持有 mutex_ 时读写。
  void AddStaticFix(const Gnss& fix);
  void AccumulateStaticPosition(const Gnss& fix);
  StaticGnssSnapshot MakeStaticSnapshot() const;
  void ResetStaticStatistics();

  struct StaticStatusStatistics {
    SampleStatistics<3> position;
    uint64_t first = 0, last = 0;
  };

  GnssPositionConfig config_;
  Eigen::Vector3d lever_arm_;
  InitializationConfig initialization_config_;
  TimeBuffer<Observation, std::multimap>* observations_ = nullptr;
  const TimeBuffer<Imu, std::deque>* imus_ = nullptr;
  mutable std::mutex mutex_;
  std::deque<Gnss> inputs_;
  std::optional<Gnss> static_origin_;
  std::vector<Gnss> origin_candidates_;
  std::map<GnssStatus, StaticStatusStatistics> static_by_status_;
  SampleStatistics<3> static_antenna_;
  StaticGnssSnapshot last_static_;
  bool stationary_segment_ = false;
  bool initializing_ = true;
};

}  // namespace SLAM::Localization
