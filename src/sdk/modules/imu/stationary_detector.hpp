#pragma once
#include <cstddef>
#include <deque>
#include <mutex>
#include <optional>

#include "common/config/stationary_config.hpp"
#include "common/gravity.hpp"
#include "common/sensor/imu.hpp"

namespace SLAM::Localization {
// 使用 Welford 更新三轴均值与合成方差，支持滑窗移除最早一帧。
struct ImuStatistics {
  void Add(const Imu& imu);
  void Remove(const Imu& imu);
  size_t count = 0;
  Eigen::Vector3d acc = Eigen::Vector3d::Zero();
  Eigen::Vector3d gyro = Eigen::Vector3d::Zero();
  Eigen::Vector3d acc_m2 = Eigen::Vector3d::Zero();
  Eigen::Vector3d gyro_m2 = Eigen::Vector3d::Zero();
  Eigen::Vector3d AccelVariance() const;
  Eigen::Vector3d GyroVariance() const;
};

enum class MotionState : uint8_t { kUnknown, kMoving, kStationary };

struct ImuStaticStatistics {
  uint64_t begin = 0;
  Imu last;
  ImuStatistics samples;
};

// 进程内单一 IMU 时间轴。窗口、统计和状态记录由同一把锁保护。
class StationaryDetector {
 public:
  static StationaryDetector& GetInstance();
  bool Init(const StationaryConfig& config, double gravity);
  void Stop();
  void Reset();
  void AddImu(const Imu& imu);
  bool Ready() const;
  std::optional<ImuStaticStatistics> Statistics() const;
  std::optional<ImuStaticStatistics> LastStationaryStatistics() const;
  MotionState StateAt(uint64_t timestamp) const;
  static constexpr std::size_t kWindowSamples = 160;

 private:
  StationaryDetector() = default;
  struct Entry {
    uint64_t timestamp;
    MotionState state;
  };
  StationaryConfig config_;
  mutable std::mutex mutex_;
  bool active_ = false;
  double gravity_ = kStandardGravity;
  std::deque<Imu> imus_;
  std::deque<Entry> states_;
  ImuStatistics imu_statistics_;
  std::optional<ImuStaticStatistics> stationary_statistics_;
};
}  // namespace SLAM::Localization
