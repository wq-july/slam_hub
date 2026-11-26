#pragma once
#include <cstddef>
#include <deque>
#include <mutex>
#include <optional>

#include "common/config/stationary_config.hpp"
#include "common/gravity.hpp"
#include "common/sample_statistics.hpp"
#include "common/sensor/imu.hpp"

namespace SLAM::Localization {
enum class MotionState : uint8_t { kUnknown, kMoving, kStationary };

struct ImuStaticStatistics {
  uint64_t begin = 0;
  Imu last;
  SampleStatistics<6> samples;  // 前三轴为比力，后三轴为角速度。
  std::optional<uint64_t> motion_begin = std::nullopt;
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
  // 首次静转动时固定静止统计和运动首帧，供初始化使用。
  std::optional<ImuStaticStatistics> StartupStatistics() const;
  std::optional<uint64_t> FirstMotionTime() const;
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
  SampleStatistics<6> imu_statistics_;
  std::optional<ImuStaticStatistics> stationary_statistics_;
  std::optional<ImuStaticStatistics> startup_statistics_;
};
}  // namespace SLAM::Localization
