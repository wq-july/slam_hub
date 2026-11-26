#pragma once

#include "modules/initialization/initialization.hpp"
#include "modules/imu/stationary_detector.hpp"

namespace SLAM::Localization {

// 离线同步推进同一套处理器，输入对象和观测队列由回灌工具持有。
class InitializationReplay {
 public:
  explicit InitializationReplay(const LocalizationConfig& config)
      : observations_(1000, Observation::UpdatePriority),
        gnss_(config, observations_, &imus_),
        map_(config),
        lidar_(config, observations_),
        initializer_(config) {
    initializer_.SetInputs(imus_, gnss_, observations_);
    initializer_.SetFilter(filter_);
    initializer_.SetLidarWorker(lidar_);
    initializer_.SetMapWorker(map_);
  }

  void SetImu(const Imu& imu) { imus_.Push(imu.meas_ts_ns, imu); }
  void SetGnss(const Gnss& fix) { gnss_.SetGnss(fix, imus_.LatestTime()); }
  void SetPointCloud(std::shared_ptr<const PointCloud> cloud) {
    lidar_.SetPointCloud(std::move(cloud));
  }
  auto BootstrapState() const { return initializer_.BootstrapState(); }
  auto stage() const { return initializer_.stage(); }
  bool IsInitialized() const { return initializer_.IsInitialized(); }
  const auto& states() const { return states_; }
  const SensorState& state() const { return filter_.state(); }
  auto StateAt(uint64_t time) const { return filter_.StateAt(time); }
  bool Process() {
    if (!StationaryDetector::GetInstance().Ready()) return false;
    gnss_.Advance(imus_.LatestTime());
    for (;;) {
      initializer_.Process();
      uint64_t graph_end, map_generation;
      if (initializer_.TakeResult(graph_end, map_generation, &states_))
        return true;
      if (!lidar_.AdvanceInitialization(imus_))
        return false;
      lidar_.Flush();
    }
  }

 private:
  TimeBuffer<Imu, std::deque> imus_{100'000};
  TimeBuffer<Observation, std::multimap> observations_;
  GnssProcessor gnss_;
  MapWorker map_;
  LidarWorker lidar_;
  Filter filter_;
  Initialization initializer_;
  std::vector<SensorState> states_;
};

}  // namespace SLAM::Localization
