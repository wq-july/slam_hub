#pragma once

#include "modules/initialization/initializer.hpp"

namespace SLAM::Localization {

// 离线同步推进同一套处理器，输入对象和观测队列由回灌工具持有。
class InitializationReplay {
 public:
  explicit InitializationReplay(const LocalizationConfig& config)
      : observations_(1000, Observation::UpdatePriority),
        graph_observations_(20'000),
        gnss_(config, observations_, &graph_observations_, &imus_),
        map_(config),
        lidar_(config, observations_, &graph_observations_),
        initializer_(config, imus_, gnss_, &lidar_, observations_, &map_,
                     graph_observations_) {}

  void SetImu(const Imu& imu) { imus_.Push(imu); }
  void SetGnss(const Gnss& fix) { gnss_.SetGnss(fix, imus_.Latest()); }
  void SetPointCloud(std::shared_ptr<const PointCloud> cloud) {
    lidar_.SetPointCloud(std::move(cloud));
  }
  auto BootstrapState() const { return initializer_.BootstrapState(); }
  auto stage() const { return initializer_.stage(); }
  bool IsInitialized() const { return initializer_.IsInitialized(); }
  std::optional<InitializationResult> Process() {
    gnss_.Advance(imus_.Latest());
    if (auto result = initializer_.Process()) return result;
    for (;;) {
      if (!lidar_.AdvanceInitialization(imus_, gnss_.MotionSince()))
        return {};
      lidar_.Flush();
      if (auto result = initializer_.Process()) return result;
    }
  }

 private:
  ImuHistory imus_;
  TimestampQueue<Observation> observations_;
  TimestampQueue<Observation> graph_observations_;
  GnssProcessor gnss_;
  MapWorker map_;
  LidarWorker lidar_;
  Initializer initializer_;
};

}  // namespace SLAM::Localization
