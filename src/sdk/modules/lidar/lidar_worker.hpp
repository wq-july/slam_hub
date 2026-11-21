#pragma once

#include <atomic>
#include <condition_variable>
#include <deque>
#include <functional>
#include <mutex>
#include <thread>

#include "common/timestamp_queue.hpp"
#include "modules/imu/imu_history.hpp"
#include "modules/lidar/lidar_processor.hpp"
#include "modules/lidar/static_lidar_calibration.hpp"

namespace SLAM::Localization {

class LidarWorker {
 public:
  struct Job {
    std::shared_ptr<const PointCloud> cloud;
    std::vector<Imu> imus;
    SensorState prediction;
    std::shared_ptr<const LocalMapView> map;
    bool stationary = false;
  };
  explicit LidarWorker(const LocalizationConfig& config,
                       TimestampQueue<Observation>& observations,
                       TimestampQueue<Observation>* graph_observations = nullptr);
  ~LidarWorker();

  bool SetPointCloud(std::shared_ptr<const PointCloud> cloud);
  bool CanDispatch() const;
  bool NeedsFullStaticReference() const {
    return initializing_.load() && !has_static_reference_.load();
  }
  bool Advance(const ImuHistory& imus, std::optional<uint64_t> prediction_ready,
               const std::function<std::optional<SensorState>(uint64_t)>& state_at,
               std::shared_ptr<const LocalMapView> map,
               std::optional<uint64_t> moving_since, uint64_t min_time);
  bool AdvanceInitialization(const ImuHistory& imus,
                             std::optional<uint64_t> moving_since);
  StaticLidarSnapshot StaticStatistics() const;
  void FinishInitialization();
  void SetInputEvictionEnabled(bool enabled);
  void PauseDispatch(bool pause);
  std::vector<std::shared_ptr<const PointCloud>> PendingClouds(
      uint64_t after, uint64_t through) const;
  void DiscardThrough(uint64_t through);
  void Reset();
  void Flush();

 private:
  void PublishGravity(uint64_t timestamp,
                      const StructuralGravityMeasurement& measurement);
  void PublishObservation(LidarFrame frame, const Job& job);
  void Run();

  const LidarProcessor processor_;
  TimestampQueue<Observation>& observations_;
  TimestampQueue<Observation>* graph_observations_;
  std::atomic<bool> initializing_{true};
  std::atomic<bool> has_static_reference_{false};
  StaticLidarCalibration calibration_;
  mutable std::mutex calibration_mutex_;
  bool stationary_segment_ = false;
  uint64_t last_gravity_time_ = 0;
  mutable std::mutex mutex_;
  std::condition_variable changed_, idle_;
  bool stopping_ = false, working_ = false, dispatch_paused_ = false;
  bool input_eviction_enabled_ = true;
  std::optional<Job> job_;
  std::deque<std::shared_ptr<const PointCloud>> inputs_;
  std::thread thread_;
};

}  // namespace SLAM::Localization
