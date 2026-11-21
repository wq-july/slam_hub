#pragma once

#include <cstddef>
#include <cstdint>
#include <deque>
#include <map>
#include <optional>

#include "common/observation.hpp"
#include "modules/imu/predictor.hpp"

namespace SLAM::Localization {

enum class ObservationUpdateResult {
  kAccepted,
  kRejected,
  kNotInitialized,
  kBeforeInitialization,
  kInvalidObservation,
  kOutsideHistory,
  kFuture,
  kPredictionFailed
};

// Single-writer filter timeline. The owner serializes prediction, updates and
// snapshot reads.
class Filter {
 public:
  explicit Filter(std::size_t imu_history_capacity = 256);
  bool SetNoiseCovariance(const NoiseCovariance& noise);
  bool SetInitialState(const SensorState& state, uint64_t initialization_time);
  // Advance on every new IMU, even when no observation is available.
  bool Predict(const Imu& imu);
  // Insert one raw observation and recalculate the affected historical suffix.
  // Rejected measurement updates retain the prior and remain in history.
  // 如需诊断，applied 指向本次观测的回放结果，须在下一次修改滤波器前读取。
  ObservationUpdateResult Update(Observation observation,
                                  const Observation** applied = nullptr);
  void Reset();

  bool has_state() const { return predictor_.has_state(); }
  const SensorState& state() const { return predictor_.state(); }
  std::optional<SensorState> StateAt(uint64_t timestamp) const;
  const std::map<uint64_t, SensorState>& history() const { return states_; }
  // 图末节点之前只补齐历史查询，滤波回放仍从初始化时刻向后。
  void MergeOptimizedHistory(const std::vector<SensorState>& nodes,
                             const std::vector<Imu>& imus);
  // Earliest changed timestamp since the previous publication.
  std::optional<uint64_t> TakeChangedTime();
  static constexpr uint64_t kMaxImuGapNs = 100'000'000;

 private:
  bool ReplayFrom(const SensorState& base, uint64_t latest);
  bool Advance(const Imu& imu);
  bool PredictTo(uint64_t timestamp);
  bool Correct(Observation& observation);
  bool ApplyCorrection(Observation& observation, SensorState& state) const;
  void StoreState();
  void PruneHistory();

  std::size_t imu_history_capacity_;
  uint64_t initialization_time_ = 0;
  Predictor predictor_;
  std::map<uint64_t, SensorState> states_;
  std::multimap<uint64_t, Observation> observations_;
  std::deque<Imu> imus_;
  std::optional<uint64_t> changed_from_;
};

}  // namespace SLAM::Localization
