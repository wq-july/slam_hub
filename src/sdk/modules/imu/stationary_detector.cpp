#include "modules/imu/stationary_detector.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>

namespace SLAM::Localization {
namespace {
constexpr uint64_t kMaxImuGapNs = 100'000'000;
constexpr size_t kMaxStates = 100000;

SampleStatistics<6>::Vector ImuSample(const Imu& imu) {
  SampleStatistics<6>::Vector sample;
  sample << imu.acc, imu.gyr;
  return sample;
}
}  // namespace
StationaryDetector& StationaryDetector::GetInstance() {
  static StationaryDetector detector;
  return detector;
}
bool StationaryDetector::Init(const StationaryConfig& config, double gravity) {
  if (!config.IsValid() || !std::isfinite(gravity) || gravity <= 0) return false;
  std::lock_guard<std::mutex> lock(mutex_);
  if (active_) return false;
  config_ = config;
  gravity_ = gravity;
  active_ = true;
  return true;
}
void StationaryDetector::Stop() {
  std::lock_guard<std::mutex> lock(mutex_);
  active_ = false;
  imus_.clear();
  states_.clear();
  imu_statistics_ = {};
  stationary_statistics_.reset();
  startup_statistics_.reset();
}
void StationaryDetector::Reset() {
  std::lock_guard<std::mutex> lock(mutex_);
  imus_.clear();
  states_.clear();
  imu_statistics_ = {};
  stationary_statistics_.reset();
  startup_statistics_.reset();
}
bool StationaryDetector::Ready() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return active_ && imus_.size() == kWindowSamples;
}
std::optional<ImuStaticStatistics> StationaryDetector::Statistics() const {
  std::lock_guard<std::mutex> lock(mutex_);
  if (!active_ || imus_.size() < kWindowSamples) return {};
  return ImuStaticStatistics{imus_.front().meas_ts_ns, imus_.back(),
                             imu_statistics_};
}
std::optional<ImuStaticStatistics>
StationaryDetector::LastStationaryStatistics() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return stationary_statistics_;
}
std::optional<ImuStaticStatistics> StationaryDetector::StartupStatistics() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return startup_statistics_ ? startup_statistics_ : stationary_statistics_;
}
std::optional<uint64_t> StationaryDetector::FirstMotionTime() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return startup_statistics_ ? startup_statistics_->motion_begin : std::nullopt;
}
void StationaryDetector::AddImu(const Imu& imu) {
  if (!imu.acc.allFinite() || !imu.gyr.allFinite()) return;
  std::lock_guard<std::mutex> lock(mutex_);
  if (!active_ || (!imus_.empty() && imu.meas_ts_ns <= imus_.back().meas_ts_ns))
    return;
  const bool gap =
      !imus_.empty() && imu.meas_ts_ns - imus_.back().meas_ts_ns > kMaxImuGapNs;
  if (gap) {
    imus_.clear();
    imu_statistics_ = {};
    stationary_statistics_.reset();
    startup_statistics_.reset();
  }
  imus_.emplace_back(imu);
  imu_statistics_.Add(ImuSample(imu));
  if (imus_.size() > kWindowSamples) {
    imu_statistics_.Remove(ImuSample(imus_.front()));
    imus_.pop_front();
  }
  const auto& stats = imu_statistics_;
  const auto& mean = stats.Mean();
  const auto variance = stats.Variance(StatisticsNormalization::kPopulation);
  const double acc_std_limit = config_.accel_std_limit_mps2;
  const double gyro_std_limit = config_.gyro_std_limit_rad_s;
  const bool ready = imus_.size() == kWindowSamples;
  const bool quiet =
      ready && variance.head<3>().sum() <= acc_std_limit * acc_std_limit &&
      variance.tail<3>().sum() <= gyro_std_limit * gyro_std_limit &&
      mean.tail<3>().norm() <= config_.gyro_mean_limit_rad_s &&
      std::abs(mean.head<3>().norm() - gravity_) <=
          config_.accel_norm_tolerance_mps2;
  if (quiet) {
    if (stationary_statistics_ && !states_.empty() &&
        states_.back().state == MotionState::kStationary) {
      stationary_statistics_->samples.Add(ImuSample(imu));
      stationary_statistics_->last = imu;
    } else {
      stationary_statistics_ =
          ImuStaticStatistics{imus_.front().meas_ts_ns, imu, stats};
    }
  } else if (ready && stationary_statistics_ && !startup_statistics_) {
    startup_statistics_ = stationary_statistics_;
    startup_statistics_->motion_begin = imu.meas_ts_ns;
  }
  states_.push_back({imu.meas_ts_ns, !ready ? MotionState::kUnknown
                      : quiet ? MotionState::kStationary : MotionState::kMoving});
  if (states_.size() > kMaxStates) states_.pop_front();
}
MotionState StationaryDetector::StateAt(uint64_t time) const {
  std::lock_guard<std::mutex> lock(mutex_);
  const auto right = std::lower_bound(
      states_.begin(), states_.end(), time,
      [](const Entry& state, uint64_t t) { return state.timestamp < t; });
  if (right == states_.end()) return MotionState::kUnknown;
  if (right->timestamp == time) return right->state;
  if (right == states_.begin()) return MotionState::kUnknown;
  const auto left = std::prev(right);
  if (left->state == MotionState::kUnknown ||
      right->state == MotionState::kUnknown ||
      right->timestamp - left->timestamp > kMaxImuGapNs)
    return MotionState::kUnknown;
  if (left->state != right->state)
    return MotionState::kMoving;
  return left->state;
}
}  // namespace SLAM::Localization
