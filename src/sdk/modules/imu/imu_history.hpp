#pragma once

#include <algorithm>
#include <deque>
#include <iterator>
#include <mutex>
#include <optional>
#include <vector>

#include "common/sensor/imu.hpp"

namespace SLAM::Localization {

// 前端所有，初始化和激光处理器按测量时间读取这份原始 IMU 历史。
class ImuHistory {
 public:
  void Push(const Imu& imu) {
    std::lock_guard<std::mutex> lock(mutex_);
    samples_.push_back(imu);
    if (samples_.size() > 100'000) samples_.pop_front();
  }

  std::optional<uint64_t> Latest() const {
    std::lock_guard<std::mutex> lock(mutex_);
    if (samples_.empty()) return {};
    return samples_.back().meas_ts_ns;
  }
  std::optional<uint64_t> Oldest() const {
    std::lock_guard<std::mutex> lock(mutex_);
    if (samples_.empty()) return {};
    return samples_.front().meas_ts_ns;
  }

  std::deque<Imu> After(uint64_t time) const {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto first = std::upper_bound(samples_.begin(), samples_.end(), time,
        [](uint64_t t, const Imu& imu) { return t < imu.meas_ts_ns; });
    return {first, samples_.end()};
  }

  std::vector<Imu> Around(uint64_t time, size_t before) const {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto right = std::lower_bound(samples_.begin(), samples_.end(), time,
        [](const Imu& imu, uint64_t t) { return imu.meas_ts_ns < t; });
    const auto first =
        right - std::min<size_t>(before, right - samples_.begin());
    return {first, right == samples_.end() ? right : std::next(right)};
  }

  std::optional<Imu> At(uint64_t time) const {
    const auto samples = Around(time, 1);
    if (samples.empty() || samples.back().meas_ts_ns < time) return {};
    if (samples.back().meas_ts_ns == time) return samples.back();
    if (samples.size() != 2) return {};
    const auto& left = samples.front();
    const auto& right = samples.back();
    const auto dt = right.meas_ts_ns - left.meas_ts_ns;
    if (dt > 100'000'000) return {};
    const double alpha = double(time - left.meas_ts_ns) / dt;
    Imu aligned = left;
    aligned.meas_ts_ns = time;
    aligned.meas_ts_s = time * 1e-9;
    aligned.acc += alpha * (right.acc - left.acc);
    aligned.gyr += alpha * (right.gyr - left.gyr);
    return aligned;
  }

  std::vector<Imu> Between(uint64_t begin, uint64_t end) const {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto less = [](const Imu& imu, uint64_t t) { return imu.meas_ts_ns < t; };
    auto first = std::lower_bound(samples_.begin(), samples_.end(), begin, less);
    if (first != samples_.begin() &&
        (first == samples_.end() || first->meas_ts_ns > begin))
      --first;
    auto last = std::lower_bound(first, samples_.end(), end, less);
    if (last != samples_.end()) ++last;
    return {first, last};
  }

  void Clear() {
    std::lock_guard<std::mutex> lock(mutex_);
    samples_.clear();
  }

 private:
  mutable std::mutex mutex_;
  std::deque<Imu> samples_;
};

}  // namespace SLAM::Localization
