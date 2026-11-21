#include "modules/initialization/initialization_aligner.hpp"

#include <algorithm>

namespace SLAM::Localization {
std::optional<Imu> InitializationAligner::ImuAt(const std::deque<Imu>& imus,
                                                uint64_t time) {
  if (imus.empty() || time < imus.front().meas_ts_ns ||
      time > imus.back().meas_ts_ns)
    return {};
  const auto right = std::lower_bound(
      imus.begin(), imus.end(), time,
      [](const Imu& imu, uint64_t t) { return imu.meas_ts_ns < t; });
  Imu aligned = *right;
  if (right->meas_ts_ns != time) {
    const auto left = std::prev(right);
    const auto dt = right->meas_ts_ns - left->meas_ts_ns;
    if (!dt || dt > Filter::kMaxImuGapNs) return {};
    const double alpha = double(time - left->meas_ts_ns) / dt;
    aligned.acc = (1 - alpha) * left->acc + alpha * right->acc;
    aligned.gyr = (1 - alpha) * left->gyr + alpha * right->gyr;
  }
  aligned.meas_ts_ns = time;
  aligned.meas_ts_s = time * 1e-9;
  if (!aligned.acc.allFinite() || !aligned.gyr.allFinite()) return {};
  return aligned;
}
}  // namespace SLAM::Localization
