#pragma once

#include <deque>
#include <optional>

#include "modules/filter/filter.hpp"

namespace SLAM::Localization {
// 保留测量的原始时间戳，使用连续 IMU 计算同刻状态。
class InitializationAligner {
 public:
  static std::optional<Imu> ImuAt(const std::deque<Imu>& imus, uint64_t time);
};
}  // namespace SLAM::Localization
