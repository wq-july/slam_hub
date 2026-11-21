#pragma once
#include <optional>

#include "common/config/config.hpp"
#include "common/observation.hpp"
#include "common/sensor/can.hpp"

namespace SLAM::Localization {
// 单帧轮速模型，不维护队列。静止检测由独立模块负责。
class WheelProcessor {
 public:
  explicit WheelProcessor(const LocalizationConfig& config) : config_(config) {}
  std::optional<Observation> Process(const Can& wheel) const;

 private:
  LocalizationConfig config_;
};
}  // namespace SLAM::Localization
