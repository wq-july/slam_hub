#pragma once

#include <cstdint>
namespace SLAM {
namespace Localization {

// 档位信息，直接用来判断车子的前进或者后退方向
enum class GEAR {
  NONE = 0,
  PARK = 1,
  REVERSE = 2,
  NEUTRAL = 3,
  DRIVE = 4,
  LOW = 5
};

struct Can {
  uint64_t frame_id = 0u;

  uint64_t recv_ts_ns = 0u;
  uint64_t meas_ts_ns = 0u;

  double meas_ts_s = 0.0;

  // 后两轮的轮速，暂时先给这俩
  double velocity_rl = 0;
  double velocity_rr = 0;
  bool has_wheel_speed = true;
  // 后两轮的脉冲计数
  uint16_t pulse_rl = 0;
  uint16_t pulse_rr = 0;
  // 累计 uint16 计数器。未提供脉冲时必须为 false，不能把默认零解释成停车。
  bool has_wheel_pulses = false;

  GEAR gear = GEAR::NONE;
};

}  // namespace Localization
}  // namespace SLAM
