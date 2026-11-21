#include <chrono> // std::chrono
#include <cmath>  // std::floor/std::round
#include <mutex>  // std::mutex
#include <utility>

#include "common/tools/time/time.h"

namespace SLAM {
namespace Common {

Time NativeClock::Now() {
  using typename std::chrono::high_resolution_clock;
  using typename std::chrono::nanoseconds;
  auto now_nanosec = std::chrono::time_point_cast<std::chrono::nanoseconds>(
      std::chrono::high_resolution_clock::now());
  return std::move(Time(now_nanosec.time_since_epoch().count()));
}

namespace {
static std::mutex clock_mutex_;
static NativeClock native_clock;
static ClockInterface *global_clock = &native_clock;
} // namespace

Time Now() {
  std::lock_guard<std::mutex> lock(clock_mutex_);
  return global_clock->Now();
}

Time NativeNow() { return NativeClock().Now(); }

void SetGlobalClock(ClockInterface *clock) {
  std::lock_guard<std::mutex> lock(clock_mutex_);
  global_clock = clock;
}

} // namespace Common
} // namespace SLAM
