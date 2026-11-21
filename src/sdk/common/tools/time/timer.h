#pragma once

#include <climits> // LONG_MAX
#include <cmath>   // std::floor/std::round
#include <string>

#include "common/tools/time/time.h"

namespace SLAM {
namespace Common {

class Timer {
public:
  Timer() {}
  ~Timer() {}

  /**
   * @brief start to calculate time
   * @param
   *   freq_control_time: duration time between twice output
   */
  void Start(double freq_control_time = 0.0); // ms
  /**
   * @brief end to calculate time
   * @param
   *   task: task name for calculation
   */
  void End(const std::string &task, int log_level = 0);
  void End(const std::string &task, double log_print_thres, int log_level = 0);

private:
  Time start_time_;
  Time last_record_time_;
  Time duration_time_;
  double freq_control_time_ = 0.0;
  uint64_t time_cnt_ = 0;
};

} // namespace Common
} // namespace SLAM
