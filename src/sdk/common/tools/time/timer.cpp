#include "common/tools/time/timer.h"

#include <cmath> // std::floor/std::round
#include <string>

namespace SLAM {
namespace Common {

void Timer::Start(double freq_control_time) {
  freq_control_time_ = freq_control_time;
  start_time_ = Now();
}
void Timer::End(const std::string &task, int log_level) {
  Time tmp_now = Now();
  Time elaps_time = tmp_now - start_time_;
  duration_time_ += elaps_time;
  time_cnt_++;
  if ((tmp_now - last_record_time_).ToSec() * 1e3 < freq_control_time_) {
    return;
  }
  std::string log_text = "[" + task + "] " + "elapsed_time: " +
                         std::to_string(duration_time_.ToSec() * 1e3 / time_cnt_) + " ms";

  switch (log_level) {
  case 0:
    LOG(INFO) << "[TIMER] " << log_text;
    break;
  case 1:
    LOG(WARNING) << "[TIMER] " << log_text;
    break;
  case 2:
    LOG(ERROR) << "[TIMER] " << log_text;
    break;
  default:
    LOG(INFO) << "[TIMER] " << log_text;
    break;
  }
  time_cnt_ = 0;
  duration_time_ = Time();
  last_record_time_ = tmp_now;
}

void Timer::End(const std::string &task, double log_print_thres, int log_level) {
  Time tmp_now = Now();
  Time elaps_time = tmp_now - start_time_;
  duration_time_ += elaps_time;
  time_cnt_++;
  if ((tmp_now - last_record_time_).ToSec() * 1e3 < freq_control_time_) {
    return;
  }
  double average_time = duration_time_.ToSec() * 1e3 / time_cnt_;
  if (average_time > log_print_thres) {
    std::string log_text =
        "[" + task + "] " + "elapsed_time over: " + std::to_string(average_time) + " ms";

    switch (log_level) {
    case 0:
      LOG(INFO) << "[TIMER] " << log_text;
      break;
    case 1:
      LOG(WARNING) << "[TIMER] " << log_text;
      break;
    case 2:
      LOG(ERROR) << "[TIMER] " << log_text;
      break;
    default:
      LOG(INFO) << "[TIMER] " << log_text;
      break;
    }
  }
  time_cnt_ = 0;
  duration_time_ = Time();
  last_record_time_ = tmp_now;
}

} // namespace Common
} // namespace SLAM
