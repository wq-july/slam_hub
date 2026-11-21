#pragma once
#include <cstdint>
#include <opencv2/core/mat.hpp>

namespace SLAM::Localization {
// Owned OpenCV pixels: CV_8UC1 (gray), CV_8UC3 (BGR), or CV_8UC4 (BGRA).
struct Image {
  uint64_t meas_ts_ns = 0;
  uint64_t recv_ts_ns = 0;
  cv::Mat data;

  bool IsValid() const {
    return meas_ts_ns <= uint64_t(INT64_MAX) && !data.empty() &&
           data.dims == 2 && data.depth() == CV_8U &&
           (data.channels() == 1 || data.channels() == 3 ||
            data.channels() == 4);
  }
};
}  // namespace SLAM::Localization
