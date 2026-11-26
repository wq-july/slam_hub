#pragma once

#include <cmath>
#include <cstddef>
#include <string>

namespace SLAM::Localization {
struct RecordingConfig {
  bool enabled = false;
  bool refine_map_on_exit = false;
  std::string directory = "output";
  double map_voxel_size_m = .3;
  std::size_t queue_capacity = 128;
  std::size_t queue_bytes = 64 * 1024 * 1024;
  bool IsValid() const {
    return !directory.empty() && std::isfinite(map_voxel_size_m) &&
           map_voxel_size_m >= .01 && map_voxel_size_m <= 10 &&
           queue_capacity > 0 && queue_bytes > 0;
  }
};
}  // namespace SLAM::Localization
