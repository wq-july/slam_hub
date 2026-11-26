#pragma once
#include <cmath>
#include <cstddef>
#include <initializer_list>

namespace SLAM::Localization {
struct MappingConfig {
  double keyframe_distance_m = .5, keyframe_angle_rad = .0872664625997165;
  double keyframe_min_interval_s = .2;
  double submap_distance_m = 20, submap_voxel_size_m = .2;
  std::size_t submap_keyframes = 30, local_keyframes = 50;
  std::size_t max_points_per_voxel = 256, max_points_per_leaf = 16;
  double graph_period_s = 5, gnss_period_s = 1;
  double relative_position_std_m = .2, relative_yaw_std_rad = .0174532925199433;
  bool loop_closure_enabled = false;
  double loop_search_radius_m = 10, loop_min_time_s = 30;
  bool IsValid() const {
    for (double v :
         {keyframe_distance_m, keyframe_angle_rad, keyframe_min_interval_s,
          submap_distance_m, submap_voxel_size_m, graph_period_s, gnss_period_s,
          relative_position_std_m, relative_yaw_std_rad, loop_search_radius_m,
          loop_min_time_s})
      if (!std::isfinite(v) || v <= 0) return false;
    return keyframe_min_interval_s >= .05 && keyframe_angle_rad <= 1 &&
           submap_distance_m >= keyframe_distance_m && submap_keyframes >= 2 &&
           submap_keyframes <= 100 && local_keyframes >= 2 &&
           local_keyframes <= 200 && max_points_per_leaf > 0 &&
           max_points_per_voxel >= max_points_per_leaf &&
           max_points_per_voxel <= 100000;
  }
};
}  // namespace SLAM::Localization
