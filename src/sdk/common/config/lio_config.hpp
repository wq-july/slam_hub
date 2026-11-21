#pragma once
#include <cmath>
#include <cstddef>
#include <initializer_list>
namespace SLAM::Localization {
struct LioConfig {
  double static_duration_s = 5;
  double window_duration_s = 5;  // 起步后最短收集时长，也是图窗口的最大跨度。
  double keyframe_interval_s = .125;
  std::size_t max_keyframes = 40, max_points = 2000, min_matches = 30;
  bool redeskew_each_iteration = true;
  bool structural_gravity_enabled = true;
  double structural_gravity_std_rad = .01308996938995747;  // 0.75°，含外参与立面误差。
  double structural_gravity_max_angle_rad = .3490658503988659;  // 20°，候选筛选。
  // 可选的初始化激励门控。默认不等待转弯，先用当前初值启动滤波。
  bool require_motion_excitation = false;
  double initialization_min_turn_rad = 1.0471975511965976;
  double initialization_lateral_std_m = 1.0;
  double initialization_lateral_sigma = 2.0;
  double voxel_size_m = .2, correspondence_distance_m = 1;
  double geometry_sigma_m = .05, huber = 2.5;
  // 同一帧共享的地图/配准误差，不能随匹配点数增大被平均为零。
  double registration_position_std_m = .1;
  double registration_rotation_std_rad =
      .008726646259971648;  // 0.5°，初始调参值。
  double gyro_noise_floor = .001, accel_noise_floor = .03;
  double gyro_walk_floor = .0001, accel_walk_floor = .001;
  double static_gyro_limit = .05, static_accel_std_limit = .15;
  double static_accel_norm_tolerance = .5;
  double max_bg_std = .05, max_ba_std = .3;
  double map_radius_m = 50, map_height_m = 10;
  bool IsValid() const {
    for (double v : {static_duration_s,
                     window_duration_s,
                     keyframe_interval_s,
                     structural_gravity_std_rad,
                     structural_gravity_max_angle_rad,
                     initialization_min_turn_rad,
                     initialization_lateral_std_m,
                     initialization_lateral_sigma,
                     voxel_size_m,
                     correspondence_distance_m,
                     geometry_sigma_m,
                     registration_position_std_m,
                     registration_rotation_std_rad,
                     huber,
                     gyro_noise_floor,
                     accel_noise_floor,
                     gyro_walk_floor,
                     accel_walk_floor,
                     static_gyro_limit,
                     static_accel_std_limit,
                     static_accel_norm_tolerance,
                     max_bg_std,
                     max_ba_std,
                     map_radius_m,
                     map_height_m})
      if (!std::isfinite(v) || v <= 0) return false;
    return structural_gravity_max_angle_rad < .7853981633974483 &&
           structural_gravity_std_rad < structural_gravity_max_angle_rad &&
           initialization_min_turn_rad <= 3.141592653589793 &&
           static_duration_s <= 60 &&
           window_duration_s >= keyframe_interval_s &&
           window_duration_s <= 120 && max_keyframes >= 3 &&
           max_keyframes <= 100 && min_matches >= 6 &&
           max_points >= min_matches && max_points <= 20000;
  }
};
}  // namespace SLAM::Localization
