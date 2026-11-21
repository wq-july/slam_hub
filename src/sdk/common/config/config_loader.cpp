#include "common/config/config_loader.hpp"

#include <glog/logging.h>
#include <yaml-cpp/yaml.h>

#include <cmath>
#include <filesystem>
#include <stdexcept>
#include <utility>

namespace SLAM::Localization {
namespace {

Eigen::Isometry3d LoadExtrinsic(const YAML::Node& node,
                                const std::string& name) {
  if (!node.IsDefined()) {
    return Eigen::Isometry3d::Identity();
  }
  const std::string path = "extrinsics." + name;
  if (!node.IsMap()) {
    throw std::runtime_error(path + " must be a map");
  }
  const auto rotation = node["rotation"];
  const auto translation = node["translation"];
  if (!rotation.IsDefined() || !rotation.IsSequence() || rotation.size() != 3) {
    throw std::runtime_error(path + ".rotation must be a 3x3 matrix");
  }
  if (!translation.IsDefined() || !translation.IsSequence() ||
      translation.size() != 3) {
    throw std::runtime_error(path +
                             ".translation must contain 3 values in meters");
  }

  Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();
  for (int row = 0; row < 3; ++row) {
    if (!rotation[row].IsSequence() || rotation[row].size() != 3) {
      throw std::runtime_error(path + ".rotation must be a 3x3 matrix");
    }
    for (int col = 0; col < 3; ++col) {
      transform.linear()(row, col) = rotation[row][col].as<double>();
    }
    transform.translation()(row) = translation[row].as<double>();
  }
  if (!transform.matrix().allFinite()) {
    throw std::runtime_error(path + " must contain only finite values");
  }
  const Eigen::Matrix3d r = transform.rotation();
  if (!(r.transpose() * r).isApprox(Eigen::Matrix3d::Identity(), 1e-6) ||
      std::abs(r.determinant() - 1.0) > 1e-6) {
    throw std::runtime_error(
        path + ".rotation must be orthonormal with determinant +1");
  }
  return transform;
}

}  // namespace

LocalizationConfig LoadConfig(const std::string& file_path) {
  const auto root = YAML::LoadFile(file_path);
  LocalizationConfig config;
  config.schema_version = root["schema_version"].as<int>();
  if (const auto g = root["gravity"]) {
    if (!g.IsMap()) throw std::runtime_error("gravity must be a map");
    config.gravity.use_geodetic =
        g["use_geodetic"].as<bool>(config.gravity.use_geodetic);
    config.gravity.magnitude_mps2 =
        g["magnitude_mps2"].as<double>(config.gravity.magnitude_mps2);
  }
  if (!config.gravity.IsValid())
    throw std::runtime_error("Invalid gravity configuration");
  if (const auto topics = root["topics"]) {
    config.topics.imu = topics["imu"].as<std::string>(config.topics.imu);
    config.topics.odom = topics["odom"].as<std::string>(config.topics.odom);
    config.topics.image = topics["image"].as<std::string>(config.topics.image);
    config.topics.lidar = topics["lidar"].as<std::string>(config.topics.lidar);
    config.topics.gnss = topics["gnss"].as<std::string>(config.topics.gnss);
    config.topics.reference =
        topics["reference"].as<std::string>(config.topics.reference);
  }
  if (const auto node = root["lio"]) {
    if (!node.IsMap()) throw std::runtime_error("lio must be a map");
    auto& options = config.lio;
    options.static_duration_s =
        node["static_duration_s"].as<double>(options.static_duration_s);
    options.window_duration_s =
        node["window_duration_s"].as<double>(options.window_duration_s);
    options.max_keyframes =
        node["max_keyframes"].as<std::size_t>(options.max_keyframes);
    options.keyframe_interval_s =
        node["keyframe_interval_s"].as<double>(options.keyframe_interval_s);
    options.redeskew_each_iteration = node["redeskew_each_iteration"].as<bool>(
        options.redeskew_each_iteration);
    options.structural_gravity_enabled = node["structural_gravity_enabled"]
        .as<bool>(options.structural_gravity_enabled);
    options.structural_gravity_std_rad = node["structural_gravity_std_deg"]
        .as<double>(options.structural_gravity_std_rad * 180 / std::acos(-1.)) *
        std::acos(-1.) / 180;
    options.structural_gravity_max_angle_rad = node["structural_gravity_max_angle_deg"]
        .as<double>(options.structural_gravity_max_angle_rad * 180 / std::acos(-1.)) *
        std::acos(-1.) / 180;
    options.max_points = node["max_points"].as<std::size_t>(options.max_points);
    options.min_matches = node["min_matches"].as<std::size_t>(options.min_matches);
    options.voxel_size_m =
        node["voxel_size_m"].as<double>(options.voxel_size_m);
    options.correspondence_distance_m =
        node["correspondence_distance_m"].as<double>(
            options.correspondence_distance_m);
    options.geometry_sigma_m =
        node["geometry_sigma_m"].as<double>(options.geometry_sigma_m);
    options.registration_position_std_m =
        node["registration_position_std_m"].as<double>(
            options.registration_position_std_m);
    options.registration_rotation_std_rad =
        node["registration_rotation_std_deg"].as<double>(
            options.registration_rotation_std_rad * 180 / std::acos(-1.)) *
        std::acos(-1.) / 180;
    options.huber = node["huber"].as<double>(options.huber);
    options.gyro_noise_floor =
        node["gyro_noise_floor"].as<double>(options.gyro_noise_floor);
    options.accel_noise_floor =
        node["accel_noise_floor"].as<double>(options.accel_noise_floor);
    options.gyro_walk_floor =
        node["gyro_walk_floor"].as<double>(options.gyro_walk_floor);
    options.accel_walk_floor =
        node["accel_walk_floor"].as<double>(options.accel_walk_floor);
    options.static_gyro_limit =
        node["static_gyro_limit"].as<double>(options.static_gyro_limit);
    options.static_accel_std_limit = node["static_accel_std_limit"].as<double>(
        options.static_accel_std_limit);
    options.static_accel_norm_tolerance =
        node["static_accel_norm_tolerance"].as<double>(
            options.static_accel_norm_tolerance);
    options.max_bg_std = node["max_bg_std"].as<double>(options.max_bg_std);
    options.max_ba_std = node["max_ba_std"].as<double>(options.max_ba_std);
    options.require_motion_excitation =
        node["require_motion_excitation"].as<bool>(
            options.require_motion_excitation);
    options.initialization_min_turn_rad =
        node["initialization_min_turn_deg"].as<double>(
            options.initialization_min_turn_rad * 180 / std::acos(-1.)) *
        std::acos(-1.) / 180;
    options.initialization_lateral_std_m =
        node["initialization_lateral_std_m"].as<double>(
            options.initialization_lateral_std_m);
    options.initialization_lateral_sigma =
        node["initialization_lateral_sigma"].as<double>(
            options.initialization_lateral_sigma);
    options.map_radius_m =
        node["map_radius_m"].as<double>(options.map_radius_m);
    options.map_height_m =
        node["map_height_m"].as<double>(options.map_height_m);
  }
  if (!config.lio.IsValid())
    throw std::runtime_error("Invalid LIO configuration");
  if (const auto node = root["gnss_initialization"]) {
    if (!node.IsMap())
      throw std::runtime_error("gnss_initialization must be a map");
    auto& options = config.gnss_initialization;
    if (const auto reference = node["static_reference_lla"]) {
      if (!reference.IsSequence() || reference.size() != 3)
        throw std::runtime_error(
            "gnss_initialization.static_reference_lla must contain 3 values");
      options.static_reference_lla =
          Eigen::Vector3d(reference[0].as<double>(), reference[1].as<double>(),
                          reference[2].as<double>());
      options.static_reference_height_is_ellipsoidal =
          node["static_reference_height_is_ellipsoidal"].as<bool>(true);
    }
    options.min_speed = node["min_speed_mps"].as<double>(options.min_speed);
    const double heading_duration = node["heading_duration_s"].as<double>(1.0);
    if (!std::isfinite(heading_duration) || heading_duration < 0 ||
        heading_duration > 10)
      throw std::runtime_error(
          "heading_duration_s must be within 0 to 10 seconds");
    options.heading_duration_ns =
        uint64_t(std::llround(heading_duration * 1e9));
    options.max_angular_speed =
        node["max_angular_speed_rad_s"].as<double>(options.max_angular_speed);
    options.roll_pitch_std =
        node["roll_pitch_std_rad"].as<double>(options.roll_pitch_std);
    options.gyro_bias_std =
        node["gyro_bias_std"].as<double>(options.gyro_bias_std);
    options.accel_bias_std =
        node["accel_bias_std"].as<double>(options.accel_bias_std);
    options.max_heading_std =
        node["max_heading_std_deg"].as<double>(options.max_heading_std * 180.0 /
                                               std::acos(-1.0)) *
        std::acos(-1.0) / 180.0;
    const auto samples = node["min_good_samples"].as<int>(
        static_cast<int>(options.min_good_samples));
    const auto satellites = node["min_satellites"].as<int>(
        static_cast<int>(options.min_satellites));
    const double duration = node["min_good_duration_s"].as<double>(
        options.min_good_duration_ns * 1e-9);
    const double gap =
        node["max_gnss_gap_s"].as<double>(options.max_gnss_gap_ns * 1e-9);
    const double imu_offset = node["max_imu_time_offset_s"].as<double>(
        options.max_imu_time_offset_ns * 1e-9);
    if (samples < 1 || samples > 10000 || satellites < 0 || satellites > 256 ||
        !std::isfinite(duration) || duration < 0 || duration > 60 ||
        !std::isfinite(gap) || gap <= 0 || gap > 60 ||
        !std::isfinite(imu_offset) || imu_offset < 0 || imu_offset > 0.1)
      throw std::runtime_error(
          "Invalid GNSS initialization sample/count/time limits");
    options.min_good_samples = samples;
    options.min_satellites = satellites;
    options.min_good_duration_ns = uint64_t(std::llround(duration * 1e9));
    options.max_gnss_gap_ns = uint64_t(std::llround(gap * 1e9));
    options.max_imu_time_offset_ns = uint64_t(std::llround(imu_offset * 1e9));
    if (const auto statuses = node["allowed_statuses"]) {
      if (!statuses.IsSequence())
        throw std::runtime_error("allowed_statuses must be a sequence");
      options.allowed_statuses.clear();
      for (const auto& status : statuses) {
        const auto parsed = GetGnssStatusEnum(status.as<std::string>());
        if (!IsUsableGnssStatus(parsed))
          throw std::runtime_error(
              "Unknown or unusable initialization GNSS status");
        options.allowed_statuses.push_back(parsed);
      }
    }
    for (const auto& [key, target] :
         {std::pair<const char*, Eigen::Vector3d*>{"position_std_m",
                                                   &options.position_std},
          {"velocity_std_mps", &options.velocity_std},
          {"max_position_std_m", &options.max_position_std},
          {"max_velocity_std_mps", &options.max_velocity_std}}) {
      if (const auto values = node[key]) {
        if (!values.IsSequence() || values.size() != 3)
          throw std::runtime_error(std::string("gnss_initialization.") + key +
                                   " must contain 3 values");
        for (int i = 0; i < 3; ++i) (*target)[i] = values[i].as<double>();
      }
    }
  }
  if (!config.gnss_initialization.IsValid())
    throw std::runtime_error(
        "Invalid GNSS initialization thresholds or priors");
  if (const auto node = root["gnss_position"]) {
    if (!node.IsMap()) throw std::runtime_error("gnss_position must be a map");
    auto& options = config.gnss_position;
    options.enabled = node["enabled"].as<bool>(options.enabled);
    options.innovation_gate =
        node["innovation_gate"].as<double>(options.innovation_gate);
    for (const auto& [key, target] :
         {std::pair<const char*, Eigen::Vector3d*>{"single_std_floor_m",
                                                   &options.single_std_floor},
          {"differential_std_floor_m", &options.differential_std_floor},
          {"float_std_floor_m", &options.float_std_floor},
          {"fixed_std_floor_m", &options.fixed_std_floor},
          {"std_scale", &options.std_scale},
          {"prior_position_std_floor_m", &options.prior_position_std_floor}}) {
      if (const auto values = node[key]) {
        if (!values.IsSequence() || values.size() != 3)
          throw std::runtime_error(std::string("gnss_position.") + key +
                                   " must contain 3 values");
        for (int i = 0; i < 3; ++i) (*target)[i] = values[i].as<double>();
      }
    }
  }
  if (!config.gnss_position.IsValid())
    throw std::runtime_error(
        "GNSS position noise floors and innovation gates must have finite "
        "positive squares");
  if (const auto noise = root["imu_noise"]) {
    if (!noise.IsMap()) throw std::runtime_error("imu_noise must be a map");
    config.imu_noise.gyro = noise["gyro"].as<double>(0.0);
    config.imu_noise.accel = noise["accel"].as<double>(0.0);
    config.imu_noise.gyro_bias = noise["gyro_bias"].as<double>(0.0);
    config.imu_noise.accel_bias = noise["accel_bias"].as<double>(0.0);
    for (double density :
         {config.imu_noise.gyro, config.imu_noise.accel,
          config.imu_noise.gyro_bias, config.imu_noise.accel_bias})
      if (!std::isfinite(density) || density < 0 ||
          !std::isfinite(density * density))
        throw std::runtime_error(
            "IMU noise densities must have finite nonnegative squares");
  }
  config.enable_image = root["enable_image"].as<bool>(false);
  config.enable_lidar = root["enable_lidar"].as<bool>(false);
  config.enable_gnss = root["enable_gnss"].as<bool>(config.enable_gnss);
  config.image_compressed = root["image_compressed"].as<bool>(true);
  config.wheel_format =
      root["wheel_format"].as<std::string>(config.wheel_format);
  if (config.wheel_format != "odometry" &&
      config.wheel_format != "navinst_obd" &&
      config.wheel_format != "wheel_encoder")
    throw std::runtime_error(
        "wheel_format must be odometry, navinst_obd or wheel_encoder");
  config.imu_acceleration_scale =
      root["imu_acceleration_scale"].as<double>(1.0);
  config.lidar_time_field =
      root["lidar_time_field"].as<std::string>(config.lidar_time_field);
  config.lidar_time_scale =
      root["lidar_time_scale"].as<double>(config.lidar_time_scale);
  // 新配置优先，兼容之前仅负责组帧时使用的两种配置键。
  const auto preprocess =
      root["point_cloud_preprocess"]
          ? root["point_cloud_preprocess"]
          : (root["point_cloud_window"] ? root["point_cloud_window"]
                                        : root["lidar_window"]);
  if (preprocess) {
    auto& options = config.point_cloud_preprocess;
    options.window_enabled = preprocess["window_enabled"].as<bool>(
        preprocess["enabled"].as<bool>(true));
    const double duration_ms = preprocess["duration_ms"].as<double>(100.0);
    const double max_wait_ms = preprocess["max_wait_ms"].as<double>(200.0);
    const double reorder_ms = preprocess["reorder_margin_ms"].as<double>(1.0);
    options.voxel_size_m = preprocess["voxel_size_m"].as<double>(0.0);
    if (!std::isfinite(duration_ms) || !std::isfinite(max_wait_ms) ||
        !std::isfinite(reorder_ms) || duration_ms < 1.0 ||
        max_wait_ms < duration_ms || max_wait_ms > 10'000.0 || reorder_ms < 0 ||
        reorder_ms > duration_ms)
      throw std::runtime_error(
          "点云组帧参数要求 1 <= duration_ms <= max_wait_ms <= 10000，"
          "且 0 <= reorder_margin_ms <= duration_ms");
    options.target_duration_ns = uint64_t(std::llround(duration_ms * 1e6));
    options.max_wait_ns = uint64_t(std::llround(max_wait_ms * 1e6));
    options.reorder_margin_ns = uint64_t(std::llround(reorder_ms * 1e6));
    if (!options.IsValid())
      throw std::runtime_error(
          "点云预处理参数无效：voxel_size_m 为 0 或 0.001 至 100 米");
  }
  if (!std::isfinite(config.imu_acceleration_scale) ||
      config.imu_acceleration_scale <= 0 ||
      !std::isfinite(config.lidar_time_scale) || config.lidar_time_scale <= 0)
    throw std::runtime_error(
        "IMU acceleration and lidar time scales must be finite and positive");
  config.gnss_format = root["gnss_format"].as<std::string>(config.gnss_format);
  if (config.gnss_format != "nav_sat_fix" &&
      config.gnss_format != "ublox_pvt" &&
      config.gnss_format != "navinst_gps_fix")
    throw std::runtime_error(
        "gnss_format must be nav_sat_fix, ublox_pvt or navinst_gps_fix");
  config.gnss_ublox = root["gnss_ublox"].as<bool>(false);
  config.gnss_track_from_east = root["gnss_track_from_east"].as<bool>(false);
  const double gnss_offset = root["gnss_time_offset_s"].as<double>(0.0);
  if (!std::isfinite(gnss_offset) || std::abs(gnss_offset) > 86400.0)
    throw std::runtime_error(
        "gnss_time_offset_s must be finite and within one day");
  config.gnss_time_offset_ns =
      static_cast<int64_t>(std::llround(gnss_offset * 1e9));
  if (const auto node = root["visualization"]) {
    if (!node.IsMap()) throw std::runtime_error("visualization must be a map");
    auto& vis = config.visualization;
    vis.enabled = node["enabled"].as<bool>(vis.enabled);
    if (node["ins_alignment"] || node["align_ins_to_world"] ||
        node["align_ins_to_lio"] || node["align_to_ins"])
      LOG(WARNING)
          << "旧 INS 轨迹对齐配置已停用，参考与估计现在直接共用 ENU 原点";
    vis.url = node["url"].as<std::string>(vis.url);
    vis.recording_path =
        node["recording_path"].as<std::string>(vis.recording_path);
    vis.blueprint_path =
        node["blueprint_path"].as<std::string>(vis.blueprint_path);
    if (!vis.blueprint_path.empty()) {
      auto path = std::filesystem::path(vis.blueprint_path);
      if (path.is_relative())
        path = std::filesystem::path(file_path).parent_path() / path;
      vis.blueprint_path =
          std::filesystem::absolute(path).lexically_normal().string();
    }
    const auto capacity =
        node["queue_capacity"].as<int>(static_cast<int>(vis.queue_capacity));
    const auto bytes =
        node["queue_bytes"].as<int>(static_cast<int>(vis.queue_bytes));
    const auto points = node["trajectory_points"].as<int>(
        static_cast<int>(vis.trajectory_points));
    if (capacity <= 0 || bytes <= 0 || points < 2) {
      throw std::runtime_error(
          "visualization capacities must be positive; trajectory_points >= 2");
    }
    vis.queue_capacity = capacity;
    vis.queue_bytes = bytes;
    vis.trajectory_points = points;
    vis.image_hz = node["image_hz"].as<double>(vis.image_hz);
    vis.lidar_hz = node["lidar_hz"].as<double>(vis.lidar_hz);
    vis.map_hz = node["map_hz"].as<double>(vis.map_hz);
    vis.map_voxel_size_m =
        node["map_voxel_size_m"].as<double>(vis.map_voxel_size_m);
    vis.gnss_hz = node["gnss_hz"].as<double>(vis.gnss_hz);
    vis.image_max_width = node["image_max_width"].as<int>(vis.image_max_width);
    vis.image_jpeg_quality =
        node["image_jpeg_quality"].as<int>(vis.image_jpeg_quality);
    const auto lidar_points = node["lidar_max_points"].as<int>(
        static_cast<int>(vis.lidar_max_points));
    const auto frame_bytes = node["media_frame_bytes"].as<int>(
        static_cast<int>(vis.media_frame_bytes));
    if (lidar_points <= 0 || frame_bytes <= 0)
      throw std::runtime_error("Invalid media display capacity");
    vis.lidar_max_points = lidar_points;
    vis.media_frame_bytes = frame_bytes;
    if (!vis.IsValid())
      throw std::runtime_error("Invalid visualization options");
  }
  if (const auto node = root["recording"]) {
    if (!node.IsMap()) throw std::runtime_error("recording must be a map");
    auto& r = config.recording;
    r.enabled = node["enabled"].as<bool>(r.enabled);
    r.directory = node["directory"].as<std::string>(r.directory);
    r.map_voxel_size_m =
        node["map_voxel_size_m"].as<double>(r.map_voxel_size_m);
    const auto capacity = node["queue_capacity"].as<int64_t>(r.queue_capacity);
    const auto bytes = node["queue_bytes"].as<int64_t>(r.queue_bytes);
    if (capacity <= 0 || bytes <= 0)
      throw std::runtime_error("Invalid recording queue capacity");
    r.queue_capacity = capacity;
    r.queue_bytes = bytes;
    if (!r.IsValid())
      throw std::runtime_error("Invalid recording configuration");
    auto path = std::filesystem::path(r.directory);
    if (path.is_relative())
      path = std::filesystem::path(file_path).parent_path() / path;
    r.directory = std::filesystem::absolute(path).lexically_normal().string();
  }
  config.wheel_speed_std_dev =
      root["wheel_speed_std_dev"].as<double>(config.wheel_speed_std_dev);
  config.wheel_speed_scale =
      root["wheel_speed_scale"].as<double>(config.wheel_speed_scale);
  config.wheel_speed_scale_std =
      root["wheel_speed_scale_std"].as<double>(config.wheel_speed_scale_std);
  config.wheel_speed_scale_walk =
      root["wheel_speed_scale_walk"].as<double>(config.wheel_speed_scale_walk);
  for (const auto* key : {"wheel_speed_bias_mps", "wheel_speed_bias_std_mps",
                          "wheel_speed_bias_walk_mps"})
    if (root[key])
      throw std::runtime_error(std::string(key) + " 已移除；轮速只估计尺度");
  config.wheel_innovation_gate =
      root["wheel_innovation_gate"].as<double>(config.wheel_innovation_gate);
  if (!config.WheelCalibrationIsValid())
    throw std::runtime_error(
        "Invalid wheel speed calibration or innovation gate");
  config.wheel_speed_unsigned = root["wheel_speed_unsigned"].as<bool>(false);
  if (const auto axis = root["wheel_speed_axis"]) {
    if (!axis.IsSequence() || axis.size() != 3)
      throw std::runtime_error("wheel_speed_axis must contain 3 values");
    for (int i = 0; i < 3; ++i)
      config.wheel_speed_axis[i] = axis[i].as<double>();
  }
  if (!config.wheel_speed_axis.allFinite() ||
      std::abs(config.wheel_speed_axis.norm() - 1.0) > 1e-9)
    throw std::runtime_error(
        "wheel_speed_axis must be a unit vector in the IMU frame");
  if (const auto vehicle = root["vehicle_constraints"]) {
    if (!vehicle.IsMap())
      throw std::runtime_error("vehicle_constraints must be a map");
    config.use_nonholonomic_constraints = vehicle["enabled"].as<bool>(false);
    config.lateral_velocity_std =
        vehicle["lateral_velocity_std"].as<double>(0.2);
    config.vertical_velocity_std =
        vehicle["vertical_velocity_std"].as<double>(0.2);
  }
  for (double sigma :
       {config.lateral_velocity_std, config.vertical_velocity_std})
    if (!std::isfinite(sigma) || sigma <= 0 || !std::isfinite(sigma * sigma) ||
        sigma * sigma <= 0)
      throw std::runtime_error(
          "vehicle velocity constraint standard deviations must be finite and "
          "positive");
  if (config.use_nonholonomic_constraints &&
      !config.wheel_speed_axis.isApprox(Eigen::Vector3d::UnitX(), 1e-9))
    throw std::runtime_error(
        "vehicle constraints require an X-forward FLU algorithm body frame");
  const double wheel_variance =
      config.wheel_speed_std_dev * config.wheel_speed_std_dev;
  if (!std::isfinite(config.wheel_speed_std_dev) ||
      config.wheel_speed_std_dev <= 0.0 || !std::isfinite(wheel_variance) ||
      wheel_variance <= 0.0) {
    throw std::runtime_error(
        "wheel_speed_std_dev must have a finite positive variance");
  }
  if (const auto node = root["stationary"]) {
    if (!node.IsMap()) throw std::runtime_error("stationary must be a map");
    auto& options = config.stationary;
    options.enabled = node["enabled"].as<bool>(options.enabled);
    options.gyro_mean_limit_rad_s =
        node["gyro_mean_limit_rad_s"].as<double>(options.gyro_mean_limit_rad_s);
    options.gyro_std_limit_rad_s =
        node["gyro_std_limit_rad_s"].as<double>(options.gyro_std_limit_rad_s);
    options.accel_std_limit_mps2 =
        node["accel_std_limit_mps2"].as<double>(options.accel_std_limit_mps2);
    options.accel_norm_tolerance_mps2 =
        node["accel_norm_tolerance_mps2"].as<double>(
            options.accel_norm_tolerance_mps2);
    options.max_fused_speed_mps =
        node["max_fused_speed_mps"].as<double>(options.max_fused_speed_mps);
    options.update_period_s =
        node["update_period_s"].as<double>(options.update_period_s);
    options.velocity_std_mps =
        node["velocity_std_mps"].as<double>(options.velocity_std_mps);
    options.gnss_update_period_s =
        node["gnss_update_period_s"].as<double>(options.gnss_update_period_s);
  }
  if (!config.stationary.IsValid())
    throw std::runtime_error("Invalid stationary config");
  if (const auto node = root["mapping"]) {
    if (!node.IsMap()) throw std::runtime_error("mapping must be a map");
    auto& options = config.mapping;
    options.keyframe_distance_m =
        node["keyframe_distance_m"].as<double>(options.keyframe_distance_m);
    options.keyframe_angle_rad =
        node["keyframe_angle_rad"].as<double>(options.keyframe_angle_rad);
    options.keyframe_min_interval_s =
        node["keyframe_min_interval_s"].as<double>(
            options.keyframe_min_interval_s);
    options.submap_distance_m =
        node["submap_distance_m"].as<double>(options.submap_distance_m);
    options.submap_voxel_size_m =
        node["submap_voxel_size_m"].as<double>(options.submap_voxel_size_m);
    options.submap_keyframes =
        node["submap_keyframes"].as<std::size_t>(options.submap_keyframes);
    options.local_keyframes =
        node["local_keyframes"].as<std::size_t>(options.local_keyframes);
    options.max_points_per_voxel = node["max_points_per_voxel"].as<std::size_t>(
        options.max_points_per_voxel);
    options.max_points_per_leaf = node["max_points_per_leaf"].as<std::size_t>(
        options.max_points_per_leaf);
    options.graph_period_s =
        node["graph_period_s"].as<double>(options.graph_period_s);
    options.gnss_period_s =
        node["gnss_period_s"].as<double>(options.gnss_period_s);
    options.relative_position_std_m =
        node["relative_position_std_m"].as<double>(
            options.relative_position_std_m);
    options.relative_yaw_std_rad =
        node["relative_yaw_std_rad"].as<double>(options.relative_yaw_std_rad);
  }
  if (!config.mapping.IsValid())
    throw std::runtime_error("Invalid mapping config");
  const auto extrinsics = root["extrinsics"];
  if (extrinsics.IsDefined()) {
    if (!extrinsics.IsMap()) {
      throw std::runtime_error("extrinsics must be a map");
    }
    config.gnss_to_imu =
        LoadExtrinsic(extrinsics["gnss_to_imu"], "gnss_to_imu");
    config.camera_to_imu =
        LoadExtrinsic(extrinsics["camera_to_imu"], "camera_to_imu");
    config.lidar_to_imu =
        LoadExtrinsic(extrinsics["lidar_to_imu"], "lidar_to_imu");
    config.reference_to_imu =
        LoadExtrinsic(extrinsics["reference_to_imu"], "reference_to_imu");
    config.imu_to_body =
        LoadExtrinsic(extrinsics["imu_to_body"], "imu_to_body");
    if (config.imu_to_body.translation().norm() > 1e-12)
      throw std::runtime_error(
          "imu_to_body must rotate axes at the same IMU origin");
    // YAML calibration stays in the manufacturer's raw IMU frame. Compose once
    // here so every SDK measurement/model uses the same algorithm body frame.
    config.gnss_to_imu = config.imu_to_body * config.gnss_to_imu;
    config.camera_to_imu = config.imu_to_body * config.camera_to_imu;
    config.lidar_to_imu = config.imu_to_body * config.lidar_to_imu;
    config.reference_to_imu = config.imu_to_body * config.reference_to_imu;
  }
  return config;
}
}  // namespace SLAM::Localization
