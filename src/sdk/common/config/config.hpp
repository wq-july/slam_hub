#pragma once
#include <Eigen/Geometry>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <optional>
#include <string>
#include <vector>

#include "common/config/lio_config.hpp"
#include "common/config/mapping_config.hpp"
#include "common/config/recording_config.hpp"
#include "common/config/stationary_config.hpp"
#include "common/gravity.hpp"
#include "common/sensor/gnss.hpp"

namespace SLAM::Localization {
struct VisualizerConfig {
  bool enabled = false;
  std::string url = "rerun+http://127.0.0.1:9876/proxy";
  // 非空时写入 .rrd 文件，替代网络输出；用于离线调试。
  std::string recording_path;
  // Native Rerun layout; relative paths are resolved against the YAML file.
  std::string blueprint_path;
  std::size_t queue_capacity = 32;
  std::size_t queue_bytes = 256 * 1024;
  std::size_t trajectory_points = 2000;
  // Display sampling only. SDK snapshots retain the complete input frames.
  double image_hz = 5.0;
  int image_max_width = 960;
  int image_jpeg_quality = 80;
  double lidar_hz = 5.0;
  // 静态世界地图按变化发布；0 关闭显示，算法地图不受影响。
  double map_hz = 2.0;
  double map_voxel_size_m = .3;
  double gnss_hz = 5.0;
  std::size_t lidar_max_points = 20000;
  // Each media source has one pending slot, separate from the pose queue.
  std::size_t media_frame_bytes = 32 * 1024 * 1024;
  bool IsValid() const {
    const auto valid_hz = [](double hz) {
      return std::isfinite(hz) && (hz == 0 || (hz >= 0.01 && hz <= 60));
    };
    return queue_capacity > 0 && queue_bytes > 0 && trajectory_points >= 2 &&
           valid_hz(image_hz) && valid_hz(lidar_hz) && valid_hz(map_hz) &&
           valid_hz(gnss_hz) && std::isfinite(map_voxel_size_m) &&
           map_voxel_size_m >= .01 && map_voxel_size_m <= 10 &&
           image_max_width > 0 && image_max_width <= 8192 &&
           image_jpeg_quality >= 1 && image_jpeg_quality <= 100 &&
           lidar_max_points > 0 && lidar_max_points <= 1'000'000 &&
           media_frame_bytes > 0 && media_frame_bytes <= 512 * 1024 * 1024;
  }
};

// 点云预处理参数：按图像时间组帧，按需在入队前选择体素代表点。
struct PointCloudPreprocessConfig {
  bool window_enabled = true;
  uint64_t target_duration_ns = 100'000'000;
  uint64_t max_wait_ns = 200'000'000;
  uint64_t reorder_margin_ns = 1'000'000;
  size_t max_buffered_points = 2'000'000;
  size_t max_image_timestamps = 1024;
  double voxel_size_m = 0.0;  // 0 关闭降采样；正数为体素边长，单位米。
  bool IsValid() const {
    return target_duration_ns > 0 && target_duration_ns <= max_wait_ns &&
           max_wait_ns <= 10'000'000'000ULL &&
           reorder_margin_ns <= target_duration_ns && max_buffered_points > 0 &&
           max_buffered_points <= UINT32_MAX && max_image_timestamps > 0 &&
           std::isfinite(voxel_size_m) &&
           (voxel_size_m == 0 ||
            (voxel_size_m >= 0.001 && voxel_size_m <= 100.0));
  }
};

// Position-only GNSS aiding. Values are configurable tuning floors, not
// universal receiver specifications or substitutes for reported covariance.
struct GnssPositionConfig {
  bool enabled = true;
  Eigen::Vector3d single_std_floor = Eigen::Vector3d(1.0, 1.0, 2.0);
  Eigen::Vector3d differential_std_floor = Eigen::Vector3d(1.0, 1.0, 2.0);
  Eigen::Vector3d float_std_floor = Eigen::Vector3d(0.3, 0.3, 0.6);
  Eigen::Vector3d fixed_std_floor = Eigen::Vector3d(0.03, 0.03, 0.06);
  // Mahalanobis distance limits: r^T (H P H^T + R)^-1 r <= gate^2.
  double innovation_gate = 5.0;
  // 显式调参权重：sigma_used=max(receiver,floor)*scale。1 表示保留接收机尺度。
  Eigen::Vector3d std_scale = Eigen::Vector3d::Ones();
  // 可选快速修正：更新前保留位置先验标准差，0 为关闭。
  Eigen::Vector3d prior_position_std_floor = Eigen::Vector3d::Zero();
  bool IsValid() const;
};

// GNSS-only state initialization. Missing receiver std values use the explicit
// priors below; fusion noise floors are never used as quality evidence.
struct InitializationConfig {
  double min_speed = 1.0;
  double max_angular_speed = 0.35;
  Eigen::Vector3d position_std = Eigen::Vector3d(3.0, 3.0, 5.0);
  Eigen::Vector3d velocity_std = Eigen::Vector3d::Constant(0.5);
  double roll_pitch_std = 0.1;
  double gyro_bias_std = 0.001;
  double accel_bias_std = 0.1;
  std::vector<GnssStatus> allowed_statuses = {
      GnssStatus::SINGLE,    GnssStatus::PSRDIFF,     GnssStatus::PPP,
      GnssStatus::RTK_FLOAT, GnssStatus::RTK_INTEGER, GnssStatus::OK,
      GnssStatus::GOOD};
  Eigen::Vector3d max_position_std = Eigen::Vector3d(5.0, 5.0, 10.0);
  Eigen::Vector3d max_velocity_std = Eigen::Vector3d::Constant(1.0);
  double max_heading_std = 0.17453292519943295;  // rad, 10 degrees
  uint32_t min_satellites = 0;  // 0 disables the satellite count requirement.
  size_t min_good_samples = 5;
  uint64_t min_good_duration_ns = 500'000'000;
  uint64_t max_gnss_gap_ns = 1'000'000'000;
  // If GNSS leads the IMU cache, align its position back to the latest IMU.
  uint64_t max_imu_time_offset_ns = 20'000'000;
  // 运动航向种子需要持续通过速度、角速度和方向不确定度检查。
  uint64_t heading_duration_ns = 1'000'000'000;
  // 可选的已知静止天线参考点，LLA 顺序为经度、纬度、高程。
  std::optional<Eigen::Vector3d> static_reference_lla;
  bool static_reference_height_is_ellipsoidal = true;
  bool IsValid() const;
};

// Algorithm parameters will be added alongside their implementations.
struct LocalizationConfig {
  GravityConfig gravity;
  RecordingConfig recording;
  LioConfig lio;
  int schema_version = 1;
  struct Topics {
    std::string imu = "";
    std::string odom = "";
    std::string image = "";
    std::string lidar = "";
    std::string gnss = "";
    std::string reference = "";
  } topics;

  bool enable_image = false;
  bool enable_lidar = false;
  bool enable_gnss = true;
  bool image_compressed = true;
  std::string wheel_format = "odometry";  // odometry or navinst_obd
  double imu_acceleration_scale = 1.0;
  std::string lidar_time_field = "timestamp";
  double lidar_time_scale =
      1e-9;  // 逐点时间字段换算为相对消息时间戳的有符号秒数。
  PointCloudPreprocessConfig point_cloud_preprocess;
  std::string gnss_format = "nav_sat_fix";  // nav_sat_fix or ublox_pvt
  bool gnss_ublox = false;
  bool gnss_track_from_east = false;  // INS-aided NovAtel GPSFix convention
  int64_t gnss_time_offset_ns = 0;
  VisualizerConfig visualization;
  GnssPositionConfig gnss_position;

  // 左右后轮平均速度观测的标准差，单位 m/s；默认值需按实车噪声标定。
  double wheel_speed_std_dev = 0.1;
  // 原始轮速 = scale * 轴向速度（无符号输入取绝对值）+ 噪声。
  double wheel_speed_scale = 1.0;
  double wheel_speed_scale_std = .05;
  // 连续时间随机游走密度；0 表示常参数，仍可通过先验协方差进行在线估计。
  double wheel_speed_scale_walk = 1e-5;
  double wheel_innovation_gate = 5.0;  // sqrt(NIS)，包含启用的 NHC 分量。
  bool WheelCalibrationIsValid() const {
    for (double v :
         {wheel_speed_scale, wheel_speed_scale_std, wheel_innovation_gate})
      if (!std::isfinite(v) || v <= 0 || !std::isfinite(v * v) || v * v <= 0)
        return false;
    for (double v : {wheel_speed_scale_walk})
      if (!std::isfinite(v) || v < 0 || !std::isfinite(v * v)) return false;
    return true;
  }
  StationaryConfig stationary;
  MappingConfig mapping;
  Eigen::Vector3d wheel_speed_axis = Eigen::Vector3d::UnitX();
  bool wheel_speed_unsigned = false;
  bool use_nonholonomic_constraints = false;
  double lateral_velocity_std = 0.2;  // m/s, soft vehicle-frame constraint
  double vertical_velocity_std =
      0.2;  // m/s; does not constrain world Z position

  InitializationConfig gnss_initialization;
  // Continuous-time standard-deviation densities; squared into Qc.
  struct ImuNoise {
    double gyro = 0.0;
    double accel = 0.0;
    double gyro_bias = 0.0;
    double accel_bias = 0.0;
  } imu_noise;

  // Sensor -> IMU: p_imu = R * p_sensor + t; t is in meters.
  // For GNSS, t is the antenna phase-center position in the IMU frame.
  Eigen::Isometry3d gnss_to_imu = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d camera_to_imu = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d lidar_to_imu = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d reference_to_imu = Eigen::Isometry3d::Identity();
  // Raw IMU axes -> algorithm body axes, at the same IMU origin. SDK extrinsics
  // above are composed into this body frame when loaded from YAML.
  Eigen::Isometry3d imu_to_body = Eigen::Isometry3d::Identity();
};
}  // namespace SLAM::Localization
