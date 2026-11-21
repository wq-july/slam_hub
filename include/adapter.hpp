#pragma once
#include "common/sensor/can.hpp"
#include "common/sensor/imu.hpp"
#include "common/sensor/gnss.hpp"
#include "common/sensor/image.hpp"
#include "common/sensor/point_cloud.hpp"
#include "common/reference.hpp"
#include <msfslam/msg/obd_speed.hpp>
#include <msfslam/msg/wheel_encoder.hpp>
#include <msfslam/msg/navinst_gps_fix.hpp>
#include <msfslam/msg/navinst_reference.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <msfslam/msg/gnss_pvt.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <limits>
#include <optional>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

namespace SLAM::Localization::adapter {
inline std::optional<uint64_t> Timestamp(const builtin_interfaces::msg::Time &stamp) {
  if (stamp.sec < 0 || stamp.nanosec >= 1000000000U)
    return std::nullopt;
  return static_cast<uint64_t>(stamp.sec) * 1000000000ULL + stamp.nanosec;
}

inline std::optional<Imu> ToImu(const sensor_msgs::msg::Imu &msg, uint64_t received_ns,
                                double acceleration_scale = 1.0,
                                const Eigen::Matrix3d& sensor_to_body = Eigen::Matrix3d::Identity()) {
  const auto time = Timestamp(msg.header.stamp);
  // ROS convention: -1 means this measurement is unavailable.
  if (!time || msg.angular_velocity_covariance[0] == -1.0 ||
      msg.linear_acceleration_covariance[0] == -1.0)
    return std::nullopt;
  Imu imu;
  imu.meas_ts_ns = time.value();
  imu.meas_ts_s = static_cast<double>(*time) * 1e-9;
  imu.recv_ts_ns = received_ns;
  imu.gyr = {msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z};
  imu.acc = {msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z};
  if (!std::isfinite(acceleration_scale) || acceleration_scale <= 0) return std::nullopt;
  imu.acc *= acceleration_scale;
  if (!sensor_to_body.allFinite() ||
      !(sensor_to_body.transpose()*sensor_to_body).isApprox(Eigen::Matrix3d::Identity(),1e-9) ||
      std::abs(sensor_to_body.determinant()-1.0)>1e-9) return std::nullopt;
  imu.acc = sensor_to_body * imu.acc;
  imu.gyr = sensor_to_body * imu.gyr;  // Already rad/s. Do not convert a second time.
  if (!imu.gyr.allFinite() || !imu.acc.allFinite())
    return std::nullopt;
  return imu;
}

// /odom provides signed longitudinal speed, not independent wheel speeds.
// Equal rear-wheel values preserve the mean used by the current SDK model.
inline std::optional<Can> ToCan(const nav_msgs::msg::Odometry &msg, uint64_t received_ns) {
  const auto time = Timestamp(msg.header.stamp);
  const double speed = msg.twist.twist.linear.x;
  if (!time || !std::isfinite(speed))
    return std::nullopt;
  Can can;
  can.meas_ts_ns = time.value();
  can.meas_ts_s = static_cast<double>(*time) * 1e-9;
  can.recv_ts_ns = received_ns;
  can.velocity_rl = speed;
  can.velocity_rr = speed;
  return can;
}

inline std::optional<Can> ToCan(const msfslam::msg::ObdSpeed& msg, uint64_t received_ns) {
  const auto time = Timestamp(msg.header.stamp);
  if (!time || !std::isfinite(msg.data) || msg.data < 0) return std::nullopt;
  double scale;
  if (msg.unit == "kph" || msg.unit == "km/h") scale = 1.0 / 3.6;
  else if (msg.unit == "m/s") scale = 1.0;
  else return std::nullopt;
  Can can;
  can.meas_ts_ns = *time;
  can.meas_ts_s = static_cast<double>(*time) * 1e-9;
  can.recv_ts_ns = received_ns;
  can.velocity_rl = can.velocity_rr = msg.data * scale;
  return can;
}

inline std::optional<Can> ToCan(const msfslam::msg::WheelEncoder &msg,
                                uint64_t received_ns) {
  const auto time = Timestamp(msg.header.stamp);
  if (!time || (!msg.has_wheel_speed && !msg.has_wheel_pulses) ||
      (msg.has_wheel_speed &&
       (!std::isfinite(msg.velocity_rl) || !std::isfinite(msg.velocity_rr))))
    return std::nullopt;
  Can can;
  can.meas_ts_ns = *time;
  can.meas_ts_s = *time * 1e-9;
  can.recv_ts_ns = received_ns;
  can.has_wheel_speed = msg.has_wheel_speed;
  can.velocity_rl = msg.velocity_rl;
  can.velocity_rr = msg.velocity_rr;
  can.has_wheel_pulses = msg.has_wheel_pulses;
  can.pulse_rl = msg.pulse_rl;
  can.pulse_rr = msg.pulse_rr;
  return can;
}

inline std::optional<ReferenceState> ToReference(
    const msfslam::msg::NavinstReference &msg) {
  const auto time = Timestamp(msg.header.stamp);
  if (!time || !std::isfinite(msg.roll) || !std::isfinite(msg.pitch) ||
      !std::isfinite(msg.azimuth))
    return std::nullopt;
  if (msg.has_status && msg.status != 3 && msg.status != 6 && msg.status != 7)
    return std::nullopt;
  ReferenceState ref;
  ref.timestamp = *time;
  ref.geodetic = msg.geodetic;
  ref.position = {msg.position[0], msg.position[1], msg.position[2]};
  if (!ref.position.allFinite() ||
      (ref.geodetic && (std::abs(ref.position.x()) > 180 || std::abs(ref.position.y()) > 90)))
    return std::nullopt;
  // NovAtel APN-037: RFU -> ENU, Rz(-azimuth) Rx(pitch) Ry(roll).
  const double rad = std::acos(-1.0) / 180.0;
  ref.orientation = Eigen::AngleAxisd(-msg.azimuth * rad, Eigen::Vector3d::UnitZ()) *
                    Eigen::AngleAxisd(msg.pitch * rad, Eigen::Vector3d::UnitX()) *
                    Eigen::AngleAxisd(msg.roll * rad, Eigen::Vector3d::UnitY());
  ref.has_velocity = msg.has_velocity;
  ref.velocity = {msg.velocity[0], msg.velocity[1], msg.velocity[2]};
  if (ref.has_velocity && !ref.velocity.allFinite()) return std::nullopt;
  return ref;
}

inline std::optional<Image> ToImage(const sensor_msgs::msg::CompressedImage &msg,
                                   uint64_t received_ns) {
  const auto time = Timestamp(msg.header.stamp);
  if (!time || msg.data.empty()) return std::nullopt;
  Image image;
  image.meas_ts_ns = *time;
  image.recv_ts_ns = received_ns;
  try {
    image.data = cv::imdecode(msg.data, cv::IMREAD_UNCHANGED);
  } catch (const cv::Exception&) {
    return std::nullopt;
  }
  if (!image.IsValid()) return std::nullopt;
  return image;
}

inline std::optional<Image> ToImage(const sensor_msgs::msg::Image &msg, uint64_t received_ns) {
  const auto time = Timestamp(msg.header.stamp);
  const unsigned channels = msg.encoding == "mono8" ? 1 :
      (msg.encoding == "rgb8" || msg.encoding == "bgr8") ? 3 :
      (msg.encoding == "rgba8" || msg.encoding == "bgra8") ? 4 : 0;
  const uint64_t row = uint64_t(msg.width) * channels;
  if (!time || !channels || !msg.width || !msg.height ||
      msg.width > uint32_t(INT_MAX) || msg.height > uint32_t(INT_MAX) || msg.step < row ||
      uint64_t(msg.step) * msg.height > msg.data.size()) return std::nullopt;
  Image image;
  image.meas_ts_ns = *time;
  image.recv_ts_ns = received_ns;
  try {
    const cv::Mat view(int(msg.height), int(msg.width), CV_MAKETYPE(CV_8U, channels),
                       const_cast<uint8_t*>(msg.data.data()), msg.step);
    if (msg.encoding == "rgb8")
      cv::cvtColor(view, image.data, cv::COLOR_RGB2BGR);
    else if (msg.encoding == "rgba8")
      cv::cvtColor(view, image.data, cv::COLOR_RGBA2BGRA);
    else
      image.data = view.clone();
  } catch (const cv::Exception&) {
    return std::nullopt;
  }
  return image;
}

inline std::optional<uint64_t> OffsetTimestamp(uint64_t time, int64_t offset) {
  const uint64_t magnitude = offset < 0 ? uint64_t(-(offset + 1)) + 1 : uint64_t(offset);
  if (offset < 0) {
    if (time < magnitude) return std::nullopt;
    time -= magnitude;
  } else {
    if (time > uint64_t(INT64_MAX) - magnitude) return std::nullopt;
    time += magnitude;
  }
  if (time > uint64_t(INT64_MAX)) return std::nullopt;
  return time;
}

inline std::optional<Gnss> ToGnss(const sensor_msgs::msg::NavSatFix &msg, uint64_t received_ns,
                                 bool ublox_format = false, int64_t time_offset_ns = 0) {
  const auto time = Timestamp(msg.header.stamp);
  if (!time || !std::isfinite(msg.longitude) || !std::isfinite(msg.latitude) ||
      !std::isfinite(msg.altitude) || std::abs(msg.longitude) > 180 ||
      std::abs(msg.latitude) > 90) return std::nullopt;
  const auto corrected = OffsetTimestamp(*time, time_offset_ns);
  if (!corrected) return std::nullopt;
  Gnss gnss;
  gnss.measurement_time = *corrected;
  gnss.recv_timestamp_ns = received_ns;
  gnss.position = {msg.longitude, msg.latitude, msg.altitude};
  if (ublox_format) {
    // HKUST ublox_driver: status=UBX fixType, service=carrier solution, stamp=GPST.
    if (msg.status.status < 2 || msg.status.status > 4) return std::nullopt;
    gnss.status = msg.status.service == 2 ? GnssStatus::RTK_INTEGER :
                  msg.status.service == 1 ? GnssStatus::RTK_FLOAT : GnssStatus::SINGLE;
  } else {
    if (msg.status.status < sensor_msgs::msg::NavSatStatus::STATUS_FIX ||
        msg.status.status > sensor_msgs::msg::NavSatStatus::STATUS_GBAS_FIX) return std::nullopt;
    gnss.status = msg.status.status == sensor_msgs::msg::NavSatStatus::STATUS_FIX ?
        GnssStatus::SINGLE : GnssStatus::PSRDIFF;
  }
  if (msg.position_covariance_type != sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_UNKNOWN) {
    for (int i = 0; i < 3; ++i) {
      const double variance = msg.position_covariance[4 * i];
      if (!std::isfinite(variance) || variance < 0) return std::nullopt;
      gnss.position_std_dev[i] = std::sqrt(variance);
    }
  }
  // NavSatFix has no velocity, RTK carrier flags (standard format), or satellite count.
  // Leave absent precision/velocity as NaN instead of inventing a zero observation.
  return gnss;
}

// Preserve raw diagnostic values even when valid_fix=false. The SDK excludes
// invalid solutions from initialization.
inline std::optional<Gnss> ToGnss(const msfslam::msg::GnssPvt& msg,
                                 uint64_t received_ns, int64_t time_offset_ns = 0) {
  constexpr uint64_t gps_epoch_s = 315964800;
  constexpr uint64_t week_s = 604800;
  if (!std::isfinite(msg.time_tow) || msg.time_tow < 0 || msg.time_tow >= week_s ||
      msg.time_week > (uint64_t(INT64_MAX) / 1000000000ULL - gps_epoch_s - week_s) / week_s)
    return std::nullopt;
  const uint64_t gps_ns = (gps_epoch_s + uint64_t(msg.time_week) * week_s) * 1000000000ULL +
                          uint64_t(std::llround(msg.time_tow * 1e9));
  const auto time = OffsetTimestamp(gps_ns, time_offset_ns);
  if (!time) return std::nullopt;
  Gnss gnss;
  gnss.measurement_time = *time;
  gnss.recv_timestamp_ns = received_ns;
  gnss.position = {msg.longitude, msg.latitude, msg.altitude};
  gnss.linear_velocity = {msg.vel_e, msg.vel_n, -msg.vel_d};
  gnss.horizontal_accuracy = msg.h_acc;
  gnss.vertical_accuracy = msg.v_acc;
  gnss.speed_accuracy = msg.vel_acc;
  gnss.num_sats = msg.num_sv;
  if (msg.valid_fix && msg.fix_type >= 2 && msg.fix_type <= 4 && msg.carr_soln <= 2 &&
      gnss.position.allFinite() && std::abs(msg.longitude) <= 180 && std::abs(msg.latitude) <= 90) {
    gnss.status = msg.carr_soln == 2 ? GnssStatus::RTK_INTEGER :
                  msg.carr_soln == 1 ? GnssStatus::RTK_FLOAT :
                  msg.diff_soln ? GnssStatus::PSRDIFF : GnssStatus::SINGLE;
  }
  // h_acc/v_acc/vel_acc are accuracy estimates; do not invent per-axis std.
  return gnss;
}

inline std::optional<Gnss> ToGnss(const msfslam::msg::NavinstGpsFix& msg,
                                 uint64_t received_ns, int64_t offset_ns = 0,
                                 bool track_from_east = false) {
  const auto stamp = Timestamp(msg.header.stamp);
  if (!stamp) return std::nullopt;
  const auto time = OffsetTimestamp(*stamp, offset_ns);
  if (!time) return std::nullopt;
  Gnss gnss;
  gnss.measurement_time = *time;
  gnss.recv_timestamp_ns = received_ns;
  gnss.position = {msg.longitude, msg.latitude, msg.altitude};
  gnss.height_is_ellipsoidal = false;
  gnss.num_sats = msg.satellites_used;
  if (gnss.position.allFinite() && std::abs(msg.longitude) <= 180 &&
      std::abs(msg.latitude) <= 90) {
    if (msg.status == 0) gnss.status = GnssStatus::SINGLE;
    else if (msg.status == 1 || msg.status == 2 || msg.status == 18 || msg.status == 33)
      gnss.status = GnssStatus::PSRDIFF;
  }
  // Standard track is clockwise from north. NavINST INS-aided GPSFix uses
  // atan2(north,east) in the actual NovAtel driver; select explicitly.
  if (msg.motion_source && std::isfinite(msg.track) &&
      std::isfinite(msg.speed) && msg.speed >= 0 && std::isfinite(msg.climb)) {
    const double track = msg.track * std::acos(-1.0) / 180.0;
    gnss.linear_velocity = track_from_east
        ? Eigen::Vector3d(msg.speed * std::cos(track), msg.speed * std::sin(track), msg.climb)
        : Eigen::Vector3d(msg.speed * std::sin(track), msg.speed * std::cos(track), msg.climb);
  }
  if (msg.position_covariance_type != 0)
    for (int i = 0; i < 3; ++i) {
      const double variance = msg.position_covariance[4 * i];
      if (!std::isfinite(variance) || variance < 0) return std::nullopt;
      gnss.position_std_dev[i] = std::sqrt(variance);
    }
  // err_* are 95% confidence estimates. Zero denotes absent information here.
  if (std::isfinite(msg.err_horz) && msg.err_horz > 0) gnss.horizontal_accuracy = msg.err_horz;
  if (std::isfinite(msg.err_vert) && msg.err_vert > 0) gnss.vertical_accuracy = msg.err_vert;
  if (std::isfinite(msg.err_speed) && msg.err_speed > 0) gnss.speed_accuracy = msg.err_speed;
  return gnss;
}

inline size_t FieldSize(uint8_t type) {
  using F = sensor_msgs::msg::PointField;
  switch (type) {
    case F::INT8: case F::UINT8: return 1;
    case F::INT16: case F::UINT16: return 2;
    case F::INT32: case F::UINT32: case F::FLOAT32: return 4;
    case F::FLOAT64: return 8;
    default: return 0;
  }
}
inline double ReadField(const uint8_t *bytes, uint8_t type, bool swap) {
  auto read = [&](auto tag) {
    using T = decltype(tag);
    std::array<uint8_t, sizeof(T)> data;
    std::memcpy(data.data(), bytes, sizeof(T));
    if (swap) std::reverse(data.begin(), data.end());
    T value;
    std::memcpy(&value, data.data(), sizeof(T));
    return static_cast<double>(value);
  };
  using F = sensor_msgs::msg::PointField;
  switch (type) {
    case F::INT8: return read(int8_t{});
    case F::UINT8: return read(uint8_t{});
    case F::INT16: return read(int16_t{});
    case F::UINT16: return read(uint16_t{});
    case F::INT32: return read(int32_t{});
    case F::UINT32: return read(uint32_t{});
    case F::FLOAT32: return read(float{});
    case F::FLOAT64: return read(double{});
    default: return std::numeric_limits<double>::quiet_NaN();
  }
}
inline std::optional<PointCloud> ToPointCloud(const sensor_msgs::msg::PointCloud2 &msg,
                                    uint64_t received_ns,
                                    const std::string &time_field = "timestamp",
                                    double time_scale = 1e-9) {
  const auto time = Timestamp(msg.header.stamp);
  if (!time || !msg.width || !msg.height || !msg.point_step ||
      msg.row_step < uint64_t(msg.width) * msg.point_step ||
      uint64_t(msg.row_step) * msg.height > msg.data.size())
    return std::nullopt;
  using Field = sensor_msgs::msg::PointField;
  auto field = [&](const std::string &name) -> const Field * {
    for (const auto &f : msg.fields)
      if (f.name == name) return &f;
    return nullptr;
  };
  const Field *x = field("x"), *y = field("y"), *z = field("z");
  if (!std::isfinite(time_scale) || time_scale <= 0) return std::nullopt;
  const Field *intensity = field("intensity"), *point_time = field(time_field);
  auto valid = [&](const Field *f) {
    return f && f->count == 1 && FieldSize(f->datatype) &&
           f->offset <= msg.point_step &&
           FieldSize(f->datatype) <= msg.point_step - f->offset;
  };
  if (!valid(x) || !valid(y) || !valid(z) || (intensity && !valid(intensity)) ||
      (point_time && !valid(point_time)))
    return std::nullopt;
  const uint16_t one = 1;
  const bool host_big_endian = *reinterpret_cast<const uint8_t *>(&one) == 0;
  const bool swap = msg.is_bigendian != host_big_endian;
  PointCloud point_cloud;
  point_cloud.meas_ts_ns = *time;
  point_cloud.recv_ts_ns = received_ns;
  point_cloud.has_intensity = intensity != nullptr;
  point_cloud.has_point_time = point_time != nullptr;
  const size_t count = size_t(msg.width) * msg.height;
  point_cloud.cloud.reserve(count);
  point_cloud.cloud.header.stamp = *time / 1000;  // PCL stamp is in microseconds.
  point_cloud.cloud.header.frame_id = msg.header.frame_id;
  if (point_time) point_cloud.point_time_offsets_s.reserve(count);
  for (uint32_t row = 0; row < msg.height; ++row) {
    for (uint32_t col = 0; col < msg.width; ++col) {
      const auto *bytes = msg.data.data() + size_t(row) * msg.row_step +
                          size_t(col) * msg.point_step;
      auto value = [&](const Field *f) {
        return ReadField(bytes + f->offset, f->datatype, swap);
      };
      PointCloud::PointType point;
      point.x = float(value(x));
      point.y = float(value(y));
      point.z = float(value(z));
      point.intensity = intensity ? float(value(intensity)) : 0.0f;
      // M3DGR: timestamp [ns]; NavINST Velodyne: time [s]. Never guess units.
      // Offsets are relative to the message stamp and may be negative (NavINST
      // stamps scans near their end). Keep the original reference and sign.
      const double offset = point_time ? value(point_time) * time_scale : 0;
      if (std::isfinite(point.x) && std::isfinite(point.y) &&
          std::isfinite(point.z) && std::isfinite(point.intensity) &&
          std::isfinite(offset)) {
        point_cloud.cloud.push_back(point);
        if (point_time) point_cloud.point_time_offsets_s.push_back(offset);
      }
    }
  }
  point_cloud.cloud.is_dense = true;
  if (!point_cloud.IsValid()) return std::nullopt;
  return point_cloud;
}
}  // namespace SLAM::Localization::adapter
