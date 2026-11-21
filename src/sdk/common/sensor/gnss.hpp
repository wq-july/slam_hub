#pragma once

#include <Eigen/Eigen>
#include <cmath>
#include <cstdint>
#include <limits>
#include <map>
#include <string>

namespace SLAM {
namespace Localization {

enum class GnssMeasureMode : uint8_t {
  PARTIAL = 0,  // 纵向观测
  ALL = 1,      // 全量观测
  DISCARD = 2   // 丢弃观测
};

enum class GnssStatus {
  /**
   * Not using the GNSS solution if status is INVALID or PROPAGATED.
   * INVALID solution due to insufficient observations, integrity warning...
   */
  INVALID = 0,
  // PROPAGATED by a Kalman filter without new observations.
  PROPAGATED,

  /**
   * Recommended using the following types of solution.
   * Standard GNSS solution without any corrections.
   */
  SINGLE = 100,
  // Pseudorange differential solution, including WAAS/SBAS solution.
  PSRDIFF,
  // Precise Point Positioning (PPP) solution.
  PPP,
  // Real Time Kinematic (RTK) float solution.
  RTK_FLOAT,
  // SINGLE, PSRDIFF, PPP, RTK_FLOAT or ... are OK, for compatibility.
  OK = 199,

  // RTK integer solution.
  RTK_INTEGER = 200,
  // RTK_INTEGER or ... are GOOD, for compatibility.
  GOOD = 299
};

inline bool IsUsableGnssStatus(GnssStatus status) {
  switch (status) {
    case GnssStatus::SINGLE:
    case GnssStatus::PSRDIFF:
    case GnssStatus::PPP:
    case GnssStatus::RTK_FLOAT:
    case GnssStatus::RTK_INTEGER:
    case GnssStatus::OK:
    case GnssStatus::GOOD:
      return true;
    default:
      return false;
  }
}

typedef struct {
  GnssStatus status = GnssStatus::INVALID;

  /**
   * Position measurement time in nanoseconds, using the same clock and epoch
   * as Imu::meas_ts_ns. Convert GPS time before passing data into the SDK.
   */
  uint64_t measurement_time = 0;

  uint64_t gps_utc_time = 0;
  /**
   * Position of the GNSS antenna phase center. in the WGS84 reference frame.
   * Components: [longitude (degrees), latitude (degrees), height (meters)].
   */
  Eigen::Vector3d position =
      Eigen::Vector3d::Constant(std::numeric_limits<double>::quiet_NaN());
  // NovAtel GPSFix has MSL altitude. Initialization projects lon/lat at zero
  // ellipsoid height and uses relative MSL for local up; raw height is
  // retained.
  bool height_is_ellipsoidal = true;
  // Position measurement uncertainty(East/north/up in meters).
  Eigen::Vector3d position_std_dev =
      Eigen::Vector3d::Constant(std::numeric_limits<double>::quiet_NaN());

  // East/north/up in meters per second.
  Eigen::Vector3d linear_velocity =
      Eigen::Vector3d::Constant(std::numeric_limits<double>::quiet_NaN());
  // velocity measurement uncertainty(East/north/up in meters per second).
  Eigen::Vector3d linear_velocity_std_dev =
      Eigen::Vector3d::Constant(std::numeric_limits<double>::quiet_NaN());

  // Receiver-reported accuracy estimates, not ENU covariance or per-axis std.
  double horizontal_accuracy = std::numeric_limits<double>::quiet_NaN();  // m
  double vertical_accuracy = std::numeric_limits<double>::quiet_NaN();    // m
  double speed_accuracy = std::numeric_limits<double>::quiet_NaN();       // m/s

  // Number of satellites in position solution.
  uint32_t num_sats = 0;

  uint64_t recv_timestamp_ns = 0;
  uint64_t datacall_timestamp_ns = 0;
  uint64_t done_timestamp_ns = 0;

  bool HasValidPosition() const {
    return IsUsableGnssStatus(status) &&
           measurement_time <= uint64_t(std::numeric_limits<int64_t>::max()) &&
           position.allFinite() && std::abs(position.x()) <= 180 &&
           std::abs(position.y()) <= 90;
  }
} Gnss;

static inline GnssStatus GetGnssStatusEnum(const std::string& status_str) {
  GnssStatus status = GnssStatus::INVALID;
  static const std::map<std::string, GnssStatus> GnssStatusTable{
      {"INVALID", GnssStatus::INVALID},
      {"PROPAGATED", GnssStatus::PROPAGATED},
      {"SINGLE", GnssStatus::SINGLE},
      {"PSRDIFF", GnssStatus::PSRDIFF},
      {"PPP", GnssStatus::PPP},
      {"RTK_FLOAT", GnssStatus::RTK_FLOAT},
      {"OK", GnssStatus::OK},
      {"RTK_INTEGER", GnssStatus::RTK_INTEGER},
      {"GOOD", GnssStatus::GOOD}};
  const auto& it = GnssStatusTable.find(status_str);
  if (it != GnssStatusTable.end()) {
    status = it->second;
  }

  return status;
}

static inline std::string GetGnssStatusStr(const GnssStatus& status) {
  std::string status_str = "";
  static const std::map<GnssStatus, std::string> GnssStatusTable{
      {GnssStatus::INVALID, "INVALID"},
      {GnssStatus::PROPAGATED, "PROPAGATED"},
      {GnssStatus::SINGLE, "SINGLE"},
      {GnssStatus::PSRDIFF, "PSRDIFF"},
      {GnssStatus::PPP, "PPP"},
      {GnssStatus::RTK_FLOAT, "RTK_FLOAT"},
      {GnssStatus::OK, "OK"},
      {GnssStatus::RTK_INTEGER, "RTK_INTEGER"},
      {GnssStatus::GOOD, "GOOD"}};
  const auto& it = GnssStatusTable.find(status);
  if (it != GnssStatusTable.end()) {
    status_str = it->second;
  }

  return status_str;
}

}  // namespace Localization
}  // namespace SLAM
