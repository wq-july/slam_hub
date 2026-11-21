#pragma once
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <limits>

#include "common/sensor/gnss.hpp"
#include "common/transform/coordinate.hpp"

using namespace SLAM::Localization;
namespace SLAM {
namespace Common {

// Multiply an angle in degrees by this factor to obtain radians.
inline constexpr double kDegreesToRadians = 3.14159265358979323846 / 180.0;

static Eigen::Vector3d R2ypr(const Eigen::Matrix3d& R) {
  Eigen::Vector3d n = R.col(0);
  Eigen::Vector3d o = R.col(1);
  Eigen::Vector3d a = R.col(2);

  Eigen::Vector3d ypr(3);
  double y = atan2(n(1), n(0));
  double p = atan2(-n(2), n(0) * cos(y) + n(1) * sin(y));
  double r =
      atan2(a(0) * sin(y) - a(1) * cos(y), -o(0) * sin(y) + o(1) * cos(y));
  ypr(0) = y;
  ypr(1) = p;
  ypr(2) = r;

  return ypr;
}

static Eigen::Matrix3d ypr2R(const Eigen::Vector3d& ypr) {
  double y = ypr(0);
  double p = ypr(1);
  double r = ypr(2);

  Eigen::Matrix<double, 3, 3> Rz;
  Rz << cos(y), -sin(y), 0, sin(y), cos(y), 0, 0, 0, 1;

  Eigen::Matrix<double, 3, 3> Ry;
  Ry << cos(p), 0., sin(p), 0., 1., 0., -sin(p), 0., cos(p);

  Eigen::Matrix<double, 3, 3> Rx;
  Rx << 1., 0., 0., 0., cos(r), -sin(r), 0., sin(r), cos(r);

  return Rz * Ry * Rx;
}

// @brief: normalize angle to (-PI, PI]
static double NormalizeAngle(double radian_angle) {
  radian_angle = radian_angle > M_PI ? radian_angle - 2 * M_PI : radian_angle;
  radian_angle = radian_angle <= -M_PI ? radian_angle + 2 * M_PI : radian_angle;
  return radian_angle;
}

static Eigen::Matrix3d SkewMatrix(const Eigen::Vector3d& v) {
  Eigen::Matrix3d m;
  m.fill(0.);
  m(0, 1) = -v(2);
  m(0, 2) = v(1);
  m(1, 2) = -v(0);
  m(1, 0) = v(2);
  m(2, 0) = -v(1);
  m(2, 1) = v(0);
  return m;
}

static Eigen::Vector3d LLA2DIS(const Gnss& gnss_start, const Gnss& gnss_end) {
  Eigen::Vector3d enu_start = Eigen::Vector3d::Zero();
  Eigen::Vector3d enu_end = Eigen::Vector3d::Zero();
  auto* converter = CoordinateTrans::GetInstance();
  if (!converter->ProjectPosition(
          gnss_start.position, gnss_start.height_is_ellipsoidal, &enu_start) ||
      !converter->ProjectPosition(gnss_end.position,
                                  gnss_end.height_is_ellipsoidal, &enu_end))
    return Eigen::Vector3d::Constant(std::numeric_limits<double>::quiet_NaN());
  return enu_end - enu_start;
}

}  // namespace Common
}  // namespace SLAM
