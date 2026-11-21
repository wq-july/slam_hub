#include "common/transform/coordinate.hpp"

#include <iomanip>

namespace SLAM {
namespace Localization {

/* Ellipsoid model constants (actual values here are for WGS84) */
double UTMScaleFactor = 0.9996;

CoordinateTrans* CoordinateTrans::GetInstance() {
  static CoordinateTrans converter;
  return &converter;
}

bool CoordinateTrans::SetOrigin(const Eigen::Vector3d& origin,
                                bool height_is_ellipsoidal,
                                uint64_t timestamp) {
  if (!origin.allFinite() || std::abs(origin.x()) > 180 ||
      std::abs(origin.y()) > 90)
    return false;
  std::call_once(origin_once_, [&] {
    origin_ = origin;
    origin_height_is_ellipsoidal_ = height_is_ellipsoidal;
    origin_timestamp_ = timestamp;
    auto projection_origin = origin;
    if (!height_is_ellipsoidal) projection_origin.z() = 0;
    LLA2ECEF(projection_origin, &origin_ecef_m_);

    const double sLon = sin(Deg2Rad(origin.x()));
    const double sLat = sin(Deg2Rad(origin.y()));
    const double cLon = cos(Deg2Rad(origin.x()));
    const double cLat = cos(Deg2Rad(origin.y()));
    matrix_ecef_to_enu_ << -sLon, cLon, 0, -sLat * cLon, -sLat * sLon, cLat,
        cLat * cLon, cLat * sLon, sLat;
    matrix_enu_to_ecef_ = matrix_ecef_to_enu_.transpose();
    // Publish fully constructed immutable matrices to all conversion threads.
    origin_ready_.store(true, std::memory_order_release);
    LOG(INFO) << "[COMMON] Fixed world origin: " << std::setprecision(15)
              << origin.transpose()
              << ", height=" << (height_is_ellipsoidal ? "ellipsoid" : "MSL");
  });
  return origin_height_is_ellipsoidal_ == height_is_ellipsoidal &&
         origin_.isApprox(origin, 1e-12);
}

bool CoordinateTrans::GetOrigin(Eigen::Vector3d* origin,
                                bool* height_is_ellipsoidal) const {
  if (!origin || !HasOrigin()) return false;
  *origin = origin_;
  if (height_is_ellipsoidal)
    *height_is_ellipsoidal = origin_height_is_ellipsoidal_;
  return true;
}

bool CoordinateTrans::LLA2ENU(const Eigen::Vector3d& lla,
                              Eigen::Vector3d* enu) const {
  if (!enu || !HasOrigin() || !lla.allFinite() || std::abs(lla.x()) > 180 ||
      std::abs(lla.y()) > 90)
    return false;
  Eigen::Vector3d ecef;
  LLA2ECEF(lla, &ecef);
  return ECEF2ENU(ecef, enu);
}

bool CoordinateTrans::ENU2LLA(const Eigen::Vector3d& enu,
                              Eigen::Vector3d* lla) const {
  if (!lla || !enu.allFinite()) return false;
  Eigen::Vector3d ecef;
  if (!ENU2ECEF(enu, &ecef)) return false;
  ECEF2LLA(ecef, lla);
  return lla->allFinite();
}

bool CoordinateTrans::ProjectPosition(const Eigen::Vector3d& position,
                                      bool height_is_ellipsoidal,
                                      Eigen::Vector3d* enu) const {
  if (!enu || !position.allFinite() || std::abs(position.x()) > 180 ||
      std::abs(position.y()) > 90)
    return false;
  if (!HasOrigin()) return false;
  if (height_is_ellipsoidal != origin_height_is_ellipsoidal_) {
    LOG_EVERY_T(WARNING, 5.0)
        << "GNSS position rejected an altitude datum change";
    return false;
  }
  auto lla = position;
  const double height = position.z();
  if (!height_is_ellipsoidal) lla.z() = 0;
  if (!LLA2ENU(lla, enu)) return false;
  // MSL 模式以高差近似高程基准转换，但保留 ECEF→ENU 的曲率项。
  // 直接覆盖 z 会把“高程差”当成 ENU Up，与 INS 的 ENU 轨迹越远越不一致。
  if (!height_is_ellipsoidal) enu->z() += height - origin_.z();
  return enu->allFinite();
}

bool CoordinateTrans::ProjectRelativePosition(const Eigen::Vector3d& position,
                                              const Eigen::Vector3d& reference,
                                              bool height_is_ellipsoidal,
                                              Eigen::Vector3d* enu) const {
  if (!enu || !position.allFinite() || !reference.allFinite() ||
      std::abs(position.x()) > 180 || std::abs(reference.x()) > 180 ||
      std::abs(position.y()) > 90 || std::abs(reference.y()) > 90)
    return false;
  auto point = position, origin = reference;
  if (!height_is_ellipsoidal) point.z() = origin.z() = 0;
  Eigen::Vector3d point_ecef, origin_ecef;
  LLA2ECEF(point, &point_ecef);
  LLA2ECEF(origin, &origin_ecef);
  const double lon = Deg2Rad(reference.x()), lat = Deg2Rad(reference.y());
  const double sl = std::sin(lon), cl = std::cos(lon);
  const double sp = std::sin(lat), cp = std::cos(lat);
  Eigen::Matrix3d rotation;
  rotation << -sl, cl, 0, -sp * cl, -sp * sl, cp, cp * cl, cp * sl, sp;
  *enu = rotation * (point_ecef - origin_ecef);
  if (!height_is_ellipsoidal) enu->z() += position.z() - reference.z();
  return enu->allFinite();
}

double CoordinateTrans::ComputeDistanceByLLH(const Eigen::Vector3d& p1,
                                             const Eigen::Vector3d& p2) {
  double lat1 = Deg2Rad(p1.y());
  double lon1 = Deg2Rad(p1.x());
  double lat2 = Deg2Rad(p2.y());
  double lon2 = Deg2Rad(p2.x());

  double d_lat = lat1 - lat2;
  double d_lon = lon1 - lon2;

  double d_sigma =
      2 * asin(sqrt(pow(sin(d_lat / 2), 2) +
                    cos(lat1) * cos(lat2) * pow(sin(d_lon / 2), 2)));

  return kEarthRadius * d_sigma * 1000;
}

void CoordinateTrans::LatLon2UTM(const double& lon_rad, const double& lat_rad,
                                 Eigen::Vector2d* utm_xy, int* zone_id) {
  *zone_id = static_cast<int>((Rad2Deg(lon_rad) + 180) / 6) + 1;

  LatLon2XY(lat_rad, lon_rad, UTMCentralMeridian(*zone_id), utm_xy);
  (*utm_xy)[0] = (*utm_xy)[0] * UTMScaleFactor + 500000.0;
  (*utm_xy)[1] = (*utm_xy)[1] * UTMScaleFactor;
  if ((*utm_xy)[1] < 0.0) {
    (*utm_xy)[1] += 10000000.0;
  }
}

void CoordinateTrans::LatLon2UTMWithFixedZone(const double& lon_rad,
                                              const double& lat_rad,
                                              const int& zone_id,
                                              Eigen::Vector2d* utm_xy) {
  int zone = zone_id;
  LatLon2XY(lat_rad, lon_rad, UTMCentralMeridian(zone), utm_xy);
  (*utm_xy)[0] = (*utm_xy)[0] * UTMScaleFactor + 500000.0;
  (*utm_xy)[1] = (*utm_xy)[1] * UTMScaleFactor;
  if ((*utm_xy)[1] < 0.0) {
    (*utm_xy)[1] += 10000000.0;
  }
}

void CoordinateTrans::UTM2LatLon(double x, double y, int zone, bool southhemi,
                                 double* lat, double* lon) {
  x -= 500000.0;
  x /= UTMScaleFactor;

  /* If in southern hemisphere, adjust y accordingly. */
  if (southhemi) {
    y -= 10000000.0;
  }

  y /= UTMScaleFactor;

  double cmeridian = UTMCentralMeridian(zone);
  XY2LatLon(x, y, cmeridian, lat, lon);
  *lat = Rad2Deg(*lat);
  *lon = Rad2Deg(*lon);
}

double CoordinateTrans::UTMCentralMeridian(int zone) {
  return Deg2Rad(-183.0 + (zone * 6.0));
}

double CoordinateTrans::Arclength0fMeridian(double lat) {
  double alpha = 0.0;
  double beta = 0.0;
  double gamma = 0.0;
  double delta = 0.0;
  double epsilon = 0.0;
  double n = 0.0;
  double result = 0.0;

  /* Precalculate n */
  n = (kSemimajorAxis - kSemiminorAxis) / (kSemimajorAxis + kSemiminorAxis);

  /* Precalculate alpha */
  alpha = ((kSemimajorAxis + kSemiminorAxis) / 2.0) *
          (1.0 + (pow(n, 2.0) / 4.0) + (pow(n, 4.0) / 64.0));

  /* Precalculate beta */
  beta = (-3.0 * n / 2.0) + (9.0 * pow(n, 3.0) / 16.0) +
         (-3.0 * pow(n, 5.0) / 32.0);

  /* Precalculate gamma */
  gamma = (15.0 * pow(n, 2.0) / 16.0) + (-15.0 * pow(n, 4.0) / 32.0);

  /* Precalculate delta */
  delta = (-35.0 * pow(n, 3.0) / 48.0) + (105.0 * pow(n, 5.0) / 256.0);

  /* Precalculate epsilon */
  epsilon = (315.0 * pow(n, 4.0) / 512.0);

  /* Now calculate the sum of the series and return */
  result = alpha * (lat + (beta * sin(2.0 * lat)) + (gamma * sin(4.0 * lat)) +
                    (delta * sin(6.0 * lat)) + (epsilon * sin(8.0 * lat)));

  return result;
}

void CoordinateTrans::LatLon2XY(double lat, double lon, double lon_cm,
                                Eigen::Vector2d* utm_xy) {
  double nn = 0.0;
  double nu2 = 0.0;
  double ep2 = 0.0;
  double t = 0.0;
  double t2 = 0.0;
  double l = 0.0;
  double l3coef = 0.0;
  double l4coef = 0.0;
  double l5coef = 0.0;
  double l6coef = 0.0;
  double l7coef = 0.0;
  double l8coef = 0.0;
  double tmp = 0.0;

  /* Precalculate ep2 */
  ep2 = (pow(kSemimajorAxis, 2.0) - pow(kSemiminorAxis, 2.0)) /
        pow(kSemiminorAxis, 2.0);

  /* Precalculate nu2 */
  nu2 = ep2 * pow(cos(lat), 2.0);

  /* Precalculate nn */
  nn = pow(kSemimajorAxis, 2.0) / (kSemiminorAxis * sqrt(1 + nu2));

  /* Precalculate t */
  t = tan(lat);
  t2 = t * t;
  tmp = (t2 * t2 * t2) - pow(t, 6.0);

  /* Precalculate l */
  l = lon - lon_cm;

  /* Precalculate coefficients for l**nn in the equations below
   so a normal human being can read the expressions for easting
   and northing
   -- l**1 and l**2 have coefficients of 1.0 */
  l3coef = 1.0 - t2 + nu2;

  l4coef = 5.0 - t2 + 9 * nu2 + 4.0 * (nu2 * nu2);

  l5coef = 5.0 - 18.0 * t2 + (t2 * t2) + 14.0 * nu2 - 58.0 * t2 * nu2;

  l6coef = 61.0 - 58.0 * t2 + (t2 * t2) + 270.0 * nu2 - 330.0 * t2 * nu2;

  l7coef = 61.0 - 479.0 * t2 + 179.0 * (t2 * t2) - (t2 * t2 * t2);

  l8coef = 1385.0 - 3111.0 * t2 + 543.0 * (t2 * t2) - (t2 * t2 * t2);

  /* Calculate easting (x) */
  (*utm_xy)[0] = nn * cos(lat) * l +
                 (nn / 6.0 * pow(cos(lat), 3.0) * l3coef * pow(l, 3.0)) +
                 (nn / 120.0 * pow(cos(lat), 5.0) * l5coef * pow(l, 5.0)) +
                 (nn / 5040.0 * pow(cos(lat), 7.0) * l7coef * pow(l, 7.0));

  /* Calculate northing (y) */
  (*utm_xy)[1] = Arclength0fMeridian(lat) +
                 (t / 2.0 * nn * pow(cos(lat), 2.0) * pow(l, 2.0)) +
                 (t / 24.0 * nn * pow(cos(lat), 4.0) * l4coef * pow(l, 4.0)) +
                 (t / 720.0 * nn * pow(cos(lat), 6.0) * l6coef * pow(l, 6.0)) +
                 (t / 40320.0 * nn * pow(cos(lat), 8.0) * l8coef * pow(l, 8.0));
}

void CoordinateTrans::XY2LatLon(double x, double y, double lambda0, double* lat,
                                double* lon) {
  double phif = 0.0;
  double nf = 0.0;
  double nfpow = 0.0;
  double nuf2 = 0.0;
  double ep2 = 0.0;
  double tf = 0.0;
  double tf2 = 0.0;
  double tf4 = 0.0;
  double cf = 0.0;

  double x1frac = 0.0;
  double x2frac = 0.0;
  double x3frac = 0.0;
  double x4frac = 0.0;
  double x5frac = 0.0;
  double x6frac = 0.0;
  double x7frac = 0.0;
  double x8frac = 0.0;

  double x2poly = 0.0;
  double x3poly = 0.0;
  double x4poly = 0.0;
  double x5poly = 0.0;
  double x6poly = 0.0;
  double x7poly = 0.0;
  double x8poly = 0.0;

  /* Get the value of phif, the footpoint latitude. */
  phif = FootPointLatitude(y);

  /* Precalculate ep2 */
  ep2 = (pow(kSemimajorAxis, 2.0) - pow(kSemiminorAxis, 2.0)) /
        pow(kSemiminorAxis, 2.0);

  /* Precalculate cos (phif) */
  cf = cos(phif);

  /* Precalculate nuf2 */
  nuf2 = ep2 * pow(cf, 2.0);

  /* Precalculate nf and initialize nfpow */
  nf = pow(kSemimajorAxis, 2.0) / (kSemiminorAxis * sqrt(1 + nuf2));
  nfpow = nf;

  /* Precalculate tf */
  tf = tan(phif);
  tf2 = tf * tf;
  tf4 = tf2 * tf2;

  /* Precalculate fractional coefficients for x**n in the equations
   below to simplify the expressions for latitude and longitude. */
  x1frac = 1.0 / (nfpow * cf);

  nfpow *= nf; /* now equals nf**2) */
  x2frac = tf / (2.0 * nfpow);

  nfpow *= nf; /* now equals nf**3) */
  x3frac = 1.0 / (6.0 * nfpow * cf);

  nfpow *= nf; /* now equals nf**4) */
  x4frac = tf / (24.0 * nfpow);

  nfpow *= nf; /* now equals nf**5) */
  x5frac = 1.0 / (120.0 * nfpow * cf);

  nfpow *= nf; /* now equals nf**6) */
  x6frac = tf / (720.0 * nfpow);

  nfpow *= nf; /* now equals nf**7) */
  x7frac = 1.0 / (5040.0 * nfpow * cf);

  nfpow *= nf; /* now equals nf**8) */
  x8frac = tf / (40320.0 * nfpow);

  /* Precalculate polynomial coefficients for x**n.
   -- x**1 does not have a polynomial coefficient. */
  x2poly = -1.0 - nuf2;

  x3poly = -1.0 - 2 * tf2 - nuf2;

  x4poly = 5.0 + 3.0 * tf2 + 6.0 * nuf2 - 6.0 * tf2 * nuf2 -
           3.0 * (nuf2 * nuf2) - 9.0 * tf2 * (nuf2 * nuf2);

  x5poly = 5.0 + 28.0 * tf2 + 24.0 * tf4 + 6.0 * nuf2 + 8.0 * tf2 * nuf2;

  x6poly = -61.0 - 90.0 * tf2 - 45.0 * tf4 - 107.0 * nuf2 + 162.0 * tf2 * nuf2;

  x7poly = -61.0 - 662.0 * tf2 - 1320.0 * tf4 - 720.0 * (tf4 * tf2);

  x8poly = 1385.0 + 3633.0 * tf2 + 4095.0 * tf4 + 1575 * (tf4 * tf2);

  /* Calculate latitude */
  *lat = phif + x2frac * x2poly * (x * x) + x4frac * x4poly * pow(x, 4.0) +
         x6frac * x6poly * pow(x, 6.0) + x8frac * x8poly * pow(x, 8.0);

  /* Calculate longitude */
  *lon = lambda0 + x1frac * x + x3frac * x3poly * pow(x, 3.0) +
         x5frac * x5poly * pow(x, 5.0) + x7frac * x7poly * pow(x, 7.0);
}

double CoordinateTrans::FootPointLatitude(double y) {
  double y_ = 0.0;
  double alpha_ = 0.0;
  double beta_ = 0.0;
  double gamma_ = 0.0;
  double delta_ = 0.0;
  double epsilon_ = 0.0;
  double n = 0.0;
  double result = 0.0;

  /* Precalculate n (Eq. 10.18) */
  n = (kSemimajorAxis - kSemiminorAxis) / (kSemimajorAxis + kSemiminorAxis);

  /* Precalculate alpha_ (Eq. 10.22) */
  /* (Same as alpha in Eq. 10.17) */
  alpha_ = ((kSemimajorAxis + kSemiminorAxis) / 2.0) *
           (1 + (pow(n, 2.0) / 4) + (pow(n, 4.0) / 64));

  /* Precalculate y_ (Eq. 10.23) */
  y_ = y / alpha_;

  /* Precalculate beta_ (Eq. 10.22) */
  beta_ = (3.0 * n / 2.0) + (-27.0 * pow(n, 3.0) / 32.0) +
          (269.0 * pow(n, 5.0) / 512.0);

  /* Precalculate gamma_ (Eq. 10.22) */
  gamma_ = (21.0 * pow(n, 2.0) / 16.0) + (-55.0 * pow(n, 4.0) / 32.0);

  /* Precalculate delta_ (Eq. 10.22) */
  delta_ = (151.0 * pow(n, 3.0) / 96.0) + (-417.0 * pow(n, 5.0) / 128.0);

  /* Precalculate epsilon_ (Eq. 10.22) */
  epsilon_ = (1097.0 * pow(n, 4.0) / 512.0);

  /* Now calculate the sum of the series (Eq. 10.21) */
  result = y_ + (beta_ * sin(2.0 * y_)) + (gamma_ * sin(4.0 * y_)) +
           (delta_ * sin(6.0 * y_)) + (epsilon_ * sin(8.0 * y_));

  return result;
}

void CoordinateTrans::LLA2ECEF(const Eigen::Vector3d& lla,
                               Eigen::Vector3d* ecef) const {
  // https://github.com/dpq/pysatel/blob/master/pysatel/coord.py#L44
  double lon_rad = Deg2Rad(lla.x());
  double lat_rad = Deg2Rad(lla.y());
  double altitude = lla.z();
  double xi = sqrt(1 - kFirstEccentricitySquared * sin(lat_rad) * sin(lat_rad));
  ecef->x() = (kSemimajorAxis / xi + altitude) * cos(lat_rad) * cos(lon_rad);
  ecef->y() = (kSemimajorAxis / xi + altitude) * cos(lat_rad) * sin(lon_rad);
  ecef->z() =
      (kSemimajorAxis / xi * (1 - kFirstEccentricitySquared) + altitude) *
      sin(lat_rad);
}

void CoordinateTrans::ECEF2LLA(const Eigen::Vector3d& ecef,
                               Eigen::Vector3d* lla) const {
  // Convert ECEF coordinates to geodetic coordinates.
  // J. Zhu, "Conversion of Earth-centered Earth-fixed coordinates
  // to geodetic coordinates," IEEE Transactions on Aerospace and
  // Electronic Systems, vol. 30, pp. 957-961, 1994.

  double r = sqrt(ecef.x() * ecef.x() + ecef.y() * ecef.y());
  double Esq =
      kSemimajorAxis * kSemimajorAxis - kSemiminorAxis * kSemiminorAxis;
  double F = 54 * kSemiminorAxis * kSemiminorAxis * ecef.z() * ecef.z();
  double G = r * r + (1 - kFirstEccentricitySquared) * ecef.z() * ecef.z() -
             kFirstEccentricitySquared * Esq;
  double C =
      (kFirstEccentricitySquared * kFirstEccentricitySquared * F * r * r) /
      pow(G, 3);
  double S = cbrt(1 + C + sqrt(C * C + 2 * C));
  double P = F / (3 * pow((S + 1 / S + 1), 2) * G * G);
  double Q =
      sqrt(1 + 2 * kFirstEccentricitySquared * kFirstEccentricitySquared * P);
  double r_0 = -(P * kFirstEccentricitySquared * r) / (1 + Q) +
               sqrt(0.5 * kSemimajorAxis * kSemimajorAxis * (1 + 1.0 / Q) -
                    P * (1 - kFirstEccentricitySquared) * ecef.z() * ecef.z() /
                        (Q * (1 + Q)) -
                    0.5 * P * r * r);
  double U =
      sqrt(pow((r - kFirstEccentricitySquared * r_0), 2) + ecef.z() * ecef.z());
  double V = sqrt(pow((r - kFirstEccentricitySquared * r_0), 2) +
                  (1 - kFirstEccentricitySquared) * ecef.z() * ecef.z());
  double Z_0 =
      kSemiminorAxis * kSemiminorAxis * ecef.z() / (kSemimajorAxis * V);

  lla->z() = U * (1 - kSemiminorAxis * kSemiminorAxis / (kSemimajorAxis * V));
  lla->y() = Rad2Deg(atan((ecef.z() + kSecondEccentricitySquared * Z_0) / r));
  lla->x() = Rad2Deg(atan2(ecef.y(), ecef.x()));
}

bool CoordinateTrans::ECEF2ENU(const Eigen::Vector3d& ecef,
                               Eigen::Vector3d* enu) const {
  if (!enu || !HasOrigin()) return false;
  *enu = matrix_ecef_to_enu_ * (ecef - origin_ecef_m_);
  return enu->allFinite();
}

bool CoordinateTrans::ENU2ECEF(const Eigen::Vector3d& enu,
                               Eigen::Vector3d* ecef) const {
  if (!ecef || !HasOrigin()) return false;
  *ecef = matrix_enu_to_ecef_ * enu + origin_ecef_m_;
  return ecef->allFinite();
}

double CoordinateTrans::TransformLatForGCJ02(const double x, const double y) {
  double ret = -100.0 + 2.0 * x + 3.0 * y + 0.2 * y * y + 0.1 * x * y +
               0.2 * std::sqrt(std::fabs(x));
  ret += (20.0 * std::sin(6.0 * x * M_PI) + 20.0 * std::sin(2.0 * x * M_PI)) *
         2.0 / 3.0;
  ret +=
      (20.0 * std::sin(y * M_PI) + 40.0 * std::sin(y / 3.0 * M_PI)) * 2.0 / 3.0;
  ret += (160.0 * std::sin(y / 12.0 * M_PI) + 320 * std::sin(y * M_PI / 30.0)) *
         2.0 / 3.0;
  return ret;
}

double CoordinateTrans::TransformLonForGCJ02(const double x, const double y) {
  double ret = 300.0 + x + 2.0 * y + 0.1 * x * x + 0.1 * x * y +
               0.1 * std::sqrt(std::fabs(x));
  ret += (20.0 * std::sin(6.0 * x * M_PI) + 20.0 * std::sin(2.0 * x * M_PI)) *
         2.0 / 3.0;
  ret +=
      (20.0 * std::sin(x * M_PI) + 40.0 * std::sin(x / 3.0 * M_PI)) * 2.0 / 3.0;
  ret +=
      (150.0 * std::sin(x / 12.0 * M_PI) + 300.0 * std::sin(x / 30.0 * M_PI)) *
      2.0 / 3.0;
  return ret;
}

bool CoordinateTrans::IsOutOfChina(const double lat, const double lon) {
  if (lon < 72.004 || lon > 137.8347) return true;
  if (lat < 0.8293 || lat > 55.8271) return true;
  return false;
}

bool CoordinateTrans::WGS842GCJ02(const Eigen::Vector3d& lla_wgs,
                                  Eigen::Vector3d* lla_gcj) {
  if (nullptr == lla_gcj) {
    return false;
  }
  if (IsOutOfChina(lla_wgs.y(), lla_wgs.x())) {
    *lla_gcj = lla_wgs;
    return false;
  }

  double dLat = TransformLatForGCJ02(lla_wgs.x() - 105.0, lla_wgs.y() - 35.0);
  double dLon = TransformLonForGCJ02(lla_wgs.x() - 105.0, lla_wgs.y() - 35.0);
  double radLat = lla_wgs.y() / 180.0 * M_PI;
  double magic = std::sin(radLat);
  magic = 1 - kGcjFirstEccentricitySquared * magic * magic;
  double sqrtMagic = std::sqrt(magic);
  dLat = (dLat * 180.0) /
         ((kGcjSemimajorAxis * (1 - kGcjFirstEccentricitySquared)) /
          (magic * sqrtMagic) * M_PI);
  dLon = (dLon * 180.0) /
         (kGcjSemimajorAxis / sqrtMagic * std::cos(radLat) * M_PI);

  lla_gcj->y() = lla_wgs.y() + dLat;
  lla_gcj->x() = lla_wgs.x() + dLon;
  lla_gcj->z() = lla_wgs.z();

  // LOG(INFO) << "[COMMON] " << std::setprecision(15)
  //                 << "originial wgs84 lla : " << lla_wgs
  //                 << " convert to gcj02 lla : " << *lla_gcj;

  return true;
}

}  // namespace Localization
}  // namespace SLAM
