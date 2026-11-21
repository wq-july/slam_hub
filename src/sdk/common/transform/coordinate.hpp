#pragma once

#include <glog/logging.h>

#include <Eigen/Core>
#include <atomic>
#include <cmath>
#include <mutex>

namespace SLAM {
namespace Localization {

// All coordinates use Eigen::Vector3d:
// - LLA/LLH: [longitude (degrees), latitude (degrees), ellipsoid height
// (meters)].
// - ENU: [east, north, up] in meters relative to the selected origin.
// - ECEF: [X, Y, Z] in meters in the Earth-centered, Earth-fixed frame.
class CoordinateTrans {
 public:
  CoordinateTrans(CoordinateTrans const&) = delete;

  CoordinateTrans& operator=(CoordinateTrans const&) = delete;

  static CoordinateTrans* GetInstance();

  // The process has one immutable world origin, initialized by GNSS.
  bool HasOrigin() const {
    return origin_ready_.load(std::memory_order_acquire);
  }

  // First valid call wins. Later calls never overwrite it; false indicates
  // invalid input or an origin/datum different from the already fixed origin.
  bool SetOrigin(const Eigen::Vector3d& origin,
                 bool height_is_ellipsoidal = true, uint64_t timestamp = 0);
  uint64_t OriginTimestamp() const {
    return HasOrigin() ? origin_timestamp_ : 0;
  }
  bool GetOrigin(Eigen::Vector3d* origin,
                 bool* height_is_ellipsoidal = nullptr) const;

  // Ellipsoid-height LLA relative to the singleton's projection origin.
  // An MSL origin uses height zero for this horizontal projection.
  bool LLA2ENU(const Eigen::Vector3d& lla, Eigen::Vector3d* enu) const;
  bool ENU2LLA(const Eigen::Vector3d& enu, Eigen::Vector3d* lla) const;

  // Project a GNSS position using the already committed world origin and
  // matching height datum. MSL uses relative receiver height. Never sets
  // origin.
  bool ProjectPosition(const Eigen::Vector3d& position,
                       bool height_is_ellipsoidal, Eigen::Vector3d* enu) const;
  // 计算相对指定基准的 ENU，独立于进程世界原点。两点使用同一高程基准。
  bool ProjectRelativePosition(const Eigen::Vector3d& position,
                               const Eigen::Vector3d& reference,
                               bool height_is_ellipsoidal,
                               Eigen::Vector3d* enu) const;

  // Compute distance by lla, return m
  double ComputeDistanceByLLH(const Eigen::Vector3d& p1,
                              const Eigen::Vector3d& p2);

  /*
   * LatLon2UTM
   *
   * Converts a latitude/longitude coordiante to x and y coordinates in the
   * Universal Transverse Mercator projection.
   *
   * Inputs:
   *   lla - Latitude / Longitude of the point, in radians
   *   zone - UTM zone to be used for calculating values for x and y.
   *          If zone is less than 1 or greater than 60, the routine
   *          will determine the appropriate zone from the value of lon.
   *
   * Outputs:
   *   utm_xy - A 2-element array where the UTM x and y values will be stored.
   *   zone_id - zone id in UTM coordiante
   *
   * Returns:
   *   void
   *
   */
  void LatLon2UTM(const double& lon_rad, const double& lat_rad,
                  Eigen::Vector2d* utm_xy, int* zone_id);
  void LatLon2UTMWithFixedZone(const double& lon_rad, const double& lat_rad,
                               const int& zone_id, Eigen::Vector2d* utm_xy);

  /*
   * UTM2LatLon
   *
   * Converts x and y coordinates in the Universal Transverse Mercator
   * projection to a latitude/longitude pair.
   *
   * Inputs:
   *	x - The easting of the point, in meters.
   *	y - The northing of the point, in meters.
   *	zone - The UTM zone in which the point lies.
   *	southhemi - True if the point is in the southern hemisphere;
   *               false otherwise.
   *
   * Outputs:
   *	lat - latitude of the point, in degree.
   *	lon - longitude of the point, in degree.
   *
   * Returns:
   *	The function does not return a value.
   *
   */
  void UTM2LatLon(double x, double y, int zone, bool southhemi, double* lat,
                  double* lon);

  /*
   * conversion from wgs84 to gcj02
   * Inputs:
   *   lla_wgs - [longitude (degrees), latitude (degrees), height (meters)]
   *
   * Outputs:
   *   lla_gcj - Same component order and units as lla_wgs
   *
   * Returns:
   *   true on success; false for null output or coordinates outside China.
   *   Outside China, the input is copied to the output unchanged.
   */
  bool WGS842GCJ02(const Eigen::Vector3d& lla_wgs, Eigen::Vector3d* lla_gcj);

 private:
  CoordinateTrans() = default;

  // Convert Geodetic coordinates to ECEF coordinates.
  void LLA2ECEF(const Eigen::Vector3d& lla, Eigen::Vector3d* ecef) const;

  // Convert ECEF coordinates to Geodetic coordinates.
  void ECEF2LLA(const Eigen::Vector3d& ecef, Eigen::Vector3d* lla) const;

  // Converts ECEF coordinate position into local-tangent-plane ENU.
  bool ECEF2ENU(const Eigen::Vector3d& ecef, Eigen::Vector3d* enu) const;

  // Converts ENU(East/North/Up) to ECEF coordinates
  bool ENU2ECEF(const Eigen::Vector3d& enu, Eigen::Vector3d* ecef) const;

  /*
   * LatLon2XY
   *
   * Converts a latitude/longitude pair to x and y coordinates in the
   * Transverse Mercator projection.  Note that Transverse Mercator is not
   * the same as UTM; a scale factor is required to convert between them.
   *
   * Reference: Hoffmann-Wellenhof, B., Lichtenegger, H., and Collins, J.,
   * GPS: Theory and Practice, 3rd ed.  New York: Springer-Verlag Wien, 1994.
   *
   * Inputs:
   *    lat - Latitude of the point, in radians.
   *    lon - Longitude of the point, in radians.
   *    lon_cm - Longitude of the central meridian to be used, in radians.
   *
   * Outputs:
   *    xy - A 2-element array containing the x and y coordinates
   *         of the computed point.
   *
   * Returns:
   *    The function does not return a value.
   *
   */
  void LatLon2XY(double lat, double lon, double lon_cm,
                 Eigen::Vector2d* utm_xy);
  /*
   * XY2LatLon
   *
   * Converts x and y coordinates in the Transverse Mercator projection to
   * a latitude/longitude pair.  Note that Transverse Mercator is not
   * the same as UTM; a scale factor is required to convert between them.
   *
   * Reference: Hoffmann-Wellenhof, B., Lichtenegger, H., and Collins, J.,
   *   GPS: Theory and Practice, 3rd ed.  New York: Springer-Verlag Wien,
   * 1994.
   *
   * Inputs:
   *   x - The easting of the point, in meters.
   *   y - The northing of the point, in meters.
   *   lambda0 - Longitude of the central meridian to be used, in radians.
   *
   * Outputs:
   *   philambda - A 2-element containing the latitude and longitude
   *               in radians.
   *
   * Returns:
   *   The function does not return a value.
   *
   * Remarks:
   *   The local variables Nf, nuf2, tf, and tf2 serve the same purpose as
   *   N, nu2, t, and t2 in MapLatLonToXY, but they are computed with respect
   *   to the footpoint latitude phif.
   *
   *   x1frac, x2frac, x2poly, x3poly, etc. are to enhance readability and
   *   to optimize computations.
   *
   */
  void XY2LatLon(double x, double y, double lambda0, double* lat, double* lon);
  /*
   * Arclength0fMeridian
   *
   * Computes the ellipsoidal distance from the equator to a point at a
   * given latitude.
   *
   * Reference: Hoffmann-Wellenhof, B., Lichtenegger, H., and Collins, J.,
   * GPS: Theory and Practice, 3rd ed.  New York: Springer-Verlag Wien, 1994.
   *
   * Inputs:
   *     lat - Latitude of the point, in radians.
   *
   * Globals:
   *     kSemimajorAxis - Ellipsoid model major axis.
   *     kSemiminorAxis - Ellipsoid model minor axis.
   *
   * Returns:
   *     The ellipsoidal distance of the point from the equator, in meters.
   *
   */
  double Arclength0fMeridian(double lat);
  /*
   * UTMCentralMeridian
   *
   * Determines the central meridian for the given UTM zone.
   *
   * Inputs:
   *     zone - An integer value designating the UTM zone, range [1,60].
   *
   * Returns:
   *   The central meridian for the given UTM zone, in radians, or zero
   *   if the UTM zone parameter is outside the range [1,60].
   *   Range of the central meridian is the radian equivalent of [-177,+177].
   *
   */
  double UTMCentralMeridian(int zone);

  /*
   * footpoint_latitude
   *
   * Computes the footpoint latitude for use in converting transverse
   * Mercator coordinates to ellipsoidal coordinates.
   *
   * Reference: Hoffmann-Wellenhof, B., Lichtenegger, H., and Collins, J.,
   *   GPS: Theory and Practice, 3rd ed.  New York: Springer-Verlag Wien,
   * 1994.
   *
   * Inputs:
   *   y - The UTM northing coordinate, in meters.
   *
   * Returns:
   *   The footpoint latitude, in radians.
   *
   */
  double FootPointLatitude(double y);

  inline double Rad2Deg(double radians) const {
    return (radians / M_PI) * 180.0;
  }

  inline double Deg2Rad(double degrees) const {
    return (degrees / 180.0) * M_PI;
  }

  double TransformLatForGCJ02(const double x, const double y);

  double TransformLonForGCJ02(const double x, const double y);

  bool IsOutOfChina(const double lat, const double lon);

  Eigen::Vector3d origin_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d origin_ecef_m_ = Eigen::Vector3d::Zero();
  Eigen::Matrix3d matrix_ecef_to_enu_ = Eigen::Matrix3d::Identity();
  Eigen::Matrix3d matrix_enu_to_ecef_ = Eigen::Matrix3d::Identity();

  std::once_flag origin_once_;
  std::atomic<bool> origin_ready_{false};
  bool origin_height_is_ellipsoidal_ = true;
  uint64_t origin_timestamp_ = 0;

  // Geodetic system parameters
  // https://en.wikipedia.org/wiki/Geographic_coordinate_conversion
  static constexpr double kSemimajorAxis = 6378137.0;
  static constexpr double kSemiminorAxis = 6356752.31425;
  static constexpr double kFirstEccentricitySquared = 6.69437999014 * 0.001;
  static constexpr double kSecondEccentricitySquared = 6.73949674228 * 0.001;
  static constexpr double kFlattening = 1 / 298.257223563;
  static constexpr double kEarthRadius = 6378.137;

  // Geodetic system parameters for gcj02
  static constexpr double kGcjSemimajorAxis = 6378245.0;
  static constexpr double kGcjFirstEccentricitySquared = 0.00669342162296594323;
};

}  // namespace Localization
}  // namespace SLAM
