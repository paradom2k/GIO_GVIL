#pragma once

#include "common/types.h"

namespace jo {

/// WGS84 ellipsoid constants.
struct Wgs84 {
  static constexpr double kSemiMajorAxis = 6378137.0;
  static constexpr double kFlattening = 1.0 / 298.257223563;
  static constexpr double kEccentricitySquared =
      kFlattening * (2.0 - kFlattening);
  static constexpr double kEarthRotationRate = 7.2921151467e-5;  ///< rad/s
  static constexpr double kGravityConstant = 3.986004418e14;     ///< m^3/s^2
  static constexpr double kSpeedOfLight = 299792458.0;           ///< m/s
};

/// ECEF position from geodetic coordinates.
Vec3 geodeticToEcef(const Geodetic& geodetic);

/// Geodetic coordinates from ECEF position (Bowring's method with refinement).
Geodetic ecefToGeodetic(const Vec3& ecef);

/// Rotation matrix taking a vector from ENU to ECEF at the given location.
Mat3 enuToEcefRotation(const Geodetic& geodetic);

/// Rotation matrix taking a vector from ECEF to ENU at the given location.
Mat3 ecefToEnuRotation(const Geodetic& geodetic);

/// Rotation matrix from ECEF to the local NED frame.
Mat3 ecefToNedRotation(const Geodetic& geodetic);

/// Rotation matrix from the local NED frame to ECEF.
Mat3 nedToEcefRotation(const Geodetic& geodetic);

/// Radius of curvature in the prime vertical (east-west).
double primeVerticalRadius(double lat);

/// Radius of curvature in the meridian (north-south).
double meridianRadius(double lat);

/// Normal gravity magnitude at the given latitude and height (m/s^2).
double normalGravity(double lat, double height);

/// Rotation matrix from roll-pitch-yaw (ZYX) to a body-to-navigation rotation.
/// Yaw is defined from north, positive towards east.
Mat3 rpyToRotation(const Vec3& rpy);

/// Roll-pitch-yaw (ZYX) from a body-to-navigation rotation.
Vec3 rotationToRpy(const Mat3& rotation);

/// Convert an ECEF position into ENU offsets relative to a local origin.
Vec3 ecefToEnu(const Vec3& ecef, const Geodetic& origin);

/// Inverse of ecefToEnu.
Vec3 enuToEcef(const Vec3& enu, const Geodetic& origin);

/// Rotate an ECEF vector into ENU at the given location.
Vec3 ecefVectorToEnu(const Vec3& ecef_vector, const Geodetic& origin);

/// Rotate an ECEF vector into the north-east-down frame.
Vec3 ecefVectorToNed(const Vec3& ecef_vector, const Geodetic& origin);

/// Rotate a north-east-down vector into ECEF.
Vec3 nedVectorToEcef(const Vec3& ned, const Geodetic& origin);

/// Rotation matrix mapping body to NED from roll, pitch and yaw in radians.
Mat3 bodyToNedFromRpy(const Vec3& rpy_rad);

/// Rotation matrix mapping body to ECEF from roll, pitch and yaw in radians.
Mat3 bodyToEcefFromRpy(const Vec3& rpy_rad, const Geodetic& geodetic);

}  // namespace jo
