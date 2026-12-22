#pragma once

#include <Eigen/Core>

namespace strataslam {

/// A point on the WGS84 ellipsoid: latitude and longitude in degrees, height above the ellipsoid
/// in metres (what a GNSS receiver gives in sensor_msgs/NavSatFix).
struct Geodetic {
  double latitude_deg = 0.0;
  double longitude_deg = 0.0;
  double altitude_m = 0.0;
};

/// Earth-centred, earth-fixed coordinates (m) of a WGS84 point.
Eigen::Vector3d geodetic_to_ecef(const Geodetic& g);
/// The WGS84 point of earth-centred coordinates (m); under 1 mm off within 10 km of the surface.
Geodetic ecef_to_geodetic(const Eigen::Vector3d& ecef);
/// East, north and up (m) of `g` in the plane tangent to the ellipsoid at `ref`.
Eigen::Vector3d geodetic_to_enu(const Geodetic& ref, const Geodetic& g);
/// The WGS84 point at east, north and up `enu` (m) of the plane tangent at `ref`.
Geodetic enu_to_geodetic(const Geodetic& ref, const Eigen::Vector3d& enu);

/// Universal Transverse Mercator coordinates of a point: its zone's number (1-60, the standard 6
/// deg zones, without the Norway and Svalbard exceptions), hemisphere, and easting and northing (m;
/// the southern hemisphere's northing from 10,000 km). `epsg` is the zone's code on WGS84 (32601-
/// 32660 north, 32701-32760 south).
struct Utm {
  int zone = 0;
  bool north = true;
  int epsg = 0;
  double easting = 0.0;
  double northing = 0.0;
};
/// The UTM coordinates of `g` in the zone of its longitude, or in `zone` when given (Krueger's
/// series to the third order: under 1 mm within a zone).
Utm to_utm(const Geodetic& g, int zone = 0);

}  // namespace strataslam
