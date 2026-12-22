#include "strataslam/geo/geodesy.hpp"

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>

namespace strataslam {

namespace {

constexpr double kA = 6378137.0;            // WGS84 semi-major axis (m)
constexpr double kF = 1.0 / 298.257223563;  // flattening
constexpr double kE2 = kF * (2.0 - kF);     // first eccentricity squared
constexpr double kDeg = 3.14159265358979323846 / 180.0;

/// Rows: east, north, up at `ref`, in earth-centred axes.
Eigen::Matrix3d enu_from_ecef(const Geodetic& ref) {
  const double sl = std::sin(ref.latitude_deg * kDeg), cl = std::cos(ref.latitude_deg * kDeg);
  const double so = std::sin(ref.longitude_deg * kDeg), co = std::cos(ref.longitude_deg * kDeg);
  Eigen::Matrix3d R;
  R << -so, co, 0.0, -sl * co, -sl * so, cl, cl * co, cl * so, sl;
  return R;
}

}  // namespace

Eigen::Vector3d geodetic_to_ecef(const Geodetic& g) {
  const double sl = std::sin(g.latitude_deg * kDeg), cl = std::cos(g.latitude_deg * kDeg);
  const double so = std::sin(g.longitude_deg * kDeg), co = std::cos(g.longitude_deg * kDeg);
  const double n = kA / std::sqrt(1.0 - kE2 * sl * sl);
  return {(n + g.altitude_m) * cl * co, (n + g.altitude_m) * cl * so,
          (n * (1.0 - kE2) + g.altitude_m) * sl};
}

Geodetic ecef_to_geodetic(const Eigen::Vector3d& e) {
  const double p = std::hypot(e.x(), e.y());
  Geodetic g;
  g.longitude_deg = std::atan2(e.y(), e.x()) / kDeg;
  // Fixed-point on the latitude: converges to well under a millimetre in a few steps near the
  // surface, where a robot is.
  double lat = std::atan2(e.z(), p * (1.0 - kE2));
  double h = 0.0;
  for (int i = 0; i < 6; ++i) {
    const double sl = std::sin(lat);
    const double n = kA / std::sqrt(1.0 - kE2 * sl * sl);
    h = p / std::max(std::cos(lat), 1e-12) - n;
    lat = std::atan2(e.z(), p * (1.0 - kE2 * n / (n + h)));
  }
  g.latitude_deg = lat / kDeg;
  g.altitude_m = h;
  return g;
}

Eigen::Vector3d geodetic_to_enu(const Geodetic& ref, const Geodetic& g) {
  return enu_from_ecef(ref) * (geodetic_to_ecef(g) - geodetic_to_ecef(ref));
}

Geodetic enu_to_geodetic(const Geodetic& ref, const Eigen::Vector3d& enu) {
  return ecef_to_geodetic(geodetic_to_ecef(ref) + enu_from_ecef(ref).transpose() * enu);
}

Utm to_utm(const Geodetic& g, int zone) {
  Utm u;
  const double lon = std::clamp(g.longitude_deg, -180.0, 179.999999999);
  u.zone = zone > 0 ? zone : static_cast<int>(std::floor((lon + 180.0) / 6.0)) + 1;
  u.north = g.latitude_deg >= 0.0;
  u.epsg = (u.north ? 32600 : 32700) + u.zone;
  const double lon0 = (6.0 * u.zone - 183.0) * kDeg;
  const double n = kF / (2.0 - kF);
  const double A = kA / (1.0 + n) * (1.0 + n * n / 4.0 + n * n * n * n / 64.0);
  const double alpha[3] = {n / 2.0 - 2.0 * n * n / 3.0 + 5.0 * n * n * n / 16.0,
                           13.0 * n * n / 48.0 - 3.0 * n * n * n / 5.0, 61.0 * n * n * n / 240.0};
  const double phi = g.latitude_deg * kDeg, dl = lon * kDeg - lon0;
  const double c = 2.0 * std::sqrt(n) / (1.0 + n);
  const double t = std::sinh(std::atanh(std::sin(phi)) - c * std::atanh(c * std::sin(phi)));
  const double xi = std::atan2(t, std::cos(dl));
  const double eta = std::atanh(std::sin(dl) / std::sqrt(1.0 + t * t));
  double E = eta, N = xi;
  for (int j = 1; j <= 3; ++j) {
    E += alpha[j - 1] * std::cos(2.0 * j * xi) * std::sinh(2.0 * j * eta);
    N += alpha[j - 1] * std::sin(2.0 * j * xi) * std::cosh(2.0 * j * eta);
  }
  constexpr double k0 = 0.9996;
  u.easting = 500000.0 + k0 * A * E;
  u.northing = (u.north ? 0.0 : 10000000.0) + k0 * A * N;
  return u;
}

}  // namespace strataslam
