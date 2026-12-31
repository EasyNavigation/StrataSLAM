// A ray-traced world for LiDAR tests: a corridor or a round room, with boxes in
// it.
#pragma once

#include <gtsam/geometry/Pose3.h>

#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <limits>
#include <random>
#include <vector>

#include "strataslam/sensors/measurements.hpp"

namespace strataslam::test {

using Eigen::Vector3d;

/// An axis-aligned box.
struct Box {
  Vector3d lo, hi;
};

/// A world of surfaces a spinning LiDAR's rays hit: a corridor along x (walls
/// at y =
/// +-`half_width`, floor and ceiling at z = `floor_z` and `ceiling_z`, end
/// walls at x = `end_back` and `end_front`) with boxes in it, or a round room.
struct RayWorld {
  bool round = false;  ///< a round room of radius `radius` instead of the corridor
  double radius = 4.0;
  double half_width = 1.0, floor_z = -1.0, ceiling_z = 1.5;
  double end_back = -2.0, end_front = std::numeric_limits<double>::infinity();
  std::vector<Box> boxes;
  double range = 15.0;  ///< the sensor's range
  int rings = 32;
  double fov_deg = 30.0;  ///< of the rings, half up and half down
  int azimuths = 900;
  std::mt19937 rng{1};
  std::normal_distribution<double> noise{0.0, 0.01};

  /// Distance along the unit ray `d` from `o` to the first surface (inf: none).
  double cast(const Vector3d &o, const Vector3d &d) const {
    double t = std::numeric_limits<double>::infinity();
    const auto plane = [&](double oc, double dc, double at) {
      if (std::abs(dc) < 1e-12) return;
      const double s = (at - oc) / dc;
      if (s > 1e-6) t = std::min(t, s);
    };
    plane(o.z(), d.z(), floor_z);
    plane(o.z(), d.z(), ceiling_z);
    if (round) {
      // |o + s d|^2 = R^2 in x, y.
      const double a = d.x() * d.x() + d.y() * d.y();
      if (a > 1e-12) {
        const double b = o.x() * d.x() + o.y() * d.y();
        const double c = o.x() * o.x() + o.y() * o.y() - radius * radius;
        const double disc = b * b - a * c;
        if (disc >= 0) t = std::min(t, (-b + std::sqrt(disc)) / a);
      }
    } else {
      plane(o.y(), d.y(), half_width);
      plane(o.y(), d.y(), -half_width);
      plane(o.x(), d.x(), end_back);
      if (std::isfinite(end_front)) plane(o.x(), d.x(), end_front);
    }
    for (const auto &b : boxes) {
      double t0 = 0, t1 = std::numeric_limits<double>::infinity();
      bool hit = true;
      for (int k = 0; k < 3 && hit; ++k) {
        if (std::abs(d(k)) < 1e-12) {
          hit = o(k) >= b.lo(k) && o(k) <= b.hi(k);
          continue;
        }
        double a0 = (b.lo(k) - o(k)) / d(k), a1 = (b.hi(k) - o(k)) / d(k);
        if (a0 > a1) std::swap(a0, a1);
        t0 = std::max(t0, a0);
        t1 = std::min(t1, a1);
        hit = t0 <= t1;
      }
      if (hit && t0 > 1e-6) t = std::min(t, t0);
    }
    return t;
  }

  /// A sweep of `rings` rings by `azimuths` azimuths from the sensor
  /// at `T_world_lidar`.
  LidarScan scan(const gtsam::Pose3 &T_world_lidar, Timestamp stamp) {
    LidarScan s;
    s.stamp = stamp;
    const Vector3d o = T_world_lidar.translation();
    const Eigen::Matrix3d R = T_world_lidar.rotation().matrix();
    for (int ring = 0; ring < rings; ++ring) {
      const double el = fov_deg * (-0.5 + static_cast<double>(ring) / (rings - 1)) * M_PI / 180.0;
      for (int a = 0; a < azimuths; ++a) {
        const double az = 2.0 * M_PI * a / azimuths + 1e-3 * ring;
        const Vector3d d_l(std::cos(el) * std::cos(az), std::cos(el) * std::sin(az), std::sin(el));
        double t = cast(o, R * d_l);
        if (!std::isfinite(t)) continue;
        t += noise(rng);
        if (t > range || t < 0.5) continue;
        s.points.push_back((t * d_l).cast<float>());
      }
    }
    return s;
  }
};

}  // namespace strataslam::test
