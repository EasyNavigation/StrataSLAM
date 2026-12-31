#pragma once

#include <cstddef>
#include <string>
#include <vector>

#include "strataslam/sensors/measurements.hpp"

namespace strataslam {

// Bounds of what a sensor can have measured (ADR-0100). Far beyond any real one, so that only a
// broken sample falls outside: a consumer IMU saturates at 16 g and 35 rad/s, a tactical one at
// 50 g and 70 rad/s.
constexpr double kMaxImuAccel = 1000.0;  ///< m/s^2, about 100 g
constexpr double kMaxImuGyro = 100.0;    ///< rad/s

/// Finite and within the bounds above.
bool valid_imu(const ImuSample& s);
constexpr double kMaxPosition = 1e8;      ///< m, beyond any projected coordinate on the Earth
constexpr double kQuaternionSlack = 0.1;  ///< a unit quaternion's norm may be off 1 by this

/// Finite, a rotation, and no farther from its origin than any place on the Earth.
bool valid_pose(const gtsam::Pose3& p);
/// The pose of a message's quaternion and translation. The quaternion is normalized (one of norm
/// 0.99 made a matrix that turned less than it said, re-audit MAT-07); one that is no rotation,
/// all zeros or of another norm, gives a pose that valid_pose refuses.
gtsam::Pose3 pose_from(double qw, double qx, double qy, double qz, const Eigen::Vector3d& t);
/// Depth and colour of the size their width and height say (or empty), intrinsics finite, every
/// keypoint finite. An image shorter than its size made the depth lookups read past it (audit
/// 2026-12-08, ROB-17).
bool valid_rgbd(const RgbdFrame& f);
/// The angle, in degrees, between the base's z and up by an IMU at rest: `R_base_imu` its mounting
/// by the TF, `mean_accel` its accelerometer's mean in its own frame. Over 90: the TF's base points
/// its z down (or the IMU gives gravity with the opposite sign). Without the IMU the map's up is
/// the TF's, and such a base drew it upside down in silence (NTU VIRAL with a z-down base_link).
double imu_up_from_base_z_deg(const Eigen::Matrix3d& R_base_imu, const Eigen::Vector3d& mean_accel);
/// Takes the points that are not finite out of `scan` (and their time offsets, when there is one
/// per point); returns how many.
size_t drop_nonfinite_points(LidarScan& scan);

/// A sweep's per-point times read from a driver's cloud, whatever its convention (audit FUS-10):
/// seconds, microseconds or nanoseconds, from the message's stamp (either way: a sweep stamped at
/// its end has times before it) or on an absolute clock.
struct SweepTimes {
  Timestamp start = 0;           ///< when the sweep's first point was measured
  std::vector<float> offsets_s;  ///< each point's time from `start`; empty: the times are not used
  double unit_s = 1.0;           ///< what one unit of the raw times is, in seconds
  bool absolute = false;         ///< the raw times are a clock's, not offsets from the stamp
  std::string problem;           ///< why the times are not used (empty: they are)
};
/// `raw`: the cloud's time field, one value per point; `integer`: the field is an integer type
/// (nanoseconds unless its span says otherwise); `stamp`: the message's. The unit is the field
/// type's (seconds for a float) when the sweep lasts 1 us to 0.5 s in it, else the one that makes
/// it last 1 ms to 0.5 s (a spinning LiDAR at 2 Hz or more); times beyond
/// 10^6 s are a clock's, the sweep starting at the earliest, and are used only within 1 s of the
/// stamp; times from the stamp more than 0.5 s off it are not used.
SweepTimes sweep_times(const std::vector<double>& raw, bool integer, Timestamp stamp);

}  // namespace strataslam
