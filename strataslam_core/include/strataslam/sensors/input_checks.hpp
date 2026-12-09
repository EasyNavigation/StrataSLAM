#pragma once

#include <cstddef>

#include "strataslam/sensors/measurements.hpp"

namespace strataslam {

// Bounds of what a sensor can have measured (ADR-0100). Far beyond any real one, so that only a
// broken sample falls outside: a consumer IMU saturates at 16 g and 35 rad/s, a tactical one at
// 50 g and 70 rad/s.
constexpr double kMaxImuAccel = 1000.0;  ///< m/s^2, about 100 g
constexpr double kMaxImuGyro = 100.0;    ///< rad/s

/// Finite and within the bounds above.
bool valid_imu(const ImuSample& s);
/// Translation and rotation finite.
bool valid_pose(const gtsam::Pose3& p);
/// Depth and colour of the size their width and height say (or empty), intrinsics finite, every
/// keypoint finite. An image shorter than its size made the depth lookups read past it (audit
/// 2026-12-08, ROB-17).
bool valid_rgbd(const RgbdFrame& f);
/// Takes the points that are not finite out of `scan` (and their time offsets, when there is one
/// per point); returns how many.
size_t drop_nonfinite_points(LidarScan& scan);

}  // namespace strataslam
