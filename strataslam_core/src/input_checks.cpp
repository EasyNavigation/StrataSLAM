#include "strataslam/sensors/input_checks.hpp"

#include <cmath>

namespace strataslam {

bool valid_imu(const ImuSample& s) {
  return s.accel.allFinite() && s.gyro.allFinite() && s.accel.norm() < kMaxImuAccel &&
         s.gyro.norm() < kMaxImuGyro;
}

bool valid_pose(const gtsam::Pose3& p) { return p.matrix().allFinite(); }

bool valid_rgbd(const RgbdFrame& f) {
  const auto sized = [](int w, int h, size_t n, size_t channels) {
    return w >= 0 && h >= 0 && n == static_cast<size_t>(w) * static_cast<size_t>(h) * channels;
  };
  if (!f.depth.meters.empty() || f.depth.width || f.depth.height)
    if (!sized(f.depth.width, f.depth.height, f.depth.meters.size(), 1)) return false;
  if (!f.rgb.empty() && !sized(f.rgb.width, f.rgb.height, f.rgb.data.size(), 3)) return false;
  if (!std::isfinite(f.K.fx) || !std::isfinite(f.K.fy) || !std::isfinite(f.K.cx) ||
      !std::isfinite(f.K.cy))
    return false;
  for (const RgbKeypoint& k : f.keypoints)
    if (!std::isfinite(k.u) || !std::isfinite(k.v)) return false;
  return true;
}

size_t drop_nonfinite_points(LidarScan& scan) {
  const bool offsets = scan.time_offsets_s.size() == scan.points.size();
  size_t kept = 0;
  for (size_t i = 0; i < scan.points.size(); ++i) {
    if (!scan.points[i].allFinite()) continue;
    scan.points[kept] = scan.points[i];
    if (offsets) scan.time_offsets_s[kept] = scan.time_offsets_s[i];
    ++kept;
  }
  const size_t dropped = scan.points.size() - kept;
  scan.points.resize(kept);
  if (offsets) scan.time_offsets_s.resize(kept);
  return dropped;
}

}  // namespace strataslam
