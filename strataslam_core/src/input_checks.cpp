#include "strataslam/sensors/input_checks.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include "strataslam/common/logging.hpp"

namespace strataslam {

bool valid_imu(const ImuSample& s) {
  return s.accel.allFinite() && s.gyro.allFinite() && s.accel.norm() < kMaxImuAccel &&
         s.gyro.norm() < kMaxImuGyro;
}

bool valid_pose(const gtsam::Pose3& p) {
  if (!p.matrix().allFinite() || p.translation().norm() > kMaxPosition) return false;
  const gtsam::Matrix3 R = p.rotation().matrix();
  return (R.transpose() * R - gtsam::Matrix3::Identity()).cwiseAbs().maxCoeff() < 1e-3;
}

gtsam::Pose3 pose_from(double qw, double qx, double qy, double qz, const Eigen::Vector3d& t) {
  const double n = std::sqrt(qw * qw + qx * qx + qy * qy + qz * qz);
  if (!(std::abs(n - 1.0) <= kQuaternionSlack)) {  // NaN too
    constexpr double nan = std::numeric_limits<double>::quiet_NaN();
    return gtsam::Pose3(gtsam::Rot3(), Eigen::Vector3d::Constant(nan));
  }
  return gtsam::Pose3(gtsam::Rot3::Quaternion(qw / n, qx / n, qy / n, qz / n), t);
}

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

double imu_up_from_base_z_deg(const Eigen::Matrix3d& R_base_imu,
                              const Eigen::Vector3d& mean_accel) {
  const Eigen::Vector3d up = R_base_imu * mean_accel;
  if (!(up.norm() > 0.0)) return 0.0;
  return std::acos(std::clamp(up.normalized().z(), -1.0, 1.0)) * 180.0 / M_PI;
}

size_t drop_nonfinite_points(LidarScan& scan) {
  const bool offsets = scan.time_offsets_s.size() == scan.points.size();
  const bool lit = scan.intensities.size() == scan.points.size();
  size_t kept = 0;
  for (size_t i = 0; i < scan.points.size(); ++i) {
    if (!scan.points[i].allFinite()) continue;
    scan.points[kept] = scan.points[i];
    if (offsets) scan.time_offsets_s[kept] = scan.time_offsets_s[i];
    if (lit) scan.intensities[kept] = scan.intensities[i];
    ++kept;
  }
  const size_t dropped = scan.points.size() - kept;
  scan.points.resize(kept);
  if (offsets) scan.time_offsets_s.resize(kept);
  if (lit) scan.intensities.resize(kept);
  return dropped;
}

SweepTimes sweep_times(const std::vector<double>& raw, bool integer, Timestamp stamp) {
  SweepTimes out;
  out.start = stamp;
  if (raw.empty()) return out;
  if (!std::all_of(raw.begin(), raw.end(), [](double v) { return std::isfinite(v); })) {
    out.problem = "a point's time is not a finite number";
    return out;
  }
  const auto [lo_it, hi_it] = std::minmax_element(raw.begin(), raw.end());
  const double lo = *lo_it, span = *hi_it - *lo_it;
  // The unit: the field type's own when the sweep's length is plausible in it (1 us to 0.5 s: a
  // packet's worth to a sweep at 2 Hz), else the first of nanoseconds, microseconds and seconds
  // that makes it 1 ms to 0.5 s.
  const auto plausible = [&](double unit, double shortest) {
    const double s = span * unit;
    return span == 0.0 || (s >= shortest && s <= 0.5);
  };
  const double preferred = integer ? 1e-9 : 1.0;
  out.unit_s = 0.0;
  if (plausible(preferred, 1e-6)) out.unit_s = preferred;
  for (double unit : {1e-9, 1e-6, 1.0})
    if (out.unit_s == 0.0 && plausible(unit, 1e-3)) out.unit_s = unit;
  if (out.unit_s == 0.0) {
    out.problem = strprintf(
        "the points' times span %g, a sweep of 1 ms to 0.5 s in no unit (s, us, ns)", span);
    out.unit_s = preferred;
    return out;
  }
  // On the stamp's clock or counted from the stamp: the reading that puts the sweep's start nearer
  // the stamp. A threshold on the size of the times took a simulation's clock (1000 s) for offsets.
  const double lo_s = lo * out.unit_s;
  const double from_stamp = lo_s - 1e-9 * static_cast<double>(stamp);
  if (std::abs(from_stamp) < std::abs(lo_s)) {
    out.absolute = true;
    if (std::abs(from_stamp) > 1.0) {
      out.problem = strprintf(
          "the points' times are on a clock %.3f s away from the message's stamp: not used",
          from_stamp);
      return out;
    }
    out.start = static_cast<Timestamp>(std::llround(lo_s * 1e9));
  } else {
    if (std::abs(lo_s) > 0.5) {
      out.problem = strprintf(
          "the first point's time is %.3f s from the message's stamp, more than a sweep: not used",
          lo_s);
      return out;
    }
    out.start = stamp + static_cast<Timestamp>(std::llround(lo_s * 1e9));
  }
  out.offsets_s.reserve(raw.size());
  for (double v : raw) out.offsets_s.push_back(static_cast<float>((v - lo) * out.unit_s));
  return out;
}

}  // namespace strataslam
