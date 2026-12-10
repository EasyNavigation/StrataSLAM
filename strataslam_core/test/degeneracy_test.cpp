// Geometric degeneracy of the LiDAR odometry (ADR-0103): directions the scans do not observe.
#include <gtest/gtest.h>

#include <cmath>
#include <cstdio>
#include <optional>
#include <random>
#include <vector>

#include "strataslam/backend/backend.hpp"
#include "strataslam/frontend/lidar_frontend.hpp"

using namespace strataslam;
using Eigen::Vector3d;
using Eigen::Vector3f;

namespace {

/// An axis-aligned box.
struct Box {
  Vector3d lo, hi;
};

/// A world of surfaces a spinning LiDAR's rays hit: a corridor along x (walls at y = +-1, floor at
/// z = -1, ceiling at 1.5, an end wall at x = -2) with boxes in it, or a round room.
struct RayWorld {
  bool round = false;  ///< a round room of radius `radius` instead of the corridor
  double radius = 4.0;
  std::vector<Box> boxes;
  double range = 15.0;  ///< the sensor's range
  std::mt19937 rng{1};
  std::normal_distribution<double> noise{0.0, 0.01};

  /// Distance along the unit ray `d` from `o` to the first surface (inf: none).
  double cast(const Vector3d& o, const Vector3d& d) const {
    double t = std::numeric_limits<double>::infinity();
    const auto plane = [&](double oc, double dc, double at) {
      if (std::abs(dc) < 1e-12) return;
      const double s = (at - oc) / dc;
      if (s > 1e-6) t = std::min(t, s);
    };
    plane(o.z(), d.z(), -1.0);
    plane(o.z(), d.z(), 1.5);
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
      plane(o.y(), d.y(), 1.0);
      plane(o.y(), d.y(), -1.0);
      plane(o.x(), d.x(), -2.0);
    }
    for (const auto& b : boxes) {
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

  /// A sweep of 32 rings (+-15 deg) by 900 azimuths from the sensor at `T_world_lidar`.
  LidarScan scan(const gtsam::Pose3& T_world_lidar, Timestamp stamp) {
    LidarScan s;
    s.stamp = stamp;
    const Vector3d o = T_world_lidar.translation();
    const Eigen::Matrix3d R = T_world_lidar.rotation().matrix();
    for (int ring = 0; ring < 32; ++ring) {
      const double el = (-15.0 + 30.0 * ring / 31.0) * M_PI / 180.0;
      for (int a = 0; a < 900; ++a) {
        const double az = 2.0 * M_PI * a / 900.0 + 1e-3 * ring;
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

/// Drives `fe` through `w`: along the corridor at `speed` m/s (or turning in place at `rate` rad/s)
/// for `seconds`, 10 scans a second, with the robot's odometry (perfect) when `wheels`, and the
/// gyroscope's turn when `gyro`. Returns per scan: the truth and the result.
struct Drive {
  double speed = 0, rate = 0, seconds = 30;
  bool wheels = false, gyro = false;
};
std::vector<std::pair<gtsam::Pose3, FrontendResult>> drive(RayWorld& w, const Drive& d) {
  LidarFrontendConfig cfg;
  cfg.max_range = w.range;
  cfg.deskew = false;
  LidarFrontend fe(cfg);
  std::vector<std::pair<gtsam::Pose3, FrontendResult>> out;
  const int n = static_cast<int>(d.seconds * 10);
  for (int k = 0; k <= n; ++k) {
    const double t = 0.1 * k;
    const gtsam::Pose3 T(gtsam::Rot3::Yaw(d.rate * t), gtsam::Point3(d.speed * t, 0, 0));
    LidarScan s = w.scan(T, 1'000'000'000LL + k * 100'000'000LL);
    SensorFrame f;
    f.stamp = s.stamp;
    f.lidar = &s;
    OdomMeasurement odom;
    odom.stamp = s.stamp;
    odom.pose = T;
    if (d.wheels) f.odom = &odom;
    std::optional<gtsam::Rot3> turn;
    if (d.gyro && k > 0) turn = gtsam::Rot3::Yaw(d.rate * 0.1);
    f.gyro_delta = turn;
    out.emplace_back(T, fe.process(f));
  }
  return out;
}

}  // namespace

// A featureless corridor longer than the LiDAR's range (audit MAT-01): once its end wall is out of
// range, nothing in the scans observes the motion along it, and the registration froze at 12.8 m
// while the robot drove on to 30 m, with a "valid" pose; with the robot's odometry as its prior
// too, below 1.25 m/s (its veto was 0.1 m + 20 % of the step). Along the unobserved axis the wheels
// now carry it: within 2 % of the distance, below that speed and above it.
TEST(LidarDegeneracy, AlongAFeaturelessCorridorTheWheelsCarryTheUnobservedAxis) {
  for (const double speed : {1.0, 1.5}) {  // below the old veto's 1.25 m/s and above it
    RayWorld w;
    Drive d;
    d.speed = speed;
    d.seconds = 20.0 / speed;  // 20 m: 7 past the end wall's range
    d.wheels = true;
    const auto run = drive(w, d);
    double worst = 0;
    for (const auto& [truth, r] : run) {
      ASSERT_TRUE(r.valid);
      worst = std::max(worst, (r.T_odom_base.translation() - truth.translation()).norm());
    }
    EXPECT_LT(worst, 0.02 * speed * d.seconds) << speed << " m/s";
    EXPECT_LT(run.back().second.quality.translation_facing, 20);  // it was unobserved
  }
}

// Without the wheels nothing carries the corridor's axis but the constant velocity: a second of it,
// then the loss is declared (no pose) instead of a frozen pose given as valid. It stays declared:
// the restart waits for a scan that observes every direction.
TEST(LidarDegeneracy, AlongAFeaturelessCorridorWithoutWheelsTheLossIsDeclared) {
  RayWorld w;
  Drive d;
  d.speed = 1.0;
  d.seconds = 20;
  const auto run = drive(w, d);
  bool lost = false;
  for (const auto& [truth, r] : run) {
    if (r.valid) {
      EXPECT_FALSE(lost) << "a pose after the loss, at " << truth.x() << " m";
      EXPECT_LT((r.T_odom_base.translation() - truth.translation()).norm(), 1.0) << truth.x();
    } else {
      lost = true;
      EXPECT_EQ(r.quality.state, TrackingState::Lost);
    }
  }
  EXPECT_TRUE(lost);
}

// Pillars along the corridor every 6 m: the scans observe its axis, and the registration, not the
// prediction, gives the motion (the robot is not even told how fast it goes).
TEST(LidarDegeneracy, PillarsInViewKeepTheCorridorObserved) {
  RayWorld w;
  for (double px = 0; px < 40; px += 6) w.boxes.push_back({{px, 0.6, -1}, {px + 0.4, 1.0, 1.5}});
  Drive d;
  d.speed = 1.0;
  d.seconds = 20;
  const auto run = drive(w, d);
  double worst = 0;
  for (const auto& [truth, r] : run) {
    ASSERT_TRUE(r.valid);
    EXPECT_GE(r.quality.translation_facing, 20);
    worst = std::max(worst, (r.T_odom_base.translation() - truth.translation()).norm());
  }
  EXPECT_LT(worst, 0.3);
}

// A round room (audit MAT-06): turning in place, the turn moves every point along its surface and
// no scan observes it; the registration held the heading while the robot turned 860 deg. With the
// gyroscope the turn is its; without, the loss is declared.
TEST(LidarDegeneracy, InARoundRoomTheTurnIsTheGyroscopesOrTheLossIsDeclared) {
  {
    RayWorld w;
    w.round = true;
    Drive d;
    d.rate = 0.5;
    d.seconds = 10;
    d.gyro = true;
    const auto run = drive(w, d);
    for (const auto& [truth, r] : run) {
      ASSERT_TRUE(r.valid);
      const double err =
          gtsam::Rot3::Logmap(truth.rotation().between(r.T_odom_base.rotation())).norm();
      EXPECT_LT(err * 180.0 / M_PI, 2.0);
    }
    EXPECT_LT(run.back().second.quality.rotation_facing, 20);
  }
  {
    RayWorld w;
    w.round = true;
    Drive d;
    d.rate = 0.5;
    d.seconds = 5;
    const auto run = drive(w, d);
    EXPECT_FALSE(run.back().second.valid);
    EXPECT_EQ(run.back().second.quality.state, TrackingState::Lost);
  }
}

namespace {
/// The information matrix of the odometry edge into keyframe 1, from its record.
Eigen::Matrix<double, 6, 6> odometry_information(const Backend& be) {
  Eigen::Matrix<double, 6, 6> I = Eigen::Matrix<double, 6, 6>::Zero();
  for (const auto& e : be.floor(0).edge_records()) {
    if (e.type != "odometry") continue;
    int k = 0;
    for (int i = 0; i < 6; ++i)
      for (int j = i; j < 6; ++j) I(i, j) = I(j, i) = e.information[k++];
  }
  return I;
}

KeyframeInput keyframe(KeyframeId id, double x) {
  KeyframeInput k;
  k.id = id;
  k.stamp = static_cast<Timestamp>(id + 1) * 100'000'000;
  k.floor = 0;
  k.T_odom_base = gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(x, 0, 0));
  return k;
}
}  // namespace

// A step along a corridor whose axis the scans did not observe (audit MAT-02): its sigma along the
// axis is degraded_scale times the nominal, and across it (and in rotation) the nominal: the
// isotropic x10 of a Degraded keyframe loosened the five directions the corridor measures as much.
// Half the scans of the step missing it: half the inflated variance.
TEST(LidarDegeneracy, AStepAlongAnUnobservedCorridorIsUncertainAlongItOnly) {
  const BackendConfig cfg;
  for (const double part : {1.0, 0.5}) {
    Backend be(cfg);
    ASSERT_TRUE(be.add_keyframe(keyframe(0, 0.0), std::nullopt, {}, std::nullopt).ok());
    KeyframeInput k1 = keyframe(1, 1.0);
    k1.tracking = TrackingState::Degraded;
    Eigen::Matrix<double, 6, 6> W = Eigen::Matrix<double, 6, 6>::Zero();
    W(3, 3) = part;  // the translation along x
    k1.unobserved = W;
    ASSERT_TRUE(
        be.add_keyframe(k1, 0, gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(1, 0, 0)), std::nullopt)
            .ok());
    const auto I = odometry_information(be);
    const double nominal = 1.0 / (cfg.odom_sigma_trans * cfg.odom_sigma_trans);
    const double s2 = cfg.degraded_scale * cfg.degraded_scale;
    EXPECT_NEAR(I(3, 3), nominal / (1.0 + (s2 - 1.0) * part), 1e-6 * nominal) << part;
    EXPECT_NEAR(I(4, 4), nominal, 1e-6 * nominal);
    EXPECT_NEAR(I(5, 5), nominal, 1e-6 * nominal);
    EXPECT_NEAR(I(0, 0), 1.0 / (cfg.odom_sigma_rot * cfg.odom_sigma_rot),
                1e-6 / (cfg.odom_sigma_rot * cfg.odom_sigma_rot));
  }
  // Without what the scans observed (a camera's keyframe), or when they faced every direction (a
  // Hessian weak by its regularization only), a Degraded step is inflated all round, as before.
  for (const bool all_faced : {false, true}) {
    Backend be(cfg);
    ASSERT_TRUE(be.add_keyframe(keyframe(0, 0.0), std::nullopt, {}, std::nullopt).ok());
    KeyframeInput k1 = keyframe(1, 1.0);
    k1.tracking = TrackingState::Degraded;
    if (all_faced) k1.unobserved = Eigen::Matrix<double, 6, 6>::Zero();
    ASSERT_TRUE(
        be.add_keyframe(k1, 0, gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(1, 0, 0)), std::nullopt)
            .ok());
    const auto I = odometry_information(be);
    const double nominal = 1.0 / (cfg.odom_sigma_trans * cfg.odom_sigma_trans);
    EXPECT_NEAR(I(4, 4), I(3, 3), 1e-9 * I(3, 3)) << all_faced;
    EXPECT_NEAR(I(3, 3), nominal / (cfg.degraded_scale * cfg.degraded_scale), 1e-6 * nominal)
        << all_faced;
  }
}
