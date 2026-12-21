// A vehicle turning for longer than the gravity tracker's time constant through the whole pipeline
// (ADR-0089), as a car up the spiral ramp of a recorded car park: its IMU feels the turn's
// centripetal acceleration sideways for as long as the turn lasts, and up leaned into it. The
// LiDAR's roll and pitch, bounded by that up, took the lean (on the recording the spiral climbed
// 21 m for 14; here, without the turn's acceleration taken out, the flat circle climbed 6.4 m in
// half a minute, 4.4 deg tilted). Scans at 5 Hz and half a minute: at 10 Hz for a minute, under
// coverage, the test ran past 25 min.
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <memory>
#include <random>
#include <string>
#include <vector>

#include "strataslam/common/logging.hpp"
#include "strataslam/config/config.hpp"
#include "strataslam/pipeline/slam_system.hpp"
#include "strataslam/sensors/barometer.hpp"

using namespace strataslam;
using Eigen::Vector3d;

namespace {

constexpr double kHall = 50.0;    // m, a square hall
constexpr double kRadius = 12.5;  // m, of the circle driven round its middle
constexpr double kSpeed = 5.0;    // m/s: 23 deg/s, 2 m/s^2 towards the centre
constexpr double kSensor = 1.5;   // m, the LiDAR above the floor

void face(std::vector<Vector3d>& pts, std::mt19937& rng, const Vector3d& o, const Vector3d& a,
          const Vector3d& b, double density) {
  std::uniform_real_distribution<double> u(0, 1);
  const int n = static_cast<int>(a.norm() * b.norm() * density);
  for (int i = 0; i < n; ++i) pts.push_back(o + u(rng) * a + u(rng) * b);
}

/// The hall: its floor, its walls and pillars on a 10 m grid, a few of them missing so that no two
/// places look alike.
std::vector<Vector3d> hall() {
  std::vector<Vector3d> w;
  std::mt19937 rng(7);
  const double h = kHall / 2;
  face(w, rng, {-h, -h, 0}, {kHall, 0, 0}, {0, kHall, 0}, 0.5);
  face(w, rng, {-h, -h, 0}, {kHall, 0, 0}, {0, 0, 4}, 1.0);
  face(w, rng, {-h, h, 0}, {kHall, 0, 0}, {0, 0, 4}, 1.0);
  face(w, rng, {-h, -h, 0}, {0, kHall, 0}, {0, 0, 4}, 1.0);
  face(w, rng, {h, -h, 0}, {0, kHall, 0}, {0, 0, 4}, 1.0);
  for (int i = -2; i <= 2; ++i)
    for (int j = -2; j <= 2; ++j) {
      if ((i * 7 + j * 3) % 4 == 0) continue;
      const Vector3d o(10.0 * i - 0.3, 10.0 * j - 0.3, 0);
      face(w, rng, o, {0.6, 0, 0}, {0, 0, 4}, 3.0);
      face(w, rng, o, {0, 0.6, 0}, {0, 0, 4}, 3.0);
      face(w, rng, o + Vector3d(0.6, 0, 0), {0, 0.6, 0}, {0, 0, 4}, 3.0);
      face(w, rng, o + Vector3d(0, 0.6, 0), {0.6, 0, 0}, {0, 0, 4}, 3.0);
    }
  return w;
}

struct Messages final : Logger {
  std::vector<std::string> lines;
  void log(LogLevel, const std::string& m) override { lines.push_back(m); }
  bool said(const std::string& text) const {
    return std::any_of(lines.begin(), lines.end(),
                       [&](const std::string& m) { return m.find(text) != std::string::npos; });
  }
};

struct Drive {
  std::shared_ptr<Messages> messages = std::make_shared<Messages>();
  std::unique_ptr<SlamSystem> slam;
  std::vector<Vector3d> world = hall();
  double t = 0;
  double angle = -M_PI / 2;  // round the centre; the car faces along the circle
  double speed = 0;

  Drive() {
    Config cfg;
    cfg.robot.platform = Platform::Ground;
    cfg.sensors.lidar.enabled = true;
    cfg.sensors.lidar.max_range = 30.0;
    cfg.sensors.imu.enabled = true;
    cfg.sensors.imu.floor_changes = false;
    cfg.fusion.odometry_from = OdometryFrom::Lidar;
    cfg.multifloor.floor_height_prior.reset();
    slam = std::make_unique<SlamSystem>(cfg, Extrinsics(), SystemTuning(), messages);
  }
  /// The base on the circle, level (the floor is flat).
  gtsam::Pose3 base() const {
    return gtsam::Pose3(gtsam::Rot3::Yaw(angle + M_PI / 2),
                        gtsam::Point3(kRadius * std::cos(angle), kRadius * std::sin(angle), 0));
  }
  /// 0.2 s at `accel` along the circle: the IMU at 200 Hz (gravity, the change of speed and the
  /// centripetal acceleration, base frame), then a scan.
  void step(double accel) {
    const Timestamp t0 = 1'000'000'000LL + static_cast<Timestamp>(std::llround(t * 1e9));
    for (int k = 1; k <= 40; ++k) {
      speed += accel * 0.005;
      const double w = speed / kRadius;
      angle += w * 0.005;
      ImuSample m;
      m.stamp = t0 + k * 5'000'000LL;
      m.accel = Vector3d(accel, w * speed, kStandardGravity);
      m.gyro = Vector3d(0, 0, w);
      slam->add_imu(m);
    }
    t += 0.2;
    LidarScan s;
    s.stamp = 1'000'000'000LL + static_cast<Timestamp>(std::llround(t * 1e9));
    const gtsam::Pose3 sensor = base() * gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(0, 0, kSensor));
    for (const auto& p : world)
      if ((p - sensor.translation()).norm() < 30.0)
        s.points.push_back(sensor.transformTo(p).cast<float>());
    slam->add_lidar(s);
  }
};

}  // namespace

TEST(TurningCar, ATurnHeldForHalfAMinuteNeitherTiltsNorRaisesTheMap) {
  Drive d;
  for (int i = 0; i < 10; ++i) d.step(0);             // parked
  for (int i = 0; i < 10; ++i) d.step(kSpeed / 2.0);  // off, to speed in 2 s
  for (int i = 0; i < 150; ++i) d.step(0);  // half a minute round the circle: over two laps

  EXPECT_EQ(d.slam->transitions().size(), 0u);  // one floor, flat
  double worst_z = 0, worst_tilt_deg = 0;
  for (const auto& k : d.slam->keyframes()) {
    worst_z = std::max(worst_z, std::abs(k.T_odom_base.z()));
    const Vector3d up = k.T_odom_base.rotation().matrix().col(2);
    worst_tilt_deg =
        std::max(worst_tilt_deg, std::acos(std::clamp(up.z(), -1.0, 1.0)) * 180 / M_PI);
  }
  EXPECT_LT(worst_tilt_deg, 1.0);
  EXPECT_LT(worst_z, 0.3);
}

// A car in town (CARLA's Town05): it speeds up and brakes at 2-3 m/s^2 for a few seconds at a
// time, straight ahead, and stops. Its specific force was then 2-4 % over gravity: (1) taken for
// the accelerometer's scale, learned as 0.961, a perfect IMU's "mounting learned"; (2) up leaned
// by atan(a/g), 10-17 deg, in the keyframes' gravity priors, whose test of rest (the size of the
// force within 0.15 m/s^2 of gravity) a horizontal acceleration barely moves (1.7 m/s^2: 0.147);
// (3) the gravity tracker leaned by up to 6 deg, and the LiDAR, bounded by it, with it. The map
// climbed 400 m in 13 km of a flat town. Here three stops and starts round the hall's circle, a
// perfect IMU.
TEST(TurningCar, StopAndGoNeitherTiltsNorRaisesTheMapNorScalesTheAccelerometer) {
  Drive d;
  for (int i = 0; i < 10; ++i) d.step(0);  // parked
  for (int lap = 0; lap < 3; ++lap) {
    for (int i = 0; i < 10; ++i) d.step(3.0);   // off, to 6 m/s in 2 s
    for (int i = 0; i < 15; ++i) d.step(0);     // 3 s at 6 m/s
    for (int i = 0; i < 10; ++i) d.step(-3.0);  // braking to a stop in 2 s
    for (int i = 0; i < 10; ++i) d.step(0);     // 2 s stopped
  }
  d.slam->finalize();
  EXPECT_FALSE(d.messages->said("gravity scaled")) << "a perfect accelerometer's scale learned";
  double worst_z = 0, worst_tilt_deg = 0;
  const auto judge = [&](const gtsam::Pose3& T) {
    worst_z = std::max(worst_z, std::abs(T.z()));
    const Vector3d up = T.rotation().matrix().col(2);
    worst_tilt_deg =
        std::max(worst_tilt_deg, std::acos(std::clamp(up.z(), -1.0, 1.0)) * 180 / M_PI);
  };
  for (const auto& k : d.slam->keyframes()) judge(k.T_odom_base);  // the odometry
  for (const auto& [stamp, T] : d.slam->floor_path(0)) judge(T);   // the map
  EXPECT_LT(worst_tilt_deg, 1.0);
  EXPECT_LT(worst_z, 0.3);
}

TEST(GravityPrior, OnlyAHandHeldRigsOwnAccelerationDoesNotHoldItBack) {
  // A car speeding up at 1.7 m/s^2 leans the IMU's mean 10 deg: no prior of 0.05 rad then, nor for
  // a multirotor (ADR-0183). A hand-held rig's odometry carries its gait, and holding its priors
  // back on Elevator-VIGS left two runs 0.5 and 0.2 m less level (ADR-0166).
  const Vector3d speeding_up(1.7, 0, 0), cruising(0.2, 0, 0);
  EXPECT_FALSE(gravity_prior_allowed(Platform::Ground, speeding_up, 0.05));
  EXPECT_TRUE(gravity_prior_allowed(Platform::Ground, cruising, 0.05));
  EXPECT_TRUE(gravity_prior_allowed(Platform::Ground, std::nullopt, 0.05));
  EXPECT_TRUE(gravity_prior_allowed(Platform::Handheld, speeding_up, 0.05));
  EXPECT_FALSE(gravity_prior_allowed(Platform::Aerial, speeding_up, 0.05));
  EXPECT_TRUE(gravity_prior_allowed(Platform::Aerial, cruising, 0.05));
}

namespace {

/// A multirotor flying straight up and down the hall's middle, 1.5 m over its floor. It tilts into
/// every change of speed, so that its accelerometer, which feels only the rotors' thrust, reads the
/// force straight along its own z (|g + a|), never gravity's: to a gravity tracker an acceleration
/// looks like level flight, 17 deg off at 3 m/s^2.
struct Flight {
  std::shared_ptr<Messages> messages = std::make_shared<Messages>();
  std::unique_ptr<SlamSystem> slam;
  std::vector<Vector3d> world = hall();
  double t = 0, x = -15.0, speed = 0;
  gtsam::Rot3 R;  // the base's attitude

  Flight() {
    Config cfg;
    cfg.robot.platform = Platform::Aerial;
    cfg.sensors.lidar.enabled = true;
    cfg.sensors.lidar.max_range = 30.0;
    cfg.sensors.imu.enabled = true;
    cfg.sensors.imu.floor_changes = false;
    cfg.fusion.odometry_from = OdometryFrom::Lidar;
    cfg.multifloor.floor_height_prior.reset();
    slam = std::make_unique<SlamSystem>(cfg, Extrinsics(), SystemTuning(), messages);
  }
  /// 0.2 s at `accel` along x, the tilt following it over 0.1 s, then a scan.
  void step(double accel) {
    const Timestamp t0 = 1'000'000'000LL + static_cast<Timestamp>(std::llround(t * 1e9));
    for (int k = 1; k <= 40; ++k) {
      const double a = (k <= 20) ? last_accel + (accel - last_accel) * k / 20.0 : accel;
      speed += a * 0.005;
      x += speed * 0.005;
      const gtsam::Rot3 next = gtsam::Rot3::Pitch(std::atan2(a, kStandardGravity));
      ImuSample m;
      m.stamp = t0 + k * 5'000'000LL;
      m.accel = Vector3d(0, 0, std::hypot(a, kStandardGravity));
      m.gyro = gtsam::Rot3::Logmap(R.between(next)) / 0.005;
      R = next;
      slam->add_imu(m);
    }
    last_accel = accel;
    t += 0.2;
    LidarScan s;
    s.stamp = 1'000'000'000LL + static_cast<Timestamp>(std::llround(t * 1e9));
    const gtsam::Pose3 sensor = gtsam::Pose3(R, gtsam::Point3(x, 0, kSensor));
    for (const auto& p : world)
      if ((p - sensor.translation()).norm() < 30.0)
        s.points.push_back(sensor.transformTo(p).cast<float>());
    slam->add_lidar(s);
  }
  double last_accel = 0;
};

}  // namespace

// A multirotor's accelerations are tilts of the whole body, its accelerometer along its z. On NTU
// VIRAL's flights the IMU made the height worse than the LiDAR alone (eee_01 0.06 -> 0.21 m of z
// RMSE, rtp_01 0.11 -> 0.33 m, ADR-0183): taken in as gravity, they leaned up and the priors.
TEST(Multirotor, SpeedingUpAndBrakingNeitherTiltsNorRaisesTheMap) {
  Flight f;
  for (int i = 0; i < 10; ++i) f.step(0);  // hovering
  for (int run = 0; run < 3; ++run) {
    const double dir = run % 2 == 0 ? 1.0 : -1.0;
    for (int i = 0; i < 10; ++i) f.step(dir * 3.0);   // to 6 m/s in 2 s
    for (int i = 0; i < 5; ++i) f.step(0);            // 1 s at 6 m/s
    for (int i = 0; i < 10; ++i) f.step(-dir * 3.0);  // braking to a hover in 2 s
    for (int i = 0; i < 10; ++i) f.step(0);           // 2 s hovering
  }
  f.slam->finalize();
  double worst_z = 0;
  for (const auto& k : f.slam->keyframes())  // the odometry
    worst_z = std::max(worst_z, std::abs(k.T_odom_base.z()));
  for (const auto& [stamp, T] : f.slam->floor_path(0))  // the map
    worst_z = std::max(worst_z, std::abs(T.z()));
  EXPECT_LT(worst_z, 0.3);
}
