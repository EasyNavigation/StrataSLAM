// A ground robot rides an elevator up and back down through the whole pipeline (ADR-0086), as a
// Summit XL did on a recorded campaign: it drives into the cabin, stands while the IMU and the
// barometer measure the ride, backs out on the other floor, drives there and comes back. At the
// arrival the LiDAR's registration in the cabin rose by a few decimetres (on the recording, 0.25 m
// as the doors opened): the floor reached must not inherit it.
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <functional>
#include <iostream>
#include <map>
#include <memory>
#include <optional>
#include <random>
#include <string>
#include <utility>
#include <vector>

#include "strataslam/common/logging.hpp"
#include "strataslam/config/config.hpp"
#include "strataslam/floors/transition_frame.hpp"
#include "strataslam/fusion/fusion.hpp"
#include "strataslam/io/map_io.hpp"
#include "strataslam/pipeline/slam_system.hpp"
#include "strataslam/sensors/barometer.hpp"

using namespace strataslam;
using Eigen::Vector3d;

namespace {

constexpr double kStorey = 3.9;      // m between the two floors
constexpr double kDensity = 4;       // points per m^2 of the halls
constexpr double kCabinDensity = 8;  // and of the cabin, which is all a scan sees in it
constexpr double kSensor = 0.5;      // m, the LiDAR above the floor
constexpr double kCabinX = -0.8;     // the cabin's centre; its door is at x = 0
constexpr double kCabinJump = 0.25;  // m, the registration's rise in the cabin at the arrival

void face(std::vector<Vector3d>& pts, std::mt19937& rng, const Vector3d& o, const Vector3d& a,
          const Vector3d& b, double density = kDensity) {
  std::uniform_real_distribution<double> u(0, 1);
  const int n = static_cast<int>(a.norm() * b.norm() * density);
  for (int i = 0; i < n; ++i) pts.push_back(o + u(rng) * a + u(rng) * b);
}

/// A hall in front of the elevator (its door in the wall x = 0), at height z: 10 x 8 m with
/// pillars. `upper`: the floor above, the same hall with its pillars elsewhere (alike, not the same
/// place).
void hall(std::vector<Vector3d>& w, std::mt19937& rng, double z, bool upper) {
  face(w, rng, {0, -4, z}, {10, 0, 0}, {0, 8, 0});  // floor
  face(w, rng, {10, -4, z}, {0, 8, 0}, {0, 0, 3});  // far wall
  face(w, rng, {0, -4, z}, {10, 0, 0}, {0, 0, 3});  // side walls
  face(w, rng, {0, 4, z}, {10, 0, 0}, {0, 0, 3});
  face(w, rng, {0, -4, z}, {0, 3.3, 0}, {0, 0, 3});  // the wall with the door, 1.4 m wide
  face(w, rng, {0, 0.7, z}, {0, 3.3, 0}, {0, 0, 3});
  const std::vector<std::pair<double, double>> pillars =
      upper ? std::vector<std::pair<double, double>>{{3.0, 2.2}, {6.5, -2.0}, {8.0, 1.0}}
            : std::vector<std::pair<double, double>>{{2.5, -2.5}, {5.0, 2.0}, {7.5, -1.0}};
  for (const auto& [x, y] : pillars) {
    face(w, rng, {x, y, z}, {0.5, 0, 0}, {0, 0, 3});
    face(w, rng, {x, y, z}, {0, 0.5, 0}, {0, 0, 3});
  }
}

/// The cabin, 1.6 x 1.4 x 2.4 m, its floor at z; `closed`: its doors too.
std::vector<Vector3d> cabin(double z, bool closed) {
  std::vector<Vector3d> c;
  std::mt19937 rng(5);
  face(c, rng, {-1.6, -0.7, z}, {1.6, 0, 0}, {0, 1.4, 0}, kCabinDensity);
  face(c, rng, {-1.6, -0.7, z + 2.4}, {1.6, 0, 0}, {0, 1.4, 0}, kCabinDensity);
  face(c, rng, {-1.6, -0.7, z}, {0, 1.4, 0}, {0, 0, 2.4}, kCabinDensity);
  face(c, rng, {-1.6, -0.7, z}, {1.6, 0, 0}, {0, 0, 2.4}, kCabinDensity);
  face(c, rng, {-1.6, 0.7, z}, {1.6, 0, 0}, {0, 0, 2.4}, kCabinDensity);
  face(c, rng, {-0.3, -0.4, z}, {0, 0.8, 0}, {0, 0, 1.0},
       kCabinDensity);  // a handrail, not symmetric
  if (closed) face(c, rng, {0, -0.7, z}, {0, 1.4, 0}, {0, 0, 2.4}, kCabinDensity);
  return c;
}

struct Messages final : Logger {
  std::vector<std::string> lines;
  void log(LogLevel, const std::string& m) override { lines.push_back(m); }
  bool said(const std::string& text) const {
    return std::any_of(lines.begin(), lines.end(),
                       [&](const std::string& m) { return m.find(text) != std::string::npos; });
  }
};

struct Ride {
  std::unique_ptr<SlamSystem> slam;
  std::vector<Vector3d> halls;
  double t = 0, x = 4.0, yaw = 0, last_yaw = 0;
  double floor_z = 0;  ///< the floor the robot stands on (the cabin's, during a ride)
  double jump = 0;     ///< the registration's error, as a sensor raised by it (it stays)
  bool in_cabin = false, doors_closed = false;
  double vz = 0, az = 0;  ///< the cabin's vertical speed and acceleration
  double drift = 0;       ///< the registration's height drift at every scan (m), as `jump`
  std::map<Timestamp, gtsam::Pose3> truth;  ///< the base at every scan

  bool baro = true;
  bool scans_lost = false;  ///< the IMU and the barometer come, the scans not (a node short of CPU)
  bool blind = false;       ///< the scans come and see nothing the odometry can track
  /// The IMU sends nothing between these times of a ride (s from the cabin's start).
  std::optional<std::pair<double, double>> imu_gap;
  bool imu_silent = false;
  double y = 0;            ///< m, the robot's (and the cabin's) place along the hall's wall
  double slid = 0;         ///< m along the wall in the next ride, that nothing sees
  double arrived_s = 3;    ///< s the doors stay closed once the cabin has stopped
  double imu_scale = 1.0;  ///< the accelerometer's scale error on the cabin's acceleration
  double twist = 0;        ///< rad, the scans' heading error (as a sensor turned by it)
  double gyro_scale = 1.0, gyro_bias = 0;  ///< the gyroscope's about the vertical (bias in rad/s)
  bool wheels = false;                     ///< the robot's own odometry comes too
  gtsam::Rot3 R_base_imu;                  ///< the IMU's mounting, given to the pipeline too
  /// > 0: the IMU's samples of this many scans come before the scans (a live node whose threads
  /// take turns, or that keeps the frames for the wheels).
  size_t imu_ahead = 0;
  int imu_per_scan = 20;       ///< the IMU's samples between two scans (20: 100 Hz)
  double pitch = 0;            ///< rad, the rig's
  double last_pitch = 0;       ///< at the scan before
  bool only_uprights = false;  ///< the scans see no floor: nothing holds their height
  std::vector<LidarScan> waiting;
  std::function<void()> after_scan;  ///< called after every scan (a save during the run, say)

  /// `threads`: the pipeline's (0: automatic); 1 makes two runs of the same ride bit-identical.
  explicit Ride(bool with_baro = true, double storey = kStorey, int threads = 0,
                const gtsam::Rot3& imu_mounting = {}, std::shared_ptr<Logger> log = nullptr,
                bool with_wheels = false, Platform platform = Platform::Ground)
      : baro(with_baro), wheels(with_wheels), R_base_imu(imu_mounting) {
    std::mt19937 rng(3);
    hall(halls, rng, 0.0, false);
    hall(halls, rng, storey, true);
    Config cfg;
    cfg.robot.platform = platform;
    cfg.sensors.lidar.enabled = true;
    cfg.sensors.imu.enabled = true;
    cfg.sensors.imu.floor_changes = true;
    cfg.sensors.barometer.enabled = baro;
    cfg.sensors.external_odometry.enabled = wheels;
    if (wheels) cfg.sensors.external_odometry.prior = OdometryPrior::True;
    cfg.fusion.odometry_from = OdometryFrom::Lidar;
    cfg.multifloor.floor_height_prior.reset();
    cfg.runtime.threads = threads;
    Extrinsics ext;
    ext.T_base_imu = gtsam::Pose3(R_base_imu, gtsam::Point3(0, 0, 0));
    slam = std::make_unique<SlamSystem>(cfg, ext, SystemTuning(),
                                        log ? log : std::make_shared<NullLogger>());
  }
  /// A scan (5 Hz) with the IMU (100 Hz) and the barometer since the last one.
  void scan() {
    const Timestamp stamp = 1'000'000'000LL + static_cast<Timestamp>(std::llround(t * 1e9));
    for (int k = imu_per_scan - 1; k >= 0; --k) {
      ImuSample m;
      m.stamp = stamp - k * (200'000'000LL / imu_per_scan);
      const double tilt = pitch - (pitch - last_pitch) * k / imu_per_scan;
      m.accel = R_base_imu.unrotate(
          gtsam::Rot3::Pitch(tilt).unrotate(Vector3d(0, 0, kStandardGravity + imu_scale * az)));
      m.gyro = R_base_imu.unrotate(
          Vector3d(0, (pitch - last_pitch) / 0.2,
                   gyro_scale * std::remainder(yaw - last_yaw, 2 * M_PI) / 0.2 + gyro_bias));
      if (!imu_silent) slam->add_imu(m);
    }
    last_yaw = yaw;
    last_pitch = pitch;
    jump += drift;
    const double h = floor_z;  // the barometer's height
    if (baro)
      slam->add_baro(
          {stamp, 101325.0 * std::exp(-h * kStandardGravity / (kDryAirGasConstant * 288.15))});
    const gtsam::Pose3 base(gtsam::Rot3::Yaw(yaw) * gtsam::Rot3::Pitch(pitch),
                            gtsam::Point3(x, y, floor_z + kSensor));
    truth[stamp] = base;
    if (wheels) slam->add_odom({stamp, gtsam::Pose3(base.rotation(), gtsam::Point3(x, y, 0))});
    const gtsam::Pose3 sensor(base.rotation() * gtsam::Rot3::Yaw(twist),
                              base.translation() + Vector3d(0, 0, jump));
    LidarScan s;
    s.stamp = stamp;
    const auto see = [&](const Vector3d& p) {
      if ((p - sensor.translation()).norm() < 12.0)
        s.points.push_back(sensor.transformTo(p).cast<float>());
    };
    for (const auto& p : cabin(floor_z, doors_closed)) see(p + Vector3d(0, y, 0));
    if (!doors_closed)
      for (const auto& p : halls)
        if (std::abs(p.z() - floor_z) < 3.2 &&  // a hall's slab hides the other one
            !(only_uprights && (p.z() <= 0.0 || p.z() > 3.0)))
          see(p);
    if (blind) s.points.resize(std::min<size_t>(s.points.size(), 3));
    if (imu_ahead == 0) {
      if (!scans_lost) slam->add_lidar(s);
    } else {
      waiting.push_back(s);
      if (waiting.size() >= imu_ahead) {
        for (const auto& w : waiting) slam->add_lidar(w);
        waiting.clear();
      }
    }
    t += 0.2;
    if (after_scan) after_scan();
  }
  void stand(double seconds) {
    for (double e = 0; e < seconds - 1e-9; e += 0.2) scan();
  }
  /// To `to` along x at `speed` m/s, facing `yaw` (backwards when it faces away).
  void drive_to(double to, double speed = 0.4) {
    const double step = (to < x ? -0.2 : 0.2) * speed;
    while (std::abs(to - x) > 1e-9) {
      x = std::abs(to - x) < std::abs(step) ? to : x + step;
      scan();
    }
  }
  /// Half a turn on the spot, at 0.5 rad/s.
  void turn_round() {
    const double to = yaw + M_PI;
    while (yaw < to - 1e-9) {
      yaw = std::min(to, yaw + 0.1);
      scan();
    }
    yaw = std::remainder(yaw, 2 * M_PI);
    last_yaw = std::remainder(last_yaw, 2 * M_PI);
  }
  /// Doors closed, a ride of `dz` (1 m/s^2 up to 1 m/s), the doors open. `rise`: the
  /// registration rises by kCabinJump in the cabin once it stopped.
  void ride(double dz, bool rise) {
    doors_closed = true;
    stand(2);
    y += std::exchange(slid, 0.0);
    stand(1);
    const double sign = dz > 0 ? 1 : -1, ramp = 1.0, cruise = std::abs(dz) - 1.0;
    const double z0 = floor_z;
    double s = 0;
    for (double e = 0; e < 2 * ramp + cruise - 1e-9; e += 0.2) {
      az = sign * (e < ramp ? 1.0 : e < ramp + cruise ? 0.0 : -1.0);
      vz += az * 0.2;
      s += vz * 0.2;
      floor_z = z0 + s;
      imu_silent = imu_gap && e >= imu_gap->first - 1e-9 && e < imu_gap->second - 1e-9;
      scan();
    }
    imu_silent = false;
    az = vz = 0;
    floor_z = z0 + dz;
    for (int k = 0; rise && k < 5; ++k) {
      jump += kCabinJump / 5;
      scan();
    }
    stand(arrived_s);
    doors_closed = false;
  }
  /// The IMU alone feels a ride that is not one (up at 1 m/s^2 to 1 m/s and straight back down,
  /// `dz` each way) while the body stands in the hall and the LiDAR sees it still.
  void false_ride(double dz) {
    const double cruise = dz - 1.0;
    for (double sign : {1.0, -1.0})
      for (double e = 0; e < 2.0 + cruise - 1e-9; e += 0.2) {
        az = sign * (e < 1.0 ? 1.0 : e < 1.0 + cruise ? 0.0 : -1.0);
        scan();
      }
    az = 0;
    stand(3);
  }
  /// Out of the hall into the cabin, facing it, the ride, and back out into the hall.
  void elevator(double dz, bool rise = false) {
    if (std::abs(yaw - M_PI) > 1e-6) turn_round();
    drive_to(kCabinX);
    ride(dz, rise);
    stand(2);
    drive_to(1.5, 0.2);  // backwards and slowly: it went in facing the cabin
    stand(3);
  }
  /// A lap of the hall: to its far end and back to the door.
  void lap() {
    if (std::abs(yaw) > 1e-6) turn_round();
    drive_to(5.0, 0.8);
    turn_round();
    drive_to(1.5, 0.8);
  }
};

}  // namespace

TEST(ElevatorRide, AGroundRobotsRideIsMeasuredInOneFrameAndItsFloorIsNotRaisedByTheDoors) {
  Ride r;
  r.stand(2);
  r.elevator(kStorey, /*rise=*/true);
  r.lap();
  r.elevator(-kStorey);
  r.lap();
  r.stand(2);

  const auto& tr = r.slam->transitions();
  ASSERT_EQ(tr.size(), 2u);
  const auto& kfs = r.slam->keyframes();
  const auto info = [&](KeyframeId id) {
    for (const auto& k : kfs)
      if (k.id == id) return k;
    ADD_FAILURE() << "no keyframe " << id;
    return KeyframeInfo{};
  };
  for (size_t i = 0; i < tr.size(); ++i) {
    SCOPED_TRACE("ride " + std::to_string(i));
    EXPECT_EQ(tr[i].type, TransitionType::Elevator);
    ASSERT_TRUE(tr[i].delta_z.has_value());
    EXPECT_NEAR(*tr[i].delta_z, i == 0 ? kStorey : -kStorey, 0.1);
    EXPECT_NE(tr[i].height_source, HeightSource::Unknown);
    // The relative pose is the body's own motion from the keyframe before the ride to the first
    // one after it, in one frame.
    ASSERT_TRUE(tr[i].relative.has_value());
    const gtsam::Pose3 a = r.truth.at(info(tr[i].kf_before).stamp);
    const gtsam::Pose3 b = r.truth.at(info(tr[i].kf_after).stamp);
    const gtsam::Pose3 rel = a.between(b);
    EXPECT_NEAR(std::remainder((*tr[i].relative)[0] - rel.rotation().yaw(), 2 * M_PI), 0.0, 0.05);
    // The LiDAR's own error backing out through the door: 0.16 m short.
    EXPECT_NEAR((*tr[i].relative)[1], rel.x(), 0.25);
    EXPECT_NEAR((*tr[i].relative)[2], rel.y(), 0.05);
  }
  // The floor reached starts as high above the one left as the ride measured, not the cabin's rise
  // higher: the odometry's z of the first keyframe up against the last one down.
  const double z_down = info(tr[0].kf_before).T_odom_base.z();
  const double z_up = info(tr[0].kf_after).T_odom_base.z();
  EXPECT_NEAR(z_up - z_down, *tr[0].delta_z, 0.08);
  // Back on floor 0 after riding up and down, followed all along: the link to its earlier keyframes
  // keeps the base sigmas (a bridge loosened by the time spent upstairs let a wrong loop turn the
  // return on a recorded run).
  bool bridged = false;
  for (const auto& e : r.slam->backend().floor(0).edge_records())
    if (e.type == "bridge") {
      bridged = true;
      EXPECT_NEAR(1.0 / std::sqrt(e.information[0]), 0.2, 1e-6);
      EXPECT_NEAR(1.0 / std::sqrt(e.information[15]), 1.0, 1e-6);
    }
  EXPECT_TRUE(bridged);
  // Each floor's places are looked up in its own database: the halls are alike, and none of one's
  // came up as a candidate on the other (audit TEST-05).
  EXPECT_EQ(r.slam->cross_floor_candidates_seen(), 0u);
}

// The scans lose 1.5 deg of heading by the cabin's door and the floor reached hangs from there:
// with the wheels to tell when it rests, the gyroscope gives the ride its turn back, though it
// reads 1 % short and drifts 0.1 deg/s (ADR-0224).
// How far the turn between two floors is from the truth's, deg, after a ride whose cabin's door
// loses 1.5 of it.
static double turn_error_deg(bool wheels) {
  auto log = std::make_shared<Messages>();
  Ride r(true, kStorey, /*threads=*/1, {}, log, wheels);
  r.gyro_scale = 0.99;
  r.gyro_bias = 0.1 * M_PI / 180.0;
  r.stand(6);
  for (int k = 0; k < 6; ++k) r.lap();
  r.turn_round();
  r.drive_to(5.0, 0.4);
  r.drive_to(0.6, 0.4);
  r.twist = 1.5 * M_PI / 180.0;
  r.drive_to(kCabinX);
  r.ride(kStorey, false);
  r.twist = 0;
  r.stand(2);
  r.drive_to(1.5, 0.2);
  for (int k = 0; k < 3; ++k) r.lap();
  EXPECT_EQ(log->said("its turn by the gyroscope"), wheels);
  const auto& tr = r.slam->transitions();
  EXPECT_EQ(tr.size(), 1u);
  if (tr.empty() || !tr[0].relative) return 1e3;
  // The floors' headings are the truth's: each graph's keyframes off it by a constant.
  const auto off = [&](FloorId f) {
    std::vector<double> d;
    const auto& g = r.slam->backend().floor(f);
    for (const KeyframeId id : g.keyframe_ids())
      d.push_back(std::remainder(
          g.pose(id).rotation().yaw() - r.truth.at(g.node(id).stamp).rotation().yaw(), 2 * M_PI));
    std::nth_element(d.begin(), d.begin() + static_cast<std::ptrdiff_t>(d.size() / 2), d.end());
    return d[d.size() / 2];
  };
  const auto placed = r.slam->online_placement().map_from_floor;
  EXPECT_EQ(placed.size(), 2u);
  if (placed.size() != 2) return 1e3;
  const double fused = placed.at(1).rotation().yaw() - placed.at(0).rotation().yaw();
  const MapData map = r.slam->snapshot();
  const double saved = (*map.floors[1].metadata.placement)[0];
  EXPECT_NEAR(std::remainder(fused - saved, 2 * M_PI) * 180 / M_PI, 0.0, wheels ? 0.3 : 180.0);
  return std::remainder(fused - (off(0) - off(1)), 2 * M_PI) * 180 / M_PI;
}

TEST(ElevatorRide, TheTurnLostByTheDoorIsLostWithoutWheels) {
  EXPECT_GT(std::abs(turn_error_deg(false)), 0.8);  // the case is one
}

TEST(ElevatorRide, TheTurnLostByTheDoorIsTakenFromTheGyroscope) {
  EXPECT_LT(std::abs(turn_error_deg(true)), 0.4);
}

// How far the heading of floor f is from the truth's against floor 0's, deg: as the run places it
// live and as it saves it.
static std::pair<double, double> heading_errors_deg(const Ride& r, FloorId f) {
  const auto off = [&](FloorId floor) {  // each graph's keyframes are off the truth by a constant
    std::vector<double> d;
    const auto& g = r.slam->backend().floor(floor);
    for (const KeyframeId id : g.keyframe_ids())
      d.push_back(std::remainder(
          g.pose(id).rotation().yaw() - r.truth.at(g.node(id).stamp).rotation().yaw(), 2 * M_PI));
    std::nth_element(d.begin(), d.begin() + static_cast<std::ptrdiff_t>(d.size() / 2), d.end());
    return d[d.size() / 2];
  };
  const double truth = off(0) - off(f);
  const auto placed = r.slam->online_placement().map_from_floor;
  if (!placed.count(0) || !placed.count(f)) return {1e3, 1e3};
  const double live = placed.at(f).rotation().yaw() - placed.at(0).rotation().yaw();
  const MapData map = r.slam->snapshot();
  const double saved = (*map.floors.at(static_cast<size_t>(f)).metadata.placement)[0];
  return {std::remainder(live - truth, 2 * M_PI) * 180 / M_PI,
          std::remainder(saved - truth, 2 * M_PI) * 180 / M_PI};
}

// Carried by hand, the scans lose 12 deg of heading on the way into the cabin: the walls of the two
// halls give it back while the floor reached is being mapped (ADR-0229), and the floor reached from
// there next is placed with it.
TEST(ElevatorRide, TheTurnLostCarriedByHandIsTakenFromTheWalls) {
  auto log = std::make_shared<Messages>();
  Ride r(true, kStorey, /*threads=*/1, {}, log, /*with_wheels=*/false, Platform::Handheld);
  std::mt19937 rng(9);
  hall(r.halls, rng, 2 * kStorey, false);
  constexpr double kLost = 12.0 * M_PI / 180.0;
  r.stand(2);
  r.lap();
  r.turn_round();
  r.drive_to(0.6);
  r.after_scan = [&] { r.twist = std::min(kLost, r.twist + kLost / 60); };
  r.drive_to(kCabinX, 0.1);
  r.after_scan = nullptr;
  ASSERT_NEAR(r.twist, kLost, 1e-9);
  r.ride(kStorey, /*rise=*/false);
  r.twist = 0;
  r.stand(2);
  r.drive_to(1.5, 0.2);
  r.stand(3);
  ASSERT_EQ(r.slam->current_floor(), 1);
  EXPECT_GT(std::abs(heading_errors_deg(r, 1).first), 8.0);  // the case is one
  EXPECT_FALSE(log->said("the walls' heading taken"));
  r.lap();
  r.turn_round();
  r.drive_to(9.0, 0.8);  // to the end of the hall: 15 m of it mapped
  r.turn_round();
  r.drive_to(1.5, 0.8);
  EXPECT_TRUE(log->said("the walls' heading taken"));
  const auto [live, saved] = heading_errors_deg(r, 1);
  EXPECT_LT(std::abs(live), 2.0);
  EXPECT_LT(std::abs(saved), 2.0);
  r.elevator(kStorey);
  r.lap();
  ASSERT_EQ(r.slam->current_floor(), 2);
  const auto [live2, saved2] = heading_errors_deg(r, 2);
  EXPECT_LT(std::abs(live2), 3.0);
  EXPECT_LT(std::abs(saved2), 3.0);
}

// Nothing lost, nothing turned: the walls agree with the ride.
TEST(ElevatorRide, ARideThatKeptItsHeadingIsNotTurnedToTheWalls) {
  auto log = std::make_shared<Messages>();
  Ride r(true, kStorey, /*threads=*/1, {}, log, /*with_wheels=*/false, Platform::Handheld);
  r.stand(2);
  r.lap();
  r.elevator(kStorey);
  for (int k = 0; k < 2; ++k) r.lap();
  EXPECT_FALSE(log->said("the walls' heading taken"));
  EXPECT_LT(std::abs(heading_errors_deg(r, 1).first), 2.0);
}

// The IMU mounted on its side and turned (audit TEST-06), so that its mounting and the inverse take
// its readings to different axes: the ride, measured by it alone, is the same.
TEST(ElevatorRide, ARideIsMeasuredByAnImuMountedOnItsSide) {
  Ride r(/*with_baro=*/false, kStorey, /*threads=*/0,
         gtsam::Rot3::Rz(M_PI / 2) * gtsam::Rot3::Rx(M_PI / 2));
  r.stand(2);
  r.elevator(kStorey);
  const auto& tr = r.slam->transitions();
  ASSERT_EQ(tr.size(), 1u);
  EXPECT_EQ(tr[0].type, TransitionType::Elevator);
  ASSERT_TRUE(tr[0].delta_z.has_value());
  EXPECT_NEAR(*tr[0].delta_z, kStorey, 0.15);
  EXPECT_EQ(r.slam->current_floor(), 1);
}

// The node short of CPU dropped the scans of a whole ride (re-audit C13: scans 5-20 s apart): the
// floor manager, stepped once a frame with the IMU's mean since the last one, saw the push and the
// brake average out, and the ride went unseen. Stepped through the IMU in between, it measures it.
TEST(ElevatorRide, ARideBetweenScansFarApartIsMeasured) {
  Ride r(/*with_baro=*/false);
  r.stand(2);
  r.turn_round();
  r.drive_to(kCabinX);
  r.scans_lost = true;  // from the doors closing to their opening: 11 s without a scan
  r.ride(kStorey, /*rise=*/false);
  r.scans_lost = false;
  r.stand(2);
  r.drive_to(1.5, 0.2);
  r.stand(3);

  const auto& tr = r.slam->transitions();
  ASSERT_EQ(tr.size(), 1u);
  EXPECT_EQ(tr[0].type, TransitionType::Elevator);
  ASSERT_TRUE(tr[0].delta_z.has_value());
  EXPECT_NEAR(*tr[0].delta_z, kStorey, 0.15);
  EXPECT_EQ(r.slam->current_floor(), 1);
}

// The IMU silent for part of a ride's push or brake (a driver's stall): the ride is measured short
// (2.1 m for 3.9), and its floor was drawn at that height as if measured. Its transition says how
// far it may be off and the floor that its height is not known, in the map and in the fusion, which
// must not take that ride for a measure. Silent while the cabin cruises, it misses nothing
// (ADR-0208).
TEST(ElevatorRide, ARideMeasuredThroughAGapOfTheImuLeavesItsFloorsHeightUnknown) {
  struct Case {
    const char* name;
    std::optional<std::pair<double, double>> gap;
    bool known;
  };
  for (const Case& c :
       {Case{"whole", {}, true}, Case{"in the cruise", {{2.0, 2.6}}, true},
        Case{"as it starts", {{0.0, 0.6}}, false}, Case{"in the brake", {{4.0, 4.6}}, false}}) {
    SCOPED_TRACE(c.name);
    Ride r(/*with_baro=*/false);
    r.stand(2);
    r.imu_gap = c.gap;
    r.elevator(kStorey);
    const auto& tr = r.slam->transitions();
    ASSERT_EQ(tr.size(), 1u);
    EXPECT_EQ(tr[0].type, TransitionType::Elevator);
    ASSERT_TRUE(tr[0].delta_z.has_value());
    std::cout << c.name << ": " << *tr[0].delta_z << " +- " << std::sqrt(tr[0].covariance(3, 3))
              << " m\n";
    EXPECT_LT(std::abs(*tr[0].delta_z - kStorey), 3.0 * std::sqrt(tr[0].covariance(3, 3)));
    const MapData map = r.slam->snapshot();
    ASSERT_EQ(map.floors.size(), 2u);
    EXPECT_EQ(map.floors[1].metadata.height_known, c.known);
    FusionOptions opt;
    opt.auto_stacking = false;
    const auto fused = fuse(map, opt);
    ASSERT_TRUE(fused.ok()) << fused.error().message;
    EXPECT_EQ(fused.value().height_unknown.count(1), c.known ? 0u : 1u);
  }
}

// Three floors built alike. A ride down two storeys through a gap of the IMU read 3.6 m: the floor
// one storey down, by its height alone, whose loops then closed on it (audit NUC-01). Its height
// known to metres, it could be either: a floor of its own, its height unknown. A ride back that was
// measured whole tells the floor it left from the others, whatever that one's height.
TEST(ElevatorRide, ARideThroughAGapOfTheImuIsNotPutOnTheWrongFloor) {
  using Gap = std::optional<std::pair<double, double>>;
  const Gap push{{0.0, 0.6}}, brake{{4.0, 4.6}}, long_brake{{7.9, 8.5}};
  struct Case {
    const char* name;
    std::vector<std::pair<double, Gap>> rides;
    std::vector<int> floors;  ///< after each ride
  };
  for (const Case& c :
       {Case{"down two, the push cut",
             {{kStorey, {}}, {kStorey, {}}, {-2 * kStorey, push}},
             {1, 2, 3}},
        Case{"down two, the brake cut",
             {{kStorey, {}}, {kStorey, {}}, {-2 * kStorey, long_brake}},
             {1, 2, 3}},
        Case{"up, the brake cut, and down whole", {{kStorey, brake}, {-kStorey, {}}}, {1, 0}}}) {
    SCOPED_TRACE(c.name);
    Ride r(/*with_baro=*/false, kStorey, 1);
    std::mt19937 rng(8);
    hall(r.halls, rng, 2 * kStorey, false);
    r.stand(2);
    for (size_t i = 0; i < c.rides.size(); ++i) {
      r.imu_gap = c.rides[i].second;
      r.elevator(c.rides[i].first);
      r.lap();
      const auto st = r.slam->floor_status();
      EXPECT_EQ(st.floor, c.floors[i]) << "ride " << i;
      if (c.rides[i].second) {
        EXPECT_FALSE(st.height_known) << "ride " << i;
      }
    }
  }
}

// On a frozen map, a ride read 2.1 m for 3.9 by a gap of the IMU: the floor within what it may be
// off by, and the robot is localized there and back on the first (audit NUC-04: it was a level the
// map does not have, and the robot was localized no more, on any floor).
TEST(ElevatorRide, AFrozenMapIsLocalizedOnAfterARideThroughAGapOfTheImu) {
  Ride made(/*with_baro=*/false, kStorey, 1);
  made.stand(2);
  made.lap();
  made.elevator(kStorey);
  made.lap();
  const MapData map = made.slam->finalize("");
  ASSERT_EQ(map.floors.size(), 2u);
  Ride r(/*with_baro=*/false, kStorey, 1);
  ASSERT_TRUE(r.slam->load_map(map, 0, true).ok());
  r.stand(2);
  r.lap();
  ASSERT_TRUE(r.slam->floor_status().localized);
  for (const auto& [dz, gap] : {std::pair{kStorey, std::optional(std::pair{4.0, 4.6})},
                                std::pair{-kStorey, std::optional<std::pair<double, double>>{}}}) {
    r.imu_gap = gap;
    r.elevator(dz);
    r.lap();
    r.lap();
    const auto st = r.slam->floor_status();
    EXPECT_TRUE(st.localized) << dz;
    EXPECT_EQ(st.floor, dz > 0 ? 1 : 0);
  }
}

// The ride over, the robot is still in the cabin, its doors opening: a cabin looks the same on
// every floor and its scan fits many places. A Summit XL back on a floor closed its first loop from
// there, 2.9 m and 28 deg off, and the pose jumped 2.7 m and back. Until the scans come out, the
// keyframes are no place and look for no loop (ADR-0209); then they are and do.
TEST(ElevatorRide, TheCabinAfterARideIsNoPlace) {
  Ride r;
  r.arrived_s = 8;
  r.stand(2);
  r.elevator(kStorey);
  r.lap();
  r.elevator(-kStorey);
  r.lap();
  const MapData map = r.slam->snapshot();
  ASSERT_EQ(map.floors.size(), 2u);
  std::map<KeyframeId, Timestamp> stamps;
  for (const auto& k : r.slam->keyframes()) stamps[k.id] = k.stamp;
  for (const auto& f : map.floors) {
    SCOPED_TRACE(f.metadata.id);
    const auto& none = f.metadata.not_places;
    EXPECT_FALSE(none.empty());
    EXPECT_LT(none.size(), f.keyframes.size() / 2);
    for (const KeyframeId id : none)
      EXPECT_LT(r.truth.at(stamps.at(id)).x(), 1.0) << "a keyframe of the hall is no place: " << id;
    size_t loops = 0;
    for (const auto& e : f.edges) {
      if (e.type != "loop") continue;
      ++loops;
      for (const KeyframeId id : none) EXPECT_TRUE(e.from != id && e.to != id) << id;
    }
    if (f.metadata.id == 0) {
      EXPECT_GT(loops, 0u);
    }
  }
}

// Back on a floor by elevator, the ride says where the robot is to a few decimetres, and the first
// loop, seen from the door, can be false: a Summit XL's put it 2.5 m and 25 deg off, and the pose
// jumped there and back. A loop that puts it where the ride did is taken at once; one that does not
// waits until three keyframes agree (ADR-0210). Here it is the ride that is wrong (the robot slid
// 1.6 m in the cabin, unseen): the loops wait, and then place it where it is.
TEST(ElevatorRide, TheFirstLoopAfterARideAgreesWithItOrWithOthers) {
  for (const double slid : {0.0, 1.6}) {
    SCOPED_TRACE(slid);
    auto messages = std::make_shared<Messages>();
    Ride r(/*with_baro=*/true, kStorey, /*threads=*/1, {}, messages);
    r.stand(2);
    r.lap();
    r.elevator(kStorey);
    r.lap();
    r.slid = slid;
    r.elevator(-kStorey);
    r.lap();
    r.lap();
    EXPECT_EQ(messages->said("it waits for others to agree"), slid > 0);
    const auto& tr = r.slam->transitions();
    ASSERT_EQ(tr.size(), 2u);
    const auto kfs = r.slam->keyframes();
    size_t loops = 0;
    std::optional<KeyframeId> first;
    for (const auto& e : r.slam->backend().floor(0).edge_records())
      if (e.type == "loop" && std::max(e.from, e.to) >= tr[1].kf_after &&
          std::min(e.from, e.to) < tr[1].kf_after) {
        ++loops;
        first = std::min(first.value_or(std::max(e.from, e.to)), std::max(e.from, e.to));
      }
    EXPECT_GT(loops, 0u);
    // Where the robot ends against where it started, on the same floor.
    const auto pose = [&](const KeyframeInfo& k) { return r.slam->backend().pose_odom(k.id); };
    const gtsam::Pose3 est = pose(kfs.front()).between(pose(kfs.back()));
    const gtsam::Pose3 truth = r.truth.at(kfs.front().stamp).between(r.truth.at(kfs.back().stamp));
    std::cout << "slid " << slid << " m: " << loops << " loops, the first at keyframe "
              << (first ? *first - tr[1].kf_after : 0) << " after the ride, "
              << (est.translation() - truth.translation()).head<2>().norm() << " m off\n";
    EXPECT_LT((est.translation() - truth.translation()).head<2>().norm(), 0.3);
  }
}

// Live, the IMU comes in a thread of its own and the frames may wait for the wheels: a second of
// its samples came before the scans they were taken with, the first of those scans took their mean
// and the others none, and the push and the brake of a ride read short (a Summit XL: 473 samples of
// 600 in the ride's minute, a brake of 0.50 m/s for 0.77; another run lost the ride). Each scan
// takes the samples up to its own stamp, whatever the order they come in.
TEST(ElevatorRide, ARideIsMeasuredTheSameWithTheImuAheadOfTheScans) {
  std::vector<double> dz;
  for (const size_t ahead : {size_t{0}, size_t{5}}) {
    Ride r(/*with_baro=*/false, kStorey, /*threads=*/1);
    r.imu_ahead = ahead;
    r.stand(2);
    r.elevator(kStorey);
    r.stand(2);
    const auto& tr = r.slam->transitions();
    ASSERT_EQ(tr.size(), 1u) << ahead;
    EXPECT_EQ(tr[0].type, TransitionType::Elevator);
    ASSERT_TRUE(tr[0].delta_z.has_value());
    dz.push_back(*tr[0].delta_z);
    EXPECT_EQ(r.slam->current_floor(), 1);
  }
  EXPECT_NEAR(dz[0], kStorey, 0.15);
  EXPECT_NEAR(dz[1], dz[0], 0.02);
}

// The scans come three seconds late, in bursts (a recording of a hand-held rig, whose last minute's
// scans were written so): the IMU is over 2 s ahead and was taken for one on another clock, all of
// it by the burst's first scan. A walk was then an elevator ride, and the scans after it had an
// IMU without data. Nothing is missing: the ride is measured the same and nobody complains.
TEST(ElevatorRide, ScansThatComeSecondsLateAreNoImuOnAnotherClock) {
  std::vector<double> dz;
  for (const size_t late : {size_t{0}, size_t{15}}) {
    auto messages = std::make_shared<Messages>();
    Ride r(/*with_baro=*/false, kStorey, /*threads=*/1, {}, messages);
    r.stand(2);
    r.imu_ahead = late;
    r.elevator(kStorey);
    r.stand(6);
    EXPECT_FALSE(messages->said("IMU: no data for")) << late;
    const auto& tr = r.slam->transitions();
    ASSERT_EQ(tr.size(), 1u) << late;
    EXPECT_EQ(tr[0].type, TransitionType::Elevator);
    ASSERT_TRUE(tr[0].delta_z.has_value());
    dz.push_back(*tr[0].delta_z);
  }
  EXPECT_NEAR(dz[0], kStorey, 0.15);
  EXPECT_NEAR(dz[1], dz[0], 0.02);
}

// A hand-held rig is lifted 1 m and tilted 20 deg where its scans see walls alone: their height is
// the accelerometer's (ADR-0132). The scans come three seconds late, in bursts: with the IMU's last
// 600 samples kept, 2.4 s of this one, they found none of their own, and the vertical they were
// given was the one of three seconds later, with the rig tilted already (ADR-0257; on a recording
// the odometry went down 1.2 m as the rig was put on a table 0.24 m lower).
TEST(ElevatorRide, ScansThatComeSecondsLateTakeTheirHeightFromTheImuOfTheirMoment) {
  for (const size_t late : {size_t{0}, size_t{15}}) {
    SCOPED_TRACE(late);
    Ride r(/*with_baro=*/false, kStorey, /*threads=*/1, {}, nullptr, false, Platform::Handheld);
    r.imu_per_scan = 50;
    r.stand(4);
    const auto start = r.slam->current_pose_odom();
    ASSERT_TRUE(start.has_value());
    r.imu_ahead = late;
    r.stand(1);
    r.only_uprights = true;
    double v = 0;
    for (int k = 0; k < 10; ++k) {  // 2 s: up at 1 m/s^2, then braking as it tilts
      r.az = k < 5 ? 1.0 : -1.0;
      r.floor_z += v * 0.2 + 0.5 * r.az * 0.04;
      v += r.az * 0.2;
      if (k >= 5) r.pitch += 4.0 * M_PI / 180.0;
      r.scan();
    }
    ASSERT_NEAR(r.floor_z, 1.0, 1e-9);
    const auto pose = r.slam->current_pose_odom();
    ASSERT_TRUE(pose.has_value());
    EXPECT_NEAR(pose->z() - start->z(), 1.0, 0.1);
    EXPECT_NEAR(pose->rotation().pitch() * 180.0 / M_PI, 20.0, 1.5);
  }
}

// The odometry blind from before the ride to after it (re-audit C4: a camera's frames dark from 2.2
// s before the ride to 3 s after it): the walk into the cabin is not measured, and the floor
// reached is that far off. The transition says so: no continuous tracking, its place known to as
// far as the body may have walked blind, not to 5 cm.
TEST(ElevatorRide, ARideWithTheOdometryBlindAroundItIsNoContinuousTransition) {
  Ride r(/*with_baro=*/false);
  r.stand(2);
  r.turn_round();
  r.drive_to(1.2);
  r.blind = true;
  const double walked_from = r.x;
  r.drive_to(kCabinX);  // 2 m blind, 5 s
  const double walked = std::abs(walked_from - r.x);
  r.ride(kStorey, /*rise=*/false);
  r.stand(2);
  r.blind = false;
  r.drive_to(1.5, 0.2);
  r.stand(3);

  const auto& tr = r.slam->transitions();
  ASSERT_EQ(tr.size(), 1u);
  EXPECT_EQ(tr[0].type, TransitionType::Elevator);
  EXPECT_EQ(r.slam->current_floor(), 1);
  EXPECT_FALSE(tr[0].continuous_tracking);
  EXPECT_TRUE(tr[0].heading_known());  // the IMU measured the turn: none
  EXPECT_GE(3.0 * std::sqrt(tr[0].covariance(1, 1)), walked);
  EXPECT_LE(3.0 * std::sqrt(tr[0].covariance(1, 1)), 15.0);
}

// The IMU suspects a ride the LiDAR does not see (a hand-held rig walking a building did 14 times
// in 17 minutes), and the frontend restarts from the pose the graph corrected. Back on
// the same floor, the keyframes after the restart are another session, joined to the ones before
// by a bridge: chained by odometry, the restart's correction counted as motion (4.4 m in 0.2 s).
TEST(ElevatorRide, AFalseRideRestartsTheFrontendInASessionOfItsOwn) {
  Ride r(/*with_baro=*/false);
  r.stand(2);
  r.lap();
  r.stand(2);
  const auto before = r.slam->keyframes();
  ASSERT_FALSE(before.empty());
  r.false_ride(2.0);
  r.lap();
  r.stand(2);

  EXPECT_TRUE(r.slam->transitions().empty());
  SessionId last = 0;
  for (const auto& k : r.slam->keyframes()) {
    EXPECT_EQ(k.floor, 0);
    last = std::max(last, k.session);
  }
  EXPECT_GT(last, before.back().session);
  bool bridged = false;
  for (const auto& e : r.slam->backend().floor(0).edge_records()) bridged |= e.type == "bridge";
  EXPECT_TRUE(bridged);
}

// The odometry's height drifts 1 m upstairs (a recorded ramp round trip drifted 3.7 m), then the
// robot rides back down. The floor reached again is where it was first reached, in its frame:
// linked to its first visit by a bridge alone, it would stand the drift higher than itself.
TEST(ElevatorRide, AFloorReachedAgainTakesItsLevelNotTheOdometrysDrift) {
  Ride r;
  r.stand(2);
  r.lap();
  r.elevator(kStorey);
  r.drift = 0.01;  // 1 cm a scan, 0.05 m/s: about 1 m over the lap
  r.lap();
  r.drift = 0;
  ASSERT_GT(r.jump, 0.9);
  r.elevator(-kStorey);
  r.stand(1);

  const auto& tr = r.slam->transitions();
  ASSERT_EQ(tr.size(), 2u);
  EXPECT_EQ(tr[1].to, 0);
  const FloorGraph& f0 = r.slam->backend().floor(0);
  const KeyframeId first = f0.keyframe_ids().front();
  // The first keyframe back: as high in floor 0's frame as the floor's first one, the robot on the
  // same floor at the same height, not the drift higher.
  EXPECT_NEAR(f0.pose(tr[1].kf_after).z(), f0.pose(first).z(), 0.1);
}

// Without a barometer, in a 10 m shaft: the IMU measures the ride down 10 % short and the level is
// matched only through the rides' uncertainty, 0.9 m from it. The arrival is not taken to be on the
// level: the odometry places it (stairs closing on a landing were matched like that, and the floor
// reached a moment later went 3.3 m under itself).
TEST(ElevatorRide, AFloorMatchedOutsideItsToleranceKeepsTheOdometrysHeight) {
  constexpr double kShaft = 10.0;
  Ride r(/*with_baro=*/false, kShaft);
  r.stand(2);
  r.lap();
  r.elevator(kShaft);
  r.lap();
  r.imu_scale = 0.9;
  r.elevator(-kShaft);
  r.stand(1);

  const auto& tr = r.slam->transitions();
  ASSERT_EQ(tr.size(), 2u);
  ASSERT_EQ(tr[1].to, 0);
  ASSERT_TRUE(tr[1].delta_z.has_value());
  // Back at the level it left by 0.9 m: beyond the level tolerance, within the ride's uncertainty.
  ASSERT_GT(std::abs(*tr[0].delta_z + *tr[1].delta_z), 0.6);
  const FloorGraph& f0 = r.slam->backend().floor(0);
  const KeyframeId first = f0.keyframe_ids().front();
  EXPECT_GT(std::abs(f0.pose(tr[1].kf_after).z() - f0.pose(first).z()), 0.5);
}

// The keyframe before a ride was recorded in the odometry's frame of then; the frontend restarted
// at the depart from the pose the graph had corrected, and again at the arrival, raised by the
// ride. Taken through both restarts, the keyframe's relative pose to the arrival is the body's own
// motion; read in its old frame it carried the graph's correction (1.45 m on a recorded ride).
TEST(TransitionFrame, AKeyframeBeforeTheRestartsIsTakenToTheFrameOfTheArrival) {
  const auto yaw = [](double deg, double x, double y, double z) {
    return gtsam::Pose3(gtsam::Rot3::Yaw(deg * M_PI / 180.0), gtsam::Point3(x, y, z));
  };
  const gtsam::Pose3 before = yaw(180, 1.0, 0.0, 0.5);   // the body, in the world
  const gtsam::Pose3 depart = yaw(180, -0.8, 0.0, 0.5);  // in the cabin
  const gtsam::Pose3 arrive = yaw(180, -0.8, 0.0, 4.4);  // the same, a floor up
  const gtsam::Pose3 after = yaw(270, 1.5, 0.3, 4.4);    // out, turning
  // Three odometry frames: the drifted one, the corrected one of the depart, the arrival's.
  const gtsam::Pose3 f0 = yaw(3, 1.45, -0.2, 0.1), f1 = yaw(1, 0.1, 0.0, 0.0),
                     f2 = yaw(1, 0.1, 0.0, -0.3);
  TransitionFrame frame{gtsam::Pose3(), f0 * depart};
  frame.restarted(f0 * depart, f1 * depart);
  frame.restarted(f1 * arrive, f2 * arrive);
  EXPECT_TRUE(frame.start.equals(f2 * depart, 1e-9));
  const auto rel = transition_relative(f0 * before, frame, f2 * after, 3.9);
  const gtsam::Pose3 truth = before.between(after);
  EXPECT_NEAR(rel[0], truth.rotation().yaw(), 1e-9);
  EXPECT_NEAR(rel[1], truth.x(), 1e-9);
  EXPECT_NEAR(rel[2], truth.y(), 1e-9);
  EXPECT_DOUBLE_EQ(rel[3], 3.9);
  // Read in its own frame, the keyframe carries the frames' difference.
  const auto mixed = transition_relative(f0 * before, std::nullopt, f2 * after, 3.9);
  EXPECT_GT(std::hypot(mixed[1] - truth.x(), mixed[2] - truth.y()), 1.0);
  // Without a sensor's height, the odometry's; without restarts, nothing to take.
  const auto plain = transition_relative(before, std::nullopt, after, std::nullopt);
  EXPECT_NEAR(plain[3], truth.z(), 1e-9);
  EXPECT_NEAR(plain[1], truth.x(), 1e-9);
}

// The odometry's frame turned under it in the middle of a transition (ADR-0279): what was recorded
// before it, with a restart in between or not, still comes out where it was.
TEST(TransitionFrame, AFrameTurnedUnderItKeepsWhatWasTravelled) {
  const auto pose = [](double yaw_deg, double x, double y, double z) {
    return gtsam::Pose3(gtsam::Rot3::Yaw(yaw_deg * M_PI / 180.0), gtsam::Point3(x, y, z));
  };
  const gtsam::Pose3 before = pose(20, 1, 0, 0.5), depart = pose(30, 2, 0, 0.5),
                     after = pose(90, 4, 1, 3.4);
  const gtsam::Pose3 f1 = pose(2, 0.3, -0.2, 0.1), M = pose(5, 0.4, 0.6, -0.2);
  const gtsam::Pose3 truth = before.between(after);
  for (const bool restarted : {false, true}) {
    TransitionFrame frame{gtsam::Pose3(), depart};
    if (restarted) frame.restarted(depart, f1 * depart);
    const gtsam::Pose3 now = restarted ? M * f1 : M;
    frame.moved(M);
    EXPECT_TRUE(frame.start.equals(now * depart, 1e-9));
    // Without a restart the keyframe before it is of the same session, and is moved with it.
    const auto rel =
        transition_relative(restarted ? before : M * before, frame, now * after, std::nullopt);
    EXPECT_NEAR(rel[1], truth.x(), 1e-9);
    EXPECT_NEAR(rel[2], truth.y(), 1e-9);
    EXPECT_NEAR(rel[3], truth.z(), 1e-9);
  }
}

// ---------------- a map saved during the run (ADR-0101) ----------------

namespace {

/// Keyframes on no floor: those of a floor change still open, and the cabin's of a ride that ended
/// (they stay out of the map).
size_t unplaced(const SlamSystem& slam) {
  size_t n = 0;
  for (const auto& k : slam.keyframes())
    if (k.floor == kUnassignedFloor) ++n;
  return n;
}

/// Two maps the same, keyframe by keyframe and transition by transition, to the last bit.
void expect_same_map(const MapData& a, const MapData& b) {
  ASSERT_EQ(a.floors.size(), b.floors.size());
  for (size_t f = 0; f < a.floors.size(); ++f) {
    EXPECT_EQ(a.floors[f].metadata.id, b.floors[f].metadata.id);
    EXPECT_EQ(a.floors[f].metadata.placement, b.floors[f].metadata.placement) << "floor " << f;
    EXPECT_EQ(a.floors[f].keyframes, b.floors[f].keyframes) << "floor " << f;
  }
  EXPECT_EQ(a.transitions, b.transitions);
}

/// Two floors and back: a lap, the ride up, a lap, the ride down. `save`: a map every 10 scans
/// (2 s), as an operator or an autosave would, counting those saved with a ride still open.
MapData two_rides(bool save, size_t* saved_open = nullptr) {
  Ride r(true, kStorey, /*threads=*/1);
  size_t scans = 0;
  if (save)
    r.after_scan = [&] {
      if (++scans % 10) return;
      const MapData m = r.slam->snapshot();
      if (r.slam->undecided_keyframes() > 0 && saved_open) ++*saved_open;
    };
  r.stand(2);
  r.lap();
  r.elevator(kStorey, /*rise=*/true);
  r.lap();
  r.elevator(-kStorey);
  r.stand(1);
  r.after_scan = nullptr;
  return r.slam->finalize();
}

}  // namespace

// Saving the map during the run closed the ride still open and optimized the live graphs: a save in
// the cabin left a ghost floor of one keyframe and the floor reached at 6 m (audit ROB-01). A map
// saved during the run is now a copy: the run, and the map saved at its end, are the same with
// saves as without, to the last bit.
TEST(MapSnapshot, SavingDuringTheRunLeavesTheRunAsWithoutSaving) {
  size_t saved_open = 0;
  const MapData with = two_rides(/*save=*/true, &saved_open);
  const MapData without = two_rides(/*save=*/false);
  EXPECT_GT(saved_open, 0u) << "no save fell during a ride";
  ASSERT_EQ(without.floors.size(), 2u);
  expect_same_map(with, without);
}

// A map saved in the cabin holds the floor left, its keyframes optimized, and not the ride: its
// keyframes are not on a floor yet, and the ride is decided when it ends, as without the save.
// Once it ended nothing is undecided, though the cabin's keyframes stay on no floor.
TEST(MapSnapshot, ARideStillOpenStaysOutOfTheSavedMapAndOpen) {
  Ride r;
  std::optional<MapData> in_cabin;
  size_t open_kfs = 0, open_labels = 0, all_kfs = 0;
  r.after_scan = [&] {
    if (in_cabin || r.slam->undecided_keyframes() == 0) return;
    in_cabin = r.slam->snapshot();
    open_kfs = r.slam->undecided_keyframes();
    open_labels = unplaced(*r.slam);
    all_kfs = r.slam->keyframes().size();
  };
  r.stand(2);
  r.lap();
  r.elevator(kStorey);
  r.after_scan = nullptr;
  r.lap();
  ASSERT_TRUE(in_cabin.has_value());
  EXPECT_EQ(open_kfs, open_labels);
  ASSERT_EQ(in_cabin->floors.size(), 1u);
  EXPECT_TRUE(in_cabin->transitions.empty());
  EXPECT_EQ(in_cabin->floors[0].keyframes.size() + open_kfs, all_kfs);
  // The ride went on and ended on the floor above, as a ride without a save does.
  const auto& tr = r.slam->transitions();
  ASSERT_EQ(tr.size(), 1u);
  EXPECT_EQ(tr[0].from, 0);
  EXPECT_EQ(tr[0].to, 1);
  EXPECT_EQ(r.slam->undecided_keyframes(), 0u);
  EXPECT_GT(unplaced(*r.slam), 0u)
      << "the cabin's keyframes were placed: the test no longer tells them apart";
}
