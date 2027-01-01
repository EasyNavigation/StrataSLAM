// One bad sample must cost that sample, not the session (ADR-0100): non-finite or impossible sensor
// values, repeated stamps, malformed frames and a factor graph update that fails.
#include <gtest/gtest.h>
#include <malloc.h>

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <memory>
#include <random>
#include <string>
#include <vector>

#include "strataslam/backend/backend.hpp"
#include "strataslam/backend/floor_graph.hpp"
#include "strataslam/config/config_loader.hpp"
#include "strataslam/pipeline/slam_system.hpp"
#include "strataslam/sensors/barometer.hpp"
#include "strataslam/sensors/input_checks.hpp"
#include "strataslam/sensors/odom_gate.hpp"

using namespace strataslam;
using Eigen::Vector3d;

namespace {

constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
constexpr double kInf = std::numeric_limits<double>::infinity();
constexpr Timestamp kT0 = 1'000'000'000'000LL;
constexpr Timestamp kScanDt = 100'000'000, kImuDt = 5'000'000;  // ns

bool finite(const gtsam::Pose3& p) { return p.matrix().allFinite(); }

// ---------------- FloorGraph ----------------

/// A chain of `n` keyframes 1 m apart on one floor graph; `tamper(i, rel, baro_dz)` may spoil the
/// step into keyframe i. Exceptions are counted, not propagated.
struct Chain {
  BackendConfig cfg;
  FloorGraph g{0, gtsam::Pose3(), cfg};
  gtsam::Pose3 X;
  int exceptions = 0;
  void add(KeyframeId i, gtsam::Pose3 rel, std::optional<double> baro_dz = std::nullopt,
           double noise_scale = 1.0) {
    X = X * gtsam::Pose3(gtsam::Rot3(), Vector3d(1, 0, 0));
    std::optional<KeyframeId> from;
    if (i > 0) from = i - 1;
    // The pose the odometry gives is the clean one; `rel` may be the spoiled measurement.
    try {
      g.add_keyframe(i, kT0 + static_cast<Timestamp>(i) * kScanDt, 0, i ? X : gtsam::Pose3(), from,
                     rel, noise_scale, std::nullopt, baro_dz);
    } catch (const std::exception&) {
      ++exceptions;
    }
  }
  /// Keyframes 0..n-1, each step clean.
  void clean(KeyframeId first, KeyframeId last) {
    for (KeyframeId i = first; i <= last; ++i)
      add(i, gtsam::Pose3(gtsam::Rot3(), Vector3d(1, 0, 0)));
  }
  size_t nonfinite() const {
    size_t n = 0;
    for (KeyframeId id : g.keyframe_ids())
      if (!finite(g.pose(id))) ++n;
    return n;
  }
  /// The graph still takes keyframes and a batch optimization after the event.
  void expect_usable(KeyframeId next) {
    const size_t before = g.size();
    clean(next, next + 4);
    EXPECT_EQ(exceptions, 0);
    EXPECT_EQ(g.size(), before + 5);
    EXPECT_NO_THROW(g.optimize_batch());
    EXPECT_EQ(nonfinite(), 0u);
    // The clean keyframes stay where the odometry put them: 1 m apart along x.
    EXPECT_NEAR(g.pose(next + 4).x() - g.pose(next).x(), 4.0, 1e-3);
  }
};

}  // namespace

// A NaN odometry step (a frontend that diverged) is refused: before, ISAM2 threw at that keyframe
// and at every one after it, and the floor took no keyframe again.
TEST(InputChecks, AnImuAtRestSaysWhetherTheBasesZPointsUp) {
  const Vector3d at_rest(0, 0, kStandardGravity);
  const Eigen::Matrix3d same = Eigen::Matrix3d::Identity();
  const Eigen::Matrix3d flipped = Eigen::AngleAxisd(M_PI, Vector3d::UnitX()).toRotationMatrix();
  EXPECT_NEAR(imu_up_from_base_z_deg(same, at_rest), 0.0, 1e-9);
  // A z-down base (an FRD IMU's frame taken as the base): gravity reads -z in it.
  EXPECT_NEAR(imu_up_from_base_z_deg(same, -at_rest), 180.0, 1e-9);
  // An IMU mounted upside down on a z-up base, its TF saying so.
  EXPECT_NEAR(imu_up_from_base_z_deg(flipped, -at_rest), 0.0, 1e-9);
  const Eigen::Matrix3d tilted = Eigen::AngleAxisd(M_PI / 6, Vector3d::UnitY()).toRotationMatrix();
  EXPECT_NEAR(imu_up_from_base_z_deg(tilted, at_rest), 30.0, 1e-9);
  EXPECT_EQ(imu_up_from_base_z_deg(same, Vector3d::Zero()), 0.0);
}

TEST(FloorGraphRobustness, ANanOdometryStepIsRefusedAndTheFloorGoesOn) {
  Chain c;
  c.clean(0, 4);
  c.add(5, gtsam::Pose3(gtsam::Rot3(), Vector3d(kNaN, 0, 0)));
  EXPECT_EQ(c.exceptions, 0);
  EXPECT_FALSE(c.g.has(5));
  c.clean(6, 9);
  c.expect_usable(10);
}

// A NaN barometric height difference (a barometer that read 0 Pa) drops that factor only.
TEST(FloorGraphRobustness, ANanBarometricStepDropsOnlyItsFactor) {
  Chain c;
  c.clean(0, 4);
  c.add(5, gtsam::Pose3(gtsam::Rot3(), Vector3d(1, 0, 0)), kNaN);
  EXPECT_EQ(c.exceptions, 0);
  EXPECT_TRUE(c.g.has(5));
  c.expect_usable(6);
}

// A NaN loop measurement is refused with or without the consistency check: before, a NaN
// Mahalanobis distance passed `m2 > chi2` and the factor broke the graph.
TEST(FloorGraphRobustness, ANanLoopIsRefused) {
  Chain c;
  c.clean(0, 10);
  const gtsam::Pose3 bad(gtsam::Rot3(), Vector3d(kNaN, 0, 0));
  for (bool check : {true, false}) {
    try {
      EXPECT_FALSE(c.g.add_loop(0, 10, bad, check).ok()) << "check " << check;
    } catch (const std::exception&) {
      ++c.exceptions;
    }
  }
  c.expect_usable(11);
}

// The IMU's vertical was off by the same turn of the body all along: once it is measured, the floor
// is levelled with it, what was mapped before included. The start was levelled with that IMU, so
// the walk of 60 m climbed 2 m; a floor loaded from a map is not touched (ADR-0274).
TEST(FloorGraphRobustness, AFloorIsLevelledOnceTheImusOffsetIsMeasured) {
  const gtsam::Rot3 offset = gtsam::Rot3::Pitch(2.0 * M_PI / 180.0);
  const auto walk = [&](FloorGraph& g) {
    for (KeyframeId i = 0; i <= 60; ++i) {
      const gtsam::Pose3 step(gtsam::Rot3::Yaw(i == 30 ? 0.5 : 0.0), Vector3d(1, 0, 0));
      const gtsam::Pose3 X = i ? g.pose(i - 1) * step : gtsam::Pose3(offset, Vector3d(0, 0, 0));
      ASSERT_TRUE(g.add_keyframe(i, kT0 + static_cast<Timestamp>(i) * kScanDt, 0, X,
                                 i ? std::optional<KeyframeId>(i - 1) : std::nullopt, step, 1.0,
                                 std::nullopt, std::nullopt)
                      .ok());
    }
  };
  const Vector3d wrong_up = offset.matrix().transpose() * Vector3d::UnitZ();
  std::vector<FloorGraph::Up> ups;
  for (KeyframeId i = 1; i <= 60; i += 2) ups.push_back({i, Vector3d::UnitZ(), 0.03});
  FloorGraph g(0, gtsam::Pose3(), BackendConfig());
  walk(g);
  for (KeyframeId i = 0; i <= 28; i += 4) ASSERT_TRUE(g.add_gravity(i, wrong_up, 0.01).ok());
  ASSERT_GT(std::abs(g.pose(60).z()), 1.0);
  const gtsam::Pose3 start = g.pose(0);
  const double flat = g.pose(60).translation().head<2>().norm();
  ASSERT_TRUE(g.relevel(0, offset, ups).ok());
  EXPECT_NEAR(g.pose(60).z(), 0.0, 0.05);
  EXPECT_NEAR(g.pose(0).rotation().matrix()(2, 2), 1.0, 1e-5);
  // The floor turns about its first keyframe, which keeps its place and its heading.
  EXPECT_LT((g.pose(0).translation() - start.translation()).norm(), 1e-3);
  EXPECT_NEAR(g.pose(0).rotation().yaw(), start.rotation().yaw(), 1e-3);
  EXPECT_NEAR(g.pose(60).translation().head<2>().norm(), flat, 0.1);
  // It goes on taking keyframes, and levels a second time by nothing.
  ASSERT_TRUE(g.optimize_batch().ok());
  EXPECT_NEAR(g.pose(60).z(), 0.0, 0.05);
  // The keyframes a session started from are the map's: theirs stay as they were.
  FloorGraph loaded(0, gtsam::Pose3(), BackendConfig());
  walk(loaded);
  const gtsam::Pose3 end = loaded.pose(60);
  ASSERT_TRUE(loaded.relevel(61, offset, ups).ok());
  EXPECT_TRUE(loaded.pose(60).equals(end, 1e-9));
}

// A zero gravity vector (an accelerometer that read nothing) adds no attitude factor.
TEST(FloorGraphRobustness, AZeroGravityVectorIsSkipped) {
  Chain c;
  c.clean(0, 5);
  for (const Vector3d& up : {Vector3d(Vector3d::Zero()), Vector3d(kNaN, 0, 1)}) {
    try {
      c.g.add_gravity(5, up, 0.01);
      c.g.add_plane(5, up);
    } catch (const std::exception&) {
      ++c.exceptions;
    }
  }
  c.expect_usable(6);
}

// An update that ISAM2 cannot solve (a step whose weight underflows to zero leaves the new keyframe
// undetermined) is undone: the graph is as it was and takes the next keyframes.
TEST(FloorGraphRobustness, AnUpdateTheSolverRefusesIsRolledBack) {
  Chain c;
  c.clean(0, 4);
  const auto edges = c.g.edge_records().size();
  const double x4 = c.g.pose(4).x();
  c.add(5, gtsam::Pose3(gtsam::Rot3(), Vector3d(1, 0, 0)), std::nullopt, 1e300);
  EXPECT_EQ(c.exceptions, 0);
  EXPECT_FALSE(c.g.has(5));
  EXPECT_EQ(c.g.edge_records().size(), edges);
  EXPECT_NEAR(c.g.pose(4).x(), x4, 1e-9);
  // Keyframe 6 has no predecessor in the graph now: the weak prior holds it.
  c.clean(6, 6);
  c.expect_usable(7);
}

// ---------------- Barometer ----------------

// A sample the barometer cannot have measured leaves the filter as it was: before, a single 0 Pa
// made the height NaN for the rest of the session.
TEST(BaroFilterRobustness, AnImpossiblePressureIsIgnored) {
  for (double bad : {kNaN, 0.0, -5.0, kInf}) {
    BaroFilter f(288.15, 1.0);
    f.update(kT0, bad);
    EXPECT_NEAR(f.update(kT0 + kScanDt, 101325.0), 0.0, 1e-9) << "first sample " << bad;
    BaroFilter g(288.15, 1.0);
    g.update(kT0, 101325.0);
    g.update(kT0 + kScanDt, bad);
    EXPECT_TRUE(std::isfinite(g.update(kT0 + 2 * kScanDt, 101325.0))) << "sample " << bad;
    EXPECT_NEAR(g.update(kT0 + 3 * kScanDt, 101325.0), 0.0, 1e-9) << "sample " << bad;
  }
}

// A barometer whose driver publishes hPa (or the ZED 2's 1e4 Pa) measures the same heights: a
// height is a ratio of pressures. Before (ADR-0100 as first written), every such sample was refused
// as outside 30-120 kPa, and the barometer was lost on the Summit's recordings (ADR-0100).
TEST(BaroFilterRobustness, APressureInAnotherDecimalUnitMeasuresTheSameHeight) {
  const auto pressure = [](double z) {
    return 101325.0 * std::exp(-kStandardGravity * z / (kDryAirGasConstant * 288.15));
  };
  for (double unit : {1.0, 0.01, 1e-3, 1e-4}) {
    BaroFilter f(288.15, 1.0);
    double h = 0;
    for (int i = 0; i < 100; ++i)
      h = f.update(kT0 + i * kScanDt, pressure(i < 20 ? 0.0 : 3.92) * unit);
    EXPECT_NEAR(h, 3.92, 1e-3) << "unit " << unit;
    ASSERT_TRUE(f.unit_scale());
    EXPECT_NEAR(*f.unit_scale() * unit, 1.0, 1e-12);
    // In that unit a broken sample is still refused, and so is one in another unit.
    EXPECT_FALSE(f.accepts(0.0));
    EXPECT_FALSE(f.accepts(pressure(3.92) * unit * 100));
    EXPECT_NEAR(f.update(kT0 + 100 * kScanDt, pressure(3.92) * unit * 100), h, 1e-9);
  }
}

// ---------------- SlamSystem ----------------

namespace {

/// A 20 x 10 x 3 m room with six pillars as a LiDAR at `pos` sees it (no rotation).
std::vector<Eigen::Vector3f> room(const Vector3d& pos) {
  std::vector<Eigen::Vector3f> out;
  auto add = [&](double x, double y, double z) {
    const Vector3d p(x - pos.x(), y - pos.y(), z - pos.z());
    if (p.norm() < 30) out.emplace_back(p.cast<float>());
  };
  for (double x = 0; x <= 20; x += 0.3)
    for (double z = 0; z <= 3; z += 0.3) add(x, 0, z), add(x, 10, z);
  for (double y = 0; y <= 10; y += 0.3)
    for (double z = 0; z <= 3; z += 0.3) add(0, y, z), add(20, y, z);
  for (double x = 0; x <= 20; x += 0.3)
    for (double y = 0; y <= 10; y += 0.3) add(x, y, 0), add(x, y, 3);
  for (double px : {4.0, 9.0, 15.0})
    for (double py : {3.0, 7.5})
      for (double a = 0; a < 2 * M_PI; a += 0.2)
        for (double z = 0; z <= 3; z += 0.15)
          add(px + 0.3 * std::cos(a), py + 0.3 * std::sin(a), z);
  return out;
}

/// A ground robot with LiDAR, IMU and barometer driving at 0.5 m/s along the room, the audit's
/// hostile-input harness (audit 2026-12-08, ROB section 4.3).
struct Drive {
  struct Messages final : Logger {
    std::vector<std::string> lines;
    void log(LogLevel, const std::string& m) override { lines.push_back(m); }
    size_t count(const std::string& what) const {
      return static_cast<size_t>(
          std::count_if(lines.begin(), lines.end(),
                        [&](const std::string& l) { return l.find(what) != std::string::npos; }));
    }
  };
  std::shared_ptr<Messages> said = std::make_shared<Messages>();
  std::unique_ptr<SlamSystem> s;
  Timestamp t = kT0, last_imu = kT0;
  double x = 2.0;
  int exceptions = 0;
  bool baro = true;
  double baro_unit = 1.0;  // the barometer's pressures in Pa x baro_unit^-1 (0.01: hPa)
  /// `tweak`: a change to the profile before the system is made.
  explicit Drive(const std::function<void(Config&)>& tweak = {}) {
    const auto r = load_profile_file(std::string(STRATASLAM_PROFILE_DIR) +
                                     "/ground_lidar_camera_imu_baro.yaml");
    EXPECT_TRUE(r.ok());
    Config c = *r.config;
    if (tweak) tweak(c);
    Extrinsics e;
    e.T_base_camera = Extrinsics::ForwardCamera();
    s = std::make_unique<SlamSystem>(c, e, SystemTuning{}, said);
  }
  /// The IMU's noise (m/s^2 and rad/s, 0: none), and from when it repeats its last sample.
  double imu_noise = 0.0;
  /// A 30 Hz vibration of this amplitude on the accelerometer's axes (m/s^2), the axes clipped at
  /// `imu_clip` and read in steps of `imu_quantum` (0: none).
  double imu_vibration = 0.0, imu_clip = 0.0, imu_quantum = 0.0;
  /// A vibration in the horizontal plane, of this force all the time (m/s^2).
  double imu_shake = 0.0;
  Timestamp imu_frozen_from = std::numeric_limits<Timestamp>::max();
  bool imu_rubbish = false;  ///< its samples are not finite
  std::mt19937 imu_rng{5};
  ImuSample imu_last;
  void imu_until(Timestamp until) {
    std::normal_distribution<double> n(0.0, 1.0);
    for (; last_imu + kImuDt <= until; last_imu += kImuDt) {
      ImuSample m;
      if (last_imu + kImuDt >= imu_frozen_from) {
        m = imu_last;
      } else {
        m.accel = Vector3d(0, 0, 9.80665);
        if (imu_noise > 0.0) {
          m.accel += imu_noise * Vector3d(n(imu_rng), n(imu_rng), n(imu_rng));
          m.gyro = 0.1 * imu_noise * Vector3d(n(imu_rng), n(imu_rng), n(imu_rng));
        }
        const double w = 2.0 * M_PI * 30.0 * static_cast<double>(last_imu + kImuDt) * 1e-9;
        m.accel += imu_vibration * Vector3d(std::sin(w), std::sin(w + 2.0 * M_PI / 3.0),
                                            std::sin(w + 4.0 * M_PI / 3.0));
        m.accel += imu_shake * Vector3d(std::cos(w), std::sin(w), 0.0);
        if (imu_clip > 0.0) m.accel = m.accel.cwiseMax(-imu_clip).cwiseMin(imu_clip);
        if (imu_quantum > 0.0)
          for (int i = 0; i < 3; ++i)
            m.accel[i] = imu_quantum * std::round(m.accel[i] / imu_quantum);
        imu_last = m;
      }
      m.stamp = last_imu + kImuDt;
      if (imu_rubbish) m.accel.x() = std::numeric_limits<double>::quiet_NaN();
      s->add_imu(m);
    }
  }
  /// A wheel odometry at 50 Hz along with the drive (`odom`), its poses moved by `odom_off` from
  /// `odom_off_from` on, until `odom_off_until` (stamps).
  bool odom = false;
  gtsam::Pose3 odom_off;
  Timestamp odom_off_from = std::numeric_limits<Timestamp>::max();
  Timestamp odom_off_until = std::numeric_limits<Timestamp>::max();
  void odom_until(Timestamp until, double x_at_until) {
    for (int k = 4; k >= 0; --k) {
      const Timestamp stamp = until - k * 20'000'000LL;
      const gtsam::Pose3 p(gtsam::Rot3(), gtsam::Point3(x_at_until - 0.5 * k * 0.02 - 2.0, 0, 0));
      s->add_odom({stamp, stamp >= odom_off_from && stamp < odom_off_until ? odom_off * p : p});
    }
  }
  void scans(int n) {
    for (int i = 0; i < n; ++i) {
      t += kScanDt;
      imu_until(t);
      if (odom) odom_until(t, x + 0.5 * kScanDt * 1e-9);
      if (baro) s->add_baro({t, 101325.0 * baro_unit});
      x += 0.5 * kScanDt * 1e-9;
      LidarScan sc;
      sc.stamp = t;
      sc.points = room({x, 5.0, 1.0});
      try {
        s->add_lidar(sc);
      } catch (const std::exception&) {
        ++exceptions;
      }
    }
  }
  /// Turns where it is, `deg` in all over `n` scans, the gyroscope reading it; the scans show the
  /// room leaning meanwhile, up to `lean_deg`, which the IMU does not feel (what a sparse start's
  /// registrations slide to).
  double yaw = 0.0;
  void turn(double deg, int n, double lean_deg = 0.0) {
    const double step = deg * M_PI / 180.0 / n;
    for (int i = 0; i < n; ++i) {
      t += kScanDt;
      for (; last_imu + kImuDt <= t; last_imu += kImuDt)
        s->add_imu(
            {last_imu + kImuDt, Vector3d(0, 0, 9.80665), Vector3d(0, 0, step * 1e9 / kScanDt)});
      if (baro) s->add_baro({t, 101325.0 * baro_unit});
      yaw += step;
      LidarScan sc;
      sc.stamp = t;
      const double lean = lean_deg * M_PI / 180.0 * (i + 1) / n;
      const Eigen::Matrix3f R =
          (Eigen::AngleAxisd(-lean, Vector3d::UnitY()) * Eigen::AngleAxisd(-yaw, Vector3d::UnitZ()))
              .toRotationMatrix()
              .cast<float>();
      for (const auto& p : room({x, 5.0, 1.0})) sc.points.push_back(R * p);
      s->add_lidar(sc);
    }
  }
  /// The pose, the keyframes and a map that can be finalized, as after a clean drive.
  void expect_like_clean(const Drive& clean) {
    EXPECT_EQ(exceptions, 0);
    const auto p = s->current_pose_odom();
    ASSERT_TRUE(p);
    EXPECT_TRUE(finite(*p));
    EXPECT_NEAR(p->x(), clean.s->current_pose_odom()->x(), 0.02);
    EXPECT_EQ(s->keyframes().size(), clean.s->keyframes().size());
    MapData m;
    EXPECT_NO_THROW(m = s->finalize());
    size_t kfs = 0;
    for (const auto& f : m.floors)
      for (const auto& k : f.keyframes) {
        ++kfs;
        EXPECT_TRUE(k.t.allFinite());
      }
    EXPECT_EQ(kfs, clean.s->keyframes().size());
  }
};

/// The clean drive every hostile one is compared with: 20 scans, then 25 more.
const Drive& clean_drive() {
  static Drive d = [] {
    Drive c;
    c.scans(45);
    return c;
  }();
  return d;
}

}  // namespace

/// The drive with a wheel odometry as the LiDAR's prior.
Drive with_odometry() {
  Drive d([](Config& c) {
    c.sensors.external_odometry.enabled = true;
    c.sensors.external_odometry.topic = "/odom";
    c.sensors.external_odometry.prior = OdometryPrior::True;
  });
  d.odom = true;
  return d;
}

// A ground robot whose recording starts in a turn: the turn leans its IMU's first vertical, which
// therefore bounded nothing for half a minute, and a Summit XL's LiDAR odometry leaned 5.5 deg in
// that time and drew a 1.6 m ramp on one floor. The vertical the start was levelled on, carried by
// the gyroscope, bounds it meanwhile (ADR-0273).
TEST(SlamSystemRobustness, AStartInATurnIsHeldLevel) {
  Drive d([](Config& c) { c.sensors.camera.enabled = false; });
  d.turn(100.0, 60, 5.0);  // 0.29 rad/s
  const auto p = d.s->current_pose_odom();
  ASSERT_TRUE(p);
  const double lean = std::acos(std::min(1.0, p->rotation().matrix()(2, 2))) * 180.0 / M_PI;
  EXPECT_LT(lean, 1.5);
}

// A wheel odometry that jumps 10 or 100 m, once (a spike) or for good (its driver restarted): the
// LiDAR took the jump as its prior and the pose moved by 0.055 times it, nothing said (re-audit
// CIERRE-03). Now the spike is dropped, the reset re-anchored, and both counted.
TEST(SlamSystemRobustness, AnOdometryThatJumpsMovesNothing) {
  Drive clean = with_odometry();
  clean.scans(45);
  for (const double jump : {10.0, 100.0})
    for (const bool reset : {false, true}) {
      Drive d = with_odometry();
      d.odom_off = gtsam::Pose3(gtsam::Rot3::Yaw(reset ? 0.5 : 0.0), gtsam::Point3(jump, 0, 0));
      d.odom_off_from = kT0 + 20 * kScanDt + 1;
      d.odom_off_until =
          reset ? std::numeric_limits<Timestamp>::max() : d.odom_off_from + 20'000'000;
      d.scans(45);
      EXPECT_GT(d.s->input_rejections().odom_jump, 0u) << jump << (reset ? " reset" : " spike");
      EXPECT_NEAR(d.s->current_pose_odom()->x(), clean.s->current_pose_odom()->x(), 0.02)
          << jump << (reset ? " reset" : " spike");
    }
}

// A noise-free IMU (the harness's: gravity and nothing else) repeats itself for the whole drive and
// is never taken for a frozen one; a noisy one that freezes is (ADR-0186).
TEST(SlamSystemRobustness, OnlyANoisyImuThatRepeatsItselfIsFrozen) {
  Drive still;
  still.scans(45);
  EXPECT_EQ(still.s->input_rejections().imu_frozen, 0u);
  Drive noisy;
  noisy.imu_noise = 0.02;
  noisy.scans(20);
  noisy.imu_frozen_from = noisy.t;
  noisy.scans(10);  // a second frozen
  noisy.imu_frozen_from = std::numeric_limits<Timestamp>::max();
  noisy.scans(15);
  // 200 repeats of one sample; the first nine taken before the run is long enough to tell.
  EXPECT_EQ(noisy.s->input_rejections().imu_frozen, 191u);
  EXPECT_EQ(noisy.exceptions, 0);
}

// An accelerometer past its range (a +-11 m/s^2 one under a 3 m/s^2 vibration) reads its full scale
// over and over, never more: those samples are not read (re-audit FUS-22, ADR-0187). A quantized
// one whose vibration peaks below its range does not read its largest value that often, its noise
// spreads it: it is not judged so; nor is an IMU at rest, which reads gravity alone.
TEST(SlamSystemRobustness, OnlyAnAccelerometerAtItsFullScaleIsSaturated) {
  Drive clipped;
  clipped.imu_noise = 0.02;
  clipped.imu_vibration = 3.0;
  clipped.imu_clip = 11.0;
  clipped.imu_quantum = 0.01;
  clipped.scans(45);
  // Only the z axis reaches it: 9.81 + 3 sin is past 11 m/s^2 37 % of the time, 333 of the 900
  // samples, less the first ten, which told the full scale.
  const size_t n = clipped.s->input_rejections().imu_saturated;
  EXPECT_GT(n, 200u);
  EXPECT_LT(n, 400u);
  EXPECT_EQ(clipped.exceptions, 0);
  Drive peaks;
  peaks.imu_noise = 0.02;
  peaks.imu_vibration = 3.0;
  peaks.imu_quantum = 0.01;
  peaks.scans(45);
  EXPECT_EQ(peaks.s->input_rejections().imu_saturated, 0u);
  Drive still;
  still.imu_noise = 0.02;
  still.imu_quantum = 0.01;
  still.scans(45);
  EXPECT_EQ(still.s->input_rejections().imu_saturated, 0u);
}

// At its full scale most of the time the accelerometer watches for no floor change, and says so
// once, and once more as it is back in its range; a burst of half a second leaves it in use
// (ADR-0244).
TEST(SlamSystemRobustness, AnAccelerometerAtItsFullScaleMostOfTheTimeIsNoHeightSensor) {
  const std::string blind = "at its full scale most of the time", back = "accelerometer is back";
  Drive d;
  d.imu_noise = 0.02;
  d.imu_clip = 11.0;
  d.scans(20);
  d.imu_vibration = 3.0;
  d.scans(5);
  d.imu_vibration = 0.0;
  d.scans(25);
  EXPECT_GT(d.s->input_rejections().imu_saturated, 10u);
  EXPECT_EQ(d.said->count(blind), 0u);
  d.imu_vibration = 3.0;
  d.scans(30);
  EXPECT_EQ(d.said->count(blind), 1u);
  EXPECT_EQ(d.said->count(back), 0u);
  d.imu_vibration = 0.0;
  d.scans(30);
  EXPECT_EQ(d.said->count(blind), 1u);
  EXPECT_EQ(d.said->count(back), 1u);
  EXPECT_EQ(d.exceptions, 0);
}

// One wheel pose stamped in the future loses that pose, not every one after it until the clock gets
// there; and the same clock set back goes on from the second one (ADR-0212).
TEST(SlamSystemRobustness, AWheelPoseOfTheFutureLosesThatOneAlone) {
  Drive d;
  d.odom = true;
  d.scans(10);
  d.s->add_odom({d.t + 3'600'000'000'000LL, gtsam::Pose3()});
  EXPECT_EQ(d.s->input_rejections().odom_stamp, 1u);
  d.scans(10);
  EXPECT_EQ(d.s->input_rejections().odom_stamp, 1u);
  EXPECT_EQ(d.exceptions, 0);
}

// A horizontal vibration of 0.9 g leaves no sample near gravity: said once, and once more when it
// is found (ADR-0269). One of a third of g is nothing to say, nor is a short one.
TEST(SlamSystemRobustness, AnImuThatShowsNoGravityIsSaid) {
  const std::string none = "no gravity in its force", back = "its gravity was found";
  Drive d;
  d.imu_shake = 8.5;
  d.scans(30);
  EXPECT_EQ(d.said->count(none), 0u);
  d.scans(60);
  EXPECT_EQ(d.said->count(none), 1u);
  EXPECT_EQ(d.said->count(back), 0u);
  d.imu_shake = 0.0;
  d.scans(20);
  EXPECT_EQ(d.said->count(back), 1u);
  EXPECT_EQ(d.exceptions, 0);
  Drive mild;
  mild.imu_shake = 3.0;
  mild.scans(90);
  EXPECT_EQ(mild.said->count(none), 0u);
}

// One IMU sample stamped ahead loses that one alone, and the gyroscope's turn goes on: before, it
// read none until the clock got there, and a corner turned meanwhile stayed 90 deg off in the
// LiDAR's map (re-audit FUS-13, ADR-0268).
TEST(SlamSystemRobustness, AnImuSampleOfTheFutureLosesThatOneAlone) {
  Drive clean, d;
  for (Drive* w : {&clean, &d}) w->scans(15);
  ImuSample ahead;
  ahead.stamp = d.t + 5'000'000'000LL;
  ahead.accel = Vector3d(0, 0, 9.80665);
  d.s->add_imu(ahead);
  EXPECT_EQ(d.s->input_rejections().imu_stamp, 1u);
  for (Drive* w : {&clean, &d}) {
    w->turn(90.0, 10);
    w->turn(0.0, 10);
  }
  EXPECT_EQ(d.s->input_rejections().imu_stamp, 1u);
  ASSERT_TRUE(clean.s->current_pose_odom() && d.s->current_pose_odom());
  EXPECT_NEAR(clean.s->current_pose_odom()->rotation().yaw(), M_PI / 2, 0.02);
  EXPECT_NEAR(d.s->current_pose_odom()->rotation().yaw(), M_PI / 2, 0.02);
}

// The machine's clock set back a minute, with every sensor: the gyroscope's turn is read by the new
// time, not only once it gets to the old one (ADR-0268).
TEST(SlamSystemRobustness, AnImuWhoseClockIsSetBackGoesOn) {
  Drive d;
  d.scans(15);
  d.t -= 60'000'000'000LL;
  d.last_imu = d.t;
  d.scans(5);
  EXPECT_LE(d.s->input_rejections().imu_stamp, 1u);
  d.turn(90.0, 3);
  d.turn(0.0, 10);
  EXPECT_EQ(d.exceptions, 0);
  EXPECT_NEAR(d.s->current_pose_odom()->rotation().yaw(), M_PI / 2, 0.02);
}

// A scan or a pressure stamped ahead loses that one, and the drive ends as a clean one.
TEST(SlamSystemRobustness, AScanOrAPressureOfTheFutureChangesNothing) {
  for (const bool scan : {true, false}) {
    SCOPED_TRACE(scan ? "scan" : "pressure");
    Drive d;
    d.scans(20);
    const Timestamp ahead = d.t + 5'000'000'000LL;
    if (scan) {
      LidarScan sc;
      sc.stamp = ahead;
      sc.points = room({d.x, 5.0, 1.0});
      d.s->add_lidar(sc);
    } else {
      d.s->add_baro({ahead, 101325.0});
    }
    d.scans(25);
    EXPECT_EQ(scan ? d.s->input_rejections().lidar_stamp : d.s->input_rejections().baro_stamp, 1u);
    d.expect_like_clean(clean_drive());
  }
}

// A wheel odometry's quaternion a little off its norm is normalized, one that is no rotation is
// refused, and so is a position farther than any place on the Earth (re-audit MAT-07).
TEST(InputChecks, APoseIsARotationAndAPlaceOnTheEarth) {
  const double c = std::cos(M_PI / 4), s = std::sin(M_PI / 4);
  for (const double n : {0.95, 1.0, 1.05}) {
    const gtsam::Pose3 p = pose_from(n * c, 0, 0, n * s, {1, 2, 3});
    EXPECT_TRUE(valid_pose(p)) << n;
    EXPECT_NEAR(p.rotation().yaw(), M_PI / 2, 1e-12) << n;
    EXPECT_NEAR(p.rotation().matrix().determinant(), 1.0, 1e-12) << n;
  }
  for (const double n : {0.0, 0.707, 1.5, kNaN})
    EXPECT_FALSE(valid_pose(pose_from(n * c, 0, 0, n * s, {1, 2, 3}))) << n;
  EXPECT_TRUE(valid_pose(pose_from(1, 0, 0, 0, {4.5e6, 6e6, 100})));  // UTM
  EXPECT_FALSE(valid_pose(pose_from(1, 0, 0, 0, {1e300, 0, 0})));
  gtsam::Matrix3 half = gtsam::Matrix3::Identity() * 0.5;
  EXPECT_FALSE(valid_pose(gtsam::Pose3(gtsam::Rot3(half), gtsam::Point3(0, 0, 0))));
}

// One NaN IMU sample: before, the mounting was learned from it and the pose stayed NaN for good
// (keyframes stopped at 4 of 8), with the floor state still "on_floor".
TEST(SlamSystemRobustness, ANanImuSampleIsDropped) {
  Drive d;
  d.scans(20);
  ImuSample m;
  m.stamp = d.t + 1000;
  m.accel = Vector3d(kNaN, 0, 9.8);
  m.gyro = Vector3d(0, 0, kNaN);
  d.s->add_imu(m);
  d.scans(25);
  d.expect_like_clean(clean_drive());
}

// An IMU sample far beyond any sensor's range is dropped as well (in a Debug build the audit saw it
// turn the learned mounting upside down).
TEST(SlamSystemRobustness, AnImpossibleImuSampleIsDropped) {
  Drive d;
  d.scans(20);
  ImuSample m;
  m.stamp = d.t + 1000;
  m.accel = Vector3d(1e300, 0, 9.8);
  m.gyro = Vector3d(0, 0, 1e300);
  d.s->add_imu(m);
  d.scans(25);
  d.expect_like_clean(clean_drive());
}

// An hour of IMU with no frame to take it: in `mode: single` the samples were kept for the floor
// manager, which never took them (39 MB an hour, audit ROB-09); with floors, a sensor down for that
// long kept them all.
TEST(SlamSystemRobustness, AnHourOfImuDoesNotPileUp) {
  for (const bool floors : {false, true}) {
    SCOPED_TRACE(floors ? "floors" : "single");
    Drive d([&](Config& c) {
      c.multifloor.mode = floors ? LevelMode::Floors : LevelMode::Single;
      c.multifloor.enabled = floors;
    });
    d.baro = false;
    d.scans(20);
    const size_t before = mallinfo2().uordblks;
    d.imu_until(d.t + 3600LL * 1'000'000'000);
    const double grown_mb = (static_cast<double>(mallinfo2().uordblks) - before) / 1e6;
    // 720 000 samples of 56 bytes are 40 MB; ten minutes of them, 7 MB.
    EXPECT_LT(grown_mb, floors ? 12.0 : 2.0);
  }
}

// A barometer that reads NaN, 0 Pa or a negative pressure: before, the height was NaN for the rest
// of the session, every keyframe after it threw and so did `finalize` (no map at all).
TEST(SlamSystemRobustness, ImpossiblePressuresAreDropped) {
  for (double bad : {kNaN, 0.0, -5.0}) {
    for (int samples : {1, 20}) {
      SCOPED_TRACE(std::to_string(bad) + " x" + std::to_string(samples));
      Drive d;
      d.scans(20);
      for (int i = 0; i < samples; ++i) d.s->add_baro({d.t + 1000 + i, bad});
      d.scans(25);
      ASSERT_TRUE(d.s->baro_height());
      EXPECT_TRUE(std::isfinite(*d.s->baro_height()));
      d.expect_like_clean(clean_drive());
    }
  }
}

// A barometer publishing hPa, or the ZED 2's unit: its samples are read, not refused (before, all
// were, and the barometer was lost; ADR-0100), and the keyframes have its heights.
TEST(SlamSystemRobustness, ABarometerInAnotherUnitIsRead) {
  for (double unit : {0.01, 1e-4}) {
    SCOPED_TRACE(unit);
    Drive d;
    d.baro_unit = unit;
    d.scans(45);
    EXPECT_EQ(d.s->input_rejections().baro_invalid, 0u);
    ASSERT_TRUE(d.s->baro_height());
    EXPECT_NEAR(*d.s->baro_height(), 0.0, 1e-6);
    size_t with = 0;
    for (const KeyframeInfo& k : d.s->keyframes())
      with += d.s->backend().keyframe(k.id).baro_height.has_value();
    EXPECT_EQ(with, d.s->keyframes().size());
    d.expect_like_clean(clean_drive());
  }
}

// The cause of each refusal is counted: a NaN IMU sample and a barometer reading of 0 Pa.
TEST(SlamSystemRobustness, RefusedSamplesAreCountedByCause) {
  Drive d;
  d.scans(20);
  ImuSample m;
  m.stamp = d.t + 1000;
  m.accel = Vector3d(kNaN, 0, 9.8);
  d.s->add_imu(m);
  d.s->add_baro({d.t + 1000, 0.0});
  d.s->add_baro_reference({d.t + 1000, kNaN});
  d.scans(5);
  const InputRejections& r = d.s->input_rejections();
  EXPECT_EQ(r.imu_invalid, 1u);
  EXPECT_EQ(r.baro_invalid, 2u);
  EXPECT_EQ(r.total(), 3u);
}

// An image shorter than the size it gives: before, the depth lookups read past it (heap overflow
// under AddressSanitizer, audit ROB-17); now the frame is dropped.
TEST(SlamSystemRobustness, ACameraFrameWhoseSizesDoNotMatchIsDropped) {
  Drive d;
  d.scans(20);
  RgbdFrame fr;
  fr.stamp = d.t + 1000;
  fr.K = {300.0, 300.0, 160, 120, 320, 240};
  fr.depth.width = 320;
  fr.depth.height = 240;
  fr.depth.meters.assign(100, 2.0f);
  fr.rgb.width = 320;
  fr.rgb.height = 240;
  fr.rgb.data.assign(10, 128);
  d.s->add_rgbd(fr);
  d.scans(25);
  EXPECT_EQ(d.s->input_rejections().rgbd_invalid, 1u);
  d.expect_like_clean(clean_drive());
}

// Repeated and backward stamps: 50 IMU samples at the last sample's stamp and 50 from 50 ms
// before it, a scan given twice.
TEST(SlamSystemRobustness, StampsThatDoNotAdvanceAreDropped) {
  Drive d;
  d.scans(20);
  for (Timestamp back : {Timestamp{0}, Timestamp{50'000'000}}) {
    ImuSample m;
    m.stamp = d.last_imu - back;
    m.accel = Vector3d(0, 0, 9.8);
    m.gyro = Vector3d(0, 0, 3.0);
    for (int i = 0; i < 50; ++i) d.s->add_imu(m);
  }
  LidarScan sc;
  sc.stamp = d.t;
  sc.points = room({d.x, 5.0, 1.0});
  d.s->add_lidar(sc);
  d.scans(25);
  EXPECT_EQ(d.s->input_rejections().imu_stamp, 100u);
  EXPECT_EQ(d.s->input_rejections().lidar_stamp, 1u);
  d.expect_like_clean(clean_drive());
}

// Points that are not finite are taken out of the scan, the rest of it is used.
TEST(SlamSystemRobustness, NonFiniteLidarPointsAreTakenOut) {
  Drive d;
  d.scans(20);
  LidarScan sc;
  sc.stamp = d.t + kScanDt / 2;
  sc.points = room({d.x, 5.0, 1.0});
  size_t bad = 0;
  for (size_t i = 0; i < sc.points.size(); i += 10, ++bad)
    sc.points[i].x() = i % 20 ? std::numeric_limits<float>::infinity() : NAN;
  d.s->add_lidar(sc);
  d.scans(25);
  EXPECT_EQ(d.s->input_rejections().lidar_points, bad);
  d.expect_like_clean(clean_drive());
}

// A barometer that stops: its last height is not given to the keyframes made more than 2 s after
// it (before, it was given to all of them, a floor change after it unseen and contradicted).
TEST(SlamSystemRobustness, ABarometerThatStopsLeavesNoHeightOnLaterKeyframes) {
  Drive d;
  d.scans(20);
  const Timestamp stopped = d.t;
  d.baro = false;
  d.scans(30);
  const Backend& be = d.s->backend();
  size_t with = 0, stale = 0;
  for (const KeyframeInfo& k : d.s->keyframes()) {
    const bool has = be.keyframe(k.id).baro_height.has_value();
    if (k.stamp <= stopped) with += has;
    if (k.stamp > stopped + 2'100'000'000) stale += has;
  }
  EXPECT_GT(with, 0u);
  EXPECT_EQ(stale, 0u);
}

// Invalid readings are missing ones, also where they arrive on time: the sensor is said to be
// silent, and nothing it would have seen is taken for not having happened (audit FUS-03).
TEST(SlamSystemRobustness, AHeightSensorThatSendsOnlyRubbishIsSilent) {
  Drive d;
  d.scans(20);
  d.baro_unit = std::numeric_limits<double>::quiet_NaN();
  d.scans(30);
  EXPECT_EQ(d.said->count("barometer: no data for"), 1u);
  d.baro_unit = 1.0;
  d.scans(5);
  EXPECT_EQ(d.said->count("barometer: data again"), 1u);
  EXPECT_EQ(d.s->input_rejections().baro_invalid, 30u);

  d.imu_rubbish = true;
  d.scans(30);
  EXPECT_EQ(d.said->count("IMU: no data for"), 1u);
  d.imu_rubbish = false;
  d.scans(5);
  EXPECT_EQ(d.said->count("IMU: data again"), 1u);
}

// A noisy barometer that repeats one value is frozen (audit MULTI-03); one that always did is not.
TEST(SlamSystemRobustness, OnlyANoisyBarometerThatRepeatsItselfIsFrozen) {
  Drive constant;
  constant.scans(60);
  EXPECT_EQ(constant.said->count("frozen"), 0u);
  Drive d;
  for (int i = 0; i < 110; ++i) {
    d.baro_unit = 1.0 + 1e-6 * (i % 7);
    d.scans(1);
  }
  d.scans(50);
  EXPECT_EQ(d.said->count("(a frozen driver)"), 1u);
  EXPECT_EQ(d.said->count("barometer: no data for"), 1u);
  d.baro_unit = 1.0;
  d.scans(5);
  EXPECT_EQ(d.said->count("its pressure changes again"), 1u);
}

// A keyframe whose pose is not finite, and one the graph refuses, leave no trace in the backend:
// not registered, no floor graph made for it, and the next keyframe goes in.
TEST(BackendRobustness, AKeyframeTheGraphRefusesLeavesNoTrace) {
  BackendConfig cfg;
  cfg.degraded_scale = 1e300;  // a degraded step's weight underflows: the solver cannot place it
  Backend be(cfg);
  KeyframeInput k;
  k.id = 0;
  k.floor = 0;
  k.T_odom_base = gtsam::Pose3(gtsam::Rot3(), Vector3d(kNaN, 0, 0));
  EXPECT_FALSE(be.add_keyframe(k, std::nullopt, {}, std::nullopt).ok());
  EXPECT_FALSE(be.has_keyframe(0));
  EXPECT_TRUE(be.floors().empty());
  k.T_odom_base = gtsam::Pose3();
  ASSERT_TRUE(be.add_keyframe(k, std::nullopt, {}, std::nullopt).ok());
  KeyframeInput n = k;
  n.id = 1;
  n.stamp = kScanDt;
  n.T_odom_base = gtsam::Pose3(gtsam::Rot3(), Vector3d(1, 0, 0));
  n.tracking = TrackingState::Degraded;
  EXPECT_FALSE(be.add_keyframe(n, 0, k.T_odom_base.between(n.T_odom_base), std::nullopt).ok());
  EXPECT_FALSE(be.has_keyframe(1));
  EXPECT_EQ(be.keyframe_ids().size(), 1u);
  n.tracking = TrackingState::Good;
  EXPECT_TRUE(be.add_keyframe(n, 0, k.T_odom_base.between(n.T_odom_base), std::nullopt).ok());
  be.optimize_all();
  EXPECT_NEAR(be.pose_odom(1).x(), 1.0, 1e-6);
}

// Keyframes taken from a transition onto a floor, one at a time: one the graph refuses stays a
// transit keyframe, on no floor, and the others go on, linked across it (by odometry within a
// session, weakly across a restart). A gravity prior or a loop the graph cannot take is dropped,
// and the floor goes on.
TEST(BackendRobustness, ATransitKeyframeTheGraphRefusesStaysOnNoFloor) {
  BackendConfig cfg;
  cfg.degraded_scale = 1e300;  // a degraded step's weight underflows: the solver cannot place it
  Backend be(cfg);
  const auto kf = [](KeyframeId id, FloorId floor, SessionId session, double x, bool degraded) {
    KeyframeInput k;
    k.id = id;
    k.stamp = static_cast<Timestamp>(id) * kScanDt;
    k.floor = floor;
    k.session = session;
    k.T_odom_base = gtsam::Pose3(gtsam::Rot3(), Vector3d(x, 0, 0));
    if (degraded) k.tracking = TrackingState::Degraded;
    return k;
  };
  KeyframeInput first = kf(0, 0, 0, 0.0, false);
  first.up_body =
      Vector3d::Zero();  // an up that is no direction: the prior is dropped, not the keyframe
  ASSERT_TRUE(be.add_keyframe(first, std::nullopt, {}, std::nullopt).ok());
  // Forward from keyframe 0: 1 refused (degraded, by odometry), 2 after a restart, 3 a restart
  // more.
  for (const auto& k :
       {kf(1, -1, 0, 1.0, true), kf(2, -1, 1, 2.0, false), kf(3, -1, 2, 3.0, false)})
    ASSERT_TRUE(be.add_keyframe(k, std::nullopt, {}, std::nullopt).ok());
  ASSERT_TRUE(be.promote_to_floor({1, 2, 3}, 0, KeyframeId{0}, /*bridge_is_odometry=*/true).ok());
  EXPECT_EQ(be.floor_of(1), kUnassignedFloor);
  EXPECT_EQ(be.floor_of(2), 0);
  EXPECT_EQ(be.floor_of(3), 0);
  // Backwards from keyframe 3: 5 refused (degraded, same session as 3), 4 from an earlier session.
  for (const auto& k : {kf(4, -1, 1, 2.4, false), kf(5, -1, 2, 2.7, true)})
    ASSERT_TRUE(be.add_keyframe(k, std::nullopt, {}, std::nullopt).ok());
  EXPECT_FALSE(be.promote_transit_before({99}, 0, 3).ok());  // a keyframe the backend never had
  ASSERT_TRUE(be.promote_transit_before({4, 5}, 0, 3).ok());
  EXPECT_EQ(be.floor_of(5), kUnassignedFloor);
  EXPECT_EQ(be.floor_of(4), 0);
  // A gravity prior on a keyframe on no floor, or with no direction, and a loop to no keyframe.
  be.add_gravity(1, Vector3d::UnitZ(), 0.01);
  be.add_gravity(2, Vector3d::Zero(), 0.01);
  EXPECT_FALSE(be.add_loop(0, 99, gtsam::Pose3()).ok());
  be.optimize_all();
  for (KeyframeId id : {0, 2, 3, 4}) EXPECT_TRUE(be.pose_odom(id).matrix().allFinite()) << id;
  EXPECT_NEAR(be.pose_odom(3).x(), 3.0, 1e-6);
}

// ---------------- The checks themselves ----------------

TEST(InputChecks, ImuSamplesWithinWhatASensorCanMeasure) {
  ImuSample m;
  m.accel = Vector3d(0, 0, 9.8);
  m.gyro = Vector3d(0, 0, 1);
  EXPECT_TRUE(valid_imu(m));
  m.accel.x() = 999;  // a crash: 100 g
  EXPECT_TRUE(valid_imu(m));
  m.accel.x() = 1001;
  EXPECT_FALSE(valid_imu(m));
  m.accel.x() = 0;
  m.gyro.z() = 101;
  EXPECT_FALSE(valid_imu(m));
  m.gyro.z() = kNaN;
  EXPECT_FALSE(valid_imu(m));
}

TEST(InputChecks, APressureInADecimalUnitHasThePowerOfTenToPascals) {
  EXPECT_EQ(pressure_unit_scale(101325.0), 1.0);
  EXPECT_EQ(pressure_unit_scale(1013.25), 100.0);
  EXPECT_EQ(pressure_unit_scale(101.325), 1000.0);
  EXPECT_EQ(pressure_unit_scale(9.4812), 1e4);  // the ZED 2's barometer
  for (double bad : {0.0, -101325.0, kNaN, kInf}) EXPECT_FALSE(pressure_unit_scale(bad)) << bad;
  EXPECT_FALSE(pressure_unit_scale(2.0));  // 20 or 200 kPa: no power of ten is a pressure
}

TEST(InputChecks, PressuresWithinWhatABarometerCanRead) {
  EXPECT_TRUE(plausible_pressure(101325.0));
  EXPECT_TRUE(plausible_pressure(kMinPressurePa));
  EXPECT_FALSE(plausible_pressure(1013.25));  // hPa
  EXPECT_FALSE(plausible_pressure(0.0));
  EXPECT_FALSE(plausible_pressure(-5.0));
  EXPECT_FALSE(plausible_pressure(kInf));
}

// A sweep's per-point times in every convention drivers use (audit FUS-10): before, a float field
// was taken as seconds and an integer one as nanoseconds, always from the message's stamp; a float
// in nanoseconds gave offsets of 10^8 s, and a sweep stamped at its end was placed a sweep late.
TEST(InputChecks, PerPointTimesInEveryDriversConvention) {
  const Timestamp stamp = 1'733'900'000'123'456'789;
  const auto ramp = [](double from, double to, int n = 101) {
    std::vector<double> v;
    for (int i = 0; i < n; ++i) v.push_back(from + (to - from) * i / (n - 1));
    return v;
  };
  const auto check = [&](const SweepTimes& s, Timestamp start, double unit, bool absolute,
                         Timestamp tolerance = 0) {
    EXPECT_TRUE(s.problem.empty()) << s.problem;
    EXPECT_NEAR(static_cast<double>(s.start - start), 0.0, static_cast<double>(tolerance));
    EXPECT_EQ(s.unit_s, unit);
    EXPECT_EQ(s.absolute, absolute);
    ASSERT_EQ(s.offsets_s.size(), 101u);
    EXPECT_FLOAT_EQ(s.offsets_s.front(), 0.0f);
    EXPECT_NEAR(s.offsets_s.back(), 0.1, 1e-6);
  };
  {
    SCOPED_TRACE("integer nanoseconds from the stamp (Ouster)");
    check(sweep_times(ramp(0, 1e8), true, stamp), stamp, 1e-9, false);
  }
  {
    SCOPED_TRACE("float seconds up to the stamp: a sweep stamped at its end");
    check(sweep_times(ramp(-0.1, 0), false, stamp), stamp - 100'000'000, 1.0, false);
  }
  {
    SCOPED_TRACE("float seconds on the clock (Hesai, RoboSense)");
    const double s0 = 1e-9 * static_cast<double>(stamp);
    check(sweep_times(ramp(s0, s0 + 0.1), false, stamp), stamp, 1.0, true, 1000);
  }
  {
    SCOPED_TRACE("float nanoseconds on the clock (Livox)");
    const double n0 = static_cast<double>(stamp);
    check(sweep_times(ramp(n0, n0 + 1e8), false, stamp), stamp, 1e-9, true, 1000);
  }
  {
    SCOPED_TRACE("float nanoseconds on a simulation's clock (1000 s), a sweep from the stamp");
    const Timestamp sim = 1'000'000'000'000;
    const double n0 = static_cast<double>(sim);
    check(sweep_times(ramp(n0, n0 + 1e8), false, sim), sim, 1e-9, true, 1000);
  }
  {
    SCOPED_TRACE("float microseconds from the stamp");
    check(sweep_times(ramp(0, 1e5), false, stamp), stamp, 1e-6, false);
  }
  EXPECT_TRUE(sweep_times({}, false, stamp).offsets_s.empty());
  EXPECT_EQ(sweep_times({}, false, stamp).start, stamp);
  const std::vector<double> flat(10, 0.0);  // every point at once: no deskew to do
  EXPECT_TRUE(sweep_times(flat, false, stamp).problem.empty());
  // What no convention makes a sweep: said, and the times left unused (no deskew).
  const auto unused = [&](const SweepTimes& s, const char* why) {
    EXPECT_NE(s.problem.find(why), std::string::npos) << s.problem;
    EXPECT_TRUE(s.offsets_s.empty());
    EXPECT_EQ(s.start, stamp);
  };
  unused(sweep_times(ramp(0, 50), false, stamp), "in no unit");
  const double off = 1e-9 * static_cast<double>(stamp) + 5.0;
  unused(sweep_times(ramp(off, off + 0.1), false, stamp), "on a clock 5.000 s away");
  unused(sweep_times(ramp(2.0, 2.1), false, stamp), "more than a sweep");
  std::vector<double> nan = ramp(0, 0.1);
  nan[3] = kNaN;
  unused(sweep_times(nan, false, stamp), "not a finite number");
}

TEST(InputChecks, CameraFramesOfTheSizeTheySay) {
  RgbdFrame f;
  EXPECT_TRUE(valid_rgbd(f));  // empty: keypoints only
  f.depth.width = 4;
  f.depth.height = 2;
  f.depth.meters.assign(8, 1.0f);
  f.rgb.width = 4;
  f.rgb.height = 2;
  f.rgb.data.assign(24, 0);
  EXPECT_TRUE(valid_rgbd(f));
  f.rgb.data.pop_back();
  EXPECT_FALSE(valid_rgbd(f));
  f.rgb.data.push_back(0);
  f.depth.height = -2;
  EXPECT_FALSE(valid_rgbd(f));
  f.depth.height = 2;
  f.K.fx = kNaN;
  EXPECT_FALSE(valid_rgbd(f));
  f.K.fx = 300;
  f.keypoints.push_back({});
  EXPECT_TRUE(valid_rgbd(f));
  f.keypoints.back().v = NAN;
  EXPECT_FALSE(valid_rgbd(f));
}

TEST(InputChecks, NonFinitePointsLeaveWithTheirTimeOffsets) {
  LidarScan s;
  s.points = {{1, 0, 0}, {NAN, 0, 0}, {2, 0, 0}, {0, INFINITY, 0}, {3, 0, 0}};
  s.time_offsets_s = {0.0f, 0.1f, 0.2f, 0.3f, 0.4f};
  s.intensities = {10.0f, 11.0f, 12.0f, 13.0f, 14.0f};  // and their intensities (ADR-0193)
  EXPECT_EQ(drop_nonfinite_points(s), 2u);
  ASSERT_EQ(s.points.size(), 3u);
  ASSERT_EQ(s.time_offsets_s.size(), 3u);
  EXPECT_FLOAT_EQ(s.points[2].x(), 3.0f);
  EXPECT_FLOAT_EQ(s.time_offsets_s[1], 0.2f);
  EXPECT_EQ(s.intensities, (std::vector<float>{10.0f, 12.0f, 14.0f}));
  // Offsets that are not one per point are left as they are.
  s.points.push_back({NAN, 0, 0});
  s.time_offsets_s = {0.5f};
  EXPECT_EQ(drop_nonfinite_points(s), 1u);
  EXPECT_EQ(s.time_offsets_s.size(), 1u);
}

TEST(FloorGraphRobustness, ANanKeyframeOrStepIsAnError) {
  Chain c;
  c.clean(0, 2);
  EXPECT_FALSE(c.g.add_keyframe(3, kT0, 0, gtsam::Pose3(gtsam::Rot3(), Vector3d(kNaN, 0, 0)), 2,
                                gtsam::Pose3(), 1.0, std::nullopt)
                   .ok());
  EXPECT_FALSE(c.g.add_keyframe(3, kT0, 0, gtsam::Pose3(), 2,
                                gtsam::Pose3(gtsam::Rot3(), Vector3d(kNaN, 0, 0)), 1.0,
                                std::nullopt)
                   .ok());
  EXPECT_FALSE(
      c.g.add_keyframe(3, kT0, 0, gtsam::Pose3(), 2, gtsam::Pose3(), kNaN, std::nullopt).ok());
  EXPECT_FALSE(c.g.add_keyframe(2, kT0, 0, gtsam::Pose3(), 1, gtsam::Pose3(), 1.0, std::nullopt)
                   .ok());  // already there
  EXPECT_FALSE(c.g.add_gravity(2, Vector3d::Zero(), 0.01).ok());
  EXPECT_FALSE(c.g.add_plane(2, Vector3d(kNaN, 0, 1)).ok());
  EXPECT_TRUE(c.g.add_gravity(2, Vector3d(0, 0, 2), 0.01).ok());
  EXPECT_TRUE(c.g.optimize_batch().ok());
  EXPECT_EQ(c.nonfinite(), 0u);
}

namespace {

/// A wheel odometry at 50 Hz: straight along x at `speed`, turning at `rate` (rad/s), each pose
/// moved by `off` (the odometry's own frame) from `jump_at` s on, until `back_at` s.
std::vector<OdomMeasurement> odometry(double seconds, double speed, double rate,
                                      const gtsam::Pose3& off = gtsam::Pose3(),
                                      double jump_at = 1e9, double back_at = 1e9) {
  std::vector<OdomMeasurement> out;
  double x = 0, y = 0, yaw = 0;
  for (int i = 0; i * 0.02 <= seconds; ++i) {
    const double t = i * 0.02;
    const gtsam::Pose3 p(gtsam::Rot3::Yaw(yaw), gtsam::Point3(x, y, 0));
    out.push_back({kT0 + static_cast<Timestamp>(i) * 20'000'000LL,
                   t >= jump_at && t < back_at ? off * p : p});
    x += speed * std::cos(yaw) * 0.02;
    y += speed * std::sin(yaw) * 0.02;
    yaw += rate * 0.02;
  }
  return out;
}

/// What the gate keeps of `in`: the poses and how many were held.
std::vector<OdomMeasurement> through_gate(const std::vector<OdomMeasurement>& in,
                                          size_t* held = nullptr,
                                          OdomJumpGate* gate_out = nullptr) {
  OdomJumpGate local;
  OdomJumpGate& g = gate_out ? *gate_out : local;
  std::vector<OdomMeasurement> out;
  for (const auto& m : in) {
    for (const auto& k : g.update(m)) out.push_back(k);
    if (held && g.last_outcome() == OdomJumpGate::Outcome::Held) ++*held;
  }
  return out;
}

}  // namespace

// A car at 15 m/s braking at two g, a robot turning on the spot at 2 rad/s, and an odometry with
// 1 cm of noise: none of it is a jump.
TEST(OdomJumpGate, NoRealMotionIsAJump) {
  for (const auto& in : {odometry(5, 15.0, 0.0), odometry(5, 0.0, 2.0), odometry(5, 1.0, 0.3)}) {
    size_t held = 0;
    const auto out = through_gate(in, &held);
    EXPECT_EQ(held, 0u);
    ASSERT_EQ(out.size(), in.size());
    for (size_t i = 0; i < in.size(); ++i)
      EXPECT_LT((out[i].pose.translation() - in[i].pose.translation()).norm(), 1e-9);
  }
  auto braking = odometry(3, 15.0, 0.0);
  for (size_t i = 50; i < braking.size(); ++i) {
    const double t = (i - 50) * 0.02;  // 2 s at -7.5 m/s^2 from 15 m/s
    braking[i].pose =
        gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(15.0 + 15.0 * t - 3.75 * t * t, 0, 0));
  }
  size_t held = 0;
  EXPECT_EQ(through_gate(braking, &held).size(), braking.size());
  EXPECT_EQ(held, 0u);
  std::mt19937 rng(3);
  std::normal_distribution<double> n(0.0, 0.01);
  auto noisy = odometry(5, 1.0, 0.0);
  for (auto& m : noisy)
    m.pose = gtsam::Pose3(m.pose.rotation(), m.pose.translation() + Vector3d(n(rng), n(rng), 0));
  held = 0;
  through_gate(noisy, &held);
  EXPECT_EQ(held, 0u);
}

// One pose 10 m off (CIERRE-03): held, and dropped when the odometry is back on its track.
TEST(OdomJumpGate, ASpikeIsDropped) {
  const auto in =
      odometry(4, 1.0, 0.0, gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(10, 0, 0)), 2.0, 2.019);
  OdomJumpGate g;
  size_t held = 0;
  const auto out = through_gate(in, &held, &g);
  EXPECT_EQ(held, 1u);
  EXPECT_EQ(g.spikes_dropped(), 1u);
  EXPECT_EQ(out.size(), in.size() - 1);
  for (const auto& m : out) EXPECT_NEAR(m.pose.y(), 0.0, 1e-9);
  EXPECT_NEAR(out.back().pose.x(), in.back().pose.x(), 1e-9);
}

// The odometry resets 100 m and 90 deg away and goes on from there (a driver restarted): after
// half a second it is taken, re-anchored, and the track goes on as if it had not jumped.
TEST(OdomJumpGate, AResetIsReanchoredWhereTheTrackWent) {
  const gtsam::Pose3 off(gtsam::Rot3::Yaw(M_PI / 2), gtsam::Point3(100, -40, 0));
  const auto in = odometry(4, 1.0, 0.2, off, 2.0);
  const auto truth = odometry(4, 1.0, 0.2);
  OdomJumpGate g;
  size_t held = 0;
  const auto out = through_gate(in, &held, &g);
  EXPECT_EQ(out.size(), in.size());
  EXPECT_EQ(held, 25u);  // 0.5 s at 50 Hz, the 26th taken
  EXPECT_NEAR(g.last_step_deg(), 90.0, 0.5);
  EXPECT_GT(g.last_step_m(), 90.0);
  for (size_t i = 0; i < out.size(); ++i) {
    EXPECT_LT((out[i].pose.translation() - truth[i].pose.translation()).norm(), 0.01) << i;
    EXPECT_LT(gtsam::Rot3::Logmap(out[i].pose.rotation().between(truth[i].pose.rotation())).norm(),
              1e-3)
        << i;
  }
}
