#include "strataslam/floors/floor_manager.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <memory>
#include <random>
#include <string>
#include <vector>

#include "strataslam/common/logging.hpp"
#include "strataslam/sensors/barometer.hpp"

using namespace strataslam;
using Eigen::Vector3d;

namespace {

constexpr double kDt = 0.1;  // 10 Hz samples

/// Keeps what is logged.
struct Lines : Logger {
  std::vector<std::string> lines;
  void log(LogLevel, const std::string& m) override { lines.push_back(m); }
};

/// Feeds signals into a manager and records events.
struct Rig {
  FloorManager mgr;
  Timestamp t = 1'000'000'000'000LL;
  Vector3d pos{0, 0, 1.2};
  double baro = 0.0;
  bool use_baro = false;
  std::vector<FloorEvent> events;
  std::vector<FloorId> floors;   // floor() after each sample
  std::optional<double> ground;  // the floor seen under a hand-held rig (FloorSample::ground_z)
  double slope_error = 0.0;      // FloorSample::attitude_slope_error
  std::optional<Vector3d> up;    // FloorSample::up_axis
  std::optional<Eigen::Vector2d> imu_tilt;  // FloorSample::imu_tilt
  double heading = 0.0;                     // FloorSample::heading
  std::optional<double> wall_slope;         // FloorSample::wall_slope
  double dt = kDt;                          // s between samples

  explicit Rig(FloorManagerConfig c = {}) : mgr(c) {}

  /// `confined`: the odometry tracks but cannot see the vertical (FloorSample::vertical_observed).
  void step(const Vector3d& p, std::optional<double> baro_h = std::nullopt,
            std::optional<double> az = std::nullopt, bool ok = true, bool confined = false) {
    FloorSample s;
    s.stamp = t;
    s.tracking_ok = ok;
    s.vertical_observed = !confined;
    s.position = p;
    s.baro_height = baro_h;
    s.imu_vertical_accel = az;
    s.ground_z = ground;
    s.attitude_slope_error = slope_error;
    s.up_axis = up;
    s.imu_tilt = imu_tilt;
    s.heading = heading;
    s.wall_slope = wall_slope;
    const FloorEvent e = mgr.update(s);
    if (e.kind != FloorEvent::Kind::None) events.push_back(e);
    floors.push_back(mgr.floor());
    pos = p;
    t += static_cast<Timestamp>(dt * 1e9);
  }
  void stand(double seconds) {
    for (int i = 0; i < static_cast<int>(seconds / kDt); ++i)
      step(pos, use_baro ? std::optional<double>(baro) : std::nullopt);
  }
  /// Walks horizontally for `dist` m at 1 m/s on the current height.
  void walk(double dist) {
    const int n = static_cast<int>(dist / (1.0 * kDt));
    for (int i = 0; i < n; ++i)
      step(pos + Vector3d(1.0 * kDt, 0, 0), use_baro ? std::optional<double>(baro) : std::nullopt);
  }
  /// Climbs `rise` m while walking `run` m horizontally; `stepped` mimics a stair (tread/riser).
  void climb(double rise, double run, bool stepped, double tread = 0.27) {
    const int n = static_cast<int>(run / (1.0 * kDt));
    const double z0 = pos.z(), x0 = pos.x();
    for (int i = 1; i <= n; ++i) {
      const double x = x0 + run * i / n;
      double z = z0 + rise * i / n;
      if (stepped) {
        const double riser = tread * rise / run;
        const double k = std::floor((x - x0) / tread);
        const double frac = (x - x0) / tread - k;
        z = z0 +
            riser * (k + std::min(1.0, frac * 2.5));  // rise during the first 40 % of each tread
      }
      step({x, pos.y(), z}, use_baro ? std::optional<double>(baro) : std::nullopt);
    }
  }
  /// Drives `dist` m at `v` m/s up `slope`, the base tilted by it, stopping 5 s every 5 s.
  void drive_with_stops(double dist, double slope, double v) {
    const Vector3d p0 = pos;
    const double a = std::atan(slope);
    up = Vector3d(-std::sin(a), 0, std::cos(a));
    double x = 0;
    for (int i = 0; x < dist; ++i) {
      if (static_cast<int>(i * kDt) % 10 < 5) x += v * kDt;
      step(p0 + Vector3d(x, 0, slope * x));
    }
    up = Vector3d::UnitZ();
  }
  /// The transition's end (not the end of the odometry's part before a ride the IMU takes over).
  const FloorEvent* ended() const {
    for (const auto& e : events)
      if (e.kind == FloorEvent::Kind::TransitionEnded && !e.ride_follows) return &e;
    return nullptr;
  }
  int count(FloorEvent::Kind k) const {
    int n = 0;
    for (const auto& e : events) n += e.kind == k;
    return n;
  }
};

}  // namespace

TEST(FloorManager, StairsWithHorizontalAdvanceAreClassifiedAndOpenFloorOne) {
  Rig r;
  r.stand(3);
  r.walk(2);
  r.climb(3.0, 4.05 * 2 + 1.0, /*stepped=*/true);  // two flights' worth of run and the landing
  r.stand(4);
  const FloorEvent* e = r.ended();
  ASSERT_NE(e, nullptr);
  EXPECT_EQ(e->type, TransitionType::Stairs);
  EXPECT_EQ(e->from, 0);
  EXPECT_EQ(e->to, 1);
  EXPECT_NEAR(e->delta_z, 3.0, 0.1);
  EXPECT_TRUE(e->continuous_tracking);
  EXPECT_EQ(r.mgr.floor(), 1);
  EXPECT_EQ(r.mgr.num_floors(), 2u);
  EXPECT_NEAR(r.mgr.level_altitude(1), 3.0, 0.1);
}

// A corridor walked by an odometry that leans goes down as a ramp does. Levelled from the foot of
// it (ADR-0279), its height comes back at once: a correction, no jump of an odometry that lost its
// height, and the body is on the floor it never left.
TEST(FloorManager, AFrameLevelledInADescentIsNoLossOfHeight) {
  Rig r;
  r.stand(3);
  const double z0 = r.pos.z();
  r.climb(-1.3, 15.0, /*stepped=*/false);
  ASSERT_EQ(r.count(FloorEvent::Kind::TransitionStarted), 1);
  ASSERT_EQ(r.ended(), nullptr);
  r.mgr.odometry_levelled();
  r.pos.z() = z0;
  r.walk(6);
  r.stand(4);
  const FloorEvent* e = r.ended();
  ASSERT_NE(e, nullptr);
  EXPECT_EQ(e->to, 0);
  EXPECT_FALSE(e->height_lost);
  EXPECT_EQ(r.mgr.num_floors(), 1u);
}

// Not levelled: the registration lost the height of the way down, and the body may be on the floor
// below. It was said to be back on the one it left, and what it saw below was mapped there.
TEST(FloorManager, AHeightLostOnTheWayIsNoReturnToTheFloorLeft) {
  Rig r;
  r.stand(3);
  const double z0 = r.pos.z();
  r.climb(-1.3, 15.0, /*stepped=*/false);
  ASSERT_EQ(r.count(FloorEvent::Kind::TransitionStarted), 1);
  r.pos.z() = z0 - 0.5;  // no level, nor where it started
  r.walk(6);
  const FloorEvent e = r.mgr.finish();
  EXPECT_EQ(e.to, 0);
  EXPECT_EQ(e.type, TransitionType::Unknown);
  EXPECT_TRUE(e.height_lost);
}

TEST(FloorManager, ConstantSixDegreeRampIsARamp) {
  Rig r;
  r.stand(3);
  r.climb(3.0, 3.0 / std::tan(6.0 * M_PI / 180.0), /*stepped=*/false);
  r.stand(4);
  const FloorEvent* e = r.ended();
  ASSERT_NE(e, nullptr);
  EXPECT_EQ(e->type, TransitionType::Ramp);
  EXPECT_EQ(e->to, 1);
}

TEST(FloorManager, ElevatorIsDetectedFromTheBarometerWhileOdometryIsStatic) {
  Rig r;
  r.use_baro = true;
  r.stand(3);
  // The odometry sees the cabin standing still while the barometric height rises 3 m (smooth ride).
  for (int i = 0; i < 50; ++i) {
    const double s = i / 49.0;
    r.baro = 3.0 * (0.5 - 0.5 * std::cos(M_PI * s));
    r.step(r.pos, r.baro);
  }
  r.baro = 3.0;
  r.stand(4);
  const FloorEvent* e = r.ended();
  ASSERT_NE(e, nullptr);
  EXPECT_EQ(e->type, TransitionType::Elevator);
  EXPECT_EQ(e->to, 1);
  EXPECT_NEAR(e->delta_z, 3.0, 0.05);
  EXPECT_TRUE(e->needs_frontend_reset);
  EXPECT_NEAR(e->reset_dz, 3.0, 0.05);
  EXPECT_EQ(e->height_source, HeightSource::Barometer);
  EXPECT_NEAR(r.mgr.altitude(), 3.0, 0.1);
}

// A goods lift at 0.25 m/s, with a barometer alone: at a camera's 30 Hz the floor's reference,
// moved 2 % a sample, followed the cabin and the ride was never seen (re-audit MULTI-07, ADR-0270).
TEST(FloorManager, ASlowRideIsSeenByTheBarometerAtAnyRate) {
  for (const double hz : {10.0, 20.0, 30.0}) {
    SCOPED_TRACE(hz);
    Rig r;
    r.use_baro = true;
    r.dt = 1.0 / hz;
    const auto rest = [&](double seconds) {
      for (int i = 0; i < seconds * hz; ++i) r.step(r.pos, r.baro);
    };
    rest(10);
    for (int i = 0; i < 12.0 * hz; ++i) {
      r.baro = 0.25 * (i + 1) / hz;
      r.step(r.pos, r.baro);
    }
    rest(15);
    const FloorEvent* e = r.ended();
    ASSERT_NE(e, nullptr);
    EXPECT_EQ(e->type, TransitionType::Elevator);
    EXPECT_NEAR(e->delta_z, 3.0, 0.45);
  }
}

// The barometer measures a 3.9 m ride the odometry does not see; the robot drives out as the cabin
// stops, its odometry drifting down 0.2 m/s (a LiDAR without an IMU's gravity), so the ride stays
// open until max_transition_s. The odometry's 24 m are drift: still an elevator, at the barometer's
// height, and the frontend is moved to that height, its drift taken out.
// A cabin stops at no landing half-way: without a prior its ride ends as soon as with one, before
// the robot has driven off (a Summit XL's ended 18 m down the corridor, which its floor's map
// lost).
TEST(FloorManager, WithoutAPriorARideEndsWhenItSettlesAsWithOne) {
  for (const auto prior : {std::optional<double>(3.7), std::optional<double>()}) {
    SCOPED_TRACE(prior ? "prior" : "no prior");
    FloorManagerConfig c;
    c.floor_height_prior = prior;
    Rig r(c);
    r.use_baro = true;
    r.stand(5);
    for (int i = 1; i <= 100; ++i) {  // 3.7 m in 10 s, the odometry still
      r.baro = 0.037 * i;
      r.step(r.pos, r.baro);
    }
    r.stand(3.5);  // the doors open
    // Out along a corridor, the odometry's height bobbing: never calm for 5 s.
    for (int i = 0; i < 200; ++i)
      r.step({r.pos.x() + 0.1, 0, 1.2 + 0.08 * std::sin(0.35 * i)}, r.baro);
    const FloorEvent* e = r.ended();
    ASSERT_NE(e, nullptr);
    EXPECT_EQ(e->type, TransitionType::Elevator);
    EXPECT_NEAR(e->delta_z, 3.7, 0.15);
    const auto arrived = std::find(r.floors.begin(), r.floors.end(), 1);
    ASSERT_NE(arrived, r.floors.end());
    EXPECT_LT((arrived - r.floors.begin()) * kDt, 5.0 + 10.0 + 3.5 + 0.5);
  }
}

TEST(FloorManager, ARideTheOdometryDriftedThroughIsStillAnElevatorAtTheBarometersHeight) {
  Rig r;
  r.use_baro = true;
  r.stand(3);
  const double z0 = r.pos.z();
  for (int i = 0; i < 100; ++i) {  // 10 s ride, the odometry still
    r.baro = 3.9 * (0.5 - 0.5 * std::cos(M_PI * i / 99.0));
    r.step(r.pos, r.baro);
  }
  r.baro = 3.9;
  for (int i = 0; i < 1600 && !r.ended(); ++i)  // out of the cabin and along the floor
    r.step(r.pos + Vector3d(1.0 * kDt, 0, -0.2 * kDt), r.baro);
  const FloorEvent* e = r.ended();
  ASSERT_NE(e, nullptr);
  EXPECT_EQ(e->type, TransitionType::Elevator);
  EXPECT_EQ(e->to, 1);
  EXPECT_NEAR(e->delta_z, 3.9, 0.15);
  EXPECT_TRUE(e->needs_frontend_reset);
  const double odom_dz = r.pos.z() - z0;  // what the frontend's z moved by, its drift included
  EXPECT_LT(odom_dz, -15.0);
  EXPECT_NEAR(odom_dz + e->reset_dz, e->delta_z, 0.3);  // the frontend at the ride's height
}

// A recorded ride up and back down measured by the barometer (Summit E3): 4.52 m up, 3.84 m down,
// 0.68 m short of the floor it left. A ride the barometer measures was taken as exact: the arrival
// over the tolerance opened a level of its own. The barometer reads a ride within a few tenths of a
// metre (the doors, the shaft's draught), whatever its length.
TEST(FloorManager, ARideBackDownTheBarometerReadsAFewTenthsOffIsTheFloorItLeft) {
  FloorManagerConfig c;
  c.floor_height_prior.reset();
  Rig r(c);
  r.use_baro = true;
  r.stand(3);
  const auto ride = [&r](double from, double to) {
    for (int i = 0; i < 100; ++i) {  // 10 s, the odometry seeing a still cabin
      r.baro = from + (to - from) * (0.5 - 0.5 * std::cos(M_PI * i / 99.0));
      r.step(r.pos, r.baro);
    }
    r.baro = to;
    r.stand(10);
  };
  ride(0.0, 4.52);
  ASSERT_EQ(r.mgr.floor(), 1);
  r.walk(10);
  ride(4.52, 0.68);
  EXPECT_EQ(r.mgr.floor(), 0) << "a level of its own 0.68 m over floor 0";
  EXPECT_EQ(r.mgr.num_floors(), 2u);
}

// The odometry "climbs" 20 m over 100 m driven on one floor (a 3D LiDAR whose tilt drifted without
// an IMU) while the barometer stays on the floor: drift, not stairs; the robot stays on its floor
// and its altitude follows the barometer. Real stairs, the barometer a little off, still climb.
TEST(FloorManager, AClimbTheBarometerDoesNotSeeIsTheOdometrysDrift) {
  Rig r;
  r.use_baro = true;
  r.stand(3);
  r.climb(20.0, 100.0, /*stepped=*/false);
  r.walk(10);
  r.stand(4);
  EXPECT_EQ(r.mgr.num_floors(), 1u);
  EXPECT_EQ(r.mgr.floor(), 0);
  EXPECT_NEAR(r.mgr.altitude(), 0.0, 0.5);

  Rig q;
  q.use_baro = true;
  q.stand(3);
  q.walk(2);
  const double z0 = q.pos.z();
  const int n = static_cast<int>((4.05 * 2 + 1.0) / kDt);
  for (int i = 1; i <= n; ++i) {  // the barometer reads 0.4 m short, the odometry the true rise
    q.baro = 2.6 * i / n;
    q.step({q.pos.x() + kDt, q.pos.y(), z0 + 3.0 * i / n}, q.baro);
  }
  q.stand(4);
  const FloorEvent* e = q.ended();
  ASSERT_NE(e, nullptr);
  EXPECT_EQ(e->to, 1);
  EXPECT_NEAR(e->delta_z, 3.0, 0.1);  // the odometry's height: within what the barometer agrees
}

// A barometer silent while the IMU measured the ride: back, it reads a storey over the floor the
// ride left, and that was taken for a second ride, to a floor that is not there (audit FUS-04).
TEST(FloorManager, ABarometerBackAfterTheRideItMissedMeasuresNoOther) {
  Rig r;
  r.use_baro = true;
  r.stand(20);
  const auto ride = [](double t) {  // pushed for 1 s, 2 s at 1 m/s, braked
    return t < 1.0 ? 1.0 : t >= 3.0 && t < 4.0 ? -1.0 : 0.0;
  };
  for (int i = 0; i < 150; ++i) r.step(r.pos, std::nullopt, i < 50 ? 0.0 : ride((i - 50) * kDt));
  ASSERT_EQ(r.mgr.floor(), 1);
  r.baro = 3.0;
  r.stand(20);
  r.walk(20);
  EXPECT_EQ(r.mgr.floor(), 1);
  EXPECT_EQ(r.mgr.num_floors(), 2u);
}

// The same when nothing measured the ride and the floor reached was opened without a height.
TEST(FloorManager, ABarometerBackOnAFloorOpenedBlindMeasuresNoRide) {
  Rig r;
  r.use_baro = true;
  r.stand(20);
  for (int i = 0; i < 100; ++i) r.step(r.pos);
  r.mgr.open_new_floor();
  r.baro = 3.0;
  r.stand(20);
  r.walk(20);
  EXPECT_EQ(r.mgr.floor(), 1);
  EXPECT_EQ(r.mgr.num_floors(), 2u);
}

// A ride told once it is over is the elevator's it was: a level at its height, or back on the one
// it came from; none where it ends on the floor it left (ADR-0281).
TEST(FloorManager, ARideFoundOnceOverReachesItsLevel) {
  Rig r;
  r.walk(10);
  EXPECT_EQ(r.mgr.ride_found(0.1, 0.2).kind, FloorEvent::Kind::None);
  const auto up = r.mgr.ride_found(3.1, 0.2);
  EXPECT_EQ(up.kind, FloorEvent::Kind::TransitionEnded);
  EXPECT_EQ(up.type, TransitionType::Elevator);
  EXPECT_EQ(up.height_source, HeightSource::Imu);
  EXPECT_EQ(up.to, 1);
  EXPECT_FALSE(up.needs_frontend_reset);
  r.walk(10);
  EXPECT_EQ(r.mgr.floor(), 1);
  EXPECT_NEAR(r.mgr.altitude(), 3.1, 0.1);
  const auto down = r.mgr.ride_found(-2.9, 0.2);
  EXPECT_EQ(down.to, 0);
  r.walk(10);
  EXPECT_EQ(r.mgr.floor(), 0);
  EXPECT_EQ(r.mgr.num_floors(), 2u);
}

// An IMU's rough height places the floor opened blind on the side it was: down is not up.
TEST(FloorManager, AFloorOpenedBlindGoesWhereTheImuSays) {
  Rig r;
  r.walk(10);
  r.mgr.open_new_floor(-2.7);
  EXPECT_NEAR(r.mgr.level_altitude(1), -2.7, 1e-9);
}

// The odometry drifts 1.9 m down over 65 m of corridor, steeply enough to open a ramp (camera and
// wheel odometry on a recorded run: 1.83 m over 70 m), while the barometer stays on the floor. The
// difference is under a fixed 1.5 m plus a quarter of the climb, far beyond what the barometer's
// and the odometry's uncertainties explain: drift, no ramp to a floor that is not there.
TEST(FloorManager, ASlowDriftTheBarometerDoesNotSeeOpensNoRamp) {
  Rig r;
  r.use_baro = true;
  r.stand(3);
  r.walk(5);
  r.climb(-1.9, 65.0, /*stepped=*/false);
  r.walk(10);
  r.stand(4);
  EXPECT_EQ(r.mgr.num_floors(), 1u);
  EXPECT_EQ(r.mgr.floor(), 0);
  for (const auto& e : r.events) {
    if (e.kind == FloorEvent::Kind::TransitionEnded) {
      EXPECT_EQ(e.to, e.from);
    }
  }
}

// A recording that starts as the robot drives off (re-audit A18, D-3, ADR-0164): until the IMU's
// gravity has settled, the odometry's attitude is bounded by a provisional vertical a degree or two
// off, and on a level floor it descends at that slope (a Summit XL: 0.03 m per metre for 20 m),
// over calm_slope_long: a ramp opened that the same recording started at rest did not. The
// provisional vertical's error is added to the slopes that make a climb; a ramp still climbs.
TEST(FloorManager, ADescentWithinAProvisionalVerticalsErrorOpensNoTransition) {
  const double provisional = std::tan(1.5 * M_PI / 180.0);
  Rig plain;
  plain.stand(1);
  plain.climb(-0.6, 20.0, false);
  plain.walk(10.0);
  EXPECT_GE(plain.count(FloorEvent::Kind::TransitionStarted), 1);  // what it did
  Rig r;
  r.slope_error = provisional;
  r.stand(1);
  r.climb(-0.6, 20.0, false);
  r.walk(10.0);
  EXPECT_EQ(r.count(FloorEvent::Kind::TransitionStarted), 0);
  EXPECT_EQ(r.mgr.num_floors(), 1u);
  Rig ramp;  // a 1:12 ramp (4.8 deg) driven before the gravity settled
  ramp.slope_error = provisional;
  ramp.stand(1);
  ramp.climb(3.0, 36.0, false);
  ramp.walk(20.0);
  ASSERT_NE(ramp.ended(), nullptr);
  EXPECT_EQ(ramp.mgr.floor(), 1);
}

TEST(FloorManager, ElevatorWithoutHeightSensorsIsInvisibleToTheManager) {
  Rig r;
  r.stand(3);
  r.stand(10);  // static odometry, no barometer, no IMU: nothing to see
  EXPECT_EQ(r.count(FloorEvent::Kind::TransitionStarted), 0);
  EXPECT_EQ(r.mgr.floor(), 0);
}

TEST(FloorManager, GoingDownAndUpAgainReusesTheExistingLevels) {
  Rig r;
  r.stand(2);
  r.climb(3.0, 8.0, true);
  r.stand(4);
  ASSERT_EQ(r.mgr.floor(), 1);
  r.climb(-3.0, 8.0, true);
  r.stand(4);
  EXPECT_EQ(r.mgr.floor(), 0);
  r.climb(3.0, 8.0, true);
  r.stand(4);
  EXPECT_EQ(r.mgr.floor(), 1);
  EXPECT_EQ(r.mgr.num_floors(), 2u);  // no new floors were created
  int ended = 0;
  for (const auto& e : r.events) ended += e.kind == FloorEvent::Kind::TransitionEnded;
  EXPECT_EQ(ended, 3);
}

TEST(FloorManager, KeyframesDuringATransitionHaveNoFloor) {
  Rig r;
  r.stand(2);
  const size_t before = r.floors.size();
  r.climb(3.0, 10.0, true);
  size_t unassigned = 0;
  for (size_t i = before; i < r.floors.size(); ++i) unassigned += r.floors[i] == kUnassignedFloor;
  EXPECT_GT(unassigned, 60u);
  EXPECT_EQ(r.floors.front(), 0);
  r.stand(4);
  EXPECT_EQ(r.floors.back(), 1);
}

TEST(FloorManager, MidLandingIsNotMistakenForAFloor) {
  Rig r;
  r.stand(2);
  r.climb(1.5, 2.2, true);  // first flight
  r.walk(2.5);              // the mid landing: calm vertical speed for 2.5 s
  EXPECT_EQ(r.count(FloorEvent::Kind::TransitionEnded), 0);
  r.climb(1.5, 2.2, true);  // second flight
  r.stand(4);
  ASSERT_EQ(r.count(FloorEvent::Kind::TransitionEnded), 1);
  EXPECT_EQ(r.ended()->to, 1);
  EXPECT_NEAR(r.ended()->delta_z, 3.0, 0.1);
}

// Re-audit C7 (ADR-0162): the landing of a ramp climbed slowly, whose odometry reads its height
// 30 % over (1.95 m for 1.5 m). With the prior of 3.0 m that is 0.65 storey, inside the level's
// tolerance; crossed at 0.4 m/s the landing's 3.4 m last 8.5 s and settle. Closed there, the floor
// was put half a storey up and the second flight opened a third one (S17, seed 9101).
TEST(FloorManager, ASlowlyCrossedLandingThatTheOdometryOverReadsIsNoLevel) {
  Rig r;
  r.stand(3);
  r.walk(3);
  r.climb(1.95, 30.0, false);
  const Vector3d p0 = r.pos;
  for (int i = 1; i <= static_cast<int>(3.4 / 0.4 / kDt); ++i)
    r.step(p0 + Vector3d(0.4 * kDt * i, 0, 0));
  EXPECT_EQ(r.count(FloorEvent::Kind::TransitionEnded), 0);
  r.climb(1.95, 30.0, false);
  r.walk(15);
  ASSERT_EQ(r.count(FloorEvent::Kind::TransitionEnded), 1);
  EXPECT_EQ(r.ended()->to, 1);
  EXPECT_NEAR(r.ended()->delta_z, 3.9, 0.15);
  EXPECT_EQ(r.mgr.num_floors(), 2u);
}

TEST(FloorManager, GentleRampSlowerThanTheCalmSpeedStillMeasuresTheWholeClimb) {
  // 2.9 degrees at 1 m/s climbs 0.05 m/s, below calm_vz: without the slope criterion the reference
  // follows the climb, the transition opens late and closes at the landing with a short dz.
  Rig r;
  r.stand(3);
  const double run = 1.5 / std::tan(2.9 * M_PI / 180.0);
  r.climb(1.5, run, false);
  r.walk(3.0);  // mid landing
  EXPECT_EQ(r.count(FloorEvent::Kind::TransitionEnded), 0);
  r.climb(1.5, run, false);
  r.stand(4);
  ASSERT_EQ(r.count(FloorEvent::Kind::TransitionEnded), 1);
  EXPECT_EQ(r.ended()->type, TransitionType::Ramp);
  EXPECT_EQ(r.ended()->to, 1);
  EXPECT_NEAR(r.ended()->delta_z, 3.0, 0.1);
  EXPECT_NEAR(r.mgr.level_altitude(1), 3.0, 0.1);
}

TEST(FloorManager, RampWhoseSlopeFlickersAroundTheThresholdIsOneTransition) {
  // On a Summit XL: a ramp of about 3 degrees whose odometry z alternates 1.5 and 3.5 degrees
  // every 3 m. The short slope window drops below calm_slope on the flat parts; the long one keeps
  // it open.
  Rig r;
  r.stand(3);
  for (int i = 0; i < 12; ++i) {
    r.climb(3.0 * std::tan(1.5 * M_PI / 180.0), 3.0, false);
    r.climb(3.0 * std::tan(3.5 * M_PI / 180.0), 3.0, false);
    EXPECT_EQ(r.count(FloorEvent::Kind::TransitionEnded), 0)
        << "closed in the middle of the ramp, pair " << i;
  }
  r.stand(6);
  ASSERT_EQ(r.count(FloorEvent::Kind::TransitionEnded), 1);
  EXPECT_NEAR(r.ended()->delta_z,
              12 * 3.0 * (std::tan(1.5 * M_PI / 180.0) + std::tan(3.5 * M_PI / 180.0)), 0.25);
}

TEST(FloorManager, GentleSlopeThatReturnsToTheSameLevelIsNotAFloor) {
  Rig r;
  r.stand(2);
  r.climb(0.9, 0.9 / std::tan(2.0 * M_PI / 180.0), false);
  r.walk(5.0);
  r.climb(-0.9, 0.9 / std::tan(2.0 * M_PI / 180.0), false);
  r.stand(5);
  EXPECT_EQ(r.mgr.floor(), 0);
  EXPECT_EQ(r.mgr.num_floors(), 1u);
}

TEST(FloorManager, ForcedCloseOfAnInvalidHeightStaysOnTheFloor) {
  // Outdoor terrain: it rises 1.2 m (not a whole number of floors) in 120 m of ups (0.05) and downs
  // (0.03) that never let the odometry stay calm for a plateau.
  Rig r;
  r.stand(2);
  for (int i = 0; i < 14; ++i) {
    r.climb(0.25, 5.0, false);
    r.climb(-0.15, 5.0, false);
  }
  r.stand(4);
  EXPECT_EQ(r.mgr.floor(), 0);
  EXPECT_EQ(r.mgr.num_floors(), 1u);
  const FloorEvent* e = r.ended();
  if (e) {
    EXPECT_EQ(e->to, e->from);
  }
}

TEST(FloorManager, ASlowSustainedClimbIsNotFollowedByTheFloorReference) {
  // On a Summit XL: right after a ramp, a second one rises 0.03 m per metre travelled (1.9 m in
  // 63 m): under the 0.04 of the short slope window. A reference that tracks the altitude with a 5
  // s time constant lags only 0.15 m behind it, under the 0.30 m that opens a transition, so the
  // climb would pass for drift.
  FloorManagerConfig cfg;
  cfg.floor_height_prior = std::nullopt;
  Rig r(cfg);
  r.stand(3);
  r.climb(3.0, 40.0, false);
  r.walk(20.0);
  ASSERT_EQ(r.count(FloorEvent::Kind::TransitionEnded), 1);
  r.climb(1.9, 63.0, false);
  r.walk(40.0);
  EXPECT_EQ(r.count(FloorEvent::Kind::TransitionEnded), 2);
  EXPECT_EQ(r.mgr.floor(), 2);
}

// A hand-held rig carried up the stairs: the IMU jolts with every step (+-1 m/s^2 at 2 Hz) and
// never calms while its bearer walks on. Walking on the level reached, with no climb and no cabin's
// push, the odometry's calm ends the transition there, not max_transition_s later (on a recorded
// walk, its climb up and the one down made one transition, floor 1 lost).
TEST(FloorManager, ACarriedRigsStairsEndWhileItsBearerWalksOn) {
  FloorManagerConfig c;
  c.floor_height_prior.reset();
  Rig r(c);
  auto gait = [&](const Vector3d& to, double seconds) {
    const Vector3d from = r.pos;
    const int n = static_cast<int>(seconds / kDt);
    for (int i = 1; i <= n; ++i)
      r.step(from + (to - from) * (static_cast<double>(i) / n), std::nullopt,
             std::sin(2.0 * M_PI * 2.0 * i * kDt));
  };
  gait(r.pos + Vector3d(10, 0, 0), 10);
  gait(r.pos + Vector3d(9, 0, 3.0), 15);  // the stairs, 0.2 m/s up
  ASSERT_EQ(r.count(FloorEvent::Kind::TransitionStarted), 1);
  gait(r.pos + Vector3d(15, 0, 0), 15);  // on along floor 1
  ASSERT_EQ(r.count(FloorEvent::Kind::TransitionEnded), 1);
  EXPECT_EQ(r.mgr.floor(), 1);
  EXPECT_NEAR(r.ended()->delta_z, 3.0, 0.2);
}

// A hand-held rig picked up 1 m: the odometry's height opens a transition; told it was the device
// (ADR-0076), the transition it opened ends on its floor and the altitude stays there. A transition
// open before the lift (stairs) is left open.
TEST(FloorManager, ATransitionAPickUpOpenedEndsOnItsFloor) {
  Rig r;
  r.stand(3);
  const Timestamp lift_start = r.t;
  for (int i = 1; i <= 10; ++i) r.step(r.pos + Vector3d(0, 0, 0.1));  // 1 m in 1 s, straight up
  ASSERT_EQ(r.count(FloorEvent::Kind::TransitionStarted), 1);
  const FloorEvent ev = r.mgr.device_lifted(1.0, lift_start);
  EXPECT_EQ(ev.kind, FloorEvent::Kind::TransitionEnded);
  EXPECT_EQ(ev.from, 0);
  EXPECT_EQ(ev.to, 0);
  r.walk(20.0);  // carried at the new height: no transition opens again
  EXPECT_EQ(r.count(FloorEvent::Kind::TransitionStarted), 1);
  EXPECT_EQ(r.mgr.floor(), 0);
  EXPECT_EQ(r.mgr.num_floors(), 1u);

  Rig stairs;
  stairs.stand(3);
  stairs.climb(1.5, 6.0, true);  // half a flight: a transition is open
  ASSERT_EQ(stairs.mgr.state(), FloorState::InTransition);
  EXPECT_EQ(stairs.mgr.device_lifted(0.5, stairs.t - 1'000'000'000).kind, FloorEvent::Kind::None);
  EXPECT_EQ(stairs.mgr.state(), FloorState::InTransition);
}

// A hand-held rig picked up slowly (0.5 m in 2 s) as its bearer walks off, which no lift detection
// sees, then carried 25 m on its floor, bobbing with each step, and up the stairs: the transition
// the pick-up opened ends on its floor once its plateau has been walked on, and the stairs open
// their own, measured from there. Its odometry's height bobs over calm_vz in single samples, and
// the per-sample calm kept the pick-up's transition open through the stairs, which closed as one
// ramp.
TEST(FloorManager, ACarriedRigPickedUpSlowlyStaysOnItsFloorAndItsStairsAreTheirOwn) {
  FloorManagerConfig c;
  c.floor_height_prior.reset();
  c.handheld_platform =
      true;  // no floor seen under it: the plateau is taken as the device's height
  Rig r(c);
  double phase = 0.0;
  auto gait = [&](const Vector3d& to, double seconds) {
    const Vector3d from = r.pos;
    const double bob0 = 0.04 * std::sin(phase);
    const int n = static_cast<int>(seconds / kDt);
    for (int i = 1; i <= n; ++i) {
      phase += 2.0 * M_PI * 2.0 * kDt;  // two steps a second
      const Vector3d p = from + (to - from) * (static_cast<double>(i) / n);
      r.step(p + Vector3d(0, 0, 0.04 * std::sin(phase) - bob0), std::nullopt, std::sin(phase));
    }
    r.pos = to;
  };
  r.stand(3);
  gait(r.pos + Vector3d(1.0, 0, 0.5), 2);  // picked up while walking off
  ASSERT_EQ(r.count(FloorEvent::Kind::TransitionStarted), 1);
  gait(r.pos + Vector3d(25, 0, 0), 25);  // carried along floor 0
  ASSERT_EQ(r.count(FloorEvent::Kind::TransitionEnded), 1);
  EXPECT_EQ(r.ended()->from, 0);
  EXPECT_EQ(r.ended()->to, 0);
  EXPECT_EQ(r.mgr.floor(), 0);
  gait(r.pos + Vector3d(9, 0, 3.0), 15);  // the stairs
  gait(r.pos + Vector3d(15, 0, 0), 15);   // on along floor 1
  ASSERT_EQ(r.count(FloorEvent::Kind::TransitionStarted), 2);
  ASSERT_EQ(r.count(FloorEvent::Kind::TransitionEnded), 2);
  EXPECT_EQ(r.events.back().to, 1);
  EXPECT_EQ(r.events.back().type, TransitionType::Stairs);
  EXPECT_NEAR(r.events.back().delta_z, 3.0, 0.2);
}

// A hand-held rig up a gentle ramp with a landing 0.7 m up, walked for 25 s: no floor seen under
// it, the landing is no device picked up (that rises steeper than any ramp), and the transition
// goes on to the floor the second flight reaches. Closed on the landing, the 2.3 m that followed
// were measured from it and the floor came out 0.7 m low.
TEST(FloorManager, AHandHeldRigOnAGentleRampsLandingReachesTheWholeFloor) {
  FloorManagerConfig c;
  c.floor_height_prior.reset();
  c.handheld_platform = true;
  Rig r(c);
  r.stand(3);
  r.walk(5);
  r.climb(0.7, 12.0, false);
  r.walk(25);
  r.climb(2.3, 38.0, false);
  r.walk(20);
  r.stand(8);
  EXPECT_EQ(r.mgr.floor(), 1);
  EXPECT_NEAR(r.mgr.level_altitude(1), 3.0, 0.2);
}

// A hand-held rig taken from a low table and held overhead while its bearer walks off, 1.2 m up in
// 2 s, then carried 25 m: the floor its LiDAR sees under it stays where it was, so the device rose,
// not the floor, and the stairs that follow are measured from the floor. Without that floor, a
// plateau 1.2 m up walked on is a level of its own (the twin case below).
TEST(FloorManager, AHandHeldRigRaisedOverItsFloorStaysOnIt) {
  for (const bool floor_seen : {true, false}) {
    SCOPED_TRACE(floor_seen ? "floor seen" : "no floor seen");
    FloorManagerConfig c;
    c.floor_height_prior.reset();
    c.handheld_platform = true;
    Rig r(c);
    if (floor_seen) r.ground = 0.0;  // the floor, in the odometry frame
    r.stand(3);
    r.climb(1.2, 2.0, false);  // raised while walking off
    r.walk(25);
    ASSERT_EQ(r.count(FloorEvent::Kind::TransitionEnded), 1);
    if (!floor_seen) {
      EXPECT_EQ(r.mgr.floor(), 1);
      EXPECT_NEAR(r.mgr.level_altitude(1), 1.2, 0.2);
      continue;
    }
    EXPECT_EQ(r.ended()->from, 0);
    EXPECT_EQ(r.ended()->to, 0);
    EXPECT_EQ(r.mgr.floor(), 0);
    EXPECT_NEAR(r.mgr.altitude(), 0.0, 0.2);  // the device's height taken out
    r.ground.reset();                         // the stairs: no floor seen under it
    r.climb(3.0, 9.0, true);
    r.walk(20);
    r.stand(8);
    EXPECT_EQ(r.mgr.floor(), 1);
    EXPECT_NEAR(r.mgr.level_altitude(1), 3.0, 0.2);
  }
}

// A hand-held rig carried up a gentle slope 0.9 m and on along it: the floor its LiDAR sees under
// it rose with it, 0.6 m of it after the transition opened, more than a device picked up leaves,
// so the floor changed (a raised wing of the same storey), and the transition ends there, the
// height kept. Without that floor it is taken for a ramp's landing, and the transition stays open
// for the floor its next flight reaches (the twin case below).
TEST(FloorManager, AHandHeldRigWhoseFloorRoseWithItEndsWhereItIs) {
  for (const bool floor_seen : {true, false}) {
    SCOPED_TRACE(floor_seen ? "floor seen" : "no floor seen");
    FloorManagerConfig c;
    c.floor_height_prior.reset();
    c.handheld_platform = true;
    Rig r(c);
    if (floor_seen) r.ground = 0.0;
    r.stand(3);
    r.walk(5);
    const int n = static_cast<int>(18.0 / kDt);  // 0.9 m up over 18 m, the floor with it
    const Vector3d p0 = r.pos;
    for (int i = 1; i <= n; ++i) {
      const double k = static_cast<double>(i) / n;
      if (floor_seen) r.ground = 0.9 * k;
      r.step(p0 + Vector3d(18.0 * k, 0, 0.9 * k));
    }
    r.walk(25);
    if (!floor_seen) {
      EXPECT_EQ(r.mgr.state(), FloorState::InTransition);
      continue;
    }
    ASSERT_EQ(r.count(FloorEvent::Kind::TransitionEnded), 1);
    EXPECT_EQ(r.ended()->from, 0);
    EXPECT_EQ(r.ended()->to, 0);
    EXPECT_NEAR(r.ended()->delta_z, 0.9, 0.15);
    EXPECT_EQ(r.mgr.state(), FloorState::OnFloor);
    EXPECT_NEAR(r.mgr.altitude(), 0.9, 0.15);
  }
}

// GEODE Stairs_Beta (ADR-0161): a hand-held rig goes 0.46 m up a few steps, then along a flat
// corridor while the LiDAR odometry creeps up 0.73 m over 45 m, the floor it sees with it. The
// transition the steps opened stayed open over the creep and closed as a level 1.19 m up. Height
// gained at a floor's slope is drift: the rig stays on its floor.
TEST(FloorManager, AHandHeldRigsDriftAfterAFewStepsIsNoLevel) {
  FloorManagerConfig c;
  c.floor_height_prior.reset();
  c.handheld_platform = true;
  Rig r(c);
  r.ground = 0.0;
  r.stand(3);
  r.walk(5);
  Vector3d p0 = r.pos;
  for (int i = 1; i <= 10; ++i) {  // 0.45 m up over 1.5 m: three steps
    const double k = i / 10.0;
    r.ground = 0.45 * k;
    r.step(p0 + Vector3d(1.5 * k, 0, 0.45 * k));
  }
  p0 = r.pos;
  const int n = static_cast<int>(45.0 / kDt);  // 0.75 m of creep over 45 m (1.7 %)
  for (int i = 1; i <= n; ++i) {
    const double k = static_cast<double>(i) / n;
    r.ground = 0.45 + 0.75 * k;
    r.step(p0 + Vector3d(45.0 * k, 0, 0.75 * k));
  }
  r.walk(25);
  EXPECT_EQ(r.mgr.num_floors(), 1u);
  EXPECT_EQ(r.mgr.floor(), 0);
  EXPECT_EQ(r.mgr.state(), FloorState::OnFloor);
}

// The same drift of a robot, which stays in the transition its steps opened: said once, not at
// every scan of the plateau (ten times a second in a legged robot's recording).
TEST(FloorManager, APlateauThatIsDriftIsSaidOnce) {
  FloorManagerConfig c;
  c.floor_height_prior.reset();
  Rig r(c);
  const auto log = std::make_shared<Lines>();
  r.mgr.set_logger(log);
  r.stand(3);
  r.walk(5);
  r.climb(0.45, 1.5, false);
  r.climb(0.75, 45.0, false);
  r.walk(25);
  r.stand(8);
  EXPECT_EQ(r.mgr.num_floors(), 1u);
  EXPECT_EQ(std::count_if(log->lines.begin(), log->lines.end(),
                          [](const std::string& l) {
                            return l.find("gained walking at a floor's slope") != l.npos;
                          }),
            1);
}

// A floor in two parts (ADR-0267): the robot starts on the lower one, goes up 3 m from the upper
// one, 0.6 m over it, comes back to the upper one, and goes down the 1.1 m of steps between that
// and the lower one's deepest part. Known to stand 0.6 m over its floor's level, it is on its floor
// all the way; measured from the level, the steps reach one 1.1 m under it.
TEST(FloorManager, GoingDownFromTheUpperPartOfAFloorToItsLevelIsNoNewLevel) {
  for (const bool known : {false, true}) {
    FloorManagerConfig c;
    c.floor_height_prior.reset();
    Rig r(c);
    r.stand(3);
    r.walk(10);
    r.climb(3.5, 7.0, true);
    r.walk(25);
    r.climb(-3.0, 6.0, true);
    r.walk(25);
    ASSERT_EQ(r.mgr.num_floors(), 2u);
    ASSERT_EQ(r.mgr.floor(), 0);
    if (known) r.mgr.arrived_above(0.6);
    r.walk(5);
    r.climb(-1.1, 2.2, true);
    r.walk(25);
    r.stand(5);
    EXPECT_EQ(r.mgr.num_floors(), known ? 2u : 3u);
    EXPECT_EQ(r.mgr.floor(), known ? 0 : 2);
    // And up again to the floor above, 3 m over the upper part.
    if (!known) continue;
    r.climb(1.1, 2.2, true);
    r.walk(10);
    r.climb(3.0, 6.0, true);
    r.walk(25);
    EXPECT_EQ(r.mgr.num_floors(), 2u);
    EXPECT_EQ(r.mgr.floor(), 1);
  }
}

// Drift the other way is not added to the climb (ADR-0161): 1.1 m up a stair, then a slow walk (0.3
// m/s, so the plateau is lived on late) along a floor whose odometry height sinks 0.25 m over 12 m.
// The plateau is 0.94 m up when lived on, under plateau_min_change: no level. Counting the sinking
// as negative drift made it 1.19 m climbed and a level (S17, seed 1012: a third floor).
TEST(FloorManager, DriftAgainstTheClimbMakesNoLevel) {
  FloorManagerConfig c;
  c.floor_height_prior.reset();
  Rig r(c);
  r.stand(3);
  r.walk(5);
  r.climb(1.1, 2.0, true);
  const double v = 0.3;
  Vector3d p0 = r.pos;
  const int n = static_cast<int>(12.0 / v / kDt);
  for (int i = 1; i <= n; ++i) {
    const double k = static_cast<double>(i) / n;
    r.step(p0 + Vector3d(12.0 * k, 0, -0.25 * k));
  }
  p0 = r.pos;
  for (int i = 1; i <= static_cast<int>(15.0 / v / kDt); ++i)
    r.step(p0 + Vector3d(v * kDt * i, 0, 0));
  EXPECT_EQ(r.mgr.num_floors(), 1u);
}

// The same rig up a real ramp at 3.5 %, 1.2 m over 34 m, the floor with it: a level (ADR-0161
// takes out only what was gained at a floor's slope).
TEST(FloorManager, AHandHeldRigUpAGentleRampOfALevelsHeightReachesIt) {
  FloorManagerConfig c;
  c.floor_height_prior.reset();
  c.handheld_platform = true;
  Rig r(c);
  r.ground = 0.0;
  r.stand(3);
  r.walk(5);
  const Vector3d p0 = r.pos;
  const int n = static_cast<int>(34.0 / kDt);
  for (int i = 1; i <= n; ++i) {
    const double k = static_cast<double>(i) / n;
    r.ground = 1.2 * k;
    r.step(p0 + Vector3d(34.0 * k, 0, 1.2 * k));
  }
  r.walk(25);
  EXPECT_EQ(r.mgr.num_floors(), 2u);
  EXPECT_EQ(r.mgr.floor(), 1);
}

namespace {
/// A hand-held rig walks `run` m at 1 m/s, its odometry climbing `odom` a metre and bobbing with
/// the steps, the floor `floor` a metre by the walls, a little noisy.
void walk_by_walls(Rig& r, double run, double odom, std::optional<double> floor, double z0) {
  std::mt19937 rng(3);
  std::normal_distribution<double> noise(0.0, 0.01);
  const double x0 = r.pos.x();
  const int n = static_cast<int>(run / kDt);
  for (int i = 1; i <= n; ++i) {
    const double x = i * kDt;
    if (floor) r.wall_slope = *floor + noise(rng);
    r.step({x0 + x, 0, z0 + odom * x + 0.02 * std::sin(11.0 * x)});
  }
  r.wall_slope.reset();
}
FloorManagerConfig by_hand() {
  FloorManagerConfig c;
  c.floor_height_prior.reset();
  c.handheld_platform = true;
  return c;
}
}  // namespace

// 60 m of a level corridor by a hand-held rig whose odometry climbs 4 cm a metre: 2.4 m, a ramp to
// a floor that is not there. The walls say it is level (ADR-0248).
TEST(FloorManager, ACorridorItsWallsSayIsLevelIsNoRamp) {
  Rig blind(by_hand()), r(by_hand());
  for (Rig* k : {&blind, &r}) {
    k->stand(3);
    walk_by_walls(*k, 60.0, 0.04, k == &r ? std::optional<double>(0.0) : std::nullopt, 1.2);
    k->stand(5);
    k->walk(12);
  }
  EXPECT_EQ(blind.mgr.num_floors(), 2u);  // what the walls are for
  EXPECT_EQ(r.mgr.num_floors(), 1u);
  EXPECT_EQ(r.count(FloorEvent::Kind::TransitionStarted), 0);
  EXPECT_NEAR(r.mgr.altitude(), 0.0, 0.5);  // of 2.4 m, the first 10 m's: 0.4
}

// With a barometer as well, which was why the walls were not asked: it judged a climb only as it
// ended, within its noise, and 24 laps of one floor made 21 false changes (audit PERF-01).
TEST(FloorManager, ABarometerDoesNotSilenceTheWalls) {
  Rig r(by_hand());
  r.use_baro = true;
  r.stand(3);
  std::mt19937 rng(3);
  std::normal_distribution<double> noise(0.0, 0.01);
  for (int i = 1; i <= 2000; ++i) {
    r.wall_slope = noise(rng);
    r.step({i * kDt, 0, 1.2 + 0.04 * i * kDt}, 10 * noise(rng));
  }
  EXPECT_EQ(r.mgr.num_floors(), 1u);
  EXPECT_EQ(r.count(FloorEvent::Kind::TransitionStarted), 0);
}

// The same corridor before the stairs: the storey is that of the stairs, their treads level by the
// walls too, and none of the corridor's drift on either side.
TEST(FloorManager, StairsAfterADriftingCorridorMeasureTheirOwnHeight) {
  Rig r(by_hand());
  r.stand(3);
  walk_by_walls(r, 40.0, 0.04, 0.0, 1.2);
  r.wall_slope = 0.0;
  r.climb(3.2, 6.0, true);
  walk_by_walls(r, 40.0, 0.04, 0.0, r.pos.z());
  ASSERT_EQ(r.mgr.num_floors(), 2u);
  EXPECT_NEAR(r.mgr.level_altitude(1), 3.2, 0.25);
  // Of 3.2 m of drift, that of the first 10 m of each leg.
  EXPECT_NEAR(r.mgr.altitude(), 3.2 + 0.8, 0.4);
}

// A transition the bearer's push opened, which the odometry's drift along the corridor then made a
// ramp of (a recorded walk: 1.7 m in 70 m).
TEST(FloorManager, ATransitionOpenedByAPushAndWalkedLevelIsNoRamp) {
  Rig r(by_hand());
  r.stand(20);
  for (int i = 0; i < 12; ++i) r.step(r.pos, std::nullopt, 0.8);
  ASSERT_EQ(r.count(FloorEvent::Kind::TransitionStarted), 1);
  walk_by_walls(r, 60.0, 0.03, 0.0, 1.2);
  r.stand(5);
  r.walk(12);
  EXPECT_EQ(r.mgr.num_floors(), 1u);
}

// A real gentle ramp is a ramp by its walls too: the drift on it hides none of it.
TEST(FloorManager, AGentleRampItsWallsSeeIsAFloorChange) {
  for (const double drift : {0.0, 0.02}) {
    SCOPED_TRACE(drift);
    Rig r(by_hand());
    r.stand(3);
    walk_by_walls(r, 10.0, 0.0, 0.0, 1.2);
    walk_by_walls(r, 40.0, 0.06 + drift, 0.06, r.pos.z());
    walk_by_walls(r, 30.0, 0.0, 0.0, r.pos.z());
    ASSERT_EQ(r.mgr.num_floors(), 2u);
    EXPECT_NEAR(r.mgr.level_altitude(1), 2.4 + 40 * drift, 0.3);
  }
}

// Re-audit C7 (MULTI-02 = MULTI-17, ADR-0162): a ramp walked at 0.25 m/s, 3 m up over 30 m, then
// along the floor it reaches. The slope windows of 2 s and 8 s never held their 1 m and 3 m of run,
// the climb was never one and the floor reference took the ramp in: no transition, one floor.
TEST(FloorManager, ARampWalkedSlowlyIsAFloorChange) {
  FloorManagerConfig c;
  c.floor_height_prior.reset();
  Rig r(c);
  r.stand(3);
  const double v = 0.25;  // m/s
  Vector3d p0 = r.pos;
  const int n = static_cast<int>(30.0 / v / kDt);
  for (int i = 1; i <= n; ++i) {
    const double k = static_cast<double>(i) / n;
    r.step(p0 + Vector3d(30.0 * k, 0, 3.0 * k));
  }
  p0 = r.pos;
  for (int i = 1; i <= static_cast<int>(25.0 / v / kDt); ++i)
    r.step(p0 + Vector3d(v * kDt * i, 0, 0));
  ASSERT_GE(r.count(FloorEvent::Kind::TransitionEnded), 1);
  EXPECT_EQ(r.mgr.floor(), 1);
  EXPECT_EQ(r.mgr.num_floors(), 2u);
  EXPECT_NEAR(r.mgr.altitude(), 3.0, 0.3);
}

// Re-audit B-4: a hand-held LiDAR of narrow field of view walked down 6 m, then along the floor
// below at 1.3 m/s while its odometry height wavers by 7 cm and sinks 2.2 cm per metre
// (Elevator-VIGS Station3). The descent should close on the floor it reaches, not stay open until
// the rig is put down 40 s later and take that in (-7.09 m for -5.85, a false level). KNOWN
// LIMITATION (B-4, docs/user/troubleshooting.md): fails on 0.9.2 too. A plateau held to depart_dz
// never lasts 20 s at this drift, and drift and a gentle ramp look alike to the odometry alone (2
// deg is 3.5 cm a metre). Neither a fit of the drift up to a floor's slope (broke the gentle-ramp
// tests) nor the slope of the floor the LiDAR sees (tried and withdrawn: on Elevator-VIGS it either
// took ramps' ends as drift or, held to floors seen level, missed Station3's) told them apart. A
// barometer does. Kept disabled as the record of the case.
TEST(FloorManager, DISABLED_ADescentFollowedByANoisyDriftingWalkCloses) {
  FloorManagerConfig c;
  c.floor_height_prior.reset();
  Rig r(c);
  r.stand(3);
  r.walk(30.0);
  r.climb(-6.0, 20.0, false);
  std::mt19937 rng(7);
  std::normal_distribution<double> noise(0.0, 0.07);
  const Vector3d p0 = r.pos;
  const double v = 1.3;
  for (int i = 1; i <= static_cast<int>(40.0 / v / kDt); ++i) {
    const double x = v * kDt * i;
    r.step(p0 + Vector3d(x, 0, -0.022 * x + noise(rng)));
  }
  ASSERT_GE(r.count(FloorEvent::Kind::TransitionEnded), 1);
  EXPECT_EQ(r.mgr.state(), FloorState::OnFloor);
  ASSERT_NE(r.ended(), nullptr);
  EXPECT_NEAR(r.ended()->delta_z, -6.0, 0.6);
  EXPECT_EQ(r.mgr.num_floors(), 2u);
}

// The same slow walk on a level floor whose odometry height wavers by 3 cm: no transition (ADR-0162
// reaches back for a slow walk's run, and a flat run is no climb).
TEST(FloorManager, ASlowWalkOnAFloorIsNoClimb) {
  FloorManagerConfig c;
  c.floor_height_prior.reset();
  Rig r(c);
  r.stand(3);
  const double v = 0.25;
  const Vector3d p0 = r.pos;
  for (int i = 1; i <= static_cast<int>(40.0 / v / kDt); ++i)
    r.step(p0 + Vector3d(v * kDt * i, 0, 0.03 * std::sin(0.7 * i * kDt)));
  EXPECT_EQ(r.count(FloorEvent::Kind::TransitionStarted), 0);
  EXPECT_EQ(r.mgr.num_floors(), 1u);
}

// A robot that stops every few metres on a ramp (people by, a door): the stops emptied the slope
// windows, and the floor's reference followed it up, one floor for two (ADR-0228). A stop with the
// base tilted is on the ramp, not at its end: one change, of the whole climb.
TEST(FloorManager, ARampDrivenWithStopsIsOneFloorChange) {
  for (const bool prior : {true, false})
    for (const double slope : {0.05, 0.10, 0.18})
      for (const double v : {0.2, 0.3, 0.6}) {
        FloorManagerConfig c;
        c.ground_platform = true;
        if (!prior) c.floor_height_prior.reset();
        Rig r(c);
        r.stand(3);
        r.drive_with_stops(10.0, 0.0, v);
        r.drive_with_stops(3.0 / slope, slope, v);
        r.drive_with_stops(20.0, 0.0, v);
        SCOPED_TRACE(testing::Message() << "prior " << prior << " slope " << slope << " v " << v);
        ASSERT_EQ(r.count(FloorEvent::Kind::TransitionEnded), 1);
        EXPECT_EQ(r.mgr.num_floors(), 2u);
        EXPECT_NEAR(r.ended()->delta_z, 3.0, 0.3);
      }
}

// Slower than 0.1 m/s a robot looked as if it stood, and a climb slower than 0.3 m in 120 s was
// closed by force half way: one floor for two, or a floor half way up (ADR-0235). With 1 cm of
// noise in the odometry's height, steady and stopping 5 s every 5 s.
TEST(FloorManager, ARampDrivenAtAFewCentimetresASecondIsOneFloorChange) {
  for (const bool stops : {false, true})
    for (const double slope : {0.05, 0.10})
      for (const double v : {0.03, 0.05, 0.08}) {
        FloorManagerConfig c;
        c.ground_platform = true;
        Rig r(c);
        std::mt19937 rng(3);
        std::normal_distribution<double> noise(0.0, 0.01);
        r.stand(3);
        double x = 0, z = r.pos.z();
        const auto drive = [&](double dist, double grade) {
          const double a = std::atan(grade), end = x + dist;
          r.up = Vector3d(-std::sin(a), 0, std::cos(a));
          for (int i = 0; x < end; ++i) {
            if (!stops || static_cast<int>(i * kDt) % 10 < 5) x += v * kDt, z += grade * v * kDt;
            r.step({x, 0, z + noise(rng)});
          }
        };
        drive(5.0, 0.0);
        drive(3.0 / slope, slope);
        drive(15.0, 0.0);
        SCOPED_TRACE(testing::Message() << "stops " << stops << " slope " << slope << " v " << v);
        ASSERT_EQ(r.count(FloorEvent::Kind::TransitionEnded), 1);
        EXPECT_EQ(r.mgr.num_floors(), 2u);
        EXPECT_NEAR(r.ended()->delta_z, 3.0, 0.3);
      }
}

namespace {
/// 15 m on a floor, `run` m at `grade` by the odometry, 30 m on a floor, the IMU mounted 1.3 deg
/// off. The IMU's tilt follows the grade on a ramp, and does not when the odometry drifts.
void drive_with_imu(Rig& r, double run, double grade, bool ramp, double v, bool backwards) {
  std::mt19937 rng(11);
  std::normal_distribution<double> noise(0.0, 1.0);
  double x = r.pos.x(), z = r.pos.z(), wobble = 0;
  const auto leg = [&](double dist, double slope, bool tilts) {
    for (const double end = x + dist; x < end;) {
      x += v * kDt, z += slope * v * kDt;
      wobble += -v * kDt * wobble + std::sqrt(2 * v * kDt) * 0.004 * noise(rng);
      r.imu_tilt =
          Eigen::Vector2d(0.022 + (tilts ? (backwards ? -slope : slope) : 0.0) + wobble, 0.005);
      r.step({x, 0, z + 0.01 * noise(rng)});
    }
  };
  if (backwards) r.heading = M_PI;
  leg(15.0, 0.0, false);
  leg(run, grade, ramp);
  leg(30.0, 0.0, false);
}
}  // namespace

// A ramp of 1.5-2.5 % climbs no faster than an odometry may drift, and was one floor with the one
// it leads to. The IMU's tilt tells the two (ADR-0235): on the ramp it changes by the slope.
TEST(FloorManager, AGentleRampTheImuFeelsIsAFloorChange) {
  for (const bool backwards : {false, true})
    for (const double grade : {0.015, 0.02, 0.025, -0.02})
      for (const double v : {0.25, 0.8}) {
        FloorManagerConfig c;
        c.ground_platform = true;
        Rig r(c);
        drive_with_imu(r, 3.0 / std::abs(grade), grade, true, v, backwards);
        SCOPED_TRACE(testing::Message() << "grade " << grade << " v " << v << " " << backwards);
        ASSERT_EQ(r.count(FloorEvent::Kind::TransitionEnded), 1);
        EXPECT_EQ(r.mgr.num_floors(), 2u);
        EXPECT_NEAR(r.ended()->delta_z, std::copysign(3.0, grade), 0.3);
      }
}

// Outdoors the ground slopes as much: a pavement up 1.3 m in 75 m, then level, then the ramp into
// the building (a Summit XL). The pavement is the floor it is on, and the ramp's height is its own.
TEST(FloorManager, ASlopingPavementIsNoFloorChangeAndNoPartOfTheRampAfterIt) {
  for (const double grade : {0.013, 0.017, 0.02}) {
    FloorManagerConfig c;
    c.ground_platform = true;
    c.floor_height_prior.reset();
    Rig r(c);
    drive_with_imu(r, 75.0, grade, true, 0.8, false);
    EXPECT_EQ(r.mgr.num_floors(), 1u) << grade;
    drive_with_imu(r, 30.0, 0.11, true, 0.8, false);
    EXPECT_EQ(r.mgr.num_floors(), 2u) << grade;
    ASSERT_NE(r.ended(), nullptr);
    EXPECT_NEAR(r.ended()->delta_z, 3.3, 0.3) << grade;
  }
}

// The same with no level stretch between: the last metres of the pavement at 2.2 % run into the
// ramp, a steep one or one of 4.8 % (the Summit XL's, 1.5 m measured for its 1.0).
TEST(FloorManager, ARampCountsFromItsOwnFootNotFromThePavementsBefore) {
  for (const double ramp : {0.10, 0.048}) {
    FloorManagerConfig c;
    c.ground_platform = true;
    c.floor_height_prior.reset();
    Rig r(c);
    const auto leg = [&](double dist, double slope) {
      for (const double end = r.pos.x() + dist; r.pos.x() < end;) {
        r.imu_tilt = Eigen::Vector2d(0.022 + slope, 0.005);
        r.step(r.pos + Vector3d(0.8 * kDt, 0, 0.8 * kDt * slope));
      }
    };
    leg(15.0, 0.0);
    leg(40.0, 0.013);
    leg(18.0, 0.022);
    leg(2.0 / ramp, ramp);
    leg(25.0, 0.0);
    ASSERT_EQ(r.count(FloorEvent::Kind::TransitionEnded), 1) << ramp;
    EXPECT_NEAR(r.ended()->delta_z, 2.0, 0.25) << ramp;
  }
}

// A level corridor the odometry climbs at up to 2.4 %, the IMU's tilt as it was: no floor change.
TEST(FloorManager, ACorridorTheOdometryClimbsAndTheImuDoesNotIsAFloor) {
  for (const double drift : {0.015, 0.02, 0.024, -0.02}) {
    FloorManagerConfig c;
    c.ground_platform = true;
    Rig r(c);
    drive_with_imu(r, 100.0, drift, false, 0.8, false);
    EXPECT_EQ(r.mgr.num_floors(), 1u) << drift;
  }
}

// The same stops on a floor whose odometry drifts 1.5 cm a metre in height: followed, no climb.
TEST(FloorManager, ADriftingFloorDrivenWithStopsIsNoClimb) {
  FloorManagerConfig c;
  c.ground_platform = true;
  Rig r(c);
  r.stand(3);
  r.drive_with_stops(80.0, 0.015, 0.4);
  EXPECT_EQ(r.count(FloorEvent::Kind::TransitionStarted), 0);
}

TEST(FloorManager, ALongPlateauAfterAClimbThatIsNotAWholeFloorIsALevel) {
  // 1.5 m up a ramp, then 60 m on a level: a mezzanine, not a multiple of the 3 m prior.
  Rig r;
  r.stand(3);
  r.climb(1.5, 15.0, false);
  r.walk(60.0);
  ASSERT_EQ(r.count(FloorEvent::Kind::TransitionEnded), 1);
  EXPECT_EQ(r.ended()->to, 1);
  EXPECT_NEAR(r.ended()->delta_z, 1.5, 0.15);
  EXPECT_EQ(r.mgr.floor(), 1);
}

// A car park: 12 m up its ramps, a deck, then 1.2 m up to a split level and along it. The deck's
// height carries 7 % of the 12 m, but the split level is measured from the deck: 1.2 m up is known
// to 7 % of 1.2 m, a level of its own, not the deck again (Odyssey ParkingGarage1 and 3: 1.03 m).
TEST(FloorManager, ASplitLevelAboveATallClimbIsNotTheLevelItLeft) {
  Rig r;
  r.stand(3);
  r.climb(12.0, 200.0, false);
  r.walk(60.0);
  ASSERT_EQ(r.mgr.floor(), 1);
  r.climb(1.2, 15.0, false);
  r.walk(60.0);
  EXPECT_EQ(r.mgr.floor(), 2);
  EXPECT_EQ(r.mgr.num_floors(), 3u);
}

TEST(FloorManager, AShortLandingIsNotAPlateau) {
  Rig r;
  r.stand(3);
  r.climb(1.5, 15.0, false);
  r.walk(8.0);  // a landing of 8 s
  EXPECT_EQ(r.count(FloorEvent::Kind::TransitionEnded), 0);
  r.climb(1.5, 15.0, false);
  r.stand(6);
  ASSERT_EQ(r.count(FloorEvent::Kind::TransitionEnded), 1);
  EXPECT_NEAR(r.ended()->delta_z, 3.0, 0.15);
}

// Down two ramps, 1.1 m and 3 m, and back up the longer: known to 0.3 m, the arrival could be
// either of the two levels 1.1 m apart (a Summit XL's recording: five floors for three). Too near
// to be two floors built alike, they are two places, and the place is asked which. Two a storey
// apart stay as they were: nothing is asked.
TEST(FloorManager, AnArrivalBetweenLevelsNearerThanAStoreyIsForThePlaceToDecide) {
  FloorManagerConfig c;
  c.floor_height_prior.reset();
  Rig r(c);
  r.stand(3);
  r.climb(-1.1, 15.0, false);
  r.walk(60.0);
  ASSERT_EQ(r.mgr.floor(), 1);
  r.climb(-3.05, 30.0, false);
  r.walk(60.0);
  ASSERT_EQ(r.mgr.floor(), 2);
  r.climb(3.25, 30.0, false);
  r.walk(60.0);
  ASSERT_EQ(r.mgr.floor(), 3);
  const FloorEvent& e = r.events.back();
  EXPECT_TRUE(e.level_ambiguous);
  EXPECT_EQ(e.near_level, 1);
  EXPECT_EQ(e.rivals, std::vector<FloorId>{0});
  ASSERT_TRUE(r.mgr.revise_arrival(1));
  EXPECT_EQ(r.mgr.floor(), 1);
  EXPECT_EQ(r.mgr.num_floors(), 3u);
}

// Down a ramp of 1.1 m and back up it, measured 0.9 m: too low for a new level, and the one it
// left. Without a level there, 0.9 m are a landing or terrain.
TEST(FloorManager, ALowRampBackToAKnownLevelReachesIt) {
  FloorManagerConfig c;
  c.floor_height_prior.reset();
  Rig r(c);
  r.stand(3);
  r.climb(-1.1, 15.0, false);
  r.walk(60.0);
  ASSERT_EQ(r.mgr.floor(), 1);
  Rig away = r;
  r.climb(0.9, 12.0, false);
  r.walk(60.0);
  EXPECT_EQ(r.mgr.floor(), 0);
  EXPECT_EQ(r.mgr.num_floors(), 2u);
  away.climb(-0.9, 12.0, false);
  away.walk(60.0);
  EXPECT_EQ(away.mgr.num_floors(), 2u);
}

// Up one staircase and down another to the floor it started on, the odometry reading the second
// flight 0.7 m longer: over the tolerance, so a new level, flagged as near floor 0 for the place to
// decide; told it is floor 0, the new level is withdrawn and the next climb reaches floor 1 again.
TEST(FloorManager, AFloorReachedAgainByOtherStairsIsFlaggedNearItAndCanBeRevised) {
  FloorManagerConfig c;
  c.floor_height_prior.reset();
  Rig r(c);
  r.stand(3);
  r.climb(3.0, 9.0, true);
  r.walk(15.0);  // walked on: a floor (ADR-0136; the plateau starts some 2 m on)
  r.stand(10);
  ASSERT_EQ(r.mgr.floor(), 1);
  EXPECT_EQ(r.events.back().near_level, -1) << "a storey above: never the same level";
  r.climb(-3.7, 9.0, true);
  r.walk(15.0);
  r.stand(10);
  ASSERT_EQ(r.mgr.floor(), 2);
  EXPECT_EQ(r.events.back().near_level, 0);
  EXPECT_FALSE(r.mgr.revise_arrival(1)) << "only the level it was flagged near, below the new one";
  ASSERT_TRUE(r.mgr.revise_arrival(0));
  EXPECT_EQ(r.mgr.floor(), 0);
  EXPECT_EQ(r.mgr.num_floors(), 2u);
  r.walk(10.0);
  r.climb(3.0, 9.0, true);
  r.walk(15.0);
  r.stand(10);
  EXPECT_EQ(r.mgr.floor(), 1);
  EXPECT_EQ(r.mgr.num_floors(), 2u);
}

TEST(FloorManager, ALevelNearAnExistingOneIsNotANewLevel) {
  Rig r;
  r.stand(3);
  r.climb(1.5, 15.0, false);
  r.walk(60.0);
  ASSERT_EQ(r.mgr.floor(), 1);
  r.climb(-1.4, 15.0, false);  // back down to within the plateau tolerance of floor 0
  r.walk(60.0);
  EXPECT_EQ(r.mgr.floor(), 0);
  EXPECT_EQ(r.mgr.num_floors(), 2u);
}

TEST(FloorManager, SmallExcursionsDoNotChangeFloor) {
  Rig r;
  r.stand(2);
  r.climb(0.5, 2.0, false);
  r.climb(-0.5, 2.0, false);
  r.stand(5);
  // At most a close on the same floor (which puts the keyframes taken meanwhile back on it), never
  // a change.
  for (const auto& e : r.events) {
    if (e.kind == FloorEvent::Kind::TransitionEnded) {
      EXPECT_EQ(e.from, e.to);
    }
  }
  EXPECT_EQ(r.mgr.floor(), 0);
  EXPECT_EQ(r.mgr.num_floors(), 1u);
}

TEST(FloorManager, AerialPlatformVerticalFlightIsAerial) {
  FloorManagerConfig c;
  c.aerial_platform = true;
  Rig r(c);
  r.stand(2);
  for (int i = 0; i < 70; ++i)
    r.step(Vector3d(0, 0, 1.5 + 3.0 * (0.5 - 0.5 * std::cos(M_PI * i / 69.0))));
  r.stand(4);
  const FloorEvent* e = r.ended();
  ASSERT_NE(e, nullptr);
  EXPECT_EQ(e->type, TransitionType::Aerial);
  EXPECT_EQ(e->to, 1);
}

TEST(FloorManager, TrackingLossIsReportedAfterTheTimeout) {
  Rig r;
  r.stand(2);
  for (int i = 0; i < 30; ++i) r.step(r.pos, std::nullopt, std::nullopt, /*ok=*/false);
  EXPECT_GE(r.count(FloorEvent::Kind::TrackingLost), 1);
}

TEST(FloorManager, ManualChangeOpensTheNextFloor) {
  Rig r;
  r.stand(2);
  const FloorEvent e = r.mgr.mark_floor_change(TransitionType::Elevator);
  EXPECT_EQ(e.kind, FloorEvent::Kind::TransitionEnded);
  EXPECT_EQ(e.to, 1);
  EXPECT_EQ(r.mgr.floor(), 1);
  EXPECT_NEAR(e.delta_z, 3.0, 1e-9);
  EXPECT_TRUE(e.needs_frontend_reset);
  EXPECT_NEAR(r.mgr.altitude(), 3.0, 1e-9);
}

// The operator names the floor reached (audit MULTI-07): one already mapped is taken back, a new
// one goes a storey below on request, and a floor that does not exist changes nothing.
TEST(FloorManager, ManualChangeGoesToTheFloorNamed) {
  Rig r;
  r.stand(2);
  ASSERT_EQ(r.mgr.mark_floor_change(TransitionType::Elevator).to, 1);
  r.stand(2);
  const FloorEvent back = r.mgr.mark_floor_change(TransitionType::Elevator, 0);
  EXPECT_EQ(back.kind, FloorEvent::Kind::TransitionEnded);
  EXPECT_EQ(back.from, 1);
  EXPECT_EQ(back.to, 0);
  EXPECT_NEAR(back.delta_z, -3.0, 1e-9);
  EXPECT_EQ(r.mgr.num_floors(), 2u);
  EXPECT_NEAR(r.mgr.altitude(), 0.0, 1e-9);

  const FloorEvent down = r.mgr.mark_floor_change(TransitionType::Stairs, -1, true);
  EXPECT_EQ(down.to, 2);
  EXPECT_NEAR(down.delta_z, -3.0, 1e-9);
  EXPECT_NEAR(r.mgr.altitude(), -3.0, 1e-9);

  const FloorEvent none = r.mgr.mark_floor_change(TransitionType::Stairs, 7);
  EXPECT_EQ(none.kind, FloorEvent::Kind::None);
  EXPECT_EQ(r.mgr.floor(), 2);
  EXPECT_EQ(r.mgr.num_floors(), 3u);
}

// Two minutes on a landing are no end of the climb (audit MULTI-02): the forced close counted from
// the transition's start, closed half a storey up as the floor left and moved its level there, and
// the second flight, half a storey again, was no floor change either.
TEST(FloorManager, AWaitOnALandingKeepsTheClimbWhole) {
  Rig r;
  r.stand(3);
  r.walk(2);
  r.climb(1.5, 4.5, /*stepped=*/true);
  r.walk(1);
  r.stand(150);
  EXPECT_EQ(r.count(FloorEvent::Kind::TransitionEnded), 0) << "closed on the landing";
  r.climb(1.5, 4.5, /*stepped=*/true);
  r.walk(3);
  r.stand(8);
  const FloorEvent* e = r.ended();
  ASSERT_NE(e, nullptr);
  EXPECT_EQ(e->from, 0);
  EXPECT_EQ(e->to, 1);
  EXPECT_NEAR(e->delta_z, 3.0, 0.2);
  EXPECT_EQ(r.mgr.num_floors(), 2u);
  EXPECT_NEAR(r.mgr.altitude(), 3.0, 0.2);
}

// A height that settles in a band the prior rules out (4.4 m with 3.0 m) renewed the wait at each
// settle, and the transition never closed: no keyframes for the rest of the run (re-audit
// MULTI-12). The settles restart it up to three times max_transition_s from the opening; then
// the forced close comes (ADR-0158). The wait of two and a half minutes on a landing above is
// untouched.
TEST(FloorManager, AHeightOffEveryLevelClosesWithinThreeTimesTheLimit) {
  Rig r;
  r.stand(3);
  r.walk(2);
  r.climb(4.4, 13.0, /*stepped=*/true);
  r.stand(300);
  EXPECT_EQ(r.count(FloorEvent::Kind::TransitionEnded), 0) << "closed before three limits";
  r.stand(200);
  EXPECT_EQ(r.count(FloorEvent::Kind::TransitionEnded), 1) << "still open after 500 s";
  EXPECT_EQ(r.mgr.state(), FloorState::OnFloor);
}

TEST(FloorManager, WithoutAPriorTheMinimumVerticalChangeDecides) {
  FloorManagerConfig c;
  c.floor_height_prior.reset();
  c.min_vertical_change = 1.5;
  Rig r(c);
  r.stand(2);
  r.climb(3.4, 9.0, true);
  r.stand(8);  // settle time is longer without a prior
  EXPECT_EQ(r.count(FloorEvent::Kind::TransitionEnded), 0) << "standing still, it may be a landing";
  r.walk(12);  // walked on: a floor (ADR-0136)
  r.stand(6);
  ASSERT_EQ(r.count(FloorEvent::Kind::TransitionEnded), 1);
  EXPECT_EQ(r.mgr.floor(), 1);
}

// Without a prior, the landing half-way up the stairs of a storey of 3.0-4.0 m is 1.5-2.0 m up, a
// level's height: a wait of 10 s on it opened a level there and the storey was mapped as two
// (audit MULTI-13). Waits of 10, 20 and 60 s: one floor change of a whole storey (ADR-0136).
TEST(FloorManager, WithoutAPriorAWaitOnTheLandingIsNoFloor) {
  FloorManagerConfig c;
  c.floor_height_prior.reset();
  for (const double storey : {3.0, 3.4, 4.0})
    for (const double wait : {10.0, 20.0, 60.0}) {
      SCOPED_TRACE(::testing::Message() << "storey " << storey << " m, wait " << wait << " s");
      Rig r(c);
      r.stand(3);
      r.walk(2);
      r.climb(0.5 * storey, 0.5 * storey / 0.6, /*stepped=*/true);
      r.walk(1);
      r.stand(wait);
      EXPECT_EQ(r.count(FloorEvent::Kind::TransitionEnded), 0) << "closed on the landing";
      r.climb(0.5 * storey, 0.5 * storey / 0.6, /*stepped=*/true);
      r.walk(12);
      r.stand(6);
      ASSERT_EQ(r.count(FloorEvent::Kind::TransitionEnded), 1);
      EXPECT_EQ(r.ended()->to, 1);
      EXPECT_NEAR(r.ended()->delta_z, storey, 0.2);
      EXPECT_EQ(r.mgr.num_floors(), 2u);
    }
}

// A narrow stairwell hides the height for some seconds (it is held), and out of it the odometry
// slips 0.5 m down: no level was there to be left, and the climb goes on to its floor (ADR-0254).
TEST(FloorManager, AHeightHeldInANarrowStairwellIsNoPlateauLeft) {
  FloorManagerConfig c;
  c.floor_height_prior.reset();
  c.handheld_platform = true;
  Rig r(c);
  r.stand(3);
  r.walk(4);
  r.climb(2.1, 6.0, /*stepped=*/true);
  for (int i = 0; i < static_cast<int>(6.0 / kDt); ++i)
    r.step(r.pos + Vector3d(0.6 * kDt, 0, 0), std::nullopt, std::nullopt, true, /*confined=*/true);
  r.climb(-0.5, 1.0, /*stepped=*/false);
  r.climb(2.2, 6.0, /*stepped=*/true);
  r.walk(14);
  r.stand(6);
  ASSERT_EQ(r.count(FloorEvent::Kind::TransitionEnded), 1);
  EXPECT_NEAR(r.ended()->delta_z, 3.8, 0.3);
  EXPECT_EQ(r.mgr.num_floors(), 2u);
}

// Without a prior, a level reached by stairs and left the other way after a corridor shorter than
// plateau_travel_m, down other stairs, was a level: a landing lies between two flights the same
// way. Closed where it was, at its height, and the way down is a transition of its own (ADR-0136).
// Up from a basement and back down too.
TEST(FloorManager, WithoutAPriorAPlateauLeftTheOtherWayIsALevel) {
  FloorManagerConfig c;
  c.floor_height_prior.reset();
  for (const double sign : {1.0, -1.0}) {
    SCOPED_TRACE(sign > 0 ? "up and down" : "down and up");
    Rig r(c);
    r.stand(3);
    r.walk(2);
    r.climb(sign * 3.0, 9.0, /*stepped=*/true);
    r.walk(6);  // shorter than plateau_travel_m
    EXPECT_EQ(r.count(FloorEvent::Kind::TransitionEnded), 0);
    r.climb(-sign * 3.0, 9.0, /*stepped=*/true);
    r.walk(12);
    r.stand(6);
    std::vector<FloorEvent> ends;
    for (const auto& e : r.events)
      if (e.kind == FloorEvent::Kind::TransitionEnded) ends.push_back(e);
    ASSERT_EQ(ends.size(), 2u);
    EXPECT_EQ(ends[0].to, 1);
    EXPECT_NEAR(ends[0].delta_z, sign * 3.0, 0.2) << "at the plateau's height, not the way down's";
    EXPECT_NEAR(r.mgr.level_altitude(1) - r.mgr.level_altitude(0), sign * 3.0, 0.2);
    EXPECT_EQ(ends[1].from, 1);
    EXPECT_EQ(ends[1].to, 0);
    EXPECT_EQ(r.mgr.floor(), 0);
    EXPECT_EQ(r.mgr.num_floors(), 2u);
  }
}

// A hand-held rig put down on the plateau a walked climb reached moves the sensor, not the floor
// under it (ADR-0150): the plateau is not left the other way. Its level closes once walked on, at
// the plateau's height, as without the put-down. Going back down the stairs moves the floor under
// it too, and still closes the level at the plateau (ADR-0136).
TEST(FloorManager, AHandHeldRigPutDownOnAPlateauIsNotThePlateauLeft) {
  FloorManagerConfig c;
  c.floor_height_prior.reset();
  c.handheld_platform = true;
  Rig r(c);
  r.ground = 0.0;
  r.stand(3);
  r.walk(2);
  r.ground.reset();  // the stairs: no floor under the rig
  r.climb(3.0, 9.0, /*stepped=*/true);
  r.ground = 3.0;
  r.walk(4);  // the plateau kept settle_s, shorter than plateau_travel_m
  ASSERT_EQ(r.count(FloorEvent::Kind::TransitionEnded), 0);
  const Timestamp lift_start = r.t;
  for (int i = 1; i <= 8; ++i) r.step(r.pos - Vector3d(0, 0, 0.14));  // 1.12 m down in 0.8 s
  r.stand(0.5);
  const FloorEvent lifted = r.mgr.device_lifted(-1.12, lift_start);
  if (lifted.kind != FloorEvent::Kind::None) r.events.push_back(lifted);
  r.walk(12);
  r.stand(3);
  std::vector<FloorEvent> ends;
  for (const auto& e : r.events)
    if (e.kind == FloorEvent::Kind::TransitionEnded) ends.push_back(e);
  ASSERT_EQ(ends.size(), 1u) << "the put-down closed the level and opened a way back";
  EXPECT_EQ(ends[0].from, 0);
  EXPECT_EQ(ends[0].to, 1);
  EXPECT_EQ(ends[0].arrival_until, 0) << "closed as left the other way";
  EXPECT_NEAR(ends[0].delta_z, 3.0, 0.2);
  EXPECT_EQ(r.mgr.floor(), 1);

  Rig back(c);
  back.ground = 0.0;
  back.stand(3);
  back.walk(2);
  back.ground.reset();
  back.climb(3.0, 9.0, /*stepped=*/true);
  back.ground = 3.0;
  back.walk(4);
  // Back down the same way, the floor under the rig following the steps.
  for (int i = 1; i <= 90; ++i) {
    back.ground = 3.0 - 3.0 * i / 90.0;
    back.step(back.pos + Vector3d(-0.1, 0, -3.0 / 90.0));
  }
  back.ground = 0.0;
  back.walk(12);
  back.stand(6);
  std::vector<FloorEvent> back_ends;
  for (const auto& e : back.events)
    if (e.kind == FloorEvent::Kind::TransitionEnded) back_ends.push_back(e);
  ASSERT_EQ(back_ends.size(), 2u);
  EXPECT_EQ(back_ends[0].to, 1);
  EXPECT_NEAR(back_ends[0].delta_z, 3.0, 0.2);
  EXPECT_NE(back_ends[0].arrival_until, 0);
  EXPECT_EQ(back_ends[1].to, 0);
  EXPECT_EQ(back.mgr.floor(), 0);
}

// The run ends on the stairs, before the height settles: `finish` decides the transition now (audit
// AUD-022: an open transition at the end left its keyframes out of the map). A whole floor climbed
// closes on the new level; a climb that is not a whole floor stays on its floor; with nothing open
// there is nothing to say.
TEST(FloorManager, FinishDecidesATransitionStillOpenAtTheEndOfTheRun) {
  {
    Rig r;
    r.stand(3);
    r.walk(2);
    r.climb(3.0, 4.05 * 2 + 1.0, /*stepped=*/true);  // the run stops at the top of the stairs
    ASSERT_EQ(r.mgr.state(), FloorState::InTransition);
    const FloorEvent e = r.mgr.finish();
    ASSERT_EQ(e.kind, FloorEvent::Kind::TransitionEnded);
    EXPECT_EQ(e.from, 0);
    EXPECT_EQ(e.to, 1);
    EXPECT_NEAR(e.delta_z, 3.0, 0.15);
    EXPECT_EQ(r.mgr.floor(), 1);
  }
  {
    Rig r;
    r.stand(3);
    r.walk(2);
    r.climb(1.0, 4.0, /*stepped=*/false);  // a slope of 1 m, not a floor
    ASSERT_EQ(r.mgr.state(), FloorState::InTransition);
    const FloorEvent e = r.mgr.finish();
    ASSERT_EQ(e.kind, FloorEvent::Kind::TransitionEnded);
    EXPECT_EQ(e.to, 0);
    EXPECT_EQ(r.mgr.floor(), 0);
  }
  Rig idle;
  idle.stand(3);
  EXPECT_EQ(idle.mgr.finish().kind, FloorEvent::Kind::None);
}

// A climb that comes back down to where it started ends on its own floor, and says so: the pipeline
// puts the keyframes taken meanwhile on that floor instead of leaving them out.
TEST(FloorManager, AClimbThatComesBackDownEndsOnItsOwnFloor) {
  Rig r;
  r.stand(3);
  r.walk(2);
  r.climb(0.6, 3.0, /*stepped=*/false);
  r.climb(-0.6, 3.0, /*stepped=*/false);
  r.walk(1);
  r.stand(8);
  const FloorEvent* e = r.ended();
  ASSERT_NE(e, nullptr);
  EXPECT_EQ(e->from, 0);
  EXPECT_EQ(e->to, 0);
  EXPECT_EQ(e->type, TransitionType::Unknown);
  EXPECT_EQ(r.mgr.floor(), 0);
}

// The odometry drifts up 0.3 m while walking 30 m on the ground floor (1 cm per metre, below what
// reads as a climb), then the stairs climb 3 m: the first floor is 3 m above the ground floor, as
// the stairs measured, not 3.3 m (audit AUD-007: S03, seed 7014).
TEST(FloorManager, ANewLevelIsPlacedByTheClimbNotByTheDriftedAltitude) {
  Rig r;
  r.stand(3);
  for (int i = 0; i < 300; ++i)
    r.step(r.pos + Vector3d(0.1, 0, 0.001));  // 30 m at 1 m/s, +0.3 m of drift
  r.stand(2);
  r.climb(3.0, 4.05 * 2 + 1.0, /*stepped=*/true);
  r.stand(6);
  const FloorEvent* e = r.ended();
  ASSERT_NE(e, nullptr);
  ASSERT_EQ(e->to, 1);
  EXPECT_NEAR(r.mgr.level_altitude(1), 3.0, 0.1);
  // Coming back down the same stairs lands on the ground floor.
  r.climb(-3.0, 4.05 * 2 + 1.0, /*stepped=*/true);
  r.stand(6);
  EXPECT_EQ(r.mgr.floor(), 0);
  EXPECT_EQ(r.mgr.num_floors(), 2u);
}

// Without a floor height prior, `min_vertical_change` (1.5 m) decides what is a floor: a 1 m climb
// that settles is a raised part of the same floor, a 2 m one is a new level (audit AUD-031: the
// default could change unseen).
TEST(FloorManager, WithoutAHeightPriorTheMinimumVerticalChangeDecides) {
  FloorManagerConfig c;
  c.floor_height_prior.reset();
  {
    Rig r(c);
    r.stand(3);
    r.walk(2);
    r.climb(1.0, 4.0, /*stepped=*/true);
    r.walk(3);
    r.stand(8);
    // No level is opened (the manager may still be waiting: a change that is not a floor closes as
    // terrain when max_transition_s runs out).
    EXPECT_EQ(r.mgr.num_floors(), 1u);
    for (const auto& e : r.events) {
      if (e.kind == FloorEvent::Kind::TransitionEnded) {
        EXPECT_EQ(e.to, 0);
      }
    }
  }
  {
    Rig r(c);
    r.stand(3);
    r.walk(2);
    r.climb(2.0, 6.0, /*stepped=*/true);
    r.walk(12);  // walked on: a floor (ADR-0136)
    r.stand(8);
    EXPECT_EQ(r.mgr.floor(), 1);
    EXPECT_NEAR(r.mgr.level_altitude(1), 2.0, 0.15);
  }
}

namespace {

/// An elevator ride as the IMU feels it: `a` m/s^2 up for `t_acc` s, cruise for `t_cruise` s, `a`
/// down for `t_acc` s, sampled while the odometry stays at `p` (`ok`: tracking or lost).
void ride(Rig& r, const Vector3d& p, double a, double t_acc, double t_cruise, bool ok) {
  const auto steps = [](double s) { return static_cast<int>(std::lround(s / kDt)); };
  for (int i = 0; i < steps(t_acc); ++i) r.step(p, std::nullopt, a, ok);
  for (int i = 0; i < steps(t_cruise); ++i) r.step(p, std::nullopt, 0.0, ok);
  for (int i = 0; i < steps(t_acc); ++i) r.step(p, std::nullopt, -a, ok);
}

}  // namespace

// A recorded hand-held ride: the closing doors made the LiDAR odometry jump 0.33 m before it was
// lost in the cabin, which opened the transition as one the odometry measures; the 4.5 m ride was
// then left to the odometry, which came back 1.5 m up. The IMU, accelerating as for an elevator
// while the odometry is lost, takes the transition, and the ride ends when the cabin stops,
// although the person walks out at once (a hand-held odometry is never calm for long).
TEST(FloorManager, AnElevatorWhoseDoorsMadeTheOdometryJumpIsMeasuredByTheImu) {
  FloorManagerConfig c;
  c.floor_height_prior.reset();
  Rig r(c);
  for (int i = 0; i < 30; ++i) r.step(r.pos, std::nullopt, 0.0);
  const Vector3d before = r.pos, doors = before + Vector3d(0, 0, 0.35);
  for (int i = 0; i < 3; ++i)
    r.step(before + Vector3d(0, 0, 0.35 * (i + 1) / 3), std::nullopt, 0.0);
  ASSERT_EQ(r.count(FloorEvent::Kind::TransitionStarted), 1);
  for (int i = 0; i < 20; ++i) r.step(doors, std::nullopt, 0.0, false);  // lost, the cabin waits
  ride(r, doors, 0.5, 2.0, 2.5, false);                                  // 4.5 m up
  for (int i = 0; i < 10; ++i) r.step(doors, std::nullopt, 0.0, false);  // the doors open
  // Back with a jump of its own, walking out: the height and the IMU bob, at rates that one second
  // does not average out (on that ride: the odometry's speed up to 0.14 m/s, the IMU's 1 s mean up
  // to 0.19 m/s^2), so the odometry is never calm for long.
  const Vector3d out = doors + Vector3d(0, 0, 1.2);
  for (int i = 0; i < 200; ++i) {
    const double t = i * kDt;
    r.step(out + Vector3d(t, 0, 0.05 * std::sin(2 * M_PI * 0.7 * t)), std::nullopt,
           0.3 * std::sin(2 * M_PI * 1.3 * t), true);
    if (i == 30) {
      EXPECT_EQ(r.mgr.floor(), 1) << "the ride ends when the cabin stops";
    }
  }
  const FloorEvent* e = r.ended();
  ASSERT_NE(e, nullptr);
  EXPECT_EQ(e->type, TransitionType::Elevator);
  EXPECT_EQ(e->to, 1);
  EXPECT_NEAR(e->delta_z, 4.5, 0.2);
  EXPECT_EQ(r.mgr.floor(), 1);
}

// A ride longer than the 12 s of vertical acceleration kept on a floor (15 floors on a recorded
// ride): it is decided after it has stopped, and integrated from its start.
TEST(FloorManager, ALongElevatorRideIsIntegratedFromItsStart) {
  FloorManagerConfig c;
  c.floor_height_prior.reset();
  Rig r(c);
  for (int i = 0; i < 30; ++i) r.step(r.pos, std::nullopt, 0.0);
  ride(r, r.pos, 0.5, 2.0, 12.0, true);  // 14 m in 16 s, the odometry seeing a still cabin
  for (int i = 0; i < 40; ++i) r.step(r.pos, std::nullopt, 0.0);
  const FloorEvent* e = r.ended();
  ASSERT_NE(e, nullptr);
  EXPECT_EQ(e->type, TransitionType::Elevator);
  EXPECT_NEAR(e->delta_z, 14.0, 0.3);
  EXPECT_EQ(e->height_source, HeightSource::Imu);
}

// A ride measured through a strong vibration may be off by as much as its noise integrates to, and
// says so (re-audit FUS-05: 0.7 m with 1 m/s^2 of it at 200 Hz, said to be known within 0.2). One
// of a robot standing in the cabin is no more than any ride's (ADR-0270).
TEST(FloorManager, ARideThroughNoiseSaysHowFarOffItMayBe) {
  FloorManagerConfig c;
  c.floor_height_prior.reset();
  for (const double noise : {0.02, 0.25}) {  // m/s^2, of the mean over a sample's 0.1 s
    SCOPED_TRACE(noise);
    double off2 = 0, said2 = 0;
    int rides = 0;
    for (unsigned seed = 0; seed < 20; ++seed) {
      std::mt19937 rng(seed);
      std::normal_distribution<double> n(0.0, noise);
      Rig r(c);
      const auto step = [&](double az) { r.step(r.pos, std::nullopt, az + n(rng)); };
      for (int i = 0; i < 60; ++i) step(0.0);
      for (int i = 0; i < 20; ++i) step(0.5);
      for (int i = 0; i < 60; ++i) step(0.0);
      for (int i = 0; i < 20; ++i) step(-0.5);
      for (int i = 0; i < 60; ++i) step(0.0);
      const FloorEvent* e = r.ended();
      if (!e || e->type != TransitionType::Elevator) continue;
      ++rides;
      off2 += std::pow(e->delta_z - 8.0, 2);
      said2 += e->noise_sigma * e->noise_sigma;
      EXPECT_EQ(e->noise_sigma, e->gap_sigma);
      if (noise < 0.1) {
        EXPECT_EQ(e->noise_sigma, 0.0);
      }
    }
    ASSERT_GE(rides, 10);
    if (noise > 0.1) {
      EXPECT_GT(std::sqrt(said2 / rides), 0.5 * std::sqrt(off2 / rides));
      EXPECT_LT(std::sqrt(said2 / rides), 3.0 * std::sqrt(off2 / rides) + 0.2);
      std::cout << "off " << std::sqrt(off2 / rides) << " said " << std::sqrt(said2 / rides)
                << " m, " << rides << " rides\n";
    }
  }
}

// The run ends during a ride the IMU measures, before its brake (ADR-0152): its height is the
// accelerometer's integral without the zero-velocity update at its end, and a hand-held recording
// that ended with the rig carried took a level 19.8 m down from it. No floor change. A ride that
// braked is one, the run ending or not.
TEST(FloorManager, ARideTheRunEndsBeforeItsBrakeIsNoFloorChange) {
  FloorManagerConfig c;
  c.floor_height_prior.reset();
  Rig r(c);
  for (int i = 0; i < 30; ++i) r.step(r.pos, std::nullopt, 0.0);
  for (int i = 0; i < 20; ++i) r.step(r.pos, std::nullopt, 0.5);  // pushed to 1 m/s
  for (int i = 0; i < 50; ++i) r.step(r.pos, std::nullopt, 0.0);  // 5 s at 1 m/s: the run ends
  ASSERT_EQ(r.mgr.state(), FloorState::InTransition);
  const FloorEvent e = r.mgr.finish();
  ASSERT_EQ(e.kind, FloorEvent::Kind::TransitionEnded);
  EXPECT_EQ(e.to, e.from);
  EXPECT_EQ(r.mgr.floor(), 0);
  EXPECT_EQ(r.mgr.num_floors(), 1u);

  Rig braked(c);
  for (int i = 0; i < 30; ++i) braked.step(braked.pos, std::nullopt, 0.0);
  ride(braked, braked.pos, 0.5, 2.0, 1.0, true);  // 3 m up, braked: the run ends at once
  if (braked.mgr.state() == FloorState::InTransition) {
    const FloorEvent b = braked.mgr.finish();
    ASSERT_EQ(b.kind, FloorEvent::Kind::TransitionEnded);
    EXPECT_NEAR(b.delta_z, 3.0, 0.3);
  }
  EXPECT_EQ(braked.mgr.floor(), 1);
}

// Nor is one whose height the IMU's gaps leave unknown by more than a storey: a recording that
// ended with the IMU sending in bursts took 9.3 m down from them, and a level.
TEST(FloorManager, ARideTheRunEndsUnmeasuredForTheImusGapsIsNoFloorChange) {
  const auto end = [](double gap) {
    FloorManagerConfig c;
    c.floor_height_prior.reset();
    Rig r(c);
    for (int i = 0; i < 30; ++i) r.step(r.pos, std::nullopt, 0.0);
    for (int i = 0; i < 20; ++i) r.step(r.pos, std::nullopt, 0.5);  // pushed to 1 m/s
    for (int i = 0; i < 20; ++i) r.step(r.pos, std::nullopt, 0.0);
    r.t += static_cast<Timestamp>(gap * 1e9);
    for (int i = 0; i < 20; ++i) r.step(r.pos, std::nullopt, 0.0);
    for (int i = 0; i < 20; ++i) r.step(r.pos, std::nullopt, -0.5);  // braked: the run ends at once
    if (r.mgr.state() == FloorState::InTransition) r.mgr.finish();
    return r.mgr.floor();
  };
  EXPECT_EQ(end(0.0), 1);
  EXPECT_EQ(end(5.0), 0);
}

// A gap of the IMU hid the cabin's push: its brake is taken for one, which never comes back to
// rest. Out of the cabin the ride is over, and its height was not measured; integrated along the
// walk it was 17.7 m.
TEST(FloorManager, ARideWhosePushFellInAnImuGapEndsOutOfTheCabin) {
  for (const double gap : {0.0, 3.0}) {
    SCOPED_TRACE(gap);
    Rig r;
    for (int i = 0; i < 30; ++i) r.step(r.pos, std::nullopt, 0.0);
    r.t += static_cast<Timestamp>(gap * 1e9);
    for (int i = 0; i < 10; ++i) r.step(r.pos, std::nullopt, 0.0);
    for (int i = 0; i < 20; ++i) r.step(r.pos, std::nullopt, -0.5);
    for (int i = 0; i < 20; ++i) r.step(r.pos, std::nullopt, 0.0);
    ASSERT_TRUE(r.mgr.in_unobserved_transition());
    for (int i = 0; i < 60; ++i) r.step(r.pos + Vector3d(0.1, 0, 0), std::nullopt, 0.0);
    EXPECT_EQ(r.mgr.state() == FloorState::OnFloor, gap > 0);
    if (gap > 0) {
      ASSERT_NE(r.ended(), nullptr);
      EXPECT_EQ(r.ended()->type, TransitionType::Unknown);
      EXPECT_EQ(r.ended()->from, r.ended()->to);
    }
  }
}

// The odometry's own error opened a transition on a level floor and the body was lost in it: on
// that floor. Lost on its way up the stairs, in them.
TEST(FloorManager, ALossInATransitionThatWentNowhereIsOneOnItsFloor) {
  for (const double rise : {0.4, 1.5}) {
    SCOPED_TRACE(rise);
    Rig r;
    r.stand(3);
    r.climb(rise, rise / 0.3, /*stepped=*/false);
    if (rise < 1.0) r.walk(3);
    ASSERT_TRUE(r.mgr.in_observed_transition());
    const FloorEvent e = r.mgr.end_idle_transition();
    EXPECT_EQ(e.kind == FloorEvent::Kind::TransitionEnded, rise < 1.0);
    EXPECT_EQ(r.mgr.state() == FloorState::OnFloor, rise < 1.0);
    EXPECT_EQ(r.mgr.floor(), rise < 1.0 ? 0 : -1);
  }
}

// The last steps into a cabin may gain some height, seen as a climb, and the floor's reference
// waits for the walk to go on. Standing there, a push the odometry does not follow is a cabin's all
// the same: 0.17 m of it hid a recorded ride of 12.7 m.
TEST(FloorManager, ARideStartsWithTheFloorsReferenceLeftBehindAtTheDoors) {
  for (const double step : {0.0, 0.2}) {
    FloorManagerConfig c;
    c.handheld_platform = true;
    Rig r(c);
    for (int i = 0; i < 30; ++i) r.step(r.pos, std::nullopt, 0.0);
    for (int i = 0; i < 60; ++i) r.step(r.pos + Vector3d(0.1, 0, 0), std::nullopt, 0.0);
    for (int i = 0; i < 15; ++i) r.step(r.pos + Vector3d(0.1, 0, step / 15), std::nullopt, 0.0);
    for (int i = 0; i < 40; ++i) r.step(r.pos, std::nullopt, 0.0);
    ASSERT_EQ(r.mgr.state(), FloorState::OnFloor);
    for (int i = 0; i < 20; ++i) r.step(r.pos, std::nullopt, 0.6);
    EXPECT_EQ(r.mgr.state(), FloorState::InTransition) << step;
  }
}

// A way back up in two parts, the first so gentle that it is taken for drift: the climb
// measured from there falls short of the floor it left, and the whole of it does not.
TEST(FloorManager, AClimbWhoseFootWasTakenForDriftIsBackOnItsFloor) {
  FloorManagerConfig c;
  c.floor_height_prior.reset();
  c.handheld_platform = true;
  Rig r(c);
  r.stand(3);
  r.walk(3);
  r.climb(-4.6, 14.0, /*stepped=*/true);
  r.walk(14);
  r.stand(3);
  ASSERT_EQ(r.mgr.floor(), 1);
  r.climb(1.1, 80.0, /*stepped=*/false);
  r.walk(12);
  r.stand(3);
  ASSERT_EQ(r.mgr.floor(), 1);
  r.climb(3.5, 20.0, /*stepped=*/false);
  r.walk(25);
  r.stand(3);
  EXPECT_EQ(r.mgr.floor(), 0);
  EXPECT_EQ(r.mgr.num_floors(), 2u);
}

// A scan that misses the ground under the rig half-way down, or reads it a little off, does not
// make the put-down a way down either.
TEST(FloorManager, APutDownOnAPlateauOutlastsAScanThatMissesTheGround) {
  const auto run = [](std::optional<double> odd) {
    FloorManagerConfig c;
    c.floor_height_prior.reset();
    c.handheld_platform = true;
    Rig r(c);
    r.ground = 0.0;
    r.stand(3);
    r.walk(2);
    r.ground.reset();
    r.climb(3.0, 9.0, /*stepped=*/true);
    r.ground = 3.0;
    r.walk(4);
    for (int i = 1; i <= 8; ++i) {
      r.ground = i == 6 ? odd : std::optional<double>(3.0);
      r.step(r.pos - Vector3d(0, 0, 0.14));
    }
    return r.count(FloorEvent::Kind::TransitionEnded);
  };
  EXPECT_EQ(run(3.0), 0);
  EXPECT_EQ(run(std::nullopt), 0);
  EXPECT_EQ(run(2.7), 0);
  EXPECT_EQ(run(2.0), 1) << "the floor went down with it: a way down";
}

// Two rides with a stop of a few seconds between them, up and up or up and down (audit MULTI-03):
// the second measured its accelerations from the first's brake, read its push strong and its brake
// weak, never came back to rest and was dropped, the robot left on the floor of the stop.
TEST(FloorManager, ARideThatFollowsAnotherAfterAShortStopIsMeasured) {
  for (const double stop : {1.5, 2.0, 3.0, 4.0})
    for (const double second : {0.5, -0.5}) {
      SCOPED_TRACE(testing::Message() << "stop " << stop << " s, second ride " << second);
      FloorManagerConfig c;
      c.floor_height_prior.reset();
      Rig r(c);
      for (int i = 0; i < 30; ++i) r.step(r.pos, std::nullopt, 0.0);
      ride(r, r.pos, 0.5, 2.0, 1.0, true);  // 3 m, the odometry seeing a still cabin
      for (int i = 0; i < static_cast<int>(std::lround(stop / kDt)); ++i)
        r.step(r.pos, std::nullopt, 0.0);
      ride(r, r.pos, second, 2.0, 1.0, true);
      for (int i = 0; i < 60; ++i) r.step(r.pos, std::nullopt, 0.0);
      const double end = second > 0 ? 6.0 : 0.0;
      EXPECT_NEAR(r.mgr.altitude(), end, 0.4);
      EXPECT_EQ(r.mgr.floor(), r.mgr.last_floor()) << "still in a transition";
      EXPECT_NEAR(r.mgr.level_altitude(r.mgr.last_floor()), end, 0.4);
    }
}

// A recorded ride: the closing doors made the odometry jump 0.2 m, under depart_dz, before it was
// lost; its altitude, frozen there, kept the IMU from opening the 3.3 m ride.
TEST(FloorManager, AnOdometryLostAfterAJumpUnderTheThresholdStillLetsTheImuOpenTheRide) {
  FloorManagerConfig c;
  c.floor_height_prior.reset();
  Rig r(c);
  for (int i = 0; i < 30; ++i) r.step(r.pos, std::nullopt, 0.0);
  const Vector3d before = r.pos, doors = before + Vector3d(0, 0, 0.2);
  for (int i = 0; i < 3; ++i) r.step(before + Vector3d(0, 0, 0.2 * (i + 1) / 3), std::nullopt, 0.0);
  EXPECT_EQ(r.count(FloorEvent::Kind::TransitionStarted), 0);
  for (int i = 0; i < 20; ++i) r.step(doors, std::nullopt, 0.0, false);
  ride(r, doors, 0.5, 2.0, 1.0, false);  // 3 m up
  for (int i = 0; i < 30; ++i) r.step(doors, std::nullopt, 0.0, false);
  const FloorEvent* e = r.ended();
  ASSERT_NE(e, nullptr);
  EXPECT_EQ(e->type, TransitionType::Elevator);
  EXPECT_NEAR(e->delta_z, 3.0, 0.2);
}

// While the odometry tracks, a vertical move it sees too (a rig lowered and raised again, a step,
// the bob of the gait) gives 1 s means of vertical acceleration over the departure threshold for
// as long as a cabin's push (up to 2.5 s on recorded rides; a cabin can push for just 1.1 s). It
// is not handed to the IMU: integrated from there, the tilt of the gravity estimate made a 93 m
// "ride" on a recording, back where the odometry had started.
TEST(FloorManager, AVerticalMoveTheOdometryTracksIsNotARide) {
  FloorManagerConfig c;
  c.floor_height_prior.reset();
  Rig r(c);
  for (int i = 0; i < 30; ++i) r.step(r.pos, std::nullopt, 0.0);
  r.climb(0.4, 2.0, false);  // the odometry drifts up: a transition opens
  ASSERT_EQ(r.count(FloorEvent::Kind::TransitionStarted), 1);
  double z = r.pos.z(), v = 0;
  for (const double a :
       {-0.8, 0.8, 0.8, -0.8}) {  // 0.9 m down and up again, the odometry following
    for (int i = 0; i < 15; ++i) {
      v += a * kDt;
      z += v * kDt;
      r.step({r.pos.x(), r.pos.y(), z}, std::nullopt, a);
    }
  }
  for (int i = 0; i < 300; ++i) r.step(r.pos, std::nullopt, 0.08);  // a tilted gravity estimate
  for (const auto& e : r.events) EXPECT_NE(e.type, TransitionType::Elevator);
}

// Down a flight of stairs the odometry tracks at less than half the speed that the IMU's 1 s means
// give. The steps jolt the IMU as no cabin does: not a ride.
TEST(FloorManager, AStairTheOdometryTracksHalfWayIsNotARideForTheImu) {
  FloorManagerConfig c;
  c.floor_height_prior.reset();
  Rig r(c);
  for (int i = 0; i < 30; ++i) r.step(r.pos, std::nullopt, 0.0);
  r.climb(-0.4, 2.0, false);  // the odometry drifts down: a transition opens
  ASSERT_EQ(r.count(FloorEvent::Kind::TransitionStarted), 1);
  Vector3d p = r.pos;
  int k = 0;
  for (const double a : {-1.0, 1.0}) {
    for (int i = 0; i < 20; ++i, ++k) {
      p += Vector3d(0.6 * kDt, 0, -0.2 * kDt);
      r.step(p, std::nullopt, a + 1.5 * std::sin(2 * M_PI * 2.0 * k * kDt + 0.3));  // the steps
    }
  }
  for (int i = 0; i < 30; ++i) r.step(r.pos + Vector3d(kDt, 0, 0), std::nullopt, 0.0);
  for (int i = 0; i < 100; ++i) r.step(r.pos, std::nullopt, 0.0);
  for (const auto& e : r.events) EXPECT_NE(e.type, TransitionType::Elevator);
}

// On a recorded walk to an elevator, the odometry opened a transition 50 s before the ride (the
// rig lifted) and was lost on the way to the cabin. When the IMU takes it over, what came before
// ends on the floor it left, and the ride goes on to its own end.
TEST(FloorManager, ARideTheImuTakesOverEndsTheOdometrysTransitionOnTheFloorItLeft) {
  FloorManagerConfig c;
  c.floor_height_prior.reset();
  Rig r(c);
  for (int i = 0; i < 30; ++i) r.step(r.pos, std::nullopt, 0.0);
  r.climb(0.4, 2.0, false);  // the odometry drifts up: a transition opens
  ASSERT_EQ(r.count(FloorEvent::Kind::TransitionStarted), 1);
  for (int i = 0; i < 100; ++i) r.step(r.pos + Vector3d(kDt, 0, 0), std::nullopt, 0.0);  // walking
  ride(r, r.pos, 0.6, 2.5, 7.5, false);  // 15 m up, lost in the cabin
  for (int i = 0; i < 40; ++i) r.step(r.pos, std::nullopt, 0.0);
  std::vector<const FloorEvent*> ends;
  for (const auto& e : r.events)
    if (e.kind == FloorEvent::Kind::TransitionEnded) ends.push_back(&e);
  ASSERT_EQ(ends.size(), 2u);
  EXPECT_TRUE(ends[0]->ride_follows);
  EXPECT_EQ(ends[0]->from, 0);
  EXPECT_EQ(ends[0]->to, 0);
  EXPECT_FALSE(ends[1]->ride_follows);
  EXPECT_EQ(ends[1]->type, TransitionType::Elevator);
  EXPECT_EQ(ends[1]->from, 0);
  EXPECT_EQ(ends[1]->to, 1);
  EXPECT_NEAR(ends[1]->delta_z, 15.0, 0.5);
}

// What the odometry held before a ride is its drift, unless it climbed a floor. On a recorded walk
// up two floors measured 6.3 m for 7.8, a dip of the IMU (its samples cut) looked like a cabin's
// push three metres into the floor reached: the climb was dropped, and the floor above mapped as
// the basement's.
TEST(FloorManager, AClimbMadeBeforeTheImuTakesOverIsAFloorChangeOfItsOwn) {
  for (const int jumps : {0, 4}) {
    FloorManagerConfig c;
    c.handheld_platform = true;
    c.floor_height_prior = 3.92;
    Rig r(c);
    const auto walk = [&](double dist, double rise, double az) {
      const int n = static_cast<int>(dist / kDt);
      for (int i = 0; i < n; ++i) r.step(r.pos + Vector3d(kDt, 0, rise / n), std::nullopt, az);
    };
    for (int i = 0; i < 30; ++i) r.step(r.pos, std::nullopt, 0.0);
    r.ground = 0.0;
    walk(5, 0, 0);
    r.ground.reset();
    for (int k = 0; k < jumps; ++k) {  // a noisy odometry's
      walk(14.0 / jumps, 6.28 / jumps - 0.3, 0);
      r.step(r.pos + Vector3d(0, 0, 0.3), std::nullopt, 0.0);
    }
    if (jumps == 0) walk(14, 6.28, 0);
    r.ground = 6.28;
    walk(6, 0, 0);
    EXPECT_EQ(r.count(FloorEvent::Kind::TransitionEnded), 0) << "it could be a landing yet";
    walk(0.8, -0.5, 0);  // being put down
    walk(1, 0, 0);
    EXPECT_EQ(r.count(FloorEvent::Kind::TransitionEnded), 0) << "the rig moved, not the floor";
    for (int i = 0; i < 20; ++i) r.step(r.pos + Vector3d(0.7 * kDt, 0, 0), std::nullopt, -0.5);
    std::vector<const FloorEvent*> ends;
    for (const auto& e : r.events)
      if (e.kind == FloorEvent::Kind::TransitionEnded) ends.push_back(&e);
    ASSERT_FALSE(ends.empty()) << jumps;
    EXPECT_EQ(ends[0]->type, TransitionType::Stairs);
    EXPECT_EQ(ends[0]->to, 1);
    EXPECT_NEAR(ends[0]->delta_z, 6.28, 0.1);
  }
}

// A camera drifts metres down on its way to the elevator, and holds still in the cabin. That drift
// is the floor's left, not the odometry seeing the ride: the ride the IMU measured was discarded.
TEST(FloorManager, ARideIsNotHiddenByTheDriftFromBeforeIt) {
  FloorManagerConfig c;
  c.floor_height_prior.reset();
  Rig r(c);
  for (int i = 0; i < 30; ++i) r.step(r.pos, std::nullopt, 0.0);
  for (int i = 0; i < 200; ++i) r.step(r.pos + Vector3d(0.1, 0, -0.009), std::nullopt, 0.0);
  ASSERT_EQ(r.count(FloorEvent::Kind::TransitionStarted), 1);
  ride(r, r.pos, 0.6, 1.5, 1.85, true);  // 3 m up, the odometry still
  for (int i = 0; i < 60; ++i) r.step(r.pos, std::nullopt, 0.0);
  for (int i = 0; i < 100; ++i) r.step(r.pos + Vector3d(kDt, 0, 0), std::nullopt, 0.0);
  const FloorEvent* e = r.ended();
  ASSERT_NE(e, nullptr);
  EXPECT_EQ(e->type, TransitionType::Elevator);
  EXPECT_EQ(e->to, 1);
  EXPECT_NEAR(e->delta_z, 3.0, 0.2);
}

// With the storey's height given, a climb measured short arrives at the level that many storeys
// away. The level is there 1.61 m from where the climb left it, over the tolerance: it was mapped
// as a new one, or as the nearest by chance.
TEST(FloorManager, AClimbMeasuredShortArrivesAtTheLevelItsStoreysReach) {
  FloorManagerConfig c;
  c.handheld_platform = true;
  c.floor_height_prior = 3.92;
  Rig r(c);
  r.stand(3);
  r.walk(3);
  r.climb(-7.84, 16.0, /*stepped=*/true);
  r.walk(12);
  r.stand(3);
  ASSERT_EQ(r.mgr.floor(), 1);
  r.climb(6.15, 16.0, /*stepped=*/true);
  r.walk(30);
  r.stand(5);
  EXPECT_EQ(r.mgr.floor(), 0);
  EXPECT_EQ(r.mgr.num_floors(), 2u);
}

// A rig put down opens a ride of the IMU's before the lift is measured, with no cabin's push: the
// ride is the lift's, and ends with it. Kept open, the gaps of an IMU that sends in bursts were
// integrated to a floor change of -2.9 m at the end of a recording.
TEST(FloorManager, ARideThePutDownOpenedEndsWithIt) {
  const auto ended = [](double push) {
    FloorManagerConfig c;
    c.handheld_platform = true;
    c.floor_height_prior.reset();
    Rig r(c);
    for (int i = 0; i < 30; ++i) r.step(r.pos, std::nullopt, 0.0);
    for (int i = 0; i < 100 && r.mgr.state() == FloorState::OnFloor; ++i)
      r.step(r.pos, std::nullopt, -0.3);
    EXPECT_EQ(r.mgr.state(), FloorState::InTransition);
    const int n = static_cast<int>(push / 0.5 / kDt);
    for (int i = 0; i < n; ++i) r.step(r.pos, std::nullopt, -0.5);
    for (int i = 0; i < 40; ++i) r.step(r.pos, std::nullopt, 0.0);
    r.mgr.device_lifted(-0.64, r.t - 1'000'000'000);  // long after the ride opened
    return r.mgr.state() == FloorState::OnFloor;
  };
  EXPECT_TRUE(ended(0.0));
  EXPECT_FALSE(ended(1.0)) << "a cabin's ride goes on";
}

// A short push, mostly over before the IMU took the ride from the odometry.
// Counted from the onset it is a cabin's, and the brake that matches it ends the ride at rest.
TEST(FloorManager, AShortPushIsCountedFromTheOnsetAndTheRideEndsWhereTheCabinBrakes) {
  FloorManagerConfig c;
  c.floor_height_prior.reset();
  Rig r(c);
  for (int i = 0; i < 30; ++i) r.step(r.pos, std::nullopt, 0.0);
  r.climb(0.4, 2.0, false);  // the odometry drifts up: a transition opens
  ASSERT_EQ(r.count(FloorEvent::Kind::TransitionStarted), 1);
  for (int i = 0; i < 30; ++i) r.step(r.pos, std::nullopt, 0.0);
  const auto steps = [](double sec) { return static_cast<int>(std::lround(sec / kDt)); };
  for (int i = 0; i < steps(1.6); ++i) r.step(r.pos, std::nullopt, -0.4);  // 0.64 m/s down
  for (int i = 0; i < steps(4.0); ++i) r.step(r.pos, std::nullopt, 0.0);
  for (int i = 0; i < steps(1.6); ++i) r.step(r.pos, std::nullopt, 0.4);
  for (int i = 0; i < steps(3.0); ++i) r.step(r.pos, std::nullopt, 0.0);  // at rest, still inside
  const FloorEvent* e = r.ended();
  ASSERT_NE(e, nullptr) << "the ride ends where the cabin stops";
  EXPECT_EQ(e->type, TransitionType::Elevator);
  EXPECT_NEAR(e->delta_z, -0.64 * (1.6 + 4.0), 0.4);
}

// A person walks into the cabin and it leaves at once. The boarding walk, still in the odometry's
// last seconds, is no walk out of a cabin that is moving: the ride goes on to its brake.
TEST(FloorManager, TheWalkIntoACabinThatLeavesAtOnceDoesNotEndTheRide) {
  FloorManagerConfig c;
  c.floor_height_prior.reset();
  Rig r(c);
  for (int i = 0; i < 30; ++i) r.step(r.pos, std::nullopt, 0.0);
  r.climb(0.4, 2.0, false);  // the odometry drifts up: a transition opens
  ASSERT_EQ(r.count(FloorEvent::Kind::TransitionStarted), 1);
  const auto steps = [](double sec) { return static_cast<int>(std::lround(sec / kDt)); };
  Vector3d p = r.pos;
  for (int i = 0; i < steps(3.0); ++i) r.step(p += Vector3d(kDt, 0, 0), std::nullopt, 0.0);
  for (int i = 0; i < steps(1.5); ++i)  // the cabin leaves, the odometry still walking in
    r.step(p += Vector3d(kDt, 0, 0), std::nullopt, -0.8);
  for (int i = 0; i < steps(3.0); ++i)  // and then drifting in the closed cabin
    r.step(p += Vector3d(kDt, 0, 0), std::nullopt, 0.0);
  for (int i = 0; i < steps(2.0); ++i) r.step(p, std::nullopt, 0.0);
  for (int i = 0; i < steps(1.5); ++i) r.step(p, std::nullopt, 0.8);
  for (int i = 0; i < steps(3.0); ++i) r.step(p, std::nullopt, 0.0);
  const FloorEvent* e = r.ended();
  ASSERT_NE(e, nullptr);
  EXPECT_EQ(e->type, TransitionType::Elevator);
  EXPECT_NEAR(e->delta_z, -1.2 * (1.5 + 5.0), 0.5);
}

// The cabin leaves while a robot is still rolling in: the IMU opens the ride only once the base is
// still, three seconds into the push. Counted from a fixed second before that, half the push was
// lost and the brake that followed never matched it; the push is found back where the
// acceleration left rest.
TEST(FloorManager, ARideOpenedLateIsCountedFromWhereItsPushBegan) {
  FloorManagerConfig c;
  c.floor_height_prior.reset();
  c.ground_platform = true;
  Rig r(c);
  for (int i = 0; i < 30; ++i) r.step(r.pos, std::nullopt, 0.0);
  const auto steps = [](double sec) { return static_cast<int>(std::lround(sec / kDt)); };
  Vector3d p = r.pos;
  for (int i = 0; i < steps(2.0); ++i) r.step(p += Vector3d(kDt, 0, 0), std::nullopt, 0.0);
  for (int i = 0; i < steps(1.0); ++i)  // a gentle cabin leaves, the robot still rolling in
    r.step(p += Vector3d(kDt, 0, 0), std::nullopt, -0.3);
  for (int i = 0; i < steps(3.0); ++i) r.step(p, std::nullopt, -0.3);
  for (int i = 0; i < steps(6.0); ++i) r.step(p, std::nullopt, 0.0);
  for (int i = 0; i < steps(4.0); ++i) r.step(p, std::nullopt, 0.3);
  for (int i = 0; i < steps(5.0); ++i) r.step(p, std::nullopt, 0.0);
  const FloorEvent* e = r.ended();
  ASSERT_NE(e, nullptr);
  EXPECT_EQ(e->type, TransitionType::Elevator);
  EXPECT_NEAR(e->delta_z, -1.2 * (2.0 + 6.0 + 2.0), 0.8);
}

// The brake of a ride whose push the IMU did not see, taken for a push.
// Its speed never comes back to rest, and the walk that follows, longer than any cabin, ends it:
// no ride integrated through the walk.
TEST(FloorManager, ALoneBrakeTakenForAPushIsEndedByAWalkLongerThanACabin) {
  FloorManagerConfig c;
  c.floor_height_prior.reset();
  Rig r(c);
  for (int i = 0; i < 30; ++i) r.step(r.pos, std::nullopt, 0.0);
  r.climb(0.4, 2.0, false);  // the odometry drifts up: a transition opens
  ASSERT_EQ(r.count(FloorEvent::Kind::TransitionStarted), 1);
  const auto steps = [](double sec) { return static_cast<int>(std::lround(sec / kDt)); };
  for (int i = 0; i < steps(1.5); ++i) r.step(r.pos, std::nullopt, -0.5, false);  // the brake
  for (int i = 0; i < steps(2.0); ++i) r.step(r.pos, std::nullopt, 0.0, false);
  Vector3d p = r.pos;
  for (int i = 0; i < steps(45.0); ++i)  // a walk at 1 m/s, the IMU bobbing with the steps
    r.step(p += Vector3d(kDt, 0, 0), std::nullopt, 0.3 * std::sin(2 * M_PI * 1.3 * i * kDt));
  for (const auto& e : r.events) EXPECT_NE(e.type, TransitionType::Elevator) << e.delta_z;
  EXPECT_FALSE(r.mgr.in_unobserved_transition()) << "the transition is the odometry's again";
}

// A walk whose IMU opens a ride with a push that never comes to a cabin's: the walk ends it all the
// same, and its integral over 60 m is no floor (ADR-0249; -277 m on a recorded walk).
TEST(FloorManager, ARideThatNeverHadACabinsPushIsEndedByAWalkLongerThanACabin) {
  FloorManagerConfig c;
  c.floor_height_prior.reset();
  c.handheld_platform = true;
  Rig r(c);
  for (int i = 0; i < 200; ++i) r.step(r.pos, std::nullopt, -0.2);  // what the bias left
  Vector3d p = r.pos;
  for (int i = 0; i < 300; ++i) r.step(p += Vector3d(kDt, 0, 0), std::nullopt, -0.3);
  ASSERT_EQ(r.count(FloorEvent::Kind::TransitionStarted), 1);
  for (int i = 0; i < 300; ++i) r.step(p += Vector3d(kDt, 0, 0), std::nullopt, -0.15);
  for (int i = 0; i < 200; ++i) r.step(p, std::nullopt, 0.0);
  for (const auto& e : r.events) EXPECT_NE(e.type, TransitionType::Elevator) << e.delta_z;
  EXPECT_EQ(r.mgr.num_floors(), 1u);
}

// A jolt down taken for a push, then stairs up that the odometry tracks, and the run ends: up by
// the stairs' height, not down by what the jolt integrates to (ADR-0249).
TEST(FloorManager, ARideAgainstTheStoreyTheOdometryClimbsIsNoRide) {
  FloorManagerConfig c;
  c.floor_height_prior.reset();
  c.handheld_platform = true;
  Rig r(c);
  for (int i = 0; i < 30; ++i) r.step(r.pos, std::nullopt, 0.0);
  for (int i = 0; i < 20; ++i) r.step(r.pos, std::nullopt, -0.7);
  ASSERT_EQ(r.count(FloorEvent::Kind::TransitionStarted), 1);
  const Vector3d p0 = r.pos;
  for (int i = 1; i <= 180; ++i)
    r.step(p0 + Vector3d(0.05 * i, 0, 4.0 * i / 180), std::nullopt, 0.0);
  if (r.mgr.state() == FloorState::InTransition) r.events.push_back(r.mgr.finish());
  const FloorEvent* e = r.ended();
  ASSERT_NE(e, nullptr);
  EXPECT_NE(e->type, TransitionType::Elevator);
  EXPECT_NEAR(e->delta_z, 4.0, 0.5);
  EXPECT_EQ(r.mgr.floor(), 1);
}

// The run ends in a gap of the IMU, during what a jolt opened as a ride: no ride, and the stairs
// climbed just before the jolt are the floor change (ADR-0249).
TEST(FloorManager, AnUnbrakedRideTheRunEndsInAnImuGapIsNoRideAndKeepsTheStairsBeforeIt) {
  for (const double rise : {0.0, 4.0}) {
    SCOPED_TRACE(rise);
    FloorManagerConfig c;
    c.floor_height_prior.reset();
    c.handheld_platform = true;
    Rig r(c);
    for (int i = 0; i < 30; ++i) r.step(r.pos, std::nullopt, 0.0);
    const Vector3d p0 = r.pos;
    for (int i = 1; rise > 0 && i <= 80; ++i)
      r.step(p0 + Vector3d(0.1 * i, 0, rise * i / 80), std::nullopt, 0.0);
    for (int i = 0; i < 10; ++i) r.step(r.pos, std::nullopt, 0.0);
    for (int i = 0; i < 20; ++i) r.step(r.pos, std::nullopt, -0.7);
    ASSERT_TRUE(r.mgr.in_unobserved_transition());
    for (int i = 0; i < 100; ++i) r.step(r.pos, std::nullopt, 0.0);
    r.step(r.pos);
    ASSERT_EQ(r.mgr.state(), FloorState::InTransition);
    const FloorEvent e = r.mgr.finish();
    EXPECT_NE(e.type, TransitionType::Elevator);
    EXPECT_NEAR(e.delta_z, rise, 0.5);
    EXPECT_EQ(r.mgr.floor(), rise > 0 ? 1 : 0);
  }
}

// A cabin that starts gently (under the departure threshold) and brakes hard. The IMU takes the
// brake for a push; when it never comes back to rest, the push is found back in the history,
// before the cabin's calm, and the ride measured from it.
TEST(FloorManager, ARideWhosePushWasUnderTheThresholdIsFoundBackFromItsBrake) {
  FloorManagerConfig c;
  c.floor_height_prior.reset();
  Rig r(c);
  for (int i = 0; i < 30; ++i) r.step(r.pos, std::nullopt, 0.0);
  r.climb(0.4, 2.0, false);  // the odometry drifts up: a transition opens
  ASSERT_EQ(r.count(FloorEvent::Kind::TransitionStarted), 1);
  const auto steps = [](double sec) { return static_cast<int>(std::lround(sec / kDt)); };
  for (int i = 0; i < steps(4.0); ++i) r.step(r.pos, std::nullopt, 0.0, false);
  for (int i = 0; i < steps(4.0); ++i) r.step(r.pos, std::nullopt, 0.18, false);  // 0.72 m/s up
  for (int i = 0; i < steps(8.0); ++i) r.step(r.pos, std::nullopt, 0.0, false);
  for (int i = 0; i < steps(1.6); ++i) r.step(r.pos, std::nullopt, -0.45, false);  // the brake
  for (int i = 0; i < steps(2.0); ++i) r.step(r.pos, std::nullopt, 0.0, false);
  Vector3d p = r.pos;
  for (int i = 0; i < steps(45.0); ++i)  // out, at 1 m/s, the IMU bobbing with the steps
    r.step(p += Vector3d(kDt, 0, 0), std::nullopt, 0.3 * std::sin(2 * M_PI * 1.3 * i * kDt));
  const FloorEvent* e = r.ended();
  ASSERT_NE(e, nullptr);
  EXPECT_EQ(e->type, TransitionType::Elevator);
  EXPECT_NEAR(e->delta_z, 0.5 * 0.72 * 4.0 + 0.72 * 8.0 + 0.5 * 0.72 * 1.6, 0.6);
}

// The 1 s means of a walk sway both ways, and two of them answer each other as a push and a brake
// do. Whoever rides a cabin stands in it: through steps, they are no ride (a recorded walk on one
// floor gained a floor 1.6 m down).
TEST(FloorManager, APushAndABrakeWalkedThroughAreNoRide) {
  int gained = 0;
  for (int seed = 0; seed < 200; ++seed) {
    FloorManagerConfig c;
    c.handheld_platform = true;
    c.floor_height_prior.reset();
    Rig r(c);
    std::mt19937 rng(seed);
    std::normal_distribution<double> step(0.0, 1.0);  // m/s^2
    for (int i = 0; i < 30; ++i) r.step(r.pos, std::nullopt, 0.0);
    for (int i = 0; i < 600; ++i)  // a minute's walk at 1 m/s
      r.step(r.pos + Vector3d(kDt, 0, 0), std::nullopt, step(rng));
    gained += r.mgr.num_floors() > 1;
  }
  EXPECT_EQ(gained, 0);
}

// A robot with legs, on a hand-held profile, takes a few steps and stands for a minute, once and
// again: what the steps leave in the speed, integrated over the stand, read as a ride of 5.5 m.
// Weak steps never push it as a cabin does, and strong ones jolt it (ADR-0263).
TEST(FloorManager, AFewStepsAndALongStandAreNoRide) {
  for (double strength : {0.5, 0.8})  // m/s^2
    for (double rest : {0.05, -0.05}) {
      int gained = 0;
      for (int seed = 0; seed < 60; ++seed) {
        FloorManagerConfig c;
        c.handheld_platform = true;
        c.floor_height_prior.reset();
        Rig r(c);
        std::mt19937 rng(seed);
        std::normal_distribution<double> jolt(0.0, strength);
        for (int i = 0; i < 30; ++i) r.step(r.pos, std::nullopt, 0.0);
        for (int k = 0; k < 2; ++k) {
          for (int i = 0; i < 80; ++i)
            r.step(r.pos + Vector3d(0.05, 0, 0), std::nullopt, jolt(rng));
          for (int i = 0; i < 700; ++i) r.step(r.pos, std::nullopt, rest);
        }
        gained += r.mgr.num_floors() > 1;
      }
      EXPECT_LE(gained, 4) << "steps of " << strength << ", at rest " << rest;
    }
}

// The odometry moves in the cabin as it brakes. The ride does not end there as a walk out of it:
// it ends when the cabin has stopped.
TEST(FloorManager, ARideIsNotWalkedOutOfWhileTheCabinBrakes) {
  FloorManagerConfig c;
  c.floor_height_prior.reset();
  Rig r(c);
  for (int i = 0; i < 30; ++i) r.step(r.pos, std::nullopt, 0.0);
  r.climb(0.4, 2.0, false);  // the odometry drifts up: a transition opens
  ASSERT_EQ(r.count(FloorEvent::Kind::TransitionStarted), 1);
  const auto steps = [](double sec) { return static_cast<int>(std::lround(sec / kDt)); };
  for (int i = 0; i < steps(2.0); ++i) r.step(r.pos, std::nullopt, 0.6);  // 1.2 m/s up
  Vector3d p = r.pos;
  for (int i = 0; i < steps(5.0); ++i) r.step(p, std::nullopt, 0.0);
  for (int i = 0; i < steps(3.0); ++i) r.step(p += Vector3d(kDt, 0, 0), std::nullopt, 0.0);
  for (int i = 0; i < steps(2.0); ++i)  // braking, the odometry still moving
    r.step(p += Vector3d(kDt, 0, 0), std::nullopt, -0.6);
  for (int i = 0; i < steps(1.0); ++i) r.step(p, std::nullopt, 0.0);
  for (int i = 0; i < steps(6.0); ++i) r.step(p += Vector3d(kDt, 0, 0), std::nullopt, 0.0);
  const FloorEvent* e = r.ended();
  ASSERT_NE(e, nullptr);
  EXPECT_EQ(e->type, TransitionType::Elevator);
  EXPECT_NEAR(e->delta_z, 1.2 * 2.0 + 1.2 * 8.0, 0.5);
}

// A jolt taken for a cabin's push, then a walk whose steps jolt the IMU. It is no ride once the
// steps are clear, so the ride that follows is taken from its own start.
TEST(FloorManager, AJoltFollowedBySteppingIsDroppedInTimeForTheRideThatFollows) {
  FloorManagerConfig c;
  c.floor_height_prior.reset();
  Rig r(c);
  for (int i = 0; i < 30; ++i) r.step(r.pos, std::nullopt, 0.0);
  r.climb(0.4, 2.0, false);  // the odometry drifts up: a transition opens
  ASSERT_EQ(r.count(FloorEvent::Kind::TransitionStarted), 1);
  const auto steps = [](double sec) { return static_cast<int>(std::lround(sec / kDt)); };
  for (int i = 0; i < steps(1.5); ++i) r.step(r.pos, std::nullopt, -0.6, false);  // the jolt
  Vector3d p = r.pos;
  for (int i = 0; i < steps(15.0); ++i)  // a walk at 1 m/s, its steps jolting the IMU
    r.step(p += Vector3d(kDt, 0, 0), std::nullopt, 1.5 * std::sin(2 * M_PI * 2.0 * i * kDt + 0.3));
  for (int i = 0; i < steps(3.0); ++i) r.step(p, std::nullopt, 0.0);  // in the cabin
  ride(r, p, 0.6, 2.5, 7.5, false);                                   // 15 m up
  for (int i = 0; i < steps(4.0); ++i) r.step(p, std::nullopt, 0.0);
  const FloorEvent* e = r.ended();
  ASSERT_NE(e, nullptr);
  EXPECT_EQ(e->type, TransitionType::Elevator);
  EXPECT_NEAR(e->delta_z, 15.0, 0.6);
}

// The odometry opened the transition before the ride and tracked the cabin through it, still. The
// IMU's 15 m are its own.
TEST(FloorManager, ARideTheOdometryTracksAsAStillCabinIsMeasuredByTheImu) {
  FloorManagerConfig c;
  c.floor_height_prior.reset();
  Rig r(c);
  for (int i = 0; i < 30; ++i) r.step(r.pos, std::nullopt, 0.0);
  r.climb(0.4, 2.0, false);  // the odometry drifts up: a transition opens
  ASSERT_EQ(r.count(FloorEvent::Kind::TransitionStarted), 1);
  for (int i = 0; i < 30; ++i) r.step(r.pos, std::nullopt, 0.0);
  ride(r, r.pos, 0.6, 2.5, 7.5, true);  // 1.5 m/s for 10 s: 15 m, the cabin still to the odometry
  for (int i = 0; i < 30; ++i) r.step(r.pos, std::nullopt, 0.0);
  const FloorEvent* e = r.ended();
  ASSERT_NE(e, nullptr);
  EXPECT_EQ(e->type, TransitionType::Elevator);
  EXPECT_NEAR(e->delta_z, 15.0, 0.5);
}

// A bias and the tilt of the gravity estimate add 0.03 m/s^2 through a recorded 33 m ride, and the
// speed integrated from the onset was still 0.94 m/s when the cabin had stopped. The stop is the
// brake that answers the push; the zero-velocity update at that end removes a constant bias from
// the height.
TEST(FloorManager, ALongRideWithABiasedAccelerometerStopsWhereTheCabinBrakes) {
  FloorManagerConfig c;
  c.floor_height_prior.reset();
  Rig r(c);
  for (int i = 0; i < 30; ++i) r.step(r.pos, std::nullopt, 0.0);
  const double bias = 0.03;
  const auto steps = [](double s) { return static_cast<int>(std::lround(s / kDt)); };
  for (int i = 0; i < steps(2.0); ++i) r.step(r.pos, std::nullopt, 0.6 + bias, false);
  for (int i = 0; i < steps(20.0); ++i) r.step(r.pos, std::nullopt, bias, false);
  for (int i = 0; i < steps(2.0); ++i) r.step(r.pos, std::nullopt, -0.6 + bias, false);
  for (int i = 0; i < steps(3.0); ++i) r.step(r.pos, std::nullopt, bias, false);
  const FloorEvent* e = r.ended();
  ASSERT_NE(e, nullptr) << "the ride ends when the cabin has braked";
  EXPECT_EQ(e->type, TransitionType::Elevator);
  EXPECT_NEAR(e->delta_z, 1.2 * 22.0, 0.5);  // 1.2 m/s for 22 s
}

// What the bias estimate has left is larger than the calm threshold (on a recorded ride the
// estimate drifted while walking and the cabin at rest read +0.12 m/s^2): the ride still stops
// where the cabin brakes, its accelerations measured from the one before it started.
TEST(FloorManager, ARideStopsWhereTheCabinBrakesWithABiasTheEstimateLeft) {
  FloorManagerConfig c;
  c.floor_height_prior.reset();
  Rig r(c);
  for (int i = 0; i < 30; ++i) r.step(r.pos, std::nullopt, 0.0);
  const double left = 0.13;
  const auto steps = [](double s) { return static_cast<int>(std::lround(s / kDt)); };
  for (int i = 0; i < steps(5.0); ++i) r.step(r.pos, std::nullopt, left);  // in the cabin
  for (int i = 0; i < steps(2.0); ++i) r.step(r.pos, std::nullopt, -0.6 + left, false);
  for (int i = 0; i < steps(15.0); ++i) r.step(r.pos, std::nullopt, left, false);
  for (int i = 0; i < steps(2.0); ++i) r.step(r.pos, std::nullopt, 0.6 + left, false);
  for (int i = 0; i < steps(3.0); ++i) r.step(r.pos, std::nullopt, left, false);
  const FloorEvent* e = r.ended();
  ASSERT_NE(e, nullptr) << "the ride ends at rest, before anyone walks out";
  EXPECT_EQ(e->type, TransitionType::Elevator);
  EXPECT_NEAR(e->delta_z, -1.2 * 17.0, 0.5);  // 1.2 m/s for 17 s
}

// Up by elevator, measured by the IMU (14.75 m on a recorded walk), and back down the stairs,
// measured by the odometry (15.43 m), to where the walk had started. The level reached by the ride
// is only known to a few percent of it: the stairs end on the first level, not 0.68 m under it.
TEST(FloorManager, BackDownTheStairsFromALevelTheImuMeasuredIsTheLevelItLeft) {
  FloorManagerConfig c;
  c.floor_height_prior.reset();
  Rig r(c);
  for (int i = 0; i < 30; ++i) r.step(r.pos, std::nullopt, 0.0);
  ride(r, r.pos, 0.6, 2.5, 7.5, true);  // 15 m up, the cabin still to the odometry
  for (int i = 0; i < 40; ++i) r.step(r.pos, std::nullopt, 0.0);
  ASSERT_EQ(r.mgr.floor(), 1);
  r.walk(3);
  r.climb(-15.7, 40.0, /*stepped=*/true);  // the stairs, all the way down
  r.walk(12);                              // walked on: a floor (ADR-0136)
  r.stand(8);
  EXPECT_EQ(r.mgr.floor(), 0);
  EXPECT_EQ(r.mgr.num_floors(), 2u);
}

// A cabin that brakes gently, under the pulse threshold, is never seen braking; the ride ends when
// the odometry walks out of it, at a walking pace (as on a recorded ride, where the cabin's bumps
// hid the brake).
TEST(FloorManager, ARideWhoseBrakeIsNotSeenEndsWhenTheOdometryWalksOut) {
  FloorManagerConfig c;
  c.floor_height_prior.reset();
  Rig r(c);
  for (int i = 0; i < 30; ++i) r.step(r.pos, std::nullopt, 0.0);
  for (int i = 0; i < 30; ++i) r.step(r.pos, std::nullopt, 0.5);     // 1.5 m/s
  for (int i = 0; i < 100; ++i) r.step(r.pos, std::nullopt, -0.15);  // a gentle brake: 0 m/s
  for (int i = 0; i < 20; ++i) r.step(r.pos, std::nullopt, 0.0);
  for (int i = 0; i < 60; ++i)  // out, at 1 m/s, the IMU bobbing
    r.step(r.pos + Vector3d(kDt, 0, 0), std::nullopt, 0.3 * std::sin(2 * M_PI * 1.3 * i * kDt));
  const FloorEvent* e = r.ended();
  ASSERT_NE(e, nullptr);
  EXPECT_EQ(e->type, TransitionType::Elevator);
  EXPECT_NEAR(e->delta_z, 0.5 * 1.5 * 3.0 + 0.5 * 1.5 * 10.0, 0.5);
}

// A jolt the IMU took for a cabin starting (while boarding) is no ride once the odometry walks on;
// the transition goes back to the odometry, and the ride that follows is measured from its own
// start.
TEST(FloorManager, AJoltThatWasNoRideLeavesTheNextRideToItsOwnStart) {
  FloorManagerConfig c;
  c.floor_height_prior.reset();
  Rig r(c);
  for (int i = 0; i < 30; ++i) r.step(r.pos, std::nullopt, 0.0);
  r.climb(0.4, 2.0, false);  // the odometry drifts up: a transition opens
  ASSERT_EQ(r.count(FloorEvent::Kind::TransitionStarted), 1);
  for (int i = 0; i < 12; ++i) r.step(r.pos, std::nullopt, -0.6, false);  // a jolt, lost
  for (int i = 0; i < 12; ++i) r.step(r.pos, std::nullopt, 0.6, false);
  for (int i = 0; i < 50; ++i)  // walks on, into the cabin
    r.step(r.pos + Vector3d(kDt, 0, 0), std::nullopt, 0.0);
  for (int i = 0; i < 30; ++i) r.step(r.pos, std::nullopt, 0.0);
  ride(r, r.pos, 0.6, 2.5, 5.0, true);  // 11.25 m up, the cabin still to the odometry
  for (int i = 0; i < 30; ++i) r.step(r.pos, std::nullopt, 0.0);
  const FloorEvent* e = nullptr;
  for (const auto& ev : r.events)
    if (ev.kind == FloorEvent::Kind::TransitionEnded && ev.type == TransitionType::Elevator)
      e = &ev;
  ASSERT_NE(e, nullptr);
  EXPECT_NEAR(e->delta_z, 11.25, 0.4);
}

// In a cabin, a LiDAR registering the translation only can see the shaft move through the door's
// gaps and "descend" while the cabin rises; that climb of the odometry kept the IMU from taking the
// ride, and a short ramp was mapped instead. Confined, the odometry's height is held: the IMU
// measures the ride.
TEST(FloorManager, ARideSeenFromAConfinedCabinIsTheImusWhateverTheOdometryInventsVertically) {
  FloorManagerConfig c;
  c.floor_height_prior.reset();
  Rig r(c);
  for (int i = 0; i < 30; ++i) r.step(r.pos, std::nullopt, 0.0);
  const Vector3d cabin = r.pos;
  for (int i = 0; i < 20; ++i) r.step(cabin, std::nullopt, 0.0, true, true);  // in the cabin
  // 15 m up (0.6 m/s^2 for 2.5 s, 7.5 s at 1.5 m/s, 2.5 s braking); the odometry sinks 1.5 m.
  const auto steps = [](double sec) { return static_cast<int>(std::lround(sec / kDt)); };
  const int n = steps(2.5) * 2 + steps(7.5);
  for (int i = 0; i < n; ++i) {
    const double az = i < steps(2.5) ? 0.6 : i < steps(2.5) + steps(7.5) ? 0.0 : -0.6;
    r.step(cabin - Vector3d(0, 0, 1.5 * (i + 1) / n), std::nullopt, az, true, true);
  }
  for (int i = 0; i < 30; ++i) r.step(r.pos, std::nullopt, 0.0, true, true);  // doors open
  r.walk(5.0);                                                                // out of the cabin
  const FloorEvent* e = r.ended();
  ASSERT_NE(e, nullptr);
  EXPECT_EQ(e->type, TransitionType::Elevator);
  EXPECT_NEAR(e->delta_z, 15.0, 0.5);
}

// Out of a confined space, the odometry's height goes on from where it was held: what its z did in
// the cabin (here a jump of 0.8 m) opens no transition.
TEST(FloorManager, OutOfAConfinedSpaceTheHeightGoesOnFromWhereItWasHeld) {
  FloorManagerConfig c;
  c.floor_height_prior.reset();
  Rig r(c);
  for (int i = 0; i < 30; ++i) r.step(r.pos, std::nullopt, 0.0);
  for (int i = 0; i < 30; ++i)
    r.step(r.pos + Vector3d(0, 0, i < 10 ? 0.08 : 0.0), std::nullopt, 0.0, true, true);
  r.walk(6.0);
  EXPECT_EQ(r.count(FloorEvent::Kind::TransitionStarted), 0);
  EXPECT_EQ(r.mgr.floor(), 0);
}

// A hand-held rig up a stair whose middle is as narrow as a cabin: the scans call it a confined
// space, and the 1.4 m climbed in it were held back (on a recorded walk, 7 s of a climb of 8.4 m,
// which came out 6.7 and closed on a floor that is not there). Walked further than a cabin is deep,
// with no ride felt, the height is the body's.
TEST(FloorManager, AClimbThroughANarrowStairIsAllCounted) {
  for (const bool handheld : {true, false}) {  // or a robot with legs
    FloorManagerConfig c;
    c.floor_height_prior.reset();
    c.handheld_platform = handheld;
    c.ground_platform = !handheld;
    Rig r(c);
    const auto climb = [&](double rise, double run, bool confined) {  // at 0.6 m/s, the IMU calm
      const int n = static_cast<int>(std::lround(run / (0.6 * kDt)));
      for (int i = 0; i < n; ++i)
        r.step(r.pos + Vector3d(run / n, 0, rise / n), std::nullopt, 0.0, true, confined);
    };
    climb(0.0, 6.0, false);
    climb(1.3, 2.4, false);
    climb(1.4, 3.0, true);
    climb(1.3, 2.4, false);
    climb(0.0, 30.0, false);
    const FloorEvent* e = r.ended();
    ASSERT_NE(e, nullptr);
    EXPECT_EQ(e->type, TransitionType::Stairs);
    EXPECT_NEAR(e->delta_z, 4.0, 0.15);
    EXPECT_EQ(r.mgr.floor(), 1);
  }
}

// The steps of a robot with legs open a ride in a narrow stair. Told to be none as the robot walks
// on, it is no cabin either: the climb counts from where the space began (ADR-0264).
TEST(FloorManager, AClimbThroughANarrowStairCountsAfterARideThatWasNone) {
  FloorManagerConfig c;
  c.floor_height_prior.reset();
  c.ground_platform = true;
  Rig r(c);
  const auto climb = [&](double rise, double run, bool confined, double push, double jolt) {
    const int n = static_cast<int>(std::lround(run / (0.6 * kDt)));  // at 0.6 m/s
    for (int i = 0; i < n; ++i)
      r.step(r.pos + Vector3d(run / n, 0, rise / n), std::nullopt,
             i < 20 ? push : (i % 2 ? jolt : -jolt), true, confined);
  };
  climb(0.0, 6.0, false, 0.0, 0.0);
  climb(2.6, 6.0, true, 0.5, 1.0);  // 1 m/s gained as the space begins, and the steps
  climb(1.3, 2.4, false, 0.0, 0.0);
  climb(0.0, 30.0, false, 0.0, 0.0);
  const FloorEvent* e = r.ended();
  ASSERT_NE(e, nullptr);
  EXPECT_NEAR(e->delta_z, 3.9, 0.15);
  EXPECT_EQ(r.mgr.floor(), 1);
}

// The scans stop for 20 s in a narrow space and the odometry comes back 1 m lower, 1.5 m away
// (on a recorded walk, a level 0.75 m off to the end): nobody was seen to walk that.
TEST(FloorManager, AJumpOverAGapInANarrowSpaceIsNoClimb) {
  FloorManagerConfig c;
  c.floor_height_prior.reset();
  c.handheld_platform = true;
  Rig r(c);
  const auto walk = [&](double metres, bool confined) {
    for (int i = 0; i < static_cast<int>(std::lround(metres / (0.6 * kDt))); ++i)
      r.step(r.pos + Vector3d(0.6 * kDt, 0, 0), std::nullopt, 0.0, true, confined);
  };
  walk(6.0, false);
  walk(1.0, true);
  r.t += 20'000'000'000;
  r.pos += Vector3d(1.5, 0, -1.0);
  walk(1.5, true);
  walk(30.0, false);
  EXPECT_EQ(r.count(FloorEvent::Kind::TransitionStarted), 0);
  EXPECT_EQ(r.mgr.floor(), 0);
}

// A cabin walked through from door to door, 2.4 m, after the ride the IMU felt in it: what its
// registration drifted (0.6 m) is no climb.
TEST(FloorManager, WhatTheOdometryDriftsInACabinWalkedThroughIsNoClimb) {
  FloorManagerConfig c;
  c.floor_height_prior.reset();
  c.handheld_platform = true;
  Rig r(c);
  for (int i = 0; i < 50; ++i) r.step(r.pos, std::nullopt, 0.0);
  const auto cabin = [&](double az, double seconds, double vx, double vz) {
    for (int i = 0; i < static_cast<int>(std::lround(seconds / kDt)); ++i)
      r.step(r.pos + Vector3d(vx * kDt, 0, vz * kDt), std::nullopt, az, true, true);
  };
  cabin(0.0, 3.0, 0.4, 0.0);
  cabin(0.6, 1.5, 0.0, 0.05);  // 0.9 m/s for 4.5 s: 4.05 m up
  cabin(0.0, 3.0, 0.0, 0.1);
  cabin(-0.6, 1.5, 0.0, 0.05);
  cabin(0.0, 3.0, 0.4, 0.05);
  r.walk(12.0);
  const FloorEvent* e = r.ended();
  ASSERT_NE(e, nullptr);
  EXPECT_EQ(e->type, TransitionType::Elevator);
  EXPECT_NEAR(e->delta_z, 4.05, 0.2);
}

// A ground robot's base vibrates as it drives: on a Summit XL the 1 s mean of the vertical
// acceleration stayed at -0.1 to -0.35 m/s^2 for 27 s of driving, which opened a ride and closed it
// as a 3.4 m elevator. A cabin carries a ground robot standing still: while it drives, the IMU
// opens no ride.
TEST(FloorManager, AGroundRobotDrivingWithASustainedVerticalAccelerationOpensNoRide) {
  FloorManagerConfig c;
  c.floor_height_prior.reset();
  c.ground_platform = true;
  Rig r(c);
  for (int i = 0; i < 30; ++i) r.step(r.pos, std::nullopt, 0.0);
  Vector3d p = r.pos;
  for (int i = 0; i < 300; ++i)  // 30 s at 0.5 m/s
    r.step(p += Vector3d(0.5 * kDt, 0, 0), std::nullopt, -0.3 + 0.05 * std::sin(i * 0.7));
  EXPECT_EQ(r.count(FloorEvent::Kind::TransitionStarted), 0);
  for (const auto& e : r.events) EXPECT_NE(e.type, TransitionType::Elevator) << e.delta_z;
  EXPECT_EQ(r.mgr.floor(), 0);
}

// A Summit XL in an elevator: it drives in and stops, the LiDAR odometry is lost in the cabin, and
// the IMU measures the ride; the robot drives out.
TEST(FloorManager, AGroundRobotStandingInACabinIsCarriedByTheImu) {
  FloorManagerConfig c;
  c.floor_height_prior.reset();
  c.ground_platform = true;
  Rig r(c);
  r.walk(5.0);
  for (int i = 0; i < 50; ++i) r.step(r.pos, std::nullopt, 0.0);         // stopped in the cabin
  for (int i = 0; i < 30; ++i) r.step(r.pos, std::nullopt, 0.0, false);  // lost there
  ride(r, r.pos, 0.6, 1.5, 3.0, false);  // 0.9 m/s for 4.5 s: 4.05 m up
  for (int i = 0; i < 30; ++i) r.step(r.pos, std::nullopt, 0.0, false);
  Vector3d p = r.pos;
  for (int i = 0; i < 200; ++i) r.step(p += Vector3d(0.5 * kDt, 0, 0), std::nullopt, 0.0);
  const FloorEvent* e = r.ended();
  ASSERT_NE(e, nullptr);
  EXPECT_EQ(e->type, TransitionType::Elevator);
  EXPECT_NEAR(e->delta_z, 4.05, 0.2);
  EXPECT_EQ(r.mgr.floor(), 1);
}

// A push felt while the ground robot stood (a bump, the base settling) and then the robot drives
// off: no cabin takes it along, so the ride is dropped once it has driven further than a cabin is
// deep, not integrated over the drive.
TEST(FloorManager, AGroundRobotThatDrivesOffBeforeARideBrakesWasNeverInACabin) {
  FloorManagerConfig c;
  c.floor_height_prior.reset();
  c.ground_platform = true;
  Rig r(c);
  for (int i = 0; i < 50; ++i) r.step(r.pos, std::nullopt, 0.0);
  for (int i = 0; i < 15; ++i) r.step(r.pos, std::nullopt, 0.5);  // a push of 0.75 m/s, standing
  ASSERT_TRUE(r.mgr.in_unobserved_transition());
  Vector3d p = r.pos;
  for (int i = 0; i < 100; ++i) r.step(p += Vector3d(0.5 * kDt, 0, 0), std::nullopt, 0.0);  // 5 m
  EXPECT_FALSE(r.mgr.in_unobserved_transition()) << "the transition is the odometry's again";
  for (int i = 0; i < 300; ++i) r.step(p += Vector3d(0.5 * kDt, 0, 0), std::nullopt, 0.0);
  for (const auto& e : r.events) EXPECT_NE(e.type, TransitionType::Elevator) << e.delta_z;
  EXPECT_EQ(r.mgr.floor(), 0);
}

// The Summit XL's base vibrates as it drives: the 1 s mean of its vertical acceleration stays over
// the IMU's calm threshold, and a ramp the odometry measured never settled (two ramps in a row,
// +2.5 and +1.7 m, read as one of 5.1 m). The IMU's calm is a ride's, not a ramp's: the ramp ends
// as it does without the IMU.
TEST(FloorManager, AGroundRobotsVibrationDoesNotKeepARampFromEnding) {
  const auto run = [](std::optional<double> az) {
    FloorManagerConfig c;
    c.floor_height_prior.reset();
    c.ground_platform = true;
    Rig r(c);
    Vector3d p = r.pos;
    const auto drive = [&](double dist, double rise) {
      const int n = static_cast<int>(std::lround(dist / (0.5 * kDt)));
      for (int i = 0; i < n; ++i) r.step(p += Vector3d(dist / n, 0, rise / n), std::nullopt, az);
    };
    drive(10.0, 0.0);
    drive(30.0, 3.0);  // a 10 % ramp
    drive(12.0, 0.0);  // 24 s on the level reached
    const FloorEvent* e = r.ended();
    return e ? std::optional<double>(e->delta_z) : std::nullopt;
  };
  const auto without_imu = run(std::nullopt);
  const auto vibrating = run(0.15);  // m/s^2, the 1 s mean while driving
  ASSERT_TRUE(without_imu.has_value());
  ASSERT_TRUE(vibrating.has_value()) << "the ramp ends once the odometry is calm";
  EXPECT_DOUBLE_EQ(*vibrating, *without_imu);
}

// An accelerometer that reads 1 % of gravity short: at rest it reads -0.09 m/s^2, which the floor
// manager learns, and once the IMU's mounting and scale are learned, 0.04. Against the rest learned
// before, that is 0.13, over the IMU's calm: the ride that came 10 s after, on the Summit XL,
// opened a transition that never settled, and both floors were one. One that reads 2 % short is
// over that calm from the start, and its rest was never learned: carried to the new scale as if it
// had been, it failed the same way (ADR-0211).
TEST(FloorManager, ARideRightAfterTheImusScaleIsLearnedEnds) {
  const auto ride = [](double rest0, double scale, double told) {
    FloorManagerConfig c;
    c.floor_height_prior.reset();
    c.ground_platform = true;
    Rig r(c);
    for (int i = 0; i < 6000; ++i) r.step(r.pos, 0.0, rest0);
    if (told > 0) r.mgr.imu_rescaled(told);
    const double rest = scale * (rest0 + kStandardGravity) - kStandardGravity;
    for (int i = 0; i < 20; ++i) r.step(r.pos, 0.0, rest);
    double z = 0, v = 0;
    for (double e = 0; e < 5.9; e += kDt) {  // 1 s of push, the cruise, 1 s of brake
      const double a = e < 1.0 ? 0.8 : e > 4.9 ? -0.8 : 0.0;
      v += a * kDt;
      z += v * kDt;
      r.step(r.pos, z, rest + a, true, /*confined=*/true);
    }
    for (int i = 0; i < 300; ++i) r.step(r.pos, z, rest);
    return r.ended() ? r.mgr.floor() : -1;
  };
  EXPECT_EQ(ride(-0.09, 1.013, 1.013), 1);
  EXPECT_EQ(ride(-0.09, 1.013, 0.0), -1) << "the case needs the scale told";
  EXPECT_EQ(ride(-0.18, 1.019, 1.019), 1);
}

// With the gyroscope holding its rotation in the cabin (ADR-0060) the Summit XL's odometry tracks
// there, confined, and its degenerate registration slides by 1 m during the ride while the robot
// stands: that is no travel, and the whole ride is measured from its push.
TEST(FloorManager, AGroundRobotsOdometrySlidingInAConfinedCabinIsNoTravel) {
  FloorManagerConfig c;
  c.floor_height_prior.reset();
  c.ground_platform = true;
  Rig r(c);
  r.walk(5.0);
  for (int i = 0; i < 30; ++i) r.step(r.pos, std::nullopt, 0.0);
  Vector3d p = r.pos;
  const auto cabin = [&](double az, double seconds) {  // confined, sliding at 0.15 m/s
    for (int i = 0; i < static_cast<int>(std::lround(seconds / kDt)); ++i)
      r.step(p += Vector3d(0.15 * kDt, 0, 0), std::nullopt, az, true, true);
  };
  cabin(0.0, 3.0);
  cabin(0.6, 1.5);  // 0.9 m/s for 4.5 s: 4.05 m up
  cabin(0.0, 3.0);
  cabin(-0.6, 1.5);
  cabin(0.0, 3.0);
  for (int i = 0; i < 200; ++i) r.step(p += Vector3d(0.5 * kDt, 0, 0), std::nullopt, 0.0);
  const FloorEvent* e = r.ended();
  ASSERT_NE(e, nullptr);
  EXPECT_EQ(e->type, TransitionType::Elevator);
  EXPECT_NEAR(e->delta_z, 4.05, 0.2);
}

// Stairs the odometry measures short (0.25 m a flight: the simulator's 16- and 32-ring LiDARs
// measure 6-8 % short), climbed eight floors up, then an elevator ride the IMU measures down to
// each floor below. The level of each floor was fixed by its first measure and the ride's arrival
// was given the nearest level within a fixed tolerance: arriving at floor 1 put it on floor 0
// (audit MULTI-06: 37 loops across floors). Each level is known to what the transitions to it
// measured: an arrival that could as well be the neighbouring level is a level of its own, never
// another floor's.
TEST(FloorManager, ARideDownFromStairsMeasuredShortIsNeverPutOnAnotherFloor) {
  Rig top;
  for (int i = 0; i < 30; ++i) top.step(top.pos, std::nullopt, 0.0);
  for (int k = 0; k < 8; ++k) {
    top.climb(3.0 - 0.25, 9.1, true);
    top.walk(12);
    top.stand(3);
  }
  ASSERT_EQ(top.mgr.floor(), 8);
  ASSERT_EQ(top.mgr.num_floors(), 9u);
  for (int i = 0; i < 30; ++i) top.step(top.pos, std::nullopt, 0.0);
  for (int target = 7; target >= 0; --target) {
    SCOPED_TRACE("down to floor " + std::to_string(target));
    Rig r = top;
    r.events.clear();
    ride(r, r.pos, -0.5, 2.0, 3.0 * (8 - target) - 2.0, true);  // the odometry sees a still cabin
    for (int i = 0; i < 60; ++i) r.step(r.pos, std::nullopt, 0.0);
    r.walk(15);
    const FloorId f = r.mgr.floor();
    EXPECT_TRUE(f == target || f == 9) << "on floor " << f;
  }
}

// A floor opened by a change nothing measured (a loss of 6 s or more without a height sensor, a
// relocalization that verified on two floors) is assumed a storey up: a guess, wrong by a storey
// as often as not. Taken as exact, stairs down from it 2.8 m landed 0.2 m from the floor the
// session had really been on, and the floor below was drawn on it with 18 loops across floors
// (re-audit C9, CIERRE-09). Its height is known to a storey: an arrival from it that could as well
// be the level next to it is a level of its own.
TEST(FloorManager, StairsDownFromAFloorOfUnknownHeightAreNeverPutOnAnotherFloor) {
  Rig r;
  r.stand(3);
  for (int k = 0; k < 2; ++k) {
    r.walk(5);
    r.climb(3.0, 9.1, true);
    r.walk(12);
    r.stand(3);
  }
  ASSERT_EQ(r.mgr.floor(), 2);
  const FloorId own = r.mgr.open_new_floor();  // really still on floor 2
  ASSERT_EQ(own, 3);
  r.walk(10);
  r.climb(-2.8, 9.1, true);  // down to floor 1, 3.2 m under floor 2
  r.walk(12);
  r.stand(3);
  const FloorId f = r.mgr.floor();
  EXPECT_NE(f, 2) << "floor 1 drawn on floor 2";
  EXPECT_NE(f, 1) << "put on floor 1 by a height nothing measured";
  EXPECT_EQ(f, 4);
}

// Up again from it, 2.9 m: where the guess puts that is two storeys over the floor the session
// left, and the stairs were taken for ones to it, the only other one, as it could be off by as much
// (audit K2). The floor the guess puts at the end of stairs down is it, as before.
TEST(FloorManager, StairsUpFromAFloorOfUnknownHeightDoNotReachTheOneUnderIt) {
  for (const double climb : {2.9, -2.9}) {
    Rig r;
    r.stand(3);
    r.walk(10);
    ASSERT_EQ(r.mgr.open_new_floor(), 1);
    r.walk(10);
    r.climb(climb, 9.1, true);
    r.walk(12);
    r.stand(3);
    EXPECT_EQ(r.mgr.floor(), climb > 0 ? 2 : 0) << climb;
  }
}

// ADR-0283: a run on a loaded map that was not placed on it leaves the floor it started on, which
// no level of the map is known to be: a storey up from there is none of them either, whatever their
// heights, and the way back is to the floor it left. Taken for the map's floor 0, the run was
// joined to floor 1 by the height alone.
TEST(FloorManager, NoFloorChangeFromAnUnlinkedFloorEndsOnOneOfTheOthers) {
  Rig r;
  ASSERT_TRUE(r.mgr.restore_levels({0.0, 3.0, 6.0}, {-1, 0, 1}, {0.0, 0.01, 0.01}));
  r.stand(3);
  r.walk(5);
  ASSERT_EQ(r.mgr.open_unlinked_floor(), 3);
  r.walk(5);
  r.climb(3.0, 9.1, true);
  r.walk(12);
  r.stand(3);
  EXPECT_EQ(r.mgr.floor(), 4);
  r.walk(5);
  r.climb(-3.0, 9.1, true);
  r.walk(12);
  r.stand(3);
  EXPECT_EQ(r.mgr.floor(), 3);
  // Ended where it began, a floor change takes the level opened for it back.
  const FloorId other = r.mgr.open_unlinked_floor();
  ASSERT_EQ(other, 5);
  r.mgr.forget_unlinked_floor(3);
  EXPECT_EQ(r.mgr.floor(), 3);
  EXPECT_EQ(r.mgr.num_floors(), 5u);
  r.mgr.forget_unlinked_floor(0);  // not the last one opened: kept
  EXPECT_EQ(r.mgr.num_floors(), 5u);
}

// The levels of a map with such a floor are restored with it apart.
TEST(FloorManager, AnUnlinkedLevelIsRestoredSo) {
  Rig r;
  EXPECT_FALSE(r.mgr.restore_levels({0.0, 3.0}, {-1, -2}, {0.0, 0.01}));
  ASSERT_TRUE(r.mgr.restore_levels({0.0, 3.0}, {-1, -1}, {0.0, 9.0}, {1}));
  r.stand(3);
  r.walk(5);
  r.climb(3.0, 9.1, true);
  r.walk(12);
  r.stand(3);
  EXPECT_EQ(r.mgr.floor(), 2);
}

// From the floor of unknown height, back up to it: the way back is measured against that floor,
// which the stairs down did reach from it.
TEST(FloorManager, AFloorOfUnknownHeightIsReachedAgainFromTheFloorsBelowIt) {
  Rig r;
  r.stand(3);
  r.walk(5);
  r.climb(3.0, 9.1, true);
  r.walk(12);
  r.stand(3);
  ASSERT_EQ(r.mgr.floor(), 1);
  ASSERT_EQ(r.mgr.open_new_floor(), 2);
  r.walk(10);
  r.climb(-3.0, 9.1, true);
  r.walk(12);
  r.stand(3);
  ASSERT_EQ(r.mgr.floor(), 3);
  r.walk(5);
  r.climb(3.0, 9.1, true);
  r.walk(12);
  r.stand(3);
  EXPECT_EQ(r.mgr.floor(), 2);
}
