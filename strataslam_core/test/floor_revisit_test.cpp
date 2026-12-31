// A floor reached again by other stairs (ADR-0073) through the whole pipeline: the odometry
// measures the second flight longer than the first, the floor manager opens a new level near the
// first one, and the place recognition finds the arrival on that first level and puts it back
// there, also when the run ends before the transition closed (ADR-0074).
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <functional>
#include <memory>
#include <optional>
#include <random>
#include <string>
#include <thread>
#include <vector>

#include "strataslam/common/logging.hpp"
#include "strataslam/config/config.hpp"
#include "strataslam/pipeline/slam_system.hpp"

using namespace strataslam;
using Eigen::Vector3d;

namespace {

struct Messages final : Logger {
  std::vector<std::string> lines;
  void log(LogLevel, const std::string& m) override { lines.push_back(m); }
  bool said(const std::string& text) const {
    return std::any_of(lines.begin(), lines.end(),
                       [&](const std::string& m) { return m.find(text) != std::string::npos; });
  }
};

/// Random samples on o + u a + v b (u, v in [0, 1]), raised by `lift(x)` (a ramp).
void face(std::vector<Vector3d>& pts, std::mt19937& rng, const Vector3d& o, const Vector3d& a,
          const Vector3d& b, double per_m2, const std::function<double(double)>& lift = {}) {
  std::uniform_real_distribution<double> u(0, 1);
  const int n = static_cast<int>(a.norm() * b.norm() * per_m2);
  for (int i = 0; i < n; ++i) {
    Vector3d p = o + u(rng) * a + u(rng) * b;
    if (lift) p.z() += lift(p.x());
    pts.push_back(p);
  }
}

constexpr double kDensity = 6;      // points per m^2
constexpr double kSlope = 1 / 3.0;  // both ramps
constexpr double kRampA = 9.0;      // m, 3 m up
constexpr double kCorridorEnd = 21.0;
/// m, how much lower room B is than room A: over the floor manager's level tolerance (0.6 m without
/// a floor height prior) and under the change that makes a level (1.5 m), so a new level near floor
/// 0 for the place to decide.
constexpr double kDrop = 1.0;
constexpr double kRampB = (3.0 + kDrop) / kSlope;  // m, down to room B
constexpr double kFootB = kCorridorEnd + kRampB;
constexpr double kRoomB = kFootB;  // the room at the foot of ramp B starts here

/// A room `depth` x 8 m with pillars, its door at local x = 0 opening onto the foot of a ramp up
/// +x: the ramp's first `ramp` metres with its side walls. In local coordinates; `place` puts each
/// point. `other`: a room of another shape (deeper, its pillars elsewhere).
void room_with_ramp_foot(std::vector<Vector3d>& w, std::mt19937& rng, double ramp,
                         const std::function<Vector3d(const Vector3d&)>& place,
                         bool other = false) {
  std::vector<Vector3d> pts;
  const double d = other ? 12.0 : 8.0, hw = other ? 2.5 : 4.0;
  face(pts, rng, {-d, -hw, 0}, {d, 0, 0}, {0, 2 * hw, 0}, kDensity);  // floor
  face(pts, rng, {-d, -hw, 0}, {0, 2 * hw, 0}, {0, 0, 3}, kDensity);  // back wall
  face(pts, rng, {-d, -hw, 0}, {d, 0, 0}, {0, 0, 3}, kDensity);       // side walls
  face(pts, rng, {-d, hw, 0}, {d, 0, 0}, {0, 0, 3}, kDensity);
  face(pts, rng, {0, -hw, 0}, {0, hw - 1.5, 0}, {0, 0, 3}, kDensity);  // the door's wall
  face(pts, rng, {0, 1.5, 0}, {0, hw - 1.5, 0}, {0, 0, 3}, kDensity);
  const auto pillars =
      other ? std::vector<std::pair<double, double>>{{-1.5, -1.8}, {-4.0, 1.2}}
            : std::vector<std::pair<double, double>>{{-2.5, 2.0}, {-5.5, -2.5}, {-6.5, 2.5}};
  for (const auto& [x, y] : pillars) {
    face(pts, rng, {x, y, 0}, {0.6, 0, 0}, {0, 0, 3}, 2 * kDensity);
    face(pts, rng, {x, y, 0}, {0, 0.6, 0}, {0, 0, 3}, 2 * kDensity);
  }
  const auto up = [](double x) { return kSlope * x; };
  face(pts, rng, {0, -1.5, 0}, {ramp, 0, 0}, {0, 3, 0}, kDensity, up);
  face(pts, rng, {0, -1.5, 0}, {ramp, 0, 0}, {0, 0, 3}, kDensity, up);
  face(pts, rng, {0, 1.5, 0}, {ramp, 0, 0}, {0, 0, 3}, kDensity, up);
  for (const auto& p : pts) w.push_back(place(p));
}

/// Room A at the origin, ramp A up 3 m to a corridor, ramp B down 3 + kDrop m from it to room B:
/// room B and the foot of ramp B are room A and the foot of ramp A turned round, kDrop lower. The
/// odometry measures both flights right; the building is what a staircase the odometry reads kDrop
/// too long (ADR-0073: seen hand-held and on a Summit XL) makes of a real one: the place is floor
/// 0, the stairs say a level below it.
std::vector<Vector3d> building(bool same_room) {
  std::vector<Vector3d> w;
  std::mt19937 rng(7);
  room_with_ramp_foot(w, rng, kRampA, [](const Vector3d& p) { return p; });
  // The corridor of the upper floor, with a few boxes.
  face(w, rng, {kRampA, -1.5, 3}, {kCorridorEnd - kRampA, 0, 0}, {0, 3, 0}, kDensity);
  face(w, rng, {kRampA, -1.5, 3}, {kCorridorEnd - kRampA, 0, 0}, {0, 0, 3}, kDensity);
  face(w, rng, {kRampA, 1.5, 3}, {kCorridorEnd - kRampA, 0, 0}, {0, 0, 3}, kDensity);
  for (const double x : {12.0, 15.5, 19.0})
    face(w, rng, {x, 0.8, 3}, {0.7, 0, 0}, {0, 0, 1.5}, 2 * kDensity);
  // Ramp B above room B's ramp foot (which room_with_ramp_foot adds).
  const auto down = [](double x) { return 3.0 - kSlope * (x - kCorridorEnd); };
  const double above = kRampB - kRampA;
  face(w, rng, {kCorridorEnd, -1.5, 0}, {above, 0, 0}, {0, 3, 0}, kDensity, down);
  face(w, rng, {kCorridorEnd, -1.5, 0}, {above, 0, 0}, {0, 0, 3}, kDensity, down);
  face(w, rng, {kCorridorEnd, 1.5, 0}, {above, 0, 0}, {0, 0, 3}, kDensity, down);
  room_with_ramp_foot(
      w, rng, kRampA,
      [](const Vector3d& p) { return Vector3d(kRoomB - p.x(), -p.y(), p.z() - kDrop); },
      !same_room);
  return w;
}

/// Where a room unlike any other stands, far from the route (reached only by a jump: a ride the
/// odometry did not follow).
constexpr double kFar = 100.0;

/// Height of the walking surface at x along the route.
double surface(double x) {
  if (x <= 0 || x > kFar - 20) return 0;
  if (x <= kRampA) return kSlope * x;
  if (x <= kCorridorEnd) return 3;
  if (x <= kFootB) return 3 - kSlope * (x - kCorridorEnd);
  return -kDrop;
}

/// A corridor along x, 3 m wide and high, closed at x = -112 and 2, whose bays repeat every 30 m
/// from -100 to -10: the same fins at the same places of each (offices along a corridor). A scan
/// anywhere between -88 and -22 looks the same 30 m along. `length`: shorter bays, with the fins
/// that fall in them.
std::vector<Vector3d> corridor_of_like_bays(double length = 30) {
  std::vector<Vector3d> w;
  std::mt19937 rng(5);
  constexpr double a = -112, b = 2;
  face(w, rng, {a, -1.5, 0}, {b - a, 0, 0}, {0, 3, 0}, kDensity);  // floor
  face(w, rng, {a, -1.5, 3}, {b - a, 0, 0}, {0, 3, 0}, kDensity);  // ceiling
  face(w, rng, {a, -1.5, 0}, {b - a, 0, 0}, {0, 0, 3}, kDensity);  // walls
  face(w, rng, {a, 1.5, 0}, {b - a, 0, 0}, {0, 0, 3}, kDensity);
  face(w, rng, {a, -1.5, 0}, {0, 3, 0}, {0, 0, 3}, kDensity);  // ends
  face(w, rng, {b, -1.5, 0}, {0, 3, 0}, {0, 0, 3}, kDensity);
  // Fins out of the walls (door frames, columns), at no regular spacing within a bay.
  struct Fin {
    double x, side, depth;  // `side` +-1: the wall it stands out of
  };
  const std::vector<Fin> bay{{1, -1, 0.9},  {2, 1, 0.8},    {4, 1, 1.1},    {5.5, -1, 0.6},
                             {9, 1, 0.5},   {11, -1, 1.0},  {13.5, 1, 1.2}, {16.5, 1, 0.7},
                             {19, -1, 0.5}, {21.5, 1, 0.9}, {24, 1, 1.0},   {27.5, -1, 0.8}};
  for (double x0 = -100; x0 < -10; x0 += length)
    for (const Fin& f : bay)
      for (const double dx : {0.0, 0.3}) {
        if (f.x >= length) continue;
        face(w, rng, {x0 + f.x + dx, f.side * 1.5, 0}, {0, -f.side * f.depth, 0}, {0, 0, 3},
             6 * kDensity);
      }
  return w;
}

/// A corridor along x, 3 m wide and high, closed at x = -80 and 2, with fins out of its walls at
/// random places: no stretch of it looks like another.
std::vector<Vector3d> corridor_unlike() {
  std::vector<Vector3d> w;
  std::mt19937 rng(7);
  constexpr double a = -80, b = 2;
  face(w, rng, {a, -1.5, 0}, {b - a, 0, 0}, {0, 3, 0}, kDensity);  // floor
  face(w, rng, {a, -1.5, 3}, {b - a, 0, 0}, {0, 3, 0}, kDensity);  // ceiling
  face(w, rng, {a, -1.5, 0}, {b - a, 0, 0}, {0, 0, 3}, kDensity);  // walls
  face(w, rng, {a, 1.5, 0}, {b - a, 0, 0}, {0, 0, 3}, kDensity);
  face(w, rng, {a, -1.5, 0}, {0, 3, 0}, {0, 0, 3}, kDensity);  // ends
  face(w, rng, {b, -1.5, 0}, {0, 3, 0}, {0, 0, 3}, kDensity);
  std::uniform_real_distribution<double> gap(1.0, 4.0), depth(0.4, 1.2), side(0, 1);
  for (double x = a + 2; x < b - 2; x += gap(rng)) {
    const double sd = side(rng) < 0.5 ? -1.0 : 1.0, d = depth(rng);
    for (const double dx : {0.0, 0.3})
      face(w, rng, {x + dx, sd * 1.5, 0}, {0, -sd * d, 0}, {0, 0, 3}, 6 * kDensity);
  }
  return w;
}

/// Height of a floor in two parts joined by a gentle ramp, 0.5 m from one to the other, and of the
/// ramp from the upper part to the floor above, 3 m up.
double split_level(double x) {
  if (x < -6) return 0;
  if (x < 2) return 0.5 * (x + 6) / 8;
  if (x < 20) return 0.5;
  if (x < 29) return 0.5 + kSlope * (x - 20);
  return 3.5;
}

/// The corridor over `split_level`, 3 m wide and high, with fins at random places.
std::vector<Vector3d> split_level_corridor() {
  std::vector<Vector3d> w;
  std::mt19937 rng(17);
  constexpr double a = -18, b = 48;
  face(w, rng, {a, -1.5, 0}, {b - a, 0, 0}, {0, 3, 0}, kDensity, split_level);
  face(w, rng, {a, -1.5, 0}, {b - a, 0, 0}, {0, 0, 3}, kDensity, split_level);
  face(w, rng, {a, 1.5, 0}, {b - a, 0, 0}, {0, 0, 3}, kDensity, split_level);
  face(w, rng, {a, -1.5, 0}, {0, 3, 0}, {0, 0, 3}, kDensity, split_level);
  face(w, rng, {b, -1.5, 0}, {0, 3, 0}, {0, 0, 3}, kDensity, split_level);
  std::uniform_real_distribution<double> gap(1.0, 4.0), depth(0.4, 1.0), side(0, 1);
  for (double x = a + 2; x < b - 2; x += gap(rng)) {
    const double sd = side(rng) < 0.5 ? -1.0 : 1.0, d = depth(rng);
    for (const double dx : {0.0, 0.3})
      face(w, rng, {x + dx, sd * 1.5, 0}, {0, -sd * d, 0}, {0, 0, 3}, 6 * kDensity, split_level);
  }
  return w;
}

struct Walk {
  std::shared_ptr<Messages> messages = std::make_shared<Messages>();
  std::unique_ptr<SlamSystem> slam;
  std::vector<Vector3d> world;
  std::function<double(double)> ground = surface;  ///< height of the walking surface at x
  double noise = 0;  ///< m, standard deviation of each point's range noise
  std::mt19937 rng{11};
  double t = 0;
  double x = -0.5, yaw = M_PI;  // in room A, facing its back wall
  double carry = 1.2;           ///< m, the sensor above the walking surface
  bool imu_sends = false;       ///< an IMU at rest in the vertical (100 Hz) before each scan
  bool baro_sends = false;      ///< a barometer at a constant pressure, one sample per scan
  int imu_drop = 0;  ///< IMU samples lost in a row in each scan's 0.2 s (a driver's short gaps)
  double last_yaw = M_PI;

  /// `same_room`: room B is room A turned round (the place of floor 0), or another room. `imu`,
  /// `baro`: the profile declares an IMU that measures floor changes, a barometer, sending while
  /// `imu_sends`, `baro_sends`.
  explicit Walk(bool same_room = true, bool imu = false, bool baro = false,
                Platform platform = Platform::Handheld, const SystemTuning& tuning = {})
      : world(building(same_room)) {
    Config cfg;
    cfg.robot.platform = platform;
    cfg.sensors.lidar.enabled = true;
    cfg.sensors.imu.enabled = imu;
    cfg.sensors.barometer.enabled = baro;
    imu_sends = imu;
    baro_sends = baro;
    cfg.fusion.odometry_from = OdometryFrom::Lidar;
    cfg.multifloor.floor_height_prior.reset();  // as in a real building: storeys differ
    slam = std::make_unique<SlamSystem>(cfg, Extrinsics(), tuning, messages);
    // A hall at kFar, 14 x 7 m, its pillars where no room of the route has them.
    std::mt19937 rng(13);
    face(world, rng, {kFar - 14, -3.5, 0}, {14, 0, 0}, {0, 7, 0}, kDensity);
    face(world, rng, {kFar - 14, -3.5, 0}, {14, 0, 0}, {0, 0, 3}, kDensity);
    face(world, rng, {kFar - 14, 3.5, 0}, {14, 0, 0}, {0, 0, 3}, kDensity);
    face(world, rng, {kFar - 14, -3.5, 0}, {0, 7, 0}, {0, 0, 3}, kDensity);
    face(world, rng, {kFar, -3.5, 0}, {0, 7, 0}, {0, 0, 3}, kDensity);
    for (const auto& [px, py] :
         std::vector<std::pair<double, double>>{{-3, 1.5}, {-6.5, -2}, {-10, 0.5}, {-12, -1}}) {
      face(world, rng, {kFar + px, py, 0}, {0.5, 0, 0}, {0, 0, 3}, 2 * kDensity);
      face(world, rng, {kFar + px, py, 0}, {0, 0.5, 0}, {0, 0, 3}, 2 * kDensity);
    }
  }
  /// A scan (5 Hz) of the world within 12 m, the sensor 1.2 m above the walking surface.
  void scan() {
    const gtsam::Pose3 T(gtsam::Rot3::Yaw(yaw), gtsam::Point3(x, 0, ground(x) + carry));
    LidarScan s;
    s.stamp = 1'000'000'000LL + static_cast<Timestamp>(std::llround(t * 1e9));
    if (imu_sends) {
      for (int k = 19; k >= 0; --k) {  // the 0.2 s since the last scan, turning as the scan did
        if (k >= 10 && k < 10 + imu_drop) continue;
        ImuSample m;
        m.stamp = s.stamp - k * 10'000'000LL;
        m.accel = Vector3d(0, 0, 9.80665);
        m.gyro = Vector3d(0, 0, std::remainder(yaw - last_yaw, 2 * M_PI) / 0.2);
        slam->add_imu(m);
      }
    }
    last_yaw = yaw;
    if (baro_sends) slam->add_baro({s.stamp, 101325.0});
    std::normal_distribution<double> n(0.0, 1.0);
    for (const auto& p : world)
      if ((p - T.translation()).norm() < 12.0) {
        Vector3d q = T.transformTo(p);
        if (noise > 0) q *= 1.0 + noise * n(rng) / q.norm();
        s.points.push_back(q.cast<float>());
      }
    slam->add_lidar(s);
    t += 0.2;
  }
  /// The sensor picked up or put down to `to` m above the floor at 1.5 m/s, straight up.
  void lift_to(double to) {
    while (std::abs(to - carry) > 1e-9) {
      carry = std::abs(to - carry) < 0.3 ? to : carry + (to > carry ? 0.3 : -0.3);
      scan();
    }
  }
  void stand(double seconds) {
    for (double e = 0; e < seconds; e += 0.2) scan();
  }
  /// To `to` along the route at 1 m/s horizontally, facing the way it goes.
  void walk_to(double to) {
    yaw = to < x ? M_PI : 0.0;
    const double step = to < x ? -0.2 : 0.2;
    while (std::abs(to - x) > 1e-9) {
      x = std::abs(to - x) < 0.2 ? to : x + step;
      scan();
    }
  }
  /// Half a turn on the spot, at 0.75 rad/s.
  void turn_round() {
    const double to = yaw + M_PI;
    while (yaw < to - 1e-9) {
      yaw = std::min(to, yaw + 0.15);
      scan();
    }
    yaw = std::remainder(yaw, 2 * M_PI);
  }
  /// Room A, out and back (its first keyframes are the place recognition's: the most recent ones
  /// are not candidates), up ramp A and along the corridor, then down ramp B.
  void to_the_foot_of_ramp_b() {
    stand(2);
    walk_to(-7);
    turn_round();
    walk_to(kRampA + 4);
    stand(6);
    walk_to(kFootB);
  }
  /// Up and down room B, some 16 m: without a prior a floor reached by a climb walked is walked on
  /// before its transition ends (ADR-0136).
  void about_room_b() {
    walk_to(kRoomB + 7);
    turn_round();
    walk_to(kRoomB + 2);
    turn_round();
    walk_to(kRoomB + 6);
    stand(8);
  }
};

}  // namespace

TEST(FloorRevisit, AFloorReachedAgainByLongerStairsIsPutBackOnItByThePlace) {
  Walk w;
  w.to_the_foot_of_ramp_b();
  w.about_room_b();
  ASSERT_EQ(w.slam->transitions().size(), 2u);
  EXPECT_EQ(w.slam->transitions()[0].to, 1);
  EXPECT_NEAR(*w.slam->transitions()[0].delta_z, 3.0, 0.3);
  EXPECT_NEAR(*w.slam->transitions()[1].delta_z, -3.0 - kDrop, 0.3)
      << "the stairs measured as they are";
  EXPECT_TRUE(w.messages->said("floor 0 reached again"));
  EXPECT_FALSE(w.messages->said("over the same floor")) << "the ramps are no device picked up";
  EXPECT_EQ(w.slam->transitions()[1].to, 0) << "back on floor 0, not on a level below it";
  EXPECT_EQ(w.slam->current_floor(), 0);
  EXPECT_EQ(w.slam->floor_status().num_floors, 2u);
}

// A floor is not flat (ADR-0266): mapped from its lower part, left from the upper one, 0.5 m over
// it, and reached again there by the same way. It was put at the height of the floor's first
// keyframe, 0.5 m under the place it had come back to.
TEST(FloorRevisit, AFloorReachedAgainTakesTheHeightOfThePlaceItComesBackTo) {
  Walk w(true, false, false, Platform::Ground);
  w.world = split_level_corridor();
  w.ground = split_level;
  w.x = -14;
  w.yaw = 0;
  w.stand(2);
  w.walk_to(42);
  w.stand(6);
  w.turn_round();
  w.walk_to(4);
  w.stand(6);
  const auto& tr = w.slam->transitions();
  ASSERT_EQ(tr.size(), 2u);
  ASSERT_EQ(tr[1].to, 0);
  const FloorGraph& f0 = w.slam->backend().floor(0);
  const double back = f0.pose(tr[1].kf_after).z() - f0.pose(f0.keyframe_ids().front()).z();
  EXPECT_NEAR(back, 0.5, 0.1);
}

TEST(FloorRevisit, AtTheEndOfTheRunTheOpenTransitionReachesTheFloorItsPlaceIsOn) {
  Walk w;
  w.to_the_foot_of_ramp_b();
  w.walk_to(kRoomB + 1.5);  // the run ends before the transition closed
  ASSERT_EQ(w.slam->transitions().size(), 1u);
  const MapData map = w.slam->finalize();
  EXPECT_TRUE(w.messages->said("end of the run with a floor transition open"));
  EXPECT_TRUE(w.messages->said("floor 0 reached again"));
  ASSERT_EQ(w.slam->transitions().size(), 2u);
  EXPECT_EQ(w.slam->transitions()[1].to, 0);
  EXPECT_EQ(map.floors.size(), 2u);
  // The descent's keyframes joined floor 0, the floor it reached (before ADR-0074 they stayed on
  // the withdrawn level, with no transition).
  const auto& kfs = w.slam->keyframes();
  ASSERT_FALSE(kfs.empty());
  EXPECT_EQ(kfs.back().floor, 0);
}

// The same stairs to a room that is not room A: the place does not say floor 0, and the level the
// stairs measured stays.
TEST(FloorRevisit, ANewLevelNearAFloorStaysWhenItsPlaceIsAnother) {
  Walk w(/*same_room=*/false);
  w.to_the_foot_of_ramp_b();
  w.about_room_b();
  ASSERT_EQ(w.slam->transitions().size(), 2u);
  EXPECT_TRUE(w.messages->said("from floor 0: not seen as the same place"));
  EXPECT_FALSE(w.messages->said("reached again"));
  EXPECT_EQ(w.slam->transitions()[1].to, 2);
  EXPECT_EQ(w.slam->floor_status().num_floors, 3u);
}

// The TF floor_<k> -> odom carries the graph's correction: the robot drawn from its odometry stands
// on its latest optimized keyframe, or where the keyframe its chain was anchored on puts it
// (ADR-0135). The floor's anchor (the odometry when the floor was opened)
// leaves it off by the drift the loop closures corrected; with a 3 cm range noise the scans drift,
// and walking up and down room A closes loops. A Summit XL elevator recording was 4.5 m off with
// the anchor, in the live view as in RViz. The correction is level: the keyframe's own roll and
// pitch (a robot on a ramp) would tilt the whole odometry frame about it, metres of height tens of
// metres away (on a Summit XL recording).
// Audit C-13: the floors where the fusion of their transitions puts them, during the run.
TEST(FloorRevisit, TheFloorsArePlacedOnlineByTheirTransitions) {
  Walk w;
  w.stand(2);
  const auto one = w.slam->online_placement();
  EXPECT_TRUE(one.map_from_floor.empty()) << "one floor: nothing to place";
  EXPECT_EQ(w.slam->online_placement().version, one.version) << "nothing changed";
  w.to_the_foot_of_ramp_b();
  ASSERT_EQ(w.slam->transitions().size(), 1u);
  const auto two = w.slam->online_placement();
  EXPECT_NE(two.version, one.version);
  ASSERT_TRUE(two.map_from_floor.count(0) && two.map_from_floor.count(1));
  EXPECT_TRUE(two.map_from_floor.at(0).equals(gtsam::Pose3(), 1e-9)) << "floor 0 is the map";
  EXPECT_NEAR(two.map_from_floor.at(1).z(), *w.slam->transitions()[0].delta_z, 0.3);
  w.about_room_b();
  ASSERT_EQ(w.slam->transitions().size(), 2u);
  const auto back = w.slam->online_placement();
  EXPECT_NE(back.version, two.version) << "the way back is fused too";
  ASSERT_TRUE(back.map_from_floor.count(1));
  // 3 m up by one way and 3 + kDrop down by the other, to the same floor: between the two.
  EXPECT_NEAR(back.map_from_floor.at(1).z(), 3.0 + kDrop / 2, 0.3);
}

// Re-audit PERF-04 (ADR-0202): a save during the run takes what the map is made of and makes it in
// another thread, the run going on. It is the map as it stood, whatever the run did meanwhile.
TEST(FloorRevisit, ASaveMadeInAnotherThreadIsTheMapAsItStood) {
  Walk w;
  w.noise = 0.03;
  const auto lap = [&] {
    w.walk_to(-7);
    w.turn_round();
    w.walk_to(-0.5);
    w.turn_round();
  };
  w.stand(2);
  lap();
  const MapData stood = w.slam->snapshot("profile");
  const auto task = w.slam->snapshot_task("profile");
  MapData made;
  std::thread saver([&] {
    for (int i = 0; i < 3; ++i) made = task();
  });
  lap();
  w.to_the_foot_of_ramp_b();
  saver.join();
  ASSERT_EQ(stood.floors.size(), 1u);
  EXPECT_FALSE(stood.floors[0].clouds.empty());
  EXPECT_TRUE(made == stood);
  EXPECT_FALSE(w.slam->snapshot("profile") == stood) << "the run went on";
}

// Re-audit PERF-01 (ADR-0199): a caller that cannot keep up sheds the loops and the revisits that
// do not fit, and has them all back once it can. The tracking goes on, and what each stage takes is
// told.
TEST(FloorRevisit, AnOverloadedCallerShedsTheLoopSearch) {
  const auto laps = [](Walk& w, int n) {
    for (int k = 0; k < n; ++k) {
      w.walk_to(-7);
      w.turn_round();
      w.walk_to(-0.5);
      w.turn_round();
    }
  };
  {
    SCOPED_TRACE("no search fits");
    SystemTuning tuning;
    tuning.overload_search_s = 0.0;
    Walk w(true, false, false, Platform::Handheld, tuning);
    w.noise = 0.03;
    w.stand(2);
    w.slam->set_load_shedding(true);
    laps(w, 2);
    EXPECT_TRUE(w.slam->loops().empty());
    EXPECT_EQ(w.slam->revisit_keyframes_skipped(), 0u);
    EXPECT_GT(w.slam->loop_searches_shed(), 0u);
    EXPECT_EQ(w.slam->tracking_quality().state, TrackingState::Good);
    const StageTimes shed = w.slam->take_stage_times();
    EXPECT_GT(shed.frame.count, 100u);
    EXPECT_EQ(shed.tracking.count, shed.frame.count);
    EXPECT_EQ(shed.verification.count, 0u);
    EXPECT_GE(shed.frame.total_s, shed.tracking.total_s);
    EXPECT_GE(shed.frame.max_s, shed.frame.mean_s());

    w.slam->set_load_shedding(false);
    const size_t searches = w.slam->loop_searches_shed();
    laps(w, 1);
    EXPECT_FALSE(w.slam->loops().empty());
    EXPECT_EQ(w.slam->loop_searches_shed(), searches);
    EXPECT_GT(w.slam->take_stage_times().verification.count, 0u);
  }
  {
    SCOPED_TRACE("each fits, not all of them");
    SystemTuning tuning;
    tuning.overload_search_s = 60.0;
    tuning.overload_search_share = 0.1;
    Walk w(true, false, false, Platform::Handheld, tuning);
    w.noise = 0.03;
    w.stand(2);
    w.slam->set_load_shedding(true);
    laps(w, 2);
    const StageTimes some = w.slam->take_stage_times();
    EXPECT_GT(some.verification.count, 0u);
    EXPECT_GT(w.slam->loop_searches_shed(), 0u);
    EXPECT_LT(some.verification.total_s, 0.3 * some.frame.total_s);
  }
}

TEST(FloorRevisit, TheFloorToOdometryTransformCarriesTheCorrectionOfTheGraph) {
  Walk w;
  w.noise = 0.03;
  w.stand(2);
  for (int k = 0; k < 3; ++k) {
    w.walk_to(-7);
    w.turn_round();
    w.walk_to(-0.5);
    w.turn_round();
  }
  int loops = 0;
  for (const auto& m : w.messages->lines)
    loops += m.find("loop closure accepted") != std::string::npos;
  ASSERT_GT(loops, 0);
  const auto corrected = w.slam->floor_from_odom();
  const auto anchor = w.slam->floor_anchor_from_odom();
  ASSERT_TRUE(corrected && anchor);
  const auto path = w.slam->floor_path(0);
  ASSERT_FALSE(path.empty());
  // Walked again, room A adds no keyframes: the chain is anchored on the first pass's (ADR-0135),
  // and the TF follows the anchor, where the registration put the odometry.
  ASSERT_GT(w.slam->revisit_keyframes_skipped(), 0u);
  const auto odom = w.slam->current_pose_odom();
  ASSERT_TRUE(odom);
  const gtsam::Pose3 drawn = *corrected * *odom;
  const gtsam::Pose3 anchored = *anchor * *odom;
  // Against the truth, from the first keyframe (where the walk started, standing).
  const gtsam::Pose3 start(gtsam::Rot3::Yaw(M_PI), gtsam::Point3(-0.5, 0, 0));
  const gtsam::Pose3 now(gtsam::Rot3::Yaw(w.yaw), gtsam::Point3(w.x, 0, 0));
  const Eigen::Vector3d truth = start.between(now).translation();
  const auto off = [&](const gtsam::Pose3& p) {
    const Eigen::Vector3d d = path.front().second.between(p).translation() - truth;
    return Eigen::Vector2d(d.x(), d.y()).norm();
  };
  // The loops and the anchor corrected the drift: the anchor of the floor misses it, the TF not.
  EXPECT_LT(off(drawn), 0.02);
  EXPECT_GT((anchored.translation() - drawn.translation()).norm(), 5e-4);
  // Heading and position only: the keyframe's roll and pitch would tilt the whole odometry frame.
  EXPECT_LT(
      (corrected->rotation().matrix() * Eigen::Vector3d::UnitZ() - Eigen::Vector3d::UnitZ()).norm(),
      1e-9);
}

// ADR-0135: a loss that starts while the chain is anchored on the first pass's keyframes first adds
// the keyframe the revisit did not add: a loss (as a floor change) starts from the last keyframe of
// the floor, its pose and its time, and the anchor's are the first pass's, 10 s and more before.
TEST(FloorRevisit, ALossWhileAnchoredStartsFromWhereTheRobotWas) {
  Walk w;
  w.stand(2);
  w.walk_to(-7);
  w.turn_round();
  w.walk_to(-0.5);
  w.turn_round();
  w.walk_to(-6);
  const size_t kfs = w.slam->keyframes().size(), skipped = w.slam->revisit_keyframes_skipped();
  ASSERT_GT(skipped, 0u);
  const auto here = w.slam->current_pose_odom();
  ASSERT_TRUE(here);
  LidarScan s;  // too few points to register: lost
  s.stamp = 1'000'000'000LL + static_cast<Timestamp>(std::llround(w.t * 1e9));
  for (int k = 0; k < 5; ++k) s.points.push_back(Eigen::Vector3f(1.0f + k, 0.5f, 0.2f));
  w.slam->add_lidar(s);
  ASSERT_EQ(w.slam->keyframes().size(), kfs + 1);
  EXPECT_EQ(w.slam->revisit_keyframes_skipped(), skipped - 1);
  const auto& added = w.slam->keyframes().back();
  EXPECT_LT((added.T_odom_base.translation() - here->translation()).norm(), 0.3);
  EXPECT_GT(added.stamp, s.stamp - 1'000'000'000LL);
}

// Lost while driving a route again, whose keyframes are not added (ADR-0135), and found 3 m on: it
// went blind at the speed it was driving at, though its last keyframes do not say it (the one
// before the last is the first pass's), and is placed where it is. It took it for standing, and
// refused the place as out of reach.
TEST(FloorRevisit, ASessionLostOnARouteDrivenAgainWentOnAtItsSpeed) {
  Walk w;
  w.stand(2);
  w.walk_to(-7);
  w.turn_round();
  w.walk_to(-0.5);
  w.turn_round();
  w.walk_to(-7);
  w.turn_round();
  w.walk_to(-4);
  ASSERT_GT(w.slam->revisit_keyframes_skipped(), 0u);
  w.x = 3 * kFar;  // the LiDAR sees nothing: lost
  w.stand(3);
  w.x = -1;
  w.stand(3);
  EXPECT_TRUE(w.messages->said("relocalized: session placed on its floor"));
  EXPECT_EQ(w.slam->floor_status().num_floors, 1u);
  const auto path = w.slam->floor_path(0);  // from x = -0.5 to -1
  ASSERT_FALSE(path.empty());
  EXPECT_NEAR(
      (path.back().second.translation() - path.front().second.translation()).head<2>().norm(), 0.5,
      0.5);
}

// A hand-held sensor picked up from the floor (0.3 m to 1.3 m above it in 0.7 s) opens a
// transition by its height; the LiDAR sees the same floor under it before and after, so it is
// told for what it is and the transition ends on floor 0 at once, not when the walk calms down
// (a carried IMU never does: a hand-held rig spent 120 s of its floor 0 in a transition).
TEST(FloorRevisit, ASensorPickedUpFromTheFloorIsNoFloorChange) {
  Walk w;
  w.carry = 0.3;
  w.stand(3);
  w.lift_to(1.3);
  w.stand(1.0);
  EXPECT_TRUE(w.messages->said("the sensor was picked up"));
  EXPECT_EQ(w.slam->floor_status().state, FloorState::OnFloor);
  EXPECT_EQ(w.slam->current_floor(), 0);
  w.walk_to(-7);
  w.stand(2);
  w.lift_to(0.3);  // put down again
  w.stand(1.0);
  EXPECT_TRUE(w.messages->said("the sensor was put down"));
  EXPECT_EQ(w.slam->floor_status().state, FloorState::OnFloor);
  EXPECT_TRUE(w.slam->transitions().empty());
  EXPECT_EQ(w.slam->floor_status().num_floors, 1u);
}

// A live view's floor cloud may be built from part of each keyframe's points (`max_points`): fewer
// points, the same floor (its extent), and the saved map's cloud keeps them all.
TEST(FloorRevisit, AViewsFloorCloudIsBuiltFromFewerPointsAndCoversTheSameFloor) {
  Walk w;
  w.stand(2);
  w.walk_to(-7);
  const auto full = w.slam->floor_cloud(0, 0.1);
  const auto view = w.slam->floor_cloud(0, 0.1, 2000);
  ASSERT_GT(full.size(), 2000u);
  EXPECT_LT(view.size(), full.size());
  EXPECT_GT(view.size(), 500u);
  auto extent = [](const std::vector<Eigen::Vector3f>& c) {
    Eigen::Vector3f lo = c.front(), hi = c.front();
    for (const auto& p : c) {
      lo = lo.cwiseMin(p);
      hi = hi.cwiseMax(p);
    }
    return std::make_pair(lo, hi);
  };
  const auto [lo_f, hi_f] = extent(full);
  const auto [lo_v, hi_v] = extent(view);
  EXPECT_LT((lo_f - lo_v).norm(), 1.0f);
  EXPECT_LT((hi_f - hi_v).norm(), 1.0f);
}

// Without a height sensor a tracking loss may be a floor change nobody saw (an elevator ride), so
// relocalization looked at every floor and a failure to relocalize opened a new floor. A floor
// change takes longer than the shortest ride: the doors close, it rides a floor, they open. A
// session blind for 3 s (the LiDAR covered while walking a floor, audit PIPE-01) is on the floor it
// left, as with a height sensor, and kept there (ADR-0105); blind for 8 s it may have ridden: a new
// floor.
TEST(FloorRevisit, ASessionBlindForLessThanAFloorChangeTakesIsKeptOnItsFloor) {
  for (const double blind : {3.0, 8.0}) {
    Walk w;
    w.stand(2);
    w.walk_to(-7);
    w.turn_round();
    w.walk_to(-1);
    w.x = 3 * kFar;  // the LiDAR sees nothing: the odometry is lost
    w.stand(blind);
    w.x = kFar - 1;  // and found again in a hall it never saw
    w.stand(3);
    w.walk_to(kFar - 9);
    w.slam->finalize();
    SCOPED_TRACE(blind);
    if (blind < SystemTuning().min_floor_change_s) {
      EXPECT_TRUE(w.messages->said("too short for a floor change: session kept on its floor"));
      EXPECT_EQ(w.slam->floor_status().num_floors, 1u);
    } else {
      EXPECT_TRUE(w.messages->said("opened a new floor (unobservable change)"));
      EXPECT_EQ(w.slam->floor_status().num_floors, 2u);
    }
  }
}

// Kept on its floor after 3 s blind, the session was placed by the first place of the floor that
// verified: in a corridor whose bays repeat every 30 m, the bay where the walk began, 30 m back
// (audit PIPE-01: a corridor's bay 16 m along, a ring building's side across it). Its own keyframe
// before the loss is never a candidate of the place recognition (the most recent places are not).
// Blind for 3 s it cannot be farther than it could walk meanwhile (ADR-0105): found again where it
// was lost, its keyframe before the loss places it there; found again 3 m on, that keyframe does
// not verify from the odometry's guess, and the bay 30 m back is out of reach: the session stays
// where the odometry put it, 3 m short.
// One test per case, so that each fits the hour a test has in the coverage build (-O0).
namespace {
void blind_for_a_few_seconds(double walked) {
  Walk w;
  w.world = corridor_of_like_bays();
  w.x = -25;
  w.stand(2);
  w.walk_to(-55);  // the place of the bay before where the walk began
  const Timestamp lost = 1'000'000'000LL + static_cast<Timestamp>(std::llround(w.t * 1e9));
  w.x = 3 * kFar;  // the LiDAR sees nothing: the odometry is lost
  w.stand(3);
  w.x = -55 - walked;  // found again
  const Timestamp back = 1'000'000'000LL + static_cast<Timestamp>(std::llround(w.t * 1e9));
  w.stand(3);
  w.walk_to(-60 - walked);
  w.slam->finalize();
  EXPECT_EQ(w.slam->floor_status().num_floors, 1u);
  const auto path = w.slam->floor_path(0);
  std::optional<gtsam::Pose3> before, after;
  for (const auto& [stamp, pose] : path) {
    if (stamp < lost) before = pose;
    if (stamp >= back && !after) after = pose;
  }
  ASSERT_TRUE(before && after);
  const double moved = (after->translation() - before->translation()).norm();
  if (walked == 0.0) {
    EXPECT_TRUE(w.messages->said("relocalized: session placed on its floor"));
    EXPECT_LT(moved, 1.0);  // the keyframe before the loss within the last step of the walk
  } else {
    EXPECT_LT(moved, walked + 1.0);  // not in the bay 30 m back (27 m)
  }
}
}  // namespace

TEST(FloorRevisit, ASessionBlindForAFewSecondsIsPlacedWhereItCouldHaveGone) {
  blind_for_a_few_seconds(0.0);
}

TEST(FloorRevisit, ASessionBlindForAFewSecondsFoundFartherOnIsNotPlacedInTheBayBack) {
  blind_for_a_few_seconds(3.0);
}

// Lost half-way up a ramp, the climb is taken to go on at the speed before (ADR-0171): a guess, for
// the body may as well have come to a landing. A camera blind for 9 s in a stairwell left its floor
// 0.8 to 1.2 m too high, its height said to be measured to 0.15 m (ADR-0271).
TEST(FloorRevisit, AClimbMadeBlindDoesNotSayTheHeightIsMeasured) {
  Walk w;
  w.stand(2);
  w.walk_to(-3);
  w.walk_to(2.5);
  const double seen = w.x;
  w.x = 3 * kFar;  // nothing in range: the odometry is lost on the ramp
  w.stand(4);
  w.x = seen + 4;  // still on it, 4 m on
  w.walk_to(kCorridorEnd - 1);
  w.stand(8);
  const MapData m = w.slam->finalize();
  ASSERT_EQ(m.floors.size(), 2u);
  EXPECT_TRUE(w.messages->said("m climbed blind: its height may be off by"));
  EXPECT_FALSE(m.floors[1].metadata.height_known);
}

// In a corridor whose bays repeat every 12 m the bay before is within reach of the same 3 s: found
// again in one the map does not have yet, the session was placed there, and its loops drew the
// corridor up to 29 m short (re-audit PIPE-03). The map has the place that verifies more than once:
// it does not say where the session is, and nothing that repeats places it later either (ADR-0272).
TEST(FloorRevisit, ASessionFoundInABayNotMappedYetIsNotPlacedInTheOneBefore) {
  Walk w;
  w.world = corridor_of_like_bays(12);
  w.x = -45;
  w.stand(2);
  w.walk_to(-70);
  w.x = 3 * kFar;  // the LiDAR sees nothing
  w.stand(3);
  w.x = -74;  // 4 m on
  w.stand(1);
  w.walk_to(-85);
  w.slam->finalize();
  EXPECT_EQ(w.slam->floor_status().num_floors, 1u);
  EXPECT_TRUE(w.messages->said("repeats"));
  EXPECT_FALSE(w.messages->said("relocalized: session placed on its floor"));
  const auto path = w.slam->floor_path(0);
  ASSERT_FALSE(path.empty());
  const double way = (path.back().second.translation() - path.front().second.translation()).norm();
  EXPECT_NEAR(way, 40.0 - 4.0, 1.0);  // the 4 m walked blind are missing, no more
}

// A ride in a cabin the odometry tracks still (its walls move with the sensor) makes no keyframe,
// and may end in a short loss at its doors: a camera's, lost 1.8 s after a ride it tracked as
// standing, was kept on the floor it left, the two floors drawn as one (S07). The time that counts
// is from the last keyframe before the loss (ADR-0105). The cabin is played by the end of room A:
// to the odometry a ride is walls standing still around the sensor, here for 10 s.
TEST(FloorRevisit, ARideTrackedStillInTheCabinIsNotTakenForAShortLoss) {
  Walk w;
  w.stand(2);
  w.walk_to(-7);
  w.turn_round();
  w.walk_to(-1);
  w.stand(10);     // the doors close, it rides, tracked still
  w.x = 3 * kFar;  // the doors open: lost for 3 s
  w.stand(3);
  w.x = kFar - 1;  // out, in a hall it never saw
  w.stand(3);
  w.walk_to(kFar - 9);
  w.slam->finalize();
  EXPECT_FALSE(w.messages->said("too short for a floor change"));
  EXPECT_TRUE(w.messages->said("opened a new floor (unobservable change)"));
  EXPECT_EQ(w.slam->floor_status().num_floors, 2u);
}

// The floor the session is given after that loss is a storey up by a guess (ADR-0167): the status
// and the saved map say its height above floor 0 was not measured, and floor 0's was (re-audit C9,
// ADR-0174).
TEST(FloorRevisit, AFloorOpenedByAChangeNothingMeasuredIsOfUnknownHeight) {
  Walk w;
  w.stand(2);
  w.walk_to(-7);
  w.turn_round();
  w.walk_to(-1);
  EXPECT_TRUE(w.slam->floor_status().height_known);
  w.stand(10);
  w.x = 3 * kFar;
  w.stand(3);
  w.x = kFar - 1;
  w.stand(3);
  w.walk_to(kFar - 9);
  ASSERT_TRUE(w.messages->said("opened a new floor (unobservable change)"));
  EXPECT_TRUE(w.messages->said("its height above floor 0 is a guess"));
  EXPECT_FALSE(w.slam->floor_status().height_known);
  // A floor reached from it is measured from that guess, and no better known.
  ASSERT_TRUE(w.slam->mark_floor_change(TransitionType::Elevator).ok());
  w.stand(3);
  EXPECT_EQ(w.slam->current_floor(), 2);
  EXPECT_TRUE(w.messages->said("floor 2 reached from floor 1, whose height is a guess"));
  EXPECT_FALSE(w.slam->floor_status().height_known);
  const MapData m = w.slam->finalize();
  ASSERT_EQ(m.floors.size(), 3u);
  EXPECT_TRUE(m.floors[0].metadata.height_known);
  EXPECT_FALSE(m.floors[1].metadata.height_known);
  EXPECT_FALSE(m.floors[2].metadata.height_known);
}

// A 16-ring LiDAR on a stair landing lost the height: it jumped 7-15 m/s, and out on the floor
// above the registration took it for the copy of it it had just left, back at the height it left.
// The transition closed as no floor change, and two floors built alike were drawn as one, 26 loops
// a storey off (audit PIPE-04). Here a ground robot's odometry climbs 0.6 m as a body climbs and
// jumps back down a second later, faster than a body goes down (under a hand-held sensor its floor
// would tell a lift): its floor is unknown, and so is a place of one floor (the only floor in the
// map verifies), so it opens one of its own, driven on or back. A jump up and one back down are no
// floor change: the odometry's height is where it was.
namespace {
void height_lost(bool back, bool climbed) {
  Walk w(/*same_room=*/true, /*imu=*/false, /*baro=*/false, Platform::Ground);
  w.world = corridor_unlike();
  w.x = -1;
  w.stand(2);
  w.walk_to(-10);
  if (climbed)
    w.lift_to(1.8);  // the odometry climbs 0.6 m at 1.5 m/s
  else
    w.carry = 1.8;  // or jumps up 0.6 m
  w.stand(1);
  w.carry = 1.2;  // and jumps back down
  w.stand(1);
  if (back) {
    w.turn_round();
    w.walk_to(-1);
  } else {
    w.walk_to(-35);
  }
  w.slam->finalize();
  EXPECT_EQ(w.messages->said("the odometry lost the height of a floor change"), climbed);
  EXPECT_EQ(w.slam->height_lost_transitions(), climbed ? 1u : 0u);
  EXPECT_EQ(w.messages->said("the floor change's height was lost: opened a new floor"), climbed);
  EXPECT_FALSE(w.messages->said("relocalized"));
  EXPECT_EQ(w.slam->floor_status().num_floors, climbed ? 2u : 1u);
}
}  // namespace

TEST(FloorRevisit, AFloorChangeWhoseHeightTheOdometryLostOpensAFloorOfItsOwn) {
  height_lost(/*back=*/false, /*climbed=*/true);
}

TEST(FloorRevisit, AFloorChangeWhoseHeightWasLostOpensAFloorOfItsOwnDrivenBack) {
  height_lost(/*back=*/true, /*climbed=*/true);
}

TEST(FloorRevisit, AHeightJumpedUpAndBackIsNoFloorChange) {
  height_lost(/*back=*/false, /*climbed=*/false);
}

TEST(FloorRevisit, AHeightJumpedUpAndBackIsNoFloorChangeDrivenBack) {
  height_lost(/*back=*/true, /*climbed=*/false);
}

// A hand-held rig: its camera and IMU stopped 20 s before an elevator ride, and the
// session lost in the cabin was kept on the floor it left, as a height sensor that saw no change
// keeps it. A sensor that fell silent sees none, and says so: the loss is an unobservable change,
// and a place relocalization does not find is a new floor, even if the sensor comes back after the
// loss. While the sensor sends, the session stays. The IMU and the barometer alike.
TEST(FloorRevisit, ASessionLostAfterAHeightSensorFellSilentIsNotKeptOnItsFloor) {
  for (const bool imu : {true, false}) {
    const std::string name = imu ? "IMU" : "barometer";
    for (const bool still_sends : {true, false}) {
      Walk w(/*same_room=*/true, imu, !imu);
      bool& sends = imu ? w.imu_sends : w.baro_sends;
      w.stand(2);
      w.walk_to(-7);
      w.turn_round();
      w.walk_to(-1);
      sends = still_sends;
      w.stand(3);
      w.x = 3 * kFar;  // a cabin the LiDAR sees nothing of: the odometry is lost
      w.stand(8);      // the doors close, it rides, they open
      w.x = kFar - 1;  // and out of it, in a room it never saw
      w.stand(3);
      w.walk_to(kFar - 9);
      sends = true;  // back, after the loss
      w.stand(2);
      w.slam->finalize();  // the session not relocalized is decided at the end of the run
      SCOPED_TRACE(name + (still_sends ? " sends" : " fell silent"));
      EXPECT_EQ(w.messages->said(name + ": no data for"), !still_sends);
      EXPECT_EQ(w.messages->said(name + ": data again"), !still_sends);
      if (still_sends) {
        EXPECT_TRUE(w.messages->said("session kept on its floor"));
        EXPECT_EQ(w.slam->floor_status().num_floors, 1u);
      } else {
        EXPECT_TRUE(w.messages->said("opened a new floor (unobservable change)"));
        EXPECT_EQ(w.slam->floor_status().num_floors, 2u);
      }
    }
  }
}

// The same sensor sending when the session was lost and again before it was found, silent for
// 5 s in between: the ride may have been then (re-audit C4: an IMU silent for the 7 s of a ride,
// from 1 s before it to 1 s after, was sending when the session tried to relocalize, which took it
// for no floor change). A sensor silent at any time of the loss sees no change.
TEST(FloorRevisit, AHeightSensorSilentInTheMiddleOfALossDoesNotKeepTheSessionOnItsFloor) {
  for (const bool imu : {true, false}) {
    const std::string name = imu ? "IMU" : "barometer";
    Walk w(/*same_room=*/true, imu, !imu);
    bool& sends = imu ? w.imu_sends : w.baro_sends;
    w.stand(2);
    w.walk_to(-7);
    w.turn_round();
    w.walk_to(-1);
    w.x = 3 * kFar;  // a cabin the LiDAR sees nothing of: the odometry is lost
    w.stand(1);
    sends = false;  // the doors close, it rides, the sensor silent
    w.stand(5);
    sends = true;  // back before the doors open
    w.stand(2);
    w.x = kFar - 1;  // and out of it, in a room it never saw
    w.stand(3);
    w.walk_to(kFar - 9);
    w.slam->finalize();
    SCOPED_TRACE(name);
    EXPECT_TRUE(w.messages->said(name + ": no data for"));
    EXPECT_TRUE(w.messages->said(name + ": data again"));
    EXPECT_FALSE(w.messages->said("session kept on its floor"));
    EXPECT_TRUE(w.messages->said("opened a new floor (unobservable change)"));
    EXPECT_EQ(w.slam->floor_status().num_floors, 2u);
  }
}

// Blind for longer than a floor change takes and no height sensor to say whether one happened, the
// session is found again where it was lost: its place verifies on the floor it left, the only one
// in the map. So it would on another floor built alike (re-audit C4: an elevator ride with the IMU
// silent, "relocalized" on the floor it left, 38 loops between two real floors). Its floor is
// unknown: a floor of its own, said. Blind for less, it is kept on its floor and placed there.
TEST(FloorRevisit, ALossThatCouldHideAFloorChangeIsNotPlacedOnTheFloorLeftByItsPlaceAlone) {
  for (const double blind : {3.0, 8.0}) {
    Walk w;
    w.stand(2);
    w.walk_to(-7);
    w.turn_round();
    w.walk_to(-1);
    w.x = 3 * kFar;  // the LiDAR sees nothing: the odometry is lost
    w.stand(blind);
    w.x = -1;  // found again where it was lost
    w.stand(3);
    w.turn_round();
    w.walk_to(-7);
    w.slam->finalize();
    SCOPED_TRACE(blind);
    if (blind < SystemTuning().min_floor_change_s) {
      EXPECT_TRUE(w.messages->said("relocalized: session placed on its floor"));
      EXPECT_EQ(w.slam->unknown_floor_relocalizations(), 0u);
      EXPECT_EQ(w.slam->floor_status().num_floors, 1u);
    } else {
      EXPECT_FALSE(w.messages->said("relocalized"));
      EXPECT_TRUE(w.messages->said("the place verifies only on floor 0, the one left"));
      EXPECT_EQ(w.slam->unknown_floor_relocalizations(), 1u);
      EXPECT_EQ(w.slam->floor_status().num_floors, 2u);
    }
  }
}

// Lost for 3 s in the middle of a climb with nothing measuring the turn (no gyroscope): the restart
// takes the body as not having turned, which in a ramp's U-turn placed the floor reached 43 m and
// 90 deg off, its heading declared known (re-audit C8, MULTI-18). The transition's heading and
// place are unknown, the log says so, and the new floor is not placed in `map` by the odometry
// across it: no anchor, no online placement (ADR-0168). Climbed without a loss, it is placed.
TEST(FloorRevisit, AFloorReachedBlindWithNothingMeasuringTheTurnIsNotPlacedByIt) {
  for (const bool lost : {false, true}) {
    Walk w;
    w.stand(2);
    w.walk_to(-7);
    w.turn_round();
    w.walk_to(5);  // half way up ramp A
    if (lost) {
      const double x = w.x;
      w.x = 3 * kFar;  // the LiDAR sees nothing: the odometry is lost
      w.stand(3);
      w.x = x;  // found again where it was lost
      w.stand(1);
    }
    w.walk_to(kRampA + 4);
    w.stand(6);
    // Up and down the corridor: without a prior a floor reached by a climb walked is walked on
    // before its transition ends (ADR-0136).
    w.walk_to(kCorridorEnd - 1);
    w.turn_round();
    w.walk_to(kRampA + 2);
    w.turn_round();
    w.walk_to(kCorridorEnd - 3);
    w.stand(8);
    SCOPED_TRACE(lost ? "lost on the ramp" : "tracked up the ramp");
    ASSERT_EQ(w.slam->floor_status().num_floors, 2u);
    ASSERT_EQ(w.slam->current_floor(), 1);
    ASSERT_FALSE(w.slam->transitions().empty());
    const TransitionRecord& t = w.slam->transitions().back();
    EXPECT_EQ(t.to, 1);
    EXPECT_EQ(w.messages->said("with nothing measuring the turn"), lost);
    EXPECT_EQ(t.heading_known(), !lost);
    EXPECT_EQ(w.slam->floor_anchor_from_odom().has_value(), !lost);
    EXPECT_EQ(w.slam->online_placement().map_from_floor.count(1), lost ? 0u : 1u);
    // Where the body was blind, which the fusion's structure match turns the floor about, and how
    // far it may have gone; in the map, the floor is said not placed (ADR-0170).
    EXPECT_EQ(t.blind_point.has_value(), lost);
    if (lost) {
      EXPECT_GT(t.blind_reach_m, 0.0);
      EXPECT_LT(t.blind_reach_m, 20.0);
    }
    const MapData map = w.slam->snapshot();
    ASSERT_EQ(map.floors.size(), 2u);
    EXPECT_TRUE(map.floors[0].metadata.placed);
    EXPECT_EQ(map.floors[1].metadata.placed, !lost);
  }
}

// Re-audit C13, V2-01: an IMU that measures floor changes, half of it lost in gaps of a fifth of a
// second (as with the process short of CPU: 10-23 % lost before the node, a ride unseen or measured
// +5.4 m for +3.7). The log says that a floor change may go unseen or be mismeasured, and when the
// IMU is complete again; a complete IMU says nothing.
TEST(FloorRevisit, AnImuWithGapsIsSaidToMissFloorChanges) {
  // The IMU complete; half of it lost (every other scan's 0.2 s); 20 % lost in gaps of 40 ms, too
  // short to hide a ride's push (a recorded IMU at 400 Hz misses 10 % so, Elevator-VIGS).
  enum class Loss { None, Half, ShortGaps };
  for (const Loss loss : {Loss::None, Loss::Half, Loss::ShortGaps}) {
    Walk w(/*same_room=*/true, /*imu=*/true);
    w.stand(2);
    w.imu_drop = loss == Loss::ShortGaps ? 4 : 0;
    for (int k = 0; k < 75; ++k) {  // 15 s
      w.imu_sends = loss != Loss::Half || k % 2 == 0;
      w.scan();
    }
    w.imu_sends = true;
    w.imu_drop = 0;
    w.stand(12);
    const bool said = loss == Loss::Half;
    SCOPED_TRACE(loss == Loss::None   ? "the IMU complete"
                 : loss == Loss::Half ? "half the IMU lost"
                                      : "short gaps");
    EXPECT_EQ(w.messages->said("of the last 10 s missing"), said);
    EXPECT_EQ(w.messages->said("this process short of CPU"), said);
    EXPECT_EQ(w.messages->said("IMU: complete again"), said);
  }
}

// The operator names the floor reached (audit MULTI-07): the mark back to floor 0 opened a third
// floor, never joined to the first visit. A floor that does not exist, or the current one, is
// refused and changes nothing.
TEST(FloorRevisit, AManualMarkTakesTheRobotToTheFloorItNames) {
  Walk w;
  w.stand(3);
  ASSERT_TRUE(w.slam->mark_floor_change(TransitionType::Elevator).ok());
  EXPECT_EQ(w.slam->current_floor(), 1);
  w.stand(3);
  EXPECT_FALSE(w.slam->mark_floor_change(TransitionType::Elevator, 5).ok());
  EXPECT_FALSE(w.slam->mark_floor_change(TransitionType::Elevator, 1).ok());
  EXPECT_EQ(w.slam->current_floor(), 1);
  ASSERT_TRUE(w.slam->mark_floor_change(TransitionType::Elevator, 0).ok());
  w.stand(3);
  EXPECT_EQ(w.slam->current_floor(), 0);
  EXPECT_EQ(w.slam->floor_status().num_floors, 2u);
  ASSERT_FALSE(w.slam->keyframes().empty());
  EXPECT_EQ(w.slam->keyframes().back().floor, 0);
}

// Known limitation B-4: a hand-held rig without a barometer is told at start that its odometry's
// drift and a gentle ramp look alike; with a barometer, or on another platform, nothing is said.
TEST(FloorRevisit, AHandHeldRigWithoutABarometerIsToldOfTheDriftLimitation) {
  auto said = [](Platform platform, bool baro) {
    Config cfg;
    cfg.robot.platform = platform;
    cfg.sensors.lidar.enabled = true;
    cfg.sensors.imu.enabled = true;
    cfg.sensors.barometer.enabled = baro;
    auto m = std::make_shared<Messages>();
    SlamSystem slam(cfg, Extrinsics(), SystemTuning(), m);
    return m->said("a known limitation");
  };
  EXPECT_TRUE(said(Platform::Handheld, false));
  EXPECT_FALSE(said(Platform::Handheld, true));
  EXPECT_FALSE(said(Platform::Ground, false));
}
