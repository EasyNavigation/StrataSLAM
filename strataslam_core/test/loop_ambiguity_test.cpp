// Repeated places in the verification of LiDAR loops and relocalizations
// (ADR-0104).
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <memory>
#include <random>
#include <string>
#include <vector>

#include "ray_world.hpp"
#include "strataslam/common/logging.hpp"
#include "strataslam/config/config.hpp"
#include "strataslam/frontend/lidar_frontend.hpp"
#include "strataslam/pipeline/slam_system.hpp"

using namespace strataslam;
using strataslam::test::RayWorld;

namespace {

/// A corridor 2.4 m wide and 90 m long with pilasters (`width` wide, 0.3 m
/// deep) on both walls at `xs`.
RayWorld corridor_with_pilasters(const std::vector<double> &xs, double width = 1.0) {
  RayWorld w;
  w.half_width = 1.2;
  w.floor_z = -1.2;
  w.ceiling_z = 1.8;
  w.end_back = -45.0;
  w.end_front = 45.0;
  for (const double x : xs) {
    w.boxes.push_back({{x, 0.9, -1.2}, {x + width, 1.2, 1.8}});
    w.boxes.push_back({{x, -1.2, -1.2}, {x + width, -0.9, 1.8}});
  }
  return w;
}

/// A room 8 m by 16 m with furniture.
RayWorld furnished_room() {
  RayWorld w;
  w.half_width = 4.0;
  w.floor_z = -1.2;
  w.ceiling_z = 1.8;
  w.end_back = -6.0;
  w.end_front = 10.0;
  w.boxes = {{{-3.5, 2.5, -1.2}, {-2.0, 4.0, -0.4}},  {{1.0, -4.0, -1.2}, {1.8, -2.8, 0.6}},
             {{4.2, 1.0, -1.2}, {5.0, 1.6, 1.8}},     {{7.0, -1.5, -1.2}, {8.5, -0.5, -0.3}},
             {{-5.0, -3.0, -1.2}, {-4.2, -1.0, 1.0}}, {{2.5, 3.2, -1.2}, {6.0, 4.0, 0.2}}};
  return w;
}

std::vector<Eigen::Vector3f> scan_at(RayWorld &w, double x, double yaw = 0.0, double y = 0.0) {
  return w.scan(gtsam::Pose3(gtsam::Rot3::Yaw(yaw), gtsam::Point3(x, y, 0)), 0).points;
}

/// What the verification accepted before ADR-0104: fitness, geometry and
/// residual.
bool passes_fit(const LidarFrontend::RegistrationOutput &out) {
  return lidar_loop_accepted(out.quality, out.mean_error, SystemTuning(), {});
}

LidarFrontendConfig config(const RayWorld &w) {
  LidarFrontendConfig cfg;
  cfg.max_range = w.range;
  return cfg;
}

}  // namespace

// Pilasters every 4 m (audit PIPE-03): a scan 4, 8 or 12 m along the corridor,
// or turned round, fits the candidate's as well where it is not, with fitness
// 0.98 and a residual of 2 cm, and the loop was accepted there, metres off. Now
// another solution is found as good: the place repeats.
TEST(LoopAmbiguity, PilastersEveryFourMetresHaveARival) {
  std::vector<double> xs;
  for (double x = -44; x < 45; x += 4) xs.push_back(x);
  RayWorld w = corridor_with_pilasters(xs);
  const LidarFrontendConfig cfg = config(w);
  const auto target = scan_at(w, 0.5);
  struct Case {
    double x, yaw;
  };
  for (const Case c : {Case{4.5, 0.0}, Case{8.5, 0.0}, Case{12.5, 0.0}, Case{0.5, M_PI}}) {
    const auto source = scan_at(w, c.x, c.yaw);
    const auto out = LidarFrontend::register_clouds(target, source, gtsam::Pose3(), cfg);
    // The alias: where the scan context's guess left it, metres or half a turn
    // from the truth.
    const gtsam::Pose3 truth(gtsam::Rot3::Yaw(c.yaw), gtsam::Point3(c.x - 0.5, 0, 0));
    const gtsam::Pose3 err = truth.between(out.T_target_source);
    EXPECT_TRUE(err.translation().norm() > 3.0 ||
                gtsam::Rot3::Logmap(err.rotation()).norm() > M_PI / 2)
        << c.x << " " << c.yaw;
    EXPECT_TRUE(passes_fit(out)) << c.x << " " << c.yaw;
    const auto rival =
        LidarFrontend::rival_solution(target, source, out, cfg, SystemTuning().loop_rival);
    EXPECT_TRUE(rival.has_value()) << c.x << " " << c.yaw;
  }
}

// The audit's LiDAR: 16 rings 2 deg apart, seeing 40 m, and its pilasters, 0.4
// m wide. Far along the corridor the points of one ring lie on a line of its
// view, and the voxels of the corridor's far section on a plane facing it:
// drawn as surfaces, they stood across the corridor and contradicted the alias
// 3.5-4 % more than the best here, 6-12 % in the audit's run, where a session
// lost was relocalized on a copy. Only what the candidate saw as a patch is
// drawn now: the alias contradicts as much as the best, and is a rival with
// half the margin.
TEST(LoopAmbiguity, WithSixteenRingsSeeingFarTheAliasContradictsAsMuchAsTheBest) {
  std::vector<double> xs;
  for (double x = -76; x < 77; x += 4) xs.push_back(x);
  RayWorld w = corridor_with_pilasters(xs, 0.4);
  w.end_back = -77.0;
  w.end_front = 77.0;
  w.rings = 16;
  w.azimuths = 720;
  w.range = 40.0;
  const LidarFrontendConfig cfg = config(w);
  const auto target = scan_at(w, 0.5);
  LidarFrontend::RivalSearch search = SystemTuning().loop_rival;
  search.contradiction_margin = 0.02;
  for (const double x : {4.5, 8.5, 20.5}) {
    const auto source = scan_at(w, x);
    const auto out = LidarFrontend::register_clouds(target, source, gtsam::Pose3(), cfg);
    EXPECT_GT(std::abs(out.T_target_source.x() - (x - 0.5)), 3.0) << x;  // at the alias
    EXPECT_TRUE(passes_fit(out)) << x;
    EXPECT_TRUE(LidarFrontend::rival_solution(target, source, out, cfg, search).has_value()) << x;
  }
}

// A furnished room revisited a metre or two away, turned: the scan registers to
// the truth, and what else fits the walls, floor and ceiling (slid along them,
// turned round) puts the furniture and the room's end where the candidate saw
// through; the loop stands.
TEST(LoopAmbiguity, AFurnishedRoomHasNoRival) {
  RayWorld w = furnished_room();
  const LidarFrontendConfig cfg = config(w);
  const auto target = scan_at(w, 0.5);
  for (const double x : {1.5, 2.5})
    for (const double yaw : {0.0, 0.3, 1.0}) {
      if (x > 2 && yaw > 0.5) continue;  // too far from the guess for the registration alone
      const auto source = scan_at(w, x, yaw, 0.5);
      const gtsam::Pose3 init(gtsam::Rot3::Yaw(yaw), gtsam::Point3(0, 0, 0));
      const auto out = LidarFrontend::register_clouds(target, source, init, cfg);
      EXPECT_NEAR(out.T_target_source.x(), x - 0.5, 0.1) << x << " " << yaw;
      EXPECT_TRUE(passes_fit(out)) << x << " " << yaw;
      EXPECT_FALSE(
          LidarFrontend::rival_solution(target, source, out, cfg, SystemTuning().loop_rival))
          << x << " " << yaw;
    }
  // No search asked for: no rival.
  LidarFrontend::RivalSearch none;
  none.steps = 0;
  const auto source = scan_at(w, 1.5);
  const auto out = LidarFrontend::register_clouds(target, source, gtsam::Pose3(), cfg);
  EXPECT_FALSE(LidarFrontend::rival_solution(target, source, out, cfg, none));
}

namespace {

struct Messages final : Logger {
  std::vector<std::string> lines;
  void log(LogLevel, const std::string &m) override { lines.push_back(m); }
  bool said(const std::string &text) const {
    return std::any_of(lines.begin(), lines.end(),
                       [&](const std::string &m) { return m.find(text) != std::string::npos; });
  }
};

/// Random samples on o + u a + v b (u, v in [0, 1]), `per_m2` of them per
/// square metre.
void face(std::vector<Eigen::Vector3d> &pts, std::mt19937 &rng, const Eigen::Vector3d &o,
          const Eigen::Vector3d &a, const Eigen::Vector3d &b, double per_m2) {
  std::uniform_real_distribution<double> u(0, 1);
  const int n = static_cast<int>(a.norm() * b.norm() * per_m2);
  for (int i = 0; i < n; ++i) pts.push_back(o + u(rng) * a + u(rng) * b);
}

}  // namespace

// The same, end to end (audit PIPE-03): a session lost in a corridor with
// pilasters every 4 m and found again on a stretch it never saw, 12 m past
// where it had been. Every copy of the place it saw fits its scans: it was
// relocalized on one, 12 m or more off, and said so. Now no copy is taken; the
// session opens a floor of its own, as a session nowhere seen before does.
TEST(LoopAmbiguity, ASessionLostInARepeatedCorridorIsNotPlacedOnAnotherCopy) {
  std::vector<Eigen::Vector3d> world;
  std::mt19937 rng(5);
  const double lo = -20, hi = 60,
               d = 6;  // m, the corridor's ends (out of range); points per m^2
  face(world, rng, {lo, -1.2, 0}, {hi - lo, 0, 0}, {0, 2.4, 0},
       d);  // floor and ceiling
  face(world, rng, {lo, -1.2, 3}, {hi - lo, 0, 0}, {0, 2.4, 0}, d);
  face(world, rng, {lo, -1.2, 0}, {hi - lo, 0, 0}, {0, 0, 3}, d);  // walls
  face(world, rng, {lo, 1.2, 0}, {hi - lo, 0, 0}, {0, 0, 3}, d);
  for (double x = lo; x < hi; x += 4)
    for (const double side : {-1.0, 1.0}) {  // a pilaster 1 m wide and 0.6 m deep on each wall
      const double face_y = side * 0.6;
      face(world, rng, {x, face_y, 0}, {1.0, 0, 0}, {0, 0, 3}, 2 * d);
      face(world, rng, {x, face_y, 0}, {0, side * 0.6, 0}, {0, 0, 3}, 2 * d);
      face(world, rng, {x + 1.0, face_y, 0}, {0, side * 0.6, 0}, {0, 0, 3}, 2 * d);
    }
  Config cfg;
  cfg.robot.platform = Platform::Handheld;
  cfg.sensors.lidar.enabled = true;
  cfg.fusion.odometry_from = OdometryFrom::Lidar;
  cfg.multifloor.floor_height_prior.reset();
  auto messages = std::make_shared<Messages>();
  SlamSystem slam(cfg, Extrinsics(), SystemTuning(), messages);
  double t = 0, x = 0;
  const auto scan = [&] {
    const Eigen::Vector3d at(x, 0, 1.2);
    LidarScan s;
    s.stamp = 1'000'000'000LL + static_cast<Timestamp>(std::llround(t * 1e9));
    for (const auto &p : world)
      if ((p - at).norm() < 12.0) s.points.push_back((p - at).cast<float>());
    slam.add_lidar(s);
    t += 0.2;
  };
  for (; x < 20.0; x += 0.2) scan();  // 0 to 20 m at 1 m/s
  const double seen_to = x;
  x = 1000;  // a blackout: nothing in range, the odometry is lost
  for (int k = 0; k < 15; ++k) scan();
  for (x = seen_to + 12; x < seen_to + 16; x += 0.2) scan();  // found again 12 m on
  slam.finalize();
  EXPECT_FALSE(messages->said("relocalized: session placed on its floor"));
  EXPECT_GT(slam.ambiguous_loops_refused(), 0u);
}

// A loop candidate's clouds are prepared once for its starts and the search for a rival (audit
// PERF-06: prepared again for each, they took most of the candidate's time): the same results as
// from the clouds themselves, and too few points are still refused.
TEST(LoopAmbiguity, APreparedPairRegistersAsItsClouds) {
  std::vector<double> xs;
  for (double x = -44; x < 45; x += 4) xs.push_back(x);
  RayWorld w = corridor_with_pilasters(xs);
  const LidarFrontendConfig cfg = config(w);
  const auto target = scan_at(w, 0.5);
  const auto source = scan_at(w, 4.5);
  const auto clouds = LidarFrontend::prepare_clouds(target, source, cfg);
  for (const gtsam::Pose3 &init :
       {gtsam::Pose3(), gtsam::Pose3(gtsam::Rot3::Yaw(0.3), gtsam::Point3(0.5, 0.2, 0))}) {
    const auto a = LidarFrontend::register_clouds(target, source, init, cfg);
    const auto b = LidarFrontend::register_clouds(*clouds, init, cfg);
    EXPECT_TRUE(a.T_target_source.equals(b.T_target_source, 0.0));
    EXPECT_EQ(a.quality.inliers, b.quality.inliers);
    EXPECT_EQ(a.mean_error, b.mean_error);
    const auto ra =
        LidarFrontend::rival_solution(target, source, a, cfg, SystemTuning().loop_rival);
    const auto rb = LidarFrontend::rival_solution(*clouds, b, cfg, SystemTuning().loop_rival);
    ASSERT_EQ(ra.has_value(), rb.has_value());
    if (ra) {
      EXPECT_TRUE(ra->T_target_source.equals(rb->T_target_source, 0.0));
    }
  }
  const std::vector<Eigen::Vector3f> few(source.begin(), source.begin() + 20);
  const auto small = LidarFrontend::prepare_clouds(target, few, cfg);
  EXPECT_EQ(LidarFrontend::register_clouds(*small, gtsam::Pose3(), cfg).quality.state,
            TrackingState::Lost);
  EXPECT_FALSE(LidarFrontend::rival_solution(*small, LidarFrontend::RegistrationOutput(), cfg,
                                             SystemTuning().loop_rival)
                   .has_value());
}

// Two rooms built alike on one floor, 22 m apart (re-audit C3): a session that came from room B and
// was lost in room A for 15 s, its floor kept (one level), could have gone back to B, and its
// scans fit both rooms. The first candidate that verified placed it, here room B's (the audit: 22 m
// off, 7-14 false loops after). Every candidate is verified now, and two places of the floor that
// both fit leave the session unplaced, said; a later loop places it.
TEST(LoopAmbiguity, ASessionLostInOneOfTwoRoomsBuiltAlikeIsPlacedInNeither) {
  RayWorld w;
  w.half_width = 3.0;
  w.end_back = -60.0;
  w.range = 8.0;
  w.azimuths = 720;
  const auto wall_with_door = [&](double x) {  // across the corridor, a door 1.6 m wide
    w.boxes.push_back({{x, -3.0, -1.0}, {x + 0.2, -0.8, 1.5}});
    w.boxes.push_back({{x, 0.8, -1.0}, {x + 0.2, 3.0, 1.5}});
  };
  const auto room = [&](double x0) {  // x0 - 1 to x0 + 8, the same furniture in both
    wall_with_door(x0 - 1.2);
    wall_with_door(x0 + 8.0);
    w.boxes.push_back({{x0 + 0.5, -3.0, -1.0}, {x0 + 1.7, -1.8, 0.0}});
    w.boxes.push_back({{x0 + 3.0, 1.6, -1.0}, {x0 + 4.0, 3.0, 1.5}});
    w.boxes.push_back({{x0 + 5.2, -3.0, -1.0}, {x0 + 5.5, -2.0, 1.5}});
    w.boxes.push_back({{x0 + 6.5, 2.0, -1.0}, {x0 + 7.2, 3.0, -0.3}});
  };
  room(0.0);
  room(22.0);
  // Between them, each its own and out of range of where the session is found again (x 2.5-4)
  // and of the same place in the other room (x 24.5-26).
  w.boxes.push_back({{12.6, -3.0, -1.0}, {13.2, -2.2, 1.5}});
  w.boxes.push_back({{14.6, 1.8, -1.0}, {15.2, 3.0, 1.5}});
  Config cfg;
  cfg.robot.platform = Platform::Handheld;
  cfg.sensors.lidar.enabled = true;
  cfg.sensors.lidar.max_range = w.range;
  cfg.fusion.odometry_from = OdometryFrom::Lidar;
  cfg.multifloor.mode = LevelMode::Single;
  cfg.multifloor.enabled = false;
  auto messages = std::make_shared<Messages>();
  SlamSystem slam(cfg, Extrinsics(), SystemTuning(), messages);
  double t = 0;
  const auto stamp = [&] {
    return 1'000'000'000LL + static_cast<Timestamp>(std::llround(t * 1e9));
  };
  const auto at = [&](double x) {
    slam.add_lidar(w.scan(gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(x, 0, 0)), stamp()));
    t += 0.2;
  };
  for (double x = 29.0; x > 2.0; x -= 0.2) at(x);  // from room B to room A, at 1 m/s
  for (int k = 0; k < 75; ++k) {                   // 15 s blind
    LidarScan none;
    none.stamp = stamp();
    slam.add_lidar(none);
    t += 0.2;
  }
  for (double x = 2.5; x < 4.0; x += 0.1) at(x);  // found again in room A, slowly
  const size_t lost_kf = slam.keyframes().size();
  for (double x = 4.0; x < 20.0; x += 0.2) at(x);  // and on through its door, towards room B
  slam.finalize();
  EXPECT_FALSE(messages->said("relocalized: session placed on its floor"));
  EXPECT_TRUE(messages->said("relocalization ambiguous: the place verifies at two places"));
  EXPECT_GT(slam.ambiguous_relocalizations(), 0u);
  // Its loops place it no sooner: in the room, the first that verified put it in room B, and every
  // loop after was refused against that (ADR-0204). Between the rooms, where nothing is alike, they
  // do, where it is.
  EXPECT_TRUE(messages->said("it places a session not relocalized"));
  const auto path = slam.floor_path(0);
  ASSERT_GT(path.size(), lost_kf);
  const auto x_of = [&](const gtsam::Pose3 &T) {
    return 29.0 + (T.translation() - path.front().second.translation()).x();
  };
  EXPECT_NEAR(x_of(path.back().second), 19.8, 0.5);
}

// A hall with things along it driven to its end and back by a robot whose LiDAR does not see
// what is behind it (270 deg, the body in the way). From the other side a place can look
// another to the scan context (here, all do); the graph knows it is near (ADR-0237): the way back is
// closed on the way out.
TEST(LoopDrivenBack, ARouteDrivenBackTheOtherWayIsClosedOnTheWayOut) {
  RayWorld w;
  w.half_width = 6.0;
  w.floor_z = -0.6;
  w.ceiling_z = 3.4;
  w.end_back = -6.0;
  w.end_front = 30.0;
  w.azimuths = 450;
  w.range = 40.0;
  w.boxes = {{{1.0, 3.0, -0.6}, {3.5, 4.5, 1.0}},     {{5.5, -5.0, -0.6}, {6.3, -3.8, 3.4}},
             {{9.0, 2.5, -0.6}, {9.8, 6.0, 1.4}},     {{13.0, -6.0, -0.6}, {16.5, -4.0, 1.2}},
             {{17.0, 3.2, -0.6}, {17.8, 4.0, 3.4}},   {{20.0, -4.2, -0.6}, {21.0, -2.4, 0.7}},
             {{23.5, 2.2, -0.6}, {25.5, 3.4, 2.0}}};
  Config cfg;
  cfg.sensors.lidar.enabled = true;
  cfg.fusion.odometry_from = OdometryFrom::Lidar;
  SystemTuning tuning;
  tuning.scan_context.distance_threshold = 0.0;  // the scan context knows no place
  SlamSystem slam(cfg, Extrinsics(), tuning);
  Timestamp t = 1'000'000'000;
  const auto scan = [&](double x, double yaw) {
    LidarScan s = w.scan(gtsam::Pose3(gtsam::Rot3::Yaw(yaw), gtsam::Point3(x, 0, 0)), t);
    const auto behind = [](const Eigen::Vector3f &p) {
      return std::abs(std::atan2(p.y(), p.x())) > 2.36F;
    };
    s.points.erase(std::remove_if(s.points.begin(), s.points.end(), behind), s.points.end());
    slam.add_lidar(s);
    t += 200'000'000;
  };
  for (double x = 0; x < 25.0; x += 0.15) scan(x, 0);
  for (double a = 0; a < M_PI; a += 0.07) scan(25.0, a);
  for (double x = 25.0; x > 0.0; x -= 0.15) scan(x, M_PI);
  slam.finalize();
  ASSERT_FALSE(slam.loops().empty());
  for (const auto &l : slam.loops())
    EXPECT_GT(std::abs(l.T_from_to.rotation().yaw()), 2.6) << l.from << " -> " << l.to;
}
