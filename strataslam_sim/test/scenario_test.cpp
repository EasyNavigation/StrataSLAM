#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include "strataslam/config/config_loader.hpp"
#include "strataslam/evaluation/metrics.hpp"
#include "strataslam/fusion/fusion.hpp"
#include "strataslam/mapping/voxel_grid.hpp"
#include "strataslam_sim/scenarios.hpp"
#include "strataslam_sim/simulator.hpp"
#include "strataslam_sim/trajectory.hpp"

using namespace strataslam_sim;

namespace {

/// Runs a scenario, prints and (if STRATASLAM_REPORT_DIR is set) saves its Markdown report.
void check(const std::string& id) {
  const ScenarioSpec spec = make_scenario(id);
  const ScenarioResult r = run_scenario(spec);
  std::string md = r.report.to_markdown();
  // What the scenario sets in its profile (strataslam_sim_export_bag writes it beside the bag); the
  // topics are only names here, without ROS.
  std::vector<std::string> changes;
  for (const auto& c : strataslam::profile_changes(spec.slam))
    if (c.find("topic: ") == std::string::npos) changes.push_back(c);
  md += "\nProfile options away from the defaults:";
  for (size_t i = 0; i < changes.size(); ++i) md += (i ? ", `" : " `") + changes[i] + "`";
  md += ".\n";
  for (const auto& f : r.failures) md += "\n**FAILED:** " + f + "\n";
  std::cout << md << std::endl;
  if (const char* dir = std::getenv("STRATASLAM_REPORT_DIR"))
    std::ofstream(std::string(dir) + "/" + id + ".md") << md;
  for (const auto& f : r.failures) ADD_FAILURE() << id << ": " << f;
}

}  // namespace

TEST(Scenario, S01_OneFloorCameraLoop) { check("S01"); }
TEST(Scenario, S02_OneFloorLidarLoop) { check("S02"); }
TEST(Scenario, S03_IdenticalFloorsStairs) { check("S03"); }
TEST(Scenario, S05_ElevatorBarometer) { check("S05"); }
TEST(Scenario, S06_ElevatorImu) { check("S06"); }
TEST(Scenario, S07_ElevatorWithoutSensorsAnchorsFusion) { check("S07"); }
TEST(Scenario, S08_Ramp) { check("S08"); }
TEST(Scenario, S09_AtriumFlight) { check("S09"); }
TEST(Scenario, S10_CombinedCameraLidar) { check("S10"); }
TEST(Scenario, S11_FullPipelineThreeFloors) { check("S11"); }
TEST(Scenario, S12_CameraBlackout) { check("S12"); }
TEST(Scenario, S13_GentleRamp) { check("S13"); }
TEST(Scenario, S14_CameraBlackoutWithWheelOdometry) { check("S14"); }
TEST(Scenario, S15_ElevatorUpStairsDown) { check("S15"); }
TEST(Scenario, S16_IdenticalFloorsRamp) { check("S16"); }
TEST(Scenario, S17_IdenticalFloorsGentleRamp) { check("S17"); }

// S09's seed 1003 loses the camera halfway up the atrium while the drone turns, 8.6 deg in the
// blind time: the gyroscope's turn was taken for a change of the odometry's frame, and the
// transition then put the floor reached 9.9 deg off, where the node published it (ADR-0140).
TEST(Scenario, AFlightThatLosesTheCameraWhileTurningKeepsTheTurnInItsTransition) {
  std::map<std::string, double> v;
  for (const auto& [key, value] : run_scenario(make_scenario("S09", 1003)).report.values)
    v[key] = value;
  ASSERT_TRUE(v.count("published_placement_rot_deg"));
  EXPECT_LT(v["published_placement_rot_deg"], 3.0);
  EXPECT_LT(v["published_placement_err_m"], 0.3);
}

// S09's seed 1005 loses the camera at the take-off: the session pending on the ground floor took
// the climb's keyframes, and the floor reached took the first of them, on the ground, as its first.
// Its level was then measured halfway up, and the fusion put the floor a storey off (ADR-0141).
TEST(Scenario, AFlightThatLosesTheCameraAtTheTakeOffClimbsInItsTransition) {
  std::map<std::string, double> v;
  const ScenarioResult r = run_scenario(make_scenario("S09", 1005));
  for (const auto& [key, value] : r.report.values) v[key] = value;
  EXPECT_TRUE(r.passed()) << (r.failures.empty() ? "" : r.failures.front());
  EXPECT_DOUBLE_EQ(v["floor_accuracy_all"], 1.0);
  EXPECT_LT(v["published_placement_height_err_m"], 0.2);
}

// The same after it flew across the hall and hovered: how long it hovered, its camera does not tell
// it from a cabin, and the take-off comes before the IMU has said that it was none.
TEST(Scenario, AFlightThatHoversAndLosesTheCameraClimbsInItsTransition) {
  ScenarioSpec spec = make_scenario("S09");
  TrajectoryConfig tc;
  tc.wobble_deg = 0.3;
  TrajectoryBuilder tb(*spec.building, tc, 0, {12, 11}, 0.0);
  tb.fly_to_level(0, 1.5).hold(2.0).walk({{16, 11}}).hold(6.0);
  const double up = tb.build().duration();
  tb.fly_to_level(2, 1.5, 0.25).hold(6.0);
  spec.trajectory = std::make_shared<Trajectory>(tb.build());
  for (const double end : {-0.2, 0.4, 1.0}) {  // s, from the take-off
    spec.sim.camera_blackouts = {{up + end - 2.3, up + end}};
    std::map<std::string, double> v;
    const ScenarioResult r = run_scenario(spec);
    for (const auto& [key, value] : r.report.values) v[key] = value;
    EXPECT_TRUE(r.passed()) << end << ": " << (r.failures.empty() ? "" : r.failures.front());
    EXPECT_DOUBLE_EQ(v["floor_accuracy_all"], 1.0) << end;
    EXPECT_LT(v["published_placement_height_err_m"], 0.2) << end;
  }
}

// A LiDAR whose clock is 50 ms late against its IMU (audit FUS-15: the ATE doubled, without a
// word): its `time_offset` puts its scans back on the IMU's clock, and the run is as good as one
// without the offset.
TEST(Scenario, ALidarClockOffsetIsTakenOutByItsTimeOffset) {
  const auto ate = [](const ScenarioSpec& spec) {
    for (const auto& [key, value] : run_scenario(spec).report.values)
      if (key == "ate_rmse_m") return value;
    ADD_FAILURE() << "no ate_rmse_m";
    return 0.0;
  };
  ScenarioSpec spec = make_scenario("S02");
  spec.slam.sensors.imu.enabled = true;  // the gyroscope turns the LiDAR's prediction
  spec.slam.sensors.imu.topic = "/imu";
  const double on_time = ate(spec);
  spec.sim.lidar_clock_offset_s = 0.05;
  const double late = ate(spec);
  spec.slam.sensors.lidar.time_offset = -0.05;
  const double corrected = ate(spec);
  EXPECT_GT(late, 1.3 * on_time) << on_time;
  EXPECT_NEAR(corrected, on_time, 0.1 * on_time) << late;
}

namespace {
// How late (s) the keyframes' turns are against the true ones: the shift of the truth's clock, in
// steps of 5 ms, that brings the turns between consecutive keyframes nearest to the truth's.
double turn_lag(const ScenarioSpec& spec) {
  const ScenarioResult r = run_scenario(spec);
  const Simulator sim(spec.building, spec.trajectory, spec.sim);
  const auto& kfs = r.keyframes;
  const double t00 = 1e-9 * static_cast<double>(sim.stamp_at(0.0));
  double best = 0.0, best_m = -1.0;
  for (int i = -20; i <= 20; ++i) {
    const double d = i * 0.005;
    double m = 0.0;
    for (size_t k = 1; k < kfs.size(); ++k) {
      const double ta = 1e-9 * static_cast<double>(kfs[k - 1].stamp) - t00 + d,
                   tb = 1e-9 * static_cast<double>(kfs[k].stamp) - t00 + d;
      if (ta < 0.2 || tb > sim.trajectory().duration() - 0.2 || tb - ta > 0.5) continue;
      const double est = gtsam::Rot3::Logmap(kfs[k - 1].T_odom_base.rotation().between(
                                                 kfs[k].T_odom_base.rotation()))
                             .norm(),
                   tru = gtsam::Rot3::Logmap(sim.trajectory().pose_at(ta).rotation().between(
                                                 sim.trajectory().pose_at(tb).rotation()))
                             .norm();
      m += (est - tru) * (est - tru);
    }
    if (best_m < 0.0 || m < best_m) best_m = m, best = d;
  }
  return best;
}
}  // namespace

// A sweep is taken while the robot turns, and its turn changes in it: deskewed at the velocity of
// the scans before, the LiDAR's pose came out 20 ms after its stamp on S02's turns (on a drone's,
// NTU VIRAL, 25 ms). With `sensors.imu.gyro_deskew` (`auto`: on an aerial platform), the gyroscope
// turns each point back to the sweep's start (ADR-0188): the pose is the stamp's.
TEST(Scenario, TheGyroscopeDeskewsASweepToItsStamp) {
  ScenarioSpec spec = make_scenario("S02");
  spec.sim.imu = true;
  spec.slam.sensors.imu.enabled = true;
  spec.slam.sensors.imu.topic = "/imu";
  EXPECT_GE(std::abs(turn_lag(spec)), 0.015);  // a hand-held rig's auto: the scans' velocity
  spec.slam.sensors.imu.gyro_deskew = strataslam::DeskewMode::True;
  EXPECT_LE(std::abs(turn_lag(spec)), 0.005);
}

namespace {
// m, how far the keyframes of a flat floor strayed from one height.
double height_spread(const ScenarioResult& r) {
  double lo = 1e9, hi = -1e9;
  for (const auto& k : r.keyframes) {
    lo = std::min(lo, k.T_odom_base.z());
    hi = std::max(hi, k.T_odom_base.z());
  }
  return hi - lo;
}
}  // namespace

// The IMU mounted 1.5 deg pitched from its TF, so its gravity is 1.5 deg off. With its gravity
// holding the keyframes' attitude and bounding the LiDAR's within 1 deg (a ground robot's, a
// hand-held rig's), the floor comes out tilted; on an aerial platform, whose accelerometer's offset
// is seldom measured against the floors (ADR-0189), the LiDAR keeps its own attitude within 4 deg
// and the graph takes none from the IMU: the floor stays flat.
TEST(Scenario, OnAnAerialPlatformTheImusGravityDoesNotTiltTheMap) {
  ScenarioSpec spec = make_scenario("S02");
  spec.sim.imu = true;
  spec.sim.imu_mount_error_deg = Eigen::Vector3d(0.0, 1.5, 0.0);
  spec.slam.sensors.imu.enabled = true;
  spec.slam.sensors.imu.topic = "/imu";
  spec.slam.robot.platform = strataslam::Platform::Aerial;
  const double aerial = height_spread(run_scenario(spec));
  spec.slam.sensors.imu.gravity_priors = strataslam::GravityPriors::True;
  spec.slam.sensors.lidar.max_tilt_deg = 1.0;
  const double held = height_spread(run_scenario(spec));
  EXPECT_LT(aerial, 0.15);  // 0.05 m
  EXPECT_GT(held, 0.3);     // 0.56 m
}

// The IMU pitched 2 deg from the LiDAR: the floors say it when the stairs to floor 1 are climbed
// already. What was mapped before is levelled with it and floor 1 is placed again (ADR-0274):
// floor 0 climbed 2.4 m over its loop, and floor 1 was fused 1.3 m off its height.
TEST(Scenario, WhatWasMappedBeforeTheImusOffsetWasMeasuredIsLevelledWithIt) {
  ScenarioSpec spec = make_scenario("S11");
  spec.sim.imu_mount_error_deg = Eigen::Vector3d(0.0, 2.0, 0.0);
  const ScenarioResult r = run_scenario(spec);
  for (const auto& f : r.failures) ADD_FAILURE() << f;
}

// A drone that changes its height over the floor it flies on, by a storey's worth: the ground it
// sees under it stays, so it is on its floor all along (audit MULTI-10). It opened a level at the
// new height, and another on the way down.
TEST(Scenario, ADroneThatClimbsOverItsFloorStaysOnIt) {
  for (const double dz : {1.2, 1.7, 2.0}) {
    ScenarioSpec spec = make_scenario("S11");
    spec.slam.robot.platform = strataslam::Platform::Aerial;
    spec.sim.lidar_beams = 64;
    spec.sim.lidar_fov_deg = 90.0;
    BuildingConfig bc;
    bc.num_floors = 1;
    bc.floor_height = 5.0;
    bc.with_stairs = bc.with_elevator = false;
    spec.building = std::make_shared<Building>(bc);
    TrajectoryConfig tc;
    tc.wobble_deg = 0.3;
    TrajectoryBuilder tb(*spec.building, tc, 0, {3, 3}, 0.0);
    tb.fly_to_level(0, 1.2).hold(3.0).walk({{12, 3}}).climb(dz).walk({{26, 3}, {26, 10}});
    tb.climb(-dz).walk({{26, 18}, {15, 18}});
    spec.trajectory = std::make_shared<Trajectory>(tb.build());
    const ScenarioResult r = run_scenario(spec);
    EXPECT_EQ(r.map.floors.size(), 1u) << dz;
    EXPECT_TRUE(r.map.transitions.empty()) << dz;
  }
}

// From over a storey up in a hall, a level of its own, a drone comes down over the ground it left,
// all the way or to 2.5 m: it is on its floor again. What the climb had taken out of the altitude
// was not put back, and it stayed on the level above or opened a third (recorded flights, NTU
// VIRAL).
TEST(Scenario, ADroneThatComesDownFromHighIsBackOnItsFloor) {
  // With a stop 3.3 m over it (`stop`), a third level of its own, or without; at 0.5 or 1.5 m/s.
  struct Flight {
    double low, speed;
    bool stop;
  };
  for (const auto& [low, speed, stop] :
       {Flight{1.2, 0.5, false}, {2.5, 1.5, false}, {1.2, 1.5, false}, {1.2, 0.5, true}}) {
    SCOPED_TRACE(
        strataslam::strprintf("down to %.1f m at %.1f m/s%s", low, speed, stop ? ", a stop" : ""));
    ScenarioSpec spec = make_scenario("S11");
    spec.slam.robot.platform = strataslam::Platform::Aerial;
    spec.sim.lidar_beams = 64;
    spec.sim.lidar_fov_deg = 90.0;
    BuildingConfig bc;
    bc.num_floors = 1;
    bc.floor_height = 9.0;
    bc.with_stairs = bc.with_elevator = false;
    spec.building = std::make_shared<Building>(bc);
    TrajectoryConfig tc;
    tc.wobble_deg = 0.3;
    TrajectoryBuilder tb(*spec.building, tc, 0, {3, 3}, 0.0);
    tb.fly_to_level(0, 1.2).hold(3.0).walk({{12, 3}}).climb(4.8, speed).walk({{26, 3}, {26, 10}});
    if (stop) tb.climb(-2.7, speed).walk({{26, 16}});
    tb.climb(low - (stop ? 3.3 : 6.0), speed).walk({{26, 18}, {15, 18}});
    spec.trajectory = std::make_shared<Trajectory>(tb.build());
    const ScenarioResult r = run_scenario(spec);
    ASSERT_EQ(r.map.transitions.size(), stop ? 3u : 2u);
    EXPECT_NEAR(r.map.transitions[0].delta_z.value_or(0.0), 4.8, 0.4);
    EXPECT_EQ(r.map.transitions.back().to, 0);
    EXPECT_EQ(r.map.floors.size(), stop ? 3u : 2u);
  }
}

// Up an atrium the ground it sees is another floor's from a storey up: the level it stops at is a
// level, at its height.
TEST(Scenario, ADroneThatFliesUpAnAtriumChangesFloor) {
  ScenarioSpec spec = make_scenario("S09");
  spec.sim.lidar = spec.slam.sensors.lidar.enabled = true;
  spec.sim.camera = spec.slam.sensors.camera.enabled = false;
  spec.sim.lidar_beams = 64;
  spec.sim.lidar_fov_deg = 90.0;
  const ScenarioResult r = run_scenario(spec);
  for (const auto& f : r.failures) ADD_FAILURE() << f;
}

// The IMU really pitched 5 deg from its TF on a hand-held camera (re-audit C10, FUS-01: three
// floors for two, 13.2 m of height error): it is turned at the first corner (ADR-0233), and what
// was walked before the corner is levelled with it (ADR-0274), and the odometry's own frame
// (ADR-0279). At 3 deg, between what the accelerometer's offset and the mounting's turn take, the
// error was only said.
TEST(Scenario, AnImuTiltedOffItsTfIsTurnedAtTheFirstCorner) {
  for (const auto& [seed, pitch] : {std::pair{42, 5.0}, {43, 5.0}, {43, -3.0}}) {
    SCOPED_TRACE("seed " + std::to_string(seed) + ", pitch " + std::to_string(pitch));
    ScenarioSpec spec = make_scenario("S06", seed);
    spec.sim.imu_mount_error_deg = Eigen::Vector3d(0.0, pitch, 0.0);
    const ScenarioResult r = run_scenario(spec);
    ASSERT_FALSE(r.map.transitions.empty());
    EXPECT_NEAR(r.map.transitions.back().delta_z.value_or(0.0), 3.0, 0.15);
    EXPECT_TRUE(r.passed()) << (r.failures.empty() ? "" : r.failures.front());
  }
}

// A recording that starts as a ground robot speeds up at 1.5 m/s^2 (ADR-0243): the IMU's vertical
// after a second of that is 9 deg off, and the odometry, levelled on the floor it sees, keeps its
// own attitude until the two agree (7 deg of pitch in the first keyframes without it).
TEST(Scenario, AStartThatSpeedsUpDoesNotPitchALevelledRobot) {
  ScenarioSpec spec = make_scenario("S01");
  spec.slam.robot.platform = strataslam::Platform::Ground;
  spec.sim.imu = spec.slam.sensors.imu.enabled = true;
  TrajectoryConfig tc;
  tc.walk_accel = tc.walk_speed = 1.5;
  tc.wobble_deg = 0.0;
  tc.sensor_height = 0.6;
  TrajectoryBuilder tb(*spec.building, tc, 0, {3, 3}, 0.0);
  tb.walk({{29, 3}, {29, 19}, {20, 19}});
  spec.trajectory = std::make_shared<Trajectory>(tb.build());
  const ScenarioResult r = run_scenario(spec);
  ASSERT_EQ(r.map.floors.size(), 1u);
  double most = 0.0;
  for (const auto& kf : r.map.floors[0].keyframes)
    most = std::max(most, std::acos(std::clamp((kf.q * Eigen::Vector3d::UnitZ()).z(), -1.0, 1.0)));
  EXPECT_LT(most * 180.0 / M_PI, 1.5);
  EXPECT_TRUE(r.map.transitions.empty());
}

TEST(Scenario, S02_MapSurvivesDiskRoundTrip) {
  const ScenarioSpec spec = make_scenario("S02");
  const ScenarioResult r = run_scenario(spec);
  const std::string dir = ::testing::TempDir() + "/strataslam_s02_map";
  ASSERT_TRUE(strataslam::write_map(dir, r.map).ok());
  const auto back = strataslam::read_map(dir);
  ASSERT_TRUE(back.ok()) << back.error().message;
  EXPECT_TRUE(back.value() == r.map);
  ASSERT_EQ(r.map.floors.size(), 1u);
  EXPECT_GT(r.map.floors[0].floor_cloud->points.size(), 5000u);
  EXPECT_FALSE(r.map.floors[0].lidar.empty());
}

TEST(Scenario, KeyframeCloudsArePlacedByTheirKeyframePoseAlone) {
  // S01's camera is mounted turned (optical z forward): a cloud saved in its frame would land
  // turned away from the floor's.
  const ScenarioResult r = run_scenario(make_scenario("S01"));
  ASSERT_EQ(r.map.floors.size(), 1u);
  const auto& f = r.map.floors[0];
  EXPECT_EQ(f.metadata.cloud_frame, "base");
  ASSERT_TRUE(f.floor_cloud);
  const double cell = 0.2;
  const auto key = [&](const Eigen::Vector3f& p) {
    return std::make_tuple(static_cast<long>(std::floor(p.x() / cell)),
                           static_cast<long>(std::floor(p.y() / cell)),
                           static_cast<long>(std::floor(p.z() / cell)));
  };
  std::set<std::tuple<long, long, long>> occupied;
  for (const auto& p : f.floor_cloud->points)
    for (int dx = -1; dx <= 1; ++dx)
      for (int dy = -1; dy <= 1; ++dy)
        for (int dz = -1; dz <= 1; ++dz)
          occupied.insert(key(p + Eigen::Vector3f(dx, dy, dz) * static_cast<float>(cell)));
  size_t placed = 0, on_floor_cloud = 0;
  for (const auto& kf : f.keyframes) {
    const auto it = f.clouds.find(kf.id);
    if (it == f.clouds.end()) continue;
    const gtsam::Pose3 X(gtsam::Rot3(kf.q.toRotationMatrix()), kf.t);
    for (const auto& p : strataslam::transform_points(it->second.points, X.matrix())) {
      ++placed;
      on_floor_cloud += occupied.count(key(p));
    }
  }
  ASSERT_GT(placed, 10000u);
  EXPECT_GT(static_cast<double>(on_floor_cloud) / placed, 0.95);
}

namespace {
ScenarioResult run_with_threads(int threads) {
  ScenarioSpec spec = make_scenario("S02");
  spec.slam.runtime.threads = threads;
  return run_scenario(spec);
}
double max_translation_diff(const ScenarioResult& a, const ScenarioResult& b) {
  EXPECT_EQ(a.keyframes.size(), b.keyframes.size());
  double worst = 0;
  for (size_t i = 0; i < std::min(a.keyframes.size(), b.keyframes.size()); ++i)
    worst = std::max(
        worst, (a.keyframes[i].T_odom_base.translation() - b.keyframes[i].T_odom_base.translation())
                   .norm());
  return worst;
}
}  // namespace

// Spec 12.9: same seed + single thread is bit-identical; multi-thread agrees to < 1e-6 m. The LiDAR
// registration groups its sums in fixed chunks whatever the number of threads (ADR-0048), so every
// thread count gives the same bits.
TEST(Scenario, TheSavedBuildingIsContinuousAcrossTheStairs) {
  // Every floor in its own frame, placed where the odometry left it (ADR-0064): the keyframe at the
  // top of a stairway tracked without a break lands where the climb measured from the one at the
  // bottom, as in the live view; with each floor at its own origin it is a floor height away.
  using strataslam::Pose4;
  const ScenarioResult r = run_scenario(make_scenario("S03"));
  ASSERT_GE(r.map.floors.size(), 2u);
  std::map<strataslam::FloorId, const strataslam::FloorData*> floor;
  for (const auto& f : r.map.floors) {
    ASSERT_TRUE(f.metadata.placement) << f.metadata.id;
    floor[f.metadata.id] = &f;
  }
  EXPECT_TRUE(r.map.floors.front().metadata.placement->isZero());  // the lowest floor is the map
  const auto pose4 = [](const Eigen::Vector4d& v) { return Pose4(v(0), v.tail<3>()); };
  const auto keyframe = [&](strataslam::FloorId f,
                            strataslam::KeyframeId id) -> std::optional<Pose4> {
    for (const auto& k : floor.at(f)->keyframes)
      if (k.id == id) return strataslam::keyframe_pose4(k);
    return std::nullopt;
  };
  size_t checked = 0;
  for (const auto& t : r.map.transitions) {
    if (!t.continuous_tracking || !t.relative || !floor.count(t.from) || !floor.count(t.to) ||
        t.from == t.to)
      continue;
    const auto ka = keyframe(t.from, t.kf_before), kb = keyframe(t.to, t.kf_after);
    ASSERT_TRUE(ka && kb);
    const auto& rel = *t.relative;
    const Pose4 climb(rel[0], Eigen::Vector3d(rel[1], rel[2], rel[3]));
    const Pose4 expected = pose4(*floor.at(t.from)->metadata.placement) * *ka * climb;
    const Pose4 placed = pose4(*floor.at(t.to)->metadata.placement) * *kb;
    EXPECT_LT((placed.translation() - expected.translation()).norm(), 0.5)
        << t.from << "->" << t.to;
    const Pose4 at_origin = *kb;  // floor `to` left at the origin of the map
    EXPECT_GT((at_origin.translation() - expected.translation()).norm(), 2.0)
        << t.from << "->" << t.to;
    // Where the stairs leave and reach each floor on its plan, and the keyframes on them, each on
    // one of the two floors (ADR-0193).
    ASSERT_TRUE(t.at_from && t.at_to) << t.from << "->" << t.to;
    EXPECT_LT(
        (Eigen::Vector3d((*t.at_from)[0], (*t.at_from)[1], (*t.at_from)[2]) - ka->translation())
            .norm(),
        1e-6);
    EXPECT_LT(
        (Eigen::Vector3d((*t.at_to)[0], (*t.at_to)[1], (*t.at_to)[2]) - kb->translation()).norm(),
        1e-6);
    EXPECT_FALSE(t.transit.empty()) << t.from << "->" << t.to;
    for (strataslam::KeyframeId id : t.transit)
      EXPECT_TRUE(keyframe(t.from, id) || keyframe(t.to, id)) << "keyframe " << id;
    ++checked;
  }
  EXPECT_GE(checked, 1u);
}

TEST(Scenario, TheRobotPublishedInTheMapIsMeasuredAtEveryFloorChange) {
  // ADR-0137: after each frame, the robot as the node publishes it in map (map -> floor_<k> -> odom
  // -> base); its jumps without moving are reported, those where the floor changed apart.
  const ScenarioResult r = run_scenario(make_scenario("S03"));
  size_t changes = 0;
  for (const auto& t : r.transitions) changes += t.from != t.to;
  ASSERT_GE(changes, 1u);
  EXPECT_GT(r.output.outputs, 100u);
  EXPECT_GE(r.output.floor_changes, 1u);
  EXPECT_LE(r.output.floor_changes, changes);
  EXPECT_GE(r.output.max_m, r.output.p99_m);
  for (const char* key : {"output_jump_max_m", "output_jump_p99_m", "output_jump_max_yaw_deg",
                          "output_floor_change_jump_m", "output_floor_change_jump_vertical_m"}) {
    bool found = false;
    for (const auto& [k, v] : r.report.values) found = found || k == key;
    EXPECT_TRUE(found) << key;
  }
}

TEST(Scenario, ARideTheOdometryDidNotSeeIsCountedOnce) {
  // An elevator whose height a sensor measured (barometer, IMU), the tracking lost in the cabin:
  // the transition's keyframe after the ride stands, in the saved building, as high over the one
  // before as the ride measured. With that ride the only link between two floors, the floors'
  // fusion places the upper one where the map's own placement has it. Closed on a keyframe taken
  // in the cabin before the climb (ADR-0098), the transition counted the climb twice: S05's upper
  // floor was fused 2.95 m over its level. (S15 adds three flights of stairs, each measured 0.2 m
  // short of its 3 m: there the fusion and the map's placement differ by those, not by the ride.)
  using strataslam::Pose4;
  for (const char* id : {"S05", "S06", "S15"}) {
    const ScenarioResult r = run_scenario(make_scenario(id));
    std::map<strataslam::FloorId, const strataslam::FloorData*> floor;
    for (const auto& f : r.map.floors) {
      ASSERT_TRUE(f.metadata.placement) << id << " " << f.metadata.id;
      floor[f.metadata.id] = &f;
    }
    const auto pose4 = [](const Eigen::Vector4d& v) { return Pose4(v(0), v.tail<3>()); };
    const auto height = [&](strataslam::FloorId f,
                            strataslam::KeyframeId k) -> std::optional<double> {
      for (const auto& kf : floor.at(f)->keyframes)
        if (kf.id == k)
          return (pose4(*floor.at(f)->metadata.placement) * strataslam::keyframe_pose4(kf))
              .translation()
              .z();
      return std::nullopt;
    };
    size_t rides = 0;
    for (const auto& t : r.map.transitions) {
      if (t.type != strataslam::TransitionType::Elevator || !t.delta_z || t.from == t.to ||
          !floor.count(t.from) || !floor.count(t.to))
        continue;
      const auto before = height(t.from, t.kf_before), after = height(t.to, t.kf_after);
      ASSERT_TRUE(before && after) << id;
      EXPECT_NEAR(*after - *before, *t.delta_z, 0.3) << id << " " << t.from << "->" << t.to;
      ++rides;
    }
    EXPECT_GE(rides, 1u) << id;
    if (r.map.floors.size() != 2) continue;
    const auto fused = strataslam::fuse(r.map, strataslam::FusionOptions());
    ASSERT_TRUE(fused) << id;
    for (const auto& [f, T] : fused.value().floor_to_map) {
      // The median keyframe's height, as the fusion and as the map place the floor.
      std::vector<double> by_fusion, by_map;
      for (const auto& kf : floor.at(f)->keyframes) {
        const Pose4 k = strataslam::keyframe_pose4(kf);
        by_fusion.push_back((T * k).translation().z());
        by_map.push_back((pose4(*floor.at(f)->metadata.placement) * k).translation().z());
      }
      std::nth_element(by_fusion.begin(), by_fusion.begin() + by_fusion.size() / 2,
                       by_fusion.end());
      std::nth_element(by_map.begin(), by_map.begin() + by_map.size() / 2, by_map.end());
      EXPECT_NEAR(by_fusion[by_fusion.size() / 2], by_map[by_map.size() / 2], 0.5)
          << id << " floor " << f;
    }
  }
}

TEST(Scenario, DeterministicSingleThread) {
  const ScenarioResult a = run_with_threads(1), b = run_with_threads(1);
  EXPECT_EQ(max_translation_diff(a, b), 0.0);
  EXPECT_EQ(a.loops.size(), b.loops.size());
}

TEST(Scenario, MultiThreadIsIdenticalToSingleThread) {
  const ScenarioResult a = run_with_threads(1);
  for (int threads : {4, 7}) {
    const ScenarioResult b = run_with_threads(threads);
    EXPECT_EQ(max_translation_diff(a, b), 0.0) << threads << " threads";
    EXPECT_EQ(a.loops.size(), b.loops.size()) << threads << " threads";
    EXPECT_EQ(a.map.floors.size(), b.map.floors.size()) << threads << " threads";
  }
}

// `multifloor.enabled: false` keeps a single level: the ramp of S08 is then terrain.
TEST(Scenario, MultifloorDisabledKeepsOneFloor) {
  ScenarioSpec spec = make_scenario("S08");
  spec.slam.multifloor.enabled = false;
  const ScenarioResult r = run_scenario(spec);
  EXPECT_EQ(r.map.floors.size(), 1u);
  EXPECT_TRUE(r.transitions.empty());
}

TEST(Scenario, MultifloorDisabledKeepsOneFloorThroughAnUnrelocalizedLoss) {
  // S12's camera blackout without a vocabulary: the new session cannot be relocalized. With one
  // level it is a session of that level, not an unobservable floor change.
  ScenarioSpec spec = make_scenario("S12");
  spec.slam.multifloor.enabled = false;
  spec.tuning.vocabulary.reset();
  const ScenarioResult r = run_scenario(spec);
  EXPECT_EQ(r.map.floors.size(), 1u);
  EXPECT_TRUE(r.transitions.empty());
  ASSERT_FALSE(r.map.floors.empty());
  EXPECT_GE(r.map.floors[0].metadata.sessions.size(), 2u);  // the loss still opened a session
}

TEST(Scenario, PlanarKeepsTheBaseOnOnePlane) {
  // S02 (one floor, LiDAR) on a ground robot in planar mode: one floor, every keyframe at the
  // plane's height and level, and the scenario's own criteria (ATE, loops) still met.
  ScenarioSpec spec = make_scenario("S02");
  spec.slam.robot.platform = strataslam::Platform::Ground;
  spec.slam.multifloor.mode = strataslam::LevelMode::Planar;
  spec.slam.multifloor.enabled = false;
  const ScenarioResult r = run_scenario(spec);
  for (const auto& f : r.failures) ADD_FAILURE() << f;
  ASSERT_EQ(r.map.floors.size(), 1u);
  double worst_z = 0, worst_tilt_deg = 0;
  for (const auto& k : r.map.floors[0].keyframes) {
    worst_z = std::max(worst_z, std::abs(k.t.z()));
    const Eigen::Vector3d up = k.q.toRotationMatrix().transpose() * Eigen::Vector3d::UnitZ();
    worst_tilt_deg =
        std::max(worst_tilt_deg, std::acos(std::clamp(up.z(), -1.0, 1.0)) * 180.0 / M_PI);
  }
  EXPECT_LT(worst_z, 0.03);
  EXPECT_LT(worst_tilt_deg, 1.0);
}

// Layer 1 of the floor gate on the LiDAR path: S03's two identical floors walked with a 32-beam
// LiDAR instead of the camera, so that Scan Context, not BoW, finds the loops. A single Scan
// Context database for both floors would hand the loop search candidates of the other floor; none
// may come up, and the map keeps its two floors (audit AUD-034).
TEST(Scenario, LidarLoopCandidatesNeverComeFromAnotherFloor) {
  ScenarioSpec spec = make_scenario("S03");
  spec.sim.camera = false;
  spec.sim.lidar = true;
  spec.sim.lidar_beams = 32;  // a 16-beam sensor loses height in the stairwell (ADR-0015)
  spec.slam.sensors.camera.enabled = false;
  spec.slam.sensors.lidar.enabled = true;
  const ScenarioResult r = run_scenario(spec);
  EXPECT_EQ(r.cross_floor_candidates, 0u);
  EXPECT_EQ(r.map.floors.size(), 2u);
  EXPECT_GT(r.loops.size(), 0u);
  for (const auto& l : r.loops) EXPECT_EQ(l.from_floor, l.to_floor);
}

// Floors built alike, climbed by the stairs with a LiDAR alone (no IMU, no barometer: a floor
// change during a loss goes unseen), the LiDAR blind while walking floor 1 or floor 2 (audit
// PIPE-01, its L3B1 and L3B). The lost session was placed on the first floor its place verified on,
// floor 0 first: the rest of the walk drawn in floor 0's map, 18 loops across floors (ADR-0105).
// Blind for 4 s on floor 1, less than a floor change takes, the session is on the floor it left:
// placed there or kept there. Blind for 10 s on floor 2 it may have changed floors; its place
// verifies on floors 0 and 1, which does not tell them apart: it is left unplaced, and becomes a
// floor of its own, merged with none.
TEST(Scenario, ALidarLossOnFloorsBuiltAlikeIsNotPlacedOnAnotherFloor) {
  struct Case {
    int blind_floor;
    double blind_s;
  };
  for (const Case c : {Case{1, 4.0}, Case{2, 10.0}}) {
    const int blind_floor = c.blind_floor;
    ScenarioSpec spec = make_scenario("S02");
    BuildingConfig bc;
    bc.seed = 42;
    bc.num_floors = 3;
    bc.identical_floors = true;
    bc.with_elevator = false;
    spec.building = std::make_shared<Building>(bc);
    TrajectoryConfig tc;
    tc.seed = 42;
    TrajectoryBuilder tb(*spec.building, tc, 0, {3, 3}, 0.0);
    tb.walk({{29, 3}, {29, 19}, {3, 19}, {3, 3}, {11.0, 3}, {11.0, 0.8}}).stairs(0, true);
    const double t1 = tb.build().duration();
    tb.walk({{13.2, 3}, {29, 3}, {29, 19}, {3, 19}, {3, 3}, {11.0, 3}, {11.0, 0.8}})
        .stairs(1, true);
    const double t2 = tb.build().duration();
    tb.walk({{13.2, 3}, {29, 3}, {29, 19}, {3, 19}, {3, 3}, {13.2, 3}});
    spec.trajectory = std::make_shared<Trajectory>(tb.build());
    // 40 s into the floor: its north side, walked on the floors below but not yet on this one.
    const double t = blind_floor == 1 ? t1 : t2;
    spec.sim.lidar_blackouts = {{t + 40.0, t + 40.0 + c.blind_s}};
    spec.sim.camera = false;
    spec.sim.imu = false;
    spec.sim.lidar = true;
    spec.sim.lidar_beams = 32;  // a 16-beam sensor loses height in the stairwell (ADR-0015)
    spec.slam.sensors.camera.enabled = false;
    spec.slam.sensors.imu.enabled = false;
    spec.slam.sensors.barometer.enabled = false;
    spec.slam.sensors.lidar.enabled = true;
    spec.slam.multifloor.enabled = true;
    spec.slam.multifloor.floor_height_prior = 3.0;
    const ScenarioResult r = run_scenario(spec);
    const Simulator sim(spec.building, spec.trajectory, spec.sim);
    // Each floor of the map holds keyframes of one floor of the building (and of its stairs).
    for (const auto& f : r.map.floors) {
      std::set<int> levels;
      for (const auto& k : f.keyframes)
        if (const int l = sim.true_floor(k.stamp_ns); l >= 0) levels.insert(l);
      EXPECT_LE(levels.size(), 1u) << "blind " << c.blind_s << " s on floor " << blind_floor
                                   << ": map floor " << f.metadata.id << " holds several";
    }
    std::map<strataslam::KeyframeId, int> level;
    for (const auto& k : r.keyframes) level[k.id] = sim.true_floor(k.stamp);
    for (const auto& l : r.loops) {
      if (level.at(l.from) >= 0 && level.at(l.to) >= 0) {
        EXPECT_EQ(level.at(l.from), level.at(l.to)) << "blind on floor " << blind_floor;
      }
    }
    if (c.blind_s < spec.tuning.min_floor_change_s) {
      EXPECT_EQ(r.map.floors.size(), 3u) << "blind on floor " << blind_floor;
    } else {
      EXPECT_EQ(r.map.floors.size(), 4u) << "a floor of its own";
    }
  }
}

// A camera alone, no IMU, blind 2.2 s in the ramp's U-turn (re-audit C8, MULTI-18): nothing
// measured the turn while it was blind, and the frontend restarted as if the body had not turned.
// The floor reached was placed 43 m and 90 deg off, published so, its transition's heading declared
// known to 8.6 deg; sixteen runs of the nightly were this (docs/known_failures.json). The turn is
// unknown: the transition says so, and the floor is not placed in `map` until something measured
// links it (ADR-0168). The fusion turns it about where the body was blind: S17's structure places
// it within a metre; S13's fits as well slid along itself and leaves it unplaced (ADR-0170).
TEST(Scenario, AFloorReachedAcrossAnUnmeasuredTurnIsNotPlacedByIt) {
  for (const std::string id : {"S17", "S13"}) {
    ScenarioSpec spec = make_scenario(id, 9105);
    // Blind by the simulator: the wall alone no longer loses the camera there (ADR-0247).
    double t0 = -1, t1 = -1;
    for (const auto& s : spec.trajectory->samples())
      if (s.true_floor < 0 && std::abs(s.omega_body.z()) > 0.2) {
        if (t0 < 0) t0 = s.t;
        t1 = s.t;
      }
    ASSERT_GT(t0, 0.0) << id;
    const double turn = (t0 + t1) / 2;
    spec.sim.camera_blackouts = {{turn - 1.1, turn + 1.1}};
    const ScenarioResult r = run_scenario(spec);
    // S13's climb measured across the gap is 0.3 m off for its 0.25 m bound, as before: the
    // height of a climb while blind, not where the floor is.
    for (const auto& f : r.failures)
      EXPECT_TRUE(f.find("placement") == std::string::npos &&
                  f.find("did not place") == std::string::npos && (id == "S13" || f.empty()))
          << id << ": " << f;
    ASSERT_EQ(r.transitions.size(), 1u) << id;
    const auto& t = r.transitions.front();
    ASSERT_FALSE(t.continuous_tracking) << id << ": not blind in the turn";
    EXPECT_GE(t.covariance(0, 0), M_PI * M_PI / 4) << id << ": its heading declared known";
    EXPECT_EQ(r.published_placement.count(t.to), 0u) << id << ": floor " << t.to << " published";
    EXPECT_TRUE(t.blind_point.has_value()) << id;
    for (const auto& f : r.map.floors)
      EXPECT_EQ(f.metadata.placed, f.metadata.id != t.to) << id << ": floor " << f.metadata.id;
    std::map<std::string, double> v;
    for (const auto& [key, value] : r.report.values) v[key] = value;
    EXPECT_EQ(v["unplaced_fused_placed"], id == "S17" ? 1.0 : 0.0) << id;
    EXPECT_LE(v["unplaced_fused_err_m"], 1.0) << id;
    EXPECT_LE(v["unplaced_fused_rot_deg"], 5.0) << id;
  }
}

// Re-audit C4, FUS-20: no camera frames from 2.2 s before S06's ride to 3 s after it (the cabin
// dark, a driver stalled). Before: 37 false loops; then the floors right, but the floor reached
// 1.06 m off, its transition declared tracked throughout and known to 5 cm. The walk into and out
// of the cabin is not seen: the transition is no continuous one, its place is known to as far as
// the body may have walked, and the fusion places the floor by its structure (ADR-0171).
TEST(Scenario, AnElevatorRideWithTheCameraBlindAtItsDoorsSaysWhatItDidNotSee) {
  auto spec = make_scenario("S06", 42);
  double t0 = -1, t1 = -1;
  for (const auto& s : spec.trajectory->samples())
    if (s.true_floor < 0) {
      if (t0 < 0) t0 = s.t;
      t1 = s.t;
    }
  ASSERT_GT(t0, 0.0);
  spec.sim.camera_blackouts = {{t0 - 2.2, t1 + 3.0}};
  const ScenarioResult r = run_scenario(spec);
  EXPECT_TRUE(r.passed()) << (r.failures.empty() ? "" : r.failures.front());
  EXPECT_EQ(r.map.floors.size(), 2u);
  ASSERT_EQ(r.transitions.size(), 1u);
  const auto& t = r.transitions.front();
  EXPECT_FALSE(t.continuous_tracking);
  EXPECT_TRUE(t.heading_known());
  std::map<std::string, double> v;
  for (const auto& [key, value] : r.report.values) v[key] = value;
  EXPECT_EQ(v["false_loops"], 0.0);
  EXPECT_EQ(v["gap_floors"], 1.0);
  // Off by the walk it did not see, within what it declares; the fusion within a metre.
  EXPECT_LE(v["placement_err_m"], 3.0 * std::sqrt(t.covariance(1, 1)));
  EXPECT_LE(v["gap_fused_err_m"], 0.5);
  EXPECT_LE(v["gap_fused_rot_deg"], 2.0);
}

// Re-audit C11, CIERRE-12 = FUS-02: a gyroscope bias of 0.02 rad/s, the TF right, a walk that
// starts moving. The IMU's gravity bounded the odometry from 31 s with half of the bias learned,
// 6 deg off: a false ramp of 1.94 m and a third floor (ADR-0156 only said it). It waits until the
// integration has learned the bias the turns show (ADR-0173).
TEST(Scenario, AGyroscopeBiasLeftInDrawsNoFalseFloor) {
  auto spec = make_scenario("S06", 42);
  spec.sim.gyro_bias_extra = Eigen::Vector3d(0.02, 0.0, 0.0);
  const ScenarioResult r = run_scenario(spec);
  EXPECT_TRUE(r.passed()) << (r.failures.empty() ? "" : r.failures.front());
  EXPECT_EQ(r.map.floors.size(), 2u);
}

// The same floors and LiDAR, blind 8 s on floor 2 and then down the stairs to floor 1 (re-audit
// C9, CIERRE-09). The lost session is a floor of its own, assumed a storey up; taken as exact,
// that height put the stairs down 0.2 m from floor 2, and floor 1 was drawn on floor 2 with 17
// loops across floors. Known to a storey, the arrival could as well be floor 2 or 0: a floor of
// its own (ADR-0167).
TEST(Scenario, StairsDownAfterALossOnFloorsBuiltAlikeAreNotPutOnAnotherFloor) {
  ScenarioSpec spec = make_scenario("S02");
  BuildingConfig bc;
  bc.seed = 42;
  bc.num_floors = 3;
  bc.identical_floors = true;
  bc.with_elevator = false;
  spec.building = std::make_shared<Building>(bc);
  TrajectoryConfig tc;
  tc.seed = 42;
  TrajectoryBuilder tb(*spec.building, tc, 0, {3, 3}, 0.0);
  tb.walk({{29, 3}, {29, 19}, {3, 19}, {3, 3}, {11.0, 3}, {11.0, 0.8}}).stairs(0, true);
  tb.walk({{13.2, 3}, {29, 3}, {29, 19}, {3, 19}, {3, 3}, {11.0, 3}, {11.0, 0.8}}).stairs(1, true);
  const double t2 = tb.build().duration();
  tb.walk({{13.2, 3}, {29, 3}, {29, 19}, {3, 19}, {3, 3}, {13.2, 3}, {13.2, 0.8}}).stairs(1, false);
  tb.walk({{11.0, 3}, {29, 3}, {29, 19}, {3, 19}, {3, 3}, {13.2, 3}});
  spec.trajectory = std::make_shared<Trajectory>(tb.build());
  spec.sim.lidar_blackouts = {{t2 + 40.0, t2 + 48.0}};
  spec.sim.camera = false;
  spec.sim.imu = false;
  spec.sim.lidar = true;
  spec.sim.lidar_beams = 32;
  spec.slam.sensors.camera.enabled = false;
  spec.slam.sensors.imu.enabled = false;
  spec.slam.sensors.barometer.enabled = false;
  spec.slam.sensors.lidar.enabled = true;
  spec.slam.multifloor.enabled = true;
  spec.slam.multifloor.floor_height_prior = 3.0;
  const ScenarioResult r = run_scenario(spec);
  const Simulator sim(spec.building, spec.trajectory, spec.sim);
  for (const auto& f : r.map.floors) {
    std::set<int> levels;
    for (const auto& k : f.keyframes)
      if (const int l = sim.true_floor(k.stamp_ns); l >= 0) levels.insert(l);
    EXPECT_LE(levels.size(), 1u) << "map floor " << f.metadata.id << " holds several";
  }
  std::map<strataslam::KeyframeId, int> level;
  for (const auto& k : r.keyframes) level[k.id] = sim.true_floor(k.stamp);
  int across = 0;
  for (const auto& l : r.loops)
    across += level.at(l.from) >= 0 && level.at(l.to) >= 0 && level.at(l.from) != level.at(l.to);
  EXPECT_EQ(across, 0) << "loops across floors";
  // The floor opened after the loss, a storey up by a guess, and the one its stairs down reach are
  // of unknown height; those mapped before it were measured (ADR-0174).
  size_t unknown = 0;
  for (const auto& f : r.map.floors) {
    ASSERT_FALSE(f.keyframes.empty());
    const bool after = sim.time_of(f.keyframes.front().stamp_ns) > t2 + 40.0;
    EXPECT_EQ(f.metadata.height_known, !after) << "map floor " << f.metadata.id;
    unknown += !f.metadata.height_known;
  }
  EXPECT_GE(unknown, 2u);
}

// The same floors built alike, climbed with a 16-beam LiDAR alone and no loss (audit PIPE-04, its
// L3). On each stair landing the registration loses the height, its z jumping metres a second, and
// out on the floor above it may take that floor for the copy of it it had just left: back at the
// height it left, the transition was no floor change, two floors were drawn as one, and loops
// joined them a storey off. A transition back at its height by jumps no body makes leaves the floor
// unknown: without a height sensor, a floor of its own (ADR-0106). One level per floor of the map,
// no loop across levels.
TEST(Scenario, StairsWhoseHeightA16BeamLidarLosesDoNotDrawTwoFloorsAsOne) {
  ScenarioSpec spec = make_scenario("S02");
  BuildingConfig bc;
  bc.seed = 1;
  bc.num_floors = 3;
  bc.identical_floors = true;
  bc.with_elevator = false;
  spec.building = std::make_shared<Building>(bc);
  TrajectoryConfig tc;
  tc.seed = 1;
  TrajectoryBuilder tb(*spec.building, tc, 0, {3, 3}, 0.0);
  tb.walk({{29, 3}, {29, 19}, {3, 19}, {3, 3}, {11.0, 3}, {11.0, 0.8}}).stairs(0, true);
  tb.walk({{13.2, 3}, {29, 3}, {29, 19}, {3, 19}, {3, 3}, {11.0, 3}, {11.0, 0.8}}).stairs(1, true);
  tb.walk({{13.2, 3}, {29, 3}, {29, 19}, {3, 19}, {3, 3}, {13.2, 3}});
  spec.trajectory = std::make_shared<Trajectory>(tb.build());
  spec.sim.seed = 1;  // the audit's walk (its L3, seed 1)
  spec.sim.camera = false;
  spec.sim.imu = false;
  spec.sim.lidar = true;
  spec.sim.lidar_beams = 16;
  spec.slam.sensors.camera.enabled = false;
  spec.slam.sensors.imu.enabled = false;
  spec.slam.sensors.barometer.enabled = false;
  spec.slam.sensors.lidar.enabled = true;
  spec.slam.multifloor.enabled = true;
  spec.slam.multifloor.floor_height_prior = 3.0;
  const ScenarioResult r = run_scenario(spec);
  const Simulator sim(spec.building, spec.trajectory, spec.sim);
  std::set<int> walked;
  for (const auto& f : r.map.floors) {
    std::set<int> levels;
    for (const auto& k : f.keyframes)
      if (const int l = sim.true_floor(k.stamp_ns); l >= 0) levels.insert(l);
    EXPECT_LE(levels.size(), 1u) << "map floor " << f.metadata.id << " holds several";
    walked.insert(levels.begin(), levels.end());
  }
  EXPECT_EQ(walked.size(), 3u);
  std::map<strataslam::KeyframeId, int> level;
  for (const auto& k : r.keyframes) level[k.id] = sim.true_floor(k.stamp);
  for (const auto& l : r.loops) {
    if (level.at(l.from) >= 0 && level.at(l.to) >= 0) {
      EXPECT_EQ(level.at(l.from), level.at(l.to));
    }
  }
}

// A loss relocalized on another floor climbs on from that floor. Three floors told apart by their
// textures, a camera and a LiDAR but no IMU and no barometer, both blind up the stairs from floor 0
// to floor 1, both floors mapped before: the session is relocalized on floor 1 with the odometry's
// height still floor 0's, and the climb on to floor 2 is a floor of its own, not floor 1 reached
// again: a level is placed from the level the transition left, not at the altitude (AUD-007).
TEST(Scenario, ALossRelocalizedOnAnotherFloorClimbsOnFromThatFloor) {
  ScenarioSpec spec = make_scenario("S11", 53);  // a seed relocalized there
  BuildingConfig bc;
  bc.seed = 42;
  bc.num_floors = 3;
  bc.identical_floors = false;
  bc.with_elevator = false;
  spec.building = std::make_shared<Building>(bc);
  TrajectoryConfig tc;
  tc.seed = 42;
  TrajectoryBuilder tb(*spec.building, tc, 0, {3, 3}, 0.0);
  tb.walk({{29, 3}, {29, 19}, {3, 19}, {3, 3}, {11.0, 3}, {11.0, 0.8}}).stairs(0, true);
  tb.walk({{13.2, 3}, {29, 3}, {29, 19}, {3, 19}, {3, 3}, {13.2, 3}, {13.2, 0.8}}).stairs(0, false);
  tb.walk({{11.0, 3}, {3, 3}, {11.0, 3}, {11.0, 0.8}});
  const double up = tb.build().duration();
  tb.stairs(0, true);
  const double above = tb.build().duration();
  tb.walk({{13.2, 3}, {29, 3}, {29, 19}, {3, 19}, {3, 3}, {11.0, 3}, {11.0, 0.8}}).stairs(1, true);
  tb.walk({{13.2, 3}, {29, 3}, {29, 19}, {3, 19}});
  spec.trajectory = std::make_shared<Trajectory>(tb.build());
  spec.sim.lidar_blackouts = {{up - 1.0, above + 2.0}};
  spec.sim.camera_blackouts = spec.sim.lidar_blackouts;
  spec.sim.imu = false;
  spec.slam.sensors.imu.enabled = false;
  spec.slam.sensors.barometer.enabled = false;
  spec.slam.multifloor.floor_height_prior = 3.0;
  spec.run_fusion = false;
  const ScenarioResult r = run_scenario(spec);
  const Simulator sim(spec.building, spec.trajectory, spec.sim);
  std::cout << "blind " << above + 3.0 - up << " s; floors " << r.map.floors.size()
            << "; transitions";
  for (const auto& t : r.transitions) std::cout << " " << t.from << ">" << t.to;
  std::cout << std::endl;
  EXPECT_EQ(r.map.floors.size(), 3u);
  for (const auto& f : r.map.floors) {
    std::set<int> levels;
    for (const auto& k : f.keyframes)
      if (const int l = sim.true_floor(k.stamp_ns); l >= 0) levels.insert(l);
    EXPECT_LE(levels.size(), 1u) << "map floor " << f.metadata.id << " holds several";
  }
}

// An elevator ride with a camera and a barometer, there and back (audit MULTI-18, its X02b). The
// camera is lost in the cabin before each ride; the keyframes taken in it before the ride up stay
// on the floor reached, under its level, where the cabin was. Back in the cabin upstairs, the
// session lost there was relocalized onto them: a loop between the cabin downstairs and the cabin
// upstairs, a storey off, and a floor height measured by the barometer turned false in the fusion.
// A cabin looks the same on every floor: its keyframes are no place. No loop between keyframes a
// storey apart.
TEST(Scenario, AnElevatorCabinIsNoPlaceToRelocalizeOn) {
  ScenarioSpec spec = make_scenario("S05");
  BuildingConfig bc;
  bc.seed = 5001;
  bc.num_floors = 2;
  bc.identical_floors = true;
  bc.with_stairs = false;
  spec.building = std::make_shared<Building>(bc);
  TrajectoryConfig tc;
  tc.seed = 5001;
  TrajectoryBuilder tb(*spec.building, tc, 0, {3, 3}, 0.0);
  const std::vector<Eigen::Vector2d> ring{{21.6, 0.5}, {21.6, 3}, {29, 3},  {29, 19},
                                          {3, 19},     {3, 3},    {21.6, 3}};
  tb.walk({{29, 3}, {29, 19}, {3, 19}, {3, 3}, {21.6, 3}});
  tb.walk_facing({{21.6, 0.5}, {21.6, -1.1}}, M_PI / 2).elevator(0, 1);
  tb.walk(ring);
  tb.walk_facing({{21.6, 0.5}, {21.6, -1.1}}, M_PI / 2).elevator(1, 0);
  tb.walk(ring);
  spec.trajectory = std::make_shared<Trajectory>(tb.build());
  spec.sim.seed = 5001;  // the audit's walk
  const ScenarioResult r = run_scenario(spec);
  const Simulator sim(spec.building, spec.trajectory, spec.sim);
  std::map<strataslam::KeyframeId, double> z;
  for (const auto& k : r.keyframes) z[k.id] = sim.gt_pose(k.stamp).z();
  for (const auto& l : r.loops)
    EXPECT_LT(std::abs(z.at(l.from) - z.at(l.to)), 0.5) << "loop " << l.from << "-" << l.to;
}

// A floor the live map placed wrong fails the criteria (audit TEST-01): the ATE aligns each floor
// on its own and gave 0.034 m for a floor 3 m off, turned 90 degrees or one level up. The live
// placement is measured in the frame of the lowest floor, against the building.
TEST(Scenario, AFloorPlacedWrongFailsTheCriteria) {
  const ScenarioSpec spec = make_scenario("S05");
  const ScenarioResult r = run_scenario(spec);
  ASSERT_TRUE(r.passed()) << r.failures.front();
  ASSERT_EQ(r.map.floors.size(), 2u);
  struct Shift {
    const char* what;
    double theta, x, y, z;
  };
  const std::vector<Shift> shifts = {
      {"x +3 m", 0, 3, 0, 0},         {"y +5 m", 0, 0, 5, 0},
      {"z +1.2 m", 0, 0, 0, 1.2},     {"yaw 90 deg", M_PI / 2, 0, 0, 0},
      {"one level up", 0, 0, 0, 3.0}, {"x +3, y +5, z +1.2, yaw 90", M_PI / 2, 3, 5, 1.2},
      {"x +1.5 m", 0, 1.5, 0, 0},     {"yaw 8 deg", 8 * M_PI / 180, 0, 0, 0},
      {"z +0.7 m", 0, 0, 0, 0.7}};
  for (const Shift& s : shifts) {
    ScenarioResult bad = r;
    auto& upper = bad.map.floors[0].metadata.id == 0 ? bad.map.floors[1] : bad.map.floors[0];
    ASSERT_TRUE(upper.metadata.placement.has_value());
    *upper.metadata.placement += Eigen::Vector4d(s.theta, s.x, s.y, s.z);
    assess_scenario(spec, bad);
    EXPECT_FALSE(bad.passed()) << s.what;
    bool named = false;
    for (const auto& f : bad.failures) named = named || f.find("placement") != std::string::npos;
    EXPECT_TRUE(named) << s.what;
  }
  // The same result, untouched, still passes when assessed again.
  ScenarioResult same = r;
  assess_scenario(spec, same);
  EXPECT_TRUE(same.passed());
}

// A map spoiled on purpose passed S05 and its like: nine keyframes of ten gone, the rest strewn
// 5 m about, a floor leaning 20 deg, the attitudes the clouds hang from turned (audit H11, M4, M5).
TEST(Scenario, AMapSpoiledWithinItsFloorsIsNotAccepted) {
  for (const std::string id : {"S05", "S11"}) {
    const ScenarioSpec spec = make_scenario(id);
    const ScenarioResult r = run_scenario(spec);
    ASSERT_TRUE(r.passed()) << id << ": " << r.failures.front();
    const auto refused = [&](const std::string& what, auto&& spoil) {
      ScenarioResult bad = r;
      for (auto& f : bad.map.floors) spoil(f);
      assess_scenario(spec, bad);
      EXPECT_FALSE(bad.passed()) << id << ": " << what;
    };
    refused("nine keyframes of ten gone", [](auto& f) {
      auto kept = f.keyframes;
      kept.clear();
      for (size_t i = 0; i < f.keyframes.size(); i += 10) kept.push_back(f.keyframes[i]);
      f.keyframes = kept;
    });
    refused("keyframes strewn 1 m", [](auto& f) {
      for (size_t i = 0; i < f.keyframes.size() / 4 * 4; ++i)
        f.keyframes[i].t[(i / 2) % 2] += i % 2 ? -1.0 : 1.0;
    });
    refused("floors leaning 5 deg", [](auto& f) {
      const Eigen::Quaterniond R(Eigen::AngleAxisd(5.0 * M_PI / 180.0, Eigen::Vector3d::UnitX()));
      Eigen::Vector3d c = Eigen::Vector3d::Zero();
      for (const auto& k : f.keyframes) c += k.t / static_cast<double>(f.keyframes.size());
      for (auto& k : f.keyframes) {
        k.t = c + R * (k.t - c);
        k.q = R * k.q;
      }
    });
    refused("keyframes facing backwards", [](auto& f) {
      for (auto& k : f.keyframes)
        k.q = k.q * Eigen::Quaterniond(Eigen::AngleAxisd(M_PI, Eigen::Vector3d::UnitZ()));
    });
    refused("half a floor 0.7 m above the other", [](auto& f) {
      for (size_t i = f.keyframes.size() / 2; i < f.keyframes.size(); ++i)
        f.keyframes[i].t.z() += 0.7;
    });
    refused("clouds 0.9 m off their keyframes", [](auto& f) {
      for (auto& [id, c] : f.clouds)
        for (auto& p : c.points) p += Eigen::Vector3f(0.5f, 0.5f, 0.5f);
    });
    ScenarioResult jumped = r;  // as the heading of floor_from_odom with its sign changed does
    jumped.output_turned_deg = 76.5;
    assess_scenario(spec, jumped);
    EXPECT_FALSE(jumped.passed()) << id << ": a published pose that turned at once";
  }
}

// One ride the map called Unknown exempted every floor of the run from the placement criteria
// (audit CIERRE-16): a floor misplaced by 3 m passed if any ride of the run was Unknown. Only the
// floors placed through an Unknown ride are exempt; a floor a measured ride joins to the lowest
// floor is still judged.
TEST(Scenario, AnUnknownRideExemptsOnlyTheFloorsPlacedThroughIt) {
  const ScenarioSpec spec = make_scenario("S05");
  const ScenarioResult r = run_scenario(spec);
  ASSERT_TRUE(r.passed()) << r.failures.front();
  ASSERT_EQ(r.map.floors.size(), 2u);
  ASSERT_FALSE(r.transitions.empty());
  strataslam::TransitionRecord unknown = r.transitions.front();
  unknown.type = strataslam::TransitionType::Unknown;
  ScenarioResult bad = r;
  auto& upper = bad.map.floors[0].metadata.id == 0 ? bad.map.floors[1] : bad.map.floors[0];
  ASSERT_TRUE(upper.metadata.placement.has_value());
  *upper.metadata.placement += Eigen::Vector4d(0, 3, 0, 0);
  bad.transitions.push_back(unknown);
  assess_scenario(spec, bad);
  const auto names_placement = [](const ScenarioResult& x) {
    bool named = false;
    for (const auto& f : x.failures) named = named || f.find("placement") != std::string::npos;
    return named;
  };
  EXPECT_TRUE(names_placement(bad)) << "a floor 3 m off, joined by a measured ride, passed";
  // With the measured ride gone the upper floor is placed only through the Unknown one: the fusion
  // places it, and its live placement is not judged.
  ScenarioResult exempt = bad;
  exempt.transitions = {unknown};
  assess_scenario(spec, exempt);
  EXPECT_FALSE(names_placement(exempt));
}

// Saving the map during the run left the run changed (audit ROB-01, MULTI-16): a save in an
// elevator or on the stairs closed the floor change there, and the rest of the run went on from it
// (a ghost floor, a floor at the wrong height, keyframes out of the map). A map saved during the
// run is a copy (ADR-0101): saving every few seconds through an elevator (S07), the stairs (S11)
// and the sessions of S15 leaves the run and its final map the same, to the last bit.
TEST(Scenario, SavingTheMapDuringTheRunChangesNothing) {
  for (const std::string id : {"S07", "S11", "S15"}) {
    SCOPED_TRACE(id);
    ScenarioSpec plain = make_scenario(id);
    plain.slam.runtime.threads = 1;
    ScenarioSpec saving = plain;
    saving.save_every_s = 5.0;
    const ScenarioResult a = run_scenario(plain);
    const ScenarioResult b = run_scenario(saving);
    EXPECT_GT(b.saves, 10u);
    ASSERT_EQ(a.keyframes.size(), b.keyframes.size());
    for (size_t i = 0; i < a.keyframes.size(); ++i)
      EXPECT_EQ(a.keyframes[i].floor, b.keyframes[i].floor) << "keyframe " << a.keyframes[i].id;
    EXPECT_EQ(a.transitions, b.transitions);
    ASSERT_EQ(a.map.floors.size(), b.map.floors.size());
    for (size_t f = 0; f < a.map.floors.size(); ++f) {
      EXPECT_EQ(a.map.floors[f].keyframes, b.map.floors[f].keyframes) << "floor " << f;
      EXPECT_EQ(a.map.floors[f].metadata.placement, b.map.floors[f].metadata.placement);
    }
  }
}

// ADR-0135 (audit PERF-02): a route driven again adds no keyframes. Before, each lap of S02's ring
// (84 m) added as many as the first, and the memory and the loop search grew with the time driven.
// The laps after the first are anchored on the first's keyframes, and the map is as good.
TEST(Scenario, ARouteDrivenAgainAddsNoKeyframes) {
  ScenarioSpec spec = make_scenario("S02");
  const ScenarioResult once = run_scenario(spec);
  TrajectoryConfig tc;
  tc.seed = spec.sim.seed;
  TrajectoryBuilder tb(*spec.building, tc, 0, {3, 3}, 0.0);
  for (int lap = 0; lap < 4; ++lap) tb.walk({{29, 3}, {29, 19}, {3, 19}, {3, 3}});
  tb.walk({{16, 3}});
  spec.trajectory = std::make_shared<Trajectory>(tb.build());
  const ScenarioResult four = run_scenario(spec);
  std::cout << "keyframes: " << once.keyframes.size() << " one lap, " << four.keyframes.size()
            << " four laps; loops " << once.loops.size() << ", " << four.loops.size() << std::endl;
  for (const auto& [key, value] : four.report.values) std::cout << key << " " << value << "\n";
  ASSERT_TRUE(once.passed());
  EXPECT_LE(static_cast<double>(four.keyframes.size()), 1.2 * once.keyframes.size())
      << once.keyframes.size() << " keyframes for one lap";
  for (const auto& f : four.failures) ADD_FAILURE() << f;
  // The route driven again is in the saved trajectory, placed by the keyframes it was anchored on.
  ASSERT_EQ(four.map.floors.size(), 1u);
  const auto& fl = four.map.floors[0];
  EXPECT_GT(fl.keyframes.size() + fl.revisits.size(), 3 * once.keyframes.size());
  std::set<strataslam::KeyframeId> ids;
  for (const auto& k : fl.keyframes) ids.insert(k.id);
  for (const auto& r : fl.revisits) EXPECT_TRUE(ids.count(r.anchor)) << r.anchor;
}

namespace {

std::map<std::string, double> values(const ScenarioResult& r) {
  std::map<std::string, double> v;
  for (const auto& [key, value] : r.report.values) v[key] = value;
  return v;
}

/// The map saved and read back, as a later run would load it.
std::shared_ptr<const strataslam::MapData> saved(const strataslam::MapData& m,
                                                 const std::string& name) {
  const std::string dir = ::testing::TempDir() + "/" + name;
  const auto w = strataslam::write_map(dir, m);
  EXPECT_TRUE(w) << (w ? "" : w.error().message);
  auto r = strataslam::read_map(dir);
  EXPECT_TRUE(r) << (r ? "" : r.error().message);
  return std::make_shared<const strataslam::MapData>(r ? std::move(r.value()) : m);
}

}  // namespace

// ARQ-04, ADR-0146: S02's ring mapped by a first run, which stops after one lap; a second run,
// started 20 s later and elsewhere on the ring, loads the saved map and is placed on it by
// relocalization. The map it saves has both runs, on one floor, each keyframe where it truly was;
// the loaded keyframes stay where the first run left them.
TEST(Scenario, ASavedMapIsContinuedByALaterRun) {
  ScenarioSpec spec = make_scenario("S02");
  TrajectoryConfig tc;
  tc.seed = spec.sim.seed;
  TrajectoryBuilder tb(*spec.building, tc, 0, {3, 3}, 0.0);
  tb.walk({{29, 3}, {29, 19}, {3, 19}, {3, 3}});
  const double lap = tb.build().duration();
  tb.walk({{29, 3}, {29, 19}, {3, 19}, {3, 3}, {16, 3}});
  spec.trajectory = std::make_shared<Trajectory>(tb.build());
  ScenarioSpec first = spec;
  first.stop_at_s = lap;
  const ScenarioResult a = run_scenario(first);
  ASSERT_TRUE(a.passed()) << a.failures.front();
  ScenarioSpec second = spec;
  second.load_map = saved(a.map, "continued_s02");
  second.start_at_s = lap + 20.0;
  const ScenarioResult b = run_scenario(second);
  const auto v = values(b);
  std::cout << a.keyframes.size() << " keyframes in the first run, " << b.keyframes.size()
            << " in the map continued; ATE " << v.at("ate_rmse_m") << " m, "
            << v.at("inter_session_loops") << " loops between the runs" << std::endl;
  ASSERT_EQ(b.map.floors.size(), 1u);
  EXPECT_LT(v.at("ate_rmse_m"), 0.1);
  EXPECT_GT(v.at("inter_session_loops"), 0.0);
  size_t later = 0;
  for (const auto& k : b.map.floors[0].keyframes)
    later += k.session > a.map.floors[0].keyframes.back().session;
  EXPECT_GT(later, 50u);
  std::map<strataslam::KeyframeId, Eigen::Vector3d> before;
  for (const auto& k : a.map.floors[0].keyframes) before[k.id] = k.t;
  size_t kept = 0;
  for (const auto& k : b.map.floors[0].keyframes)
    if (before.count(k.id)) {
      ++kept;
      EXPECT_LT((k.t - before[k.id]).norm(), 0.02) << "keyframe " << k.id;
    }
  EXPECT_EQ(kept, before.size());
  EXPECT_EQ(b.map.floors[0].clouds.size(), b.map.floors[0].keyframes.size());
}

// ARQ-04, ADR-0146: S11's three floors look alike; a later run on floor 1, which the operator says
// (`start_floor`), is placed on floor 1 and its keyframes join it. The map keeps its three floors.
TEST(Scenario, ASavedMapIsContinuedFromTheFloorTheOperatorGives) {
  const ScenarioSpec spec = make_scenario("S11");
  const ScenarioResult a = run_scenario(spec);
  ASSERT_TRUE(a.passed()) << a.failures.front();
  // Well into the walk round floor 1, after the stairs.
  const Simulator sim(spec.building, spec.trajectory, spec.sim);
  double on_one = -1;
  for (double t = 0; t < spec.trajectory->duration(); t += 1.0)
    if (sim.true_floor(spec.sim.start_stamp_ns + static_cast<int64_t>(t * 1e9)) == 1) {
      on_one = t;
      break;
    }
  ASSERT_GT(on_one, 0.0);
  ScenarioSpec second = spec;
  second.load_map = saved(a.map, "continued_s11");
  second.start_floor = 1;
  second.start_at_s = on_one + 15.0;
  second.stop_at_s = on_one + 60.0;
  second.run_fusion = false;
  const ScenarioResult b = run_scenario(second);
  const auto v = values(b);
  std::cout << "floors " << b.map.floors.size() << ", ATE " << v.at("ate_rmse_m")
            << " m, floor accuracy " << v.at("floor_accuracy") << std::endl;
  EXPECT_EQ(b.map.floors.size(), a.map.floors.size());
  const strataslam::SessionId first_runs = [&] {
    strataslam::SessionId s = 0;
    for (const auto& f : a.map.floors)
      for (const auto& k : f.keyframes) s = std::max(s, k.session);
    return s;
  }();
  size_t later = 0;
  for (const auto& f : b.map.floors)
    for (const auto& k : f.keyframes)
      if (k.session > first_runs) {
        ++later;
        EXPECT_EQ(f.metadata.id, 1) << "keyframe " << k.id;
      }
  EXPECT_GT(later, 20u);
  EXPECT_LT(v.at("ate_rmse_m"), 0.15);
}

// Re-audit B-1 (ROB-12): a later run on floor 2, the operator saying floor 1. S11's floors are
// built alike: the place verifies on floor 1 as well, and nothing contradicts the operator, so the
// run is placed on floor 1 as given, as before; but it was taken in silence. Now the run says that
// the place also verifies on another floor and nothing checks the floor given.
TEST(Scenario, AStartFloorThePlaceDoesNotCheckIsSaidSo) {
  const ScenarioSpec spec = make_scenario("S11");
  const ScenarioResult a = run_scenario(spec);
  ASSERT_TRUE(a.passed()) << a.failures.front();
  const Simulator sim(spec.building, spec.trajectory, spec.sim);
  double on_two = -1;
  for (double t = 0; t < spec.trajectory->duration(); t += 1.0)
    if (sim.true_floor(spec.sim.start_stamp_ns + static_cast<int64_t>(t * 1e9)) == 2) {
      on_two = t;
      break;
    }
  ASSERT_GT(on_two, 0.0);
  ScenarioSpec second = spec;
  second.load_map = saved(a.map, "continued_s11_wrong_floor");
  second.start_floor = 1;
  second.start_at_s = on_two + 15.0;
  second.stop_at_s = on_two + 45.0;
  second.run_fusion = false;
  const ScenarioResult b = run_scenario(second);
  const auto said = std::find_if(b.warnings.begin(), b.warnings.end(), [](const std::string& w) {
    return w.find("start floor 1:") != std::string::npos;
  });
  ASSERT_NE(said, b.warnings.end());
  std::cout << *said << std::endl;
}

// Re-audit B-1 (ROB-08): the same later run on floor 1, through the elevator ride to floor 2. The
// ride restarts the odometry at the pose the graph corrected, and the floor's correction of the
// odometry, that of its last keyframe, was applied to it again until a keyframe of floor 2: the
// robot was published 33 m off for the whole ride. Now nothing published jumps more than the body
// moves.
TEST(Scenario, AContinuedRunIsNotPublishedOffThroughARide) {
  const ScenarioSpec spec = make_scenario("S11");
  const ScenarioResult a = run_scenario(spec);
  ASSERT_TRUE(a.passed()) << a.failures.front();
  const Simulator sim(spec.building, spec.trajectory, spec.sim);
  double on_one = -1, on_two = -1;
  for (double t = 0; t < spec.trajectory->duration(); t += 1.0) {
    const int f = sim.true_floor(spec.sim.start_stamp_ns + static_cast<int64_t>(t * 1e9));
    if (f == 1 && on_one < 0) on_one = t;
    if (f == 2 && on_two < 0) on_two = t;
  }
  ASSERT_GT(on_one, 0.0);
  ASSERT_GT(on_two, on_one + 30.0);
  ScenarioSpec second = spec;
  second.load_map = saved(a.map, "continued_s11_ride");
  second.start_floor = 1;
  second.start_at_s = on_one + 15.0;
  second.stop_at_s = on_two + 20.0;
  second.run_fusion = false;
  const ScenarioResult b = run_scenario(second);
  std::cout << "output: largest jump " << b.output.max_m << " m, " << b.output.max_yaw_deg << " deg"
            << std::endl;
  EXPECT_LT(b.output.max_m, 1.0);
}

// Re-audit B-1 (ARQ-01 = ROB-11): the same later run on floor 1 without `start_floor`. Its place
// verifies on floors built alike, or on none: it is not relocalized, and the floor it gets has
// nothing tying it to the map's (the run's odometry starts where the map's frame is). It was
// placed there all the same, 20 m off, published so and saved as placed. Now it is not placed: no
// `map -> floor_<k>`, `placed: false` and `height_known: false` in the map, and the floor state
// says so.
TEST(Scenario, AContinuedRunThatIsNotRelocalizedIsNotPlaced) {
  const ScenarioSpec spec = make_scenario("S11");
  const ScenarioResult a = run_scenario(spec);
  ASSERT_TRUE(a.passed()) << a.failures.front();
  const Simulator sim(spec.building, spec.trajectory, spec.sim);
  double on_one = -1;
  for (double t = 0; t < spec.trajectory->duration(); t += 1.0)
    if (sim.true_floor(spec.sim.start_stamp_ns + static_cast<int64_t>(t * 1e9)) == 1) {
      on_one = t;
      break;
    }
  ASSERT_GT(on_one, 0.0);
  ScenarioSpec second = spec;
  second.load_map = saved(a.map, "continued_s11_unplaced");
  second.start_at_s = on_one + 15.0;
  second.stop_at_s = on_one + 60.0;
  second.run_fusion = false;
  const ScenarioResult b = run_scenario(second);
  const strataslam::SessionId first_runs = [&] {
    strataslam::SessionId s = 0;
    for (const auto& f : a.map.floors)
      for (const auto& k : f.keyframes) s = std::max(s, k.session);
    return s;
  }();
  size_t later = 0, misplaced = 0;
  for (const auto& f : b.map.floors) {
    size_t here = 0;
    for (const auto& k : f.keyframes) here += k.session > first_runs;
    later += here;
    if (here == 0 || f.metadata.id == 1) continue;
    std::cout << "floor " << f.metadata.id << ": " << here << " keyframes of the later run, placed "
              << f.metadata.placed << ", height known " << f.metadata.height_known << std::endl;
    if (f.metadata.placed || f.metadata.height_known) misplaced += here;
  }
  EXPECT_GT(later, 20u);
  EXPECT_EQ(misplaced, 0u);
}

// Re-audit G0-4: a building whose floors are not 3 m apart, the profile's prior left at 3 m.
TEST(Scenario, AVariationBuildsTheFloorsAtTheHeightAsked) {
  const auto level_gap = [](const strataslam_sim::ScenarioSpec& s) {
    double z0 = 0, z1 = 0;
    int n0 = 0, n1 = 0;
    for (const auto& p : s.trajectory->samples()) {
      if (p.true_floor == 0) z0 += p.p.z(), ++n0;
      if (p.true_floor == 1) z1 += p.p.z(), ++n1;
    }
    return z1 / n1 - z0 / n0;
  };
  const auto plain = strataslam_sim::make_scenario("S05", 42);
  strataslam_sim::ScenarioVariation v;
  v.floor_height = 4.2;
  const auto tall = strataslam_sim::make_scenario("S05", 42, v);
  EXPECT_DOUBLE_EQ(plain.building->config().floor_height, 3.0);
  EXPECT_DOUBLE_EQ(tall.building->config().floor_height, 4.2);
  EXPECT_NEAR(level_gap(plain), 3.0, 0.05);
  EXPECT_NEAR(level_gap(tall), 4.2, 0.05);
  EXPECT_DOUBLE_EQ(tall.slam.multifloor.floor_height_prior.value_or(0), 3.0);
}

// Re-audit FUS-06 and CIERRE-02 (ADR-0155): a step of the air pressure with the robot on a floor
// drew a phantom floor 2.5 m up, and a single impossible pressure inside 30-120 kPa bent a floor by
// tens of degrees. Both are injected in S05 (two floors, elevator, camera + barometer) at 60 s,
// while the robot walks the ground floor.
// VERIFY-01 (ADR-0157): a run that starts moving, S11 fed from 185 s, 23 s before the elevator from
// floor 1 to 2 (208-215 s), height by the IMU alone. The IMU's gravity was not trusted for 31 s
// and the ride went unmeasured: one floor for two, in silence. Fed from 170 s it was right.
TEST(Scenario, AnElevatorInTheFirstHalfMinuteOfARunThatStartsMovingIsMeasured) {
  for (const double from : {185.0, 195.0}) {
    auto spec = strataslam_sim::make_scenario("S11", 42);
    spec.start_at_s = from;
    spec.run_fusion = false;
    const auto r = strataslam_sim::run_scenario(spec);
    const auto levels = std::find_if(r.report.values.begin(), r.report.values.end(),
                                     [](const auto& kv) { return kv.first == "true_levels"; });
    ASSERT_NE(levels, r.report.values.end());
    EXPECT_EQ(levels->second, 2.0) << "only the floors stood on once fed";
    EXPECT_EQ(r.map.floors.size(), 2u) << "from " << from << " s";
    size_t rides = 0;
    for (const auto& t : r.transitions)
      if (t.type == strataslam::TransitionType::Elevator && t.delta_z &&
          std::abs(*t.delta_z - 3.0) < 0.5)
        ++rides;
    EXPECT_EQ(rides, 1u) << "from " << from << " s";
  }
}

// Re-audit MULTI-01 and MULTI-12 (ADR-0158): floors 4.4 m apart with the profile's 3.0 m prior. An
// elevator the IMU measured (S06) was dropped as no floor change, its 4.4 m being no whole number
// of floors: one floor for two. Measured by the barometer (S05), the transition never closed and
// the rest of the run had no keyframes. A ride has no landing half-way: it is a level as measured.
TEST(Scenario, ARideOffTheFloorHeightPriorIsALevelAsMeasured) {
  strataslam_sim::ScenarioVariation tall;
  tall.floor_height = 4.4;
  for (const char* id : {"S06", "S05"}) {
    const auto spec = strataslam_sim::make_scenario(id, 42, tall);
    ASSERT_DOUBLE_EQ(spec.slam.multifloor.floor_height_prior.value_or(0), 3.0);
    const auto r = strataslam_sim::run_scenario(spec);
    EXPECT_EQ(r.map.floors.size(), 2u) << id;
    size_t rides = 0;
    for (const auto& t : r.transitions)
      if (t.type == strataslam::TransitionType::Elevator && t.delta_z &&
          std::abs(*t.delta_z - 4.4) < 0.5)
        ++rides;
    EXPECT_EQ(rides, 1u) << id;
    EXPECT_TRUE(r.passed()) << id << ": " << (r.failures.empty() ? "" : r.failures.front());
  }
}

// Re-audit C7, MULTI-02 = MULTI-17 (ADR-0162): a ramp climbed slowly opened no transition. The
// audit's cases, seed 9101: S17's ramp at 0.4 m/s (one floor for two, 44 false loops) and S16's at
// 0.25 m/s (38 false loops).
TEST(Scenario, ARampWalkedSlowlyIsAFloorChange) {
  for (const auto& [id, speed] : {std::pair<const char*, double>{"S17", 0.4}, {"S16", 0.25}}) {
    strataslam_sim::ScenarioVariation slow;
    slow.walk_speed = speed;
    const auto r = strataslam_sim::run_scenario(strataslam_sim::make_scenario(id, 9101, slow));
    EXPECT_EQ(r.map.floors.size(), 2u) << id;
    EXPECT_TRUE(r.passed()) << id << " at " << speed
                            << " m/s: " << (r.failures.empty() ? "" : r.failures.front());
  }
}

// A gentle ramp walked at 0.5 m/s with a stop of 4 s every 2 m drew one floor for two (ADR-0228).
TEST(Scenario, ARampWalkedWithStopsIsAFloorChange) {
  strataslam_sim::ScenarioVariation v;
  v.walk_speed = 0.5;
  v.stops = {{2.0, 4.0}};
  const auto r = strataslam_sim::run_scenario(strataslam_sim::make_scenario("S17", 1, v));
  EXPECT_EQ(r.map.floors.size(), 2u);
  EXPECT_EQ(r.transitions.size(), 1u);
}

// Re-audit C4, MULTI-05 = FUS-04 (ADR-0165): the IMU, S06's only height sensor, silent from 1 s
// before its ride to 1 s after. The session lost in the cabin was "relocalized" on the floor it
// left, the only one in the map and built as the one reached: one floor for two, 38 loops between
// them. Its floor is unknown: a floor of its own, no loop to the floor left. The ride is Unknown,
// as nothing measured it: what is not asked of the run is an elevator transition.
TEST(Scenario, AnElevatorRideWithTheImuSilentIsNoSameFloor) {
  auto spec = strataslam_sim::make_scenario("S06", 42);
  double t0 = -1, t1 = -1;
  for (const auto& s : spec.trajectory->samples())
    if (s.true_floor < 0) {
      if (t0 < 0) t0 = s.t;
      t1 = s.t;
    }
  ASSERT_GT(t0, 0.0);
  spec.sim.imu_gaps = {{t0 - 1.0, t1 + 1.0}};
  const auto r = strataslam_sim::run_scenario(spec);
  EXPECT_EQ(r.map.floors.size(), 2u);
  ASSERT_EQ(r.transitions.size(), 1u);
  EXPECT_EQ(r.transitions.front().type, strataslam::TransitionType::Unknown);
  for (const auto& f : r.failures)
    EXPECT_NE(f.find("no elevator transition recorded"), std::string::npos) << f;
}

// Re-audit C13, V2-01: with the node short of CPU the frames came 5-7 s apart (it dropped the
// rest), and the floor manager, stepped once a frame with the IMU's mean since the last one, saw a
// ride's push and brake averaged away: the ride went unseen (two floors drawn as one) or was
// measured +5.4 m for +3.7. No frame from 2 s before S06's ride to 2 s after it, or from 3 s
// before to 3 s after for a ground robot's LiDAR with its IMU and wheel odometry (the robot of
// V2-01); the IMU goes on. The ride is measured: two floors, one elevator transition, its height.
TEST(Scenario, AnElevatorRideBetweenFramesFarApartIsMeasured) {
  for (const bool lidar_robot : {false, true}) {
    auto spec = strataslam_sim::make_scenario("S06", 42);
    if (lidar_robot) {
      spec.sim.camera = false;
      spec.sim.lidar = true;
      spec.sim.external_odom = true;
      spec.slam.sensors.camera.enabled = false;
      spec.slam.sensors.lidar.enabled = true;
      spec.slam.sensors.lidar.topic = "/lidar";
      spec.slam.sensors.external_odometry.enabled = true;
      spec.slam.sensors.external_odometry.topic = "/odom";
      spec.slam.fusion.odometry_from = strataslam::OdometryFrom::Lidar;
      spec.slam.robot.platform = strataslam::Platform::Ground;
    }
    double t0 = -1, t1 = -1;
    for (const auto& s : spec.trajectory->samples())
      if (s.true_floor < 0) {
        if (t0 < 0) t0 = s.t;
        t1 = s.t;
      }
    ASSERT_GT(t0, 0.0);
    const double around = lidar_robot ? 3.0 : 2.0;
    spec.sim.frame_drops = {{t0 - around, t1 + around}};
    const auto r = strataslam_sim::run_scenario(spec);
    SCOPED_TRACE(lidar_robot ? "LiDAR, IMU and wheels, ground robot" : "camera and IMU");
    EXPECT_EQ(r.map.floors.size(), 2u);
    ASSERT_EQ(r.transitions.size(), 1u);
    EXPECT_EQ(r.transitions.front().type, strataslam::TransitionType::Elevator);
    ASSERT_TRUE(r.transitions.front().delta_z);
    EXPECT_NEAR(*r.transitions.front().delta_z, 3.0, 0.3);
    for (const auto& f : r.failures) ADD_FAILURE() << f;
  }
}

// A frozen IMU driver, its last sample repeated with new stamps for 10 s: on the ramp (60 s) a
// floor was fused 6.2 m off its height; during the elevator ride (110 s) the upper floor was lost
// (re-audit FUS-21, ADR-0186). Now it is a missing IMU: on the ramp every criterion is met, and the
// ride, which no IMU measured, ends as it does when the IMU is silent over the same 10 s (two
// floors, the ride a transition of unknown type, ADR-0169).
TEST(Scenario, AFrozenImuIsAMissingOne) {
  for (const double at : {60.0, 110.0}) {
    auto frozen = strataslam_sim::make_scenario("S06", 42), silent = frozen;
    frozen.sim.imu_freezes = {{at, at + 10.0}};
    silent.sim.imu_gaps = {{at, at + 10.0}};
    const auto f = strataslam_sim::run_scenario(frozen), g = strataslam_sim::run_scenario(silent);
    EXPECT_EQ(f.map.floors.size(), 2u) << at;
    ASSERT_EQ(f.transitions.size(), g.transitions.size()) << at;
    for (size_t k = 0; k < f.transitions.size(); ++k)
      EXPECT_EQ(f.transitions[k].type, g.transitions[k].type) << at;
    const auto value = [](const strataslam_sim::ScenarioResult& r, const std::string& key) {
      for (const auto& [k, v] : r.report.values)
        if (k == key) return v;
      return -1.0;
    };
    // After the ride nothing measured, the live height is a guess, a storey off in both: how far
    // apart the two guesses are is the camera's drift in the cabin.
    EXPECT_NEAR(value(f, "placement_height_err_m"), value(g, "placement_height_err_m"),
                at < 100.0 ? 0.05 : 0.2)
        << at;
    EXPECT_LT(value(f, "published_placement_height_err_m"), 0.15) << at;
    if (at < 100.0) {
      EXPECT_TRUE(f.passed()) << (f.failures.empty() ? "" : f.failures.front());
    }
  }
}

// A vibrating IMU of a +-11 m/s^2 range, at it on every peak of a 3 m/s^2 vibration: its force was
// read as it came, its scale learned from it, and its rides measured wrong: S06 drew three floors
// for two, one 8.7 m off with the vibration along z, 19 m along every axis (re-audit FUS-22). Its
// samples at the full scale are not read now (ADR-0187). At it all the time the IMU measures no
// ride, and it was still taken for a sensor watching for them: the ride was no floor change, and
// the two floors were drawn as one (seeds 45 and 48), or metres off (44). It counts as silent
// there: a loss in the cabin opens a floor whose height is a guess (ADR-0244).
TEST(Scenario, AnAccelerometerAtItsFullScaleDrawsTheFloorsThatAreThere) {
  for (const auto& [seed, z_only] :
       {std::pair{44, true}, std::pair{45, true}, std::pair{45, false}, std::pair{48, false}}) {
    auto spec = strataslam_sim::make_scenario("S06", seed);
    spec.sim.vibration_accel = 3.0;
    spec.sim.vibration_hz = 30.0;
    spec.sim.vibration_z_only = z_only;
    spec.sim.accel_saturation = 11.0;
    const auto r = strataslam_sim::run_scenario(spec);
    const auto value = [&](const std::string& key) {
      for (const auto& [k, v] : r.report.values)
        if (k == key) return v;
      return -1.0;
    };
    EXPECT_EQ(r.map.floors.size(), 2u) << seed << z_only;
    EXPECT_EQ(value("floor_accuracy"), 1.0) << seed << z_only;
    EXPECT_LT(value("published_placement_height_err_m"), 0.15) << seed << z_only;
  }
}

TEST(Scenario, APressureStepOrSpikeOnAFloorDrawsNoFloor) {
  for (const double width : {static_cast<double>(INFINITY), 0.05}) {
    auto spec = strataslam_sim::make_scenario("S05", 42);
    const double pa = std::isinf(width) ? -30.0 : 95000.0 - spec.sim.base_pressure_pa;
    spec.sim.baro_faults = {{60.0, 60.0 + width, pa}};
    const auto r = strataslam_sim::run_scenario(spec);
    const auto it = std::find_if(r.report.values.begin(), r.report.values.end(),
                                 [](const auto& kv) { return kv.first == "true_levels"; });
    ASSERT_NE(it, r.report.values.end());
    EXPECT_EQ(static_cast<double>(r.map.floors.size()), it->second)
        << (std::isinf(width) ? "step" : "spike");
    EXPECT_TRUE(r.passed()) << (std::isinf(width) ? "step" : "spike") << ": "
                            << (r.failures.empty() ? "" : r.failures.front());
  }
}

namespace {

/// A frozen map's run against the truth (ADR-0192): the map frame placed in the building by the
/// map's keyframes (each floor's placed by its `placement`), then each pose the run published in
/// `map` while localized against the true one, horizontally, and vertically while on a floor: a
/// cabin has risen some decimetres by the time its ride is seen, a scan more or less.
struct LiveError {
  double rms = 0, max = 0, max_vertical = 0;
  size_t poses = 0;
  double map_rms = 0;  ///< the map's own keyframes against the truth, horizontally
};
LiveError live_error(const strataslam::MapData& map, const ScenarioSpec& spec,
                     const ScenarioResult& r, double from_s = 0) {
  const Simulator sim(spec.building, spec.trajectory, spec.sim);
  std::vector<Eigen::Vector3d> p, q;
  for (const auto& f : map.floors) {
    if (!f.metadata.placement) continue;
    const Eigen::Vector4d& pl = *f.metadata.placement;
    const Eigen::AngleAxisd R(pl(0), Eigen::Vector3d::UnitZ());
    for (const auto& k : f.keyframes) {
      p.push_back(R * k.t + pl.tail<3>());
      q.push_back(sim.gt_pose(k.stamp_ns).translation());
    }
  }
  const gtsam::Pose3 T = strataslam::eval::align_se3(p, q);
  LiveError e;
  for (size_t i = 0; i < p.size(); ++i)
    e.map_rms += (T.transformFrom(p[i]) - q[i]).head<2>().squaredNorm();
  e.map_rms = p.empty() ? 0 : std::sqrt(e.map_rms / p.size());
  double sum = 0;
  const auto from = spec.sim.start_stamp_ns + static_cast<int64_t>(from_s * 1e9);
  for (const auto& [stamp, pose] : r.live_poses) {
    if (stamp < from) continue;
    const Eigen::Vector3d d =
        T.transformFrom(pose.translation()) - sim.gt_pose(stamp).translation();
    const double h = d.head<2>().norm();
    sum += h * h;
    e.max = std::max(e.max, h);
    const auto z = [&](int64_t t) { return sim.gt_pose(t).translation().z(); };
    if (std::abs(z(stamp) - z(stamp - 100'000'000)) < 0.005)
      e.max_vertical = std::max(e.max_vertical, std::abs(d.z()));
    ++e.poses;
  }
  e.rms = e.poses ? std::sqrt(sum / e.poses) : 0;
  return e;
}

}  // namespace

// ADR-0192: S02's ring mapped by a first run of one lap; a second run, 20 s later and elsewhere on
// the ring, only localizes on the saved map. It is placed on it within seconds and published
// within a decimetre of the truth all along, adding almost no keyframe: where the map has one
// near, the chain is re-anchored on it. The map keeps its one floor.
TEST(Scenario, ARunLocalizesOnAFrozenMap) {
  ScenarioSpec spec = make_scenario("S02");
  TrajectoryConfig tc;
  tc.seed = spec.sim.seed;
  TrajectoryBuilder tb(*spec.building, tc, 0, {3, 3}, 0.0);
  tb.walk({{29, 3}, {29, 19}, {3, 19}, {3, 3}});
  const double lap = tb.build().duration();
  tb.walk({{29, 3}, {29, 19}, {3, 19}, {3, 3}, {16, 3}});
  spec.trajectory = std::make_shared<Trajectory>(tb.build());
  ScenarioSpec first = spec;
  first.stop_at_s = lap;
  const ScenarioResult a = run_scenario(first);
  ASSERT_TRUE(a.passed()) << a.failures.front();
  ScenarioSpec second = spec;
  second.load_map = saved(a.map, "frozen_s02");
  second.localize_only = true;
  second.start_at_s = lap + 20.0;
  const ScenarioResult b = run_scenario(second);
  ASSERT_TRUE(b.first_localized);
  const double to_place = (*b.first_localized - spec.sim.start_stamp_ns) * 1e-9 - second.start_at_s;
  const LiveError e = live_error(a.map, spec, b);
  std::cout << "localized after " << to_place << " s; " << e.poses << " poses, error RMS " << e.rms
            << " m, max " << e.max << " m (vertical " << e.max_vertical << " m); "
            << b.keyframes_added << " keyframes added to the " << a.keyframes.size()
            << " of the map" << std::endl;
  EXPECT_LT(to_place, 10.0);
  EXPECT_GT(e.poses, 500u);
  EXPECT_LT(e.rms, 0.1);
  EXPECT_LT(e.max, 0.3);
  EXPECT_LT(e.max_vertical, 0.2);
  EXPECT_LT(b.keyframes_added, a.keyframes.size() / 10);
  EXPECT_EQ(b.map.floors.size(), 1u);
}

namespace {

/// S11's three floors built alike mapped by a whole run, and a run on the frozen map from 15 s into
/// floor 1 to the end (the elevator to floor 2 included): from `start_floor`, or from nowhere.
std::tuple<ScenarioSpec, ScenarioResult, ScenarioResult, double> frozen_s11(
    std::optional<strataslam::FloorId> start_floor, const std::string& name) {
  const ScenarioSpec spec = make_scenario("S11");
  const ScenarioResult a = run_scenario(spec);
  EXPECT_TRUE(a.passed()) << (a.failures.empty() ? "" : a.failures.front());
  const Simulator sim(spec.building, spec.trajectory, spec.sim);
  double on_one = -1, on_two = -1;
  for (double t = 0; t < spec.trajectory->duration(); t += 0.5) {
    const int f = sim.true_floor(spec.sim.start_stamp_ns + static_cast<int64_t>(t * 1e9));
    if (f == 1 && on_one < 0) on_one = t;
    if (f == 2 && on_two < 0) on_two = t;
  }
  EXPECT_GT(on_one, 0.0);
  EXPECT_GT(on_two, on_one);
  ScenarioSpec second = spec;
  second.load_map = saved(a.map, name);
  second.localize_only = true;
  second.start_floor = start_floor;
  second.start_at_s = on_one + 15.0;
  second.run_fusion = false;
  return {second, a, run_scenario(second), on_two};
}

}  // namespace

// ADR-0192: on S11's frozen map from floor 1, which the operator gives, the run is placed on floor
// 1, then after the elevator on floor 2 by a place of floor 2: published on the right floor all
// along and as near the truth as the map is, no floor or keyframe of note added.
TEST(Scenario, AFrozenMapIsLocalizedOnAcrossARide) {
  const auto [spec, a, b, on_two] = frozen_s11(1, "frozen_s11");
  const LiveError e = live_error(a.map, spec, b);
  const LiveError up = live_error(a.map, spec, b, on_two);
  ASSERT_TRUE(b.first_localized);
  std::cout << "localized after "
            << (*b.first_localized - spec.sim.start_stamp_ns) * 1e-9 - spec.start_at_s << " s; "
            << e.poses << " poses, RMS " << e.rms << " m, max " << e.max << " m, vertical "
            << e.max_vertical << " m; on floor 2 " << up.poses << " poses, max " << up.max << " m; "
            << b.keyframes_added << " keyframes added to " << a.keyframes.size() << "; floors "
            << b.map.floors.size() << "; the map's own RMS " << e.map_rms << " m" << std::endl;
  for (const auto& w : b.warnings) std::cout << "  warning: " << w << std::endl;
  EXPECT_EQ(b.map.floors.size(), a.map.floors.size());
  EXPECT_GT(up.poses, 100u);
  // Against one alignment of the three floors, which the map itself fits to 0.17 m.
  EXPECT_LT(e.rms, e.map_rms + 0.1);
  EXPECT_LT(e.max_vertical, 0.2);
  EXPECT_LT(b.keyframes_added, a.keyframes.size() / 10);
}

// ADR-0192: from nowhere on S11's floors built alike the place verifies on the three: the run is
// not placed then, nor while they verify together, opens no floor and holds a few keyframes only.
// It is placed once five keyframes verify at one placement, twice as many as at any other, and
// right. Five in a row on one floor alone placed it a storey off: the hall verifies on one floor at
// a time, now on one, now on another, and the wrong one once five times running.
TEST(Scenario, AFrozenMapOfFloorsAlikeIsPlacedWhereMostKeyframesAgree) {
  const auto [spec, a, b, on_two] = frozen_s11(std::nullopt, "frozen_s11_nowhere");
  ASSERT_TRUE(b.first_localized);
  const double after = (*b.first_localized - spec.sim.start_stamp_ns) * 1e-9 - spec.start_at_s;
  const LiveError e = live_error(a.map, spec, b);
  std::cout << "placed after " << after << " s; " << e.poses << " poses, RMS " << e.rms
            << " m, vertical " << e.max_vertical << " m; " << b.keyframes_added
            << " keyframes added; floors " << b.map.floors.size() << std::endl;
  for (const auto& w : b.warnings) std::cout << "  warning: " << w << std::endl;
  EXPECT_GT(after, 10.0);          // not at once: the start verifies on the three floors
  EXPECT_LT(e.max_vertical, 0.3);  // on the right floor all along
  EXPECT_LT(e.rms, e.map_rms + 0.1);
  EXPECT_EQ(b.map.floors.size(), a.map.floors.size());
  EXPECT_LT(b.keyframes_added, a.keyframes.size() / 10);
}

// ADR-0242: S12's front camera goes dark for a second; with one at each side and one behind the
// odometry goes on, and no session is started again.
TEST(Scenario, SeveralCamerasCarryTheOdometryThroughTheBlackoutOfOne) {
  ScenarioSpec spec = make_scenario("S12");
  add_cameras(spec, {90.0, -90.0, 180.0});
  const ScenarioResult r = run_scenario(spec);
  ASSERT_EQ(r.map.floors.size(), 1u);
  EXPECT_EQ(r.map.floors[0].metadata.sessions.size(), 1u);
  std::map<std::string, double> v;
  for (const auto& [key, value] : r.report.values) v[key] = value;
  EXPECT_LT(v.at("ate_rmse_m"), 0.05);
}

// ADR-0242: cameras that open at other times (up to half a period) and are mounted half a degree
// off what the TF says, as real ones are.
TEST(Scenario, SeveralCamerasNeedNotOpenTogetherNorBeMountedExactly) {
  ScenarioSpec spec = make_scenario("S01");
  add_cameras(spec, {90.0, 180.0});
  spec.sim.extra_cameras[0].late_s = 0.02;
  spec.sim.extra_cameras[0].mount_error_deg = {0.0, 0.5, -0.5};
  spec.sim.extra_cameras[1].late_s = 0.045;
  spec.sim.extra_cameras[1].mount_error_deg = {0.5, 0.0, 0.5};
  const ScenarioResult r = run_scenario(spec);
  for (const auto& f : r.failures) ADD_FAILURE() << f;
  EXPECT_EQ(r.map.floors.size(), 1u);
}

// ADR-0242: an elevator between two floors alike, its cabin seen by four cameras: each floor is a
// floor, and no loop joins them.
TEST(Scenario, SeveralCamerasRideAnElevator) {
  ScenarioSpec spec = make_scenario("S05");
  add_cameras(spec, {90.0, -90.0, 180.0});
  const ScenarioResult r = run_scenario(spec);
  for (const auto& f : r.failures) ADD_FAILURE() << f;
  EXPECT_EQ(r.map.floors.size(), 2u);
  EXPECT_EQ(r.cross_floor_candidates, 0u);
}

// Re-audit TEST-01, TEST-04 and TEST-07 (12-08): what a real robot has and the scenarios assumed
// away. The camera and the LiDAR mounted a degree or two off the TF (measured by hand), a camera
// stamped late, floors that are not as high as the profile says, and S07's two floors alike.
TEST(Scenario, AMainSensorMountedAFewDegreesOffItsTfKeepsTheFloors) {
  for (const bool lidar : {false, true}) {
    auto spec = make_scenario(lidar ? "S11" : "S06");
    (lidar ? spec.sim.lidar_mount_error_deg : spec.sim.camera_mount_error_deg) =
        Eigen::Vector3d(0.0, 1.5, 1.0);
    spec.run_fusion = false;
    const auto r = run_scenario(spec);
    EXPECT_EQ(r.map.floors.size(), lidar ? 3u : 2u) << (lidar ? "LiDAR" : "camera");
    EXPECT_EQ(r.transitions.size(), lidar ? 2u : 1u) << (lidar ? "LiDAR" : "camera");
    const auto v = values(r);
    EXPECT_EQ(v.at("false_loops"), 0.0) << (lidar ? "LiDAR" : "camera");
    EXPECT_LT(v.at("placement_err_m"), 1.0) << (lidar ? "LiDAR" : "camera");
    EXPECT_LT(v.at("placement_height_err_m"), 0.5) << (lidar ? "LiDAR" : "camera");
  }
}

TEST(Scenario, StairsOfAnotherHeightThanTheProfileSaysAreMeasuredOrSaidNotToBe) {
  for (const double height : {3.6, 4.0}) {
    ScenarioVariation tall;
    tall.floor_height = height;
    const auto r = run_scenario(make_scenario("S03", 42, tall));
    ASSERT_EQ(r.map.floors.size(), 2u) << height;
    EXPECT_EQ(r.transitions.size(), 1u) << height;
    EXPECT_EQ(values(r).at("false_loops"), 0.0) << height;
    // The steeper flight blinds the camera for seconds, and it has no other sensor.
    if (r.map.floors.back().metadata.height_known)
      EXPECT_TRUE(r.passed()) << height << " m: " << (r.failures.empty() ? "" : r.failures.front());
    else
      EXPECT_GT(height, 3.6);
  }
}

namespace {
/// When the run's first floor change starts and ends, s.
std::pair<double, double> floor_change(const ScenarioSpec& spec) {
  double t0 = -1, t1 = -1;
  for (const auto& s : spec.trajectory->samples()) {
    if (s.true_floor < 0) {
      if (t0 < 0) t0 = s.t;
      t1 = s.t;
    } else if (t0 >= 0) {
      break;
    }
  }
  return {t0, t1};
}
void expect_two_floors_apart(const ScenarioSpec& spec) {
  const auto r = run_scenario(spec);
  const auto v = values(r);
  EXPECT_EQ(r.map.floors.size(), 2u);
  EXPECT_EQ(v.at("false_loops"), 0.0);
  EXPECT_EQ(v.at("collapse_rate"), 0.0);
}
}  // namespace

// An IMU that sends was proof that a loss hid no floor change, and two floors were one for each
// change it does not see (audit 1.5.0, K1): stairs in the dark, a cabin slower or gentler than a
// ride has to be, a push that fell in a gap of its samples. It is asked now for the height it
// measured (ADR-0281).
TEST(Scenario, StairsInTheDarkWithAnImuAreAFloorChange) {
  // Climbed slowly, each flight is felt as a ride that was none, and the loss is still to be told.
  for (const double speed : {1.0, 0.6}) {
    SCOPED_TRACE(speed);
    ScenarioVariation walk;
    walk.walk_speed = speed;
    auto spec = make_scenario("S03", 42, walk);
    spec.sim.imu = true;
    spec.slam.sensors.imu.enabled = true;
    spec.slam.sensors.imu.topic = "/imu";
    const auto [t0, t1] = floor_change(spec);
    spec.sim.camera_blackouts = {{t0, speed < 1.0 ? t1 : t1 + 1.0}};
    expect_two_floors_apart(spec);
  }
}

TEST(Scenario, ACabinTheImuSeesNoRideOfIsAFloorChange) {
  // The slowest with a LiDAR, and an IMU that wanders 0.9 m in the ride: both floors were one.
  for (const auto& [speed, accel, seed] :
       {std::tuple{0.3, 0.5, 42}, std::tuple{0.5, 0.2, 42}, std::tuple{0.2, 0.5, 18}}) {
    SCOPED_TRACE(speed);
    auto spec = make_scenario("S06", seed);
    if (speed < 0.3) {
      spec.sim.lidar = spec.slam.sensors.lidar.enabled = true;
      spec.sim.camera = spec.slam.sensors.camera.enabled = false;
    }
    TrajectoryConfig tc;
    tc.seed = seed;
    tc.elevator_speed = speed;
    tc.elevator_accel = accel;
    TrajectoryBuilder tb(*spec.building, tc, 0, {3, 3}, 0.0);
    tb.walk({{29, 3}, {29, 19}, {3, 19}, {3, 3}, {21.6, 3}});
    tb.walk_facing({{21.6, 0.5}, {21.6, -1.1}}, M_PI / 2).elevator(0, 1);
    tb.walk({{21.6, 0.5}, {21.6, 3}, {29, 3}, {29, 19}, {3, 19}, {3, 3}, {21.6, 3}});
    spec.trajectory = std::make_shared<Trajectory>(tb.build());
    expect_two_floors_apart(spec);
  }
}

TEST(Scenario, AGapOfTheImuAtTheCabinsPushHidesNoFloorChange) {
  for (const double at : {0.0, 2.0}) {
    SCOPED_TRACE(at);
    auto spec = make_scenario("S06");
    const double t0 = floor_change(spec).first;
    spec.sim.imu_gaps = {{t0 + at, t0 + at + 4.0}};
    expect_two_floors_apart(spec);
  }
  // The brake alone is felt, and taken for the push: 17.7 m down, or no ride and one floor for two.
  // In a session lost before the ride, what followed it was left on the floor of before.
  for (const auto& [seed, at, gap] :
       {std::tuple{4, 0.0, 3.0}, std::tuple{5, 0.0, 3.0}, std::tuple{4, 3.0, 2.0}}) {
    SCOPED_TRACE(at + seed);
    auto spec = make_scenario("S06", seed);
    const double t0 = floor_change(spec).first;
    spec.sim.imu_gaps = {{t0 + at, t0 + at + gap}};
    expect_two_floors_apart(spec);
  }
}

// The odometry's error opened a transition on floor 2 before the camera lost the stairs down in the
// dark: what it saw of floor 1 was taken for the rest of floor 2.
TEST(Scenario, LostInATransitionThatWentNowhereItIsOnAnotherFloor) {
  auto spec = make_scenario("S03", 7);
  BuildingConfig bc;
  bc.seed = 7;
  bc.identical_floors = true;
  bc.num_floors = 3;
  bc.with_elevator = false;
  spec.building = std::make_shared<Building>(bc);
  TrajectoryConfig tc;
  tc.seed = 7;
  TrajectoryBuilder tb(*spec.building, tc, 0, {3, 3}, 0.0);
  tb.walk({{29, 3}, {29, 19}, {3, 19}, {3, 3}, {11.0, 3}, {11.0, 0.8}}).stairs(0, true);
  tb.walk({{13.2, 3}, {29, 3}, {29, 19}, {3, 19}, {3, 3}, {11.0, 3}, {11.0, 0.8}}).stairs(1, true);
  tb.walk({{13.2, 3}, {29, 3}, {29, 19}, {3, 19}, {3, 3}, {13.2, 3}, {13.2, 0.8}}).stairs(1, false);
  tb.walk({{11.0, 3}, {29, 3}, {29, 19}, {3, 19}, {3, 3}, {13.2, 3}});
  spec.trajectory = std::make_shared<Trajectory>(tb.build());
  double t0 = -1, t1 = -1;
  for (const auto& s : spec.trajectory->samples())
    if (s.true_floor < 0 && s.t > 250) {
      if (t0 < 0) t0 = s.t;
      t1 = s.t;
    }
  spec.sim.imu = spec.slam.sensors.imu.enabled = true;
  spec.slam.sensors.imu.topic = "/imu";
  spec.sim.camera_blackouts = {{t0 - 1.0, t1 + 1.0}};
  spec.run_fusion = false;
  const auto v = values(run_scenario(spec));
  EXPECT_EQ(v.at("false_loops"), 0.0);
  EXPECT_EQ(v.at("collapse_rate"), 0.0);
  EXPECT_GE(v.at("floor_accuracy_all"), 0.95);
}

// Lost in the dark on the stairs from floor 1 to 2, all three built alike, it was placed on floor
// 0, the only one whose place was found again (audit C9): the same place of floor 1 says no more.
TEST(Scenario, LostBetweenThreeFloorsAlikeItIsNotPutOnAnother) {
  auto spec = make_scenario("S03");
  BuildingConfig bc;
  bc.identical_floors = true;
  bc.num_floors = 3;
  bc.with_elevator = false;
  spec.building = std::make_shared<Building>(bc);
  TrajectoryConfig tc;
  TrajectoryBuilder tb(*spec.building, tc, 0, {3, 3}, 0.0);
  tb.walk({{29, 3}, {29, 19}, {3, 19}, {3, 3}, {11.0, 3}, {11.0, 0.8}}).stairs(0, true);
  tb.walk({{13.2, 3}, {29, 3}, {29, 19}, {3, 19}, {3, 3}, {11.0, 3}, {11.0, 0.8}}).stairs(1, true);
  tb.walk({{13.2, 3}, {29, 3}, {29, 19}, {3, 19}, {3, 3}, {13.2, 3}});
  spec.trajectory = std::make_shared<Trajectory>(tb.build());
  double t0 = -1, t1 = -1;
  for (const auto& s : spec.trajectory->samples())
    if (s.true_floor < 0 && s.t > 150) {
      if (t0 < 0) t0 = s.t;
      t1 = s.t;
    }
  spec.sim.camera = false;
  spec.slam.sensors.camera.enabled = false;
  spec.sim.lidar = spec.slam.sensors.lidar.enabled = true;
  spec.sim.lidar_blackouts = {{t0 - 1.0, t1 + 1.0}};
  const auto r = run_scenario(spec);
  const auto v = values(r);
  EXPECT_EQ(r.map.floors.size(), 3u);
  EXPECT_EQ(v.at("false_loops"), 0.0);
  EXPECT_EQ(v.at("collapse_rate"), 0.0);
}

// And what it is asked keeps a loss on its floor where there was no floor change, as before.
TEST(Scenario, ALossOnAFloorWithAnImuStaysOnIt) {
  for (const double blind : {7.0, 12.0}) {
    SCOPED_TRACE(blind);
    auto spec = make_scenario("S03");
    spec.sim.imu = true;
    spec.slam.sensors.imu.enabled = true;
    spec.slam.sensors.imu.topic = "/imu";
    spec.sim.camera_blackouts = {{40.0, 40.0 + blind}};
    expect_two_floors_apart(spec);
  }
  // In these 15 s the IMU is half a metre off, no more than it had shown to be: no floor of its
  // own.
  auto spec = make_scenario("S03", 14);
  BuildingConfig bc;
  bc.seed = 14;
  bc.identical_floors = true;
  bc.num_floors = 1;
  bc.with_stairs = bc.with_elevator = false;
  spec.building = std::make_shared<Building>(bc);
  TrajectoryConfig tc;
  tc.seed = 14;
  TrajectoryBuilder tb(*spec.building, tc, 0, {3, 3}, 0.0);
  for (int lap = 0; lap < 2; ++lap) tb.walk({{29, 3}, {29, 19}, {3, 19}, {3, 3}, {21.6, 3}});
  spec.trajectory = std::make_shared<Trajectory>(tb.build());
  spec.sim.imu = spec.slam.sensors.imu.enabled = true;
  spec.slam.sensors.imu.topic = "/imu";
  spec.sim.camera_blackouts = {{40.0, 55.0}};
  spec.run_fusion = false;
  EXPECT_EQ(run_scenario(spec).map.floors.size(), 1u);
}

TEST(Scenario, AnElevatorNothingMeasuresBetweenFloorsAlikeIsNotTakenForNoRide) {
  ScenarioVariation alike;
  alike.identical_floors = true;
  auto spec = make_scenario("S07", 42, alike);
  spec.run_fusion = false;
  const auto r = run_scenario(spec);
  const auto v = values(r);
  EXPECT_EQ(r.map.floors.size(), 2u);
  EXPECT_EQ(v.at("false_loops"), 0.0);
  EXPECT_EQ(v.at("collapse_rate"), 0.0);
}

TEST(Scenario, ACameraClockOffsetIsTakenOutByItsTimeOffset) {
  auto spec = make_scenario("S06");  // the ride measured by the IMU, the walk by the camera
  spec.sim.camera_clock_offset_s = 0.3;
  spec.slam.sensors.camera.time_offset = -0.3;
  const auto r = run_scenario(spec);
  EXPECT_TRUE(r.passed()) << (r.failures.empty() ? "" : r.failures.front());
}
