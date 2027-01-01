// The CRITICAL defects of the audit of 1.5.0 that are not fixed yet, each reproduced as a test that
// fails today (ADR-0159). Registered with WILL_FAIL: the suite stays green while they fail, and one
// that starts passing fails the suite, so that it is moved to scenario_test.cpp with its fix. Each
// asks what a user needs of the run, not what the defect looks like.
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "ray_world.hpp"
#include "strataslam/pipeline/slam_system.hpp"
#include "strataslam_sim/scenarios.hpp"
#include "strataslam_sim/simulator.hpp"

namespace {

using namespace strataslam;
using strataslam::test::RayWorld;
using strataslam_sim::make_scenario;
using strataslam_sim::ScenarioSpec;
using strataslam_sim::SensorEvent;
using strataslam_sim::Simulator;

struct Quiet : Logger {
  void log(LogLevel, const std::string&) override {}
};

double value(const strataslam_sim::ScenarioResult& r, const std::string& name) {
  for (const auto& [k, v] : r.report.values)
    if (k == name) return v;
  return std::numeric_limits<double>::quiet_NaN();
}

void expect_right(const ScenarioSpec& spec) {
  const auto r = strataslam_sim::run_scenario(spec);
  EXPECT_EQ(static_cast<double>(r.map.floors.size()), value(r, "true_levels"));
  EXPECT_TRUE(r.passed()) << (r.failures.empty() ? "" : r.failures.front());
}

void feed(SlamSystem& slam, const Simulator& sim, const SensorEvent& ev) {
  switch (ev.type) {
    case SensorEvent::Type::Imu:
      return slam.add_imu(sim.imu(ev.index));
    case SensorEvent::Type::Baro:
      return slam.add_baro(sim.baro(ev.index));
    case SensorEvent::Type::Odom:
      return slam.add_odom(sim.odom(ev.index));
    case SensorEvent::Type::Rgbd:
      slam.add_rgbd(sim.rgbd(ev.index));
      return;
    case SensorEvent::Type::Lidar:
      slam.add_lidar(sim.lidar(ev.index));
      return;
    default:
      return;
  }
}

/// A process that dies at `cut` s with its map saved, and goes on with it `down` s later.
struct Restarted {
  const ScenarioSpec spec;
  const Simulator sim;
  double cut, down;
  MapData saved;
  std::unique_ptr<SlamSystem> slam;
  gtsam::Pose3 truth_from_map;

  std::unique_ptr<SlamSystem> make() const {
    return std::make_unique<SlamSystem>(spec.slam, spec.sim.told_extrinsics(), spec.tuning,
                                        std::make_shared<Quiet>());
  }
  Restarted(ScenarioSpec s, double at, double gone)
      : spec(std::move(s)), sim(spec.building, spec.trajectory, spec.sim), cut(at), down(gone) {
    slam = make();
    for (const auto& ev : sim.events()) {
      if (sim.time_of(ev.stamp) >= cut) break;
      feed(*slam, sim, ev);
    }
    saved = slam->snapshot_task("cut")();
    const auto& k = saved.floors.at(0).keyframes.at(0);
    truth_from_map =
        sim.gt_pose(k.stamp_ns) * gtsam::Pose3(gtsam::Rot3(k.q), gtsam::Point3(k.t)).inverse();
    slam = make();
    if (!slam->load_map(saved)) ADD_FAILURE() << "the map did not load";
  }
  /// Goes on until `stop(event)`.
  template <class F>
  void go_on(F&& stop) {
    for (const auto& ev : sim.events()) {
      if (sim.time_of(ev.stamp) < cut + down) continue;
      feed(*slam, sim, ev);
      if (stop(ev)) return;
    }
  }
};

}  // namespace

// K3, MULTI-04: the pressure falls 30 Pa in 20 s (a door, the ventilation) while the robot drives
// on the level: an elevator that is not there, or two real floors in one.
TEST(KnownCritical, K3APressureThatDriftsWhileDrivingIsNoElevator) {
  auto spec = make_scenario("S05", 61);
  const double inf = std::numeric_limits<double>::infinity();
  for (int i = 0; i < 200; ++i) spec.sim.baro_faults.push_back({20.0 + 0.1 * i, inf, -0.15});
  expect_right(spec);
}

// K6, CIERRE-03: the IMU really pitched 5 deg from its TF.
TEST(KnownCritical, K6AnImuFiveDegreesOffItsTfDrawsNoFalseFloor) {
  auto spec = make_scenario("S06", 42);
  spec.sim.imu_mount_error_deg = Eigen::Vector3d(0.0, -5.0, 0.0);
  expect_right(spec);
}

// K7, FUS-02: the LiDAR's clock 0.3 s from the IMU's. Said, or a right trajectory.
TEST(KnownCritical, K7ALidarAndAnImuOutOfStepAreSaidToBe) {
  auto spec = make_scenario("S02", 42);
  spec.sim.lidar_clock_offset_s = -0.3;
  const auto r = strataslam_sim::run_scenario(spec);
  const bool said = std::any_of(r.warnings.begin(), r.warnings.end(), [](const std::string& w) {
    return w.find("clock") != std::string::npos || w.find("out of step") != std::string::npos;
  });
  EXPECT_TRUE(said || r.passed()) << (r.failures.empty() ? "" : r.failures.front());
}

// K8, PIPE-01: aisles side by side built alike (a library, a warehouse), driven one after the
// other: every loop joins the aisle to the next one.
TEST(KnownCritical, K8ParallelAislesBuiltAlikeAreNotJoined) {
  constexpr int kAisles = 6;
  constexpr double kPitch = 4.0, kLength = 40.0, kCross = 2.4, kWidth = 2.4;
  RayWorld w;
  w.rings = 16;
  w.azimuths = 720;
  w.range = 50;
  w.floor_z = -0.7;
  w.ceiling_z = 2.1;
  w.half_width = 0.5 * kAisles * kPitch;
  w.end_back = -kCross;
  w.end_front = kLength + kCross;
  w.noise = std::normal_distribution<double>(0.0, 0.02);
  const auto middle = [&](int i) { return (i + 0.5) * kPitch - w.half_width; };
  for (int i = 0; i <= kAisles; ++i) {
    const double lo = i == 0 ? -w.half_width : middle(i - 1) + 0.5 * kWidth,
                 hi = i == kAisles ? w.half_width : middle(i) - 0.5 * kWidth;
    w.boxes.push_back({{0.0, lo, w.floor_z}, {kLength, hi, w.ceiling_z}});
  }
  for (int i = 0; i < kAisles; ++i)
    for (const double x : {3.0, 8.5, 15.0})
      w.boxes.push_back({{x, middle(i) + 0.5 * kWidth - 0.3, w.floor_z},
                         {x + 0.8, middle(i) + 0.5 * kWidth, 1.4}});
  // Up one aisle and down the next, and back along the first.
  std::vector<gtsam::Point3> way;
  const double near = -0.5 * kCross, far = kLength + 0.5 * kCross;
  for (int i = 0; i < kAisles; ++i) {
    way.emplace_back(i % 2 ? far : near, middle(i), 0.0);
    way.emplace_back(i % 2 ? near : far, middle(i), 0.0);
  }
  way.emplace_back(near, middle(0), 0.0);
  way.emplace_back(far, middle(0), 0.0);
  std::vector<gtsam::Pose3> truth;
  double yaw = 0.0;
  for (size_t i = 0; i + 1 < way.size(); ++i) {
    const gtsam::Point3 d = way[i + 1] - way[i];
    const double turn = std::remainder(std::atan2(d.y(), d.x()) - yaw, 2.0 * M_PI);
    for (int k = 1, n = static_cast<int>(std::ceil(std::abs(turn) / 0.1)); k <= n; ++k)
      truth.emplace_back(gtsam::Rot3::Yaw(yaw + turn * k / n), way[i]);
    yaw += turn;
    for (int k = 1, n = static_cast<int>(std::ceil(d.norm() / 0.1)); k <= n; ++k)
      truth.emplace_back(gtsam::Rot3::Yaw(yaw), gtsam::Point3(way[i] + d * k / n));
  }
  Config cfg;
  cfg.robot.platform = Platform::Ground;
  cfg.sensors.lidar.enabled = true;
  cfg.sensors.lidar.max_range = w.range;
  cfg.sensors.imu.enabled = false;
  cfg.sensors.camera.enabled = false;
  SlamSystem slam(cfg, Extrinsics(), SystemTuning(), std::make_shared<Quiet>());
  constexpr Timestamp kStart = 1'000'000'000'000, kPeriod = 100'000'000;
  for (size_t i = 0; i < truth.size(); ++i)
    slam.add_lidar(w.scan(truth[i], kStart + static_cast<Timestamp>(i) * kPeriod));
  const auto map = slam.finalize("aisles");
  std::map<KeyframeId, gtsam::Pose3> at;
  for (const auto& f : map.floors)
    for (const auto& k : f.keyframes)
      at[k.id] = truth.at(static_cast<size_t>((k.stamp_ns - kStart) / kPeriod));
  int wrong = 0;
  for (const auto& l : slam.loops()) {
    if (!at.count(l.from) || !at.count(l.to)) continue;
    wrong += at[l.from].between(at[l.to]).between(l.T_from_to).translation().norm() > 1.0;
  }
  EXPECT_EQ(wrong, 0) << "of " << slam.loops().size();
}

// K10, MAT-01: along a smooth corridor whose ends are out of sight from the start, right wheels
// carry the robot.
TEST(KnownCritical, K10WheelsCarryACorridorWhoseEndsWereNeverSeen) {
  RayWorld w;
  w.rings = 16;
  w.azimuths = 1024;
  w.range = 50;
  w.ceiling_z = 1.6;
  w.end_back = -60;
  Config cfg;
  cfg.robot.platform = Platform::Ground;
  cfg.sensors.lidar.enabled = true;
  cfg.sensors.lidar.max_range = w.range;
  cfg.sensors.external_odometry.enabled = true;
  cfg.sensors.imu.enabled = false;
  SlamSystem slam(cfg, Extrinsics(), SystemTuning(), std::make_shared<Quiet>());
  const auto x = [](double t) { return std::max(0.0, t - 2.0); };
  std::optional<gtsam::Pose3> first;
  double went = 0.0;
  for (int k = 0; k <= 400; ++k) {
    const double t = 0.1 * k;
    const Timestamp stamp = 1'000'000'000LL + k * 100'000'000LL;
    for (int j = 4; j >= 0; --j) {
      OdomMeasurement o;
      o.stamp = stamp - j * 20'000'000LL;
      o.pose = gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(x(t - 0.02 * j), 0, 0));
      slam.add_odom(o);
    }
    slam.add_lidar(w.scan(gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(x(t), 0, 0)), stamp));
    const auto p = slam.current_pose_odom();
    if (p && !first) first = p;
    if (p) went = first->between(*p).x();
  }
  EXPECT_NEAR(went, x(40.0), 0.05 * x(40.0));
}

// K11, ROB-01: a run that goes on with its map, 15 s later, in a building symmetric enough to look
// the same from two places: placed right, or not yet.
TEST(KnownCritical, K11AMapGoneOnWithIsNotPlacedInTheWrongPlace) {
  Restarted run(make_scenario("S11", 62), 40.0, 15.0);
  run.go_on([&](const SensorEvent& ev) {
    if (run.slam->first_localized()) {
      const gtsam::Pose3 est = run.truth_from_map * *run.slam->floor_from_odom() *
                               *run.slam->current_pose_odom();
      EXPECT_LT((est.translation() - run.sim.gt_pose(ev.stamp).translation()).norm(), 1.0);
      return true;
    }
    return run.sim.time_of(ev.stamp) > run.cut + run.down + 60.0;
  });
}

// K12, ROB-02: cut at the top of the stairs, their change of floor not yet closed, and started again
// 8 s later: the floor above is not the floor below.
TEST(KnownCritical, K12AMapGoneOnWithAfterTheStairsKeepsItsFloorsApart) {
  auto spec = make_scenario("S11", 42);
  double t0 = -1, t1 = -1;
  for (const auto& s : spec.trajectory->samples()) {
    if (s.true_floor < 0) {
      if (t0 < 0) t0 = s.t;
      t1 = s.t;
    } else if (t0 >= 0) {
      break;
    }
  }
  Restarted run(std::move(spec), t1, 8.0);
  run.go_on([](const SensorEvent&) { return false; });
  for (const auto& f : run.slam->finalize("restarted").floors) {
    std::map<int, int> truth;
    for (const auto& k : f.keyframes) ++truth[run.sim.true_floor(k.stamp_ns)];
    truth.erase(-1);
    int all = 0, most = 0;
    for (const auto& [floor, n] : truth) {
      all += n;
      most = std::max(most, n);
    }
    EXPECT_LE(all - most, 3) << "floor " << f.metadata.id << " holds keyframes of several";
  }
}
