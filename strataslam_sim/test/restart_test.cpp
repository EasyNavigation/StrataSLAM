// Runs that go on with a saved map (ADR-0283).
#include <gtest/gtest.h>

#include <algorithm>
#include <map>
#include <memory>
#include <string>
#include <utility>

#include "strataslam/io/map_io.hpp"
#include "strataslam/pipeline/slam_system.hpp"
#include "strataslam_sim/scenarios.hpp"
#include "strataslam_sim/simulator.hpp"

namespace {

using namespace strataslam;
using strataslam_sim::make_scenario;
using strataslam_sim::ScenarioSpec;
using strataslam_sim::SensorEvent;
using strataslam_sim::Simulator;

struct Quiet : Logger {
  void log(LogLevel, const std::string&) override {}
};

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

/// Until it is placed, or for a minute: placed right, or not yet.
void expect_not_misplaced(Restarted& run) {
  run.go_on([&](const SensorEvent& ev) {
    if (run.slam->first_localized()) {
      const gtsam::Pose3 est =
          run.truth_from_map * *run.slam->floor_from_odom() * *run.slam->current_pose_odom();
      EXPECT_LT((est.translation() - run.sim.gt_pose(ev.stamp).translation()).norm(), 1.0);
      return true;
    }
    return run.sim.time_of(ev.stamp) > run.cut + run.down + 60.0;
  });
}

// A run that goes on with its map, 15 s later, in a building symmetric enough to look
// the same from two places.
TEST(Scenario, AMapGoneOnWithIsNotPlacedInTheWrongPlace) {
  Restarted run(make_scenario("S11", 62), 40.0, 15.0);
  expect_not_misplaced(run);
}

// A corridor the map does not have yet, to the last wall like the one it has on the other side of
// the ring.
TEST(Scenario, AMapGoneOnWithInACorridorItDoesNotHaveIsNotPlaced) {
  for (const auto& [seed, cut] : {std::pair{42, 30.0}, std::pair{9, 30.0}, std::pair{5, 60.0}}) {
    SCOPED_TRACE(seed);
    Restarted run(make_scenario("S02", seed), cut, 5.0);
    expect_not_misplaced(run);
  }
}

// Started again a little past the stairs: of the floor above the map has a few places, where the
// scans hardly fit. That does not say that it is not there, and it was placed on the one below.
TEST(Scenario, AMapGoneOnWithIsNotPlacedOnTheFloorBelow) {
  Restarted run(make_scenario("S11", 9), 190.0, 5.0);
  expect_not_misplaced(run);
}

// Cut at the top of the stairs, their change of floor not yet closed, and started again
// 8 s later: the floor above is not the floor below.
TEST(Scenario, AMapGoneOnWithAfterTheStairsKeepsItsFloorsApart) {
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
