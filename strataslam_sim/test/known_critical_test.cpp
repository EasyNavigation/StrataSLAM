// The re-audit's CRÍTICO defects that are not fixed yet, each reproduced as a test that fails today
// (re-audit G0-3, ADR-0159). Registered with WILL_FAIL: the suite stays green while they fail, and
// one that starts passing fails the suite, so that it is moved to scenario_test.cpp with its fix.
// Each asks what a user needs of the run (the floors there are, no false loop, every criterion of
// the scenario), not what the defect looks like.
#include <gtest/gtest.h>

#include <algorithm>
#include <string>
#include <utility>

#include "strataslam_sim/scenarios.hpp"

namespace {

using strataslam_sim::ScenarioSpec;

// The ride's window, s: the trajectory's samples between floors in a scenario with an elevator.
std::pair<double, double> ride_window(const ScenarioSpec& spec) {
  double t0 = -1, t1 = -1;
  for (const auto& s : spec.trajectory->samples())
    if (s.true_floor < 0) {
      if (t0 < 0) t0 = s.t;
      t1 = s.t;
    }
  return {t0, t1};
}

void expect_right(const ScenarioSpec& spec, const std::string& what) {
  const auto r = strataslam_sim::run_scenario(spec);
  const auto levels = std::find_if(r.report.values.begin(), r.report.values.end(),
                                   [](const auto& kv) { return kv.first == "true_levels"; });
  ASSERT_NE(levels, r.report.values.end());
  EXPECT_EQ(static_cast<double>(r.map.floors.size()), levels->second) << what;
  EXPECT_TRUE(r.passed()) << what << ": " << (r.failures.empty() ? "" : r.failures.front());
}

}  // namespace

// C4, MULTI-05 = FUS-04: the IMU silent for the ten seconds of S06's ride; its floors became one
// and 38 loops joined them, the session "relocalized" on the floor it left.
TEST(KnownCritical, C4AnElevatorRideWithTheImuSilentIsNoSameFloor) {
  auto spec = strataslam_sim::make_scenario("S06", 42);
  const auto [t0, t1] = ride_window(spec);
  ASSERT_GT(t0, 0.0);
  spec.sim.imu_gaps = {{t0 - 1.0, t1 + 1.0}};
  expect_right(spec, "IMU silent in the ride");
}

// C4, FUS-20: no camera frames during S06's ride (the cabin dark, a driver stalled): 37 false loops
// and no warning. The audit's window, 110-120 s for a ride of 112.2-117.0 s: blind from 2 s before
// the ride to 3 s after it.
TEST(KnownCritical, C4AnElevatorRideWithTheCameraBlindIsNoSameFloor) {
  auto spec = strataslam_sim::make_scenario("S06", 42);
  const auto [t0, t1] = ride_window(spec);
  ASSERT_GT(t0, 0.0);
  spec.sim.camera_blackouts = {{t0 - 2.2, t1 + 3.0}};
  expect_right(spec, "camera blind in the ride");
}

// C8, MULTI-18: a tracking gap of 2.2 s in the ramp's U-turn placed a floor 43 m and 90 deg off,
// with 0.5 m of declared sigma (seed 9105 of S17 and S13; the 2026-12-15 nightly's sixteen runs are
// the same defect, listed in docs/known_failures.json).
TEST(KnownCritical, C8AFloorAfterATrackingGapOnTheRampIsPlacedRight) {
  expect_right(strataslam_sim::make_scenario("S17", 9105), "S17 seed 9105");
  expect_right(strataslam_sim::make_scenario("S13", 9105), "S13 seed 9105");
}

// C10, FUS-01: the IMU really pitched 5 deg from its TF: three floors for two and 13.2 m of height
// error (2 deg: 3.9 m).
TEST(KnownCritical, C10AnImuFiveDegreesOffItsTfDrawsNoFalseFloor) {
  auto spec = strataslam_sim::make_scenario("S06", 42);
  spec.sim.imu_mount_error_deg = Eigen::Vector3d(0.0, 5.0, 0.0);
  expect_right(spec, "IMU pitched 5 deg");
}

// C11, CIERRE-12 = FUS-02 (2026-12-08): a gyroscope bias of 0.02 rad/s, the TF right: a false ramp
// of 1.96 m and a third floor. ADR-0156 says it in the log; the floor is still drawn.
TEST(KnownCritical, C11AGyroscopeBiasDrawsNoFalseFloor) {
  auto spec = strataslam_sim::make_scenario("S06", 42);
  spec.sim.gyro_bias_extra = Eigen::Vector3d(0.02, 0.0, 0.0);
  expect_right(spec, "gyroscope bias 0.02 rad/s");
}
