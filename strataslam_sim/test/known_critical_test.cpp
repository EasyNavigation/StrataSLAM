// The re-audit's CRÍTICO defects that are not fixed yet, each reproduced as a test that fails today
// (re-audit G0-3, ADR-0159). Registered with WILL_FAIL: the suite stays green while they fail, and
// one that starts passing fails the suite, so that it is moved to scenario_test.cpp with its fix.
// Each asks what a user needs of the run (the floors there are, no false loop, every criterion of
// the scenario), not what the defect looks like.
#include <gtest/gtest.h>

#include <algorithm>
#include <string>

#include "strataslam_sim/scenarios.hpp"

namespace {

using strataslam_sim::ScenarioSpec;

void expect_right(const ScenarioSpec& spec, const std::string& what) {
  const auto r = strataslam_sim::run_scenario(spec);
  const auto levels = std::find_if(r.report.values.begin(), r.report.values.end(),
                                   [](const auto& kv) { return kv.first == "true_levels"; });
  ASSERT_NE(levels, r.report.values.end());
  EXPECT_EQ(static_cast<double>(r.map.floors.size()), levels->second) << what;
  EXPECT_TRUE(r.passed()) << what << ": " << (r.failures.empty() ? "" : r.failures.front());
}

}  // namespace

// C10, FUS-01: the IMU really pitched 5 deg from its TF: three floors for two and 13.2 m of height
// error (2 deg: 3.9 m). LIMITATION (docs/user/troubleshooting.md, ADR-0172): the floors stay false
// until the TF is fixed.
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
