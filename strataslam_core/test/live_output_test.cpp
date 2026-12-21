// The live map's floor placement and the continuity of the published robot (ADR-0075, ADR-0137).
#include "strataslam/pipeline/live_output.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <optional>

namespace {

using gtsam::Point3;
using gtsam::Pose3;
using gtsam::Rot3;
using strataslam::LiveFloorPlacement;
using strataslam::OutputContinuity;

Pose3 at(double x, double y, double z, double yaw_deg = 0.0) {
  return Pose3(Rot3::Yaw(yaw_deg * M_PI / 180.0), Point3(x, y, z));
}

auto anchor_of(const Pose3& p) {
  return [p]() -> std::optional<Pose3> { return p; };
}
std::optional<Pose3> no_anchor() { return std::nullopt; }

TEST(LiveFloorPlacement, TheFirstFloorIsTheMap) {
  LiveFloorPlacement p;
  p.update(0, at(1, 2, 0, 10), no_anchor);
  ASSERT_EQ(p.map_from_floor().size(), 1u);
  EXPECT_TRUE(p.map_from_floor().at(0).equals(Pose3(), 1e-12));
  ASSERT_TRUE(p.map_from_odom(0));
  EXPECT_TRUE(p.map_from_odom(0)->equals(at(1, 2, 0, 10), 1e-12));
  EXPECT_FALSE(p.map_from_odom(1));
}

TEST(LiveFloorPlacement, ANewFloorGoesWhereTheFloorLeftHasTheRobot) {
  LiveFloorPlacement p;
  const Pose3 correction0 = at(0.5, -0.2, 0.0, 3.0);
  p.update(0, correction0, no_anchor);
  // Floor 1 opened: its anchor (T_floor_odom where the odometry was) is its correction, no loop
  // yet.
  const Pose3 anchor1 = at(-10, 4, -3.0, 90.0);
  p.update(1, anchor1, anchor_of(anchor1));
  ASSERT_TRUE(p.map_from_floor().count(1));
  EXPECT_TRUE(p.map_from_floor().at(1).equals(correction0 * anchor1.inverse(), 1e-9));
  // The robot drawn through either floor stands at one place at the switch.
  const Pose3 odom_base = at(10, 4, 3.0, 90.0);
  EXPECT_TRUE((*p.map_from_odom(1) * odom_base).equals(correction0 * odom_base, 1e-9));
}

TEST(LiveFloorPlacement, AFloorReachedAgainKeepsItsPlacement) {
  LiveFloorPlacement p;
  p.update(0, Pose3(), no_anchor);
  p.update(1, at(0, 0, -3), anchor_of(at(0, 0, -3)));
  const Pose3 placed1 = p.map_from_floor().at(1);
  p.update(0, at(0.4, 0, 0), no_anchor);
  p.update(1, at(1, 1, 0), anchor_of(at(50, 50, 50)));
  EXPECT_TRUE(p.map_from_floor().at(1).equals(placed1, 1e-12));
  EXPECT_TRUE(p.map_from_odom(1)->equals(placed1 * at(1, 1, 0), 1e-12));
}

TEST(LiveFloorPlacement, AFloorWithoutAnAnchorWaitsForIt) {
  LiveFloorPlacement p;
  p.update(0, Pose3(), no_anchor);
  p.update(1, Pose3(), no_anchor);
  EXPECT_FALSE(p.map_from_floor().count(1));
  EXPECT_FALSE(p.map_from_odom(1));
  p.update(1, at(0, 0, -3), anchor_of(at(0, 0, -3)));
  EXPECT_TRUE(p.map_from_floor().count(1));
}

// Audit C-13: the placement fixed when a floor appeared keeps the drift of the route to it; the
// fusion of the floors' transitions replaces it, a floor it does not place keeps its own.
TEST(LiveFloorPlacement, TheFusedPlacementsReplaceTheFixedOnes) {
  LiveFloorPlacement p;
  p.update(0, Pose3(), no_anchor);
  p.update(1, at(0, 0, -3), anchor_of(at(0, 0, -3)));
  p.update(2, at(0, 0, -6), anchor_of(at(0, 0, -6)));
  const Pose3 placed2 = p.map_from_floor().at(2);
  p.set_fused({{0, Pose3()}, {1, at(0.3, -0.1, 3.1, 2.0)}});
  EXPECT_TRUE(p.map_from_floor().at(0).equals(Pose3(), 1e-12));
  EXPECT_TRUE(p.map_from_floor().at(1).equals(at(0.3, -0.1, 3.1, 2.0), 1e-12));
  EXPECT_TRUE(p.map_from_floor().at(2).equals(placed2, 1e-12));
  EXPECT_TRUE(p.map_from_odom(1)->equals(at(0.3, -0.1, 3.1, 2.0) * at(0, 0, -3), 1e-12));
  // A floor reached again keeps the fused placement, not its anchor's.
  p.update(1, at(0.2, 0, -3), anchor_of(at(50, 50, 50)));
  EXPECT_TRUE(p.map_from_floor().at(1).equals(at(0.3, -0.1, 3.1, 2.0), 1e-12));
}

// The fusion's map is floor 0; the live one is the first floor the robot stood on, which stays put.
TEST(LiveFloorPlacement, TheFusedPlacementsKeepTheFirstFloorAsTheMap) {
  LiveFloorPlacement p;
  p.update(1, Pose3(), no_anchor);
  p.set_fused({{0, Pose3()}, {1, at(0, 0, 3.0)}, {2, at(0, 0, 6.2)}});
  EXPECT_TRUE(p.map_from_floor().at(1).equals(Pose3(), 1e-12));
  EXPECT_TRUE(p.map_from_floor().at(0).equals(at(0, 0, -3.0), 1e-12));
  EXPECT_TRUE(p.map_from_floor().at(2).equals(at(0, 0, 3.2), 1e-12));
}

TEST(LiveFloorPlacement, FusedPlacementsWithoutTheFirstFloorOrBeforeAnyOutputChangeNothing) {
  LiveFloorPlacement p;
  p.set_fused({{0, Pose3()}, {1, at(0, 0, 3)}});
  EXPECT_TRUE(p.map_from_floor().empty());
  p.update(0, Pose3(), no_anchor);
  p.set_fused({{1, at(0, 0, 3)}});
  EXPECT_EQ(p.map_from_floor().size(), 1u);
  p.set_fused({});
  EXPECT_EQ(p.map_from_floor().size(), 1u);
}

TEST(OutputContinuity, AFixedCorrectionDoesNotJump) {
  OutputContinuity c;
  for (int k = 0; k < 100; ++k) c.add(k, 0, at(1, 1, 0, 5), at(0.1 * k, 0, 0, 2.0 * k));
  const auto s = c.stats();
  EXPECT_EQ(s.outputs, 99u);
  EXPECT_NEAR(s.max_m, 0.0, 1e-9);
  EXPECT_NEAR(s.max_yaw_deg, 0.0, 1e-9);
  EXPECT_TRUE(c.jumps().empty());
}

TEST(OutputContinuity, ACorrectionChangedOnAFloorIsAJumpOfTheRobot) {
  OutputContinuity c;
  c.add(1, 0, Pose3(), at(5, 0, 0));
  // A loop turns the correction by 2 deg about the odometry's origin: the robot, 5 m from it, moves
  // 5 * 2 deg = 0.17 m; a correction that only moves it 0.01 m is not recorded.
  c.add(2, 0, at(0, 0, 0, 2.0), at(5, 0, 0));
  c.add(3, 0, at(0.01, 0, 0, 2.0), at(5.1, 0, 0));
  const auto s = c.stats();
  EXPECT_NEAR(s.max_m, 2.0 * 5.0 * std::sin(1.0 * M_PI / 180.0), 1e-6);
  EXPECT_NEAR(s.max_yaw_deg, 2.0, 1e-9);
  EXPECT_EQ(s.floor_changes, 0u);
  ASSERT_EQ(c.jumps().size(), 1u);
  EXPECT_EQ(c.jumps()[0].stamp, 2);
  EXPECT_EQ(c.jumps()[0].from_floor, 0);
  EXPECT_EQ(c.jumps()[0].to_floor, 0);
}

// Re-audit ROB-08: a restart puts the odometry at the pose the graph corrected, and the correction
// goes with it. Across one the robot published is compared with the previous output's: the
// correction kept (applied twice) is a jump, the one that follows the odometry is not (ADR-0180).
TEST(OutputContinuity, AcrossARestartThePublishedRobotIsCompared) {
  const Pose3 C = at(20, 10, 0, 90);  // the graph's correction before the restart
  const Pose3 odom_before = at(5, 0, 0), odom_after = C * at(5.1, 0, 0);
  {
    OutputContinuity c;
    c.add(1, 0, C, odom_before, 0);
    c.add(2, 0, Pose3(), odom_after, 1);  // the correction now the identity: no jump
    EXPECT_NEAR(c.stats().max_m, 0.1, 1e-9);
  }
  {
    OutputContinuity c;
    c.add(1, 0, C, odom_before, 0);
    c.add(2, 0, C, odom_after, 1);  // kept: applied again
    EXPECT_GT(c.stats().max_m, 20.0);
  }
}

TEST(OutputContinuity, AJumpWhereTheFloorChangedIsKeptApart) {
  OutputContinuity c;
  c.add(1, 0, Pose3(), at(0, 0, 3.0));
  // Floor 1 reached again, its placement 0.4 m under where the robot was drawn: a Z snap.
  c.add(2, 1, at(0.3, 0, -0.4), at(0, 0, 3.0));
  c.add(3, 1, at(0.3, 0, -0.4), at(1, 0, 3.0));
  const auto s = c.stats();
  EXPECT_EQ(s.floor_changes, 1u);
  EXPECT_NEAR(s.floor_change_max_m, 0.5, 1e-9);
  EXPECT_NEAR(s.floor_change_max_vertical_m, 0.4, 1e-9);
  EXPECT_NEAR(s.max_m, 0.0, 1e-9);  // the jump is not one on a floor
  ASSERT_EQ(c.jumps().size(), 1u);
  EXPECT_EQ(c.jumps()[0].from_floor, 0);
  EXPECT_EQ(c.jumps()[0].to_floor, 1);
  EXPECT_NEAR(c.jumps()[0].horizontal_m, 0.3, 1e-9);
  EXPECT_NEAR(c.jumps()[0].vertical_m, 0.4, 1e-9);
}

TEST(OutputContinuity, AnOutputOfAFloorNotPlacedIsNotMeasured) {
  OutputContinuity c;
  c.add(1, 0, Pose3(), Pose3());
  c.add(2, 1, std::nullopt, Pose3());
  c.add(3, 0, Pose3(), Pose3());
  EXPECT_EQ(c.stats().outputs, 1u);
  EXPECT_EQ(c.stats().floor_changes, 0u);
}

TEST(OutputContinuity, TheP99IgnoresTheRareJump) {
  OutputContinuity c;
  c.add(0, 0, Pose3(), Pose3());
  for (int k = 1; k <= 200; ++k) c.add(k, 0, at(0.001 * k, 0, 0), Pose3());
  c.add(201, 0, at(0.2 + 1.0, 0, 0), Pose3());
  const auto s = c.stats();
  EXPECT_NEAR(s.p99_m, 0.001, 1e-9);
  EXPECT_NEAR(s.max_m, 1.0, 1e-9);
}

TEST(OutputContinuity, TheCsvHasARowPerJump) {
  OutputContinuity c(0.1, 1.0);
  c.add(10, 0, Pose3(), Pose3());
  c.add(20, 0, at(0, 0, 0.25), Pose3());
  c.add(30, 0, at(0, 0, 0.25, 3.0), Pose3());
  EXPECT_EQ(c.csv(),
            "stamp_ns,from_floor,to_floor,horizontal_m,vertical_m,yaw_deg\n"
            "20,0,0,0.0000,0.2500,0.0000\n"
            "30,0,0,0.0000,0.0000,3.0000\n");
}

}  // namespace
