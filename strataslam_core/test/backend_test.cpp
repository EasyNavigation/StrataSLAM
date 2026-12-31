#include "strataslam/backend/backend.hpp"

#include <gtest/gtest.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/linear/JacobianFactor.h>
#include <gtsam/nonlinear/Marginals.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/slam/PriorFactor.h>

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <random>

#include "strataslam/backend/factors.hpp"
#include "strataslam/backend/floor_graph.hpp"

using namespace strataslam;
using Eigen::Vector3d;

namespace {

/// Square trajectory of `n` keyframes per side, 0.25 m steps, with a yaw turn of 90 deg per corner.
std::vector<gtsam::Pose3> square_truth(int n) {
  std::vector<gtsam::Pose3> t;
  gtsam::Pose3 p(gtsam::Rot3(), Vector3d(0, 0, 1.2));
  t.push_back(p);
  for (int side = 0; side < 4; ++side) {
    for (int i = 0; i < n; ++i) {
      p = p * gtsam::Pose3(gtsam::Rot3(), Vector3d(0.25, 0, 0));
      t.push_back(p);
    }
    p = p * gtsam::Pose3(gtsam::Rot3::Yaw(M_PI / 2), Vector3d::Zero());
    t.push_back(p);
  }
  return t;
}

KeyframeInput kf(KeyframeId id, FloorId floor, const gtsam::Pose3& pose, SessionId session = 0) {
  KeyframeInput k;
  k.id = id;
  k.stamp = static_cast<Timestamp>(id) * 100000000;
  k.floor = floor;
  k.session = session;
  k.T_odom_base = pose;
  return k;
}

}  // namespace

TEST(Backend, LoopClosureReducesDriftAndOptimizationIsConsistent) {
  const auto truth = square_truth(40);
  std::mt19937 rng(5);
  std::normal_distribution<double> n(0, 1);
  // Noisy odometry accumulated in the odom frame.
  std::vector<gtsam::Pose3> odom{truth[0]};
  for (size_t i = 1; i < truth.size(); ++i) {
    const gtsam::Pose3 d = truth[i - 1].between(truth[i]);
    const gtsam::Pose3 dn(d.rotation() * gtsam::Rot3::Yaw(0.004 * n(rng)),
                          Vector3d(d.translation() + Vector3d(0.01 * n(rng), 0.01 * n(rng), 0.0)));
    odom.push_back(odom.back() * dn);
  }
  Backend be(BackendConfig{});
  for (size_t i = 0; i < truth.size(); ++i) {
    std::optional<KeyframeId> from;
    gtsam::Pose3 rel;
    if (i > 0) {
      from = i - 1;
      rel = odom[i - 1].between(odom[i]);
    }
    ASSERT_TRUE(be.add_keyframe(kf(i, 0, odom[i]), from, rel, std::nullopt).ok());
  }
  const double drift_before = (odom.back().translation() - truth.back().translation()).norm();
  EXPECT_GT(drift_before, 0.05);
  // Loop closure: the last keyframe is back at the first pose (true relative pose is exact).
  ASSERT_TRUE(be.add_loop(0, truth.size() - 1, truth.front().between(truth.back())).ok());
  be.optimize_all();
  const gtsam::Pose3 last = be.pose_odom(truth.size() - 1);
  const gtsam::Pose3 first = be.pose_odom(0);
  const double err_after =
      (first.between(last).translation() - truth.front().between(truth.back()).translation())
          .norm();
  EXPECT_LT(err_after, 0.5 * drift_before);
  EXPECT_EQ(be.loops().size(), 1u);
  EXPECT_EQ(be.floor_of(0), 0);
}

TEST(Backend, InconsistentLoopIsRejectedByMahalanobisCheck) {
  const auto truth = square_truth(20);
  Backend be(BackendConfig{});
  for (size_t i = 0; i < truth.size(); ++i) {
    std::optional<KeyframeId> from;
    gtsam::Pose3 rel;
    if (i > 0) {
      from = i - 1;
      rel = truth[i - 1].between(truth[i]);
    }
    ASSERT_TRUE(be.add_keyframe(kf(i, 0, truth[i]), from, rel, std::nullopt).ok());
  }
  // A loop claiming that the last pose is 3 m away from where odometry puts it.
  const gtsam::Pose3 bad =
      truth.front().between(truth.back()) * gtsam::Pose3(gtsam::Rot3(), Vector3d(3, 0, 0));
  const auto r = be.add_loop(0, truth.size() - 1, bad);
  ASSERT_FALSE(r.ok());
  EXPECT_NE(r.error().message.find("Mahalanobis"), std::string::npos);
  EXPECT_TRUE(be.loops().empty());
  // The exact loop is accepted.
  EXPECT_TRUE(be.add_loop(0, truth.size() - 1, truth.front().between(truth.back())).ok());
}

// The check alone, without adding the loop (a loop verified further, as for a rival, only if the
// graph would take it: ADR-0104); a loop it passed is added without computing it again, and the
// floor gate still holds.
TEST(Backend, TheConsistencyOfALoopIsCheckedWithoutAddingIt) {
  const auto truth = square_truth(20);
  Backend be(BackendConfig{});
  for (size_t i = 0; i < truth.size(); ++i) {
    std::optional<KeyframeId> from;
    gtsam::Pose3 rel;
    if (i > 0) {
      from = i - 1;
      rel = truth[i - 1].between(truth[i]);
    }
    ASSERT_TRUE(be.add_keyframe(kf(i, 0, truth[i]), from, rel, std::nullopt).ok());
  }
  const KeyframeId last = truth.size() - 1;
  const gtsam::Pose3 good = truth.front().between(truth.back());
  const gtsam::Pose3 bad = good * gtsam::Pose3(gtsam::Rot3(), Vector3d(3, 0, 0));
  const auto r = be.loop_consistent(0, last, bad);
  ASSERT_FALSE(r.ok());
  EXPECT_NE(r.error().message.find("Mahalanobis"), std::string::npos);
  EXPECT_FALSE(be.loop_consistent(0, last + 1, good).ok());  // an unknown keyframe
  EXPECT_TRUE(be.loop_consistent(0, last, good).ok());
  EXPECT_TRUE(be.loops().empty());
  EXPECT_TRUE(be.add_loop(0, last, good, /*consistency_checked=*/true).ok());
  EXPECT_EQ(be.loops().size(), 1u);
  // A keyframe of another floor: refused by the floor gate, checked or not.
  ASSERT_TRUE(be.add_keyframe(kf(last + 1, 1, truth.back()), std::nullopt, {}, std::nullopt).ok());
  EXPECT_FALSE(be.loop_consistent(0, last + 1, good).ok());
  EXPECT_FALSE(be.add_loop(0, last + 1, good, /*consistency_checked=*/true).ok());
}

TEST(BackendGating, LoopBetweenDifferentFloorsIsRejected) {
  Backend be(BackendConfig{});
  const gtsam::Pose3 p0(gtsam::Rot3(), Vector3d(0, 0, 1.2));
  ASSERT_TRUE(be.add_keyframe(kf(0, 0, p0), std::nullopt, {}, std::nullopt).ok());
  ASSERT_TRUE(be.add_keyframe(kf(1, 0, p0 * gtsam::Pose3(gtsam::Rot3(), Vector3d(1, 0, 0))), 0,
                              gtsam::Pose3(gtsam::Rot3(), Vector3d(1, 0, 0)), std::nullopt)
                  .ok());
  // Floor 1 has an identical-looking keyframe at the same xy, 3 m higher.
  const gtsam::Pose3 q0(gtsam::Rot3(), Vector3d(0, 0, 4.2));
  ASSERT_TRUE(be.add_keyframe(kf(2, 1, q0), std::nullopt, {}, std::nullopt).ok());
  const auto r = be.add_loop(0, 2, gtsam::Pose3());
  ASSERT_FALSE(r.ok());
  EXPECT_NE(r.error().message.find("different floors"), std::string::npos);
  EXPECT_TRUE(be.loops().empty());
  EXPECT_EQ(be.floors().size(), 2u);
  EXPECT_FALSE(be.verify_loop_allowed(0, 2).ok());
  EXPECT_TRUE(be.verify_loop_allowed(0, 1).ok());
}

TEST(BackendGating, Layer3FloorGraphRefusesAFactorToANodeItDoesNotHold) {
  // Layer 3 checks graph membership on its own: no floor labels are involved here, so layer 2
  // cannot be what rejects the factor, and the consistency check is off.
  const BackendConfig cfg;
  FloorGraph g0(0, gtsam::Pose3(), cfg), g1(1, gtsam::Pose3(gtsam::Rot3(), Vector3d(0, 0, 3)), cfg);
  const gtsam::Pose3 step(gtsam::Rot3(), Vector3d(1, 0, 0));
  g0.add_keyframe(0, 0, 0, gtsam::Pose3(), std::nullopt, {}, 1.0, std::nullopt);
  g0.add_keyframe(1, 100000000, 0, step, 0, step, 1.0, std::nullopt);
  g1.add_keyframe(2, 200000000, 0, gtsam::Pose3(), std::nullopt, {}, 1.0, std::nullopt);
  const size_t edges_before = g0.edge_records().size();
  for (const auto& [from, to] : {std::pair<KeyframeId, KeyframeId>{0, 2}, {2, 0}, {2, 2}}) {
    const auto r = g0.add_loop(from, to, gtsam::Pose3(), /*check_consistency=*/false);
    ASSERT_FALSE(r.ok()) << from << " -> " << to;
    EXPECT_NE(r.error().message.find("backend assertion"), std::string::npos) << r.error().message;
  }
  EXPECT_EQ(g0.edge_records().size(), edges_before);
  EXPECT_EQ(g1.size(), 1u);
  EXPECT_TRUE(g0.add_loop(0, 1, step, /*check_consistency=*/false).ok());  // same graph: allowed
}

// A step of 1e300 m is finite, and left the graph unsolvable for the rest of the run (audit
// 2026-12-08, ROB-05): refused as one that is not finite, and the graph goes on.
TEST(FloorGraph, AStepOfNoPlaceOnTheEarthIsRefusedAndTheGraphGoesOn) {
  FloorGraph g(0, gtsam::Pose3(), BackendConfig());
  const gtsam::Pose3 step(gtsam::Rot3(), Vector3d(1, 0, 0));
  const gtsam::Pose3 far(gtsam::Rot3(), Vector3d(1e300, 0, 0));
  ASSERT_TRUE(g.add_keyframe(0, 0, 0, gtsam::Pose3(), std::nullopt, {}, 1.0, std::nullopt).ok());
  EXPECT_FALSE(g.add_keyframe(1, 100000000, 0, far, 0, far, 1.0, std::nullopt).ok());
  ASSERT_TRUE(g.add_keyframe(2, 200000000, 0, step, 0, step, 1.0, std::nullopt).ok());
  EXPECT_FALSE(g.add_loop(0, 2, far, /*check_consistency=*/false).ok());
  EXPECT_TRUE(g.add_loop(0, 2, step, /*check_consistency=*/false).ok());
  EXPECT_NEAR(g.pose(2).x(), 1.0, 1e-3);
}

TEST(BackendGating, TransitionKeyframesAreInNoGraphAndCannotCloseLoops) {
  Backend be(BackendConfig{});
  const gtsam::Pose3 p(gtsam::Rot3(), Vector3d(0, 0, 1.2));
  ASSERT_TRUE(be.add_keyframe(kf(0, 0, p), std::nullopt, {}, std::nullopt).ok());
  ASSERT_TRUE(be.add_keyframe(kf(1, -1, p), std::nullopt, {}, std::nullopt).ok());
  EXPECT_EQ(be.floor_of(1), -1);
  EXPECT_EQ(be.floors().size(), 1u);
  EXPECT_EQ(be.floor(0).size(), 1u);  // the transition keyframe joined no graph
  EXPECT_FALSE(be.add_loop(0, 1, gtsam::Pose3()).ok());
  EXPECT_FALSE(be.add_loop(1, 1, gtsam::Pose3()).ok());
}

TEST(Backend, NewSessionIsBridgedWithAWeakFactor) {
  Backend be(BackendConfig{});
  const gtsam::Pose3 p(gtsam::Rot3(), Vector3d(0, 0, 1.2));
  ASSERT_TRUE(be.add_keyframe(kf(0, 0, p, 0), std::nullopt, {}, std::nullopt).ok());
  const gtsam::Pose3 p1 = p * gtsam::Pose3(gtsam::Rot3(), Vector3d(1, 0, 0));
  ASSERT_TRUE(be.add_keyframe(kf(1, 0, p1, 1), std::nullopt, {}, 0).ok());
  const auto edges = be.floor(0).edge_records();
  ASSERT_EQ(edges.size(), 1u);
  EXPECT_EQ(edges[0].type, "bridge");
  be.optimize_all();
  EXPECT_NEAR(be.pose_odom(1).x(), 1.0, 0.05);
}

// A new session after a blind gap: the body walked 12 m and turned 47 deg unseen while the new
// odometry starts where the old one ended. A loop back to the earlier session that measures the
// real gap passes the Mahalanobis gate (a fixed 1 m bridge refused it) and places the session.
TEST(Backend, ALoopAfterABlindGapPassesTheGate) {
  Backend be(BackendConfig{});
  const auto at = [](KeyframeId id, double t, const gtsam::Pose3& p, SessionId s) {
    KeyframeInput k = kf(id, 0, p, s);
    k.stamp = static_cast<Timestamp>(t * 1e9);
    return k;
  };
  std::vector<gtsam::Pose3> truth;
  for (int i = 0; i < 10; ++i) {  // session 0: 1 m/s along x, a keyframe a second
    truth.emplace_back(gtsam::Rot3(), Vector3d(i, 0, 1.2));
    std::optional<KeyframeId> from;
    if (i > 0) from = i - 1;
    ASSERT_TRUE(be.add_keyframe(at(i, i, truth[i], 0), from,
                                i > 0 ? truth[i - 1].between(truth[i]) : gtsam::Pose3(),
                                std::nullopt)
                    .ok());
  }
  const gtsam::Pose3 real(gtsam::Rot3::Yaw(47.0 * M_PI / 180.0), Vector3d(17.0, 9.0, 1.2));
  const gtsam::Pose3 odom(gtsam::Rot3(), Vector3d(9.13, 0, 1.2));  // where the old one ended
  ASSERT_TRUE(be.add_keyframe(at(10, 21.0, odom, 1), std::nullopt, {}, 9).ok());
  const auto edges = be.floor(0).edge_records();
  ASSERT_EQ(edges.back().type, "bridge");
  EXPECT_NEAR(edges.back().information[15], 1.0 / std::pow(1.4 * 12.0, 2), 1e-9);
  ASSERT_TRUE(be.add_loop(5, 10, truth[5].between(real)).ok());
  be.optimize_all();
  EXPECT_LT((be.pose_odom(10).translation() - real.translation()).norm(), 0.5);
}

// A session relocalized elsewhere (audit TEST-13): its keyframes to come enter the graph where the
// correction takes its odometry, turned about the map's origin, not about the keyframe's own.
TEST(Backend, ACorrectedSessionEntersWhereTheCorrectionPutsIt) {
  Backend be(BackendConfig{});
  const gtsam::Pose3 p(gtsam::Rot3(), Vector3d(0, 0, 1.2));
  ASSERT_TRUE(be.add_keyframe(kf(0, 0, p, 0), std::nullopt, {}, std::nullopt).ok());
  const gtsam::Pose3 T(gtsam::Rot3::Yaw(M_PI / 2), Vector3d(3, -2, 0));
  be.correct_session(1, T);
  const gtsam::Pose3 a(gtsam::Rot3::Yaw(0.3), Vector3d(1, 0.5, 1.2));
  const gtsam::Pose3 b = a * gtsam::Pose3(gtsam::Rot3(), Vector3d(0.5, 0, 0));
  ASSERT_TRUE(be.add_keyframe(kf(1, 0, a, 1), std::nullopt, {}, 0).ok());
  ASSERT_TRUE(be.add_keyframe(kf(2, 0, b, 1), 1, a.between(b), std::nullopt).ok());
  be.optimize_all();
  // Turned 90 deg: (1, 0.5) goes to (-0.5, 1), and then by (3, -2).
  EXPECT_NEAR(be.pose_odom(1).x(), 2.5, 1e-3);
  EXPECT_NEAR(be.pose_odom(1).y(), -1.0, 1e-3);
  EXPECT_NEAR(be.pose_odom(1).rotation().yaw(), 0.3 + M_PI / 2, 1e-3);
  EXPECT_LT((be.pose_odom(2).translation() - (T * b).translation()).norm(), 1e-3);
}

// The bridge's uncertainty follows the blind time and the speed before it; within one session (a
// floor revisited, measured by the odometry all along) it keeps the base sigmas.
TEST(Backend, TheBridgeLoosensWithTheBlindTimeOnly) {
  const auto sigma_t = [](double v, double gap, SessionId s) {
    Backend be(BackendConfig{});
    KeyframeInput a = kf(0, 0, gtsam::Pose3(), 0), b = kf(1, 0, gtsam::Pose3(), 0);
    b.T_odom_base = gtsam::Pose3(gtsam::Rot3(), Vector3d(v, 0, 0));
    a.stamp = 0;
    b.stamp = 1'000'000'000;
    KeyframeInput c = kf(2, 0, b.T_odom_base, s);
    c.stamp = b.stamp + static_cast<Timestamp>(gap * 1e9);
    EXPECT_TRUE(be.add_keyframe(a, std::nullopt, {}, std::nullopt).ok());
    EXPECT_TRUE(be.add_keyframe(b, 0, a.T_odom_base.between(b.T_odom_base), std::nullopt).ok());
    EXPECT_TRUE(be.add_keyframe(c, std::nullopt, {}, 1).ok());
    return 1.0 / std::sqrt(be.floor(0).edge_records().back().information[15]);
  };
  EXPECT_NEAR(sigma_t(3.0, 6.0, 1), 18.0, 1e-6);       // faster than walking: its own speed
  EXPECT_NEAR(sigma_t(0.0, 6.0, 1), 1.4 * 6.0, 1e-6);  // stopped: at least walking pace
  EXPECT_NEAR(sigma_t(1.0, 0.3, 1), 1.0, 1e-6);        // a short gap: the base sigma
  EXPECT_NEAR(sigma_t(1.0, 60.0, 0), 1.0, 1e-6);       // the same session: the base sigma
}

// The odometry's frame turned under a session (ADR-0279): keyframes made before and after it, given
// their floor later, lie on it where they were walked. Another session's are not touched.
TEST(Backend, TheWayWalkedIsTheSameInTheFrameTheOdometryIsMovedTo) {
  Backend be(BackendConfig{});
  const gtsam::Pose3 step(gtsam::Rot3(), Vector3d(1, 0, 0)),
      other(gtsam::Rot3(), Vector3d(9, 0, 0));
  const gtsam::Pose3 M(gtsam::Rot3::RzRyRx(0.0, 0.05, 0.5), Vector3d(4, -3, 1));
  ASSERT_TRUE(be.add_keyframe(kf(0, 0, other, 0), std::nullopt, {}, std::nullopt).ok());
  ASSERT_TRUE(be.add_keyframe(kf(1, 0, gtsam::Pose3(), 1), std::nullopt, {}, 0).ok());
  ASSERT_TRUE(
      be.add_keyframe(kf(2, kUnassignedFloor, step, 1), std::nullopt, {}, std::nullopt).ok());
  be.odometry_moved(1, M);
  ASSERT_TRUE(
      be.add_keyframe(kf(3, kUnassignedFloor, M * step * step, 1), std::nullopt, {}, std::nullopt)
          .ok());
  ASSERT_TRUE(be.promote_to_floor({2, 3}, 0, 1, true).ok());
  EXPECT_TRUE(be.floor(0).pose(1).between(be.floor(0).pose(3)).equals(step * step, 1e-3));
  EXPECT_TRUE(be.keyframe(0).T_odom_base.equals(other, 1e-12));
}

// Only the time the odometry was blind loosens a bridge (ADR-0086). A session restarted where the
// odometry was (an elevator ride: it tracks the cabin, only the height is not its) is not blind,
// however long it spent on another floor before coming back: a recorded robot rode up, drove 470 s
// and rode down, and a bridge loosened by those 527 s let a loop 100 degrees off turn the whole
// return. A tracking loss counts its own blind time, and the sessions in between add up; a session
// the backend was not told about counts the whole time between the keyframes, as before.
TEST(Backend, OnlyTheBlindTimeOfTheSessionsInBetweenLoosensTheBridge) {
  const auto sigmas = [](const std::vector<std::pair<SessionId, double>>& declared) {
    Backend be(BackendConfig{});
    for (const auto& [s, blind] : declared) be.start_session(s, blind);
    KeyframeInput a = kf(0, 0, gtsam::Pose3(), 0), b = kf(1, 0, gtsam::Pose3(), 0);
    b.T_odom_base = gtsam::Pose3(gtsam::Rot3(), Vector3d(1, 0, 0));
    a.stamp = 0;
    b.stamp = 1'000'000'000;
    KeyframeInput c = kf(2, 0, b.T_odom_base, 2);  // back after 527 s, two sessions later
    c.stamp = b.stamp + 527'000'000'000LL;
    EXPECT_TRUE(be.add_keyframe(a, std::nullopt, {}, std::nullopt).ok());
    EXPECT_TRUE(be.add_keyframe(b, 0, a.T_odom_base.between(b.T_odom_base), std::nullopt).ok());
    EXPECT_TRUE(be.add_keyframe(c, std::nullopt, {}, 1).ok());
    const std::vector<double> info = be.floor(0).edge_records().back().information;
    return std::make_pair(1.0 / std::sqrt(info[0]), 1.0 / std::sqrt(info[15]));
  };
  const auto rides = sigmas({{1, 0.0}, {2, 0.0}});  // up and down, followed all along
  EXPECT_NEAR(rides.first, 0.2, 1e-6);
  EXPECT_NEAR(rides.second, 1.0, 1e-6);
  const auto lost = sigmas({{1, 0.0}, {2, 6.0}});  // the ride down, then 6 s lost
  EXPECT_NEAR(lost.first, 0.3 * 6.0, 1e-6);
  EXPECT_NEAR(lost.second, 1.4 * 6.0, 1e-6);
  const auto both = sigmas({{1, 4.0}, {2, 6.0}});  // two losses: their blind times add up
  EXPECT_NEAR(both.second, 1.4 * 10.0, 1e-6);
  const auto unknown = sigmas({{2, 0.0}});  // session 1 not declared: the whole time
  EXPECT_NEAR(unknown.first, M_PI, 1e-6);
  EXPECT_NEAR(unknown.second, 1.4 * 527.0, 1e-6);
}

// A floor reached again after the odometry went a long way on another one (ADR-0093): a robot
// rode up from the elevator of floor 0, drove 390 m on floor 1 and rode down, and its odometry put
// it 20 m from that elevator. The bridge back loosens across the floor with the distance, so a
// loop at the elevator passes the gate and places the arrival; its heading and height keep their
// sigmas, and a loop 100 deg off is refused as before (ADR-0086).
TEST(Backend, AFloorReachedAgainAfterALongWayLoosensTheBridgeAcrossTheFloorOnly) {
  const auto build = [](double drift) {
    BackendConfig cfg;
    cfg.bridge_drift = drift;
    auto be = std::make_unique<Backend>(cfg);
    be->start_session(1, 0.0);  // the rides: restarts the odometry followed
    be->start_session(2, 0.0);
    EXPECT_TRUE(be->add_keyframe(kf(0, 0, gtsam::Pose3(), 0), std::nullopt, {}, std::nullopt).ok());
    for (KeyframeId i = 1; i <= 40; ++i) {  // floor 1: 39 steps of 10 m
      const gtsam::Pose3 p(gtsam::Rot3(), Vector3d(10.0 * (i - 1), 0, 3.0));
      const gtsam::Pose3 prev(gtsam::Rot3(), Vector3d(10.0 * (i - 2), 0, 3.0));
      std::optional<KeyframeId> from;
      if (i > 1) from = i - 1;
      EXPECT_TRUE(be->add_keyframe(kf(i, 1, p, 1), from, prev.between(p), std::nullopt).ok());
    }
    const gtsam::Pose3 drifted(gtsam::Rot3(), Vector3d(20.0, 5.0, 0.0));
    EXPECT_TRUE(be->add_keyframe(kf(41, 0, drifted, 2), std::nullopt, {}, 0).ok());
    return be;
  };
  auto be = build(BackendConfig{}.bridge_drift);
  const std::vector<double> info = be->floor(0).edge_records().back().information;
  ASSERT_EQ(be->floor(0).edge_records().back().type, "bridge");
  const double xy = BackendConfig{}.bridge_drift * 390.0;
  EXPECT_NEAR(1.0 / std::sqrt(info[15]), xy, 1e-6);   // x
  EXPECT_NEAR(1.0 / std::sqrt(info[18]), xy, 1e-6);   // y
  EXPECT_NEAR(1.0 / std::sqrt(info[20]), 1.0, 1e-6);  // height: the base sigma
  EXPECT_NEAR(1.0 / std::sqrt(info[11]), 0.2, 1e-6);  // heading: the base sigma
  const gtsam::Pose3 off(gtsam::Rot3::Yaw(100.0 * M_PI / 180.0), Vector3d(0, 0, 0));
  EXPECT_FALSE(be->add_loop(0, 41, off).ok());
  ASSERT_TRUE(be->add_loop(0, 41, gtsam::Pose3()).ok());
  be->optimize_all();
  EXPECT_LT(be->pose_odom(41).translation().norm(), 0.5);
  // A bridge that ignores the distance holds the arrival 20 m away: the right loop is refused.
  EXPECT_FALSE(build(0.0)->add_loop(0, 41, gtsam::Pose3()).ok());
}

// The barometer and the gravity prior are wired into the floor graph with the right sign: with an
// uncertain (degraded) odometry step, the optimized height follows the barometric height difference
// and the optimized attitude follows the measured up direction. A sign error or a missing factor
// fails these (audit AUD-009..011).
TEST(Backend, BarometricHeightDifferenceSetsTheHeightWhenTheOdometryIsUncertain) {
  BackendConfig cfg;  // odometry 0.02 m (x10 when degraded = 0.2 m), barometer 0.10 m
  Backend b(cfg);
  KeyframeInput a = kf(0, 0, gtsam::Pose3(gtsam::Rot3(), Vector3d(0, 0, 0)));
  a.baro_height = 10.0;
  ASSERT_TRUE(b.add_keyframe(a, std::nullopt, gtsam::Pose3(), std::nullopt).ok());
  // The odometry says the robot moved 1 m forward on the level; the barometer says it went 1 m up.
  const gtsam::Pose3 step(gtsam::Rot3(), Vector3d(1, 0, 0));
  KeyframeInput c = kf(1, 0, step);
  c.tracking = TrackingState::Degraded;
  c.baro_height = 11.0;
  ASSERT_TRUE(b.add_keyframe(c, KeyframeId{0}, step, std::nullopt).ok());
  b.optimize_all();
  const double dz = b.pose_odom(1).z() - b.pose_odom(0).z();
  // Information-weighted: 1 m x (1/0.1^2) / (1/0.1^2 + 1/0.2^2) = 0.8 m.
  EXPECT_NEAR(dz, 0.8, 0.05);
  // A keyframe without a barometric height gets no barometric factor: the odometry alone sets its
  // height.
  Backend nb(cfg);
  KeyframeInput a2 = a, c2 = c;
  c2.baro_height.reset();
  ASSERT_TRUE(nb.add_keyframe(a2, std::nullopt, gtsam::Pose3(), std::nullopt).ok());
  ASSERT_TRUE(nb.add_keyframe(c2, KeyframeId{0}, step, std::nullopt).ok());
  nb.optimize_all();
  EXPECT_NEAR(nb.pose_odom(1).z() - nb.pose_odom(0).z(), 0.0, 1e-6);
}

TEST(Backend, GravityPriorLevelsAKeyframeTheOdometryTilted) {
  BackendConfig cfg;  // odometry 0.004 rad (x10 when degraded = 0.04 rad), gravity 0.02 rad
  Backend b(cfg);
  ASSERT_TRUE(
      b.add_keyframe(kf(0, 0, gtsam::Pose3()), std::nullopt, gtsam::Pose3(), std::nullopt).ok());
  // The odometry says the robot rolled 0.1 rad; the IMU, quasi-static, says it is level.
  const gtsam::Pose3 step(gtsam::Rot3::Roll(0.1), Vector3d(1, 0, 0));
  KeyframeInput c = kf(1, 0, step);
  c.tracking = TrackingState::Degraded;
  c.up_body = Vector3d(0, 0, 1);
  ASSERT_TRUE(b.add_keyframe(c, KeyframeId{0}, step, std::nullopt).ok());
  b.optimize_all();
  const double roll = b.pose_odom(1).rotation().roll();
  // Information-weighted: 0.1 x (1/0.04^2) / (1/0.04^2 + 1/0.02^2) = 0.02 rad.
  EXPECT_NEAR(roll, 0.02, 0.01);
  // The same with the up direction of a body rolled by 0.1 rad: the odometry is confirmed, not
  // pulled.
  Backend t(cfg);
  ASSERT_TRUE(
      t.add_keyframe(kf(0, 0, gtsam::Pose3()), std::nullopt, gtsam::Pose3(), std::nullopt).ok());
  KeyframeInput d = c;
  d.up_body = gtsam::Rot3::Roll(0.1).unrotate(gtsam::Point3(0, 0, 1));
  ASSERT_TRUE(t.add_keyframe(d, KeyframeId{0}, step, std::nullopt).ok());
  t.optimize_all();
  EXPECT_NEAR(t.pose_odom(1).rotation().roll(), 0.1, 1e-3);
}

namespace {

/// A straight chain of 25 keyframes 1 m apart with exact odometry, closed from the first to the
/// last by a loop that reads the distance `error` m too long (no consistency check: the kernel
/// alone is under test). Returns how far the last keyframe moved along the chain.
double shift_from_a_loop(double error) {
  const BackendConfig cfg;
  FloorGraph g(0, gtsam::Pose3(), cfg);
  const gtsam::Pose3 step(gtsam::Rot3(), Vector3d(1, 0, 0));
  gtsam::Pose3 p;
  g.add_keyframe(0, 0, 0, p, std::nullopt, {}, 1.0, std::nullopt);
  constexpr int kLast = 24;
  for (int i = 1; i <= kLast; ++i) {
    p = p * step;
    g.add_keyframe(i, i * 100'000'000LL, 0, p, i - 1, step, 1.0, std::nullopt);
  }
  const gtsam::Pose3 loop(gtsam::Rot3(), Vector3d(kLast + error, 0, 0));
  EXPECT_TRUE(g.add_loop(0, kLast, loop, /*check_consistency=*/false).ok());
  return g.pose(kLast).x() - g.pose(0).x() - kLast;
}

}  // namespace

// A loop weighs against the odometry by their covariances: 24 steps of 0.02 m against one loop of
// 0.05 m put a small error 24*0.02^2 / (24*0.02^2 + 0.05^2) = 0.79 of the way to the loop (a loop
// ten times tighter would put it 0.997 of the way). Small: well inside the kernel's quadratic zone.
TEST(Backend, ASmallLoopErrorIsSharedByTheCovariances) {
  constexpr double e = 0.01;
  const double expected = 24 * 0.02 * 0.02 / (24 * 0.02 * 0.02 + 0.05 * 0.05) * e;
  EXPECT_NEAR(shift_from_a_loop(e), expected, 0.03 * expected);
}

// A gross loop error (a wrong registration the checks let through) is held back by the Cauchy
// kernel: by least squares it would move the chain 0.79 of it.
TEST(Backend, ARobustKernelHoldsBackAGrossLoopError) {
  constexpr double e = 0.5;
  const double moved = shift_from_a_loop(e);
  EXPECT_GT(moved, 0.0);
  EXPECT_LT(moved, 0.1 * e) << "least squares would move it " << 0.79 * e;
}

// Re-audit PERF-03 (ADR-0200): each update takes the poses it changed, not the whole floor. They
// are ISAM2's to the last bit: along a chain, after loops that move and linearize again most of it,
// after an update refused and undone, and after a batch optimization.
TEST(FloorGraphBatch, ThePosesKeptAreTheSolversWhateverEachUpdateChanged) {
  FloorGraph g{0, gtsam::Pose3(), BackendConfig()};
  const auto truth = square_truth(12);
  std::mt19937 rng(11);
  std::normal_distribution<double> n(0, 0.03);
  const auto same = [&] {
    const auto solver = g.solver_poses();
    ASSERT_EQ(solver.size(), g.size());
    for (const auto& [id, p] : solver) ASSERT_TRUE(g.pose(id).equals(p, 0.0)) << id;
  };
  gtsam::Pose3 odom = truth[0];
  for (size_t i = 0; i < truth.size(); ++i) {
    const auto id = static_cast<KeyframeId>(i);
    SCOPED_TRACE(id);
    const gtsam::Pose3 rel =
        i ? truth[i - 1].between(truth[i]) *
                gtsam::Pose3(gtsam::Rot3::Yaw(n(rng)), Vector3d(n(rng), n(rng), 0))
          : gtsam::Pose3();
    if (i) odom = odom * rel;
    const std::optional<KeyframeId> from = i ? std::optional<KeyframeId>(id - 1) : std::nullopt;
    ASSERT_TRUE(g.add_keyframe(id, static_cast<Timestamp>(i) * 100'000'000, 0, odom, from, rel, 1.0,
                               std::nullopt)
                    .ok());
    ASSERT_NO_FATAL_FAILURE(same());
    if (i % 3 == 0) {
      ASSERT_TRUE(g.add_gravity(id, truth[i].rotation().unrotate(Vector3d(0, 0, 1)), 0.01).ok());
      ASSERT_NO_FATAL_FAILURE(same());
    }
    if (i % 13 == 12) {
      ASSERT_TRUE(g.add_loop(id / 3, id, truth[i / 3].between(truth[i]), false).ok());
      ASSERT_NO_FATAL_FAILURE(same());
    }
    if (i == 30) {
      const double nan = std::numeric_limits<double>::quiet_NaN();
      ASSERT_FALSE(g.add_loop(3, id, gtsam::Pose3(gtsam::Rot3(), Vector3d(nan, 0, 0)), false).ok());
      ASSERT_EQ(g.size(), i + 1);
    }
    if (i == 40) {
      ASSERT_TRUE(g.optimize_batch().ok());
      ASSERT_NO_FATAL_FAILURE(same());
    }
  }
}

// A map saved during the run optimizes its floors on a copy (ADR-0101): batch_poses gives the poses
// the batch optimization gives, and the graph stays as it was.
TEST(FloorGraphBatch, BatchPosesAreTheBatchOptimizationsAndLeaveTheGraphAsItWas) {
  BackendConfig cfg;
  FloorGraph g{0, gtsam::Pose3(), cfg};
  const auto truth = square_truth(8);
  std::mt19937 rng(7);
  std::normal_distribution<double> n(0, 0.01);
  gtsam::Pose3 odom = truth[0];
  for (size_t i = 0; i < truth.size(); ++i) {
    const gtsam::Pose3 rel =
        i ? truth[i - 1].between(truth[i]) *
                gtsam::Pose3(gtsam::Rot3::Yaw(n(rng)), Vector3d(n(rng), n(rng), 0))
          : gtsam::Pose3();
    if (i) odom = odom * rel;
    std::optional<KeyframeId> from;
    if (i) from = static_cast<KeyframeId>(i - 1);
    ASSERT_TRUE(g.add_keyframe(static_cast<KeyframeId>(i), static_cast<Timestamp>(i) * 100000000, 0,
                               odom, from, rel, 1.0, std::nullopt));
  }
  const auto last = static_cast<KeyframeId>(truth.size() - 1);
  ASSERT_TRUE(g.add_loop(0, last, truth[0].between(truth.back()), /*check_consistency=*/false));

  std::map<KeyframeId, gtsam::Pose3> live;
  for (KeyframeId id : g.keyframe_ids()) live[id] = g.pose(id);
  const auto batch = g.batch_poses();
  ASSERT_EQ(batch.size(), live.size());
  for (KeyframeId id : g.keyframe_ids()) EXPECT_TRUE(g.pose(id).equals(live[id], 0.0)) << id;

  ASSERT_TRUE(g.optimize_batch());
  for (KeyframeId id : g.keyframe_ids()) EXPECT_TRUE(g.pose(id).equals(batch.at(id), 0.0)) << id;
}

// The loop gate's joint covariance of two poses comes from iSAM2's Bayes tree (audit PERF-01: the
// whole graph's marginals, computed again for every candidate, took 41 ms at 8000 keyframes): the
// same covariance as the whole graph's marginals.
TEST(FloorGraphCovariance, TheJointOfTwoPosesIsTheWholeGraphsMarginal) {
  BackendConfig cfg;
  const auto truth = square_truth(30);
  FloorGraph g(0, gtsam::Pose3(), cfg);
  gtsam::NonlinearFactorGraph ref;
  gtsam::Values values;
  auto diag = [](double r, double t) {
    return gtsam::noiseModel::Diagonal::Sigmas((gtsam::Vector(6) << r, r, r, t, t, t).finished());
  };
  auto k = [](KeyframeId id) { return gtsam::Symbol('k', id); };
  for (size_t i = 0; i < truth.size(); ++i) {
    const auto id = static_cast<KeyframeId>(i);
    const std::optional<KeyframeId> from = i ? std::optional<KeyframeId>(id - 1) : std::nullopt;
    const gtsam::Pose3 rel = i ? truth[i - 1].between(truth[i]) : gtsam::Pose3();
    ASSERT_TRUE(g.add_keyframe(id, static_cast<Timestamp>(i) * 100'000'000, 0, truth[i], from, rel,
                               1.0, std::nullopt)
                    .ok());
    values.insert(k(id), truth[i]);
    if (i == 0)
      ref.add(gtsam::PriorFactor<gtsam::Pose3>(k(0), truth[0], diag(1e-4, 1e-4)));
    else
      ref.add(gtsam::BetweenFactor<gtsam::Pose3>(k(id - 1), k(id), rel,
                                                 diag(cfg.odom_sigma_rot, cfg.odom_sigma_trans)));
  }
  const auto last = static_cast<KeyframeId>(truth.size() - 1);
  const gtsam::Pose3 loop = truth[2].between(truth[last]);
  ASSERT_TRUE(g.add_loop(2, last, loop, false).ok());
  ref.add(gtsam::BetweenFactor<gtsam::Pose3>(
      k(2), k(last), loop,
      gtsam::noiseModel::Robust::Create(
          gtsam::noiseModel::mEstimator::Cauchy::Create(cfg.loop_cauchy_k),
          diag(cfg.loop_sigma_rot, cfg.loop_sigma_trans))));
  const gtsam::Marginals marginals(ref, values);
  for (const auto& [a, b] : std::vector<std::pair<KeyframeId, KeyframeId>>{
           {2, last}, {10, 60}, {60, 10}, {0, 5}, {70, 71}, {last, 1}}) {
    SCOPED_TRACE(std::to_string(a) + " " + std::to_string(b));
    // By blocks: JointMarginal::fullMatrix is in the keys' sorted order.
    const gtsam::JointMarginal j = marginals.jointMarginalCovariance(gtsam::KeyVector{k(a), k(b)});
    gtsam::Matrix want(12, 12);
    want << j(k(a), k(a)), j(k(a), k(b)), j(k(b), k(a)), j(k(b), k(b));
    const gtsam::Matrix got = g.joint_covariance(a, b);
    ASSERT_EQ(got.rows(), 12);
    EXPECT_LT((got - want).norm(), 1e-6 * want.norm());
    // The exact path, for the GATE measurement (CIERRE-04): the whole graph's marginals.
    const gtsam::Matrix exact = g.joint_covariance(a, b, /*exact=*/true);
    EXPECT_LT((exact - want).norm(), 1e-6 * want.norm());
    const gtsam::Pose3 rel = truth[a].between(truth[b]) * gtsam::Pose3(gtsam::Rot3(), {0.1, 0, 0});
    EXPECT_NEAR(g.loop_mahalanobis2(a, b, rel, /*exact=*/true), g.loop_mahalanobis2(a, b, rel),
                1e-6 * g.loop_mahalanobis2(a, b, rel));
  }
}

namespace {

/// A straight road of 600 m, a keyframe every 2 m and 1 s, along which the odometry loses 15 % of
/// the way between 200 and 400 m (weakly observed there, and said so), with a fix every 5 s.
/// `error`: the receiver's at each fix. The keyframes' places at the end, and the truth's.
struct Road {
  FloorGraph graph{0, gtsam::Pose3(), BackendConfig{}};
  double worst = 0.0;  ///< m, the worst place, against the truth
  Road(double sigma, const std::function<Vector3d(int)>& error) {
    const gtsam::Pose3 G(gtsam::Rot3::Yaw(0.7), Vector3d(300, -120, 40));
    const Vector3d antenna(0.4, 0.0, 1.5);
    gtsam::Pose3 odom;
    for (int k = 0; k <= 300; ++k) {
      const bool weak = k > 100 && k <= 200;
      const gtsam::Pose3 step(gtsam::Rot3(), Vector3d(weak ? 1.7 : 2.0, 0, 0));
      if (k > 0) odom = odom * step;
      EXPECT_TRUE(graph
                      .add_keyframe(static_cast<KeyframeId>(k), k * 1'000'000'000LL, 0,
                                    k > 0 ? graph.pose(static_cast<KeyframeId>(k - 1)) * step
                                          : gtsam::Pose3(),
                                    k > 0 ? std::optional<KeyframeId>(k - 1) : std::nullopt, step,
                                    weak ? 10.0 : 1.0, std::nullopt)
                      .ok());
      if (k % 5 != 0) continue;
      const Vector3d at = G.transformFrom(gtsam::Point3(Vector3d(2.0 * k, 0, 0) + antenna));
      EXPECT_TRUE(
          graph.add_gnss(static_cast<KeyframeId>(k), antenna, at + error(k), sigma, 2.0 * sigma)
              .ok());
    }
    for (int k = 0; k <= 300; ++k)
      worst = std::max(
          worst,
          (graph.pose(static_cast<KeyframeId>(k)).translation() - Vector3d(2.0 * k, 0, 0)).norm());
  }
};

}  // namespace

// The odometry comes 30 m short where the road looks the same all along: a receiver good to half
// a metre gives the map most of its length back (ADR-0230).
TEST(FloorGraph, GnssFixesHoldTheMapWhereTheOdometryDrifts) {
  std::mt19937 rng(3);
  std::normal_distribution<double> n(0, 0.3);
  const Road none(1000.0, [](int) { return Vector3d::Zero().eval(); });  // too poor to be of use
  EXPECT_NEAR(none.worst, 30.0, 0.5);
  EXPECT_FALSE(none.graph.T_enu_floor());
  const Road held(0.5, [&](int) { return Vector3d(n(rng), n(rng), n(rng)); });
  ASSERT_TRUE(held.graph.T_enu_floor());
  EXPECT_LT(held.worst, 8.0);
  EXPECT_NEAR(held.graph.T_enu_floor()->rotation().yaw(), 0.7, 0.01);
  // Its factors stay in the graph: solved again as a whole, the map is the same.
  const auto again = held.graph.batch_poses();
  EXPECT_LT((again.at(300).translation() - Vector3d(600, 0, 0)).norm(), 8.0);
}

// A road whose LiDAR sees half of each step for 200 m and says it doubts it: the fixes make the
// road longer there. They bent it, in plan and in height, while a doubted step's turn was as loose
// as its length (ADR-0230).
TEST(Backend, AFixMakesADoubtedStretchLongerAndDoesNotBendIt) {
  const auto worst = [](bool holds) {
    BackendConfig cfg;
    cfg.gnss_holds = holds;
    Backend be(cfg);
    double off = 0.0;
    gtsam::Pose3 odom, truth;
    const gtsam::Rot3 turn = gtsam::Rot3::Yaw(0.01);  // a wide bend, as a motorway's
    for (KeyframeId i = 0; i <= 300; ++i) {
      const bool doubted = i > 100 && i <= 200;
      const gtsam::Pose3 seen(turn, gtsam::Point3(doubted ? 1.0 : 2.0, 0, 0));
      KeyframeInput kf;
      if (i > 0) {
        odom = odom * seen;
        truth = truth * gtsam::Pose3(turn, gtsam::Point3(2, 0, 0));
      }
      kf.id = i;
      kf.stamp = static_cast<Timestamp>(i) * 200'000'000;
      kf.floor = 0;
      kf.T_odom_base = odom;
      if (doubted) kf.tracking = TrackingState::Degraded;
      const auto r = i > 0 ? be.add_keyframe(kf, i - 1, seen, {}) : be.add_keyframe(kf, {}, {}, {});
      EXPECT_TRUE(r);
      if (i % 10 == 0)
        be.add_gnss(i, Vector3d(0, 0, 1.5), truth * gtsam::Point3(0, 0, 1.5), 0.5, 1);
    }
    gtsam::Pose3 at;
    for (KeyframeId i = 0; i <= 300; ++i) {
      const gtsam::Point3 d = be.floor(0).pose(i).translation() - at.translation();
      off = std::max(off, d.norm());
      at = at * gtsam::Pose3(turn, gtsam::Point3(2, 0, 0));
    }
    return off;
  };
  const double held = worst(true), bent = worst(false);
  EXPECT_LT(held, 10.0);
  EXPECT_GT(bent, 50.0);
}

// A fix reflected on a wall, 60 m off whatever the receiver says, does not bend the map; nor does a
// receiver that says it is poor, where the odometry is sure of itself.
TEST(FloorGraph, AFixFarOffOrPoorDoesNotBendTheMap) {
  const Road held(0.5, [](int k) {
    return k == 60 || k == 70 || k == 250 ? Vector3d(0, 60, 0) : Vector3d(0, 0, 0);
  });
  EXPECT_LT(held.worst, 8.0);
  FloorGraph g(0, gtsam::Pose3(), BackendConfig{});
  std::mt19937 rng(4);
  std::normal_distribution<double> n(0, 4.0);
  for (KeyframeId k = 0; k < 200; ++k) {
    const gtsam::Pose3 step(gtsam::Rot3(), Vector3d(1, 0, 0));
    ASSERT_TRUE(g.add_keyframe(k, static_cast<Timestamp>(k) * 1'000'000'000LL, 0,
                               gtsam::Pose3(gtsam::Rot3(), Vector3d(static_cast<double>(k), 0, 0)),
                               k > 0 ? std::optional<KeyframeId>(k - 1) : std::nullopt, step, 1.0,
                               std::nullopt)
                    .ok());
    if (k % 5 == 0) {
      ASSERT_TRUE(g.add_gnss(k, Vector3d::Zero(),
                             Vector3d(static_cast<double>(k) + n(rng), n(rng), n(rng)), 20.0, 40.0)
                      .ok());
    }
  }
  ASSERT_TRUE(g.T_enu_floor());
  EXPECT_LT((g.pose(199).translation() - Vector3d(199, 0, 0)).norm(), 0.3);
  EXPECT_FALSE(g.add_gnss(3, Vector3d::Zero(), Vector3d(NAN, 0, 0), 1.0, 1.0).ok());
  EXPECT_FALSE(g.add_gnss(3, Vector3d::Zero(), Vector3d::Zero(), 0.0, 1.0).ok());
}

TEST(FloorGraph, TheGnssFactorsJacobiansAreItsSlopes) {
  const GnssFactor f(1, 2, gtsam::Point3(0.4, -0.2, 1.5), gtsam::Point3(3, 4, 5),
                     gtsam::noiseModel::Unit::Create(3));
  gtsam::Values at;
  at.insert(1, gtsam::Pose3(gtsam::Rot3::RzRyRx(0.02, -0.01, 2.0), gtsam::Point3(30, -7, 2)));
  at.insert(2, gtsam::Pose3(gtsam::Rot3::RzRyRx(0.1, 0.2, -1.0), gtsam::Point3(12, 5, -1)));
  const auto linear = f.linearize(at);
  const auto* jacobian = dynamic_cast<const gtsam::JacobianFactor*>(linear.get());
  ASSERT_TRUE(jacobian);
  constexpr double kStep = 1e-6;
  for (const gtsam::Key key : {gtsam::Key{1}, gtsam::Key{2}})
    for (int i = 0; i < 6; ++i) {
      gtsam::VectorValues d = at.zeroVectors();
      d.at(key)(i) = kStep;
      const gtsam::Vector slope =
          (f.unwhitenedError(at.retract(d)) - f.unwhitenedError(at)) / kStep;
      EXPECT_LT((slope - jacobian->getA(jacobian->find(key)).col(i)).norm(), 1e-4)
          << key << " " << i;
    }
}
