// Geometric degeneracy of the LiDAR odometry (ADR-0103): directions the scans do not observe.
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <iostream>
#include <memory>
#include <optional>
#include <random>
#include <string>
#include <utility>
#include <vector>

#include "ray_world.hpp"
#include "strataslam/backend/backend.hpp"
#include "strataslam/frontend/lidar_frontend.hpp"
#include "strataslam/pipeline/slam_system.hpp"

using namespace strataslam;
using Eigen::Vector3d;
using Eigen::Vector3f;
using strataslam::test::RayWorld;

namespace {

/// Drives `fe` through `w`: along the corridor at `speed` m/s (or turning in place at `rate` rad/s)
/// for `seconds`, 10 scans a second, with the robot's odometry (perfect) when `wheels`, and the
/// gyroscope's turn when `gyro`. Returns per scan: the truth and the result.
struct Drive {
  double speed = 0, rate = 0, seconds = 30;
  bool wheels = false, gyro = false;
  double wheel_scale = 1.0;  ///< the wheels' distance over the true one
};
std::vector<std::pair<gtsam::Pose3, FrontendResult>> drive(RayWorld& w, const Drive& d) {
  LidarFrontendConfig cfg;
  cfg.max_range = w.range;
  cfg.deskew = false;
  LidarFrontend fe(cfg);
  std::vector<std::pair<gtsam::Pose3, FrontendResult>> out;
  const int n = static_cast<int>(d.seconds * 10);
  for (int k = 0; k <= n; ++k) {
    const double t = 0.1 * k;
    const gtsam::Pose3 T(gtsam::Rot3::Yaw(d.rate * t), gtsam::Point3(d.speed * t, 0, 0));
    LidarScan s = w.scan(T, 1'000'000'000LL + k * 100'000'000LL);
    SensorFrame f;
    f.stamp = s.stamp;
    f.lidar = &s;
    OdomMeasurement odom;
    odom.stamp = s.stamp;
    odom.pose = gtsam::Pose3(T.rotation(), d.wheel_scale * T.translation());
    if (d.wheels) f.odom = &odom;
    std::optional<gtsam::Rot3> turn;
    if (d.gyro && k > 0) turn = gtsam::Rot3::Yaw(d.rate * 0.1);
    f.gyro_delta = turn;
    out.emplace_back(T, fe.process(f));
  }
  return out;
}

}  // namespace

// A featureless corridor longer than the LiDAR's range (audit MAT-01): once its end wall is out of
// range, nothing in the scans observes the motion along it, and the registration froze at 12.8 m
// while the robot drove on to 30 m, with a "valid" pose; with the robot's odometry as its prior
// too, below 1.25 m/s (its veto was 0.1 m + 20 % of the step). Along the unobserved axis the wheels
// now carry it: within 2 % of the distance, below that speed and above it.
TEST(LidarDegeneracy, AlongAFeaturelessCorridorTheWheelsCarryTheUnobservedAxis) {
  for (const double speed : {1.0, 1.5}) {  // below the old veto's 1.25 m/s and above it
    RayWorld w;
    Drive d;
    d.speed = speed;
    d.seconds = 20.0 / speed;  // 20 m: 7 past the end wall's range
    d.wheels = true;
    const auto run = drive(w, d);
    double worst = 0;
    for (const auto& [truth, r] : run) {
      ASSERT_TRUE(r.valid);
      worst = std::max(worst, (r.T_odom_base.translation() - truth.translation()).norm());
    }
    EXPECT_LT(worst, 0.02 * speed * d.seconds) << speed << " m/s";
    EXPECT_LT(run.back().second.quality.translation_facing, 20);  // it was unobserved
  }
}

// The same corridor seen by a sparse LiDAR (16 rings, 50 m: re-audit C1): where a ring meets the
// floor and the walls, the normals of its scattered points turn along the corridor, and the scan
// seemed to face its axis, which the registration then held: the pose froze while the robot drove
// on 60 m, wheels or not. What the scan observes is now judged against the map's surfaces, and the
// wheels carry the axis: within 2 % of the distance.
TEST(LidarDegeneracy, ASparseLidarsCorridorIsCarriedByTheWheels) {
  RayWorld w;
  w.rings = 16;
  w.azimuths = 1024;
  w.range = 50;
  w.ceiling_z = 1.6;
  w.end_back = -20;  // out of range after 30 m
  Drive d;
  d.speed = 1.0;
  d.seconds = 60;
  d.wheels = true;
  const auto run = drive(w, d);
  double worst = 0;
  for (const auto& [truth, r] : run) {
    ASSERT_TRUE(r.valid);
    worst = std::max(worst, (r.T_odom_base.translation() - truth.translation()).norm());
  }
  EXPECT_LT(worst, 0.02 * d.speed * d.seconds);
  EXPECT_LT(run.back().second.quality.translation_facing, 20);  // it was unobserved
}

// Without the wheels nothing carries the corridor's axis but the constant velocity: a second of it,
// then the loss is declared (no pose) instead of a frozen pose given as valid. It stays declared:
// the restart waits for a scan that observes every direction.
TEST(LidarDegeneracy, AlongAFeaturelessCorridorWithoutWheelsTheLossIsDeclared) {
  RayWorld w;
  Drive d;
  d.speed = 1.0;
  d.seconds = 20;
  const auto run = drive(w, d);
  bool lost = false;
  for (const auto& [truth, r] : run) {
    if (r.valid) {
      EXPECT_FALSE(lost) << "a pose after the loss, at " << truth.x() << " m";
      EXPECT_LT((r.T_odom_base.translation() - truth.translation()).norm(), 1.0) << truth.x();
    } else {
      lost = true;
      EXPECT_EQ(r.quality.state, TrackingState::Lost);
    }
  }
  EXPECT_TRUE(lost);
}

// The sparse LiDAR's corridor without wheels (re-audit MAT-14: only the 15 m one was tried): the
// scans do not tell how far the robot went (a known limitation, ADR-0175), and a pose that is over
// a metre off is never given as a good one.
TEST(LidarDegeneracy, ASparseLidarsCorridorWithoutWheelsIsNeverCalledGood) {
  RayWorld w;
  w.rings = 16;
  w.azimuths = 1024;
  w.range = 50;
  w.ceiling_z = 1.6;
  w.end_back = -20;
  Drive d;
  d.speed = 1.0;
  d.seconds = 60;
  size_t off = 0;
  for (const auto& [truth, r] : drive(w, d)) {
    if (r.valid && (r.T_odom_base.translation() - truth.translation()).norm() < 1.0) continue;
    ++off;
    EXPECT_NE(r.quality.state, TrackingState::Good) << truth.x();
  }
  EXPECT_GT(off, 0u);
}

// Pillars along the corridor every 6 m: the scans observe its axis, and the registration, not the
// prediction, gives the motion (the robot is not even told how fast it goes).
TEST(LidarDegeneracy, PillarsInViewKeepTheCorridorObserved) {
  RayWorld w;
  for (double px = 0; px < 40; px += 6) w.boxes.push_back({{px, 0.6, -1}, {px + 0.4, 1.0, 1.5}});
  Drive d;
  d.speed = 1.0;
  d.seconds = 20;
  const auto run = drive(w, d);
  double worst = 0;
  for (const auto& [truth, r] : run) {
    ASSERT_TRUE(r.valid);
    EXPECT_GE(r.quality.translation_facing, 20);
    worst = std::max(worst, (r.T_odom_base.translation() - truth.translation()).norm());
  }
  EXPECT_LT(worst, 0.3);
}

// Pillars in view and wheels that read 10 % long: against the map, as without the wheels, the
// scans observe the corridor's axis, and the registration corrects the wheels.
TEST(LidarDegeneracy, PillarsInViewCorrectWheelsThatReadLong) {
  RayWorld w;
  for (double px = 0; px < 40; px += 6) w.boxes.push_back({{px, 0.6, -1}, {px + 0.4, 1.0, 1.5}});
  Drive d;
  d.speed = 1.0;
  d.seconds = 20;
  d.wheels = true;
  d.wheel_scale = 1.1;
  const auto run = drive(w, d);
  double worst = 0;
  for (const auto& [truth, r] : run) {
    ASSERT_TRUE(r.valid);
    worst = std::max(worst, (r.T_odom_base.translation() - truth.translation()).norm());
  }
  EXPECT_LT(worst, 0.3);  // the wheels alone: 2 m
  EXPECT_GE(run.back().second.quality.translation_facing, 20);
}

// A round room (audit MAT-06): turning in place, the turn moves every point along its surface and
// no scan observes it; the registration held the heading while the robot turned 860 deg. With the
// gyroscope the turn is its; without, the loss is declared.
TEST(LidarDegeneracy, InARoundRoomTheTurnIsTheGyroscopesOrTheLossIsDeclared) {
  {
    RayWorld w;
    w.round = true;
    Drive d;
    d.rate = 0.5;
    d.seconds = 10;
    d.gyro = true;
    const auto run = drive(w, d);
    for (const auto& [truth, r] : run) {
      ASSERT_TRUE(r.valid);
      const double err =
          gtsam::Rot3::Logmap(truth.rotation().between(r.T_odom_base.rotation())).norm();
      EXPECT_LT(err * 180.0 / M_PI, 2.0);
    }
    EXPECT_LT(run.back().second.quality.rotation_facing, 20);
  }
  {
    RayWorld w;
    w.round = true;
    Drive d;
    d.rate = 0.5;
    d.seconds = 5;
    const auto run = drive(w, d);
    EXPECT_FALSE(run.back().second.valid);
    EXPECT_EQ(run.back().second.quality.state, TrackingState::Lost);
  }
}

namespace {
/// The information matrix of the odometry edge into keyframe 1, from its record.
Eigen::Matrix<double, 6, 6> odometry_information(const Backend& be) {
  Eigen::Matrix<double, 6, 6> I = Eigen::Matrix<double, 6, 6>::Zero();
  for (const auto& e : be.floor(0).edge_records()) {
    if (e.type != "odometry") continue;
    int k = 0;
    for (int i = 0; i < 6; ++i)
      for (int j = i; j < 6; ++j) I(i, j) = I(j, i) = e.information[k++];
  }
  return I;
}

KeyframeInput keyframe(KeyframeId id, double x) {
  KeyframeInput k;
  k.id = id;
  k.stamp = static_cast<Timestamp>(id + 1) * 100'000'000;
  k.floor = 0;
  k.T_odom_base = gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(x, 0, 0));
  return k;
}
}  // namespace

// A step along a corridor whose axis the scans did not observe (audit MAT-02): its sigma along the
// axis is degraded_scale times the nominal, and across it (and in rotation) the nominal: the
// isotropic x10 of a Degraded keyframe loosened the five directions the corridor measures as much.
// Half the scans of the step missing it: half the inflated variance.
TEST(LidarDegeneracy, AStepAlongAnUnobservedCorridorIsUncertainAlongItOnly) {
  const BackendConfig cfg;
  for (const double part : {1.0, 0.5}) {
    Backend be(cfg);
    ASSERT_TRUE(be.add_keyframe(keyframe(0, 0.0), std::nullopt, {}, std::nullopt).ok());
    KeyframeInput k1 = keyframe(1, 1.0);
    k1.tracking = TrackingState::Degraded;
    Eigen::Matrix<double, 6, 6> W = Eigen::Matrix<double, 6, 6>::Zero();
    W(3, 3) = part;  // the translation along x
    k1.unobserved = W;
    ASSERT_TRUE(
        be.add_keyframe(k1, 0, gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(1, 0, 0)), std::nullopt)
            .ok());
    const auto I = odometry_information(be);
    const double nominal = 1.0 / (cfg.odom_sigma_trans * cfg.odom_sigma_trans);
    const double s2 = cfg.degraded_scale * cfg.degraded_scale;
    EXPECT_NEAR(I(3, 3), nominal / (1.0 + (s2 - 1.0) * part), 1e-6 * nominal) << part;
    EXPECT_NEAR(I(4, 4), nominal, 1e-6 * nominal);
    EXPECT_NEAR(I(5, 5), nominal, 1e-6 * nominal);
    EXPECT_NEAR(I(0, 0), 1.0 / (cfg.odom_sigma_rot * cfg.odom_sigma_rot),
                1e-6 / (cfg.odom_sigma_rot * cfg.odom_sigma_rot));
  }
  // Without what the scans observed (a camera's keyframe), or when they faced every direction (a
  // Hessian weak by its regularization only), a Degraded step is inflated all round, as before.
  for (const bool all_faced : {false, true}) {
    Backend be(cfg);
    ASSERT_TRUE(be.add_keyframe(keyframe(0, 0.0), std::nullopt, {}, std::nullopt).ok());
    KeyframeInput k1 = keyframe(1, 1.0);
    k1.tracking = TrackingState::Degraded;
    if (all_faced) k1.unobserved = Eigen::Matrix<double, 6, 6>::Zero();
    ASSERT_TRUE(
        be.add_keyframe(k1, 0, gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(1, 0, 0)), std::nullopt)
            .ok());
    const auto I = odometry_information(be);
    const double nominal = 1.0 / (cfg.odom_sigma_trans * cfg.odom_sigma_trans);
    EXPECT_NEAR(I(4, 4), I(3, 3), 1e-9 * I(3, 3)) << all_faced;
    EXPECT_NEAR(I(3, 3), nominal / (cfg.degraded_scale * cfg.degraded_scale), 1e-6 * nominal)
        << all_faced;
  }
}

// A corridor with pilasters every 7 m (re-audit C2): its scans face every direction, but its
// translation Hessian is weak and most keyframes are Degraded, their odometry steps x10 all round.
// After 108 m the heading was known to about 40 deg, and a loop to the start turned by 180 deg (the
// corridor is the same both ways round) passed the gate. A loop that turns the graph by more than
// loop_max_turn_deg is refused, checked or added; one back at the start the same way round is not.
TEST(LidarDegeneracy, AFalseLoopTurnedByHalfATurnInADegradedCorridorIsRefused) {
  const BackendConfig cfg;
  Backend be(cfg);
  constexpr int kN = 360;  // 0.3 m apart: 108 m
  ASSERT_TRUE(be.add_keyframe(keyframe(0, 0.0), std::nullopt, {}, std::nullopt).ok());
  for (int i = 1; i <= kN; ++i) {
    KeyframeInput k = keyframe(static_cast<KeyframeId>(i), 0.3 * i);
    k.tracking = TrackingState::Degraded;
    k.unobserved = Eigen::Matrix<double, 6, 6>::Zero();  // faced every direction
    ASSERT_TRUE(be.add_keyframe(k, static_cast<KeyframeId>(i - 1),
                                gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(0.3, 0, 0)), std::nullopt)
                    .ok());
  }
  // The false loop: the last keyframe at the first one's place, turned round.
  const gtsam::Pose3 turned(gtsam::Rot3::Yaw(M_PI), gtsam::Point3(0.01, 0, 0));
  EXPECT_FALSE(be.loop_consistent(0, kN, turned).ok());
  EXPECT_FALSE(be.add_loop(0, kN, turned).ok());
  // What the odometry says, 1 m and 1 deg off: consistent, and added.
  const gtsam::Pose3 near(gtsam::Rot3::Yaw(M_PI / 180.0), gtsam::Point3(0.3 * kN + 1.0, 0, 0));
  EXPECT_TRUE(be.loop_consistent(0, kN, near).ok());
  EXPECT_TRUE(be.add_loop(0, kN, near).ok());
}

namespace {

struct Said final : Logger {
  std::vector<std::string> lines;
  void log(LogLevel, const std::string& m) override { lines.push_back(m); }
  bool said(const std::string& text) const {
    return std::any_of(lines.begin(), lines.end(),
                       [&](const std::string& m) { return m.find(text) != std::string::npos; });
  }
};

/// A run of 60 s along a 2 m wide corridor with pilasters every 7 m, at 1 m/s, the wheels the
/// LiDAR's prior (reading `wheel_scale` of the distance, and stuck for `stuck_s` from the 20th
/// second, as a stalled driver), with `people` walking alongside at the robot's speed, 0.45 m off
/// its axis, from 1.5 m ahead (re-audit PIPE-12). Returns how many times the LiDAR and the wheels
/// disagreed, what was said, and the error at the end.
struct GroupRun {
  size_t disagreements = 0;
  std::shared_ptr<Said> said;
  double final_error = 0;
};
GroupRun walk_with(int people, double wheel_scale, double stuck_s = 0, int seconds = 60,
                   bool drop_moving = false) {
  Config cfg;
  cfg.sensors.lidar.enabled = true;
  cfg.sensors.lidar.max_range = 50;
  cfg.sensors.external_odometry.enabled = true;
  cfg.sensors.external_odometry.prior = OdometryPrior::True;
  cfg.fusion.odometry_from = OdometryFrom::Lidar;
  GroupRun out;
  out.said = std::make_shared<Said>();
  cfg.sensors.lidar.drop_moving = drop_moving;
  SlamSystem slam(cfg, Extrinsics(), SystemTuning(), out.said);
  RayWorld w;
  w.rings = 16;
  w.azimuths = 1024;
  w.range = 50;
  w.ceiling_z = 1.6;
  w.end_back = -80;
  std::vector<strataslam::test::Box> still;
  for (double x = -78; x < 78; x += 7.0) {
    still.push_back({{x, -1.0, -1.0}, {x + 0.4, -0.75, 1.6}});
    still.push_back({{x, 0.75, -1.0}, {x + 0.4, 1.0, 1.6}});
  }
  gtsam::Pose3 T;
  for (int k = 0; k <= 10 * seconds; ++k) {
    const double t = 0.1 * k;
    T = gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(-60 + t, 0, 0));
    w.boxes.clear();  // what the rays cannot reach is left out: the same scan, cast faster
    for (const auto& b : still)
      if (b.hi.x() > T.x() - w.range && b.lo.x() < T.x() + w.range) w.boxes.push_back(b);
    for (int i = 0; i < people; ++i) {
      const double lane = i % 2 ? 0.45 : -0.45, x0 = T.x() + 1.5 + 2.0 * (i / 2);
      w.boxes.push_back({{x0, lane - 0.2, -1.0}, {x0 + 0.5, lane + 0.2, 0.8}});
    }
    const Timestamp stamp = 1'000'000'000LL + k * 100'000'000LL;
    OdomMeasurement odom;
    odom.stamp = stamp;
    const double driven = t < 20 ? t : std::max(20.0, t - stuck_s);
    odom.pose = gtsam::Pose3(T.rotation(), gtsam::Point3(-60 + wheel_scale * driven, 0, 0));
    slam.add_odom(odom);
    slam.add_lidar(w.scan(T, stamp));
  }
  out.disagreements = slam.odometry_disagreements();
  const auto pose = slam.current_pose_odom();
  out.final_error =
      pose ? std::abs(pose->x() - (T.x() + 60)) : -1.0;  // odom starts at the first scan
  return out;
}

}  // namespace

// People walking with the robot look still to its LiDAR, and where little else holds the motion
// along a corridor they hold the robot still with them: with 8 of them along 60 m the pose fell
// 35 m behind, its registration "good" and the wheels never vetoing it (re-audit PIPE-12,
// ADR-0190): the LiDAR's motion against the wheels', away from them for seconds, says it. With
// `sensors.lidar.drop_moving` their points are not registered (ADR-0232).
TEST(LidarDegeneracy, AGroupWalkingWithTheRobotIsSaidByTheWheels) {
  const GroupRun group = walk_with(8, 1.0);
  EXPECT_GE(group.disagreements, 1u);
  EXPECT_TRUE(group.said->said("the wheels")) << "error " << group.final_error;
}

TEST(LidarDegeneracy, AGroupWalkingWithTheRobotDoesNotHoldItBack) {
  const GroupRun group = walk_with(8, 1.0, 0, 60, true);
  std::cout << "error " << group.final_error << " m\n";
  EXPECT_LT(group.final_error, 4.0);
  EXPECT_EQ(group.disagreements, 0u);
}

// Nobody alongside, wheels reading 10 % long that the pilasters correct, or exact wheels stuck for
// 2 s (on the Summit XL's recordings the LiDAR left them for up to 3 s, in the lifts): nothing to
// say.
TEST(LidarDegeneracy, WheelsTheLidarLeavesForAMomentAreNotSaid) {
  EXPECT_EQ(walk_with(0, 1.1, 0, 30).disagreements, 0u);
  EXPECT_EQ(walk_with(0, 1.0, 2.0, 30).disagreements, 0u);
}

// ADR-0206: a robot parked in that corridor while 8 people walk past it went along with them (an
// elevator's doors sliding open took a parked Summit XL's pose 0.6 to 1.4 m along them). Its wheels
// and its gyroscope are still: it stays, and the map it moves on against is what it sees by then.
TEST(LidarDegeneracy, AParkedRobotStaysWhileWhatIsAroundItMoves) {
  const auto run = [](double still_for_s, double still_refresh_s) {
    RayWorld w;
    w.rings = 16;
    w.azimuths = 1024;
    w.range = 50;
    w.ceiling_z = 1.6;
    w.end_back = -80;
    LidarFrontendConfig cfg;
    cfg.max_range = w.range;
    cfg.deskew = false;
    cfg.ground_contact = true;
    cfg.still_for_s = still_for_s;
    cfg.still_refresh_s = still_refresh_s;
    LidarFrontend fe(cfg);
    std::vector<strataslam::test::Box> still;
    for (double x = -48; x < 50; x += 7.0) {
      still.push_back({{x, -1.0, -1.0}, {x + 0.4, -0.75, 1.6}});
      still.push_back({{x, 0.75, -1.0}, {x + 0.4, 1.0, 1.6}});
    }
    double parked = 0, driving = 0;
    for (int k = 0; k <= 130; ++k) {  // 10 s parked, then off at 0.5 m/s, the people stopped
      const gtsam::Pose3 T(gtsam::Rot3(), gtsam::Point3(0.05 * std::max(0, k - 100), 0, 0));
      w.boxes = still;
      for (int i = 0; i < 8; ++i) {
        const double lane = i % 2 ? 0.7 : -0.7, x0 = -4.0 + 2.0 * (i / 2) + 0.05 * std::min(k, 100);
        w.boxes.push_back({{x0, lane - 0.2, -1.0}, {x0 + 0.5, lane + 0.2, 0.8}});
      }
      LidarScan s = w.scan(T, 1'000'000'000LL + k * 100'000'000LL);
      SensorFrame f;
      f.stamp = s.stamp;
      f.lidar = &s;
      const OdomMeasurement odom{s.stamp, T};
      f.odom = &odom;
      f.gyro_delta = gtsam::Rot3();
      const FrontendResult r = fe.process(f);
      EXPECT_TRUE(r.valid) << k;
      const double off = (r.T_odom_base.translation() - T.translation()).norm();
      if (k <= 100)
        parked = std::max(parked, off);
      else
        driving = std::max(driving, off);
    }
    return std::pair(parked, driving);
  };
  const LidarFrontendConfig def;
  const auto held = run(def.still_for_s, def.still_refresh_s);
  const auto unheld = run(-1.0, def.still_refresh_s), stale = run(def.still_for_s, 1e9);
  std::cout << "parked, driving off: held " << held.first << ", " << held.second << "; not held "
            << unheld.first << ", " << unheld.second << "; the map not refreshed " << stale.first
            << ", " << stale.second << " m\n";
  EXPECT_LT(held.first, 0.05);
  EXPECT_GT(unheld.first, 3.0 * held.first) << "the case needs the hold";
  EXPECT_LT(held.second, stale.second);  // the corridor's own: only the pilasters hold its axis
}

// Parked and pushed 0.25 m aside with its wheels still, the robot goes where the scans say, and it
// is held there against what moves around it afterwards (ADR-0206): refused once, the hold was not
// asked again until the wheels turned, and the doors took it 1.2 m (a Summit XL's run).
TEST(LidarDegeneracy, AParkedRobotThatIsPushedIsHeldWhereItStands) {
  RayWorld w;
  w.rings = 16;
  w.azimuths = 1024;
  w.range = 50;
  w.ceiling_z = 1.6;
  w.end_back = -80;
  LidarFrontendConfig cfg;
  cfg.max_range = w.range;
  cfg.deskew = false;
  cfg.ground_contact = true;
  LidarFrontend fe(cfg);
  std::vector<strataslam::test::Box> still;
  for (double x = -48; x < 50; x += 7.0) {
    still.push_back({{x, -1.0, -1.0}, {x + 0.4, -0.75, 1.6}});
    still.push_back({{x, 0.75, -1.0}, {x + 0.4, 1.0, 1.6}});
  }
  double pushed = 0, slid = 0;
  for (int k = 0; k <= 140; ++k) {  // pushed at 1 to 1.5 s, the people walk from 4 s on
    const gtsam::Pose3 T(gtsam::Rot3(), gtsam::Point3(0, 0.05 * std::clamp(k - 10, 0, 5), 0));
    w.boxes = still;
    for (int i = 0; i < 8; ++i) {
      const double lane = i % 2 ? 0.7 : -0.7,
                   x0 = -4.0 + 2.0 * (i / 2) + 0.05 * std::max(0, k - 40);
      w.boxes.push_back({{x0, lane - 0.2, -1.0}, {x0 + 0.5, lane + 0.2, 0.8}});
    }
    LidarScan s = w.scan(T, 1'000'000'000LL + k * 100'000'000LL);
    SensorFrame f;
    f.stamp = s.stamp;
    f.lidar = &s;
    const OdomMeasurement odom{s.stamp, gtsam::Pose3()};
    f.odom = &odom;
    f.gyro_delta = gtsam::Rot3();
    const FrontendResult r = fe.process(f);
    ASSERT_TRUE(r.valid) << k;
    const double off = (r.T_odom_base.translation() - T.translation()).norm();
    if (k == 40) pushed = off;
    if (k > 40) slid = std::max(slid, off);
  }
  std::cout << "pushed: " << pushed << ", then with people walking past " << slid << " m\n";
  EXPECT_LT(pushed, 0.12);
  EXPECT_LT(slid, 0.13);
}

// Crawling in a confined space, as at an elevator's door, the wheels carry it past what moves there
// (ADR-0206): the scans see nothing further than 2.9 m, and what they see slides along the way.
TEST(LidarDegeneracy, InAConfinedSpaceTheWheelsCarryPastWhatMoves) {
  const auto worst = [](double still_for_s) {
    RayWorld w;
    w.rings = 16;
    w.range = 2.9;
    w.ceiling_z = 1.6;
    w.end_back = -80;
    LidarFrontendConfig cfg;
    cfg.max_range = w.range;
    cfg.deskew = false;
    cfg.ground_contact = true;
    cfg.still_for_s = still_for_s;
    LidarFrontend fe(cfg);
    std::vector<strataslam::test::Box> still;
    for (double x = -7; x < 14; x += 3.5) still.push_back({{x, -1.0, -1.0}, {x + 0.2, -0.9, 1.6}});
    double off = 0;
    for (int k = 0; k <= 100; ++k) {  // 10 s at 0.05 m/s, a row of panels sliding at 0.3
      const gtsam::Pose3 T(gtsam::Rot3(), gtsam::Point3(0.005 * k, 0, 0));
      w.boxes = still;
      for (int i = 0; i < 6; ++i) {
        const double x0 = -5.0 + 1.5 * i + 0.03 * k;
        w.boxes.push_back({{x0, 0.7, -1.0}, {x0 + 0.5, 1.0, 1.6}});
      }
      LidarScan s = w.scan(T, 1'000'000'000LL + k * 100'000'000LL);
      SensorFrame f;
      f.stamp = s.stamp;
      f.lidar = &s;
      const OdomMeasurement odom{s.stamp, T};
      f.odom = &odom;
      f.gyro_delta = gtsam::Rot3();
      const FrontendResult r = fe.process(f);
      EXPECT_TRUE(r.valid) << k;
      EXPECT_TRUE(r.confined) << k;
      off = std::max(off, (r.T_odom_base.translation() - T.translation()).norm());
    }
    return off;
  };
  const double by_wheels = worst(LidarFrontendConfig().still_for_s), by_scan = worst(-1.0);
  std::cout << "crawling, confined: by the wheels " << by_wheels << ", by the scan " << by_scan
            << " m\n";
  EXPECT_LT(by_wheels, 0.1);
  EXPECT_GT(by_scan, 3.0 * by_wheels) << "the case needs the wheels";
}

// Crawling in a confined space, all the scan tells the motion by moves 0.2 m from one scan to the
// next (a door's panels, on a recorded run): the scan puts the robot 0.09 m aside at once, on as
// many points. Farther than a body moves in a scan, that is no motion the wheels missed, over
// `still_max_m` too: one put a Summit XL 1.005 m aside, over its 1 m, and was believed. Out of the
// cabin just as well: the third scan past the door put it 0.37 m up, on fewer points (ADR-0206).
TEST(LidarDegeneracy, AScanThatJumpsFartherThanABodyMovesDoesNotOverruleTheWheels) {
  const auto worst = [](double max_acceleration, bool pushed, bool confined = true) {
    RayWorld w;
    w.rings = 16;
    w.range = 2.9;
    w.ceiling_z = 1.6;
    w.end_back = -80;
    LidarFrontendConfig cfg;
    cfg.max_range = w.range;
    cfg.deskew = false;
    cfg.ground_contact = true;
    cfg.still_max_m = 0.05;
    cfg.max_acceleration = max_acceleration;
    if (!confined) {
      cfg.confined_range = 0.5;
      cfg.min_points = 30;
    }
    // Out of a confined space only what faces the motion holds it: panels deeper, and fewer.
    const double depth = confined ? 0.095 : 0.45, pitch = confined ? 0.6 : 1.2;
    const double hop = !confined ? 0.15 : pushed ? 0.1 : 0.2;
    LidarFrontend fe(cfg);
    double off = 0;
    for (int k = 0; k <= 60; ++k) {
      // `pushed`: its wheels still, 0.125 m aside just before, which refused them.
      const gtsam::Pose3 T =
          pushed
              ? gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(0, 0.025 * std::clamp(k - 24, 0, 5), 0))
              : gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(0.005 * k, 0, 0));
      w.boxes.clear();
      for (double x = -10 + (k <= 30 ? 0.0 : hop); x < 14; x += pitch) {
        w.boxes.push_back({{x, -1.0, -1.0}, {x + 0.2, -1.0 + depth, 1.6}});
        w.boxes.push_back({{x, 1.0 - depth, -1.0}, {x + 0.2, 1.0, 1.6}});
      }
      LidarScan s = w.scan(T, 1'000'000'000LL + k * 100'000'000LL);
      SensorFrame f;
      f.stamp = s.stamp;
      f.lidar = &s;
      const OdomMeasurement odom{s.stamp, pushed ? gtsam::Pose3() : T};
      f.odom = &odom;
      f.gyro_delta = gtsam::Rot3();
      const FrontendResult r = fe.process(f);
      EXPECT_TRUE(r.valid) << k;
      EXPECT_EQ(r.confined, confined) << k;
      if (k > 30) off = std::max(off, (r.T_odom_base.translation() - T.translation()).norm());
    }
    return off;
  };
  // 0.03 m in a scan's 0.1 s against 10 m, which takes any jump for a motion.
  const double bounded = worst(3.0, false), unbounded = worst(1000.0, false),
               after = worst(3.0, true), after_unbounded = worst(1000.0, true);
  std::cout << "a scan that jumps: " << bounded << " m, taken for a motion " << unbounded
            << " m; pushed before, " << after << " and " << after_unbounded << " m\n";
  EXPECT_LT(bounded, 0.05);
  EXPECT_GT(unbounded, 0.15) << "the case needs the bound";
  const double outside = worst(3.0, false, false), outside_unbounded = worst(1000.0, false, false);
  std::cout << "out of a confined space " << outside << " and " << outside_unbounded << " m\n";
  EXPECT_LT(outside, 0.05);
  EXPECT_GT(outside_unbounded, 0.1) << "the case needs the bound";
  EXPECT_LT(after, 0.05);
  EXPECT_GT(after_unbounded, 0.06) << "the case needs the bound";
}

// ADR-0251: a LiDAR carried by hand, its IMU gone silent, that sees nothing for some seconds (an
// elevator's cabin nearer than `min_range`) while the hand pitches it by 20 deg. The map went on at
// the attitude from before, and the level corridor out of the cabin climbed 0.3 m a metre.
class LidarLoss : public ::testing::TestWithParam<bool> {};
TEST_P(LidarLoss, CarriedByHandWithoutAnImuItGoesOnLevelByTheFloorInSight) {
  const bool imu = GetParam();  // one that goes silent before the loss, or none
  RayWorld w;
  w.half_width = 4.0;
  for (double px = -6; px < 40; px += 4) w.boxes.push_back({{px, 3.0, -1}, {px + 0.8, 4.0, 1.5}});
  Config cfg;
  cfg.robot.platform = Platform::Handheld;
  cfg.sensors.lidar.enabled = true;
  cfg.sensors.camera.enabled = false;
  cfg.sensors.lidar.max_range = w.range;
  cfg.sensors.lidar.deskew = DeskewMode::False;
  cfg.sensors.imu.enabled = imu;
  SlamSystem slam(cfg, Extrinsics());
  Timestamp t = 1'000'000'000LL;
  std::vector<double> z;
  double x = 0.0;
  const auto see = [&](double pitch, bool blind) {
    LidarScan s = w.scan(gtsam::Pose3(gtsam::Rot3::Pitch(pitch), gtsam::Point3(x, 0, 0)), t);
    for (int k = 0; imu && t < 3'000'000'000LL && k < 20; ++k)
      slam.add_imu({t + k * 5'000'000LL, Vector3d(0, 0, 9.81), Vector3d::Zero()});
    if (blind) s.points.resize(20);
    slam.add_lidar(s);
    t += 100'000'000LL;
  };
  for (int i = 0; i < 30; ++i, x += 0.05) see(0.0, false);
  for (int i = 0; i < 50; ++i) see(0.35 * i / 50, true);
  const double from = x;
  for (int i = 0; i < 150; ++i, x += 0.08) {
    see(0.35, false);
    if (const auto T = slam.current_pose_odom(); T && i > 10) z.push_back(T->z());
  }
  ASSERT_GT(z.size(), 100u);
  EXPECT_LT(std::abs(z.back() - z.front()), 0.03 * (x - from));
}
INSTANTIATE_TEST_SUITE_P(NoneOrSilent, LidarLoss, ::testing::Bool());

// ADR-0253: with no IMU nothing held the roll and pitch of a LiDAR carried by hand. Its map here
// starts 4 deg off, with no floor in sight to level it by, and the level corridor climbed 0.07 m a
// metre. The walls and pillars it passes are plumb: the odometry is turned until they are.
TEST(LidarWalls, WithoutAnImuTheyHoldTheVertical) {
  RayWorld w;
  w.half_width = 3.0;
  for (double px = -6; px < 40; px += 3) w.boxes.push_back({{px, 2.0, -1}, {px + 0.8, 3.0, 1.5}});
  Config cfg;
  cfg.robot.platform = Platform::Handheld;
  cfg.sensors.lidar.enabled = true;
  cfg.sensors.camera.enabled = false;
  cfg.sensors.lidar.max_range = w.range;
  cfg.sensors.lidar.deskew = DeskewMode::False;
  cfg.sensors.imu.enabled = false;
  SlamSystem slam(cfg, Extrinsics());
  Timestamp t = 1'000'000'000LL;
  double start_z = 0;
  const double pitch = 4.0 * M_PI / 180.0;
  for (int i = 0; i < 250; ++i) {
    LidarScan s = w.scan(gtsam::Pose3(gtsam::Rot3::Pitch(pitch), gtsam::Point3(0.08 * i, 0, 0)), t);
    if (i < 5)
      s.points.erase(std::remove_if(s.points.begin(), s.points.end(),
                                    [](const auto& p) { return p.z() < -0.2f; }),
                     s.points.end());
    slam.add_lidar(s);
    t += 100'000'000LL;
    if (i == 125) start_z = slam.current_pose_odom()->z();
  }
  const auto T = slam.current_pose_odom();
  ASSERT_TRUE(T);
  EXPECT_LT(std::abs(T->z() - start_z), 0.02 * 0.08 * 124);
  EXPECT_NEAR(T->rotation().pitch(), pitch, 0.015);
}
