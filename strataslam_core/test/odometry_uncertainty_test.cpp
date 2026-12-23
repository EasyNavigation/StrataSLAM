// The odometry's covariance (ADR-0197): what a consumer of /strataslam/odometry weighs it with.
#include "strataslam/backend/odometry_uncertainty.hpp"

#include <gtest/gtest.h>

#include <Eigen/Cholesky>
#include <cmath>
#include <limits>
#include <random>

#include "ray_world.hpp"
#include "strataslam/pipeline/slam_system.hpp"

using namespace strataslam;
using Matrix6 = Eigen::Matrix<double, 6, 6>;
using strataslam::test::RayWorld;

namespace {
constexpr double kStep = 0.25, kTurn = 10.0 * M_PI / 180.0;

bool positive_definite(const Matrix6& P) {
  return P.allFinite() && P.isApprox(P.transpose(), 1e-12) &&
         Eigen::LLT<Matrix6>(P).info() == Eigen::Success;
}

gtsam::Pose3 at(double x, double y = 0, double yaw = 0) {
  return gtsam::Pose3(gtsam::Rot3::Yaw(yaw), gtsam::Point3(x, y, 0));
}

/// `n` steps of `dx` along x.
void straight(OdometryUncertainty& u, int n, double dx, TrackingState state = TrackingState::Good,
              const std::optional<Matrix6>& unobserved = std::nullopt, double x0 = 0) {
  for (int k = 0; k < n; ++k)
    u.moved(at(x0 + k * dx), at(x0 + (k + 1) * dx), state, unobserved, 0.1);
}

/// What scans of a corridor along the base's x do not observe.
Matrix6 corridor() {
  Matrix6 W = Matrix6::Zero();
  W(3, 3) = 1.0;
  return W;
}
}  // namespace

// The noise of a straight line is the graph's: its steps' variances added along it, and across it
// the heading's error carried by the distance. Checked against the same steps drawn at random.
TEST(OdometryUncertainty, AStraightLinesCovarianceIsTheOneOfItsStepsDrawnAtRandom) {
  const BackendConfig cfg;
  OdometryUncertainty u(cfg, kStep, kTurn);
  constexpr int kSteps = 80;  // 20 m
  straight(u, kSteps, kStep);
  std::mt19937 rng(7);
  std::normal_distribution<double> n(0.0, 1.0);
  constexpr int kRuns = 4000;
  double xx = 0, yy = 0, ww = 0, yw = 0;
  for (int r = 0; r < kRuns; ++r) {
    gtsam::Pose3 T;
    for (int k = 0; k < kSteps; ++k) {
      const gtsam::Vector6 e =
          (gtsam::Vector6() << cfg.odom_sigma_rot * n(rng), cfg.odom_sigma_rot * n(rng),
           cfg.odom_sigma_rot * n(rng), cfg.odom_sigma_trans * n(rng),
           cfg.odom_sigma_trans * n(rng), cfg.odom_sigma_trans * n(rng))
              .finished();
      T = T * at(kStep) * gtsam::Pose3::Expmap(e);
    }
    const double dx = T.x() - kSteps * kStep, w = T.rotation().yaw();
    xx += dx * dx / kRuns;
    yy += T.y() * T.y() / kRuns;
    ww += w * w / kRuns;
    yw += T.y() * w / kRuns;
  }
  const Matrix6& P = u.covariance();
  EXPECT_NEAR(P(0, 0) / xx, 1.0, 0.15);
  EXPECT_NEAR(P(1, 1) / yy, 1.0, 0.10);
  EXPECT_NEAR(P(5, 5) / ww, 1.0, 0.10);
  EXPECT_NEAR(P(1, 5) / yw, 1.0, 0.10);
  EXPECT_TRUE(positive_definite(P));
}

// The same way in scans of 1 cm or of 25 cm: the noise is the distance's, not the scans'. And an
// hour standing, its pose jittering by 1 mm, adds nothing to speak of.
TEST(OdometryUncertainty, ItGrowsWithTheMotionNotWithTheScans) {
  OdometryUncertainty coarse({}, kStep, kTurn), fine({}, kStep, kTurn);
  straight(coarse, 40, kStep);
  straight(fine, 1000, 0.01);
  EXPECT_NEAR(fine.covariance()(0, 0), coarse.covariance()(0, 0), 0.1 * coarse.covariance()(0, 0));
  const Matrix6 before = fine.covariance();
  std::mt19937 rng(3);
  std::normal_distribution<double> n(0.0, 0.001);
  gtsam::Pose3 last = at(10.0);
  for (int k = 0; k < 36000; ++k) {
    const gtsam::Pose3 now = at(10.0 + n(rng), n(rng));
    fine.moved(last, now, TrackingState::Good, std::nullopt, 0.1);
    last = now;
  }
  EXPECT_LT(std::sqrt(fine.covariance()(0, 0)), std::sqrt(before(0, 0)) + 0.01);
}

// Degraded, the same way is worth ten times the sigma; in a corridor whose axis the scans do not
// observe, along it only, with the axis turned as the robot is, and also standing: what holds the
// robot still there is the prediction, not the scans.
TEST(OdometryUncertainty, DegradedAndUnobservedMotionGrowsItMore) {
  OdometryUncertainty good({}, kStep, kTurn), degraded({}, kStep, kTurn), axis({}, kStep, kTurn);
  straight(good, 4, kStep);
  straight(degraded, 4, kStep, TrackingState::Degraded);
  straight(axis, 4, kStep, TrackingState::Degraded, corridor());
  EXPECT_NEAR(degraded.covariance()(0, 0) / good.covariance()(0, 0), 100.0, 1.0);
  EXPECT_NEAR(axis.covariance()(0, 0) / good.covariance()(0, 0), 100.0, 1.0);
  EXPECT_NEAR(axis.covariance()(2, 2) / good.covariance()(2, 2), 1.0, 0.01);

  OdometryUncertainty turned({}, kStep, kTurn);  // heading along y
  for (int k = 0; k < 100; ++k)
    turned.moved(at(0, 0, M_PI / 2), at(0, 0, M_PI / 2), TrackingState::Degraded, corridor(), 0.1);
  EXPECT_GT(std::sqrt(turned.covariance()(1, 1)), 1.0);  // 10 s
  EXPECT_LT(std::sqrt(turned.covariance()(0, 0)), 0.01);
  EXPECT_TRUE(positive_definite(turned.covariance()));

  OdometryUncertainty parked({}, kStep, kTurn);  // the axis weakly seen, not carried
  for (int k = 0; k < 100; ++k)
    parked.moved(at(0), at(0), TrackingState::Degraded, corridor(), 0.0);
  EXPECT_LT(std::sqrt(parked.covariance()(0, 0)), 0.01);
}

// Lost, it grows with the time; restarted, it keeps it, less the turn the gyroscope measured, and
// a tenth of the height a ride gave it.
TEST(OdometryUncertainty, ALossAndARideAreInIt) {
  const BackendConfig cfg;
  OdometryUncertainty u(cfg, kStep, kTurn);
  EXPECT_GT(u.covariance_lost_for(2.0)(0, 0), u.covariance_lost_for(1.0)(0, 0));
  EXPECT_NEAR(std::sqrt(u.covariance_lost_for(2.0)(0, 0)), 2.0 * cfg.bridge_speed, 0.01);
  EXPECT_NEAR(std::sqrt(u.covariance_lost_for(1e6)(5, 5)), M_PI, 0.01);
  EXPECT_EQ(u.covariance_lost_for(0.0), u.covariance());
  OdometryUncertainty turn = u;
  u.restarted(at(0), at(0), 2.0, /*turn_known=*/false, 0.0);
  turn.restarted(at(0), at(0), 2.0, /*turn_known=*/true, 4.0);
  EXPECT_NEAR(std::sqrt(u.covariance()(5, 5)), 2.0 * cfg.bridge_turn_rate, 0.01);
  EXPECT_LT(std::sqrt(turn.covariance()(5, 5)), 0.01);
  EXPECT_NEAR(turn.covariance()(2, 2) - u.covariance()(2, 2), 0.16, 1e-6);
  EXPECT_TRUE(positive_definite(turn.covariance()));
}

// Gravity holds roll and pitch, a plane the height too, at their bound and no lower however often
// they come; the heading is left as it was.
TEST(OdometryUncertainty, WhatGravityAndAPlaneHoldDoesNotGrow) {
  OdometryUncertainty u({}, kStep, kTurn);
  double heading = 0;
  for (int k = 0; k < 4000; ++k) {
    u.moved(at(k * kStep), at((k + 1) * kStep), TrackingState::Good, std::nullopt, 0.1);
    u.hold_attitude(0.02);
    u.hold_height(0.05);
    ASSERT_GT(u.covariance()(5, 5), heading);
    heading = u.covariance()(5, 5);
  }
  for (int k : {3, 4}) {  // the height held says a little more of the pitch
    EXPECT_LE(std::sqrt(u.covariance()(k, k)), 0.02 + 1e-9);
    EXPECT_GT(std::sqrt(u.covariance()(k, k)), 0.018);
  }
  EXPECT_NEAR(std::sqrt(u.covariance()(2, 2)), 0.05, 1e-6);
  EXPECT_TRUE(positive_definite(u.covariance()));
  // A pose that is not finite leaves it as it was.
  const Matrix6 before = u.covariance();
  u.moved(at(0), at(std::numeric_limits<double>::quiet_NaN()), TrackingState::Good, {}, 0.1);
  EXPECT_EQ(u.covariance(), before);
}

// The whole pipeline: a LiDAR in a room, then along a corridor longer than its range, without
// wheels. The covariance is positive definite at every scan, and once the corridor's axis is not
// observed it grows along it far more than on the same way with pillars in view.
TEST(OdometryUncertainty, ThePipelinesGrowsAlongAFeaturelessCorridor) {
  const auto sigma_x = [](bool pillars) {
    Config cfg;
    cfg.sensors.lidar.enabled = true;
    cfg.sensors.lidar.max_range = 15;
    SlamSystem slam(cfg, Extrinsics());
    RayWorld w;
    w.end_back = -8.0;
    for (double x = -6; pillars && x < 30; x += 3.0)
      w.boxes.push_back({{x, 0.7, -1.0}, {x + 0.3, 1.0, 1.5}});
    for (int k = 0; k <= 110; ++k) {  // to 11 m: the wall behind out of range from 7 m
      slam.add_lidar(w.scan(at(0.1 * k), 1'000'000'000LL + k * 100'000'000LL));
      EXPECT_TRUE(positive_definite(slam.odometry_covariance())) << k;
    }
    return std::sqrt(slam.odometry_covariance()(0, 0));
  };
  const double observed = sigma_x(true);
  const double unobserved = sigma_x(false);
  EXPECT_LT(observed, 1.0);
  EXPECT_GT(unobserved, 3.0 * observed);
}

// The velocity published with it: the base's, in its own frame.
TEST(OdometryUncertainty, TheVelocityIsTheBases) {
  Config cfg;
  cfg.sensors.lidar.enabled = true;
  cfg.sensors.lidar.max_range = 15;
  SlamSystem slam(cfg, Extrinsics());
  RayWorld w;
  w.end_front = 10.0;
  EXPECT_FALSE(slam.velocity());
  for (int k = 0; k <= 20; ++k)
    slam.add_lidar(w.scan(at(0.05 * k), 1'000'000'000LL + k * 100'000'000LL));
  const auto v = slam.velocity();
  ASSERT_TRUE(v);
  EXPECT_NEAR(v->linear.x(), 0.5, 0.05);
  EXPECT_NEAR(v->linear.y(), 0.0, 0.05);
  EXPECT_NEAR(v->angular.norm(), 0.0, 0.05);
}

// A ride through the IMU's gaps: the height it leaves is known no better than its bound says.
TEST(OdometryUncertainty, ARideThroughGapsLoosensTheHeightAlone) {
  OdometryUncertainty u(BackendConfig{}, kStep, kTurn);
  straight(u, 4, kStep);
  const Matrix6 before = u.covariance();
  u.loosen_height(0.9);
  Matrix6 added = u.covariance() - before;
  EXPECT_NEAR(added(2, 2), 0.81, 1e-12);
  added(2, 2) = 0.0;
  EXPECT_TRUE(added.isZero());
}
