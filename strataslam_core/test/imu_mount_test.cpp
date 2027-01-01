#include "strataslam/sensors/imu_mount.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <functional>
#include <memory>
#include <optional>
#include <random>
#include <string>
#include <utility>
#include <vector>

#include "strataslam/common/logging.hpp"
#include "strataslam/config/config.hpp"
#include "strataslam/pipeline/slam_system.hpp"
#include "strataslam/sensors/barometer.hpp"
#include "strataslam/sensors/gyro_scale.hpp"

using namespace strataslam;
using Eigen::Vector3d;

namespace {

/// A ground robot turning left and right on a level floor for 40 s, with an IMU mounted as
/// `R_base_imu` whose driver reports gravity times `sign` and `scale`; the odometry reports the
/// base's rotation every 0.1 s.
ImuMount::Estimate learn(const gtsam::Rot3& R_base_imu_true, const gtsam::Rot3& R_base_imu_tf,
                         double sign, double scale) {
  ImuMount mount(R_base_imu_tf);
  const double hz = 100.0;
  const Vector3d f_base(0, 0, kStandardGravity);  // specific force at rest, base frame (level)
  Timestamp last_odom = 0;
  Vector3d turned = Vector3d::Zero();
  for (int i = 0; i <= 40 * hz; ++i) {
    const double t = i / hz;
    const Timestamp stamp = 1'000'000'000LL + static_cast<Timestamp>(t * 1e9);
    const Vector3d w_base(0.01 * std::sin(3 * t), 0.01 * std::cos(2 * t),
                          0.6 * std::sin(0.4 * t));  // turns, some wobble
    ImuSample s;
    s.stamp = stamp;
    s.gyro = R_base_imu_true.matrix().transpose() * w_base;
    s.accel = sign * scale * (R_base_imu_true.matrix().transpose() * f_base);
    mount.add_imu(s);
    if (i > 0) turned += w_base / hz;
    if (i % 10 == 0) {
      if (last_odom) mount.add_base_rotation(last_odom, stamp, turned, Vector3d::UnitZ());
      last_odom = stamp;
      turned.setZero();
    }
  }
  const auto e = mount.estimate();
  EXPECT_TRUE(e.has_value());
  return e.value_or(ImuMount::Estimate{});
}

}  // namespace

namespace {

/// A ground robot turning for `seconds` (`one_way`: always to the left, at a rate that varies;
/// else left and right), its IMU mounted as `R_base_imu_true` with a gyroscope bias `bias` (IMU
/// frame) and white noise on the gyroscope and the odometry; the odometry reports every second.
ImuMount::Estimate learn_turning(const gtsam::Rot3& R_base_imu_true,
                                 const gtsam::Rot3& R_base_imu_tf, const Vector3d& bias,
                                 bool one_way, double seconds = 120.0) {
  ImuMount mount(R_base_imu_tf);
  std::mt19937 rng(11);
  std::normal_distribution<double> gyro_noise(0.0, 0.01), odom_noise(0.0, 0.002);
  const double hz = 100.0;
  Timestamp last_odom = 0;
  Vector3d turned = Vector3d::Zero();
  for (int i = 0; i <= seconds * hz; ++i) {
    const double t = i / hz;
    const Timestamp stamp = 1'000'000'000LL + static_cast<Timestamp>(t * 1e9);
    const double yaw_rate = one_way ? 0.3 + 0.3 * std::sin(0.4 * t) : 0.6 * std::sin(0.4 * t);
    const Vector3d w_base(0.01 * std::sin(3 * t), 0.01 * std::cos(2 * t), yaw_rate);
    ImuSample s;
    s.stamp = stamp;
    s.gyro = R_base_imu_true.matrix().transpose() * w_base + bias +
             Vector3d(gyro_noise(rng), gyro_noise(rng), gyro_noise(rng));
    s.accel = R_base_imu_true.matrix().transpose() * Vector3d(0, 0, kStandardGravity);
    mount.add_imu(s);
    if (i > 0) turned += w_base / hz;
    if (i % 100 == 0) {
      if (last_odom)
        mount.add_base_rotation(
            last_odom, stamp, turned + Vector3d(odom_noise(rng), odom_noise(rng), odom_noise(rng)),
            Vector3d::UnitZ());
      last_odom = stamp;
      turned.setZero();
    }
  }
  const auto e = mount.estimate();
  EXPECT_TRUE(e.has_value());
  return e.value_or(ImuMount::Estimate{});
}

}  // namespace

// A gyroscope's bias, integrated over turns mostly one way, read as a tilt of the mounting: 0.01
// rad/s gave 20 deg, which replaced a right TF (audit FUS-02). Estimated with the rotation, it is
// the gyroscope's and not the mounting's.
TEST(ImuMount, AGyroBiasOnTurnsOneWayIsNotTakenForATilt) {
  const gtsam::Rot3 R = gtsam::Rot3::Yaw(-M_PI / 2);
  for (const Vector3d& bias : {Vector3d(0.01, 0, 0), Vector3d(0, -0.02, 0.005)}) {
    const auto e = learn_turning(R, R, bias, /*one_way=*/true);
    EXPECT_LT(e.tf_error_deg, 1.0) << bias.transpose();
    EXPECT_LT((e.gyro_bias - bias).norm(), 0.002) << bias.transpose();
    EXPECT_TRUE(e.tf_fits()) << bias.transpose();
  }
}

// A gyroscope that reads the turns wrong, a quarter over in one and right between them (CARLA's,
// against its own ground truth), read as a bias of 0.014 rad/s, and a sound start was said to tilt
// the map. A bias is there between the turns too: these show none, and a real one shows (ADR-0205).
TEST(ImuMount, AnErrorOfTheTurnsAloneIsNotAGyroscopesBias) {
  const auto drive = [](double turn_scale, const Vector3d& bias, bool stops) {
    ImuMount mount{gtsam::Rot3()};
    for (int i = 0; i <= 4000; ++i) {
      const Timestamp stamp = 1'000'000'000LL + i * 10'000'000LL;
      const int second = (i / 100) % 10;  // 5 s of turning, 5 s straight
      const double w = second < 5 ? 0.3 : stops ? 0.0 : 0.1;
      ImuSample s;
      s.stamp = stamp;
      // Part of the error comes once the turn is over, as CARLA's does.
      const double late = second == 5 ? 0.3 * (turn_scale - 1.0) : 0.0;
      s.gyro = Vector3d(0, 0, turn_scale * w + late) + bias;
      s.accel = Vector3d(0, 0, kStandardGravity);
      mount.add_imu(s);
      if (i > 0 && i % 100 == 0)
        mount.add_base_rotation(stamp - 1'000'000'000LL, stamp,
                                Vector3d(0, 0,
                                         (i / 100 - 1) % 10 < 5 ? 0.3
                                         : stops                ? 0.0
                                                                : 0.1),
                                Vector3d::UnitZ());
    }
    const auto e = mount.estimate();
    EXPECT_TRUE(e.has_value());
    return e.value_or(ImuMount::Estimate{});
  };
  const auto turns_off = drive(1.25, Vector3d::Zero(), /*stops=*/true);
  EXPECT_GT(turns_off.gyro_bias.norm(), 0.01);  // what the turns alone say
  EXPECT_LT(turns_off.bias_left(Vector3d::Zero()), 0.001);
  const Vector3d bias(0, 0, 0.02);
  const auto biased = drive(1.0, bias, /*stops=*/true);
  EXPECT_NEAR(biased.bias_left(Vector3d::Zero()), 0.02, 0.001);
  EXPECT_LT(biased.bias_left(bias), 0.001);  // taken off already
  // Never straight: only the turns can say it, and they do.
  const auto turning = drive(1.0, bias, /*stops=*/false);
  EXPECT_FALSE(turning.gyro_bias_quiet.has_value());
  EXPECT_NEAR(turning.bias_left(Vector3d::Zero()), 0.02, 0.001);
}

/// Scans at 10 Hz of a body that turns `turns` deg at a time, `rate` deg/s and one way then the
/// other, swaying by `sway` deg as a hand does; the gyroscope reads `reads` of it and the
/// registration errs by `error` deg a scan and follows `follows` of the sway. What is said of the
/// gyroscope, and at which second.
std::optional<std::pair<double, double>> scale_said(double reads, double sway, double error,
                                                    double follows = 1.0, double cabin_from = 1e9,
                                                    double seconds = 180.0, double turns = 90.0) {
  GyroScale scale;
  std::mt19937 rng(5);
  std::normal_distribution<double> noise(0.0, error * M_PI / 180.0);
  const double deg = M_PI / 180.0, leg = turns / 30.0 + 4.0;  // 30 deg/s, and 4 s straight on
  const auto yaw = [&](double t) {
    const double n = std::floor(t / leg);
    const double done = turns * std::clamp((t - n * leg) * 30.0 / turns, 0.0, 1.0);
    return deg * (std::fmod(n, 2.0) == 0.0 ? done : turns - done);
  };
  const auto swayed = [&](double t) -> Vector3d {
    return deg * sway * Vector3d(std::sin(5 * t), std::cos(4 * t), std::sin(6 * t));
  };
  for (double t = 0.1; t < seconds; t += 0.1) {
    const Vector3d walk(0, 0, yaw(t) - yaw(t - 0.1)), hand = swayed(t) - swayed(t - 0.1);
    Vector3d lidar = walk + follows * hand + Vector3d(noise(rng), noise(rng), noise(rng));
    if (t > cabin_from) lidar.z() *= -0.3;  // the registration follows the cabin's walls
    if (const auto said = scale.add(0.1, reads * (walk + hand), lidar)) return std::pair(*said, t);
  }
  return std::nullopt;
}

// A gyroscope that reads every turn 10 % short (an ANYmal's, in three public recordings), or 6 %
// long, is told within a couple of minutes; one within a sound one's 1 % is not (ADR-0261).
TEST(GyroScale, AGyroscopeThatReadsShortOrLongIsToldByTheTurns) {
  for (const double reads : {0.90, 1.06}) {
    const auto said = scale_said(reads, /*sway=*/2.0, /*error=*/0.3);
    ASSERT_TRUE(said) << reads;
    EXPECT_NEAR(said->first, reads, 0.03);  // its first estimate
    EXPECT_LT(said->second, 120.0);
  }
  for (const double reads : {0.99, 1.0, 1.01}) EXPECT_FALSE(scale_said(reads, 2.0, 0.3)) << reads;
}

// What is the registration's own error does not make a sound gyroscope wrong: the sway of a hand
// that it smooths (7 recordings of 16 read 3 to 7 % long by the sum of the motions), a cabin whose
// walls it follows, turns that jump by degrees. And a body that hardly turns says nothing.
TEST(GyroScale, ARegistrationThatErrsDoesNotMakeAGyroscopeWrong) {
  EXPECT_FALSE(scale_said(1.0, /*sway=*/8.0, /*error=*/0.3, /*follows=*/0.7));
  EXPECT_FALSE(scale_said(1.0, 2.0, 0.3, 1.0, /*cabin_from=*/120.0));
  EXPECT_FALSE(scale_said(1.0, 2.0, 0.3, 1.0, /*cabin_from=*/0.0));  // from the start
  EXPECT_FALSE(scale_said(1.0, 2.0, /*error=*/3.0));
  EXPECT_FALSE(scale_said(0.9, 2.0, 0.3, 1.0, 1e9, 180.0, /*turns=*/10.0));
}

// A first estimate a little off follows the stretches that come. The gyroscope's turn about the
// vertical alone (a ground robot's, before its heading is learned) is no shorter for the body's
// tilt.
TEST(GyroScale, OnceWrongItFollowsTheTurnsAndATiltDoesNotShortenIt) {
  GyroScale scale;
  double k = 1.0;
  for (int i = 0; i < 6000; ++i) {
    const double sign = i % 100 < 50 ? 1 : -1, off = i < 1000 ? 0.98 : 1.0;
    const Vector3d lidar(0.01, 0.01 * sign, 0.05 * sign);
    if (const auto reads = scale.add(0.1, k * Vector3d(0, 0, 0.9 * off * 0.05 * sign), lidar)) {
      k /= *reads;
      scale.rescale(1.0 / *reads);
    }
    if (i == 999) {
      EXPECT_NEAR(k, 1 / (0.9 * 0.98), 0.001);
    }
  }
  EXPECT_NEAR(k, 1 / 0.9, 0.006);
}

// Put right, it is not said again, and stretches from before and after count alike; a gap in the
// scans starts a stretch again.
TEST(GyroScale, PutRightItIsNotSaidAgain) {
  GyroScale scale;
  double k = 1.0;
  int said = 0;
  for (int i = 0; i < 2000; ++i) {
    const Vector3d turn(0, 0, 0.05 * (i % 100 < 50 ? 1 : -1));
    if (const auto reads = scale.add(0.1, k * 0.9 * turn, turn)) {
      ++said;
      EXPECT_NEAR(*reads, 0.9, 1e-9);
      k /= *reads;
      scale.rescale(1.0 / *reads);
    }
  }
  EXPECT_EQ(said, 1);
  GyroScale gaps;
  for (int i = 0; i < 2000; ++i)
    EXPECT_FALSE(gaps.add(i % 5 ? 0.1 : 1.0, Vector3d(0, 0, 0.045), Vector3d(0, 0, 0.05)));
}

// The turns already paired are put right with those to come: the bias of a gyroscope of another
// scale, turning one way, is its own.
TEST(ImuMount, TheTurnsPairedBeforeTheScaleArePutRightToo) {
  const auto bias_of = [](bool rescaled) {
    ImuMount mount{gtsam::Rot3()};
    const double hz = 100.0;
    Timestamp last = 0;
    Vector3d turned = Vector3d::Zero();
    for (int i = 0; i <= 60 * 100; ++i) {
      const Timestamp stamp = static_cast<Timestamp>(i / hz * 1e9);
      const Vector3d w(0, 0, 0.5 + 0.05 * std::sin(0.3 * i / hz));
      ImuSample s;
      s.stamp = stamp;
      s.gyro = 0.9 * w + Vector3d(0, 0, 0.01);
      s.accel = Vector3d(0, 0, kStandardGravity);
      mount.add_imu(s);
      if (i > 0) turned += w / hz;
      if (rescaled && i == 30 * 100) mount.rescale_gyro(1.0 / 0.9);
      if (stamp - last >= 1'000'000'000) {
        mount.add_base_rotation(last, stamp, turned, Vector3d::UnitZ());
        turned.setZero();
        last = stamp;
      }
    }
    const auto e = mount.estimate();
    return e ? e->gyro_bias.z() : 1.0;
  };
  EXPECT_NEAR(bias_of(true), 0.01 / 0.9, 0.001);
  EXPECT_GT(std::abs(bias_of(false) - 0.01), 0.02);  // the test means something
}

// What the turns cannot resolve does not make the TF wrong: a right TF fits, with noise and turns
// both ways; one off by 15 deg about a horizontal axis, which the turns show, does not.
TEST(ImuMount, TheTfIsWrongOnlyIfItLeavesClearlyMoreOfTheTurnsUnexplained) {
  const gtsam::Rot3 tf = gtsam::Rot3::Yaw(-M_PI / 2);
  const auto right = learn_turning(tf, tf, Vector3d::Zero(), /*one_way=*/false);
  EXPECT_TRUE(right.tf_fits());
  EXPECT_LT(right.turns_deg, 1.0);
  EXPECT_LT(right.residual_tf, 0.01);
  const gtsam::Rot3 off = tf * gtsam::Rot3::Roll(15.0 * M_PI / 180.0);
  const auto wrong = learn_turning(off, tf, Vector3d::Zero(), /*one_way=*/false);
  EXPECT_FALSE(wrong.tf_fits());
  EXPECT_NEAR(wrong.turns_deg, 15.0, 1.0);
  EXPECT_GT(wrong.residual_tf, 2.0 * wrong.residual + 0.03);
}

// Turning at one rate all along, a bias and a tilted mounting read the same: the TF's tilt stays.
TEST(ImuMount, TurnsAtOneRateOnlyKeepTheTfsTilt) {
  ImuMount mount{gtsam::Rot3()};
  Timestamp last = 0;
  for (int i = 0; i <= 12000; ++i) {
    const Timestamp stamp = 1'000'000'000LL + i * 10'000'000LL;
    ImuSample s;
    s.stamp = stamp;
    s.gyro = Vector3d(0, 0, 0.5);
    s.accel = Vector3d(0, 0, kStandardGravity);
    mount.add_imu(s);
    if (i % 100 == 0) {
      if (last) mount.add_base_rotation(last, stamp, Vector3d(0, 0, 0.5), Vector3d::UnitZ());
      last = stamp;
    }
  }
  const auto e = mount.estimate();
  ASSERT_TRUE(e.has_value());
  EXPECT_LT(e->turns_deg, 0.1);
  EXPECT_TRUE(e->tf_fits());
}

TEST(ImuMount, ACorrectTfAndTheRosConventionAreConfirmed) {
  const gtsam::Rot3 R = gtsam::Rot3::Yaw(-M_PI / 2);
  const auto e = learn(R, R, 1.0, 1.0);
  EXPECT_LT(e.tf_error_deg, 1.0);
  EXPECT_EQ(e.accel_sign, 1.0);
  EXPECT_NEAR(e.accel_scale, 1.0, 1e-4);
}

TEST(ImuMount, ADriverThatReportsGravityPointingDownIsDetected) {
  const gtsam::Rot3 R =
      gtsam::Rot3::Yaw(-M_PI / 2);  // the PAL Tiago's base IMU: -10.2 m/s^2 on z at rest
  const auto e = learn(R, R, -1.0, 10.2 / kStandardGravity);
  EXPECT_LT(e.tf_error_deg, 1.0);
  EXPECT_EQ(e.accel_sign, -1.0);
  EXPECT_NEAR(e.accel_scale, kStandardGravity / 10.2, 1e-4);
}

TEST(ImuMount, AnUpsideDownMountingMissingFromTheTfIsLearned) {
  const gtsam::Rot3 tf = gtsam::Rot3::Yaw(0.3);
  const gtsam::Rot3 truth = tf * gtsam::Rot3::Roll(M_PI);
  const auto e = learn(truth, tf, 1.0, 1.0);
  EXPECT_NEAR(e.tf_error_deg, 180.0, 1.0);
  EXPECT_EQ(e.accel_sign, 1.0);
  // Up and the turning axis are what a ground robot shows: the IMU's up axis lands on the base's.
  EXPECT_NEAR((e.R_base_imu.matrix() * truth.matrix().transpose() * Vector3d::UnitZ()).z(), 1.0,
              1e-3);
}

namespace {

/// A ground robot driving on a level floor for 60 s, speeding up, slowing down and turning; the IMU
/// is mounted as `R_base_imu_true`; the odometry reports, every second, the base's rotation and its
/// mean acceleration (dv/dt + w x v, base frame). `one_way`: it turns left all along (a loop
/// driven round); `odom_pitch_deg`: the odometry's up is pitched by that much against gravity;
/// `shaken`: m/s^2, a force of its own on each axis every second (vibration, an uneven floor).
ImuMount::Estimate drive(const gtsam::Rot3& R_base_imu_true, const gtsam::Rot3& R_base_imu_tf,
                         bool report_motion, bool one_way = false, double odom_pitch_deg = 0.0,
                         double shaken = 0.0) {
  const Vector3d odom_up = gtsam::Rot3::Pitch(odom_pitch_deg * M_PI / 180.0).matrix().col(2);
  ImuMount mount(R_base_imu_tf);
  const double hz = 100.0;
  Timestamp last_odom = 0;
  Vector3d turned = Vector3d::Zero(), accel_sum = Vector3d::Zero(), shake = Vector3d::Zero();
  std::mt19937 rng(7);
  std::normal_distribution<double> gauss(0.0, 1.0);
  for (int i = 0; i <= 60 * hz; ++i) {
    const double t = i / hz;
    if (shaken > 0 && i % 100 == 0) shake = shaken * Vector3d(gauss(rng), gauss(rng), 0);
    const Timestamp stamp = 1'000'000'000LL + static_cast<Timestamp>(t * 1e9);
    const double v = 0.8 + 0.5 * std::sin(0.5 * t), dv = 0.25 * std::cos(0.5 * t);
    const double wz = one_way ? 0.3 + 0.3 * std::sin(0.4 * t) : 0.6 * std::sin(0.4 * t);
    const Vector3d w_base(0, 0, wz);
    const Vector3d a_base(dv, v * wz, 0);  // dv/dt + w x v
    ImuSample s;
    s.stamp = stamp;
    s.gyro = R_base_imu_true.matrix().transpose() * w_base;
    s.accel =
        R_base_imu_true.matrix().transpose() * (a_base + shake + Vector3d(0, 0, kStandardGravity));
    mount.add_imu(s);
    if (i > 0) {
      turned += w_base / hz;
      accel_sum += a_base;
    }
    if (i % 100 == 0) {
      if (last_odom) {
        mount.add_base_rotation(last_odom, stamp, turned, Vector3d::UnitZ());
        if (report_motion) mount.add_base_motion(last_odom, stamp, accel_sum / hz, odom_up);
      }
      last_odom = stamp;
      turned.setZero();
      accel_sum.setZero();
    }
  }
  const auto e = mount.estimate();
  EXPECT_TRUE(e.has_value());
  return e.value_or(ImuMount::Estimate{});
}

}  // namespace

// A Summit XL recording: the TF gives the IMU the base's axes, the IMU reads
// x and y backwards. The turns about the vertical cannot show it; braking and the centripetal
// acceleration do, and with the TF's heading every slope read with the wrong sign (ADR-0058).
TEST(ImuMount, AnImuTurnedHalfAroundTheVerticalIsLearnedFromTheAccelerations) {
  const gtsam::Rot3 truth = gtsam::Rot3::Yaw(M_PI);
  const auto e = drive(truth, gtsam::Rot3(), true);
  EXPECT_TRUE(e.yaw_observed);
  EXPECT_NEAR(e.tf_error_deg, 180.0, 1.0);
  EXPECT_LT(gtsam::Rot3::Logmap(e.R_base_imu.between(truth)).norm() * 180.0 / M_PI, 1.0);
}

// On a shaken robot the accelerations leave more than their own size unexplained at the right
// heading (the Summit's recordings: 0.8 to 1.5 of it, and four to five times that at the TF's),
// while its turns are followed to a hundredth. It is learned: with the TF's heading its ramps read
// with the wrong sign, and a ramp down was mapped as one up.
TEST(ImuMount, AnImuTurnedHalfAroundOnAShakenRobotIsLearned) {
  const gtsam::Rot3 truth = gtsam::Rot3::Yaw(M_PI);
  const auto e = drive(truth, gtsam::Rot3(), true, false, 0.0, 0.25);
  EXPECT_GT(e.heading_residual, 0.8);
  EXPECT_LT(e.residual, 0.01);
  EXPECT_FALSE(e.stamps_off());
  EXPECT_TRUE(e.yaw_observed);
  EXPECT_LT(gtsam::Rot3::Logmap(e.R_base_imu.between(truth)).norm() * 180.0 / M_PI, 20.0);
}

TEST(ImuMount, ACorrectHeadingIsConfirmedByTheAccelerations) {
  const gtsam::Rot3 truth = gtsam::Rot3::Yaw(-M_PI / 2);
  const auto e = drive(truth, truth, true);
  EXPECT_TRUE(e.yaw_observed);
  EXPECT_LT(e.tf_error_deg, 1.0);
}

// The heading from the accelerations is resolved to about 10 deg: a correction below 20 deg
// confirms the TF rather than contradicting it (on a recorded ride an exact TF read -11.7 deg
// off and was replaced, and the gravity tracker restarted for the whole elevator ride). A larger
// one is applied.
TEST(ImuMount, AHeadingWithinTheResolutionKeepsTheTfAndALargerOneIsLearned) {
  const auto near = drive(gtsam::Rot3::Yaw(12.0 * M_PI / 180), gtsam::Rot3(), true);
  EXPECT_TRUE(near.yaw_observed);
  EXPECT_NEAR(near.yaw_deg, 12.0, 1.0);
  EXPECT_LT(near.tf_error_deg, 1.0);
  const gtsam::Rot3 truth = gtsam::Rot3::Yaw(30.0 * M_PI / 180);
  const auto far = drive(truth, gtsam::Rot3(), true);
  EXPECT_TRUE(far.yaw_observed);
  EXPECT_NEAR(far.tf_error_deg, 30.0, 1.0);
  EXPECT_LT(gtsam::Rot3::Logmap(far.R_base_imu.between(truth)).norm() * 180.0 / M_PI, 1.0);
}

// An IMU on its TF, carried by a walker (it sways 8 to 10 deg about once a second), whose stamps
// come 0.15 s late: the accelerations asked for a heading 66 deg off, which explained them less
// than none, and it was learned (audit FUS-07). The TF is kept, and it is known that nothing fits.
TEST(ImuMount, AnImuStampedLateIsNotTurnedByItsAccelerations) {
  std::vector<gtsam::Pose3> path;  // every ms
  double yaw = 0;
  gtsam::Point3 p(0, 0, 0);
  for (int i = 0; i < 121'000; ++i) {
    const double t = i * 1e-3, sway = 2 * M_PI * t;
    yaw += 1e-3 * (0.5 * std::sin(0.31 * t) + 0.35 * std::sin(0.113 * t + 1.0));
    const double roll = 0.14 * std::sin(0.9 * sway) + 0.09 * std::sin(0.27 * t);
    const double pitch = 0.17 * std::sin(0.6 * sway + 0.4) + 0.1 * std::sin(0.19 * t + 2.0);
    const gtsam::Rot3 R = gtsam::Rot3::Ypr(yaw, pitch, roll);
    p += 1e-3 * (0.7 + 0.5 * std::sin(0.43 * t) + 0.2 * std::sin(1.3 * t)) * R.matrix().col(0);
    path.emplace_back(R, p);
  }
  const auto learn_late = [&](double late_s) {
    constexpr double h = 1e-3;
    ImuMount mount{gtsam::Rot3()};
    Vector3d turned = Vector3d::Zero(), accel = Vector3d::Zero(), up = Vector3d::Zero();
    Timestamp last = 0;
    for (int i = 1; i <= 120 * 100; ++i) {
      const double t = i * 0.01;
      const size_t k = static_cast<size_t>(i) * 10;
      const gtsam::Pose3 &A = path[k - 1], &T = path[k], &B = path[k + 1];
      const Vector3d w = gtsam::Rot3::Logmap(A.rotation().between(B.rotation())) / (2 * h);
      const Vector3d a = (A.translation() + B.translation() - 2.0 * T.translation()) / (h * h);
      const Eigen::Matrix3d Rt = T.rotation().matrix().transpose();
      const auto at = [](double s) { return 1'000'000'000LL + static_cast<Timestamp>(s * 1e9); };
      ImuSample s;
      s.stamp = at(t + late_s);
      s.gyro = w;
      s.accel = Rt * (a + Vector3d(0, 0, kStandardGravity));
      mount.add_imu(s);
      turned += w * 0.01;
      accel += Rt * a * 0.01;
      up += Rt.col(2) * 0.01;
      if (i % 100 != 0) continue;
      if (last) {
        mount.add_base_rotation(last, at(t), turned, Rt.col(2));
        mount.add_base_motion(last, at(t), accel, up.normalized());
      }
      last = at(t);
      turned = accel = up = Vector3d::Zero();
      if (const auto e = mount.estimate(); e && e->yaw_observed) return *e;  // when it is used
    }
    ADD_FAILURE() << "no heading seen";
    return ImuMount::Estimate{};
  };
  const auto on_time = learn_late(0.0);
  EXPECT_FALSE(on_time.stamps_off());
  EXPECT_LT(on_time.tf_error_deg, 1.0);
  for (const double late : {0.15, 0.2}) {
    const auto e = learn_late(late);
    EXPECT_GT(std::abs(e.yaw_deg), 20.0) << late;
    EXPECT_TRUE(e.stamps_off()) << late << ": " << e.heading_residual;
    EXPECT_LT(e.tf_error_deg, 20.0) << late;
  }
}

// The odometry's attitude 2 deg off gravity (a gyroscope's bias it took in, audit FUS: 0.02 rad/s)
// leaves part of gravity in the accelerometer's horizontal force, which a loop driven one way
// correlates with the centripetal acceleration: the accelerations ask for a heading 30 deg off,
// but leave most of themselves unexplained at it, and the TF's explains them about as well. A real
// heading of 30 deg, on the same loop, leaves nothing unexplained and is learned.
TEST(ImuMount, AnOdometryTiltedOffGravityIsNotTakenForAHeading) {
  const auto tilted = drive(gtsam::Rot3(), gtsam::Rot3(), true, true, 2.0);
  EXPECT_TRUE(tilted.yaw_observed);
  EXPECT_GT(std::abs(tilted.yaw_deg), 20.0);
  EXPECT_TRUE(tilted.heading_tf_fits());
  EXPECT_LT(tilted.tf_error_deg, 1.0);
  const gtsam::Rot3 truth = gtsam::Rot3::Yaw(30.0 * M_PI / 180);
  const auto real = drive(truth, gtsam::Rot3(), true, true);
  EXPECT_FALSE(real.heading_tf_fits());
  EXPECT_NEAR(real.tf_error_deg, 30.0, 1.0);
}

// A Summit XL going gently up and down a street with its odometry's frame leaning 1.7 deg off
// gravity, or its IMU 1.2 deg in the base (ADR-0207): either leaves more in the accelerometer's
// horizontal force than the motion, and an IMU turned half around passed for its TF. The first is
// the same in the frame's axes and the second in the base's whichever way the robot heads: with the
// heading, they are told from the motion.
TEST(ImuMount, AnImuTurnedHalfAroundIsLearnedUnderALean) {
  const auto street = [](const gtsam::Rot3& truth, double frame_deg, double imu_deg,
                         bool with_heading) {
    ImuMount mount{gtsam::Rot3()};
    const double lean = frame_deg * M_PI / 180, hz = 100.0;
    const gtsam::Rot3 tilt = gtsam::Rot3::Pitch(imu_deg * M_PI / 180);  // the accelerometer's
    double heading = 0, mid = 0;
    Vector3d turned = Vector3d::Zero(), accel = Vector3d::Zero();
    for (int i = 0; i <= 500 * hz; ++i) {  // 30 s one way, 20 s turning round, the way back...
      const double t = i / hz;
      const Timestamp stamp = 1'000'000'000LL + static_cast<Timestamp>(t * 1e9);
      const double v = 1.0 + 0.2 * std::sin(0.3 * t), dv = 0.06 * std::cos(0.3 * t);
      const double wz = std::fmod(t, 50.0) < 30.0 ? 0.0 : M_PI / 20.0;
      const Vector3d a_base(dv, v * wz, 0);
      ImuSample s;
      s.stamp = stamp;
      s.gyro = truth.matrix().transpose() * Vector3d(0, 0, wz);
      s.accel =
          truth.matrix().transpose() * tilt.matrix() * (a_base + Vector3d(0, 0, kStandardGravity));
      mount.add_imu(s);
      if (i > 0) {
        turned.z() += wz / hz;
        accel += a_base / hz;
        heading += wz / hz;
      }
      if (i % 100 == 50) mid = heading;
      if (i % 100 != 0 || i == 0) continue;
      // An elevator ride halfway: the odometry starts again in a frame that leans the other way.
      if (i == 250 * 100) mount.new_frame();
      const double now = i >= 250 * 100 ? -lean : lean;
      const Vector3d up =
          gtsam::Rot3::Yaw(-mid).matrix() * Vector3d(std::sin(now), 0, std::cos(now));
      mount.add_base_rotation(stamp - 1'000'000'000LL, stamp, turned, up);
      mount.add_base_motion(stamp - 1'000'000'000LL, stamp, accel, up,
                            with_heading ? std::optional(mid) : std::nullopt);
      turned.setZero();
      accel.setZero();
    }
    const auto e = mount.estimate();
    EXPECT_TRUE(e.has_value());
    return e.value_or(ImuMount::Estimate{});
  };
  const gtsam::Rot3 around = gtsam::Rot3::Yaw(M_PI);
  for (const auto& [frame_deg, imu_deg] :
       {std::pair(1.7, 0.0), std::pair(0.0, 1.7), std::pair(1.2, 1.2)}) {
    const auto learned = street(around, frame_deg, imu_deg, true);
    EXPECT_TRUE(learned.yaw_observed) << frame_deg << ", " << imu_deg;
    EXPECT_FALSE(learned.heading_tf_fits()) << frame_deg << ", " << imu_deg;
    EXPECT_NEAR(learned.tf_error_deg, 180.0, 10.0) << frame_deg << ", " << imu_deg;
    EXPECT_LT(street(around, frame_deg, imu_deg, false).tf_error_deg, 170.0)
        << "the case needs the heading: " << frame_deg << ", " << imu_deg;
    const auto right = street(gtsam::Rot3(), frame_deg, imu_deg, true);
    EXPECT_TRUE(right.heading_tf_fits());
    EXPECT_LT(right.tf_error_deg, 1.0);
    EXPECT_LT(right.heading_residual_tf, 0.05);
  }
}

TEST(ImuMount, WithoutTheAccelerationsTheHeadingStaysTheTfs) {
  const auto e = drive(gtsam::Rot3::Yaw(M_PI), gtsam::Rot3(), false);
  EXPECT_FALSE(e.yaw_observed);
  EXPECT_LT(e.tf_error_deg, 1.0);
}

TEST(ImuMount, NothingIsLearnedWithoutTurning) {
  ImuMount mount{gtsam::Rot3()};
  for (int i = 0; i < 1000; ++i) {
    ImuSample s;
    s.stamp = 1'000'000'000LL + i * 10'000'000LL;
    s.accel = Vector3d(0, 0, kStandardGravity);
    mount.add_imu(s);
    if (i > 0 && i % 10 == 0)
      mount.add_base_rotation(s.stamp - 100'000'000LL, s.stamp, Vector3d::Zero(),
                              Vector3d::UnitZ());
  }
  EXPECT_FALSE(mount.estimate().has_value());
}

// A mounting learned while the body moves: the tracker's state is turned with the samples, so it
// stays ready and right (on a recorded ride a reset left the body without `up` for 20 m).
TEST(GravityTracker, TurnedWithALearnedMountingItStaysReadyAndRight) {
  GravityTracker g;
  const gtsam::Rot3 R_true = gtsam::Rot3::Roll(0.4);  // the IMU in the (level) base
  const Vector3d f_imu = R_true.matrix().transpose() * Vector3d(0, 0, kStandardGravity);
  Timestamp t = 1'000'000'000;
  for (int i = 0; i < 200; ++i, t += 10'000'000)
    g.add(t, f_imu, Vector3d::Zero());  // through the TF's mounting: the identity
  ASSERT_TRUE(g.up().has_value());
  g.rotate(R_true.matrix());
  ASSERT_TRUE(g.up().has_value());
  EXPECT_NEAR(g.up()->dot(Vector3d::UnitZ()), 1.0, 1e-6);
  for (int i = 0; i < 100; ++i, t += 10'000'000)  // moving: accelerating, nothing corrects it
    g.add(t, R_true.matrix() * f_imu + Vector3d(0, 6.0, 0), Vector3d::Zero());
  ASSERT_TRUE(g.up().has_value());
  EXPECT_NEAR(g.up()->dot(Vector3d::UnitZ()), 1.0, 1e-6);
}

// Reset (a new mounting): nothing is known until it settles again, and then it reads the new up,
// with nothing of the old specific force in its low-pass.
TEST(GravityTracker, AfterAResetItSettlesOnTheNewUp) {
  GravityTracker g;
  Timestamp t = 1'000'000'000;
  for (int i = 0; i < 300; ++i, t += 10'000'000)
    g.add(t, Vector3d(0, 0, kStandardGravity), Vector3d::Zero());
  ASSERT_TRUE(g.up().has_value());
  g.reset();
  EXPECT_FALSE(g.up().has_value());
  const Vector3d up = gtsam::Rot3::Pitch(0.3).matrix().transpose() * Vector3d::UnitZ();
  for (int i = 0; i < 300; ++i, t += 10'000'000) g.add(t, kStandardGravity * up, Vector3d::Zero());
  ASSERT_TRUE(g.up().has_value());
  EXPECT_LT(std::acos(std::clamp(g.up()->dot(up), -1.0, 1.0)) * 180.0 / M_PI, 0.5);
}

// The clock set back 15 s: what it had found holds, and goes on being followed. By the old clock,
// nothing was until the new one had caught up (audit FUS-01).
TEST(GravityTracker, AClockSetBackKeepsTheVertical) {
  GravityTracker g;
  Timestamp t = 100'000'000'000;
  for (int i = 0; i < 300; ++i, t += 10'000'000)
    g.add(t, Vector3d(0, 0, kStandardGravity), Vector3d::Zero());
  ASSERT_TRUE(g.up().has_value());
  t -= 15'000'000'000;
  g.clock_set_back(t);
  EXPECT_TRUE(g.up().has_value());
  const double rate = 0.2;  // rad/s, rolling
  double roll = 0.0;
  for (int i = 0; i < 200; ++i, t += 10'000'000) {
    roll += rate * 0.01;
    const Vector3d up = gtsam::Rot3::Roll(roll).matrix().transpose() * Vector3d::UnitZ();
    g.add(t, kStandardGravity * up, Vector3d(rate, 0, 0));
  }
  const Vector3d up = gtsam::Rot3::Roll(roll).matrix().transpose() * Vector3d::UnitZ();
  ASSERT_TRUE(g.up().has_value());
  EXPECT_LT(std::acos(std::clamp(g.up()->dot(up), -1.0, 1.0)) * 180.0 / M_PI, 1.0);
}

// A start that moves (turning in its first second): up waits three time constants for the
// attitude, but a provisional up is there once settled, within a degree of the truth when the
// gyroscope has no bias, for the rides to be measured (VERIFY-01, ADR-0157). At rest both are
// ready at once and the same.
TEST(GravityTracker, AStartThatMovesHasAProvisionalUpOnceSettled) {
  GravityTracker moving;
  Timestamp t = 1'000'000'000;
  for (int i = 0; i < 300; ++i, t += 10'000'000)
    moving.add(t, Vector3d(0, 0, kStandardGravity), Vector3d(0, 0, i < 100 ? 0.5 : 0.0));
  EXPECT_FALSE(moving.up().has_value());
  ASSERT_TRUE(moving.up_provisional().has_value());
  EXPECT_LT(std::acos(std::clamp(moving.up_provisional()->dot(Vector3d::UnitZ()), -1.0, 1.0)) *
                180.0 / M_PI,
            1.0);
  GravityTracker early;
  Timestamp e = 1'000'000'000;
  for (int i = 0; i < 50; ++i, e += 10'000'000)
    early.add(e, Vector3d(0, 0, kStandardGravity), Vector3d(0, 0, 0.5));
  EXPECT_FALSE(early.up_provisional().has_value());  // still settling
  GravityTracker still;
  Timestamp r = 1'000'000'000;
  for (int i = 0; i < 300; ++i, r += 10'000'000)
    still.add(r, Vector3d(0, 0, kStandardGravity), Vector3d::Zero());
  ASSERT_TRUE(still.up().has_value());
  ASSERT_TRUE(still.up_provisional().has_value());
  EXPECT_EQ(*still.up(), *still.up_provisional());
  // The odometry saw the body move in that second (set_moved): the IMU as still, no rest
  // (ADR-0243).
  GravityTracker smooth;
  smooth.set_moved();
  Timestamp s = 1'000'000'000;
  for (int i = 0; i < 300; ++i, s += 10'000'000)
    smooth.add(s, Vector3d(1.5, 0, kStandardGravity), Vector3d::Zero());
  EXPECT_FALSE(smooth.up().has_value());
  EXPECT_TRUE(smooth.up_provisional().has_value());
}

// A ground robot whose recording starts as it drives off (re-audit A18, D-3, ADR-0164): no rest, so
// the gyroscope's bias is not the mean of a still first second but what the loop's integral learns.
// At the 10 s time constant it had learned half of it when up() was ready at 31 s, and the vertical
// stayed ~0.5 deg off (a Summit XL: its LiDAR odometry, bounded by it, descended 1 m in 100 s on a
// level floor and opened a ramp the same recording started at rest did not).
TEST(GravityTracker, AStartThatMovesHasLearnedTheGyroscopesBiasWhenUpIsReady) {
  const double hz = 100.0;
  const Vector3d bias(0.1 * M_PI / 180.0, -0.05 * M_PI / 180.0, 0.0);  // rad/s, a MEMS's
  GravityTracker g;
  g.set_fast_convergence(true);  // a ground robot's
  double at_ready = -1, later = -1;
  for (int i = 0; i <= 60 * hz; ++i) {
    const double t = i / hz;
    const Vector3d rate = bias + Vector3d(0, 0, t < 1.0 ? 0.3 : 0.0);  // turning as it starts
    g.add(1'000'000'000LL + static_cast<Timestamp>(t * 1e9), Vector3d(0, 0, kStandardGravity),
          rate);
    const auto up = g.up();
    if (!up) continue;
    const double err = std::acos(std::clamp(up->dot(Vector3d::UnitZ()), -1.0, 1.0)) * 180.0 / M_PI;
    if (at_ready < 0) at_ready = err;
    later = std::max(later, err);
  }
  ASSERT_GE(at_ready, 0.0);
  EXPECT_LT(at_ready, 0.2);  // deg
  EXPECT_LT(later, 0.2);
}

// A hand-held rig that starts walking with a gyroscope bias of 0.02 rad/s: its loop keeps the 10 s
// time constant, and at 31 s its integral had learned half of the bias, up 6 deg off; the odometry,
// bounded by it, climbed a false floor (re-audit C11). Told to wait for the bias the turns show, up
// is ready only once the integral has learned it within what they resolve, and half as far off.
// Without turns, it waits three time constants more for them, then no longer.
TEST(GravityTracker, AStartThatMovesWaitsForTheBiasTheTurnsShow) {
  const double hz = 100.0;
  const Vector3d bias(0.02, 0.0, 0.0);  // rad/s
  const auto run = [&](bool wait, std::optional<double>& ready_s, double& err_at_ready) {
    GravityTracker g;
    g.set_wait_for_turns_bias(wait);
    for (int i = 0; i <= 240 * hz; ++i) {
      const double t = i / hz;
      const Vector3d rate = bias + Vector3d(0, 0, t < 1.0 ? 0.3 : 0.0);  // turning as it starts
      g.add(1'000'000'000LL + static_cast<Timestamp>(t * 1e9), Vector3d(0, 0, kStandardGravity),
            rate);
      if (t >= 40.0) g.set_turns_bias(bias);  // 180 deg of turning by then
      const auto up = g.up();
      if (!up || ready_s) continue;
      ready_s = t;
      err_at_ready = std::acos(std::clamp(up->dot(Vector3d::UnitZ()), -1.0, 1.0)) * 180.0 / M_PI;
    }
  };
  std::optional<double> plain_s, waited_s;
  double plain_err = 0, waited_err = 0;
  run(false, plain_s, plain_err);
  run(true, waited_s, waited_err);
  ASSERT_TRUE(plain_s && waited_s);
  EXPECT_LT(*plain_s, 32.0);
  EXPECT_GT(plain_err, 2.0) << "ready at " << *plain_s << " s";
  EXPECT_GT(*waited_s, 40.0);
  EXPECT_LT(waited_err, 0.6 * plain_err) << "ready at " << *waited_s << " s";
  GravityTracker never_turned;
  never_turned.set_wait_for_turns_bias(true);
  std::optional<double> gave_up_s;
  for (int i = 0; i <= 90 * hz && !gave_up_s; ++i) {
    const double t = i / hz;
    never_turned.add(1'000'000'000LL + static_cast<Timestamp>(t * 1e9),
                     Vector3d(0, 0, kStandardGravity), bias + Vector3d(0, 0, t < 1.0 ? 0.3 : 0.0));
    if (never_turned.up()) gave_up_s = t;
  }
  ASSERT_TRUE(gave_up_s);
  EXPECT_NEAR(*gave_up_s, 61.0, 0.5);
}

// Started at rest, the bias is the first second's mean: nothing to wait for.
TEST(GravityTracker, AStartAtRestDoesNotWaitForTheTurns) {
  GravityTracker g;
  g.set_wait_for_turns_bias(true);
  Timestamp t = 1'000'000'000;
  for (int i = 0; i < 300; ++i, t += 10'000'000)
    g.add(t, Vector3d(0, 0, kStandardGravity), Vector3d(0.02, 0, 0));
  EXPECT_FALSE(g.waiting_for_turns_bias());
  EXPECT_TRUE(g.up().has_value());
}

// A start in a turn: the first second's specific force leans by the centripetal acceleration,
// which the IMU alone cannot tell from gravity, so that provisional up does not bound the attitude
// (ADR-0164); a start that drives straight, or turns only a little, has one that can.
TEST(GravityTracker, AStartInATurnIsSaidAndAStraightOneIsNot) {
  const auto settle = [](double wz) {
    GravityTracker g;
    Timestamp t = 1'000'000'000;
    for (int i = 0; i < 300; ++i, t += 10'000'000)
      g.add(t, Vector3d(0, 0, kStandardGravity), Vector3d(0.01, 0, wz));
    return g;
  };
  EXPECT_TRUE(settle(0.5).settled_turning());
  EXPECT_FALSE(settle(0.1).settled_turning());
  EXPECT_FALSE(settle(0.0).settled_turning());
}

TEST(GravityTracker, FollowsATiltAndIgnoresTheRobotsOwnAcceleration) {
  GravityTracker g;
  const double hz = 100.0;
  double pitch = 0, worst_deg = 0;
  const auto error_deg = [&] {
    const Vector3d expected = gtsam::Rot3::Pitch(pitch).matrix().transpose() * Vector3d::UnitZ();
    return std::acos(std::clamp(g.up()->dot(expected), -1.0, 1.0)) * 180.0 / M_PI;
  };
  for (int i = 0; i <= 10 * hz; ++i) {
    const double t = i / hz;
    const double rate =
        (t > 3 && t < 4) ? 0.1 : 0.0;  // pitches up by 0.1 rad (a ramp) between 3 and 4 s
    pitch += rate / hz;
    const gtsam::Rot3 R_wb = gtsam::Rot3::Pitch(pitch);
    Vector3d f = R_wb.matrix().transpose() * Vector3d(0, 0, kStandardGravity);
    if (t > 6 && t < 7)
      f += Vector3d(1.0, 0, 0);  // accelerating forward for a second (a robot starting): not a tilt
    g.add(1'000'000'000LL + static_cast<Timestamp>(t * 1e9), f, Vector3d(0, rate, 0));
    if (t > 2 && g.up()) worst_deg = std::max(worst_deg, error_deg());
  }
  ASSERT_TRUE(g.up().has_value());
  EXPECT_LT(error_deg(), 0.5);  // the ramp's tilt, carried by the gyroscope
  EXPECT_LT(worst_deg, 0.75);   // the acceleration (5.8 deg of apparent tilt) moved it little
}

// A person's gait as the IMU of a hand-held sensor feels it: a vertical bounce of a few m/s^2 at
// two steps a second with its harmonic (the heel strike), a fore-and-aft surge, and the pitch
// that goes with them. Fed sample by sample, gated by their magnitude, only some phases of the
// step corrected the tracker, and their mean was tilted by the surge (several degrees on a
// recorded walk); low-passed in the turning body, the gait averages out.
TEST(GravityTracker, AWalkingGaitDoesNotTiltIt) {
  GravityTracker g;
  const double hz = 200.0, w = 2.0 * M_PI * 2.0;
  double worst_deg = 0;
  for (int i = 0; i <= static_cast<int>(60 * hz); ++i) {
    const double t = i / hz;
    const double pitch = 0.05 * std::sin(w * t + 1.0), rate = 0.05 * w * std::cos(w * t + 1.0);
    const Vector3d a_world(1.0 * std::sin(w * t + 0.4), 0,
                           2.5 * std::sin(w * t) + 1.2 * std::sin(2 * w * t + 0.7));
    const gtsam::Rot3 R_wb = gtsam::Rot3::Pitch(pitch);
    const Vector3d f = R_wb.matrix().transpose() * (a_world + Vector3d(0, 0, kStandardGravity));
    g.add(1'000'000'000LL + static_cast<Timestamp>(t * 1e9), f, Vector3d(0, rate, 0));
    if (t > 20 && g.up()) {
      const Vector3d expected = R_wb.matrix().transpose() * Vector3d::UnitZ();
      worst_deg = std::max(worst_deg,
                           std::acos(std::clamp(g.up()->dot(expected), -1.0, 1.0)) * 180.0 / M_PI);
    }
  }
  EXPECT_LT(worst_deg, 0.85);  // 1.2 deg sample by sample
}

// A car round a spiral ramp, as on a recorded car park: 25 deg/s at 5 m/s for a minute, 3.5 deg
// up the ramp. The centripetal acceleration, 2.2 m/s^2 sideways, lasts longer than the time
// constant and does not change the specific force's magnitude much (2 %): up leaned into the turn.
// Given by the odometry's mean turn it is taken out; one older than the hold is not used.
TEST(GravityTracker, ATurnHeldLongerThanItsTimeConstantDoesNotLeanItOnceTakenOut) {
  const double hz = 250.0, w = 25.0 * M_PI / 180.0, speed = 5.0, slope = 3.5 * M_PI / 180.0;
  const gtsam::Rot3 R_wb = gtsam::Rot3::Pitch(-slope);  // nose up, the base's z off the vertical
  const Vector3d gyro =
      R_wb.matrix().transpose() * Vector3d(0, 0, w);  // turning about the vertical
  const Vector3d v_base(speed, 0, 0);
  const Vector3d up_true = R_wb.matrix().transpose() * Vector3d::UnitZ();
  const Vector3d a_turn = gyro.cross(v_base);
  const Vector3d f = up_true * kStandardGravity + a_turn;  // the IMU's specific force
  const auto lean_deg = [&](const GravityTracker& g) {
    return std::acos(std::clamp(g.up()->dot(up_true), -1.0, 1.0)) * 180.0 / M_PI;
  };
  GravityTracker plain, given, stale;
  Timestamp t = 1'000'000'000;
  for (int i = 0; i < 2 * hz; ++i, t += static_cast<Timestamp>(1e9 / hz))  // parked, then off
    for (auto* g : {&plain, &given, &stale})
      g->add(t, up_true * kStandardGravity, Vector3d::Zero());
  stale.set_turn_acceleration(t, a_turn);  // once, at the start, never again
  for (int i = 0; i < 60 * hz; ++i, t += static_cast<Timestamp>(1e9 / hz)) {
    if (i % 25 == 0) given.set_turn_acceleration(t, a_turn);  // the odometry, at 10 Hz
    for (auto* g : {&plain, &given, &stale}) g->add(t, f, gyro);
  }
  ASSERT_TRUE(plain.up() && given.up() && stale.up());
  EXPECT_GT(lean_deg(plain), 5.0);  // towards atan(2.2 / 9.8) = 12.6 deg (the bias term takes some)
  EXPECT_LT(lean_deg(given), 0.3);  // the ramp's own tilt, kept
  EXPECT_GT(lean_deg(stale), 5.0);  // a turn from a minute ago says nothing of the one now
  // A mounting learned meanwhile: the samples come turned, the turn goes on (the odometry's, in the
  // base frame, which the samples' frame now is).
  const Eigen::Matrix3d dR = gtsam::Rot3::Yaw(M_PI).matrix();
  given.rotate(dR);
  for (int i = 0; i < 25 * 20; ++i, t += static_cast<Timestamp>(1e9 / hz)) {
    if (i % 25 == 0) given.set_turn_acceleration(t, dR * a_turn);
    given.add(t, dR * f, dR * gyro);
  }
  EXPECT_LT(std::acos(std::clamp(given.up()->dot(dR * up_true), -1.0, 1.0)) * 180.0 / M_PI, 0.3);
}

// A corner driven: 1.5 s of turning, too short to be taken out (the estimate's noise cost more than
// it gave), but the accelerometer is held back meanwhile, its low-pass taking none of the turn:
// nothing of it is left, whatever the estimate's size and direction, and whether the IMU's heading
// is known or not. Leaning with it as before, a car's starts and stops of 2-3 s at 3 m/s^2 tilted
// up by up to 6 deg, and the LiDAR with it (ADR-0166). Unknown, up leans as before.
TEST(GravityTracker, AShortTurnHoldsTheAccelerometerBack) {
  const double hz = 250.0, w = 1.0;
  const Vector3d gyro(0, 0, w), v(1.4, 0, 0);
  const Vector3d g_up(0, 0, kStandardGravity);
  GravityTracker exact, wrong, plain, held;
  const std::vector<GravityTracker*> all{&exact, &wrong, &plain, &held};
  Timestamp t = 1'000'000'000;
  const auto step = [&](const Vector3d& f, const Vector3d& rate) {
    for (auto* g : all) g->add(t, f, rate);
    t += static_cast<Timestamp>(1e9 / hz);
  };
  for (int i = 0; i < 2 * hz; ++i) step(g_up, Vector3d::Zero());
  for (int i = 0; i < 1.5 * hz; ++i) {
    if (i % 25 == 0) {
      exact.set_turn_acceleration(t, gyro.cross(v));
      wrong.set_turn_acceleration(t, Vector3d(0, -3.0, 0));  // the other way, and twice as large
      held.set_turn_acceleration(t, gyro.cross(v), /*aligned=*/false);
    }
    step(g_up + gyro.cross(v), gyro);
  }
  for (int i = 0; i < 2 * hz; ++i) step(g_up, Vector3d::Zero());  // straight on
  const auto lean = [](const GravityTracker& g) {
    return std::acos(std::clamp(g.up()->z(), -1.0, 1.0)) * 180.0 / M_PI;
  };
  for (auto* g : all) ASSERT_TRUE(g->up());
  EXPECT_GT(lean(plain), 0.5);  // 0.9 deg left by the turn, fading with the time constant
  EXPECT_LT(lean(plain), 1.5);
  for (const auto* g : {&exact, &wrong, &held}) EXPECT_LT(lean(*g), 0.1);
}

// An accelerometer at its full scale reads a force that is not the one felt (ADR-0187): the samples
// said so are not read, and the gyroscope carries up through them, as through a turn.
TEST(GravityTracker, ASaturatedForceIsNotReadAndTheGyroscopeCarriesUp) {
  const double hz = 200.0;
  GravityTracker plain, held;
  double pitch = 0;
  Timestamp t = 1'000'000'000;
  const auto step = [&](double rate, const Vector3d& wrong, bool valid) {
    pitch += rate / hz;
    const Vector3d f =
        gtsam::Rot3::Pitch(pitch).matrix().transpose() * Vector3d(0, 0, kStandardGravity);
    plain.add(t, f + wrong, Vector3d(0, rate, 0));
    held.add(t, f + wrong, Vector3d(0, rate, 0), valid);
    t += static_cast<Timestamp>(1e9 / hz);
  };
  for (int i = 0; i < 2 * hz; ++i) step(0.0, Vector3d::Zero(), true);
  // Pitching up 0.1 rad over five seconds, every other sample clipped 3 m/s^2 short on x.
  for (int i = 0; i < 5 * hz; ++i) {
    const bool clipped = i % 2 == 0;
    step(0.02, clipped ? Vector3d(-3.0, 0, 0) : Vector3d::Zero(), !clipped);
  }
  const auto error_deg = [&](const GravityTracker& g) {
    const Vector3d expected = gtsam::Rot3::Pitch(pitch).matrix().transpose() * Vector3d::UnitZ();
    return std::acos(std::clamp(g.up()->dot(expected), -1.0, 1.0)) * 180.0 / M_PI;
  };
  ASSERT_TRUE(plain.up() && held.up());
  EXPECT_GT(error_deg(plain), 1.0) << error_deg(held);
  EXPECT_LT(error_deg(held), 0.3) << error_deg(plain);
}

// A car's acceleration and braking as the odometry gives them: its velocity's change over the last
// second, late by half of it. The specific force the tracker took before the hold started, kept
// through it, pulled up when the hold ended: a car that stopped leaned 1.8 deg at rest on CARLA's
// Town05, its IMU perfect (ADR-0166).
TEST(GravityTracker, ACarThatStopsDoesNotLeanByWhatItTookBeforeTheOdometrySawIt) {
  const double hz = 250.0;
  const Vector3d g_up(0, 0, kStandardGravity);
  GravityTracker g;
  Timestamp t = 1'000'000'000;
  const Timestamp lag = 500'000'000;
  std::vector<std::pair<Timestamp, Vector3d>> told;  // the true acceleration, told late
  double worst = 0;
  const auto lean = [&] { return std::acos(std::clamp(g.up()->z(), -1.0, 1.0)) * 180.0 / M_PI; };
  const auto run = [&](double seconds, const Vector3d& a) {
    for (int i = 0; i < seconds * hz; ++i, t += static_cast<Timestamp>(1e9 / hz)) {
      told.emplace_back(t, a);
      if (i % 25 == 0) {
        Vector3d late = Vector3d::Zero();
        for (const auto& [s, v] : told)
          if (s <= t - lag) late = v;
        g.set_turn_acceleration(t, late);
      }
      g.add(t, g_up + a, Vector3d::Zero());
      if (g.up()) worst = std::max(worst, lean());
    }
  };
  run(2.0, Vector3d::Zero());
  for (int lap = 0; lap < 3; ++lap) {
    run(2.0, Vector3d(3.0, 0, 0));   // away
    run(3.0, Vector3d::Zero());      // on at a steady speed
    run(2.0, Vector3d(-3.0, 0, 0));  // braking
    run(3.0, Vector3d::Zero());      // stopped
  }
  ASSERT_TRUE(g.up());
  EXPECT_LT(lean(), 0.1);
  EXPECT_LT(worst, 0.3);
}

// A car speeding up and slowing down gently, under kTurnAccel: nothing held it back, and up leaned
// toward each acceleration with the time constant. While the odometry says the base accelerates,
// samples that lean from up are not taken (ADR-0166).
TEST(GravityTracker, AGentleAccelerationTheOdometrySeesDoesNotLeanIt) {
  const double hz = 250.0;
  const Vector3d g_up(0, 0, kStandardGravity);
  GravityTracker g;
  Timestamp t = 1'000'000'000;
  const Timestamp lag = 500'000'000;
  std::vector<std::pair<Timestamp, Vector3d>> told;
  double worst = 0;
  const auto lean = [&] { return std::acos(std::clamp(g.up()->z(), -1.0, 1.0)) * 180.0 / M_PI; };
  const auto run = [&](double seconds, const Vector3d& a) {
    for (int i = 0; i < seconds * hz; ++i, t += static_cast<Timestamp>(1e9 / hz)) {
      told.emplace_back(t, a);
      if (i % 25 == 0) {
        Vector3d late = Vector3d::Zero();
        for (const auto& [s, v] : told)
          if (s <= t - lag) late = v;
        g.set_turn_acceleration(t, late);
      }
      g.add(t, g_up + a, Vector3d::Zero());
      if (g.up()) worst = std::max(worst, lean());
    }
  };
  run(2.0, Vector3d::Zero());
  for (int lap = 0; lap < 3; ++lap) {
    run(6.0, Vector3d(0.25, 0, 0));
    run(4.0, Vector3d::Zero());
    run(6.0, Vector3d(-0.25, 0, 0));
    run(4.0, Vector3d::Zero());
  }
  ASSERT_TRUE(g.up());
  EXPECT_LT(worst, 0.2);
}

// A turn held back, the gyroscope off by its scale and axes (CARLA's leaned up 1 deg in a 3 s
// turn), then a stop: once the odometry has been quiet for a second, up follows the accelerometer
// within kQuietTauS, and the lean is gone before the car drives on. At the loop's time constant
// most of it was left (ADR-0166).
TEST(GravityTracker, WhatAHeldTurnLeftIsGoneAtTheNextStop) {
  const double hz = 250.0;
  const Vector3d g_up(0, 0, kStandardGravity), side(0, 2.0, 0);
  GravityTracker g;
  Timestamp t = 1'000'000'000;
  const auto run = [&](double seconds, const Vector3d& a, const Vector3d& gyro_error) {
    for (int i = 0; i < seconds * hz; ++i, t += static_cast<Timestamp>(1e9 / hz)) {
      if (i % 25 == 0) g.set_turn_acceleration(t, a, /*aligned=*/false);
      g.add(t, g_up + a, gyro_error);
    }
  };
  const auto lean = [&] { return std::acos(std::clamp(g.up()->z(), -1.0, 1.0)) * 180.0 / M_PI; };
  run(2.0, Vector3d::Zero(), Vector3d::Zero());
  run(3.0, side, Vector3d(0.006, 0, 0));  // held back: the gyroscope alone, 1 deg off
  ASSERT_TRUE(g.up());
  EXPECT_GT(lean(), 0.8);
  run(5.0, Vector3d::Zero(), Vector3d::Zero());  // stopped
  EXPECT_LT(lean(), 0.3);
}

// A ground robot whose IMU vibrates (a Summit XL's: 0.06 m/s^2/sqrt(Hz)) and whose odometry's
// acceleration is never quite quiet: its specific force leaves the tenth-of-a-second low-pass by
// more than kQuietAccel all the time. Held back on that, up was the gyroscope's alone, and a bias
// that came after the start tilted it (Summit E2: a false ramp of 1.25 m). The gate's threshold
// is over the force's own noise (ADR-0166).
TEST(GravityTracker, AVibratingImuIsNotHeldBackByItsOwnNoise) {
  const double hz = 200.0;
  const Vector3d g_up(0, 0, kStandardGravity);
  std::mt19937 rng(7);
  std::normal_distribution<double> vib(0.0, 0.06 * std::sqrt(hz)), odo(0.0, 0.12);
  GravityTracker g;
  Timestamp t = 1'000'000'000;
  for (int i = 0; i < 120 * hz; ++i, t += static_cast<Timestamp>(1e9 / hz)) {
    if (i % 20 == 0) g.set_turn_acceleration(t, Vector3d(odo(rng), odo(rng), 0));
    const Vector3d gyro = i < 2 * hz ? Vector3d::Zero() : Vector3d(0.005, 0, 0);  // a bias after
    g.add(t, g_up + Vector3d(vib(rng), vib(rng), vib(rng)), gyro);
  }
  ASSERT_TRUE(g.up());
  EXPECT_LT(std::acos(std::clamp(g.up()->z(), -1.0, 1.0)) * 180.0 / M_PI, 1.0);
}

// A ground robot's IMU whose heading on the base is not known yet (its samples may be turned about
// the vertical): the turn's acceleration cannot be taken out, but while it is large the
// accelerometer does not correct up, which the gyroscope carries. A slow turn corrects as before.
TEST(GravityTracker, NotAlignedYetAFastTurnHoldsTheAccelerometerBack) {
  const double hz = 250.0, w = 25.0 * M_PI / 180.0;
  const Eigen::Matrix3d turned = gtsam::Rot3::Yaw(M_PI).matrix();  // the TF's heading, half round
  const Vector3d gyro(0, 0, w), v_true(5.0, 0, 0);
  const Vector3d f = turned * (Vector3d(0, 0, kStandardGravity) + gyro.cross(v_true));
  GravityTracker held, slow;
  Timestamp t = 1'000'000'000;
  for (int i = 0; i < 2 * hz; ++i, t += static_cast<Timestamp>(1e9 / hz))
    for (auto* g : {&held, &slow}) g->add(t, Vector3d(0, 0, kStandardGravity), Vector3d::Zero());
  for (int i = 0; i < 60 * hz; ++i, t += static_cast<Timestamp>(1e9 / hz)) {
    if (i % 25 == 0) {
      held.set_turn_acceleration(t, gyro.cross(v_true), /*aligned=*/false);
      slow.set_turn_acceleration(t, Vector3d(0, 0.004, 0), /*aligned=*/false);  // a slow turn
    }
    held.add(t, f, turned * gyro);
    slow.add(t, f, turned * gyro);
  }
  ASSERT_TRUE(held.up() && slow.up());
  EXPECT_LT(std::acos(std::clamp(held.up()->z(), -1.0, 1.0)) * 180.0 / M_PI, 0.3);
  EXPECT_GT(std::acos(std::clamp(slow.up()->z(), -1.0, 1.0)) * 180.0 / M_PI, 5.0);
}

// The IMU's up against the floor at headings all round: an offset of the IMU (it turns with the
// body) is learned; a sloping floor (fixed in the world: in the body it turns the other way with
// the heading) cancels; at one heading the two cannot be told apart and nothing is learned.
TEST(TiltOffset, LearnsTheIMUsOwnOffsetAndNotASlope) {
  const Vector3d body(0.02, -0.01, 0);
  TiltOffset own, slope, one_way, beyond;
  for (int i = 0; i < 120; ++i) {
    const double yaw = 2.0 * M_PI * i / 40.0;  // three turns
    own.add(body, yaw);
    const Vector3d world(0.03, 0, 0);
    slope.add(gtsam::Rot3::Yaw(-yaw).matrix() * world, yaw);
    one_way.add(body, 0.3);
    beyond.add(Vector3d(0.07, 0, 0), yaw);  // 4 deg: a TF to fix, not learned
  }
  EXPECT_NEAR(own.offset().x(), 0.02, 1e-9);
  EXPECT_NEAR(own.offset().y(), -0.01, 1e-9);
  EXPECT_LT(slope.offset().norm(), 0.005);
  EXPECT_EQ(one_way.offset().norm(), 0.0);
  EXPECT_EQ(beyond.offset().norm(), 0.0);
}

namespace {
// Looks a second apart along a level straight, a corner to the left in 4 s and another straight,
// with the IMU tilted by `imu`, its gyroscope with it or not.
MountingTilt corner(const gtsam::Rot3& imu, bool gyro_too, int looks = 34, double scatter = 0.002) {
  MountingTilt t;
  double before = 0.0;
  for (int i = 0; i < looks; ++i) {
    const double yaw = std::clamp((i - 15) / 4.0, 0.0, 1.0) * M_PI / 2;
    const Vector3d by_odometry(0, 0, yaw - before);
    const Vector3d by_gyro = gyro_too ? Vector3d(imu.matrix() * by_odometry) : by_odometry;
    before = yaw;
    const Vector3d noise(scatter * (i % 3 - 1), 0, 0);
    t.add(imu.matrix() * Vector3d::UnitZ() - Vector3d::UnitZ() + noise, yaw, by_gyro, by_odometry);
  }
  return t;
}
}  // namespace

TEST(MountingTilt, OneCornerShowsAnImuTiltedOnTheBase) {
  const gtsam::Rot3 pitched = gtsam::Rot3::Pitch(-5.0 * M_PI / 180.0);
  const auto t = corner(pitched, true).tilt();
  ASSERT_TRUE(t);
  EXPECT_NEAR(std::asin(t->norm()) * 180.0 / M_PI, 5.0, 0.2);
  EXPECT_LT(t->x(), 0.0);
  // Before the corner it cannot be told from a slope, and 2 deg may be the accelerometer's.
  EXPECT_FALSE(corner(pitched, true, 15).tilt());
  EXPECT_FALSE(corner(gtsam::Rot3::Pitch(-2.0 * M_PI / 180.0), true).tilt());
  // Looks that scatter by 3 deg, as at stairs, are too few.
  EXPECT_FALSE(corner(pitched, true, 34, 0.05).tilt());
}

TEST(MountingTilt, IsNeitherTheAccelerometersNorTheGrounds) {
  // The accelerometer alone: the gyroscope turns about the odometry's axis.
  const MountingTilt offset = corner(gtsam::Rot3::Pitch(-5.0 * M_PI / 180.0), false);
  EXPECT_FALSE(offset.turns_show(Vector3d(-0.087, 0, 0)));
  EXPECT_FALSE(offset.tilt());
  // Up by the IMU against a floor that leans in the world, first a 6 deg ramp and then level, and
  // the odometry held to the IMU's up: nothing the body carries.
  MountingTilt ramp, wound;
  for (int i = 0; i < 60; ++i) {
    const double yaw = i < 30 ? 0.0 : M_PI / 2;
    const Vector3d turn(0, 0, i == 30 ? M_PI / 2 : 0.0);
    ramp.add(Vector3d(i < 30 ? 0.105 : 0.0, 0, 0), yaw, turn, turn);
    // A helical ramp: the same lean in the body at every heading, and gyroscope and odometry alike.
    const Vector3d round(0.02, 0, 0.2);
    wound.add(Vector3d(0.105, 0, 0), 0.2 * i, round, round);
  }
  EXPECT_FALSE(ramp.tilt());
  EXPECT_FALSE(wound.tilt());
}

// The odometry's frame leans 1.6 deg in the first metres, the IMU (half around on the base, itself
// tilted by 1 deg) sees no tilt: that slope is the frame's. On a ramp both tilt, and none is.
TEST(FrameLean, IsWhatTheIMUDoesNotSeeOfTheOdometrysTilt) {
  const Eigen::Matrix3d mount = (gtsam::Rot3::Yaw(M_PI) * gtsam::Rot3::Roll(0.0175)).matrix();
  const Vector3d z = Vector3d::UnitZ();
  const double lean = 1.6 * M_PI / 180.0, ramp = 4.8 * M_PI / 180.0;
  FrameLean leaned, climbing, tilted;
  double by_lean = 0, by_ramp = 0, by_much = 0, most = 0;
  for (int i = 0; i < 200; ++i) {
    const Timestamp t = 1'000'000'000 + i * 100'000'000LL;
    const double on = i < 20 ? 0.0 : 1.0, yaw = 0.02 * i;  // turning as it goes
    // Fixed in the world, the lean turns in the base with the heading.
    const Vector3d up_lean =
        (gtsam::Rot3::Pitch(on * lean) * gtsam::Rot3::Yaw(yaw)).matrix().transpose() * z;
    const Vector3d up_ramp = gtsam::Rot3::Pitch(-on * ramp).matrix().transpose() * z;
    by_lean = leaned.add(t, mount * z, up_lean);
    by_ramp = climbing.add(t, mount * up_ramp, up_ramp);
    most = std::max(most, by_ramp);
    by_much = tilted.add(t, mount * z,
                         gtsam::Rot3::Pitch(0.2).matrix().transpose() * z * on + z * (1 - on));
  }
  EXPECT_NEAR(by_lean, std::tan(lean), 1e-3);
  EXPECT_LT(most, 1e-6);
  EXPECT_NEAR(by_much, std::tan(FrameLean::kMaxDeg * M_PI / 180.0), 1e-9);  // bounded
  leaned.restart();  // levelled anew: what it leans from now on
  EXPECT_EQ(leaned.add(30'000'000'000, mount * z, z), 0.0);
}

namespace {

/// A hand-held sensor turning about the vertical while it tilts back and forth by up to 40 deg,
/// its IMU on its axes reporting gravity times `scale`; the odometry reports its rotation every
/// 0.1 s.
ImuMount::Estimate learn_tilting(double scale) {
  ImuMount mount(gtsam::Rot3{});
  const double hz = 200.0;
  const auto R_wb = [](double t) {
    return gtsam::Rot3::Yaw(0.5 * t) * gtsam::Rot3::Pitch(0.7 * std::sin(0.9 * t)) *
           gtsam::Rot3::Roll(0.4 * std::sin(1.3 * t));
  };
  Timestamp last_odom = 0;
  gtsam::Rot3 R_last_odom = R_wb(0);
  for (int i = 0; i <= 30 * hz; ++i) {
    const double t = i / hz;
    const Timestamp stamp = 1'000'000'000LL + static_cast<Timestamp>(t * 1e9);
    ImuSample s;
    s.stamp = stamp;
    s.gyro = gtsam::Rot3::Logmap(R_wb(t - 1 / hz).between(R_wb(t))) * hz;  // body rate
    s.accel = scale * (R_wb(t).matrix().transpose() * Vector3d(0, 0, kStandardGravity));
    mount.add_imu(s);
    if (i % 20 == 0) {
      const Vector3d up = R_wb(t).matrix().transpose() * Vector3d::UnitZ();
      if (last_odom)
        mount.add_base_rotation(last_odom, stamp, gtsam::Rot3::Logmap(R_last_odom.between(R_wb(t))),
                                up);
      last_odom = stamp;
      R_last_odom = R_wb(t);
    }
  }
  const auto e = mount.estimate();
  EXPECT_TRUE(e.has_value());
  return e.value_or(ImuMount::Estimate{});
}

}  // namespace

// The mean of the raw readings of a sensor that tilts is shorter than gravity (8.9 instead of
// 9.97 m/s^2 with a hand-held OAK-D Lite): read as a scale error, it was "corrected" by 1.099 and
// the IMU then saw a lift wherever it went. Measured in a frame the gyroscope holds still, it is
// gravity again.
TEST(ImuMount, ASensorThatTiltsKeepsItsScale) {
  EXPECT_NEAR(learn_tilting(1.0).accel_scale, 1.0, 1e-3);
  EXPECT_NEAR(learn_tilting(1.05).accel_scale, 1 / 1.05, 1e-3);
}

namespace {

/// A car turning at 0.3 rad/s while it speeds up and brakes at 3 m/s^2 for 3 s at a time, between
/// 10 and 1 m/s; its IMU on its axes reporting the specific force times `scale`; the odometry
/// reports its rotation every 0.1 s and its own acceleration over every second.
ImuMount::Estimate learn_stop_and_go(double scale) {
  ImuMount mount(gtsam::Rot3{});
  const double hz = 200.0, w = 0.3;
  const auto accel = [](double t) {
    return std::fmod(t, 12.0) < 3.0   ? 3.0
           : std::fmod(t, 12.0) < 6.0 ? 0.0
           : std::fmod(t, 12.0) < 9.0 ? -3.0
                                      : 0.0;
  };
  double v = 1.0;
  Timestamp last_odom = 0, win_start = 0;
  Vector3d win_sum = Vector3d::Zero();
  int win_n = 0;
  for (int i = 0; i <= 60 * hz; ++i) {
    const double t = i / hz;
    const Timestamp stamp = 1'000'000'000LL + static_cast<Timestamp>(t * 1e9);
    const Vector3d a(accel(t), w * v, 0);  // its change of speed and its turn's w x v
    v += accel(t) / hz;
    ImuSample s;
    s.stamp = stamp;
    s.gyro = Vector3d(0, 0, w);
    s.accel = scale * (a + Vector3d(0, 0, kStandardGravity));
    mount.add_imu(s);
    win_sum += a;
    ++win_n;
    if (i % 20 == 0) {
      if (last_odom)
        mount.add_base_rotation(last_odom, stamp, Vector3d(0, 0, w * 0.1), Vector3d::UnitZ());
      last_odom = stamp;
    }
    if (i % 200 == 0) {
      if (win_start) mount.add_base_motion(win_start, stamp, win_sum / win_n, Vector3d::UnitZ());
      win_start = stamp;
      win_sum.setZero();
      win_n = 0;
    }
  }
  const auto e = mount.estimate();
  EXPECT_TRUE(e.has_value());
  return e.value_or(ImuMount::Estimate{});
}

}  // namespace

// A car's own accelerations last seconds, longer than the windows whose mean force measured
// gravity: with them the force's size is over gravity's, and a perfect IMU in a car speeding up
// and braking in town had its scale "learned", 0.961 (CARLA's Town05). Against the base's own
// acceleration by the odometry it is gravity again (ADR-0166).
TEST(ImuMount, ACarSpeedingUpAndBrakingKeepsItsScale) {
  EXPECT_NEAR(learn_stop_and_go(1.0).accel_scale, 1.0, 5e-3);
  EXPECT_NEAR(learn_stop_and_go(1.05).accel_scale, 1 / 1.05, 5e-3);
}

// ---------------- the whole system: LiDAR odometry and an IMU turned half around ----------------

namespace {

struct Messages final : Logger {
  std::vector<std::string> lines;
  void log(LogLevel, const std::string& m) override { lines.push_back(m); }
};

/// Random samples on a surface o + u a + v b (u, v in [0, 1]), `per_m2` of them per square metre;
/// `lift` raises each sample by a height that depends on its x (a ramp).
void face(std::vector<Vector3d>& pts, std::mt19937& rng, const Vector3d& o, const Vector3d& a,
          const Vector3d& b, double per_m2, const std::function<double(double)>& lift = {}) {
  std::uniform_real_distribution<double> u(0, 1);
  const int n = static_cast<int>(a.norm() * b.norm() * per_m2);
  for (int i = 0; i < n; ++i) {
    Vector3d p = o + u(rng) * a + u(rng) * b;
    if (lift) p.z() += lift(p.x());
    pts.push_back(p);
  }
}

/// The four sides and the top of a box standing on [lo, hi].
void box(std::vector<Vector3d>& pts, std::mt19937& rng, const Vector3d& lo, const Vector3d& hi,
         double per_m2) {
  const Vector3d d = hi - lo;
  face(pts, rng, lo, Vector3d(d.x(), 0, 0), Vector3d(0, 0, d.z()), per_m2);
  face(pts, rng, Vector3d(lo.x(), hi.y(), lo.z()), Vector3d(d.x(), 0, 0), Vector3d(0, 0, d.z()),
       per_m2);
  face(pts, rng, lo, Vector3d(0, d.y(), 0), Vector3d(0, 0, d.z()), per_m2);
  face(pts, rng, Vector3d(hi.x(), lo.y(), lo.z()), Vector3d(0, d.y(), 0), Vector3d(0, 0, d.z()),
       per_m2);
  face(pts, rng, Vector3d(lo.x(), lo.y(), hi.z()), Vector3d(d.x(), 0, 0), Vector3d(0, d.y(), 0),
       per_m2);
}

/// A ground robot with LiDAR (at the base) and an IMU mounted turned half around the vertical,
/// while the TF gives it the base's axes, as on a Summit XL recording.
struct SummitRig {
  static constexpr double kBaseHeight = 0.4;
  gtsam::Rot3 R_base_imu;  ///< the real mounting; the TF says the IMU is on the base's axes
  std::shared_ptr<Messages> messages = std::make_shared<Messages>();
  std::unique_ptr<SlamSystem> slam;
  /// Where the odometry started: at the first scan once the IMU has had half a second at rest (or
  /// after two seconds without), so that the start is levelled.
  std::optional<gtsam::Pose3> start;
  std::mt19937 rng{5};
  std::normal_distribution<double> noise{0, 0.005};

  explicit SummitRig(const gtsam::Rot3& mounting = gtsam::Rot3::Yaw(M_PI)) : R_base_imu(mounting) {
    Config cfg;
    cfg.robot.platform = Platform::Ground;
    cfg.sensors.lidar.enabled = true;
    cfg.sensors.imu.enabled = true;
    cfg.fusion.odometry_from = OdometryFrom::Lidar;
    slam = std::make_unique<SlamSystem>(cfg, Extrinsics(), SystemTuning(), messages);
  }
  /// The IMU's reading of the base turning at w_base with specific force f_base (base frame).
  void imu(Timestamp stamp, const Vector3d& w_base, const Vector3d& f_base) {
    ImuSample s;
    s.stamp = stamp;
    s.gyro = R_base_imu.matrix().transpose() * w_base;
    s.accel = R_base_imu.matrix().transpose() * f_base;
    slam->add_imu(s);
  }
  /// What the LiDAR sees of `world` with the base at `T_world_base`.
  void lidar(Timestamp stamp, const std::vector<Vector3d>& world,
             const gtsam::Pose3& T_world_base) {
    LidarScan scan;
    scan.stamp = stamp;
    scan.points.reserve(world.size());
    for (const auto& p : world)
      scan.points.push_back(
          (T_world_base.transformTo(p) + Vector3d(noise(rng), noise(rng), noise(rng)))
              .cast<float>());
    slam->add_lidar(scan);
    if (!start && slam->current_pose_odom()) start = T_world_base;
  }
  /// The IMU's heading relative to the TF's, as the system reported learning it from the
  /// accelerations (-1: never).
  double learned_heading_deg() const {
    double deg = -1;
    for (const auto& m : messages->lines) {
      const auto at = m.find(" deg from the TF");
      if (m.rfind("IMU: mounting learned", 0) == 0 &&
          m.find("accelerations") != std::string::npos && at != std::string::npos)
        deg = std::stod(m.substr(m.rfind(' ', at - 1) + 1));
    }
    return deg;
  }
  /// How far the odometry is from the truth (m, deg): its frame is the base's where it started (on
  /// a level floor in these tests, so that levelling it changes nothing).
  std::pair<double, double> odometry_error(const gtsam::Pose3& T_world_base) const {
    const auto pose = slam->current_pose_odom();
    if (!pose || !start) return {1e9, 1e9};
    const gtsam::Pose3 expected = start->between(T_world_base);
    return {(pose->translation() - expected.translation()).norm(),
            gtsam::Rot3::Logmap(pose->rotation().between(expected.rotation())).norm() * 180 / M_PI};
  }
  void expect_odometry_at(const gtsam::Pose3& T_world_base, double tol_m) const {
    const auto [m, deg] = odometry_error(T_world_base);
    EXPECT_LT(m, tol_m);
    EXPECT_LT(deg, 1.0);
  }
};

/// Tight loops, speeding up and slowing down, on a level floor (base frame: w = wz about the
/// vertical, a = dv/dt + w x v): about 1 m/s^2 of centripetal acceleration, so that the heading is
/// learned within a few seconds of them (cheap enough for the Debug builds of CI, where every scan
/// costs a second); they start at 1 m/s and stay within some 3 m of where they start.
struct Loops {
  double v(double t) const { return 1.0 + 0.4 * std::sin(0.5 * t); }
  double dv(double t) const { return 0.2 * std::cos(0.5 * t); }
  double wz(double t) const { return 0.9 + 0.3 * std::sin(0.4 * t); }
};

}  // namespace

// On a level floor: the system learns the heading from the accelerations and the odometry stays on
// the robot's path throughout.
TEST(ImuMount, TheSystemLearnsAnImuTurnedHalfAroundAndKeepsTheLidarOdometry) {
  SummitRig rig;
  std::vector<Vector3d> world;  // a 9 x 9 m room with some boxes in it
  std::mt19937 rng(3);
  box(world, rng, {-4, -3, 0}, {5, 6, 3}, 10);  // walls and ceiling
  face(world, rng, {-4, -3, 0}, {9, 0, 0}, {0, 9, 0}, 10);
  box(world, rng, {-3.5, 3, 0}, {-2.5, 4, 1.5}, 10);
  box(world, rng, {3.8, 0, 0}, {4.6, 1.5, 2.2}, 10);
  box(world, rng, {3, 4.5, 0}, {4, 5.5, 1.0}, 10);
  box(world, rng, {0.8, -2.6, 0}, {1.6, -2, 0.8}, 10);
  // 6 s of loops: the heading is learned after 3, the odometry runs on with it for 3 more.
  const Loops loops;
  double x = 0, y = 0, th = 0;
  const double dt = 0.001;
  gtsam::Pose3 truth;
  for (int i = 0; i <= 6'000; ++i) {
    const double t = i * dt;
    const Timestamp stamp = 1'000'000'000LL + static_cast<Timestamp>(i) * 1'000'000LL;
    const double v = loops.v(t), wz = loops.wz(t);
    if (i % 10 == 0)
      rig.imu(stamp, Vector3d(0, 0, wz), Vector3d(loops.dv(t), v * wz, kStandardGravity));
    truth = gtsam::Pose3(gtsam::Rot3::Yaw(th), gtsam::Point3(x, y, SummitRig::kBaseHeight));
    if (i % 100 == 0) rig.lidar(stamp, world, truth);
    x += v * std::cos(th) * dt;
    y += v * std::sin(th) * dt;
    th += wz * dt;
  }
  EXPECT_NEAR(rig.learned_heading_deg(), 180.0, 5.0);
  rig.expect_odometry_at(truth, 0.3);
  // The map says what the run used: the mounting learned, the IMU turned about the vertical.
  const std::string cal = rig.slam->snapshot().calibration_yaml;
  EXPECT_NE(cal.find("mounting: learned"), std::string::npos) << cal;
  EXPECT_NE(cal.find("base_imu: {xyz:"), std::string::npos) << cal;
}

// A ramp before the heading is known: the IMU's gravity, read through the TF, has the slope
// backwards, and bounding the LiDAR's attitude by it would turn the climb into a dive (some 19 deg
// and 1 m off before the level mezzanine pulls the odometry back). The system keeps the IMU out of
// the odometry until the accelerations have shown the heading (ADR-0058).
TEST(ImuMount, ARampDrivenBeforeTheHeadingIsLearnedKeepsItsHeight) {
  SummitRig rig;
  // A 14 x 8 m hall whose floor rises 0.59 m on a 5 m ramp (x from 1.5 to 6.5; 10 deg at its
  // steepest) to a mezzanine; pillars along the walls, boxes on both levels. The ramp starts after
  // the IMU's first second at rest on the level floor (checked against the TF over it, it levels
  // the start and its gravity settles): from then on it is there to bound the LiDAR, and the ramp
  // shows whether it may.
  constexpr double kRampStart = 1.5, kRampLength = 5.0;
  const double H = std::tan(10.0 * M_PI / 180) * kRampLength / 1.5;
  const auto u = [](double x) { return std::clamp((x - kRampStart) / kRampLength, 0.0, 1.0); };
  const auto h = [&](double x) {  // the floor's height; smooth, so the IMU sees no jolt
    return H * u(x) * u(x) * (3 - 2 * u(x));
  };
  const auto dh = [&](double x) { return H * 6 * u(x) * (1 - u(x)) / kRampLength; };
  const auto ddh = [&](double x) {
    return u(x) <= 0 || u(x) >= 1 ? 0.0 : H * (6 - 12 * u(x)) / (kRampLength * kRampLength);
  };
  std::vector<Vector3d> world;
  std::mt19937 rng(3);
  box(world, rng, {-2, -3, 0}, {12, 5, 3}, 10);  // walls and ceiling
  face(world, rng, {-2, -3, 0}, {14, 0, 0}, {0, 8, 0}, 10, h);
  for (double px = 0; px <= 11; px += 3.5) {
    box(world, rng, {px, -2.8, 0}, {px + 0.4, -2.4, 3}, 10);
    box(world, rng, {px, 4.4, 0}, {px + 0.4, 4.8, 3}, 10);
  }
  box(world, rng, {-1.5, -2, 0}, {-0.8, -1.3, 1.5}, 10);
  box(world, rng, {1, 3.5, 0}, {2, 4.2, 2}, 10);
  box(world, rng, {10.5, -2.2, H}, {11.5, -1.4, H + 1.5}, 10);
  box(world, rng, {10, 3.6, H}, {11.4, 4.3, H + 1}, 10);
  box(world, rng, {6.5, -2.6, H}, {7.3, -2.0, H + 0.8}, 10);

  // 8.5 s straight on at 1 m/s (up the ramp from 1.5 to 6.5 s), then 5 s of loops on the mezzanine:
  // the heading is learned after 3, the odometry runs on with it for 2 more.
  const Loops loops;
  double x = 0, y = 0, th = 0;
  const double dt = 0.001, t_loops = 8.5;
  double worst_m = 0, worst_deg = 0;  // of the odometry while driving straight on
  gtsam::Pose3 truth;
  for (int i = 0; i <= 13'500; ++i) {
    const double t = i * dt;
    const Timestamp stamp = 1'000'000'000LL + static_cast<Timestamp>(i) * 1'000'000LL;
    Vector3d w_base, f_base;
    if (t < t_loops) {
      x = t;                                   // 1 m/s along x, the height following the floor
      const double pitch = -std::atan(dh(x));  // nose up
      truth = gtsam::Pose3(gtsam::Rot3::Pitch(pitch),
                           gtsam::Point3(x, 0, h(x) + SummitRig::kBaseHeight));
      w_base = Vector3d(0, -ddh(x) / (1 + dh(x) * dh(x)), 0);
      f_base = truth.rotation().matrix().transpose() * Vector3d(0, 0, ddh(x) + kStandardGravity);
    } else {
      const double tl = t - t_loops, v = loops.v(tl), wz = loops.wz(tl);
      truth = gtsam::Pose3(gtsam::Rot3::Yaw(th), gtsam::Point3(x, y, H + SummitRig::kBaseHeight));
      w_base = Vector3d(0, 0, wz);
      f_base = Vector3d(loops.dv(tl), v * wz, kStandardGravity);
      x += v * std::cos(th) * dt;
      y += v * std::sin(th) * dt;
      th += wz * dt;
    }
    if (i % 10 == 0) rig.imu(stamp, w_base, f_base);
    if (i % 100 == 0) {
      rig.lidar(stamp, world, truth);
      if (t < t_loops && rig.start) {
        const auto [m, deg] = rig.odometry_error(truth);
        worst_m = std::max(worst_m, m);
        worst_deg = std::max(worst_deg, deg);
      }
    }
    if (i == 1'400) {  // the IMU at rest levelled the start, before the ramp
      EXPECT_TRUE(rig.start.has_value());
    }
    if (i == 8'400) {  // the ramp was driven before the heading was known
      EXPECT_LT(rig.learned_heading_deg(), 0.0);
    }
  }
  // Up the ramp the odometry followed the robot, at every scan.
  EXPECT_LT(worst_m, 0.15);
  EXPECT_LT(worst_deg, 1.0);
  EXPECT_NEAR(rig.learned_heading_deg(), 180.0, 5.0);
  rig.expect_odometry_at(truth, 0.3);
}

// ---------------- the start: levelled by the IMU at rest ----------------

namespace {

/// A hand-held LiDAR with an IMU on its axes, in a room whose floor it does not see (walls and
/// pillars only): only the IMU can level the start. Scans and IMU start together, as a camera with
/// its own IMU does.
struct HandheldRig {
  std::shared_ptr<Messages> messages = std::make_shared<Messages>();
  std::unique_ptr<SlamSystem> slam;
  std::vector<Vector3d> world;
  Vector3d accel_offset = Vector3d::Zero();  ///< the accelerometer's own offset (m/s^2)
  Vector3d gyro_offset = Vector3d::Zero();   ///< the gyroscope's own bias (rad/s), in run_path
  double gyro_reads = 1.0;                   ///< of the body's rate, by the gyroscope, in run_path
  double vibration = 0;  ///< white noise on the accelerometer, per sample (m/s^2)
  std::mt19937 vibration_rng{8};
  /// `accel_bias`: the profile's calibration of it; `floor`: a floor under the walls; `bias_auto`:
  /// `accel_bias: auto` (the default) or `false`.
  /// `lidar_tf`: the LiDAR's TF as the system is given it (the LiDAR is on the base's axes).
  explicit HandheldRig(const std::optional<std::array<double, 3>>& accel_bias = std::nullopt,
                       bool floor = false, bool bias_auto = true,
                       const gtsam::Rot3& lidar_tf = gtsam::Rot3(),
                       const gtsam::Rot3& imu_tf = gtsam::Rot3()) {
    Config cfg;
    cfg.robot.platform = Platform::Handheld;
    cfg.sensors.lidar.enabled = true;
    cfg.sensors.imu.enabled = true;
    cfg.sensors.imu.accel_bias = accel_bias;
    cfg.sensors.imu.accel_bias_auto = bias_auto;
    cfg.fusion.odometry_from = OdometryFrom::Lidar;
    Extrinsics ext;
    ext.T_base_lidar = gtsam::Pose3(lidar_tf, gtsam::Point3(0, 0, 0));
    ext.T_base_imu = gtsam::Pose3(imu_tf, gtsam::Point3(0, 0, 0));
    slam = std::make_unique<SlamSystem>(cfg, ext, SystemTuning(), messages);
    std::mt19937 rng(4);
    if (floor) face(world, rng, {-4, -3, -1}, {9, 0, 0}, {0, 8, 0}, 10);
    face(world, rng, {-4, -3, -1}, {9, 0, 0}, {0, 0, 4}, 10);
    face(world, rng, {-4, 5, -1}, {9, 0, 0}, {0, 0, 4}, 10);
    face(world, rng, {-4, -3, -1}, {0, 8, 0}, {0, 0, 4}, 10);
    face(world, rng, {5, -3, -1}, {0, 8, 0}, {0, 0, 4}, 10);
    for (const auto& [x, y] : {std::pair{-2.0, 2.0}, {3.0, -1.5}, {1.0, 3.5}}) {
      face(world, rng, {x, y, -1}, {0.5, 0, 0}, {0, 0, 4}, 10);
      face(world, rng, {x, y, -1}, {0, 0.5, 0}, {0, 0, 4}, 10);
    }
  }
  /// `seconds` of IMU (200 Hz) and scans (10 Hz) with the sensor at `T_world_base(t)`, turning at
  /// `w_base` (base frame) and not accelerating.
  void run(double seconds, const std::function<gtsam::Pose3(double)>& T_world_base,
           const Vector3d& w_base) {
    run_turning(seconds, T_world_base, [&](double) { return w_base; });
  }
  /// The same, turning at `w_base(t)`.
  void run_turning(double seconds, const std::function<gtsam::Pose3(double)>& T_world_base,
                   const std::function<Vector3d(double)>& w_base) {
    for (int i = 0; i <= static_cast<int>(seconds * 1000); ++i) {
      const double t = i * 1e-3;
      const Timestamp stamp = 1'000'000'000LL + static_cast<Timestamp>(i) * 1'000'000LL;
      const gtsam::Pose3 T = T_world_base(t);
      if (i % 5 == 0) {
        ImuSample s;
        s.stamp = stamp;
        s.gyro = w_base(t);
        s.accel =
            T.rotation().matrix().transpose() * Vector3d(0, 0, kStandardGravity) + accel_offset;
        if (vibration > 0) {
          std::normal_distribution<double> n(0.0, vibration);
          s.accel += Vector3d(n(vibration_rng), n(vibration_rng), n(vibration_rng));
        }
        slam->add_imu(s);
      }
      if (i % scan_period_ms == 0) {
        LidarScan scan;
        scan.stamp = stamp;
        for (const auto& p : world) scan.points.push_back(T.transformTo(p).cast<float>());
        slam->add_lidar(scan);
        if (!started_at && slam->current_pose_odom()) {
          started_at = t;
          start_tilt_error_deg = tilt_error_deg(T);
        }
      }
    }
  }
  /// `seconds` of IMU (200 Hz) and scans along `T_world_base(t)`, the IMU's rate and specific
  /// force taken from the path itself (it moves: the accelerations show the IMU's heading).
  void run_path(double seconds, const std::function<gtsam::Pose3(double)>& T_world_base,
                double from_s = 0.0) {
    constexpr double h = 1e-3;
    for (int i = static_cast<int>(from_s * 1000); i <= static_cast<int>(seconds * 1000); ++i) {
      const double t = i * 1e-3;
      const Timestamp stamp = 1'000'000'000LL + static_cast<Timestamp>(i) * 1'000'000LL;
      const gtsam::Pose3 T = T_world_base(t);
      if (i % 5 == 0) {
        const gtsam::Pose3 Ta = T_world_base(t - h), Tb = T_world_base(t + h);
        const Vector3d a = (Tb.translation() - 2.0 * T.translation() + Ta.translation()) / (h * h);
        ImuSample s;
        s.stamp = stamp;
        s.gyro =
            gyro_reads * gtsam::Rot3::Logmap(Ta.rotation().between(Tb.rotation())) / (2.0 * h) +
            gyro_offset;
        s.accel = T.rotation().matrix().transpose() * (a + Vector3d(0, 0, kStandardGravity));
        if (t <= imu_until) slam->add_imu(s);
      }
      if (i % scan_period_ms == 0) {
        LidarScan scan;
        scan.stamp = stamp;
        for (const auto& p : world) scan.points.push_back(T.transformTo(p).cast<float>());
        slam->add_lidar(scan);
      }
    }
  }
  bool said(const std::string& text) const {
    return std::any_of(messages->lines.begin(), messages->lines.end(),
                       [&](const std::string& m) { return m.find(text) != std::string::npos; });
  }
  /// Angle between up by the odometry and up by the truth (deg).
  double tilt_error_deg(const gtsam::Pose3& T_world_base) const {
    const auto pose = slam->current_pose_odom();
    const Vector3d up_odom = pose->rotation().matrix().transpose() * Vector3d::UnitZ();
    const Vector3d up_true = T_world_base.rotation().matrix().transpose() * Vector3d::UnitZ();
    return std::acos(std::clamp(up_odom.dot(up_true), -1.0, 1.0)) * 180 / M_PI;
  }
  int scan_period_ms = 100;          ///< 10 Hz
  double imu_until = 1e9;            ///< s: the IMU goes silent there, in run_path
  std::optional<double> started_at;  ///< s, when the odometry produced its first pose
  double start_tilt_error_deg = 0;   ///< at that first pose
};

}  // namespace

// Scans arrive before the IMU has half a second (and before it is checked against the TF, over its
// first second): the start waits for it, then the odometry starts with the sensor's real tilt.
// Without a ground plane in view it started at the sensor's attitude, 25 deg off (a hand-held
// OAK-D Lite facing a wall).
TEST(ImuMount, AStartAtRestIsLevelledByTheImuEvenIfTheScansCameFirst) {
  HandheldRig rig;
  const gtsam::Pose3 T(gtsam::Rot3::RzRyRx(15 * M_PI / 180, -20 * M_PI / 180, 0),
                       gtsam::Point3(0, 0, 1.2));
  rig.run(2.0, [&](double) { return T; }, Vector3d::Zero());
  EXPECT_TRUE(rig.said("gravity alignment applied"));
  ASSERT_TRUE(rig.started_at.has_value());
  EXPECT_LT(*rig.started_at, 1.5);
  // From its first pose: the IMU's gravity would bound the tilt to 1 deg later on (once tracked),
  // but until then the floor manager reads the vertical through it.
  EXPECT_LT(rig.start_tilt_error_deg, 0.5);
  EXPECT_LT(rig.tilt_error_deg(T), 0.5);
}

// An accelerometer's offset tilts the gravity it gives: 0.3 m/s^2 is 1.75 deg, and the odometry
// starts that far from level (every metre walked then climbs 3 cm: a hand-held rig's floors rose a
// metre each). Its calibration in the profile (`imu.accel_bias`, the IMU's frame) levels it.
TEST(ImuMount, AnAccelerometerOffsetTiltsTheStartAndItsCalibrationLevelsIt) {
  const gtsam::Pose3 T(gtsam::Rot3::Yaw(0.3), gtsam::Point3(0, 0, 1.2));
  HandheldRig raw;
  raw.accel_offset = Vector3d(0.3, 0, 0);
  raw.run(2.0, [&](double) { return T; }, Vector3d::Zero());
  ASSERT_TRUE(raw.started_at.has_value());
  EXPECT_NEAR(raw.start_tilt_error_deg, 1.75, 0.2);
  HandheldRig calibrated(std::array<double, 3>{0.3, 0, 0});
  calibrated.accel_offset = Vector3d(0.3, 0, 0);
  calibrated.run(2.0, [&](double) { return T; }, Vector3d::Zero());
  ASSERT_TRUE(calibrated.started_at.has_value());
  EXPECT_LT(calibrated.start_tilt_error_deg, 0.2);
}

namespace {
// A quarter turn in 2 s every 12 s, standing still in between.
double quarter_rate(double t) { return std::fmod(t, 12.0) < 2.0 ? M_PI / 4.0 : 0.0; }
gtsam::Pose3 quarter_turns(double t) {
  const double k = std::floor(t / 12.0), r = std::min(std::fmod(t, 12.0), 2.0);
  return gtsam::Pose3(gtsam::Rot3::Yaw(M_PI / 2.0 * k + M_PI / 4.0 * r), gtsam::Point3(0, 0, 1.2));
}
}  // namespace

// Turning on a level floor, the IMU's up against the floor the LiDAR sees shows the offset at every
// heading: with `accel_bias: false` the log says it with the calibration it asks for, and the
// odometry stays tilted by what of the offset the IMU's gravity bound leaves. Scans at 5 Hz: 100 s
// of a walk take minutes in a coverage or sanitizer build (-O0), so the calibrated run is a test of
// its own, which CI runs alongside (the two in one test took 21 min under ASan, the job's 45).
TEST(ImuMount, TheAccelerometerOffsetIsMeasuredAgainstTheFloorAndSaid) {
  auto turning = [](double t) { return quarter_turns(t); };
  auto w = [](double t) { return Vector3d(0, 0, quarter_rate(t)); };
  HandheldRig raw(std::nullopt, /*floor=*/true, /*bias_auto=*/false);
  raw.scan_period_ms = 200;
  raw.accel_offset = Vector3d(0.25, -0.1, 0);
  raw.run_turning(100.0, turning, w);
  EXPECT_FALSE(raw.said("applied from now on"));
  const auto it = std::find_if(
      raw.messages->lines.begin(), raw.messages->lines.end(),
      [](const std::string& m) { return m.find("imu.accel_bias: [") != std::string::npos; });
  ASSERT_NE(it, raw.messages->lines.end());
  double b[3];
  ASSERT_EQ(std::sscanf(it->c_str() + it->find("imu.accel_bias: [") + 17, "%lf, %lf, %lf", &b[0],
                        &b[1], &b[2]),
            3);
  EXPECT_NEAR(b[0], 0.25, 0.03);
  EXPECT_NEAR(b[1], -0.1, 0.03);
  // The turns put the IMU on the LiDAR's axes: the accelerometer, not a TF.
  EXPECT_TRUE(raw.said("an accelerometer offset, more likely")) << raw.messages->lines.size();
  // 1.6 deg of offset: the LiDAR takes the odometry within the 1 deg the IMU's gravity allows it.
  EXPECT_GT(raw.tilt_error_deg(quarter_turns(100.0)), 0.4);
}

// A LiDAR 2.5 deg off its TF reads, against the IMU's gravity, as the accelerometer's offset; the
// turns tell them apart, and the log says to check the TFs (audit, VERIFY 1.5: blamed on the IMU).
TEST(ImuMount, ALidarOffItsTfIsNotBlamedOnTheAccelerometer) {
  auto turning = [](double t) { return quarter_turns(t); };
  auto w = [](double t) { return Vector3d(0, 0, quarter_rate(t)); };
  HandheldRig rig(std::nullopt, /*floor=*/true, /*bias_auto=*/false,
                  gtsam::Rot3::Roll(2.5 * M_PI / 180.0));
  rig.scan_period_ms = 200;
  rig.run_turning(100.0, turning, w);
  EXPECT_TRUE(rig.said("a TF is off (the LiDAR's or the IMU's), not the accelerometer"));
}

namespace {
// Walked in a figure of eight 4 m by 2.4 m, turning left and right (turns one way only read a tilt
// and a gyroscope's bias the same), swaying 8 deg in roll and 6 in pitch: the turns show the IMU's
// tilt and the accelerations its heading.
gtsam::Pose3 swaying_eight(double t) {
  const double x = 0.5 + 2.0 * std::sin(0.4 * t), y = 1.0 + 1.2 * std::sin(0.8 * t);
  const double heading = std::atan2(0.96 * std::cos(0.8 * t), 0.8 * std::cos(0.4 * t));
  const double roll = 8.0 * M_PI / 180 * std::sin(1.3 * t),
               pitch = 6.0 * M_PI / 180 * std::sin(0.9 * t + 1.0);
  return gtsam::Pose3(gtsam::Rot3::RzRyRx(roll, pitch, heading), gtsam::Point3(x, y, 1.2));
}
}  // namespace

// "Confirmed" only within a degree of the TF (ADR-0102): an IMU on its TF is, one 1.5 deg off it
// is said with what the turns see of it, and the TF is kept. It was "confirmed" within 2 deg, and
// the turns may see only part of a TF's error (audit FUS-01: on a walk, 5 deg read 2.5).
TEST(ImuMount, TheMountingIsConfirmedOnlyWithinADegreeOfTheTf) {
  HandheldRig exact(std::nullopt, /*floor=*/true);
  exact.scan_period_ms = 200;
  exact.run_path(25.0, swaying_eight);
  EXPECT_TRUE(exact.said("IMU: mounting confirmed by the motion"));
  HandheldRig off(std::nullopt, /*floor=*/true, /*bias_auto=*/true, gtsam::Rot3(),
                  gtsam::Rot3::Pitch(1.5 * M_PI / 180.0));
  off.scan_period_ms = 200;
  off.run_path(25.0, swaying_eight);
  EXPECT_FALSE(off.said("mounting confirmed"));
  EXPECT_TRUE(off.said("the TF is kept"));
}

// A gyroscope's bias that the integration does not take off (the walk starts moving, so no rest
// measured it) is said, and the mounting is not "confirmed" while it is left in: the turns agree
// with the TF all the same (audit CIERRE-12: 0.02 rad/s, a false floor under "mounting
// confirmed"). Without the bias the same walk is confirmed and nothing is said (ADR-0156).
TEST(ImuMount, AGyroscopeBiasLeftInIsSaidAndTheMountingNotConfirmed) {
  HandheldRig biased(std::nullopt, /*floor=*/true);
  biased.scan_period_ms = 200;
  biased.gyro_offset = Vector3d(0.0, 0.0, 0.02);
  biased.run_path(25.0, swaying_eight);
  EXPECT_TRUE(biased.said("that the integration does not take off"));
  EXPECT_FALSE(biased.said("mounting confirmed"));
  HandheldRig clean(std::nullopt, /*floor=*/true);
  clean.scan_period_ms = 200;
  clean.run_path(25.0, swaying_eight);
  EXPECT_TRUE(clean.said("IMU: mounting confirmed by the motion"));
  EXPECT_FALSE(clean.said("that the integration does not take off"));
}

// An IMU that goes silent has no gravity to compare with the floors: the body leaned after it, and
// the last vertical it gave was read as an accelerometer 2 deg off at every heading (audit FUS-07).
TEST(ImuMount, ASilentImuIsNotComparedWithTheFloors) {
  HandheldRig rig(std::nullopt, /*floor=*/true);
  rig.scan_period_ms = 200;
  rig.imu_until = 20.0;
  rig.run_path(110.0, [](double t) {  // ten seconds standing, for its gravity
    const double turned = 0.4 * std::max(0.0, t - 10.0),
                 lean = 2.0 * M_PI / 180.0 * std::clamp((t - 22.0) / 4.0, 0.0, 1.0);
    return gtsam::Pose3(gtsam::Rot3::Yaw(turned) * gtsam::Rot3::Pitch(lean),
                        gtsam::Point3(0.3 * std::cos(turned), 0.3 * std::sin(turned), 0.0));
  });
  EXPECT_FALSE(rig.said("from the floors the LiDAR sees"));
}

// In a cabin the heading is the gyroscope's. One that reads 10 % short left it 9 deg off after a
// quarter turn (an ANYmal's in a stairwell as narrow as a cabin: 20 deg in 10 s, the floor above 7
// m off): its rates are put right by the turns before (ADR-0261).
TEST(ImuMount, AGyroscopeThatReadsShortIsPutRightBeforeACabinNeedsIt) {
  const auto off_after_a_turn_in_a_cabin = [](double reads, bool* said, std::string* cal) {
    HandheldRig rig(std::nullopt, /*floor=*/true);
    rig.scan_period_ms = 200;
    rig.gyro_reads = reads;
    rig.run_path(25.0, swaying_eight);
    *said = rig.said("than the LiDAR turns");
    *cal = rig.slam->snapshot().calibration_yaml;
    // The cabin closes about the body where it is, and the body turns a quarter in it.
    const gtsam::Pose3 at = swaying_eight(25.0);
    const double yaw0 = at.rotation().yaw();
    std::mt19937 rng(6);
    rig.world.clear();
    const Vector3d c = at.translation();
    box(rig.world, rng, c + Vector3d(-0.8, -0.7, -1.2), c + Vector3d(0.8, 0.7, 1.2), 150);
    face(rig.world, rng, c + Vector3d(-0.8, -0.7, -1.2), {1.6, 0, 0}, {0, 1.4, 0}, 150);
    const auto cabin = [&](double t) {
      const double u = std::clamp((t - 26.0) / 3.0, 0.0, 1.0);
      const double level = std::clamp(26.0 - t, 0.0, 1.0);
      return gtsam::Pose3(
          gtsam::Rot3::RzRyRx(level * at.rotation().roll(), level * at.rotation().pitch(),
                              yaw0 + M_PI / 2 * u * u * (3 - 2 * u)),
          c);
    };
    rig.run_path(25.4, cabin, 25.2);
    const double before =
        rig.slam->current_pose_odom()->rotation().yaw() - cabin(25.4).rotation().yaw();
    rig.run_path(29.0, cabin, 25.6);
    const double after =
        rig.slam->current_pose_odom()->rotation().yaw() - cabin(29.0).rotation().yaw();
    return std::abs(std::remainder(after - before, 2 * M_PI)) * 180 / M_PI;
  };
  bool said = false;
  std::string cal;
  EXPECT_LT(off_after_a_turn_in_a_cabin(0.9, &said, &cal), 1.0);
  EXPECT_TRUE(said);
  EXPECT_NE(cal.find("gyro_scale: 1.1"), std::string::npos) << cal;
  EXPECT_LT(off_after_a_turn_in_a_cabin(1.0, &said, &cal), 1.0);
  EXPECT_FALSE(said);
  EXPECT_NE(cal.find("gyro_scale: 1.0000"), std::string::npos) << cal;
}

// The same walk with the offset calibrated in the profile: the IMU agrees with the floors.
TEST(ImuMount, ACalibratedAccelerometerAgreesWithTheFloor) {
  auto turning = [](double t) { return quarter_turns(t); };
  auto w = [](double t) { return Vector3d(0, 0, quarter_rate(t)); };
  HandheldRig calibrated(std::array<double, 3>{0.25, -0.1, 0}, /*floor=*/true);
  calibrated.scan_period_ms = 200;
  calibrated.accel_offset = Vector3d(0.25, -0.1, 0);
  calibrated.run_turning(100.0, turning, w);
  EXPECT_TRUE(calibrated.said("its gravity agrees with the floors"));
  EXPECT_FALSE(calibrated.said("imu.accel_bias: ["));
}

// `accel_bias: auto` (the default): the offset measured against the floor is applied from then on,
// and the odometry, bounded by the IMU's gravity, comes level, where with `false` it stays tilted
// (the test above) (ADR-0074).
TEST(ImuMount, TheAccelerometerOffsetMeasuredAgainstTheFloorIsAppliedByDefault) {
  auto turning = [](double t) { return quarter_turns(t); };
  auto w = [](double t) { return Vector3d(0, 0, quarter_rate(t)); };
  HandheldRig autob(std::nullopt, /*floor=*/true);
  autob.scan_period_ms = 200;
  autob.accel_offset = Vector3d(0.25, -0.1, 0);
  autob.run_turning(100.0, turning, w);
  ASSERT_TRUE(autob.said("applied from now on (accel_bias: auto)"));
  const auto it = std::find_if(
      autob.messages->lines.begin(), autob.messages->lines.end(),
      [](const std::string& m) { return m.find("imu.accel_bias: [") != std::string::npos; });
  ASSERT_NE(it, autob.messages->lines.end());
  double b[3];
  ASSERT_EQ(std::sscanf(it->c_str() + it->find("imu.accel_bias: [") + 17, "%lf, %lf, %lf", &b[0],
                        &b[1], &b[2]),
            3);
  EXPECT_NEAR(b[0], 0.25, 0.03);
  EXPECT_NEAR(b[1], -0.1, 0.03);
  EXPECT_LT(autob.tilt_error_deg(quarter_turns(100.0)), 0.2);
}

// A session that ends before the minute of looks it takes is judged by the looks it has, at the
// end: it was then or never (ADR-0274).
TEST(ImuMount, AShortSessionsOffsetIsJudgedAtItsEnd) {
  HandheldRig rig(std::nullopt, /*floor=*/true);
  rig.scan_period_ms = 200;
  rig.accel_offset = Vector3d(0.25, -0.1, 0);
  rig.run_turning(
      82.0, [](double t) { return quarter_turns(t); },
      [](double t) { return Vector3d(0, 0, quarter_rate(t)); });
  EXPECT_FALSE(rig.said("applied from now on (accel_bias: auto)"));
  rig.slam->finalize();
  EXPECT_TRUE(rig.said("applied from now on (accel_bias: auto)"));
}

// The accelerometer's vertical noise, measured on runs of samples: its density, and the height it
// leaves on a ride.
TEST(VerticalNoise, MeasuresTheNoiseDensityOnRunsOfSamples) {
  std::mt19937 rng(2);
  std::normal_distribution<double> n(0.0, 1.0);  // 1 m/s^2 per sample at 200 Hz
  VerticalNoise noise;
  EXPECT_FALSE(noise.density().has_value());
  for (int run = 0; run < 400; ++run) {
    std::vector<double> az;
    for (int k = 0; k < 20; ++k) az.push_back(0.3 * std::sin(run * 0.1) + n(rng));
    noise.add(az, 0.005);
  }
  ASSERT_TRUE(noise.density().has_value());
  EXPECT_NEAR(*noise.density(), 1.0 / std::sqrt(200.0), 0.007);
  EXPECT_NEAR(VerticalNoise::ride_sigma(1.0 / std::sqrt(200.0), 10.0), 1.29, 0.01);
}

// An IMU whose vertical noise would leave a ride's height uncertain by metres is said; a clean one
// is not (audit FUS-14: floors 0.6 m off, or merged, in silence).
TEST(ImuMount, AVibratingImuIsSaidAndACleanOneIsNot) {
  const auto still = [](double) { return gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(0, 0, 1.2)); };
  HandheldRig clean;
  clean.run(40.0, still, Vector3d::Zero());
  EXPECT_FALSE(clean.said("vertical noise"));
  // Shaking, it never rests and never turns: its gravity is ready at 61 s, when it stops waiting
  // for the turns' bias (ADR-0173), and the noise is measured over the 30 s after.
  HandheldRig shaking;
  shaking.vibration = 1.0;
  shaking.run(110.0, still, Vector3d::Zero());
  EXPECT_TRUE(shaking.said("IMU: its vertical noise is 0.06") ||
              shaking.said("its vertical noise is 0.07"));
}

// A start that never rests: the odometry waits two seconds, then starts at the sensor's attitude
// and says so.
TEST(ImuMount, AStartThatDoesNotRestGoesOnUnlevelledAfterTwoSeconds) {
  HandheldRig rig;
  const double w = 0.4;  // rad/s about the vertical
  rig.run(
      3.0,
      [&](double t) { return gtsam::Pose3(gtsam::Rot3::Yaw(w * t), gtsam::Point3(0, 0, 1.2)); },
      Vector3d(0, 0, w));
  ASSERT_TRUE(rig.started_at.has_value());
  EXPECT_NEAR(*rig.started_at, 2.0, 0.15);
  EXPECT_TRUE(rig.said("no gravity alignment"));
  EXPECT_FALSE(rig.said("gravity alignment applied"));
}

// A start that could not be levelled leaves the odometry frame tilted (here 20 deg): read through
// it, gravity has a vertical component of -0.6 m/s^2, a lift that never was, which opened a floor
// transition three seconds into the run of a hand-held camera. The floor manager reads the vertical
// through the IMU's own gravity instead, and not before it can be trusted.
TEST(ImuMount, ATiltedOdometryFrameDoesNotMakeTheImuSeeALift) {
  HandheldRig rig;
  const double w = 0.4, pitch = 20 * M_PI / 180;
  rig.run(
      10.0,
      [&](double t) {
        return gtsam::Pose3(gtsam::Rot3::Yaw(w * t) * gtsam::Rot3::Pitch(pitch),
                            gtsam::Point3(0, 0, 1.2));
      },
      gtsam::Rot3::Pitch(pitch).matrix().transpose() * Vector3d(0, 0, w));
  ASSERT_TRUE(rig.started_at.has_value());
  EXPECT_GT(rig.start_tilt_error_deg, 10.0);  // the start could not be levelled
  EXPECT_FALSE(rig.said("floor transition started"));
}

// A ground robot at rest on a level floor, its IMU turned half around and pitched 1 deg on its
// mount while the TF has it on the base's axes: read through the TF, its gravity tilts the start
// by 1 deg (a Summit XL's 0.46 deg read backwards gave a recording a fourth floor). Until the
// accelerations have shown the heading the IMU does not level a ground robot (ADR-0058): the
// ground plane does.
TEST(ImuMount, AGroundRobotIsLevelledByItsFloorWhileItsImuHeadingIsUnknown) {
  SummitRig rig(gtsam::Rot3::Yaw(M_PI) * gtsam::Rot3::Pitch(M_PI / 180));
  std::vector<Vector3d> world;
  std::mt19937 rng(3);
  box(world, rng, {-4, -3, 0}, {5, 6, 3}, 10);
  face(world, rng, {-4, -3, 0}, {9, 0, 0}, {0, 9, 0}, 10);
  box(world, rng, {3.8, 0, 0}, {4.6, 1.5, 2.2}, 10);
  const gtsam::Pose3 truth(gtsam::Rot3(), gtsam::Point3(0, 0, SummitRig::kBaseHeight));
  for (int i = 0; i <= 3'000; ++i) {
    const Timestamp stamp = 1'000'000'000LL + static_cast<Timestamp>(i) * 1'000'000LL;
    if (i % 10 == 0) rig.imu(stamp, Vector3d::Zero(), Vector3d(0, 0, kStandardGravity));
    if (i % 100 == 0) rig.lidar(stamp, world, truth);
  }
  ASSERT_TRUE(rig.start.has_value());
  EXPECT_LT(rig.odometry_error(truth).second, 0.3);
}
