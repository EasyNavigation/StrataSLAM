// The turn between two floors by the gyroscope (ADR-0224), on a robot whose turns are known.
#include "strataslam/floors/ride_heading.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <vector>

using namespace strataslam;

namespace {

constexpr double kDeg = M_PI / 180.0;

/// A robot that walks a floor turning by quarters, rides an elevator for 20 s and walks another,
/// whose frame is turned by `kFloors`.
struct Walk {
  static constexpr double kFloors = 0.3;
  double scale_error = 0.008, bias = -0.08 * kDeg, bias_moving = -0.05 * kDeg;
  double yaw = 0.0, lost = 0.0;  // rad: the truth, and what the scans are off it
  Timestamp now = 1'000'000'000;
  int floor = 0, turned = 0;
  bool wheels = true;
  RideHeading ride;
  std::vector<std::vector<RideHeading::Heading>> runs{1};
  std::vector<RideHeading::Heading> before, after;

  void step(double rate, bool keyframe) {
    const Timestamp from = now;
    for (int k = 0; k < 50; ++k) {
      now += 10'000'000;
      yaw += rate * 0.01;
      ride.gyro(now, rate * (1.0 - scale_error) + (keyframe ? bias_moving : bias));
    }
    if (rate == 0.0 && !keyframe && wheels) ride.still(from, now);
    if (!keyframe) return;
    ride.mark(now);
    const RideHeading::Heading h{now, std::remainder(yaw + lost - floor * kFloors, 2 * M_PI)};
    (floor == 0 ? runs[0] : after).push_back(h);
  }
  void walk(int quarters, double sign) {
    for (int q = 0; q < quarters; ++q) {
      for (int k = 0; k < 14; ++k) step(0.0, true);
      // Two one way and one the other: turning always alike, a scale error is a bias.
      const double way = turned++ % 3 == 2 ? -sign : sign;
      for (int k = 0; k < 6; ++k) step(way * M_PI / 6.0, true);
    }
  }
  void rest(double seconds) {
    for (int k = 0; k < static_cast<int>(2 * seconds); ++k) step(0.0, false);
  }
  /// The whole of it; the scans `lost_at_door` off in the last 3 s before the ride.
  std::optional<double> run(double lost_at_door = 0.0) {
    walk(24, 1.0);
    lost = lost_at_door;
    for (int k = 0; k < 6; ++k) step(0.0, true);
    lost = 0.0;
    rest(20);
    floor = 1;
    walk(4, -1.0);
    for (const auto& h : runs[0])
      if (h.stamp >= runs[0].back().stamp - 40'000'000'000) before.push_back(h);
    return ride.floors_turn(runs, before, after);
  }
};

}  // namespace

TEST(RideHeading, TheGyroscopesScaleAndBiasAreLearnedAndTheTurnIsTheFloors) {
  Walk w;
  const auto turn = w.run();
  ASSERT_TRUE(turn);
  const auto rate = w.ride.rest_rate(0, w.now);
  ASSERT_TRUE(rate);
  EXPECT_NEAR(*rate, w.bias, 1e-3 * kDeg);
  const auto error = w.ride.error(w.runs, *rate);
  ASSERT_TRUE(error);
  EXPECT_NEAR(error->scale, 0.008, 0.002);
  EXPECT_NEAR(error->moving, w.bias_moving, 0.004 * kDeg);
  // The headings of the second floor are read in its frame: turned back by it.
  EXPECT_NEAR(std::remainder(*turn - Walk::kFloors, 2 * M_PI) / kDeg, 0.0, 0.2);
}

TEST(RideHeading, AHeadingLostByTheDoorIsNotTheFloors) {
  Walk w;
  const auto turn = w.run(2.5 * kDeg);
  ASSERT_TRUE(turn);
  EXPECT_NEAR(std::remainder(*turn - Walk::kFloors, 2 * M_PI) / kDeg, 0.0, 0.5);
}

// A gyroscope that reads 10 % short is put right half-way (ADR-0261): what it had turned is too,
// and the scale learned from both halves is that of the whole.
TEST(RideHeading, RatesPutRightOnTheWayAreOneRecord) {
  Walk w;
  w.scale_error = 0.10;
  w.bias = w.bias_moving = 0.0;
  w.walk(20, 1.0);
  w.ride.rescale(1.0 / 0.9);
  w.scale_error = 0.0;
  w.walk(4, 1.0);
  const auto error = w.ride.error(w.runs, 0.0);
  ASSERT_TRUE(error);
  EXPECT_NEAR(error->scale, 0.0, 0.002);
}

TEST(RideHeading, TurningTheSameWayAllAlongDoesNotTakeTheScaleForARate) {
  Walk w;
  for (int k = 0; k < 480; ++k) {
    w.step(20.0 * kDeg, true);
    if (k % 20 == 19) w.rest(1);
  }
  w.rest(8);
  const auto rate = w.ride.rest_rate(0, w.now);
  ASSERT_TRUE(rate);
  const auto error = w.ride.error(w.runs, *rate);
  ASSERT_TRUE(error);
  EXPECT_NEAR(error->scale, 0.008, 0.003);
  EXPECT_NEAR(error->moving, w.bias_moving, 0.06 * kDeg);
}

TEST(RideHeading, WithoutRestNorTheWholeRecordThereIsNoTurn) {
  Walk no_wheels;
  no_wheels.wheels = false;
  EXPECT_FALSE(no_wheels.run());

  Walk gap;
  gap.walk(24, 1.0);
  gap.rest(10);
  gap.now += 2'000'000'000;  // the IMU silent for 2 s in the cabin
  gap.rest(10);
  gap.floor = 1;
  gap.walk(4, -1.0);
  for (const auto& h : gap.runs[0])
    if (h.stamp >= gap.runs[0].back().stamp - 40'000'000'000) gap.before.push_back(h);
  EXPECT_FALSE(gap.ride.floors_turn(gap.runs, gap.before, gap.after));

  Walk few;
  few.walk(24, 1.0);
  EXPECT_FALSE(few.ride.floors_turn(few.runs, few.runs[0], {}));
  EXPECT_FALSE(RideHeading().rest_rate(0, 1));
  EXPECT_FALSE(RideHeading().error({}, 0.0));
}

TEST(RideHeading, SamplesOutOfOrderOrNotNumbersAreNotTaken) {
  Walk w, clean;
  const auto expected = clean.run();
  w.ride.gyro(1, std::nan(""));
  for (int k = 0; k < 24; ++k) {
    w.walk(1, 1.0);
    w.ride.gyro(w.now - 5'000'000, 100.0);
  }
  for (int k = 0; k < 6; ++k) w.step(0.0, true);
  w.rest(20);
  w.ride.still(w.now, w.now - 1);
  w.floor = 1;
  w.walk(4, -1.0);
  for (const auto& h : w.runs[0])
    if (h.stamp >= w.runs[0].back().stamp - 40'000'000'000) w.before.push_back(h);
  const auto turn = w.ride.floors_turn(w.runs, w.before, w.after);
  ASSERT_TRUE(turn && expected);
  EXPECT_NEAR(*turn, *expected, 1e-6);
}
