// The height gained while the odometry was lost, by the IMU alone (ADR-0281).
#include "strataslam/sensors/height_witness.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <functional>
#include <random>

using strataslam::HeightWitness;
using strataslam::Timestamp;

namespace {

Timestamp at(double t) { return 1'000'000'000'000 + static_cast<Timestamp>(t * 1e9); }

/// 200 Hz of a body whose vertical speed is `vz(t)`, walking: its steps jolt it by 2 m/s^2.
/// Constant `bias`, white noise. Without samples in [gap0, gap1).
HeightWitness feed(const std::function<double(double)>& vz, double end, double bias = 0.05,
                   double gap0 = -1, double gap1 = -1, unsigned seed = 1) {
  HeightWitness w;
  std::mt19937 rng(seed);
  std::normal_distribution<double> noise(0.0, 0.03);
  constexpr double kDt = 0.005;
  for (double t = 0; t <= end; t += kDt) {
    if (t >= gap0 && t < gap1) continue;
    const double a = (vz(t + kDt / 2) - vz(t - kDt / 2)) / kDt;
    w.add(at(t), a + bias + noise(rng) + 2.0 * std::sin(2 * M_PI * 1.8 * t));
  }
  return w;
}

/// The speed of a climb of `dz` m in [t0, t1], `ramp` s to start and to stop.
std::function<double(double)> climb(double dz, double t0, double t1, double ramp) {
  const double v = dz / (t1 - t0 - ramp);
  return [=](double t) {
    if (t <= t0 || t >= t1) return 0.0;
    return v * std::min({1.0, (t - t0) / ramp, (t1 - t) / ramp});
  };
}

}  // namespace

TEST(HeightWitness, AWalkOnOneFloorGainsNoHeight) {
  for (const double blind : {3.0, 8.0, 12.0}) {
    const auto w = feed([](double) { return 0.0; }, 30 + blind);
    const auto c = w.change(at(20), at(20 + blind), at(24 + blind));
    ASSERT_TRUE(c) << blind;
    EXPECT_LT(std::abs(c->dz), 2.0 * c->sigma) << blind;
    EXPECT_LT(std::abs(c->dz) + 3.0 * c->sigma, 1.1) << blind;
  }
}

// Stairs climbed on foot, a cabin at 0.2 m/s and one that starts at 0.1 m/s^2: none opens a ride.
TEST(HeightWitness, WhatOpensNoRideIsMeasured) {
  struct Case {
    double t0, t1, ramp;
  };
  for (const auto& c : {Case{21, 29, 0.5}, Case{21, 36, 0.4}, Case{21, 33, 5.0}}) {
    for (const double dz : {3.0, -3.0}) {
      const auto w = feed(climb(dz, c.t0, c.t1, c.ramp), 45);
      const auto m = w.change(at(20), at(c.t1 + 1), at(c.t1 + 4));
      ASSERT_TRUE(m);
      EXPECT_NEAR(m->dz, dz, 0.5) << c.t1;
    }
  }
}

// A body that stands, or is carried by a cabin, is measured ten times better than one that walks.
TEST(HeightWitness, StandingItIsKnownForLonger) {
  HeightWitness still;
  std::mt19937 rng(2);
  std::normal_distribution<double> noise(0.0, 0.03);
  for (double t = 0; t <= 60; t += 0.005) still.add(at(t), 0.05 + noise(rng));
  const auto c = still.change(at(10), at(50), at(54));
  const auto walked = feed([](double) { return 0.0; }, 60).change(at(10), at(50), at(54));
  ASSERT_TRUE(c && walked);
  EXPECT_LT(std::abs(c->dz) + 3.0 * c->sigma, 1.1);
  EXPECT_GT(3.0 * walked->sigma, 1.1);
}

TEST(HeightWitness, AGapOrTooSoonSaysNothing) {
  const auto flat = [](double) { return 0.0; };
  const auto w = feed(flat, 40);
  EXPECT_TRUE(w.change(at(20), at(26), at(28)));
  EXPECT_FALSE(w.change(at(20), at(26), at(27)));  // too soon after
  EXPECT_FALSE(w.change(at(1), at(6), at(10)));    // nothing known before
  EXPECT_FALSE(w.change(at(35), at(39), at(42)));  // the samples end
  for (const double gap : {18.5, 22.0, 26.5}) {
    const auto g = feed(flat, 40, 0.05, gap, gap + 0.5);
    EXPECT_FALSE(g.change(at(20), at(26), at(28))) << gap;
    EXPECT_TRUE(g.change(at(30), at(33), at(36))) << gap;
  }
  auto cleared = feed(flat, 40);
  cleared.clear();
  EXPECT_FALSE(cleared.change(at(20), at(26), at(28)));
}

// A mounting learned takes the accelerometer's scale with it: 1.3 % of gravity in the middle of a
// stand read as 4.5 m of ride on a recorded robot.
TEST(HeightWitness, AScaleLearnedIsNoClimb) {
  for (const double scale : {1.013, 1.0, 0.0}) {
    HeightWitness w;
    for (double t = 0; t <= 30; t += 0.005) {
      if (std::abs(t - 20) < 0.0025) w.rescaled(scale);
      w.add(at(t), t < 20 ? (1.0 / 1.013 - 1.0) * 9.80665 : 0.0);
    }
    const auto c = w.change(at(12), at(26), at(29));
    ASSERT_EQ(c.has_value(), scale > 0);
    if (scale == 1.013) {
      EXPECT_NEAR(c->dz, 0.0, 0.01);
    } else if (scale == 1.0) {
      EXPECT_GT(std::abs(c->dz), 1.0);
    }
  }
}

// What a ground robot's IMU read on a recorded run while it manoeuvred on one floor, and what one
// in a slow cabin does. Half a low storey is 1.1 m.
TEST(HeightWitness, AHeightThatCouldBeAnErrorIsNoRide) {
  EXPECT_FALSE((HeightWitness::Change{-1.15, 0.42, 0.25}.surely_over(1.1)));
  EXPECT_FALSE((HeightWitness::Change{1.0, 0.01, 0.0}.surely_over(1.1)));
  EXPECT_TRUE((HeightWitness::Change{2.9, 0.6, 0.25}.surely_over(1.1)));
  EXPECT_TRUE((HeightWitness::Change{-2.9, 0.2, 0.0}.surely_over(1.1)));
}

TEST(HeightWitness, ASampleThatIsNotFiniteOrNotLaterIsNone) {
  HeightWitness w;
  for (int i = 0; i < 2000; ++i) {
    w.add(at(i * 0.005), 0.0);
    w.add(at(i * 0.005), 50.0);
    w.add(at(i * 0.005 + 0.001), std::nan(""));
  }
  const auto c = w.change(at(3), at(6), at(8));
  ASSERT_TRUE(c);
  EXPECT_NEAR(c->dz, 0.0, 1e-9);
}

// An accelerometer whose bias wanders is 1 m off after 25 s, standing or not, where its noise says
// 0.2. What it was off while the odometry saw the floor says so.
TEST(HeightWitness, ABiasThatWandersIsLearnedOnAFloor) {
  for (const double wander : {0.0, 3e-3}) {  // m/s^2 per sqrt(s)
    SCOPED_TRACE(wander);
    int within = 0, known = 0, n = 0;
    for (unsigned seed = 1; seed <= 20; ++seed) {
      HeightWitness w;
      std::mt19937 rng(seed);
      std::normal_distribution<double> unit(0.0, 1.0);
      double bias = 0.0, learn_at = 30.0;
      constexpr double kDt = 0.005;
      for (double t = 0; t <= 160; t += kDt) {
        bias += wander * std::sqrt(kDt) * unit(rng);
        w.add(at(t), bias + 0.03 * unit(rng));
        if (t >= learn_at && t < 125) {
          w.learn(at(t - 17), at(t - 2), at(t), 0.0);
          learn_at += 5.0;
        }
      }
      const auto c = w.change(at(130), at(155), at(159));
      ASSERT_TRUE(c);
      ++n;
      within += std::abs(c->dz) < 3.0 * c->sigma;
      known += 3.0 * c->sigma < 1.1;
    }
    EXPECT_GE(within, n - 1);
    EXPECT_EQ(known, wander > 0 ? 0 : n);
  }
}
