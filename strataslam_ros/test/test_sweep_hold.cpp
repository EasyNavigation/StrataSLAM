// A LiDAR scan held until the IMU covers its sweep (ADR-0188): a bag converted from another
// format records each scan at its stamp, the sweep's start, before the IMU samples taken during it.

#include <gtest/gtest.h>

#include <cstdint>
#include <vector>

#include "../src/sweep_hold.hpp"

using strataslam_ros::SweepHold;

namespace {
constexpr int64_t kMs = 1'000'000;
}  // namespace

// Scans at 10 Hz, each recorded at its own stamp: each comes out once an IMU sample a sweep after
// its stamp has come, in order.
TEST(SweepHold, AScanComesOutOnceTheImuCoversItsSweep) {
  SweepHold hold;
  std::vector<int64_t> out;
  const auto scan = [&](int64_t t) { hold.push(t, [&out, t] { out.push_back(t); }); };
  hold.imu(0);
  scan(0);  // the first: no period known yet, a tenth of a second taken
  for (int64_t t = 5 * kMs; t < 100 * kMs; t += 5 * kMs) hold.imu(t);
  EXPECT_TRUE(out.empty());
  hold.imu(100 * kMs);
  EXPECT_EQ(out, std::vector<int64_t>{0});
  scan(100 * kMs);
  scan(200 * kMs);  // the IMU behind: held
  EXPECT_EQ(out.size(), 1u);
  hold.imu(200 * kMs);
  EXPECT_EQ(out, (std::vector<int64_t>{0, 100 * kMs}));
  hold.imu(300 * kMs);
  EXPECT_EQ(out, (std::vector<int64_t>{0, 100 * kMs, 200 * kMs}));
}

// A bag recorded from a driver, each scan after its sweep: nothing waits.
TEST(SweepHold, AScanAfterItsSweepIsNotHeld) {
  SweepHold hold;
  std::vector<int64_t> out;
  for (int64_t t = 0; t < 1000 * kMs; t += 100 * kMs) {
    for (int64_t i = t; i < t + 100 * kMs; i += 5 * kMs) hold.imu(i + 100 * kMs);
    hold.push(t, [&out, t] { out.push_back(t); });
    EXPECT_EQ(out.size(), static_cast<size_t>(t / (100 * kMs)) + 1);
  }
}

// An IMU that stops: a scan waits at most for the next two, and none waits once the IMU has been
// quiet a second; the end of a bag lets every scan out.
TEST(SweepHold, AQuietImuHoldsNoScanForLong) {
  SweepHold hold;
  std::vector<int64_t> out;
  const auto scan = [&](int64_t t) { hold.push(t, [&out, t] { out.push_back(t); }); };
  hold.imu(0);
  scan(10 * kMs);
  scan(110 * kMs);
  EXPECT_TRUE(out.empty());
  scan(210 * kMs);  // a third: the first goes
  EXPECT_EQ(out, std::vector<int64_t>{10 * kMs});
  scan(1500 * kMs);  // the IMU quiet for over a second: all go, this one too
  EXPECT_EQ(out, (std::vector<int64_t>{10 * kMs, 110 * kMs, 210 * kMs, 1500 * kMs}));
  scan(1600 * kMs);
  EXPECT_EQ(out.size(), 5u);
  hold.imu(1650 * kMs);  // the IMU back: held again
  scan(1700 * kMs);
  EXPECT_EQ(out.size(), 5u);
  hold.flush();
  EXPECT_EQ(out.size(), 6u);
  EXPECT_EQ(out.back(), 1700 * kMs);
}

// What came after a held scan (its sweep's IMU samples, a barometer's) goes after it, in the order
// it came: the system takes the data as recorded, only the scan waits for the gyroscope's preview.
TEST(SweepHold, WhatCameAfterAHeldScanGoesAfterIt) {
  SweepHold hold;
  std::vector<int64_t> out;
  hold.later([&] { out.push_back(-1); });  // nothing held: now
  EXPECT_EQ(out, std::vector<int64_t>{-1});
  hold.imu(0);
  hold.push(0, [&] { out.push_back(0); });
  for (int64_t t = 5 * kMs; t <= 100 * kMs; t += 5 * kMs) {
    hold.later([&out, t] { out.push_back(t); });
    hold.imu(t);
  }
  std::vector<int64_t> expected{-1, 0};
  for (int64_t t = 5 * kMs; t <= 100 * kMs; t += 5 * kMs) expected.push_back(t);
  // The scan goes when the last sample covers its sweep, and that sample is queued before: it too.
  EXPECT_EQ(out, expected);
  hold.later([&] { out.push_back(-2); });
  EXPECT_EQ(out.back(), -2);
}

// The clock goes back (a bag that loops): the scans are held for the IMU's new stamps. The last
// stamp of before covered every sweep, and none was held again.
TEST(SweepHold, AClockThatGoesBackHoldsTheScansStill) {
  SweepHold hold;
  std::vector<int64_t> out;
  hold.imu(100'000 * kMs);
  hold.push(100'000 * kMs, [&] { out.push_back(1); });
  hold.imu(100'100 * kMs);
  EXPECT_EQ(out.size(), 1u);
  hold.imu(0);
  hold.push(0, [&] { out.push_back(2); });
  EXPECT_EQ(out.size(), 1u);
  hold.imu(100 * kMs);
  EXPECT_EQ(out.size(), 2u);
}
