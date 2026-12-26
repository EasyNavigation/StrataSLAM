// Points on things that move are told from the world by what earlier scans saw through (ADR-0232).
#include "strataslam/frontend/moving_points.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <vector>

#include "ray_world.hpp"
#include "strataslam/frontend/lidar_frontend.hpp"
#include "strataslam/pipeline/slam_system.hpp"

using namespace strataslam;
using Eigen::Vector3d;
using strataslam::test::Box;
using strataslam::test::RayWorld;

namespace {

constexpr Timestamp kScan = 100'000'000;  // ns, 10 scans a second

gtsam::Pose3 at(double x) { return gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(x, 0, 0)); }

/// A corridor 6 m wide and 60 m long, open enough for a person to be seen past.
RayWorld hall() {
  RayWorld w;
  w.half_width = 3.0;
  w.end_back = -20;
  w.end_front = 40;
  w.range = 50;
  return w;
}

/// A person 0.4 m wide and 1.8 m tall, their near face at x.
Box person(double x, double y) { return {{x, y - 0.2, -1.0}, {x + 0.4, y + 0.2, 0.8}}; }

/// Of the points of `scan` (from x) on `b`, and of the rest, how many `moved` says.
struct Judged {
  int on = 0, on_moved = 0, rest = 0, rest_moved = 0;
};
Judged judge(const std::vector<Eigen::Vector3f>& scan, const std::vector<bool>& moved, double x,
             const Box& b) {
  Judged j;
  for (size_t i = 0; i < scan.size(); ++i) {
    const Vector3d p = scan[i].cast<double>() + Vector3d(x, 0, 0);
    const bool on = (p.array() > b.lo.array() - 0.05).all() &&
                    (p.array() < b.hi.array() + 0.05).all() && p.z() > -0.9;
    (on ? j.on : j.rest) += 1;
    if (moved[i]) (on ? j.on_moved : j.rest_moved) += 1;
  }
  return j;
}

/// The scan judged from x, and which of its points move.
std::vector<bool> moved(MovingPoints& m, Timestamp stamp, const gtsam::Pose3& T,
                        const std::vector<Eigen::Vector3f>& scan) {
  m.add(stamp, T, scan);
  std::vector<bool> out;
  for (const auto& p : scan) out.push_back(m.went_along(p));
  EXPECT_EQ(m.standing(scan).size(),
            static_cast<size_t>(std::count(out.begin(), out.end(), false)));
  return out;
}

}  // namespace

TEST(MovingPoints, WhatStandsWhereAnEarlierScanSawThroughMoved) {
  RayWorld w = hall();
  MovingPoints m;
  w.boxes = {person(5, 0.5)};
  m.add(0, at(0), w.scan(at(0), 0).points);
  w.boxes = {person(8, 0.5)};  // 3 m farther on, with the sensor
  const auto scan = w.scan(at(3), kScan).points;
  MovingPoints other = m;
  const Judged j = judge(scan, moved(other, kScan, at(3), scan), 3, w.boxes[0]);
  ASSERT_GT(j.on, 200);
  // Its middle is hidden behind where it stood itself: seen from the first pose, 8 m is behind 5 m.
  EXPECT_GT(j.on_moved, 0);
  EXPECT_LT(j.rest_moved, 0.01 * j.rest);

  w.boxes = {person(5, -1.5)};  // and one the first scan saw all of the place of
  const auto crossed = w.scan(at(3), kScan).points;
  const Judged c = judge(crossed, moved(m, kScan, at(3), crossed), 3, w.boxes[0]);
  EXPECT_GT(c.on_moved, 0.9 * c.on);
  EXPECT_LT(c.rest_moved, 0.01 * c.rest);
}

TEST(MovingPoints, WhatStandsAndWhatWasHiddenBeforeStay) {
  RayWorld w = hall();
  // A pillar, and a cupboard behind it that the first scan does not see.
  w.boxes = {{{4, -0.6, -1}, {4.6, 0.6, 1.5}}, {{9, -0.4, -1}, {9.6, 0.4, 1.0}}};
  MovingPoints m;
  for (const double x : {0.0, 1.0, 2.0}) m.add(0, at(x), w.scan(at(x), 0).points);
  const gtsam::Pose3 past(gtsam::Rot3(), gtsam::Point3(6, 1.5, 0));
  const auto scan = w.scan(past, kScan).points;
  const auto gone = moved(m, kScan, past, scan);
  EXPECT_LT(std::count(gone.begin(), gone.end(), true), 0.01 * static_cast<double>(scan.size()));
}

TEST(MovingPoints, WhatGoesAlongIsKeptFromOneViewToTheNext) {
  // A person walks 3 m ahead of the sensor and 1.2 m aside. Joined at x = 5, their place was seen
  // empty; 30 m on, with every view kept from after that, they still move, and nothing else does.
  RayWorld w = hall();
  w.end_front = 80;
  MovingPoints m;
  Judged last;
  for (int k = 0; k <= 70; ++k) {
    const double x = 0.5 * k;
    w.boxes.clear();
    if (x >= 5) w.boxes = {person(x + 3, 1.2)};
    const auto scan = w.scan(at(x), k * kScan).points;
    const auto gone = moved(m, k * 5 * kScan, at(x), scan);
    if (!w.boxes.empty()) last = judge(scan, gone, x, w.boxes[0]);
  }
  ASSERT_GT(last.on, 200);
  EXPECT_GT(last.on_moved, 0.8 * last.on);
  EXPECT_LT(last.rest_moved, 0.02 * last.rest);
}

TEST(MovingPoints, AStoppedSensorTakesWhatIsAroundItAsStanding) {
  // In an elevator whose doors close: 3 s later they are its wall.
  RayWorld w = hall();
  const Box doors{{1.5, -3.0, -1.0}, {1.6, 3.0, 1.5}};
  MovingPoints m;
  m.add(0, at(-1.5), w.scan(at(-1.5), 0).points);
  m.add(kScan, at(0), w.scan(at(0), kScan).points);
  w.boxes = {doors};
  const auto scan = w.scan(at(0), 2 * kScan).points;
  MovingPointsConfig all;
  all.max_share = 1.0;
  MovingPoints any(all);
  any.add(0, at(-1.5), [&] {
    RayWorld open = hall();
    return open.scan(at(-1.5), 0).points;
  }());
  const Judged closing = judge(scan, moved(any, kScan, at(0), scan), 0, doors);
  EXPECT_GT(closing.on_moved, 0.5 * closing.on);
  for (int k = 2; k < 35; ++k) m.add(k * kScan, at(0), scan);
  const auto gone = moved(m, 35 * kScan, at(0), scan);
  EXPECT_EQ(std::count(gone.begin(), gone.end(), true), 0);
  // And from there on, a step away, they are the wall they were.
  const auto after = w.scan(at(-1.2), 40 * kScan).points;
  const auto judged = moved(m, 40 * kScan, at(-1.2), after);
  EXPECT_LT(std::count(judged.begin(), judged.end(), true),
            0.01 * static_cast<double>(after.size()));
}

TEST(MovingPoints, APoseThatIsWrongTakesNothingOut) {
  // Seen 2.5 m through its wall, the hall itself would have moved.
  RayWorld w = hall();
  MovingPoints m;
  m.add(0, at(0), w.scan(at(0), 0).points);
  w.half_width = 1.5;
  const auto scan = w.scan(at(3), kScan).points;
  const auto gone = moved(m, kScan, at(3), scan);
  EXPECT_EQ(std::count(gone.begin(), gone.end(), true), 0);
  EXPECT_TRUE(m.standing({}).empty());
}

namespace {

/// The LiDAR's odometry alone along a 2 m wide corridor with pilasters every 7 m, at 1 m/s, 8
/// people walking with the robot from `joined` m on, in two rows 1.5 to 6 m ahead: its worst error,
/// m.
double corridor_with_people(bool drop_moving, double joined, double metres) {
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
  cfg.drop_moving = drop_moving;
  LidarFrontend fe(cfg);
  double worst = 0;
  for (int k = 0; k <= 10 * metres; ++k) {
    const double x = 0.1 * k;
    w.boxes.clear();
    for (double p = -78; p < 160; p += 7.0)
      if (std::abs(p + 60 - x) < w.range) {
        w.boxes.push_back({{p + 60, -1.0, -1.0}, {p + 60.4, -0.75, 1.6}});
        w.boxes.push_back({{p + 60, 0.75, -1.0}, {p + 60.4, 1.0, 1.6}});
      }
    if (x >= joined)
      for (int i = 0; i < 8; ++i) {
        const double lane = i % 2 ? 0.45 : -0.45, near = x + 1.5 + 1.5 * (i / 2);
        w.boxes.push_back({{near, lane - 0.2, -1.0}, {near + 0.5, lane + 0.2, 0.8}});
      }
    LidarScan s = w.scan(at(x), 1'000'000'000LL + k * kScan);
    SensorFrame f;
    f.stamp = s.stamp;
    f.lidar = &s;
    const FrontendResult r = fe.process(f);
    EXPECT_TRUE(r.valid) << k;
    if (r.valid) worst = std::max(worst, std::abs(r.T_odom_base.x() - x));
  }
  return worst;
}

}  // namespace

// They held the pose back with them, nearly all the way they walked (ADR-0190).
TEST(MovingPoints, PeopleWhoJoinTheRobotDoNotHoldItBack) {
  const double with = corridor_with_people(true, 10, 40);
  const double without = corridor_with_people(false, 10, 40);
  std::cout << "worst error " << with << " m, " << without << " m with their points\n";
  EXPECT_LT(with, 1.0);
  EXPECT_GT(without, 5.0);
}
