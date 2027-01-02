#include "strataslam/place_recognition/wall_match.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <limits>

using namespace strataslam;

namespace {

using Cloud = std::vector<Eigen::Vector3f>;

/// A corridor 2.4 m wide from x = -10 to 10 m: ground, ceiling and two walls, the left one with an
/// opening from `door` to `door` + 2 m, its back 1 m behind.
Cloud corridor(float door) {
  Cloud c;
  for (float x = -10.0f; x <= 10.0f; x += 0.1f) {
    for (float y = -1.2f; y <= 1.2f; y += 0.1f) {
      c.emplace_back(x, y, -0.5f);
      c.emplace_back(x, y, 2.0f);
    }
    for (float z = -0.5f; z <= 2.0f; z += 0.1f) {
      c.emplace_back(x, -1.2f, z);
      c.emplace_back(x, x > door && x < door + 2.0f ? 2.2f : 1.2f, z);
    }
  }
  return c;
}
const Eigen::Vector3d kUp = Eigen::Vector3d::UnitZ();
const Eigen::Isometry3d kHere = Eigen::Isometry3d::Identity();

WallMatch match(const Cloud& walls, const Eigen::Isometry3d& T, const Cloud& map) {
  return match_walls(walls, T, {{&map, kHere}}, WallMatchConfig());
}

}  // namespace

TEST(WallMatch, GroundAndCeilingAreNoWalls) {
  const WallMatchConfig cfg;
  const Cloud walls = wall_points(corridor(3.0f), kUp, cfg);
  ASSERT_GT(walls.size(), 1000u);
  for (const auto& p : walls) EXPECT_GT(std::abs(p.y()), 0.7f) << p.transpose();
}

TEST(WallMatch, AScanFitsItsPlaceAndMissesAWallWhereAnotherDiffers) {
  const WallMatchConfig cfg;
  const Cloud walls = wall_points(corridor(3.0f), kUp, cfg);
  EXPECT_LT(match(walls, kHere, corridor(3.0f)).missing, 0.005);
  // The corridor across the building, its door elsewhere: two openings in twenty metres.
  const WallMatch other = match(walls, kHere, corridor(-1.0f));
  EXPECT_GT(other.missing, 0.06);
  EXPECT_LT(other.missing, 0.15);
  // The map saw through the other's opening where this one has its wall; what is behind a wall of
  // the map it cannot say.
  EXPECT_GT(other.denied, 0.01);
  EXPECT_LT(other.denied, 0.7 * other.missing);
}

TEST(WallMatch, WhatTheMapDidNotSeeItDoesNotDeny) {
  const Cloud walls = wall_points(corridor(3.0f), kUp, WallMatchConfig());
  Cloud half;  // the map's robot has just arrived: it saw the corridor behind it
  for (const auto& p : corridor(3.0f))
    if (p.x() < 0.0f) half.push_back(p);
  const WallMatch m = match(walls, kHere, half);
  EXPECT_GT(m.missing, 0.4);
  EXPECT_LT(m.denied, 0.005);
}

TEST(WallMatch, ATiltedScanIsPutUpright) {
  const WallMatchConfig cfg;
  const Eigen::Isometry3d T(Eigen::AngleAxisd(0.6, Eigen::Vector3d::UnitY()));
  Cloud scan;
  for (const auto& p : corridor(3.0f)) scan.push_back(T.inverse().cast<float>() * p);
  const Cloud walls = wall_points(scan, T.inverse().linear() * kUp, cfg);
  ASSERT_GT(walls.size(), 1000u);
  EXPECT_LT(match(walls, T, corridor(3.0f)).missing, 0.005);
}

TEST(WallMatch, WithoutWallsNothingFits) {
  const WallMatchConfig cfg;
  const float nan = std::numeric_limits<float>::quiet_NaN();
  const Cloud walls = wall_points({{nan, 0.0f, 0.0f}, {1.0f, 0.0f, 0.0f}}, kUp, cfg);
  EXPECT_TRUE(walls.empty());
  EXPECT_EQ(match(walls, kHere, corridor(3.0f)).missing, 1.0);
  const Cloud some = wall_points(corridor(3.0f), kUp, cfg);
  EXPECT_EQ(match_walls(some, kHere, {}, cfg).missing, 1.0);
}
