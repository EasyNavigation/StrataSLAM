// The floor's slope against its walls (ADR-0248).
#include "strataslam/floors/floor_slope.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <random>

using namespace strataslam;
using Eigen::Vector3d;

namespace {

/// A corridor along x, 4 m wide, its floor climbing `slope` (its walls plumb), with pillars whose
/// faces look along it every 3 m unless `bare`. The cloud a LiDAR 1.2 m over the floor at `x` has
/// of it, in its frame.
std::vector<Eigen::Vector3f> corridor(const gtsam::Pose3& T_world_lidar, double slope, bool bare,
                                      std::mt19937& rng, double sigma = 0.01) {
  std::uniform_real_distribution<double> u(0.0, 1.0);
  std::normal_distribution<double> noise(0.0, sigma);
  const double x0 = T_world_lidar.x();
  std::vector<Eigen::Vector3f> cloud;
  const auto add = [&](const Vector3d& p) {
    cloud.emplace_back(T_world_lidar.transformTo(p).cast<float>());
  };
  for (int i = 0; i < 1500; ++i) {
    const double x = x0 + 14.0 * (u(rng) - 0.5), y = 4.0 * (u(rng) - 0.5);
    add({x, y, slope * x + noise(rng)});
    const double wx = x0 + 14.0 * (u(rng) - 0.5);
    add({wx, (i % 2 ? 2.0 : -2.0) + noise(rng), slope * wx + 2.8 * u(rng)});
  }
  if (!bare)
    for (int k = -2; k <= 2; ++k) {
      const double px = 3.0 * (std::round(x0 / 3.0) + k);
      for (int i = 0; i < 150; ++i)
        add({px + noise(rng), 1.2 + 0.8 * u(rng), slope * px + 2.8 * u(rng)});
    }
  return cloud;
}

/// The slope measured over a walk of 10 m, its odometry's frame leaning `lean` rad along the way
/// (which climbs so much a metre on a level floor). Empty if it was not told at the end.
std::optional<double> walked(double slope, double lean, bool bare) {
  std::mt19937 rng(5);
  const gtsam::Pose3 T_odom_world(gtsam::Rot3::Pitch(-lean), gtsam::Point3(0, 0, 0));
  FloorSlope fs;
  std::optional<double> out;
  double sum = 0;
  int n = 0;
  for (double x = 0; x <= 10.0; x += 0.5) {
    // A hand's tilt: the LiDAR's is not the floor's.
    const gtsam::Pose3 T(gtsam::Rot3::RzRyRx(0.05 * std::sin(x), 0.08 * std::cos(2 * x), 0.1),
                         gtsam::Point3(x, 0.2, slope * x + 1.2));
    fs.add(T_odom_world * T, corridor(T, slope, bare, rng));
    out = fs.along(Eigen::Vector2d::UnitX());
    if (out && x > 3.0) sum += *out, ++n;
  }
  if (!out) return out;
  return sum / n;
}

}  // namespace

// The odometry's lean is no slope of the floor: level, it is level, and a ramp is what it is.
TEST(FloorSlope, IsTheFloorsAndNotTheOdometrysLean) {
  for (const double slope : {0.0, 0.03, -0.06})
    for (const double lean : {0.0, 0.04, -0.04}) {
      SCOPED_TRACE(testing::Message() << "slope " << slope << " lean " << lean);
      const auto s = walked(slope, lean, false);
      ASSERT_TRUE(s);
      EXPECT_NEAR(*s, slope, 0.01);
    }
}

// The walls of a bare corridor stand by any vertical that leans along it.
TEST(FloorSlope, ABareCorridorSaysNothingOfItsOwnDirection) {
  EXPECT_FALSE(walked(0.0, 0.04, true));
}

TEST(FloorSlope, SaysNothingWithoutAFloorNorAfterARestart) {
  std::mt19937 rng(1);
  FloorSlope fs;
  EXPECT_FALSE(fs.along(Eigen::Vector2d::UnitX()));
  const gtsam::Pose3 T(gtsam::Rot3(), gtsam::Point3(0, 0, 1.2));
  for (int i = 0; i < 5; ++i) fs.add(T, corridor(T, 0, false, rng));
  EXPECT_TRUE(fs.along(Eigen::Vector2d::UnitX()));
  fs.add(T, {});
  EXPECT_TRUE(fs.along(Eigen::Vector2d::UnitX()));  // the views before still show it
  fs.restart();
  EXPECT_FALSE(fs.along(Eigen::Vector2d::UnitX()));
}

// Up is where the walls stand, once enough of them tell it both ways and the floor is in sight;
// the frame turned by it, they stand plumb in it.
TEST(FloorSlope, UpIsWhereTheWallsStand) {
  std::mt19937 rng(3);
  const gtsam::Pose3 lean(gtsam::Rot3::RzRyRx(0.03, -0.05, 0.0), gtsam::Point3(1, 2, 3));
  const auto after = [&](bool bare, bool street) {
    FloorSlope fs;
    for (double x = 0; x <= 5.0; x += 0.5) {
      const gtsam::Pose3 T(gtsam::Rot3(), gtsam::Point3(x, 0.2, 1.2));
      auto cloud = corridor(T, 0, bare, rng, 0.005);
      if (street) {  // hedges and cars: upright, each its own way
        std::uniform_real_distribution<double> u(-1.0, 1.0);
        for (int k = 0; k < 60; ++k) {
          const Vector3d c(6.0 * u(rng), 1.5 * u(rng), 0.6 * u(rng));
          const double az = M_PI * u(rng), tilt = 0.14 * u(rng);
          const Vector3d side(-std::sin(az), std::cos(az), 0);
          const Vector3d high(tilt * std::cos(az), tilt * std::sin(az), 1);
          for (int i = 0; i < 100; ++i)
            cloud.push_back((c + 0.4 * u(rng) * side + 0.4 * u(rng) * high).cast<float>());
        }
      }
      fs.add(lean * T, cloud);
    }
    return fs;
  };
  FloorSlope fs = after(false, false);
  const auto up = fs.up();
  ASSERT_TRUE(up);
  const Vector3d truth = lean.rotation().matrix() * Vector3d::UnitZ();
  EXPECT_LT(std::acos(up->dot(truth)), 0.012);
  EXPECT_FALSE(after(true, false).up()) << "a bare corridor";
  EXPECT_FALSE(after(false, true).up()) << "a street";
  const auto along = fs.along(Eigen::Vector2d::UnitX());
  fs.moved(lean.inverse());
  ASSERT_TRUE(fs.up());
  EXPECT_LT(std::acos(std::min(1.0, fs.up()->z())), 0.012);
  EXPECT_NEAR(*fs.along(Eigen::Vector2d::UnitX()), *along, 0.005);
  // What the keyframes before saw moved as well: the next one goes on with it.
  fs.add(gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(5, 0.2, 1.2)), {});
  ASSERT_TRUE(fs.up());
  EXPECT_LT(std::acos(std::min(1.0, fs.up()->z())), 0.012);
  EXPECT_NEAR(*fs.along(Eigen::Vector2d::UnitX()), *along, 0.005);
}
