// The occupancy grid of a floor (ADR-0193), as strataslam_tools' grid.py makes it
// (strataslam_tools/tests/test_grid.py has the same cases; test_grid_parity.py compares the two).
#include "strataslam/mapping/occupancy_grid.hpp"

#include <gtest/gtest.h>
#include <unistd.h>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <sstream>

using namespace strataslam;
namespace fs = std::filesystem;

namespace {

/// A floor of 2 keyframes in a room of 4 x 4 m centred on the origin, 1 m apart along x, the
/// second turned 90 deg. Each keyframe's cloud (in its base frame): the walls at 0.3 m above the
/// base, a lamp at 2.5 m (above the robot) and floor points at 0.0 m.
FloorData room() {
  FloorData f;
  f.metadata.id = 0;
  const double s = std::sqrt(0.5);
  struct P {
    KeyframeId id;
    double x, y, qz, qw;
  };
  const P poses[] = {{0, -0.5, 0.0, 0.0, 1.0}, {1, 0.5, 0.0, s, s}};
  std::vector<Eigen::Vector2d> walls;
  for (int i = 0; i <= 80; ++i) {
    const double u = -2.0 + 4.0 * i / 80.0;
    walls.emplace_back(u, -2.0);
  }
  for (int i = 0; i <= 80; ++i) walls.emplace_back(-2.0 + 4.0 * i / 80.0, 2.0);
  for (int i = 0; i <= 80; ++i) walls.emplace_back(-2.0, -2.0 + 4.0 * i / 80.0);
  for (int i = 0; i <= 80; ++i) walls.emplace_back(2.0, -2.0 + 4.0 * i / 80.0);
  for (const P& p : poses) {
    KeyframeRecord k;
    k.id = p.id;
    k.stamp_ns = static_cast<Timestamp>(p.id + 1) * 1'000'000'000;
    k.t = {p.x, p.y, 0.0};
    k.q = Eigen::Quaterniond(p.qw, 0, 0, p.qz);
    f.keyframes.push_back(k);
    const double yaw = 2 * std::atan2(p.qz, p.qw), c = std::cos(yaw), sn = std::sin(yaw);
    PointCloud cloud;
    std::vector<Eigen::Vector2d> local;
    for (const auto& w : walls) {  // world -> this keyframe's base
      const Eigen::Vector2d d = w - Eigen::Vector2d(p.x, p.y);
      local.emplace_back(d.x() * c + d.y() * sn, -d.x() * sn + d.y() * c);
    }
    for (const auto& l : local) cloud.points.emplace_back(l.x(), l.y(), 0.3f);
    cloud.points.emplace_back(0.5f, 0.5f, 2.5f);  // a lamp above the robot
    for (size_t i = 0; i < local.size(); i += 4)  // the floor
      cloud.points.emplace_back(0.5 * local[i].x(), 0.5 * local[i].y(), 0.0f);
    f.clouds[p.id] = cloud;
  }
  return f;
}

/// The PGM pixel of floor point (x, y).
int pixel(const OccupancyGrid& g, const std::vector<uint8_t>& img, double x, double y) {
  const int col = static_cast<int>((x - g.origin_x) / g.resolution);
  const int row = static_cast<int>((y - g.origin_y) / g.resolution);
  return img[static_cast<size_t>(g.rows - 1 - row) * g.cols + col];
}

/// A floor of one keyframe per ray, each from its base at the origin along x: to (x, 0) at height
/// h, from the sensor at `sensor_h` (none: from the base, horizontal).
FloorData rays(const std::vector<std::pair<double, double>>& to, std::optional<double> sensor_h) {
  FloorData f;
  if (sensor_h) f.metadata.cloud_origin = Eigen::Vector3d(0, 0, *sensor_h);
  KeyframeId id = 0;
  for (const auto& [x, h] : to) {
    KeyframeRecord k;
    k.id = id;
    f.keyframes.push_back(k);
    f.clouds[id].points.emplace_back(x, 0.0, h);
    ++id;
  }
  return f;
}

double occupancy_at(const OccupancyGrid& g, double x, double y) {
  const int i = static_cast<int>((y - g.origin_y) / g.resolution);
  const int j = static_cast<int>((x - g.origin_x) / g.resolution);
  return g.occupancy()[static_cast<size_t>(i) * g.cols + j];
}

}  // namespace

TEST(OccupancyGrid, TheWallsAreOccupiedTheRoomFreeAndTheRestUnknown) {
  const auto g = floor_grid(room());
  ASSERT_TRUE(g.ok()) << g.error().message;
  const auto img = g.value().image();
  EXPECT_EQ(pixel(g.value(), img, 2.0, 0.3), 0);  // a wall, seen from both keyframes
  EXPECT_EQ(pixel(g.value(), img, -2.0, -1.0), 0);
  EXPECT_EQ(pixel(g.value(), img, 0.0, 0.0), 254);  // inside the room: crossed by the rays
  EXPECT_EQ(pixel(g.value(), img, -1.3, 1.1), 254);
  EXPECT_EQ(pixel(g.value(), img, 2.3, 0.0), 205);  // behind the wall: never seen
  // The lamp (2.5 m) and the floor (0 m) are outside the band of 0.05-2.0 m.
  EXPECT_EQ(pixel(g.value(), img, 0.0, 1.0), 254);
}

TEST(OccupancyGrid, TheHeightBandDecidesWhatIsAnObstacle) {
  GridOptions above;
  above.min_height = 0.5;  // above the walls' points (0.3 m), below the lamp: nothing to map
  const auto none = floor_grid(room(), above);
  ASSERT_FALSE(none.ok());
  EXPECT_NE(none.error().message.find("no points within the height band"), std::string::npos);
  GridOptions lamp;
  lamp.max_height = 3.0;  // the lamp hangs at (0, 0.5) in the floor
  const auto g = floor_grid(room(), lamp);
  ASSERT_TRUE(g.ok());
  EXPECT_LT(pixel(g.value(), g.value().image(), 0.0, 0.5), 128);
}

// Carried at 1.2 m the band is taken from the ground: the walls, 0.3 m high, are obstacles, and the
// lamp at 2.5 m, 1.3 m over the base, is not (it was the other way round; audit ARQ-02).
TEST(OccupancyGrid, TheBandOfABaseHighAboveTheGroundIsTakenFromTheGround) {
  FloorData f = room();
  EXPECT_EQ(ground_under_base(f), 0.0);
  for (auto& [id, cloud] : f.clouds)
    for (auto& p : cloud.points) p.z() -= 1.2f;
  EXPECT_NEAR(ground_under_base(f), -1.2, 0.05);
  const auto g = floor_grid(f);
  ASSERT_TRUE(g.ok()) << g.error().message;
  const auto img = g.value().image();
  EXPECT_EQ(pixel(g.value(), img, 2.0, 0.3), 0);
  EXPECT_NE(pixel(g.value(), img, 0.0, 0.5), 0);  // under the lamp
  EXPECT_NE(pixel(g.value(), img, 0.0, 1.0), 0);  // the floor
  GridOptions base;
  base.from_ground = false;
  const auto from_base = floor_grid(f, base);
  ASSERT_TRUE(from_base.ok());
  EXPECT_LT(pixel(from_base.value(), from_base.value().image(), 0.0, 0.5), 128);
  // A scanner 0.9 m under the base sees one height alone: no ground, but its walls.
  for (auto& [id, cloud] : f.clouds) {
    std::vector<Eigen::Vector3f> plane;
    for (const auto& p : cloud.points)
      if (std::abs(p.z() + 0.9f) < 0.01f) plane.push_back(p);
    cloud.points = plane;
  }
  EXPECT_EQ(ground_under_base(f), 0.0);
}

TEST(OccupancyGrid, ACellCrossedMoreThanHitIsFree) {
  GridOptions o;
  o.resolution = 0.1;
  // Something seen once at (1, 0) and then seen through four times (a person who walked away).
  auto g = floor_grid(rays({{1.0, 0.3}, {2.0, 0.3}, {2.0, 0.3}, {2.0, 0.3}, {2.0, 0.3}}, {}), o);
  ASSERT_TRUE(g.ok());
  EXPECT_NEAR(occupancy_at(g.value(), 1.0, 0.0), 0.2, 1e-12);
  EXPECT_GT(pixel(g.value(), g.value().image(), 1.0, 0.0), 205);  // free, not the unknown's pixel
  // Seen through a layer higher: it stays an obstacle in its own layer.
  g = floor_grid(rays({{1.0, 0.3}, {2.0, 0.6}, {2.0, 0.6}, {2.0, 0.6}, {2.0, 0.6}}, {}), o);
  EXPECT_NEAR(occupancy_at(g.value(), 1.0, 0.0), 1.0, 1e-12);
  // A table top at 0.8 m seen by a camera at 1.1 m, then rays from it to a wall behind at 0.75 m:
  // over the table they are above 0.8 m (another layer), and the table stays an obstacle.
  g = floor_grid(rays({{1.0, 0.8}, {2.0, 0.75}, {2.0, 0.75}, {2.0, 0.75}, {2.0, 0.75}}, 1.1), o);
  EXPECT_NEAR(occupancy_at(g.value(), 1.0, 0.0), 1.0, 1e-12);
}

// A grid too large for the memory allowed is refused with why, or made with larger cells (a save
// during a run does not take the robot's memory; audit MAPA-10).
TEST(OccupancyGrid, AGridTooLargeIsRefusedOrMadeCoarser) {
  GridOptions o;
  o.max_bytes = 200'000;  // room() takes more at 0.05 m
  const auto refused = floor_grid(room(), o);
  ASSERT_FALSE(refused.ok());
  EXPECT_NE(refused.error().message.find("a coarser resolution is needed"), std::string::npos);
  o.coarsen = true;
  const auto g = floor_grid(room(), o);
  ASSERT_TRUE(g.ok()) << g.error().message;
  EXPECT_GT(g.value().resolution, 0.05);
  EXPECT_LE((g.value().hits.size() + g.value().passes.size()) * 2, o.max_bytes);
}

TEST(OccupancyGrid, CloudsInTheSensorFrameAreRefusedWithWhy) {
  FloorData f = room();
  f.metadata.cloud_frame = "sensor";
  const auto g = floor_grid(f);
  ASSERT_FALSE(g.ok());
  EXPECT_NE(g.error().message.find("sensor's frame"), std::string::npos);
}

TEST(OccupancyGrid, TheDepthCloudsOfAPlanarScannerWithACameraAddTheirObstacles) {
  // A table top 0.8 m high that the scan (0.3 m) passes under: only the depth cloud sees it.
  FloorData f = room();
  for (int i = 0; i < 9; ++i)
    for (int j = 0; j < 9; ++j)
      f.depth_clouds[0].points.emplace_back(0.6 + 0.05 * i, -0.2 + 0.05 * j, 0.8);
  const auto g = floor_grid(f);
  ASSERT_TRUE(g.ok());
  EXPECT_EQ(pixel(g.value(), g.value().image(), 0.3, 0.0), 0);  // keyframe 0's base: (-0.5, 0)
}

TEST(OccupancyGrid, EachFloorsGridIsWrittenBesideItForNav2) {
  const fs::path dir =
      fs::temp_directory_path() / ("strataslam_grid_" + std::to_string(::getpid()));
  fs::remove_all(dir);
  MapData m;
  m.floors.push_back(room());
  FloorData empty;
  empty.metadata.id = 1;
  m.floors.push_back(empty);
  fs::create_directories(dir / "floor_000");
  fs::create_directories(dir / "floor_001");
  std::vector<std::string> lines;
  for (const FloorData& f : m.floors) lines.push_back(write_floor_grid(dir.string(), f));
  EXPECT_NE(lines[0].find("floor_000/occupancy.pgm: "), std::string::npos) << lines[0];
  EXPECT_NE(lines[1].find("floor 1: no grid: no points"), std::string::npos) << lines[1];
  EXPECT_FALSE(fs::exists(dir / "floor_001" / "occupancy.pgm"));
  std::ifstream y(dir / "floor_000" / "occupancy.yaml");
  std::stringstream ys;
  ys << y.rdbuf();
  EXPECT_NE(ys.str().find("image: occupancy.pgm\nmode: trinary\nresolution: 0.05\norigin:\n- "),
            std::string::npos)
      << ys.str();
  EXPECT_NE(ys.str().find("negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n"),
            std::string::npos);
  // As nav2's map_server reads it: free under free_thresh, and what was never seen is not.
  const auto occupied = [](int pixel) { return (255 - pixel) / 255.0; };
  EXPECT_GT(occupied(205), 0.196);
  EXPECT_LT(occupied(254), 0.196);
  std::ifstream p(dir / "floor_000" / "occupancy.pgm", std::ios::binary);
  std::string magic, comment;
  int w = 0, h = 0, maxv = 0;
  std::getline(p, magic);
  std::getline(p, comment);
  p >> w >> h >> maxv;
  p.get();
  const auto g = floor_grid(room());
  EXPECT_EQ(magic, "P5");
  EXPECT_EQ(w, g.value().cols);
  EXPECT_EQ(h, g.value().rows);
  EXPECT_EQ(maxv, 255);
  std::vector<uint8_t> pixels(static_cast<size_t>(w) * h);
  p.read(reinterpret_cast<char*>(pixels.data()), static_cast<std::streamsize>(pixels.size()));
  EXPECT_EQ(pixels, g.value().image());
  fs::remove_all(dir);
}
