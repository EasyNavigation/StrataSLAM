#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <deque>
#include <functional>
#include <iostream>
#include <map>
#include <optional>
#include <random>
#include <set>

#include "strataslam/frontend/lidar_frontend.hpp"
#include "strataslam/mapping/voxel_grid.hpp"
#include "strataslam/pipeline/slam_system.hpp"
#include "strataslam/place_recognition/scan_context.hpp"

using namespace strataslam;
using Eigen::Vector3d;
using Eigen::Vector3f;

namespace {

struct Plane {
  Vector3d o, u, v;
  double su, sv;
};

/// Random samples on the inner faces of an axis-aligned room [lo, hi], plus extra box obstacles.
std::vector<Vector3f> sample_room(const Vector3d& lo, const Vector3d& hi, int n_per_m2,
                                  unsigned seed,
                                  const std::vector<std::pair<Vector3d, Vector3d>>& boxes = {}) {
  std::mt19937 rng(seed);
  std::uniform_real_distribution<double> u(0, 1);
  std::vector<Vector3f> pts;
  const auto face = [&](const Vector3d& o, const Vector3d& a, const Vector3d& b) {
    const int n = static_cast<int>(a.norm() * b.norm() * n_per_m2);
    for (int i = 0; i < n; ++i) pts.push_back((o + u(rng) * a + u(rng) * b).cast<float>());
  };
  const Vector3d d = hi - lo;
  face(lo, Vector3d(d.x(), 0, 0), Vector3d(0, d.y(), 0));                                // floor
  face(Vector3d(lo.x(), lo.y(), hi.z()), Vector3d(d.x(), 0, 0), Vector3d(0, d.y(), 0));  // ceiling
  face(lo, Vector3d(d.x(), 0, 0), Vector3d(0, 0, d.z()));                                // y = lo
  face(Vector3d(lo.x(), hi.y(), lo.z()), Vector3d(d.x(), 0, 0), Vector3d(0, 0, d.z()));
  face(lo, Vector3d(0, d.y(), 0), Vector3d(0, 0, d.z()));  // x = lo
  face(Vector3d(hi.x(), lo.y(), lo.z()), Vector3d(0, d.y(), 0), Vector3d(0, 0, d.z()));
  for (const auto& [blo, bhi] : boxes) {
    const Vector3d e = bhi - blo;
    face(blo, Vector3d(e.x(), 0, 0), Vector3d(0, 0, e.z()));
    face(Vector3d(blo.x(), bhi.y(), blo.z()), Vector3d(e.x(), 0, 0), Vector3d(0, 0, e.z()));
    face(blo, Vector3d(0, e.y(), 0), Vector3d(0, 0, e.z()));
    face(Vector3d(bhi.x(), blo.y(), blo.z()), Vector3d(0, e.y(), 0), Vector3d(0, 0, e.z()));
    face(Vector3d(blo.x(), blo.y(), bhi.z()), Vector3d(e.x(), 0, 0), Vector3d(0, e.y(), 0));
  }
  return pts;
}

std::vector<Vector3f> room() {
  return sample_room({-4, -3, 0}, {4, 3, 3}, 60, 1,
                     {{{1, 0.5, 0}, {2, 1.5, 1.2}},
                      {{-3, -2, 0}, {-2.2, -1.2, 2.0}},
                      {{-1, 1.8, 0}, {0.2, 2.6, 0.7}}});
}

}  // namespace

TEST(LidarRegistration, RecoversKnownTransformInARoom) {
  const auto target = room();
  const gtsam::Pose3 T_true(gtsam::Rot3::RzRyRx(0.01, -0.01, 0.08), Vector3d(0.30, -0.20, 0.05));
  // Source = same surfaces seen from a displaced sensor (a different random sampling).
  auto src_world = sample_room({-4, -3, 0}, {4, 3, 3}, 60, 2,
                               {{{1, 0.5, 0}, {2, 1.5, 1.2}},
                                {{-3, -2, 0}, {-2.2, -1.2, 2.0}},
                                {{-1, 1.8, 0}, {0.2, 2.6, 0.7}}});
  const auto source =
      transform_points(src_world, T_true.inverse().matrix());  // source frame = displaced
  LidarFrontendConfig cfg;
  cfg.scan_voxel = 0.15;
  cfg.max_correspondence = 1.0;
  const gtsam::Pose3 init(gtsam::Rot3::RzRyRx(0, 0, 0.05),
                          Vector3d(0.15, -0.1, 0.0));  // off by ~0.2 m, 3 deg
  const auto out = LidarFrontend::register_clouds(target, source, init, cfg);
  EXPECT_TRUE(out.converged);
  const gtsam::Pose3 err = out.T_target_source.between(T_true);
  EXPECT_LT(err.translation().norm(), 0.01);
  EXPECT_LT(gtsam::Rot3::Logmap(err.rotation()).norm() * 180 / M_PI, 0.1);
  EXPECT_EQ(out.quality.state, TrackingState::Good);
  EXPECT_GT(out.quality.fitness, 0.7);
}

TEST(LidarRegistration, LongCorridorIsDegradedRoomIsGood) {
  LidarFrontendConfig cfg;
  cfg.scan_voxel = 0.15;
  cfg.max_correspondence = 1.0;
  const auto corridor = sample_room({-20, -1, 0}, {20, 1, 2.5}, 60, 3);
  const auto corridor2 = sample_room({-20, -1, 0}, {20, 1, 2.5}, 60, 4);
  const auto shifted =
      transform_points(corridor2, gtsam::Pose3(gtsam::Rot3(), Vector3d(-0.3, 0, 0)).matrix());
  const auto rc = LidarFrontend::register_clouds(corridor, shifted, gtsam::Pose3(), cfg);
  EXPECT_EQ(rc.quality.state, TrackingState::Degraded);
  EXPECT_LT(rc.quality.min_eigenvalue, cfg.degeneracy_threshold);

  const auto r = room();
  const auto r2 = sample_room({-4, -3, 0}, {4, 3, 3}, 60, 5,
                              {{{1, 0.5, 0}, {2, 1.5, 1.2}},
                               {{-3, -2, 0}, {-2.2, -1.2, 2.0}},
                               {{-1, 1.8, 0}, {0.2, 2.6, 0.7}}});
  const auto rr = LidarFrontend::register_clouds(r, r2, gtsam::Pose3(), cfg);
  EXPECT_EQ(rr.quality.state, TrackingState::Good);
  EXPECT_GT(rr.quality.min_eigenvalue, 5 * rc.quality.min_eigenvalue);
}

TEST(LidarRegistration, UnrelatedCloudsAreLost) {
  LidarFrontendConfig cfg;
  cfg.scan_voxel = 0.15;
  const auto a = room();
  const auto b =
      transform_points(sample_room({-40, -30, 0}, {40, 30, 8}, 1, 9), gtsam::Pose3().matrix());
  const auto out = LidarFrontend::register_clouds(a, b, gtsam::Pose3(), cfg);
  EXPECT_EQ(out.quality.state, TrackingState::Lost);
}

TEST(Voxel, DownsampleAveragesAndIsDeterministic) {
  std::vector<Vector3f> pts{{0.01f, 0, 0}, {0.03f, 0, 0}, {1.01f, 0, 0}, {1.02f, 0.01f, 0}};
  const auto out = voxel_downsample(pts, 0.5);
  ASSERT_EQ(out.size(), 2u);
  EXPECT_NEAR(out[0].x(), 0.02f, 1e-6);
  EXPECT_NEAR(out[1].x(), 1.015f, 1e-6);
  EXPECT_EQ(voxel_downsample(pts, 0.5), out);
}

// PERF-08: the floor cloud built keyframe by keyframe is the one downsampled from all the points.
// ADR-0193: a voxel says how many keyframes reached it and which saw it nearest, at what range;
// a keyframe's points in one voxel count once.
TEST(VoxelAccumulator, EachVoxelKeepsItsNearestKeyframeAndHowManySawIt) {
  VoxelAccumulator acc(0.5);
  const Eigen::Matrix4d I = Eigen::Matrix4d::Identity();
  // Keyframe 7, its sensor at the origin: a voxel 4 m away (two points) and one 1 m away, with
  // their intensities.
  const std::vector<float> lit = {10.0f, 20.0f, 5.0f};
  acc.add({{4.1f, 0.1f, 0.1f}, {4.2f, 0.2f, 0.1f}, {1.1f, 0.1f, 0.1f}}, I, {}, {9, 9, 9},
          {7, Eigen::Vector3f::Zero(), &lit});
  // Keyframe 9, its sensor 3 m along x (the points in its frame are where it is): the far voxel
  // from 1 m.
  Eigen::Matrix4d T = I;
  T(0, 3) = 3.0;
  acc.add({{1.15f, 0.1f, 0.1f}}, T, {}, {9, 9, 9}, {9, Eigen::Vector3f::Zero()});
  // Keyframe 11, with no intensity, alone 2 m up: its voxel has none.
  acc.add({{0.1f, 0.1f, 2.1f}}, I, {}, {9, 9, 9}, {11, Eigen::Vector3f::Zero()});
  const PointCloud c = acc.cloud(false);
  ASSERT_EQ(c.points.size(), 3u);
  ASSERT_EQ(c.seen.size(), 3u);
  ASSERT_EQ(c.intensity.size(), 3u);
  EXPECT_FLOAT_EQ(c.intensity[0], 15.0f);  // keyframe 9's point there had none
  EXPECT_FLOAT_EQ(c.intensity[1], 5.0f);
  EXPECT_TRUE(std::isnan(c.intensity[2]));
  EXPECT_EQ(c.seen[0], 2u);  // the far voxel: keyframes 7 and 9
  EXPECT_EQ(c.keyframe[0], 9u);
  EXPECT_NEAR(c.range[0], std::hypot(1.15f, 0.1f, 0.1f), 1e-5);
  EXPECT_EQ(c.seen[1], 1u);
  EXPECT_EQ(c.keyframe[1], 7u);
  EXPECT_TRUE(c.colors.empty());
  // Without sources the cloud says nothing of them, as before.
  VoxelAccumulator plain(0.5);
  plain.add({{1.0f, 0.f, 0.f}}, I, {}, {1, 2, 3});
  EXPECT_TRUE(plain.cloud(true).seen.empty());
  EXPECT_TRUE(plain.cloud(true).intensity.empty());
  // A scan's intensities, averaged where its points share a voxel.
  std::vector<float> mean;
  const auto pts = voxel_downsample({{0.1f, 0.f, 0.f}, {0.2f, 0.f, 0.f}, {3.f, 0.f, 0.f}}, 0.5,
                                    {1.0f, 3.0f, 7.0f}, mean);
  EXPECT_EQ(pts.size(), 2u);
  EXPECT_EQ(mean, (std::vector<float>{2.0f, 7.0f}));
  voxel_downsample({{0.1f, 0.f, 0.f}}, 0.5, {}, mean);
  EXPECT_TRUE(mean.empty());
  EXPECT_EQ(plain.cloud(true).colors.size(), 1u);
}

// A voxel's counts saturate (a cell of 64 bytes): its intensity is then the mean of its first
// 65535 points', and the keyframes that saw it stop at 65535.
TEST(VoxelAccumulator, AVoxelsCountsSaturate) {
  VoxelAccumulator acc(0.5);
  const Eigen::Matrix4d I = Eigen::Matrix4d::Identity();
  const std::vector<Eigen::Vector3f> pts(65535, Eigen::Vector3f(0.1f, 0.1f, 0.1f));
  const std::vector<float> ones(pts.size(), 1.0f);
  acc.add(pts, I, {}, {0, 0, 0}, {1, Eigen::Vector3f::Zero(), &ones});
  const std::vector<float> more(1, 1000.0f);
  for (uint32_t k = 2; k < 65540; ++k)
    acc.add({pts[0]}, I, {}, {0, 0, 0}, {k, Eigen::Vector3f::Zero(), &more});
  const PointCloud c = acc.cloud(false);
  ASSERT_EQ(c.points.size(), 1u);
  EXPECT_FLOAT_EQ(c.intensity[0], 1.0f);
  EXPECT_EQ(c.seen[0], 65535u);
}

TEST(Voxel, PointsAddedAsTheyComeGiveTheCloudOfAllThePoints) {
  std::mt19937 rng(3);
  std::uniform_real_distribution<float> u(-2.0f, 2.0f);
  std::uniform_int_distribution<int> c(0, 255);
  const Eigen::Matrix4d T =
      gtsam::Pose3(gtsam::Rot3::Ypr(0.4, 0.1, -0.2), gtsam::Point3(1.5, -0.7, 0.3)).matrix();
  VoxelAccumulator acc(0.25);
  std::vector<Vector3f> all;
  std::vector<std::array<uint8_t, 3>> all_colors;
  for (int k = 0; k < 4; ++k) {
    std::vector<Vector3f> pts(500);
    std::vector<std::array<uint8_t, 3>> colors(pts.size());
    for (size_t i = 0; i < pts.size(); ++i) {
      pts[i] = {u(rng), u(rng), u(rng)};
      colors[i] = {static_cast<uint8_t>(c(rng)), static_cast<uint8_t>(c(rng)),
                   static_cast<uint8_t>(c(rng))};
    }
    const std::array<uint8_t, 3> grey{128, 128, 128};
    const bool own = k % 2 == 0;  // a keyframe with no colours of its own: grey
    acc.add(pts, T, own ? colors : std::vector<std::array<uint8_t, 3>>(), grey);
    const auto w = transform_points(pts, T);
    all.insert(all.end(), w.begin(), w.end());
    if (own)
      all_colors.insert(all_colors.end(), colors.begin(), colors.end());
    else
      all_colors.insert(all_colors.end(), pts.size(), grey);
  }
  // The centroid and the mean colour of each voxel's points, in the order the voxels are reached.
  PointCloud ref;
  {
    std::map<std::array<int64_t, 3>, size_t> slot;
    std::vector<Eigen::Vector3d> sum;
    std::vector<Eigen::Vector3d> col;
    std::vector<int> n;
    for (size_t i = 0; i < all.size(); ++i) {
      const std::array<int64_t, 3> key{static_cast<int64_t>(std::floor(all[i].x() * 4.0)),
                                       static_cast<int64_t>(std::floor(all[i].y() * 4.0)),
                                       static_cast<int64_t>(std::floor(all[i].z() * 4.0))};
      const auto [it, fresh] = slot.try_emplace(key, sum.size());
      if (fresh) {
        sum.emplace_back(Eigen::Vector3d::Zero());
        col.emplace_back(Eigen::Vector3d::Zero());
        n.push_back(0);
      }
      sum[it->second] += all[i].cast<double>();
      col[it->second] += Eigen::Vector3d(all_colors[i][0], all_colors[i][1], all_colors[i][2]);
      ++n[it->second];
    }
    for (size_t j = 0; j < sum.size(); ++j) {
      ref.points.push_back((sum[j] / n[j]).cast<float>());
      const Eigen::Vector3d m = col[j] / n[j];
      ref.colors.push_back({static_cast<uint8_t>(std::lround(m.x())),
                            static_cast<uint8_t>(std::lround(m.y())),
                            static_cast<uint8_t>(std::lround(m.z()))});
    }
  }
  ASSERT_GT(ref.points.size(), 100u);
  EXPECT_LT(ref.points.size(), all.size());
  EXPECT_EQ(acc.size(), ref.points.size());
  const PointCloud got = acc.colored();
  EXPECT_EQ(got.points, ref.points);
  EXPECT_EQ(got.colors, ref.colors);
  EXPECT_EQ(acc.points(), ref.points);
  EXPECT_EQ(voxel_downsample_colored(all, all_colors, 0.25).colors, ref.colors);
  EXPECT_EQ(voxel_downsample(all, 0.25), ref.points);
}

// ---------------- Scan Context ----------------

namespace {
std::vector<Vector3f> asymmetric_scene(unsigned seed) {
  // An off-centre corridor-like structure with distinct tall and short obstacles at different
  // bearings.
  auto pts = sample_room({-12, -6, -1.5}, {14, 9, 1.5}, 12, seed,
                         {{{4, 1, -1.5}, {5, 2, 1.0}},
                          {{-6, -3, -1.5}, {-4, -2, 0.0}},
                          {{-2, 5, -1.5}, {-1, 6, 1.4}},
                          {{8, -4, -1.5}, {10, -3.5, -0.2}}});
  return pts;
}
}  // namespace

// A point that is not finite is in no sector: it was written out of the matrix (re-audit ROB-03).
TEST(ScanContext, APointOfNoPlaceIsLeftOut) {
  const ScanContextConfig cfg;
  const std::vector<Vector3f> whole{{5.f, 1.f, 1.f}, {-3.f, 8.f, 2.f}};
  constexpr float nan = std::numeric_limits<float>::quiet_NaN();
  std::vector<Vector3f> broken = whole;
  broken.emplace_back(nan, 1.f, 1.f);
  broken.emplace_back(1.f, nan, 1.f);
  broken.emplace_back(2.f, 1.f, nan);
  EXPECT_EQ(make_scan_context(broken, cfg).matrix, make_scan_context(whole, cfg).matrix);
}

TEST(ScanContext, RotatedScanMatchesWithRecoveredYaw) {
  ScanContextConfig cfg;
  cfg.max_range = 20;
  const auto pts = asymmetric_scene(1);
  const ScanContext a = make_scan_context(pts, cfg);
  for (double yaw : {0.0, 0.5, -1.3, 2.9}) {
    // The query is the same place seen with the sensor rotated by `yaw`: points rotate by -yaw.
    const auto rotated =
        transform_points(pts, gtsam::Pose3(gtsam::Rot3::Yaw(-yaw), Vector3d::Zero()).matrix());
    const ScanContext b = make_scan_context(rotated, cfg);
    const ScanContextMatch m = compare_scan_contexts(b, a);
    EXPECT_LT(m.distance, 0.08) << yaw;
    const double d = std::atan2(std::sin(m.yaw - yaw), std::cos(m.yaw - yaw));
    EXPECT_LT(std::abs(d), 2.0 * M_PI / cfg.sectors) << "yaw=" << yaw << " got " << m.yaw;
  }
}

TEST(ScanContext, DifferentPlacesAreFarAndRingKeyIsRotationInvariant) {
  ScanContextConfig cfg;
  cfg.max_range = 20;
  const ScanContext a = make_scan_context(asymmetric_scene(1), cfg);
  const ScanContext c = make_scan_context(sample_room({-3, -2, -1.5}, {3, 2, 1.5}, 40, 7), cfg);
  EXPECT_GT(compare_scan_contexts(c, a).distance, 0.2);
  const auto rot = transform_points(asymmetric_scene(1),
                                    gtsam::Pose3(gtsam::Rot3::Yaw(1.1), Vector3d::Zero()).matrix());
  const ScanContext b = make_scan_context(rot, cfg);
  EXPECT_LT((a.ring_key - b.ring_key).norm(), 0.15);
}

TEST(ScanContext, DatabaseFindsRevisitAndSkipsRecentEntries) {
  ScanContextConfig cfg;
  cfg.max_range = 20;
  cfg.exclude_recent = 5;
  ScanContextDatabase db(cfg);
  for (int i = 0; i < 12; ++i) {
    const unsigned seed = 100 + i;
    db.add(i, make_scan_context(sample_room({-3.0 - 0.7 * i, -2, -1.5}, {3, 2.0 + 0.4 * i, 1.5}, 20,
                                            seed, {{{0.5 * i, 0, -1.5}, {0.5 * i + 1, 1, 1.0}}}),
                                cfg));
  }
  // Query = place 3 re-observed with the sensor rotated by 0.7 rad.
  const auto pts3 = sample_room({-3.0 - 0.7 * 3, -2, -1.5}, {3, 2.0 + 0.4 * 3, 1.5}, 20, 555,
                                {{{1.5, 0, -1.5}, {2.5, 1, 1.0}}});
  const auto q = make_scan_context(
      transform_points(pts3, gtsam::Pose3(gtsam::Rot3::Yaw(-0.7), Vector3d::Zero()).matrix()), cfg);
  const auto res = db.query(q);
  ASSERT_FALSE(res.empty());
  EXPECT_EQ(res.front().id, 3u);
  EXPECT_NEAR(res.front().match.yaw, 0.7, 2.0 * M_PI / cfg.sectors);
  // The same query against a database containing only recent entries finds nothing.
  ScanContextDatabase small(cfg);
  for (int i = 0; i < 4; ++i) small.add(i, make_scan_context(pts3, cfg));
  EXPECT_TRUE(small.query(q).empty());
  // Unless they were taken before a blind restart (ADR-0204), here before keyframe 2.
  const auto before = small.query(q, 2);
  ASSERT_EQ(before.size(), 2u);
  EXPECT_LT(std::max(before[0].id, before[1].id), 2u);
}

TEST(ScanContext, PayloadRoundTrip) {
  ScanContextConfig cfg;
  const ScanContext a = make_scan_context(asymmetric_scene(1), cfg);
  const auto p = ScanContextDatabase::to_payload(a, 1234, 40.f);
  const ScanContext b = ScanContextDatabase::from_payload(p);
  EXPECT_EQ(a.matrix, b.matrix);
  EXPECT_EQ(a.ring_key, b.ring_key);
}

// The clouds a map keeps are at the profile's cell (`sensors.lidar.keyframe_voxel`, ADR-0203), and
// the run on them is tracked the same.
TEST(LidarFrontend, TheKeyframesKeepTheirCloudsAtTheProfilesCell) {
  std::map<double, size_t> points;
  for (const double cell : {0.1, 0.3, 0.6}) {
    Config cfg;
    cfg.sensors.lidar.enabled = true;
    if (cell != 0.3) cfg.sensors.lidar.keyframe_voxel = cell;  // 0.3: `auto`
    SlamSystem slam(cfg, Extrinsics());
    LidarScan scan;
    for (int k = 0; k <= 10; ++k) {
      const gtsam::Pose3 T(gtsam::Rot3(), gtsam::Point3(0.1 * k, 0, 1.0));
      scan.stamp = 1'000'000'000LL + k * 100'000'000LL;
      scan.points.clear();
      for (const auto& p : room())
        scan.points.push_back(T.transformTo(p.cast<double>().eval()).cast<float>());
      slam.add_lidar(scan);
    }
    const MapData map = slam.finalize();
    ASSERT_EQ(map.floors.size(), 1u) << cell;
    ASSERT_GE(map.floors[0].keyframes.size(), 3u) << cell;
    EXPECT_NEAR(map.floors[0].keyframes.back().t.x() - map.floors[0].keyframes.front().t.x(), 1.0,
                0.3)
        << cell;
    for (const auto& [id, cloud] : map.floors[0].clouds) {
      // One point a cell: no more than the cells its points are in.
      std::set<std::array<long, 3>> cells;
      for (const auto& p : cloud.points)
        cells.insert({std::lround(std::floor(p.x() / cell)), std::lround(std::floor(p.y() / cell)),
                      std::lround(std::floor(p.z() / cell))});
      EXPECT_GE(cells.size(), cloud.points.size() * 9 / 10) << cell;
      points[cell] = std::max(points[cell], cloud.points.size());
    }
  }
  EXPECT_GT(points[0.1], 3 * points[0.3]);
  EXPECT_GT(points[0.3], 2 * points[0.6]);
}

// ---------------- LiDAR attitude bounded by the IMU's gravity (ADR-0058) ----------------

namespace {

/// Up in the base frame of the pose the frontend gives to a second scan of the room, taken from
/// where the first one was (a level base), when the IMU reports `up_base` (none: unbounded).
Vector3d up_after_second_scan(const std::optional<Vector3d>& up_base) {
  LidarFrontend fe{LidarFrontendConfig()};
  LidarScan scan;
  scan.points = room();
  SensorFrame f;
  f.lidar = &scan;
  scan.stamp = f.stamp = 1'000'000'000LL;
  EXPECT_TRUE(fe.process(f).valid);
  scan.stamp = f.stamp = 1'100'000'000LL;
  f.up_base = up_base;
  const FrontendResult r = fe.process(f);
  EXPECT_TRUE(r.valid);
  EXPECT_LT(r.T_odom_base.translation().norm(), 0.02);  // the leveling keeps the position
  return r.T_odom_base.rotation().matrix().transpose() * Vector3d::UnitZ();
}

double angle_deg(const Vector3d& a, const Vector3d& b) {
  return std::acos(std::clamp(a.normalized().dot(b.normalized()), -1.0, 1.0)) * 180.0 / M_PI;
}

}  // namespace

TEST(LidarFrontend, TheImusGravityBoundsTheAttitudeToOneDegree) {
  const Vector3d level = Vector3d::UnitZ();
  // Without the IMU: the scan's own attitude, level.
  EXPECT_LT(angle_deg(up_after_second_scan(std::nullopt), level), 0.1);
  // The IMU 0.5 deg away: within the bound, the LiDAR's attitude stands.
  const Vector3d close = gtsam::Rot3::Pitch(0.5 * M_PI / 180).matrix() * level;
  EXPECT_LT(angle_deg(up_after_second_scan(close), level), 0.1);
  // The IMU 5 deg away: the attitude is moved to 1 deg from it, towards where the LiDAR had it.
  const Vector3d tilted = gtsam::Rot3::Pitch(5.0 * M_PI / 180).matrix() * level;
  const Vector3d up = up_after_second_scan(tilted);
  EXPECT_NEAR(angle_deg(up, tilted), 1.0, 0.05);
  EXPECT_NEAR(angle_deg(up, level), 4.0, 0.1);
}

namespace {

/// Up in the base frame of the pose the frontend gives to a second scan of the room taken with the
/// sensor pitched by `pitch_deg` (the first level), when the IMU reports `up_base` with or without
/// its direction (`tilt_only`).
Vector3d up_after_pitched_scan(double pitch_deg, const Vector3d& up_base, bool tilt_only) {
  LidarFrontend fe{LidarFrontendConfig()};
  LidarScan scan;
  scan.points = room();
  SensorFrame f;
  f.lidar = &scan;
  scan.stamp = f.stamp = 1'000'000'000LL;
  EXPECT_TRUE(fe.process(f).valid);
  scan.points = transform_points(
      room(), gtsam::Pose3(gtsam::Rot3::Pitch(pitch_deg * M_PI / 180), Vector3d::Zero())
                  .inverse()
                  .matrix());
  scan.stamp = f.stamp = 1'100'000'000LL;
  f.up_base = up_base;
  f.up_tilt_only = tilt_only;
  const FrontendResult r = fe.process(f);
  EXPECT_TRUE(r.valid);
  return r.T_odom_base.rotation().matrix().transpose() * Vector3d::UnitZ();
}

}  // namespace

// A ground robot's IMU before its heading is learned (ADR-0070): the size of its tilt is known, not
// its direction. The registration keeps its own tilt up to that size plus the bound, in its own
// direction.
TEST(LidarFrontend, BeforeItsHeadingTheImuBoundsTheSizeOfTheTilt) {
  const Vector3d level = Vector3d::UnitZ();
  const Vector3d pitched = gtsam::Rot3::Pitch(5.0 * M_PI / 180).matrix().transpose() * level;
  // The registration has the sensor's 5 deg of pitch; a level IMU cuts it to the bound.
  EXPECT_NEAR(angle_deg(up_after_pitched_scan(5.0, level, true), level), 1.0, 0.05);
  // The IMU tilted by as much, about the other axis (its heading unknown): the registration's
  // pitch stands, where the IMU's direction would have moved it.
  const Vector3d rolled = gtsam::Rot3::Roll(5.0 * M_PI / 180).matrix() * level;
  const Vector3d kept = up_after_pitched_scan(5.0, rolled, true);
  EXPECT_LT(angle_deg(kept, pitched), 0.2);
  EXPECT_GT(angle_deg(up_after_pitched_scan(5.0, rolled, false), pitched), 3.0);
  // The cut keeps the registration's direction: pitch, not roll.
  const Vector3d cut = up_after_pitched_scan(5.0, level, true);
  EXPECT_LT(angle_deg(cut, gtsam::Rot3::Pitch(1.0 * M_PI / 180).matrix().transpose() * level), 0.1);
}

// ---------------- Confined spaces: the rotation is the gyroscope's ----------------

namespace {

/// An elevator cabin, 1.6 x 1.4 x 2.4 m, around the sensor (a handrail on one wall).
std::vector<Vector3f> cabin() {
  return sample_room({-0.8, -0.7, -1.2}, {0.8, 0.7, 1.2}, 400, 3,
                     {{{0.7, -0.5, -0.3}, {0.8, 0.5, -0.25}}});
}

}  // namespace

// Its frame turned under it with its local map (ADR-0279), the odometry goes on as if it had
// started in the turned one.
TEST(LidarFrontend, ItGoesOnInTheFrameItIsMovedTo) {
  LidarFrontend still{LidarFrontendConfig()}, turned{LidarFrontendConfig()};
  const gtsam::Pose3 M(gtsam::Rot3::RzRyRx(0.03, -0.08, 1.4), gtsam::Point3(5.0, -9.0, 0.3));
  const auto world = room();
  for (int i = 0; i < 12; ++i) {
    const gtsam::Pose3 T(gtsam::Rot3::Yaw(0.02 * i), Vector3d(0.08 * i, 0.0, 0.0));
    LidarScan scan;
    scan.points = transform_points(world, T.inverse().matrix());
    SensorFrame f;
    f.lidar = &scan;
    scan.stamp = f.stamp = 1'000'000'000LL + i * 100'000'000LL;
    const FrontendResult a = still.process(f), b = turned.process(f);
    ASSERT_TRUE(a.valid && b.valid) << "scan " << i;
    const gtsam::Pose3 want = i <= 6 ? a.T_odom_base : M * a.T_odom_base;
    EXPECT_TRUE(b.T_odom_base.equals(want, 0.01)) << "scan " << i;
    EXPECT_EQ(b.is_keyframe, a.is_keyframe) << "scan " << i;
    if (i == 6) turned.moved(M);
  }
}

TEST(LidarFrontend, InAConfinedSpaceTheRotationIsTheGyroscopesAndTheTranslationIsRegistered) {
  LidarFrontendConfig cfg;
  cfg.min_range = 0.3;
  LidarFrontend fe{cfg};
  LidarScan scan;
  scan.points = cabin();
  SensorFrame f;
  f.lidar = &scan;
  scan.stamp = f.stamp = 1'000'000'000LL;
  ASSERT_TRUE(fe.process(f).valid);
  // Turned by 25 deg and moved 10 cm: the gyroscope reports the turn 1 deg short.
  const gtsam::Pose3 moved(gtsam::Rot3::Yaw(25.0 * M_PI / 180), Vector3d(0.10, 0.0, 0.0));
  scan.points = transform_points(cabin(), moved.inverse().matrix());
  scan.stamp = f.stamp = 1'100'000'000LL;
  f.gyro_delta = gtsam::Rot3::Yaw(24.0 * M_PI / 180);
  const FrontendResult r = fe.process(f);
  ASSERT_TRUE(r.valid);
  EXPECT_TRUE(r.confined);
  EXPECT_TRUE(r.T_odom_base.translation().allFinite());
  EXPECT_NEAR(gtsam::Rot3::Logmap(r.T_odom_base.rotation()).z() * 180 / M_PI, 24.0, 0.05);
  EXPECT_LT((r.T_odom_base.translation() - Vector3d(0.10, 0, 0)).norm(), 0.05);
}

// A spin faster than the sweep's correction can follow is tracked, and said to be degraded (audit
// PIPE-06); at the pace of a robot or of a person it is good.
TEST(LidarFrontend, AScanOfAFastSpinIsDegraded) {
  const std::vector<Vector3f> hall =
      sample_room({-9, -7, -1.2}, {8, 8, 2.5}, 12, 5,
                  {{{3, 2, -1.2}, {4, 4, 1}}, {{-6, -5, -1.2}, {-5, -2, 0.5}}});
  const auto spun = [&](double rad_s) {
    LidarFrontend fe{LidarFrontendConfig()};
    LidarScan scan;
    SensorFrame f;
    f.lidar = &scan;
    FrontendResult r;
    for (int i = 0; i < 5; ++i) {
      const gtsam::Rot3 R = gtsam::Rot3::Yaw(rad_s * 0.1 * i);
      scan.points = transform_points(hall, gtsam::Pose3(R, Vector3d::Zero()).inverse().matrix());
      scan.stamp = f.stamp = 1'000'000'000LL + i * 100'000'000LL;
      if (i > 0) f.gyro_delta = gtsam::Rot3::Yaw(rad_s * 0.1);
      r = fe.process(f);
      EXPECT_TRUE(r.valid) << rad_s << " " << i;
    }
    return r.quality.state;
  };
  EXPECT_EQ(spun(1.5), TrackingState::Good);
  EXPECT_EQ(spun(5.0), TrackingState::Degraded);
}

// A ray without return comes as a null point: with `min_range: 0` they are left out all the same
// (audit PIPE-13: they went into the map, one more wall that travels with the sensor).
TEST(LidarFrontend, NullPointsAreLeftOutWithNoMinimumRangeToo) {
  LidarFrontendConfig cfg;
  cfg.min_range = 0.0;
  LidarFrontend fe{cfg};
  LidarScan scan;
  scan.points = cabin();
  scan.points.insert(scan.points.begin() + 100, 2000, Vector3f::Zero());
  SensorFrame f;
  f.lidar = &scan;
  scan.stamp = f.stamp = 1'000'000'000LL;
  const FrontendResult r = fe.process(f);
  ASSERT_TRUE(r.valid);
  ASSERT_FALSE(fe.last_keyframe_cloud().empty());
  for (const auto& p : fe.last_keyframe_cloud()) EXPECT_GT(p.norm(), 0.1f);
}

// A LiDAR that sweeps at 10 Hz and sends 20 scans a second (a Livox Mid-360 on a Go2) sees the
// floor by the robot in one scan and the hall in the next: no confined space. A cabin is one in
// both.
TEST(LidarFrontend, HalfASweepThatSeesOnlyWhatIsNearIsNoConfinedSpace) {
  const std::vector<Vector3f> hall =
      sample_room({-9, -7, -1.2}, {8, 8, 2.5}, 12, 5,
                  {{{3, 2, -1.2}, {4, 4, 1}}, {{-6, -5, -1.2}, {-5, -2, 0.5}}});
  std::vector<Vector3f> near;
  for (const auto& p : hall)
    if (p.norm() < 2.5) near.push_back(p);
  ASSERT_GT(near.size(), 100U);
  const auto confined = [](const std::vector<Vector3f>& even, const std::vector<Vector3f>& odd) {
    LidarFrontendConfig cfg;
    cfg.min_range = 0.3;
    LidarFrontend fe{cfg};
    LidarScan scan;
    SensorFrame f;
    f.lidar = &scan;
    int n = 0;
    for (int i = 0; i < 20; ++i) {
      scan.points = i % 2 ? odd : even;
      scan.stamp = f.stamp = 1'000'000'000LL + i * 50'000'000LL;
      n += fe.process(f).confined;
    }
    return n;
  };
  EXPECT_EQ(confined(hall, near), 0);
  EXPECT_EQ(confined(cabin(), cabin()), 20);
}

namespace {

/// Where a frontend puts the sensor after a turn of 0.1 rad and a step of 0.22 m in a room, the
/// gyroscope reporting `gyro_yaw` (rad) for it, or nothing.
gtsam::Pose3 after_a_turn_in_a_room(std::optional<double> gyro_yaw) {
  LidarFrontend fe{LidarFrontendConfig()};
  LidarScan scan;
  scan.points = room();
  SensorFrame f;
  f.lidar = &scan;
  scan.stamp = f.stamp = 1'000'000'000LL;
  EXPECT_TRUE(fe.process(f).valid);
  const gtsam::Pose3 moved(gtsam::Rot3::Yaw(0.1), Vector3d(0.2, 0.1, 0.0));
  scan.points = transform_points(room(), moved.inverse().matrix());
  scan.stamp = f.stamp = 1'100'000'000LL;
  if (gyro_yaw) f.gyro_delta = gtsam::Rot3::Yaw(*gyro_yaw);
  const FrontendResult r = fe.process(f);
  EXPECT_TRUE(r.valid);
  EXPECT_FALSE(r.confined);
  return r.T_odom_base;
}

}  // namespace

// In the open the registration's turn stands when the gyroscope differs from it by a few degrees:
// mostly the registration correcting itself against its local map.
TEST(LidarFrontend, OutOfConfinedSpacesATurnAFewDegreesOffTheGyroscopeIsTheRegistrations) {
  const gtsam::Pose3 alone = after_a_turn_in_a_room(std::nullopt);
  EXPECT_NEAR(alone.rotation().yaw(), 0.1, 0.005);
  EXPECT_TRUE(alone.equals(after_a_turn_in_a_room(0.1 + 1.0 * M_PI / 180), 1e-12));
  EXPECT_TRUE(alone.equals(after_a_turn_in_a_room(0.1 + 5.0 * M_PI / 180), 1e-12));
}

// A registration that turns by many degrees the gyroscope did not see snapped to a wrong match (at
// the door of an elevator cabin): the scan takes the gyroscope's rotation, and the registration
// solves the translation only.
TEST(LidarFrontend, OutOfConfinedSpacesASnapTheGyroscopeDidNotSeeIsTheGyroscopes) {
  const double gyro = 0.1 - 15.0 * M_PI / 180;
  const gtsam::Pose3 r = after_a_turn_in_a_room(gyro);
  EXPECT_NEAR(r.rotation().yaw(), gyro, 1e-3);  // not the registration's 0.1
  EXPECT_TRUE(r.translation().allFinite());
}

// A registration that leans a ground robot by many degrees in one scan, on a handful of points,
// snapped to a wrong match (ADR-0273): a Summit XL replayed from the move, its IMU not heard yet,
// rolled 44 deg in a scan and opened a staircase. In a round tunnel all but a rib fits at any roll:
// the scan keeps the attitude it had. A robot that does fall over, in a room, has fallen.
TEST(LidarFrontend, AGroundRobotDoesNotLeanTensOfDegreesInAScan) {
  std::vector<Vector3f> tunnel;
  for (double x = -12; x <= 12; x += 0.3)
    for (double a = 0; a < 2 * M_PI; a += 0.045)
      tunnel.emplace_back(x, 7 * std::cos(a), 7 * std::sin(a));
  for (const double end : {-12.0, 12.0})
    for (double y = -6.8; y < 7; y += 0.3)
      for (double z = -6.8; z < 7; z += 0.3)
        if (std::hypot(y, z) < 7) tunnel.emplace_back(end, y, z);
  std::vector<Vector3f> rib;
  for (double x = -5; x <= 5; x += 0.2)
    for (double r = 5.6; r < 7; r += 0.2) rib.emplace_back(x, r, 0);
  const std::vector<Vector3f> room =
      sample_room({-9, -7, -1.2}, {8, 8, 2.5}, 12, 5,
                  {{{3, 2, -1.2}, {4, 4, 1}}, {{-6, -5, -1.2}, {-5, -2, 0.5}}});
  const auto lean = [](std::vector<Vector3f> place, const std::vector<Vector3f>& more, double deg,
                       bool ground) {
    place.insert(place.end(), more.begin(), more.end());
    LidarFrontendConfig cfg;
    cfg.min_range = 0.3;
    cfg.ground_contact = ground;
    LidarFrontend fe{cfg};
    LidarScan scan;
    SensorFrame f;
    f.lidar = &scan;
    FrontendResult r;
    for (int k = 0; k < 6; ++k) {
      const gtsam::Pose3 at(gtsam::Rot3::Roll(k < 5 ? 0.0 : deg * M_PI / 180), Vector3d(0, 0, 0));
      scan.points = transform_points(place, at.inverse().matrix());
      scan.stamp = f.stamp = 1'000'000'000LL + k * 100'000'000LL;
      r = fe.process(f);
      EXPECT_TRUE(r.valid) << k;
    }
    return r.T_odom_base.rotation().roll() * 180.0 / M_PI;
  };
  EXPECT_NEAR(lean(tunnel, rib, 11.0, true), 0.0, 1.0);
  EXPECT_NEAR(lean(tunnel, rib, 11.0, false), 11.0, 1.0) << "without wheels it may";
  EXPECT_NEAR(lean(room, {}, 12.0, true), 12.0, 1.0) << "it fell";
}

// Out of a cabin the local map is mostly the cabin for as long as the base stays by its door, not
// for some seconds: a robot that waited 14 s there turned 7.6 deg in one scan with the gyroscope
// still, and the whole floor was mapped turned by it.
TEST(LidarFrontend, ByTheDoorOfACabinTheGyroscopesTightBoundHoldsUntilTheBaseWalksAway) {
  // Farther than twice `confined_range` all around: out of the confined space at once.
  const std::vector<Vector3f> hall =
      sample_room({-9, -7, -1.2}, {8, 8, 2.5}, 12, 5,
                  {{{3, 2, -1.2}, {4, 4, 1}}, {{-6, -5, -1.2}, {-5, -2, 0.5}}});
  const double off = 5.0 * M_PI / 180;  // under the bound in the open, over the one by the door
  const auto turned = [&](double wait_s, double walk_m, bool come_back = false) {
    LidarFrontendConfig cfg;
    cfg.min_range = 0.3;
    cfg.gyro_gate_m = 1.0;
    LidarFrontend fe{cfg};
    LidarScan scan;
    SensorFrame f;
    f.lidar = &scan;
    Timestamp t = 1'000'000'000LL;
    const auto see = [&](const std::vector<Vector3f>& points, const gtsam::Pose3& at,
                         const gtsam::Rot3& gyro) {
      scan.points = transform_points(points, at.inverse().matrix());
      scan.stamp = f.stamp = t;
      f.gyro_delta = gyro;
      t += 100'000'000LL;
      const FrontendResult r = fe.process(f);
      EXPECT_TRUE(r.valid);
      return r;
    };
    EXPECT_TRUE(see(cabin(), gtsam::Pose3(), gtsam::Rot3()).confined);
    fe.reset(gtsam::Pose3());  // as the pipeline does when the ride ends
    EXPECT_FALSE(see(hall, gtsam::Pose3(), gtsam::Rot3()).confined);
    double x = 0.0;
    const auto walk = [&](double to) {
      while (std::abs(to - x) > 1e-9) {
        x += std::clamp(to - x, -0.1, 0.1);
        see(hall, gtsam::Pose3(gtsam::Rot3(), Vector3d(x, 0, 0)), gtsam::Rot3());
      }
    };
    walk(walk_m);
    for (int i = 0; i < static_cast<int>(wait_s * 10); ++i)
      see(hall, gtsam::Pose3(gtsam::Rot3(), Vector3d(x, 0, 0)), gtsam::Rot3());
    if (come_back) walk(0.0);
    return see(hall, gtsam::Pose3(gtsam::Rot3::Yaw(off), Vector3d(x, 0, 0)), gtsam::Rot3())
        .T_odom_base.rotation()
        .yaw();
  };
  EXPECT_NEAR(turned(2.0, 0.0), 0.0, 0.005) << "just out of it";
  EXPECT_NEAR(turned(15.0, 0.0), 0.0, 0.005) << "waiting by the door";
  EXPECT_NEAR(turned(2.0, 1.5), 0.0, 0.005) << "a few seconds after it, wherever it is";
  EXPECT_NEAR(turned(15.0, 1.5), off, 0.005) << "walked away: the registration's";
  EXPECT_NEAR(turned(15.0, 1.5, true), off, 0.005) << "and back: its map is the floor's by then";
}

// Scans that turn 2 deg further than the gyroscope each, under the bound of one scan, for a second:
// 20 deg together (a Summit XL's in a curve: 32 deg where the gyroscope and the wheels turned 16).
// The heading is the gyroscope's once they add up; 4 deg over it stand.
TEST(LidarFrontend, ScansThatSlipAFewDegreesEachTakeTheGyroscopesHeadingOnceTheyAddUp) {
  const std::vector<Vector3f> hall =
      sample_room({-9, -7, -1.2}, {8, 8, 2.5}, 12, 5,
                  {{{3, 2, -1.2}, {4, 4, 1}}, {{-6, -5, -1.2}, {-5, -2, 0.5}}});
  constexpr double kDeg = M_PI / 180;
  const auto worst = [&](double slip_each, int scans) {
    LidarFrontendConfig cfg;
    cfg.min_range = 0.3;
    LidarFrontend fe{cfg};
    LidarScan scan;
    SensorFrame f;
    f.lidar = &scan;
    double off = 0.0;
    for (int i = 0; i < 15 + scans; ++i) {
      const double yaw = 1.0 * i * kDeg, slip = std::max(0, i - 14) * slip_each * kDeg;
      scan.points = transform_points(
          hall, gtsam::Pose3(gtsam::Rot3::Yaw(yaw + slip), Vector3d(0, 0, 0)).inverse().matrix());
      scan.stamp = f.stamp = 1'000'000'000LL + i * 100'000'000LL;
      f.gyro_delta = gtsam::Rot3::Yaw(i ? kDeg : 0.0);
      const FrontendResult r = fe.process(f);
      EXPECT_TRUE(r.valid);
      off = std::max(off, std::abs(r.T_odom_base.rotation().yaw() - yaw));
    }
    return off / kDeg;
  };
  EXPECT_LT(worst(2.0, 10), 12.0);
  EXPECT_NEAR(worst(0.4, 10), 4.0, 0.5);
}

// A registration's heading swings a degree or two in a manoeuvre and comes back. In a cabin the
// turn is the gyroscope's: entered on such a swing, it stayed for the whole ride, and the floor
// reached was mapped turned by it (2.5 deg on a recorded run).
TEST(LidarFrontend, ACabinIsEnteredAtTheHeadingTheScansHadSettledAt) {
  const std::vector<Vector3f> hall =
      sample_room({-9, -7, -1.2}, {8, 8, 2.5}, 12, 5,
                  {{{3, 2, -1.2}, {4, 4, 1}}, {{-6, -5, -1.2}, {-5, -2, 0.5}}});
  LidarFrontendConfig cfg;
  cfg.min_range = 0.3;
  LidarFrontend fe{cfg};
  LidarScan scan;
  SensorFrame f;
  f.lidar = &scan;
  Timestamp t = 1'000'000'000LL;
  // The body turns by `yaw`, as the gyroscope says; the scan shows it `swing` further.
  double yaw = 0.0, seen = 0.0;
  const auto see = [&](const std::vector<Vector3f>& points, double to, double swing) {
    scan.points = transform_points(
        points, gtsam::Pose3(gtsam::Rot3::Yaw(to + swing), Vector3d(0, 0, 0)).inverse().matrix());
    scan.stamp = f.stamp = t;
    f.gyro_delta = gtsam::Rot3::Yaw(to - yaw);
    yaw = to;
    t += 100'000'000LL;
    const FrontendResult r = fe.process(f);
    EXPECT_TRUE(r.valid);
    seen = r.T_odom_base.rotation().yaw();
    return r;
  };
  constexpr double kDeg = M_PI / 180;
  for (int i = 0; i < 30; ++i) EXPECT_FALSE(see(hall, 0.0, 0.0).confined);
  for (int i = 1; i <= 5; ++i) see(hall, 4.0 * i * kDeg, 0.0);  // 40 deg/s
  see(hall, 20.0 * kDeg, 2.5 * kDeg);
  EXPECT_NEAR(seen, 22.5 * kDeg, 0.3 * kDeg) << "in the open the scan's heading stands";
  const gtsam::Pose3 before(gtsam::Rot3::Yaw(seen), Vector3d(0, 0, 0));
  const FrontendResult in = see(cabin(), 20.0 * kDeg, 0.0);
  EXPECT_TRUE(in.confined);
  EXPECT_NEAR(seen, 20.0 * kDeg, 0.3 * kDeg);
  EXPECT_NEAR(in.delta.rotation().yaw(), -2.5 * kDeg, 0.3 * kDeg) << "the step carries it";
  for (int i = 0; i < 10; ++i) see(cabin(), 20.0 * kDeg, 0.0);
  EXPECT_NEAR(seen, 20.0 * kDeg, 0.3 * kDeg) << "taken out once";
  // Out by the door, the pipeline restarting the frontend there: three steps under the bound of one
  // scan (2 deg) with the body still, which added up to 3.6 deg.
  fe.reset(gtsam::Pose3(gtsam::Rot3::Yaw(20.0 * kDeg), Vector3d(0, 0, 0)));
  EXPECT_FALSE(see(hall, 20.0 * kDeg, 0.0).confined);
  for (int i = 0; i < 5; ++i) see(hall, 20.0 * kDeg, 0.0);
  see(hall, 20.0 * kDeg, 0.7 * kDeg);
  EXPECT_NEAR(seen, 20.7 * kDeg, 0.3 * kDeg) << "a small swing stands";
  see(hall, 20.0 * kDeg, 1.8 * kDeg);
  EXPECT_NEAR(seen, 20.0 * kDeg, 0.3 * kDeg);
  see(hall, 20.0 * kDeg, 3.6 * kDeg);
  EXPECT_NEAR(seen, 20.0 * kDeg, 0.3 * kDeg);
}

// ---------------- Degenerate registration: bounded by a physical acceleration ----------------

namespace {

/// Where the frontend puts a sensor that stood still for two scans and then shows up `jump`
/// metres along a corridor (along `axis`) in the next one, 0.1 s later. Along the corridor only a
/// small box constrains the registration: it is `Degraded`, but sees the jump.
Vector3d after_a_jump(double jump, double max_acceleration, TrackingState* state,
                      const Vector3d& axis = Vector3d::UnitX()) {
  LidarFrontendConfig cfg;
  cfg.max_acceleration = max_acceleration;
  LidarFrontend fe{cfg};
  const auto corridor =
      sample_room({-20, -1, -1.2}, {20, 1, 1.3}, 60, 7, {{{1.0, 0.6, -1.2}, {1.3, 1.0, -0.9}}});
  LidarScan scan;
  scan.points = corridor;
  SensorFrame f;
  f.lidar = &scan;
  for (int i = 0; i < 2; ++i) {
    scan.stamp = f.stamp = 1'000'000'000LL + i * 100'000'000LL;
    EXPECT_TRUE(fe.process(f).valid);
  }
  scan.points =
      transform_points(corridor, gtsam::Pose3(gtsam::Rot3(), Vector3d(-jump * axis)).matrix());
  scan.stamp = f.stamp = 1'200'000'000LL;
  const FrontendResult r = fe.process(f);
  EXPECT_TRUE(r.valid);
  *state = r.quality.state;
  return r.T_odom_base.translation();
}

}  // namespace

TEST(LidarFrontend, ADegenerateRegistrationMovesNoFurtherThanAPhysicalAccelerationAllows) {
  TrackingState state;
  // Without the bound the registration follows the box: the jump is seen.
  const Vector3d free = after_a_jump(0.8, 0.0, &state);
  ASSERT_EQ(state, TrackingState::Degraded);
  ASSERT_NEAR(free.x(), 0.8, 0.1);
  // 30 m/s^2 over 0.1 s: 0.3 m along the corridor; across it nothing changes.
  const Vector3d bounded = after_a_jump(0.8, 30.0, &state);
  EXPECT_NEAR(bounded.x(), 0.3, 0.02);
  EXPECT_NEAR(bounded.y(), free.y(), 0.02);
  EXPECT_NEAR(bounded.z(), free.z(), 0.02);
  // A step a sensor can make (0.1 m from standing, 20 m/s^2) is taken as registered.
  const Vector3d step = after_a_jump(0.1, 30.0, &state);
  EXPECT_NEAR(step.x(), 0.1, 0.03);
}

// ADR-0182: the bound holds across the weak direction too. A drone 20 m up, its registration
// degraded all flight, took +8 m/s upwards in one scan (a wrong minimum, well observed by the
// registration's own measure), and the velocity model carried it 30 m up and upside down.
TEST(LidarFrontend, ADegenerateRegistrationJumpsInNoDirectionFurtherThanAnAccelerationAllows) {
  TrackingState state;
  const Vector3d free = after_a_jump(0.8, 0.0, &state, Vector3d::UnitZ());
  ASSERT_EQ(state, TrackingState::Degraded);
  ASSERT_NEAR(free.z(), 0.8, 0.05) << "the floor and ceiling show the jump";
  const Vector3d bounded = after_a_jump(0.8, 30.0, &state, Vector3d::UnitZ());
  EXPECT_NEAR(bounded.z(), 0.3, 0.02);
  EXPECT_NEAR(bounded.head<2>().norm(), 0.0, 0.05);
}

// ADR-0250: a sensor standing still comes into sight of steps 1.2 m over the floor it knows (a
// landing's upper flight, a door that opens). Nothing of the map matches them; the registration
// matched them to the floor under them, and halfway down the scan was on nothing.
TEST(LidarFrontend, AScanThatSeesWhatTheMapHasNotDoesNotJumpToIt) {
  std::mt19937 rng(3);
  std::uniform_real_distribution<float> u(-4.0F, 4.0F), h(-1.2F, 2.0F);
  std::normal_distribution<float> noise(0.0F, 0.005F);
  const auto scan_of = [&](float steps) {
    std::vector<Vector3f> pts;
    for (int i = 0; i < 6000; ++i) {
      const float x = u(rng), y = u(rng);
      const bool up = static_cast<int>(std::floor(x)) % 2 == 0;
      pts.emplace_back(x, y, -1.2F + (up ? steps : 0.0F) + noise(rng));
    }
    for (int i = 0; i < 2000; ++i) {
      const float side = i % 4 < 2 ? 4.0F : -4.0F, along = u(rng), z = h(rng);
      if (i % 2)
        pts.emplace_back(side + noise(rng), along, z);
      else
        pts.emplace_back(along, side + noise(rng), z);
    }
    return pts;
  };
  const auto height = [&](double max_acceleration, bool gyro, float steps = 1.2F,
                          bool accelerometer = false, float shaking = 0.0F) {
    LidarFrontendConfig cfg;
    cfg.max_acceleration = max_acceleration;
    LidarFrontend fe{cfg};
    LidarScan scan;
    SensorFrame f;
    f.lidar = &scan;
    if (gyro) f.gyro_delta = gtsam::Rot3();
    if (accelerometer) f.vertical_accel = 0.0;
    FrontendResult r;
    for (int i = 0; i < 10; ++i) {
      scan.points = scan_of(i == 9 ? steps : 0.0F);
      if (i > 0 && i < 7)
        for (Vector3f& p : scan.points) p.z() += i % 2 ? shaking : -shaking;
      scan.stamp = f.stamp = 1'000'000'000LL + i * 100'000'000LL;
      r = fe.process(f);
      EXPECT_TRUE(r.valid);
    }
    return r.T_odom_base.z();
  };
  EXPECT_GT(std::abs(height(0.0, true)), 0.3) << "what the first registration alone does";
  EXPECT_NEAR(height(30.0, true), 0.0, 0.05);
  EXPECT_GT(std::abs(height(30.0, false)), 0.3) << "nothing bounds its turn: as before";
  // Lower steps, a jump that a body can make: only the accelerometer tells (ADR-0259).
  EXPECT_GT(std::abs(height(30.0, true, 0.9F)), 0.2);
  EXPECT_NEAR(height(30.0, true, 0.9F, true), 0.0, 0.03);
  // Where the scans' own heights jump about, it has nothing to tell by.
  EXPECT_GT(std::abs(height(30.0, true, 0.9F, true, 0.06F)), 0.15);
}

// ---------------- A planar scanner (lidar.type: 2d, ADR-0066) ----------------

namespace {

/// The walls of a room of 8 x 6 m with three boxes (tables, a cupboard), as 2D segments.
std::vector<std::pair<Eigen::Vector2d, Eigen::Vector2d>> floor_plan() {
  std::vector<std::pair<Eigen::Vector2d, Eigen::Vector2d>> s;
  const auto box = [&](double x0, double y0, double x1, double y1) {
    s.push_back({{x0, y0}, {x1, y0}});
    s.push_back({{x1, y0}, {x1, y1}});
    s.push_back({{x1, y1}, {x0, y1}});
    s.push_back({{x0, y1}, {x0, y0}});
  };
  box(-4, -3, 4, 3);
  box(1.0, 0.5, 2.0, 1.5);
  box(-3.0, -2.0, -2.2, -1.2);
  box(-1.0, 1.8, 0.2, 2.6);
  return s;
}

/// A sweep of 190 deg in 0.33 deg steps (a Tiago's base laser) from (x, y, heading) in the plan:
/// the nearest wall along each ray, in the scanner's frame (z = 0), up to 10 m.
std::vector<Vector3f> sweep(double x, double y, double heading) {
  std::vector<Vector3f> pts;
  const auto plan = floor_plan();
  for (double a = -95.0; a <= 95.0; a += 0.333) {
    const double th = heading + a * M_PI / 180.0;
    const Eigen::Vector2d o(x, y), d(std::cos(th), std::sin(th));
    double best = 10.0;
    for (const auto& [p, q] : plan) {
      const Eigen::Vector2d e = q - p;
      const double den = d.x() * e.y() - d.y() * e.x();
      if (std::abs(den) < 1e-12) continue;
      const Eigen::Vector2d w = p - o;
      const double t = (w.x() * e.y() - w.y() * e.x()) / den;
      const double u = (w.x() * d.y() - w.y() * d.x()) / den;
      if (t > 0.05 && u >= 0.0 && u <= 1.0) best = std::min(best, t);
    }
    if (best < 10.0) {
      const double r = best, b = a * M_PI / 180.0;
      pts.emplace_back(static_cast<float>(r * std::cos(b)), static_cast<float>(r * std::sin(b)),
                       0.f);
    }
  }
  return pts;
}

LidarFrontendConfig planar_config() {
  LidarFrontendConfig c;
  c.planar_scan = true;
  c.scan_voxel = c.map_voxel = c.keyframe_cloud_voxel = 0.05;
  c.max_correspondence = 0.5;
  c.min_points = 30;
  c.min_range = 0.1;
  c.max_range = 10.0;
  return c;
}

}  // namespace

TEST(PlanarScan, TheRegistrationRecoversTheMotionInThePlaneAndHoldsTheRest) {
  // Two sweeps 0.3 m, -0.2 m and 8 deg apart; the guess 0.1 m and 3 deg off in the plane, and with
  // a height, roll and pitch (the prediction's) that nothing in the sweeps measures.
  const auto target = sweep(0.0, 0.0, 0.0);
  const auto source = sweep(0.30, -0.20, 8.0 * M_PI / 180.0);
  const double roll = 0.5 * M_PI / 180.0, pitch = -0.3 * M_PI / 180.0;
  const gtsam::Pose3 init(gtsam::Rot3::Ypr(5.0 * M_PI / 180.0, pitch, roll),
                          Vector3d(0.22, -0.14, 0.02));
  const auto out = LidarFrontend::register_clouds(target, source, init, planar_config());
  ASSERT_TRUE(out.converged);
  EXPECT_EQ(out.quality.state, TrackingState::Good);
  const gtsam::Pose3& T = out.T_target_source;
  EXPECT_NEAR(T.x(), 0.30, 0.01);
  EXPECT_NEAR(T.y(), -0.20, 0.01);
  EXPECT_NEAR(T.rotation().yaw() * 180.0 / M_PI, 8.0, 0.2);
  // They stay at the guess (the copies stacked for the registration would otherwise "measure" a
  // roll and pitch of walls they only assume vertical), up to the coupling of turning about the
  // sensor's own z, tilted by the guess: 0.2 mm and 0.03 deg here; freed, they would go to 0.
  EXPECT_NEAR(T.z(), 0.02, 1e-3);
  EXPECT_NEAR(T.rotation().roll(), roll, 0.05 * M_PI / 180.0);
  EXPECT_NEAR(T.rotation().pitch(), pitch, 0.05 * M_PI / 180.0);
}

TEST(PlanarScan, ASweepAlongOneWallIsDegradedNotGood) {
  // Facing a long wall at 1 m with nothing else in reach: the motion along it is unobserved.
  std::vector<Vector3f> wall;
  for (double y = -3.0; y <= 3.0; y += 0.02) wall.emplace_back(1.0f, static_cast<float>(y), 0.f);
  const auto out = LidarFrontend::register_clouds(wall, wall, gtsam::Pose3(), planar_config());
  EXPECT_EQ(out.quality.state, TrackingState::Degraded);
}

TEST(PlanarScan, TheFrontendTracksAPathThroughTheRoom) {
  // 4 s at 10 Hz: forward along x, then turning at 0.6 rad/s.
  LidarFrontend fe{planar_config()};
  double x = -1.5, y = 0.0, th = 0.0;
  FrontendResult r;
  for (int k = 0; k <= 40; ++k) {
    if (k > 0) {
      if (k <= 20) {
        x += 0.05;
      } else {
        th += 0.06;
        x += 0.04 * std::cos(th);
        y += 0.04 * std::sin(th);
      }
    }
    LidarScan scan;
    scan.points = sweep(x, y, th);
    scan.stamp = 1'000'000'000LL + k * 100'000'000LL;
    SensorFrame f;
    f.lidar = &scan;
    f.stamp = scan.stamp;
    r = fe.process(f);
    ASSERT_TRUE(r.valid) << "sweep " << k;
  }
  // The frontend's frame is the first sweep's: the truth relative to it.
  const gtsam::Pose3 start(gtsam::Rot3(), Vector3d(-1.5, 0.0, 0.0));
  const gtsam::Pose3 truth = start.between(gtsam::Pose3(gtsam::Rot3::Yaw(th), Vector3d(x, y, 0)));
  const gtsam::Pose3 err = r.T_odom_base.between(truth);
  EXPECT_LT(err.translation().norm(), 0.03);
  EXPECT_LT(std::abs(err.rotation().yaw()) * 180.0 / M_PI, 0.5);
  EXPECT_NEAR(r.T_odom_base.z(), 0.0, 1e-3);
}

TEST(PlanarScan, ASweepOfAFewCellsIsTrackedNotDropped) {
  // In a corner, a metre from both walls: some 50 cells of 5 cm, which a 3D LiDAR's scan never is
  // (below its 100 the scan is not tracked; on a recording a Tiago turned 16 deg unmeasured there).
  std::vector<Vector3f> corner;
  for (double y = -0.5; y <= 1.0; y += 0.02) corner.emplace_back(1.0f, static_cast<float>(y), 0.f);
  for (double x = 0.0; x < 1.0; x += 0.02) corner.emplace_back(static_cast<float>(x), 1.0f, 0.f);
  const auto second_valid = [&](const LidarFrontendConfig& cfg) {
    LidarFrontend fe{cfg};
    LidarScan scan;
    scan.points = corner;
    SensorFrame f;
    f.lidar = &scan;
    scan.stamp = f.stamp = 1'000'000'000LL;
    fe.process(f);
    scan.stamp = f.stamp = 1'100'000'000LL;
    return fe.process(f).valid;
  };
  EXPECT_TRUE(second_valid(planar_config()));
  LidarFrontendConfig as_3d = planar_config();
  as_3d.min_points = 100;
  EXPECT_FALSE(second_valid(as_3d));
}

// ---------------- A planar scanner with a camera, the whole pipeline (ADR-0066, 0068, 0069)
// ----------------

namespace {

constexpr double kScannerHeight = 0.3, kCameraHeight = 1.0, kWallHeight = 2.0;

/// The colour of each wall and box face of `floor_plan()` (its segment index).
std::array<uint8_t, 3> wall_colour(size_t segment) {
  return {static_cast<uint8_t>(40 + 13 * segment), static_cast<uint8_t>(200 - 11 * segment),
          static_cast<uint8_t>(segment % 2 ? 230 : 20)};
}

/// What a camera 1 m up on a base at (x, y, heading), looking along the base's x, sees of the
/// plan's walls (2 m high): a 64 x 48 RGB-D frame, each wall in its colour, the floor and beyond
/// the walls' top invalid.
RgbdFrame camera_view(double x, double y, double heading, Timestamp stamp) {
  RgbdFrame f;
  f.stamp = stamp;
  f.K.width = 64;
  f.K.height = 48;
  f.K.fx = f.K.fy = 50;
  f.K.cx = 31.5;
  f.K.cy = 23.5;
  f.depth.width = f.rgb.width = 64;
  f.depth.height = f.rgb.height = 48;
  f.depth.meters.assign(64 * 48, 0.0f);
  f.rgb.data.assign(64 * 48 * 3, 0);
  const auto plan = floor_plan();
  const double c = std::cos(heading), s = std::sin(heading);
  for (int v = 0; v < 48; ++v)
    for (int u = 0; u < 64; ++u) {
      // Optical (x right, y down, z forward) -> base (x forward, y left, z up) -> plan.
      const double ox = (u - f.K.cx) / f.K.fx, oy = (v - f.K.cy) / f.K.fy;
      const Eigen::Vector2d d(c * 1.0 - s * (-ox), s * 1.0 + c * (-ox));  // per unit of z-depth
      const double dz = -oy;
      double best = 1e9;
      size_t hit = 0;
      for (size_t k = 0; k < plan.size(); ++k) {
        const Eigen::Vector2d e = plan[k].second - plan[k].first,
                              w = plan[k].first - Eigen::Vector2d(x, y);
        const double den = d.x() * e.y() - d.y() * e.x();
        if (std::abs(den) < 1e-12) continue;
        const double tt = (w.x() * e.y() - w.y() * e.x()) / den,
                     uu = (w.x() * d.y() - w.y() * d.x()) / den;
        if (tt > 0.05 && uu >= 0 && uu <= 1 && tt < best) {
          best = tt;
          hit = k;
        }
      }
      const double z = kCameraHeight + best * dz;
      if (best > 6.0 || z < 0.0 || z > kWallHeight) continue;
      const size_t i = static_cast<size_t>(v) * 64 + u;
      f.depth.meters[i] = static_cast<float>(best);
      const auto col = wall_colour(hit);
      std::copy(col.begin(), col.end(), f.rgb.data.begin() + static_cast<std::ptrdiff_t>(3 * i));
    }
  return f;
}

/// A run along x then turning, a sweep and an image every 100 ms; the camera's stamps 40 ms ahead
/// of the sweeps (they come first, as on the TIAGo), or with `lag_steps` > 0 that many sweeps
/// behind, each image arriving with the sweep it lags (a ZED's 130-150 ms of latency). Returns the
/// saved map.
/// The frame at `n` times its size in each direction (each pixel n x n times), the intrinsics to
/// match.
RgbdFrame upscaled(const RgbdFrame& f, int n) {
  if (n <= 1) return f;
  RgbdFrame o;
  o.stamp = f.stamp;
  o.K = f.K;
  o.K.width = o.rgb.width = o.depth.width = f.K.width * n;
  o.K.height = o.rgb.height = o.depth.height = f.K.height * n;
  o.K.fx = f.K.fx * n;
  o.K.fy = f.K.fy * n;
  o.K.cx = (f.K.cx + 0.5) * n - 0.5;
  o.K.cy = (f.K.cy + 0.5) * n - 0.5;
  o.rgb.data.resize(static_cast<size_t>(o.K.width) * o.K.height * 3);
  o.depth.meters.resize(static_cast<size_t>(o.K.width) * o.K.height);
  for (int v = 0; v < o.K.height; ++v)
    for (int u = 0; u < o.K.width; ++u) {
      const size_t i = static_cast<size_t>(v) * o.K.width + u,
                   j = static_cast<size_t>(v / n) * f.K.width + u / n;
      o.depth.meters[i] = f.depth.meters[j];
      for (int c = 0; c < 3; ++c) o.rgb.data[3 * i + c] = f.rgb.data[3 * j + c];
    }
  return o;
}

MapData planar_run(int views, double image_scale, PointCloud* live = nullptr, int lag_steps = 0,
                   int memory_mb = 1024, int upscale = 1) {
  Config cfg;
  cfg.robot.platform = Platform::Ground;
  cfg.sensors.lidar.enabled = true;
  cfg.sensors.lidar.type = LidarType::Planar;
  cfg.sensors.lidar.min_range = 0.1;
  cfg.sensors.lidar.max_range = 10.0;
  cfg.sensors.camera.enabled = true;
  cfg.fusion.odometry_from = OdometryFrom::Lidar;
  cfg.fusion.colorize_cloud = true;
  cfg.fusion.colorize_views = views;
  cfg.fusion.colorize_image_scale = image_scale;
  cfg.fusion.colorize_memory_mb = memory_mb;
  cfg.multifloor.mode = LevelMode::Planar;
  Extrinsics ext;
  ext.T_base_lidar = gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(0, 0, kScannerHeight));
  ext.T_base_camera =
      gtsam::Pose3(gtsam::Rot3((Eigen::Matrix3d() << 0, 0, 1, -1, 0, 0, 0, -1, 0).finished()),
                   gtsam::Point3(0, 0, kCameraHeight));
  SlamSystem slam(cfg, ext);
  double x = -1.5, y = 0.0, th = 0.0;
  std::deque<RgbdFrame> late;
  for (int k = 0; k <= 50; ++k) {
    if (k > 0) {
      if (k <= 25) {
        x += 0.05;
      } else {
        th += 0.06;
        x += 0.04 * std::cos(th);
        y += 0.04 * std::sin(th);
      }
    }
    const Timestamp t = 1'000'000'000LL + k * 100'000'000LL;
    if (lag_steps == 0) {
      slam.add_rgbd(upscaled(camera_view(x, y, th, t + 40'000'000LL), upscale));
    } else {
      late.push_back(upscaled(camera_view(x, y, th, t), upscale));
      if (late.size() > static_cast<size_t>(lag_steps)) {
        slam.add_rgbd(late.front());
        late.pop_front();
      }
    }
    LidarScan scan;
    scan.points = sweep(x, y, th);
    scan.stamp = t;
    slam.add_lidar(scan);
  }
  if (live) *live = slam.floor_cloud_colored(0, 0.05);
  return slam.finalize("");
}

double coloured_share(const std::map<KeyframeId, PointCloud>& clouds) {
  size_t n = 0, c = 0;
  for (const auto& [id, pc] : clouds) {
    n += pc.points.size();
    for (const auto& k : pc.colors) c += !(k[0] == 128 && k[1] == 128 && k[2] == 128);
  }
  return n ? static_cast<double>(c) / n : 0.0;
}

/// The floor cloud of a planar run is 3D, in the walls' colours, each wall where the plan has it.
void expect_walls_in_place(const FloorData& f) {
  ASSERT_TRUE(f.metadata.depth_origin && f.metadata.cloud_origin);
  EXPECT_NEAR(f.metadata.depth_origin->z(), kCameraHeight, 1e-9);
  EXPECT_NEAR(f.metadata.cloud_origin->z(), kScannerHeight, 1e-9);
  // The floor cloud is 3D (the walls up to 2 m, where the scan sees one line at 0.3 m) and in the
  // walls' colours.
  ASSERT_TRUE(f.floor_cloud.has_value());
  const PointCloud& fc = *f.floor_cloud;
  ASSERT_EQ(fc.colors.size(), fc.points.size());
  size_t high = 0, right_wall = 0, right_wall_ok = 0;
  for (size_t i = 0; i < fc.points.size(); ++i) {
    const Eigen::Vector3f& p = fc.points[i];
    high += p.z() > 1.2f;
    // The wall x = 4 of the plan (segment 1) is at x = 5.5 in the floor frame, which starts at the
    // first keyframe.
    if (std::abs(p.x() - 5.5f) < 0.05f && p.z() > 0.5f && p.z() < 1.5f && std::abs(p.y()) < 2.5f) {
      ++right_wall;
      right_wall_ok += fc.colors[i] == wall_colour(1);
    }
  }
  EXPECT_GT(high, 100u);
  ASSERT_GT(right_wall, 20u);
  EXPECT_GT(static_cast<double>(right_wall_ok) / right_wall, 0.9);
}

}  // namespace

TEST(PlanarScanWithCamera, TheMapIsTheCamerasDepthInColourPlacedByTheScan) {
  PointCloud live;
  const MapData m = planar_run(8, 1.0, &live);
  ASSERT_EQ(m.floors.size(), 1u);
  const FloorData& f = m.floors[0];
  ASSERT_GT(f.keyframes.size(), 5u);
  // Every keyframe has its depth cloud (an image 40 ms from each sweep), in its base frame and
  // coloured.
  EXPECT_EQ(f.depth_clouds.size(), f.keyframes.size());
  EXPECT_EQ(f.visual.size(), f.keyframes.size());
  expect_walls_in_place(f);
  // The live view's cloud: the same, coloured.
  ASSERT_FALSE(live.points.empty());
  EXPECT_EQ(live.colors.size(), live.points.size());
}

TEST(PlanarScanWithCamera, ACameraFarBehindTheScanGivesEachKeyframeAnImagePlacedByTheMotion) {
  // The images 200 ms older than the sweeps, arriving with them: until ADR-0081 a keyframe took an
  // image only within 60 ms (150 ms for the depth), and with a ZED none had any. Each keyframe
  // after the first has the image nearest to it, the camera where it was 200 ms before (10 cm
  // behind on the straight: unplaced, the right wall would be 10 cm off).
  const MapData m = planar_run(8, 1.0, nullptr, 2);
  ASSERT_EQ(m.floors.size(), 1u);
  const FloorData& f = m.floors[0];
  ASSERT_GT(f.keyframes.size(), 5u);
  EXPECT_GE(f.depth_clouds.size() + 1, f.keyframes.size());
  EXPECT_GE(f.visual.size() + 1, f.keyframes.size());
  expect_walls_in_place(f);
}

TEST(PlanarScanWithCamera, TheImagesAroundColourWhatAKeyframesOwnImageMissed) {
  // The scan sees 190 deg, the camera 65: the scan's points behind and beside the camera are grey
  // with its own image alone, and the images of the keyframes around colour part of them (also from
  // images kept at half size).
  const double own = coloured_share(planar_run(0, 1.0).floors[0].clouds);
  const double around = coloured_share(planar_run(8, 1.0).floors[0].clouds);
  const double half = coloured_share(planar_run(8, 0.5).floors[0].clouds);
  EXPECT_GT(own, 0.05);
  EXPECT_GT(around, own + 0.05);
  EXPECT_GT(half, own + 0.05);
}

// ---------------- The robot's own odometry as the LiDAR's prior (ADR-0071) ----------------

namespace {

/// Feeds `scenes` (each seen from the base pose given with it, the sensor at the base) to a
/// frontend, with the wheel odometry `odom` at each scan when given; returns the last result.
FrontendResult run_scans(const std::vector<std::pair<std::vector<Vector3f>, gtsam::Pose3>>& scenes,
                         const std::vector<std::optional<gtsam::Pose3>>& odom,
                         LidarFrontendConfig cfg = {}) {
  LidarFrontend fe{cfg};
  LidarScan scan;
  SensorFrame f;
  f.lidar = &scan;
  FrontendResult r;
  for (size_t i = 0; i < scenes.size(); ++i) {
    const auto& [world, T_base] = scenes[i];
    scan.points = transform_points(world, T_base.inverse().matrix());
    scan.stamp = f.stamp = 1'000'000'000LL + static_cast<Timestamp>(i) * 100'000'000LL;
    OdomMeasurement o;
    if (odom[i]) {
      o = {f.stamp, *odom[i]};
      f.odom = &o;
    } else {
      f.odom = nullptr;
    }
    r = fe.process(f);
  }
  return r;
}

gtsam::Pose3 yaw_deg(double deg) {
  return gtsam::Pose3(gtsam::Rot3::Yaw(deg * M_PI / 180), Vector3d::Zero());
}

}  // namespace

// The start of a fast turn in place (the Summit XL's 1 rad/s spins): the constant-velocity model
// predicts no turn, and the registration of a room turned by 100 deg falls in the wrong minimum.
// The wheels predict it.
TEST(LidarFrontend, TheWheelsPredictATurnTheConstantVelocityModelMisses) {
  const auto w = room();
  const std::vector<std::pair<std::vector<Vector3f>, gtsam::Pose3>> scenes = {
      {w, gtsam::Pose3()}, {w, gtsam::Pose3()}, {w, yaw_deg(100)}};
  const double without =
      run_scans(scenes, {std::nullopt, std::nullopt, std::nullopt}).T_odom_base.rotation().yaw();
  const FrontendResult with = run_scans(scenes, {gtsam::Pose3(), gtsam::Pose3(), yaw_deg(95)});
  ASSERT_TRUE(with.valid);
  EXPECT_EQ(with.quality.state, TrackingState::Good);
  EXPECT_NEAR(with.T_odom_base.rotation().yaw() * 180 / M_PI, 100.0, 1.0)
      << "the wheels predict, the registration measures (they read 95)";
  EXPECT_GT(std::abs(without * 180 / M_PI - 100.0), 20.0) << "the case needs the prior";
}

namespace {

/// The yaw (deg) the frontend gives the last of scans of the room taken at `t_s` (s) by a sensor
/// turning in place at `rate` deg/s.
double yaw_after_turning_scans(const std::vector<double>& t_s, double rate) {
  LidarFrontend fe{LidarFrontendConfig()};
  const auto w = room();
  LidarScan scan;
  SensorFrame f;
  f.lidar = &scan;
  FrontendResult r;
  for (size_t i = 0; i < t_s.size(); ++i) {
    scan.points = transform_points(w, yaw_deg(rate * t_s[i]).inverse().matrix());
    scan.stamp = f.stamp = 1'000'000'000LL + static_cast<Timestamp>(t_s[i] * 1e9);
    r = fe.process(f);
    EXPECT_TRUE(r.valid) << i;
  }
  return r.T_odom_base.rotation().yaw() * 180 / M_PI;
}

}  // namespace

// ADR-0182: a turn at 60 deg/s, scanned at 10 Hz, then 0.8 s of scans lost (a merge of two
// LiDARs dropped that much, a tenth of the time): the constant velocity is a delta per second, and
// predicts the 48 deg turned in the gap, not the 6 of one scan (the registration then fell in a
// wrong minimum, 80 deg off over three turns).
TEST(LidarFrontend, AfterScansLostInATurnTheConstantVelocityPredictsTheWholeGap) {
  const double yaw = yaw_after_turning_scans({0.0, 0.1, 0.2, 0.3, 0.4, 0.5, 1.3}, 60.0);
  EXPECT_NEAR(yaw, 78.0, 1.0);
}

// A scan the registration cannot place (too few points: the scanner facing a wall a hand away, or
// the inside of a closed cabin) is carried by the wheels instead of reaching the pipeline as a
// tracking loss, which opened a new session.
TEST(LidarFrontend, TheWheelsCarryAScanTheRegistrationCannotPlace) {
  const auto w = room();
  const std::vector<Vector3f> few(w.begin(), w.begin() + 20);
  const std::vector<std::pair<std::vector<Vector3f>, gtsam::Pose3>> scenes = {
      {w, gtsam::Pose3()}, {w, gtsam::Pose3()}, {few, gtsam::Pose3()}};
  const gtsam::Pose3 moved(gtsam::Rot3(), Vector3d(0.3, 0, 0));
  EXPECT_FALSE(run_scans(scenes, {std::nullopt, std::nullopt, std::nullopt}).valid);
  const FrontendResult r = run_scans(scenes, {gtsam::Pose3(), gtsam::Pose3(), moved});
  ASSERT_TRUE(r.valid);
  EXPECT_EQ(r.quality.state, TrackingState::Degraded);
  EXPECT_NEAR(r.T_odom_base.translation().x(), 0.3, 0.01);
  // Before any local map (a restart in a cabin): the wheels carry it too, and the first scan with
  // enough points starts the map where they are.
  const gtsam::Pose3 further(gtsam::Rot3(), Vector3d(0.5, 0, 0));
  const std::vector<std::pair<std::vector<Vector3f>, gtsam::Pose3>> blind_start = {
      {few, gtsam::Pose3()}, {few, gtsam::Pose3()}, {w, further}, {w, further}};
  const FrontendResult b = run_scans(blind_start, {gtsam::Pose3(), moved, further, further});
  ASSERT_TRUE(b.valid);
  EXPECT_NEAR(b.T_odom_base.translation().x(), 0.5, 0.01);
}

// The scene stops matching the local map (out of a cabin onto a landing, doors opening): the
// wheels carry the scan and the local map starts again from it, so that the next scan of the new
// scene is registered (Good) where the wheels put the first.
TEST(LidarFrontend, AfterALossTheWheelsCarryTheMapStartsAgainFromTheScan) {
  const auto a = room();
  const auto b = asymmetric_scene(2);
  const gtsam::Pose3 p(gtsam::Rot3(), Vector3d(0.2, 0, 0));
  const std::vector<std::pair<std::vector<Vector3f>, gtsam::Pose3>> scenes = {
      {a, gtsam::Pose3()}, {a, gtsam::Pose3()}, {b, p}, {b, p}};
  const FrontendResult r = run_scans(scenes, {gtsam::Pose3(), gtsam::Pose3(), p, p});
  ASSERT_TRUE(r.valid);
  EXPECT_EQ(r.quality.state, TrackingState::Good);
  EXPECT_NEAR(r.T_odom_base.translation().x(), 0.2, 0.02);
}

// The wheels veto a degraded registration that disagrees with them (a corridor: the registration
// is weak along it), not a good one: wheels slip, a well-constrained scan does not.
TEST(LidarFrontend, TheWheelsVetoADegradedRegistrationNotAGoodOne) {
  const gtsam::Pose3 aside(gtsam::Rot3(), Vector3d(0, 0.6, 0));  // the wheels: 0.6 m across
  const auto corridor =
      sample_room({-20, -1, -1.2}, {20, 1, 1.3}, 60, 7, {{{1.0, 0.6, -1.2}, {1.3, 1.0, -0.9}}});
  const std::vector<std::pair<std::vector<Vector3f>, gtsam::Pose3>> in_corridor = {
      {corridor, gtsam::Pose3()}, {corridor, gtsam::Pose3()}, {corridor, gtsam::Pose3()}};
  const FrontendResult c = run_scans(in_corridor, {gtsam::Pose3(), gtsam::Pose3(), aside});
  ASSERT_TRUE(c.valid);
  EXPECT_NEAR(c.T_odom_base.translation().y(), 0.6, 1e-3) << "degraded: the wheels carry it";
  const auto w = room();
  const std::vector<std::pair<std::vector<Vector3f>, gtsam::Pose3>> in_room = {
      {w, gtsam::Pose3()}, {w, gtsam::Pose3()}, {w, gtsam::Pose3()}};
  const FrontendResult g = run_scans(in_room, {gtsam::Pose3(), gtsam::Pose3(), aside});
  ASSERT_TRUE(g.valid);
  EXPECT_EQ(g.quality.state, TrackingState::Good);
  EXPECT_NEAR(g.T_odom_base.translation().y(), 0.0, 0.02) << "good: the LiDAR's";
}

namespace {

/// Where the frontend puts a robot after `n` scans of `world(i)` seen from `pose(i)`, with wheels
/// that never move and a gyroscope that sees the turns.
gtsam::Pose3 with_still_wheels(int n, const std::function<std::vector<Vector3f>(int)>& world,
                               const std::function<gtsam::Pose3(int)>& pose) {
  LidarFrontendConfig cfg;
  cfg.ground_contact = true;
  LidarFrontend fe{cfg};
  LidarScan scan;
  SensorFrame f;
  f.lidar = &scan;
  FrontendResult r;
  for (int i = 0; i < n; ++i) {
    scan.points = transform_points(world(i), pose(i).inverse().matrix());
    scan.stamp = f.stamp = 1'000'000'000LL + static_cast<Timestamp>(i) * 100'000'000LL;
    const OdomMeasurement o{f.stamp, gtsam::Pose3()};
    f.odom = &o;
    if (i > 0) f.gyro_delta = pose(i - 1).rotation().between(pose(i).rotation());
    r = fe.process(f);
    EXPECT_TRUE(r.valid) << i;
  }
  return r.T_odom_base;
}

}  // namespace

namespace {

/// How far up the frontend puts a robot that goes 0.3 m/s up and as much forward by the scans for
/// 3 s, its nose up by `tilt_deg`, when its own odometry has it climb at `odom_rate` (m/s).
double climbed_by_scans_of_a_climb(double tilt_deg, double odom_rate) {
  const gtsam::Rot3 nose_up = gtsam::Rot3::Pitch(-tilt_deg * M_PI / 180.0);
  LidarFrontend fe{LidarFrontendConfig{}};
  fe.reset(gtsam::Pose3(nose_up, Vector3d(0, 0, 1.0)));
  LidarScan scan;
  SensorFrame f;
  f.lidar = &scan;
  FrontendResult r;
  for (int i = 0; i <= 30; ++i) {
    const double t = 0.1 * i;
    const gtsam::Pose3 seen_from(nose_up, Vector3d(0.3 * t, 0, 1.0 + 0.3 * t));
    scan.points = transform_points(room(), seen_from.inverse().matrix());
    scan.stamp = f.stamp = 1'000'000'000LL + static_cast<Timestamp>(i) * 100'000'000LL;
    const OdomMeasurement o{f.stamp, gtsam::Pose3(nose_up, Vector3d(0.3 * t, 0, odom_rate * t))};
    f.odom = &o;
    r = fe.process(f);
    EXPECT_TRUE(r.valid) << i;
  }
  return r.T_odom_base.z() - 1.0;
}

}  // namespace

// On stairs the height is the odometry's of a robot with legs, which measures every step: the
// scans of an ANYmal measured up to a quarter of a flight short (ADR-0265). Here the scans climb
// 0.9 m and the legs 1.2, all but the first half second of them on the odometry's height.
TEST(LidarFrontend, OnStairsALeggedRobotsOwnOdometryMeasuresTheClimb) {
  EXPECT_NEAR(climbed_by_scans_of_a_climb(20, 0.4), 1.2, 0.08);
}

// Level, or with wheels whose odometry is in the plane, the height is the scans'.
TEST(LidarFrontend, OffStairsTheClimbIsTheScans) {
  EXPECT_NEAR(climbed_by_scans_of_a_climb(0, 0.4), 0.9, 0.05);
  EXPECT_NEAR(climbed_by_scans_of_a_climb(20, 0.0), 0.9, 0.05);
}

// ADR-0206: wheels stuck at a reading while the robot drives, or is turned, do not hold it where
// they say: the scans see it move, and the pose is theirs.
TEST(LidarFrontend, WheelsStuckDoNotHoldARobotThatMoves) {
  const auto w = room();
  const auto still_world = [&](int) { return w; };
  const auto drives = [](int i) {
    return gtsam::Pose3(gtsam::Rot3(), Vector3d(0.03 * std::max(0, i - 10), 0, 0));
  };
  EXPECT_NEAR(with_still_wheels(50, still_world, drives).x(), drives(49).x(), 0.1);
  const auto turns = [](int i) { return yaw_deg(2.0 * std::max(0, i - 10)); };
  EXPECT_NEAR(with_still_wheels(30, still_world, turns).rotation().yaw() * 180 / M_PI, 38.0, 1.0);
}

// ---------------- LiDAR loop acceptance (ADR-0057) ----------------

TEST(LidarLoop, AcceptanceNeedsFitnessGeometryAndAResidualWithinItsBound) {
  SystemTuning t;  // fitness 0.55, residual 0.12 m, or 4 x the scan's own reference residual
  TrackingQuality good;
  good.fitness = 0.8;
  int asked = 0;
  const auto ref = [&](std::optional<double> r) {
    return [&asked, r]() -> std::optional<double> {
      ++asked;
      return r;
    };
  };
  EXPECT_TRUE(lidar_loop_accepted(good, 0.05, t, ref(std::nullopt)));
  EXPECT_EQ(asked, 0);  // within the fixed bound: no reference registration
  TrackingQuality thin = good;
  thin.fitness = 0.5;
  EXPECT_FALSE(lidar_loop_accepted(thin, 0.05, t, ref(0.1)));
  TrackingQuality degraded = good;
  degraded.state = TrackingState::Degraded;  // a corridor slides along itself
  EXPECT_FALSE(lidar_loop_accepted(degraded, 0.05, t, ref(0.1)));
  // Above the fixed bound: the scan's own residual decides; without one, rejected.
  EXPECT_FALSE(lidar_loop_accepted(good, 0.2, t, ref(std::nullopt)));
  EXPECT_TRUE(lidar_loop_accepted(good, 0.2, t, ref(0.06)));   // 0.2 <= 4 x 0.06
  EXPECT_FALSE(lidar_loop_accepted(good, 0.3, t, ref(0.06)));  // 0.3 > 0.24
  EXPECT_FALSE(lidar_loop_accepted(good, 0.2, t, ref(0.02)));  // 4 x ref below the fixed bound
  EXPECT_FALSE(lidar_loop_accepted(good, 0.2, t, {}));
}

// The registrations a loop candidate leads to: the same room seen again is accepted; a different
// place, or a corridor (it fits slid along itself), is not.
TEST(LidarLoop, ARevisitIsAcceptedADifferentPlaceOrACorridorIsNot) {
  LidarFrontendConfig cfg;
  cfg.scan_voxel = 0.15;
  cfg.max_correspondence = 1.0;
  const SystemTuning t;
  const auto none = [] { return std::optional<double>(); };
  const auto again = sample_room({-4, -3, 0}, {4, 3, 3}, 60, 5,
                                 {{{1, 0.5, 0}, {2, 1.5, 1.2}},
                                  {{-3, -2, 0}, {-2.2, -1.2, 2.0}},
                                  {{-1, 1.8, 0}, {0.2, 2.6, 0.7}}});
  const gtsam::Pose3 moved(gtsam::Rot3::Yaw(0.2), Vector3d(0.4, -0.3, 0));
  const auto revisit = LidarFrontend::register_clouds(
      room(), transform_points(again, moved.inverse().matrix()), gtsam::Pose3(), cfg);
  EXPECT_TRUE(lidar_loop_accepted(revisit.quality, revisit.mean_error, t, none));
  // Another room of the same size with its furniture elsewhere.
  const auto other = sample_room({-4, -3, 0}, {4, 3, 3}, 60, 6,
                                 {{{-2, 0.5, 0}, {-0.5, 2.5, 1.5}},
                                  {{2, -2.5, 0}, {3.5, -0.5, 2.2}},
                                  {{0.5, 1.0, 0}, {1.5, 2.8, 0.9}}});
  const auto different = LidarFrontend::register_clouds(room(), other, gtsam::Pose3(), cfg);
  EXPECT_FALSE(lidar_loop_accepted(different.quality, different.mean_error, t, none))
      << "fitness " << different.quality.fitness << " residual " << different.mean_error;
  const auto corridor = sample_room({-20, -1, 0}, {20, 1, 2.5}, 60, 3);
  const auto slid = transform_points(sample_room({-20, -1, 0}, {20, 1, 2.5}, 60, 4),
                                     gtsam::Pose3(gtsam::Rot3(), Vector3d(-3, 0, 0)).matrix());
  const auto along = LidarFrontend::register_clouds(corridor, slid, gtsam::Pose3(), cfg);
  EXPECT_FALSE(lidar_loop_accepted(along.quality, along.mean_error, t, none));
}

// ---------------- deskew ----------------

namespace {

/// Error (m) of the pose the frontend gives the last of `n` sweeps of a room, taken by a spinning
/// LiDAR moving at 2 m/s and turning at 0.6 rad/s: each point is measured when the beam passes its
/// azimuth during the 0.1 s sweep, the wheels' odometry reports the pose at each sweep's start. The
/// first sweep is one instant (nothing to deskew it with yet).
double error_after_moving_sweeps(bool deskew, int n = 8) {
  LidarFrontendConfig cfg;
  cfg.deskew = deskew;
  LidarFrontend fe{cfg};
  const auto world = room();
  gtsam::Vector6 xi;
  xi << 0, 0, 0.6, 2.0, 0, 0;  // body twist: rotation, then translation (rad/s, m/s)
  const auto pose_at = [&](double t) { return gtsam::Pose3::Expmap(xi * t); };
  constexpr double kSweep = 0.1;
  FrontendResult r;
  double t0 = 0;
  for (int k = 0; k < n; ++k) {
    t0 = k * kSweep;
    LidarScan scan;
    SensorFrame f;
    f.lidar = &scan;
    scan.stamp = f.stamp = 1'000'000'000LL + static_cast<Timestamp>(k) * 100'000'000LL;
    for (const auto& pw : world) {
      const Vector3d w = pw.cast<double>();
      const Vector3d at_start = pose_at(t0).transformTo(w);
      const double tau =
          k == 0 ? 0.0 : (std::atan2(at_start.y(), at_start.x()) + M_PI) / (2 * M_PI) * kSweep;
      scan.points.push_back(pose_at(t0 + tau).transformTo(w).cast<float>());
      if (k > 0) scan.time_offsets_s.push_back(static_cast<float>(tau));
    }
    const OdomMeasurement o{f.stamp, pose_at(t0)};
    f.odom = &o;
    r = fe.process(f);
    EXPECT_TRUE(r.valid) << k;
  }
  return (r.T_odom_base.translation() - pose_at(t0).translation()).norm();
}

}  // namespace

TEST(LidarFrontend, ASweepTakenInMotionIsDeskewedToItsStart) {
  const double on = error_after_moving_sweeps(true);
  const double off = error_after_moving_sweeps(false);
  EXPECT_LT(on, 0.01);
  EXPECT_GT(off, 5 * on);
  std::cout << "deskew on " << on << " m, off " << off << " m\n";
}

namespace {

/// A stairwell shaft 12 m tall: with `ends`, its floor and ceiling in view; else its walls and a
/// box on one of them, the vertical held by the box's top alone.
std::vector<Vector3f> shaft(bool ends) {
  auto pts =
      sample_room({-1.5, -1.2, -6}, {1.5, 1.2, 6}, 60, 11, {{{0.5, -1.0, 0.6}, {1.5, 1.0, 0.9}}});
  if (!ends)
    pts.erase(std::remove_if(pts.begin(), pts.end(),
                             [](const Vector3f& p) { return std::abs(p.z()) > 5.9F; }),
              pts.end());
  return pts;
}

/// The height the frontend gives a sensor going up the shaft at 0.5 m/s, 0.05 m a scan: ten scans
/// with the ledges in view, then five with the walls and the small box alone, which the scans show
/// where they were at the tenth (a registration weak along the vertical stopped there).
/// `vertical_accel`: the IMU's (0: the climb goes on), or none.
double height_after_a_weak_stretch(std::optional<double> vertical_accel, TrackingState* state,
                                   double carry_s = 3.0) {
  LidarFrontendConfig cfg;
  cfg.vertical_facing = 100;  // the shaft's ends: 140 points face the vertical, its box 20
  cfg.imu_vertical_carry_s = carry_s;
  LidarFrontend fe{cfg};
  LidarScan scan;
  SensorFrame f;
  f.lidar = &scan;
  f.vertical_accel = vertical_accel;
  const auto good = shaft(true), weak = shaft(false);
  FrontendResult r;
  for (int i = 0; i < 15; ++i) {
    const double z = 0.05 * std::min(i, 9);
    scan.points = transform_points(i < 10 ? good : weak,
                                   gtsam::Pose3(gtsam::Rot3(), Vector3d(0, 0, -z)).matrix());
    scan.stamp = f.stamp = 1'000'000'000LL + i * 100'000'000LL;
    r = fe.process(f);
    EXPECT_TRUE(r.valid);
  }
  *state = r.quality.state;
  return r.T_odom_base.z();
}

}  // namespace

// ORQ-02 (ADR-0132): on a stair landing the registration, weak along the vertical, slid 1 m in 20
// scans, each step within ADR-0061's bound. With the IMU's vertical acceleration, a scan that does
// not observe the vertical takes the height of the scans that did, carried by the accelerometer.
TEST(LidarFrontend, AWeakVerticalTakesItsHeightFromTheImu) {
  TrackingState state;
  const double free = height_after_a_weak_stretch(std::nullopt, &state);
  ASSERT_EQ(state, TrackingState::Degraded);
  ASSERT_NEAR(free, 0.45, 0.05);  // without the IMU the registration's stop stands (0.42)
  const double held = height_after_a_weak_stretch(0.0, &state);
  EXPECT_NEAR(held, 0.70, 0.03);  // the IMU says the climb went on
}

// Past `imu_vertical_carry_s` after the last scan that observed the vertical, the height is the
// registration's again: an accelerometer offset grows quadratically with time.
TEST(LidarFrontend, PastTheCarryTheHeightIsTheRegistrationsAgain) {
  TrackingState state;
  const double free = height_after_a_weak_stretch(std::nullopt, &state);
  const double back = height_after_a_weak_stretch(0.0, &state, 0.25);
  EXPECT_NEAR(back, free, 0.05);
}

// In an elevator cabin the scan barely observes the vertical and the IMU feels the ride: the
// registration's height drifted 0.1 to 0.3 m over a ride, and the next floor was placed that much
// off. The cabin moves with the base: its height is held (ADR-0132), its horizontal motion is the
// registration's.
TEST(LidarFrontend, InACabinThatDoesNotObserveTheVerticalTheHeightIsHeld) {
  // Its floor and ceiling within the minimum range: the walls, a handrail and a light's top.
  std::vector<Vector3f> walls =
      sample_room({-0.8, -0.7, -1.2}, {0.8, 0.7, 1.2}, 400, 3,
                  {{{0.7, -0.5, -0.3}, {0.8, 0.5, -0.25}}, {{-0.5, -0.4, 0.9}, {0.5, 0.4, 1.0}}});
  walls.erase(std::remove_if(walls.begin(), walls.end(),
                             [](const Vector3f& p) { return std::abs(p.z()) > 1.15f; }),
              walls.end());
  const gtsam::Pose3 moved(gtsam::Rot3(), gtsam::Point3(0.1, 0.0, 0.1));
  const auto after = [&](bool hold) {
    LidarFrontendConfig c;
    c.scan_voxel = 0.2;       // a cabin's walls alone
    c.min_facing_points = 5;  // the light holds the vertical, registered
    c.confined_holds_height = hold;
    LidarFrontend fe{c};
    LidarScan scan;
    SensorFrame f;
    f.lidar = &scan;
    scan.points = walls;
    scan.stamp = f.stamp = 1'000'000'000LL;
    EXPECT_TRUE(fe.process(f).valid);
    scan.points = transform_points(walls, moved.inverse().matrix());
    scan.stamp = f.stamp = 1'100'000'000LL;
    f.gyro_delta = gtsam::Rot3();  // in a cabin the rotation is the gyroscope's
    const FrontendResult r = fe.process(f);
    EXPECT_TRUE(r.valid);
    EXPECT_TRUE(r.confined);
    return r.T_odom_base;
  };
  const gtsam::Pose3 free = after(false);
  ASSERT_NEAR(free.z(), 0.1, 0.03);  // without the hold the registration's rise stands
  const gtsam::Pose3 held = after(true);
  EXPECT_NEAR(held.z(), 0.0, 1e-6);
  EXPECT_NEAR(held.x(), free.x(), 1e-6);
  EXPECT_NEAR(held.y(), free.y(), 1e-6);
}

namespace {

/// The base pose the frontend gives to a second scan of `scene`, the first taken from `first` and
/// the second from `second` (world poses of the sensor = base), with `ground_contact` on or off.
gtsam::Pose3 second_pose(const std::vector<Vector3f>& scene, const gtsam::Pose3& first,
                         const gtsam::Pose3& second, bool ground_contact) {
  LidarFrontendConfig c;
  c.ground_contact = ground_contact;
  c.min_facing_points = 5;  // the shaft's box: its top alone holds the vertical, registered
  LidarFrontend fe{c};
  fe.reset(first);
  LidarScan scan;
  SensorFrame f;
  f.lidar = &scan;
  scan.points = transform_points(scene, first.inverse().matrix());
  scan.stamp = f.stamp = 1'000'000'000LL;
  EXPECT_TRUE(fe.process(f).valid);
  scan.points = transform_points(scene, second.inverse().matrix());
  scan.stamp = f.stamp = 1'100'000'000LL;
  const FrontendResult r = fe.process(f);
  EXPECT_TRUE(r.valid);
  return r.T_odom_base;
}

}  // namespace

// A ground robot's wheels do not move its base along the base's own z axis (ORQ-02, ADR-0131): in
// an elevator cabin, with the vertical barely observed, a registration called Good put a standing
// Summit 0.48 m and then 0.60 m higher in one scan each. Here the scans of a shaft, its floor out
// of view, say the sensor rose 0.2 m.
TEST(LidarFrontend, AGroundRobotsBaseDoesNotRiseAlongItsOwnAxis) {
  const gtsam::Pose3 risen(gtsam::Rot3(), gtsam::Point3(0.1, 0.0, 0.2));
  const gtsam::Pose3 free = second_pose(shaft(false), gtsam::Pose3(), risen, false);
  ASSERT_NEAR(free.z(), 0.2, 0.05);  // without the rule the registration's rise stands
  const gtsam::Pose3 held = second_pose(shaft(false), gtsam::Pose3(), risen, true);
  EXPECT_NEAR(held.z(), 0.0, 1e-3);
  EXPECT_NEAR(held.x(), free.x(), 1e-3);
  EXPECT_NEAR(held.y(), free.y(), 1e-3);
}

// On a ramp the base is tilted and its height follows its forward motion: 0.3 m up a 5 deg slope
// rises 0.026 m, with the rule as without it.
TEST(LidarFrontend, AGroundRobotOnARampClimbsWithItsForwardMotion) {
  const gtsam::Rot3 up_slope = gtsam::Rot3::Pitch(-5.0 * M_PI / 180.0);  // nose up
  const gtsam::Pose3 first(up_slope, gtsam::Point3(0.0, 0.0, 0.5));
  const gtsam::Pose3 second = first * gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(0.3, 0.0, 0.0));
  const gtsam::Pose3 held = second_pose(shaft(false), first, second, true);
  EXPECT_NEAR(held.z() - first.z(), 0.3 * std::sin(5.0 * M_PI / 180.0), 0.005);
  EXPECT_NEAR(held.translation().x() - first.x(), 0.3 * std::cos(5.0 * M_PI / 180.0), 0.01);
}

// With its floor in view the registration's height stands: it is what corrects the height a tilt
// a degree off adds as the robot drives (in a recorded run, 1.7 m in 43 s with the rule on every
// scan, and a level that was not there).
TEST(LidarFrontend, AGroundRobotSeeingItsFloorKeepsTheRegistrationsHeight) {
  const gtsam::Pose3 risen(gtsam::Rot3(), gtsam::Point3(0.1, 0.0, 0.05));
  const gtsam::Pose3 held = second_pose(room(), gtsam::Pose3(), risen, true);
  EXPECT_NEAR(held.z(), 0.05, 0.01);
}

TEST(PlanarScanWithCamera, TheImagesKeptForColouringStayWithinTheirMemory) {
  // 640x480 images, 2.2 MB each: within 1024 MB all are kept and colour as at 64x48; within 1 MB
  // none is (each alone is over it), and the map has its own images' colours only (ADR-0134).
  // Before, the budget did not exist and every image was kept.
  const double own = coloured_share(planar_run(0, 1.0, nullptr, 0, 1024, 10).floors[0].clouds);
  const double kept = coloured_share(planar_run(8, 1.0, nullptr, 0, 1024, 10).floors[0].clouds);
  const double none = coloured_share(planar_run(8, 1.0, nullptr, 0, 1, 10).floors[0].clouds);
  EXPECT_GT(kept, own + 0.05);
  EXPECT_DOUBLE_EQ(none, own);
}
