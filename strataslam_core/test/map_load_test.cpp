// ARQ-04, ADR-0146: a saved map loaded into the pipeline, for a run that continues it. The parts:
// the floor manager's levels, a floor graph and the backend from saved keyframes and edges, and
// what SlamSystem::load_map refuses. A run continuing a map end to end is a scenario test
// (strataslam_sim: Scenario.ASavedMapIsContinuedByALaterRun).
#include <gtest/gtest.h>

#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "ray_world.hpp"
#include "strataslam/backend/backend.hpp"
#include "strataslam/config/config_loader.hpp"
#include "strataslam/floors/floor_manager.hpp"
#include "strataslam/pipeline/slam_system.hpp"

using namespace strataslam;

namespace {

FloorSample sample(Timestamp t, double z) {
  FloorSample s;
  s.stamp = t;
  s.tracking_ok = true;
  s.position = Eigen::Vector3d(0, 0, z);
  return s;
}

/// Keyframes 0..n-1 one metre apart along x, 1 s apart, of session 0 on `floor`.
std::vector<KeyframeInput> line(FloorId floor, int n, const gtsam::Pose3& T_odom_floor) {
  std::vector<KeyframeInput> kfs;
  for (int i = 0; i < n; ++i) {
    KeyframeInput k;
    k.id = static_cast<KeyframeId>(i);
    k.stamp = 1'000'000'000LL * (i + 1);
    k.floor = floor;
    k.T_odom_base = T_odom_floor * gtsam::Pose3(gtsam::Rot3::Yaw(0.1 * i), gtsam::Point3(i, 0, 0));
    // push_back, not an initializer list: GCC 15 takes its Eigen copy for maybe-uninitialized.
    k.cloud.push_back(Eigen::Vector3f(1, 0, 0));
    kfs.push_back(k);
  }
  return kfs;
}

EdgeRecord odometry_edge(KeyframeId a, KeyframeId b, const gtsam::Pose3& m) {
  EdgeRecord e;
  e.type = "odometry";
  e.from = a;
  e.to = b;
  const Eigen::Quaterniond q(m.rotation().matrix());
  e.measurement = {m.x(), m.y(), m.z(), q.x(), q.y(), q.z(), q.w()};
  e.info_dim = 6;
  for (int i = 0; i < 6; ++i)
    for (int j = i; j < 6; ++j) e.information.push_back(i == j ? 100.0 : 0.0);
  return e;
}

Config lidar_config() {
  Config cfg;
  cfg.sensors.lidar.enabled = true;
  cfg.fusion.odometry_from = OdometryFrom::Lidar;
  return cfg;
}

/// A saved map of `floors` floors 3 m apart, two keyframes each, as build_map writes one.
MapData saved_map(int floors) {
  MapData m;
  KeyframeId id = 0;
  for (int f = 0; f < floors; ++f) {
    FloorData fd;
    fd.metadata.id = f;
    fd.metadata.altitude_m = 3.0 * f;
    fd.metadata.placement = Eigen::Vector4d(0, 0, 0, 3.0 * f);
    fd.metadata.sensors = {"lidar"};
    for (int i = 0; i < 2; ++i, ++id) {
      KeyframeRecord k;
      k.id = id;
      k.stamp_ns = 1'000'000'000LL * (id + 1);
      k.session = 0;
      k.t = Eigen::Vector3d(i, 0, 0);
      fd.keyframes.push_back(k);
      PointCloud c;
      c.points.push_back(Eigen::Vector3f(2, 0, 1));
      c.points.push_back(Eigen::Vector3f(0, 2, 1));
      fd.clouds[id] = c;
    }
    fd.edges.push_back(odometry_edge(id - 2, id - 1, gtsam::Pose3(gtsam::Rot3(), {1, 0, 0})));
    m.floors.push_back(fd);
    if (f > 0) {
      TransitionRecord t;
      t.type = TransitionType::Stairs;
      t.from = f - 1;
      t.to = f;
      t.kf_before = id - 3;
      t.kf_after = id - 2;
      t.delta_z = 3.0;
      t.covariance(3, 3) = 0.0225;
      m.transitions.push_back(t);
    }
  }
  return m;
}

}  // namespace

TEST(MapLoad, TheFloorManagerTakesTheSavedLevels) {
  FloorManager mgr(FloorManagerConfig{});
  ASSERT_TRUE(mgr.restore_levels({0.0, 3.0, 6.1}, {-1, 0, 1}, {0.0, 0.02, 0.03}));
  EXPECT_EQ(mgr.num_floors(), 3u);
  EXPECT_DOUBLE_EQ(mgr.level_altitude(2), 6.1);
  // Not a tree from level 0, or not finite: refused, nothing changed.
  EXPECT_FALSE(mgr.restore_levels({0.0, 3.0}, {-1, 1}, {0.0, 0.0}));
  EXPECT_FALSE(mgr.restore_levels({1.0, 3.0}, {-1, 0}, {0.0, 0.0}));
  EXPECT_FALSE(mgr.restore_levels({0.0, std::nan("")}, {-1, 0}, {0.0, 0.0}));
  EXPECT_FALSE(mgr.restore_levels({0.0, 3.0}, {-1, 0}, {0.0, -1.0}));
  EXPECT_FALSE(mgr.restore_levels({0.0, 3.0}, {-1}, {0.0, 0.0}));
  EXPECT_EQ(mgr.num_floors(), 3u);
}

TEST(MapLoad, ARunPlacedOnALevelTakesItsHeight) {
  // Before the first sample: the run starts at the level.
  FloorManager before(FloorManagerConfig{});
  ASSERT_TRUE(before.restore_levels({0.0, 3.0}, {-1, 0}, {0.0, 0.02}));
  before.place_on_level(1);
  before.update(sample(1'000'000'000, 0.4));
  EXPECT_EQ(before.floor(), 1);
  EXPECT_NEAR(before.altitude(), 3.0, 1e-9);
  // After: the height it has becomes the level's, and so does what follows.
  FloorManager after(FloorManagerConfig{});
  ASSERT_TRUE(after.restore_levels({0.0, 3.0}, {-1, 0}, {0.0, 0.02}));
  after.update(sample(1'000'000'000, 0.4));
  EXPECT_NEAR(after.altitude(), 0.0, 1e-9);
  after.place_on_level(1);
  EXPECT_EQ(after.floor(), 1);
  EXPECT_NEAR(after.altitude(), 3.0, 1e-9);
  after.update(sample(1'100'000'000, 0.45));
  EXPECT_NEAR(after.altitude(), 3.05, 1e-9);
  // Levels are restored before the run only.
  EXPECT_FALSE(after.restore_levels({0.0, 3.0}, {-1, 0}, {0.0, 0.02}));
}

TEST(MapLoad, AFloorIsLoadedWithItsKeyframesWhereTheyWere) {
  Backend b{BackendConfig{}};
  const gtsam::Pose3 T(gtsam::Rot3::Yaw(0.5), gtsam::Point3(2, 1, 3));
  const auto kfs = line(1, 4, T);
  // A keyframe pulled 0.5 m off by its edge: the saved poses are the reference.
  std::vector<EdgeRecord> edges;
  for (KeyframeId i = 0; i + 1 < 4; ++i)
    edges.push_back(odometry_edge(i, i + 1, gtsam::Pose3(gtsam::Rot3::Yaw(0.1), {1.5, 0, 0})));
  edges.push_back(odometry_edge(2, 9, gtsam::Pose3()));  // to a keyframe of no floor: dropped
  ASSERT_TRUE(b.load_floor(1, T, kfs, edges));
  ASSERT_EQ(b.floors(), std::vector<FloorId>{1});
  const FloorGraph& g = b.floor(1);
  EXPECT_EQ(g.keyframe_ids(), (std::vector<KeyframeId>{0, 1, 2, 3}));
  EXPECT_EQ(g.edge_records().size(), 3u);
  for (const auto& k : kfs) {
    EXPECT_LT((b.pose_odom(k.id).translation() - k.T_odom_base.translation()).norm(), 0.01);
    EXPECT_EQ(b.floor_of(k.id), 1);
    ASSERT_NE(b.cloud(k.id), nullptr);
    EXPECT_EQ(b.cloud(k.id)->size(), 1u);
  }
  // The same floor or keyframe again, a keyframe of another floor: refused, nothing kept.
  EXPECT_FALSE(b.load_floor(1, T, line(1, 1, T), {}));
  auto other = line(2, 1, T);
  EXPECT_FALSE(b.load_floor(2, T, other, {}));  // keyframe 0 is floor 1's
  other[0].id = 7;
  other[0].floor = 3;
  EXPECT_FALSE(b.load_floor(2, T, other, {}));
  EXPECT_FALSE(b.load_floor(-1, T, {}, {}));
  EXPECT_EQ(b.floors(), std::vector<FloorId>{1});
}

TEST(MapLoad, AFloorWithAnEdgeThatIsNoPoseIsNotLoaded) {
  const gtsam::Pose3 T;
  auto bad = odometry_edge(0, 1, gtsam::Pose3());
  bad.measurement.pop_back();
  auto zero_q = odometry_edge(0, 1, gtsam::Pose3());
  zero_q.measurement = {0, 0, 0, 0, 0, 0, 0};
  auto singular = odometry_edge(0, 1, gtsam::Pose3());
  singular.information.assign(21, 0.0);
  for (const auto& e : {bad, zero_q, singular}) {
    Backend b{BackendConfig{}};
    EXPECT_FALSE(b.load_floor(0, T, line(0, 2, T), {e}));
    EXPECT_TRUE(b.floors().empty());
  }
  FloorGraph g(0, T, BackendConfig{});
  EXPECT_FALSE(g.load({}, {}));
  FloorGraph::Node n{0, 1, 0, gtsam::Pose3(gtsam::Rot3(), {std::nan(""), 0, 0})};
  EXPECT_FALSE(g.load({n}, {}));
  FloorGraph::Node a{0, 1, 0, gtsam::Pose3()};
  EXPECT_FALSE(g.load({a, a}, {}));
  ASSERT_TRUE(g.load({a}, {}));
  EXPECT_FALSE(g.load({a}, {}));  // into an empty graph only
}

TEST(MapLoad, TheSystemTakesTheSavedFloorsKeyframesAndLevels) {
  SlamSystem slam(lidar_config(), Extrinsics(), SystemTuning());
  const MapData m = saved_map(3);
  ASSERT_TRUE(slam.load_map(m));
  EXPECT_EQ(slam.keyframes().size(), 6u);
  EXPECT_EQ(slam.transitions().size(), 2u);
  EXPECT_EQ(slam.backend().floors().size(), 3u);
  ASSERT_TRUE(slam.floor_altitude(2));
  EXPECT_NEAR(*slam.floor_altitude(2), 6.0, 1e-9);
  EXPECT_LT((slam.backend().pose_odom(5).translation() - Eigen::Vector3d(1, 0, 6)).norm(), 0.01);
  // The run's first session waits for its floor, and its ids follow the map's.
  EXPECT_TRUE(slam.floor_status().pending);
  EXPECT_EQ(slam.current_session(), 1u);
  // The map saved holds the loaded floors as they were.
  const MapData out = slam.finalize();
  ASSERT_EQ(out.floors.size(), 3u);
  EXPECT_EQ(out.floors[2].keyframes.size(), 2u);
  EXPECT_EQ(out.floors[2].clouds.at(5).points.size(), 2u);
  EXPECT_LT((out.floors[2].keyframes[1].t - Eigen::Vector3d(1, 0, 0)).norm(), 0.01);
  EXPECT_EQ(out.transitions, m.transitions);
  EXPECT_EQ(out.floors[2].edges.size(), 1u);
}

// A floor the saved run did not place (ADR-0168, ADR-0170) stays so when the map is loaded: it is
// not placed in `map` from where the odometry left it, and saved again so.
TEST(MapLoad, AFloorTheRunDidNotPlaceStaysUnplaced) {
  MapData m = saved_map(3);
  m.floors[2].metadata.placed = false;
  SlamSystem slam(lidar_config(), Extrinsics(), SystemTuning());
  ASSERT_TRUE(slam.load_map(m));
  EXPECT_EQ(slam.online_placement().map_from_floor.count(1), 1u);
  EXPECT_EQ(slam.online_placement().map_from_floor.count(2), 0u);
  const MapData out = slam.finalize();
  ASSERT_EQ(out.floors.size(), 3u);
  EXPECT_TRUE(out.floors[1].metadata.placed);
  EXPECT_FALSE(out.floors[2].metadata.placed);
}

// A floor whose height the saved run did not measure (ADR-0174) stays so when the map is loaded
// and saved again.
TEST(MapLoad, AFloorOfUnknownHeightStaysSo) {
  MapData m = saved_map(3);
  m.floors[2].metadata.height_known = false;
  SlamSystem slam(lidar_config(), Extrinsics(), SystemTuning());
  ASSERT_TRUE(slam.load_map(m));
  EXPECT_TRUE(slam.floor_status().height_known);  // the run starts on floor 0
  const MapData out = slam.finalize();
  ASSERT_EQ(out.floors.size(), 3u);
  EXPECT_TRUE(out.floors[1].metadata.height_known);
  EXPECT_FALSE(out.floors[2].metadata.height_known);
}

// Re-audit B-1 (ARQ-01): a run on a loaded map whose place verifies nowhere gets a floor of its
// own, and nothing ties it to the map's floors: its odometry starts where the map's frame is, not
// where the run is. It is not placed: no anchor in `map`, the floor state and the map saved say so.
TEST(MapLoad, AFloorOfARunNotRelocalizedOnTheMapIsNotPlaced) {
  SlamSystem slam(lidar_config(), Extrinsics(), SystemTuning());
  ASSERT_TRUE(slam.load_map(saved_map(2)));
  strataslam::test::RayWorld w;
  w.half_width = 3.0;
  w.end_back = -5.0;
  w.range = 10.0;
  w.azimuths = 360;
  for (double x = 2; x < 40; x += 5) w.boxes.push_back({{x, -3.0, -1.0}, {x + 0.8, -2.0, 1.0}});
  for (int i = 0; i < 300; ++i)
    slam.add_lidar(w.scan(gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(0.1 * i, 0, 0)),
                          100'000'000'000LL + 100'000'000LL * i));
  const auto st = slam.floor_status();
  ASSERT_FALSE(st.pending);
  EXPECT_EQ(st.floor, 2);
  EXPECT_FALSE(st.placed);
  EXPECT_FALSE(slam.floor_anchor_from_odom());
  EXPECT_EQ(slam.online_placement().map_from_floor.count(2), 0u);
  // Lost there for 10 s with nothing measuring the height, then somewhere its place does not
  // verify: the floor it gets is reached from one not placed, and is not placed either.
  for (int i = 0; i < 100; ++i) {
    LidarScan none;
    none.stamp = 130'000'000'000LL + 100'000'000LL * i;
    slam.add_lidar(none);
  }
  w.boxes.clear();
  for (double x = 1; x < 40; x += 3) w.boxes.push_back({{x, 2.0, -1.0}, {x + 0.5, 3.0, 0.5}});
  for (int i = 0; i < 300; ++i)
    slam.add_lidar(w.scan(gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(0.1 * i, 0, 0)),
                          140'000'000'000LL + 100'000'000LL * i));
  EXPECT_EQ(slam.floor_status().floor, 3);
  EXPECT_FALSE(slam.floor_status().placed);
  const MapData out = slam.finalize();
  ASSERT_EQ(out.floors.size(), 4u);
  EXPECT_TRUE(out.floors[1].metadata.placed);
  EXPECT_FALSE(out.floors[2].metadata.placed);
  EXPECT_FALSE(out.floors[2].metadata.height_known);
  EXPECT_FALSE(out.floors[3].metadata.placed);
}

TEST(MapLoad, WhatTheSystemDoesNotLoad) {
  const auto refused = [](const MapData& m, std::optional<FloorId> start = std::nullopt,
                          Config cfg = lidar_config()) {
    SlamSystem slam(cfg, Extrinsics(), SystemTuning());
    const auto r = slam.load_map(m, start);
    return r ? std::string() : r.error().message;
  };
  EXPECT_NE(refused(MapData()), "");
  EXPECT_NE(refused(saved_map(2), 2), "");  // no floor 2
  EXPECT_EQ(refused(saved_map(2), 1), "");
  MapData no_zero = saved_map(2);
  no_zero.floors.erase(no_zero.floors.begin());
  EXPECT_NE(refused(no_zero), "");
  MapData sensor_frame = saved_map(1);
  sensor_frame.floors[0].metadata.cloud_frame = "sensor";
  EXPECT_NE(refused(sensor_frame), "");
  MapData camera = saved_map(1);
  camera.floors[0].metadata.sensors = {"camera"};
  EXPECT_NE(refused(camera), "");
  MapData unplaced = saved_map(2);
  unplaced.floors[1].metadata.placement.reset();
  EXPECT_NE(refused(unplaced), "");
  MapData empty_floor = saved_map(1);
  empty_floor.floors[0].keyframes.clear();
  EXPECT_NE(refused(empty_floor), "");
  // A level no keyframe reached: placed by its transition; without one, not loadable.
  MapData gap = saved_map(3);
  gap.floors.erase(gap.floors.begin() + 1);
  EXPECT_EQ(refused(gap), "");
  gap.transitions[0].delta_z.reset();
  EXPECT_NE(refused(gap), "");
  Config camera_run;
  camera_run.sensors.camera.enabled = true;
  EXPECT_NE(refused(saved_map(1), std::nullopt, camera_run), "");
  // Before the run only.
  SlamSystem twice(lidar_config(), Extrinsics(), SystemTuning());
  ASSERT_TRUE(twice.load_map(saved_map(1)));
  EXPECT_FALSE(twice.load_map(saved_map(1)));
}

TEST(MapLoad, TheProfileNamesTheMapAndTheStartFloor) {
  const std::string base = "strataslam: {version: 1}\nsensors:\n  lidar: {enabled: true}\n";
  const auto r =
      load_profile_string(base + "output: {load_map: \"~/maps/first\", start_floor: 2}\n");
  ASSERT_TRUE(r.ok());
  EXPECT_EQ(r.config->output.load_map, "~/maps/first");
  EXPECT_EQ(r.config->output.start_floor, 2);
  EXPECT_FALSE(load_profile_string(base + "output: {start_floor: 1}\n").ok());  // of no map
  EXPECT_FALSE(load_profile_string(base + "output: {load_map: x, start_floor: -2}\n").ok());
  const auto d = load_profile_string(base);
  ASSERT_TRUE(d.ok());
  EXPECT_EQ(d.config->output.load_map, "");
  EXPECT_EQ(d.config->output.start_floor, -1);
}
