// ARQ-04, ADR-0146: a saved map loaded into the pipeline, for a run that continues it. The parts:
// the floor manager's levels, a floor graph and the backend from saved keyframes and edges, and
// what SlamSystem::load_map refuses. A run continuing a map end to end is a scenario test
// (strataslam_sim: Scenario.ASavedMapIsContinuedByALaterRun).
#include <gtest/gtest.h>

#include <algorithm>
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
  cfg.runtime.threads = 1;  // the tests run side by side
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
  MapData m = saved_map(3);
  m.floors[2].unreliable = {{5, "lost"}};  // tracked badly when the map was made (ADR-0193)
  VisualPayload seen;                      // by a camera beside the LiDAR
  seen.keypoints = {{10.f, 20.f, 0.5f, 3.f}};
  seen.descriptor_cols = 2;
  seen.descriptors = {7, 9};
  m.floors[2].visual[5] = seen;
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
  EXPECT_EQ(out.floors[2].unreliable, m.floors[2].unreliable);
  EXPECT_EQ(out.floors[2].visual, m.floors[2].visual);  // audit ARQ-03: it was lost
  EXPECT_LT((out.floors[2].keyframes[1].t - Eigen::Vector3d(1, 0, 0)).norm(), 0.01);
  // Its transitions as they were, and now where each is on the plan (ADR-0193).
  std::vector<TransitionRecord> as_loaded = out.transitions;
  for (auto& t : as_loaded) {
    EXPECT_TRUE(t.at_from && t.at_to) << t.from << "->" << t.to;
    t.at_from.reset();
    t.at_to.reset();
  }
  EXPECT_EQ(as_loaded, m.transitions);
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

// Re-audit CIERRE-14: a keyframe the saved run made no place (taken in an elevator's cabin, which
// looks the same on every floor, ADR-0107) was made one when the map was loaded. It stays none:
// saved again as none, never offered to a relocalization (ADR-0179).
TEST(MapLoad, AKeyframeThatIsNoPlaceStaysNone) {
  MapData m = saved_map(2);
  m.floors[1].metadata.not_places = {3};
  SlamSystem slam(lidar_config(), Extrinsics(), SystemTuning());
  ASSERT_TRUE(slam.load_map(m));
  const MapData out = slam.finalize();
  ASSERT_EQ(out.floors.size(), 2u);
  EXPECT_TRUE(out.floors[0].metadata.not_places.empty());
  EXPECT_EQ(out.floors[1].metadata.not_places, std::vector<KeyframeId>{3});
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
  for (double x = 2; x < 60; x += 5) w.boxes.push_back({{x, -3.0, -1.0}, {x + 0.8, -2.0, 1.0}});
  // It waits while it may yet tell one floor from the other.
  for (int i = 0; i < 350; ++i)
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
    none.stamp = 140'000'000'000LL + 100'000'000LL * i;
    slam.add_lidar(none);
  }
  w.boxes.clear();
  for (double x = 1; x < 40; x += 3) w.boxes.push_back({{x, 2.0, -1.0}, {x + 0.5, 3.0, 0.5}});
  for (int i = 0; i < 120; ++i)
    slam.add_lidar(w.scan(gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(0.1 * i, 0, 0)),
                          150'000'000'000LL + 100'000'000LL * i));
  EXPECT_EQ(slam.floor_status().floor, 3);
  EXPECT_FALSE(slam.floor_status().placed);
  const MapData out = slam.finalize();
  ASSERT_EQ(out.floors.size(), 4u);
  EXPECT_TRUE(out.floors[1].metadata.placed);
  EXPECT_FALSE(out.floors[2].metadata.placed);
  EXPECT_FALSE(out.floors[2].metadata.height_known);
  EXPECT_FALSE(out.floors[3].metadata.placed);
}

namespace {

struct Messages final : Logger {
  std::vector<std::string> lines;
  void log(LogLevel, const std::string& m) override { lines.push_back(m); }
  bool said(const std::string& text) const {
    return std::any_of(lines.begin(), lines.end(),
                       [&](const std::string& m) { return m.find(text) != std::string::npos; });
  }
};

/// A corridor with boxes along one wall, seen all round.
strataslam::test::RayWorld corridor(double box_y) {
  strataslam::test::RayWorld w;
  w.half_width = 3.0;
  w.end_back = -5.0;
  w.range = 10.0;
  w.azimuths = 360;
  for (double x = 2; x < 40; x += 5)
    w.boxes.push_back({{x, box_y, -1.0}, {x + 0.8, box_y + 1.0, 1.0}});
  return w;
}

/// The one floor a run `length` m along `w` maps.
FloorData mapped_floor(strataslam::test::RayWorld w, double length = 12.0) {
  SlamSystem slam(lidar_config(), Extrinsics(), SystemTuning());
  for (int i = 0; i < static_cast<int>(length * 10); ++i)
    slam.add_lidar(w.scan(gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(0.1 * i, 0, 0)),
                          100'000'000'000LL + 100'000'000LL * i));
  MapData m = slam.finalize();
  EXPECT_EQ(m.floors.size(), 1u);
  return m.floors.front();
}

/// `f` as floor `id` of a map, `dz` above floor 0, its keyframe ids moved by `off`.
FloorData as_floor(FloorData f, FloorId id, KeyframeId off, double dz) {
  f.metadata.id = id;
  f.metadata.altitude_m = dz;
  f.metadata.placement = Eigen::Vector4d(0, 0, 0, dz);
  for (auto& k : f.keyframes) k.id += off;
  for (auto& r : f.revisits) r.anchor += off;
  for (auto& e : f.edges) {
    e.from += off;
    e.to += off;
  }
  for (auto& n : f.metadata.not_places) n += off;
  const auto moved = [&](auto& by_id) {
    std::remove_reference_t<decltype(by_id)> out;
    for (auto& [id, v] : by_id) out[id + off] = std::move(v);
    by_id = std::move(out);
  };
  moved(f.clouds);
  moved(f.depth_clouds);
  moved(f.visual);
  moved(f.lidar);
  return f;
}

/// A map of floor 0 and floor 1 a storey up, stairs between them.
MapData two_floors(const FloorData& ground, const FloorData& upper) {
  MapData m;
  m.floors.push_back(as_floor(ground, 0, 0, 0.0));
  KeyframeId off = 0;
  for (const auto& k : ground.keyframes) off = std::max(off, k.id + 1);
  m.floors.push_back(as_floor(upper, 1, off, 3.0));
  TransitionRecord t;
  t.type = TransitionType::Stairs;
  t.from = 0;
  t.to = 1;
  t.kf_before = m.floors[0].keyframes.back().id;
  t.kf_after = m.floors[1].keyframes.front().id;
  t.delta_z = 3.0;
  t.covariance(3, 3) = 0.0225;
  m.transitions.push_back(t);
  return m;
}

/// A run along `w` on `map`, from `start_floor`: what it said.
std::shared_ptr<Messages> run_on(const MapData& map, FloorId start_floor,
                                 strataslam::test::RayWorld w, FloorId* floor) {
  auto messages = std::make_shared<Messages>();
  SlamSystem slam(lidar_config(), Extrinsics(), SystemTuning(), messages);
  EXPECT_TRUE(slam.load_map(map, start_floor));
  for (int i = 0; i < 60; ++i)
    slam.add_lidar(w.scan(gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(0.1 * i, 0, 0)),
                          200'000'000'000LL + 100'000'000LL * i));
  *floor = slam.floor_status().floor;
  return messages;
}

}  // namespace

// ROB-12, ADR-0181 (end to end: Scenario.AStartFloorThePlaceDoesNotCheckIsSaidSo): the run follows
// the floor given, and says when the place cannot check it.
TEST(MapLoad, AStartFloorThePlaceDoesNotCheckIsSaidSo) {
  const auto here = corridor(-3.0), elsewhere = corridor(2.0);
  const FloorData ground = mapped_floor(here);
  FloorId floor = -1;
  // Two floors built alike: the place verifies on both.
  auto said = run_on(two_floors(ground, ground), 1, here, &floor);
  EXPECT_EQ(floor, 1);
  EXPECT_TRUE(said->said("start floor 1: the place verifies on floor(s) 0 as well"));
  // Floor 1 another: the place verifies on floor 0 only, never on the floor given.
  said = run_on(two_floors(ground, mapped_floor(elsewhere)), 1, here, &floor);
  EXPECT_EQ(floor, 1);
  EXPECT_TRUE(said->said("start floor 1: the place verified on floor(s) 0, never on floor 1"));
  // The floor given right: nothing said.
  said = run_on(two_floors(ground, mapped_floor(elsewhere)), 0, here, &floor);
  EXPECT_EQ(floor, 0);
  EXPECT_FALSE(said->said("start floor"));
}

// The map's `calibration.yaml` against the TF of the run that goes on with it: a sensor mounted
// elsewhere is said (audit FUS-15); the same mounting, or a map without the file, is not.
TEST(MapLoad, ASensorMountedElsewhereThanInTheMapIsSaid) {
  const auto loaded = [](const gtsam::Pose3& now, const std::string& calibration) {
    auto said = std::make_shared<Messages>();
    Extrinsics ext;
    ext.T_base_lidar = now;
    SlamSystem slam(lidar_config(), ext, SystemTuning(), said);
    MapData m = saved_map(2);
    m.calibration_yaml = calibration;
    EXPECT_TRUE(slam.load_map(m));
    return said->said("mounted elsewhere");
  };
  const auto at = [](double pitch_deg, double z) {
    return gtsam::Pose3(gtsam::Rot3::RzRyRx(0.0, pitch_deg * M_PI / 180.0, 1.5),
                        gtsam::Point3(0.1, 0.0, z));
  };
  Extrinsics then;
  then.T_base_lidar = at(5.0, 0.4);
  SlamSystem before(lidar_config(), then, SystemTuning());
  ASSERT_TRUE(before.load_map(saved_map(2)));
  const std::string calibration = before.finalize().calibration_yaml;
  ASSERT_NE(calibration.find("base_lidar"), std::string::npos) << calibration;
  EXPECT_FALSE(loaded(at(5.0, 0.4), calibration));
  EXPECT_TRUE(loaded(at(8.0, 0.4), calibration));
  EXPECT_TRUE(loaded(at(5.0, 0.6), calibration));
  EXPECT_FALSE(loaded(at(8.0, 0.4), ""));
  EXPECT_FALSE(loaded(at(8.0, 0.4), "extrinsics: [broken"));
}

// The place descriptor is a view from above, whatever way the LiDAR is mounted (audit PIPE-11,
// ADR-0278): with one pitched 30 deg, a run that starts the other way round in the mapped corridor
// found no place, the descriptors made in the LiDAR's own frame.
TEST(MapLoad, ATiltedLidarFindsItsPlaceFacingTheOtherWay) {
  strataslam::test::RayWorld w;  // no two places of it alike
  w.half_width = 5.0;
  w.fov_deg = 90.0;
  w.end_back = -6.0;
  w.end_front = 26.0;
  w.range = 25.0;
  w.azimuths = 360;
  w.boxes = {{{1, -5, -1}, {2, -3, 1.2}},   {{4, 2.5, -1}, {7, 5, 0.6}},
             {{8, -5, -1}, {8.5, -2, 1.5}}, {{11, 3, -1}, {11.6, 5, 1.5}},
             {{13, -5, -1}, {17, -4, 0.8}}, {{16, 2, -1}, {17, 3, 1.5}},
             {{20, -3, -1}, {21, -2, 1.5}}};
  Extrinsics ext;
  ext.T_base_lidar =
      gtsam::Pose3(gtsam::Rot3::Pitch(30.0 * M_PI / 180.0), gtsam::Point3(0.1, 0, 0.2));
  const auto drive = [&](SlamSystem& slam, int n, double x0, double heading, Timestamp t0) {
    for (int i = 0; i < n; ++i) {
      const gtsam::Pose3 base(gtsam::Rot3::Yaw(heading),
                              gtsam::Point3(x0 + 0.1 * i * std::cos(heading), 0, 0));
      slam.add_lidar(w.scan(base * ext.T_base_lidar, t0 + 100'000'000LL * i));
    }
  };
  SlamSystem mapping(lidar_config(), ext, SystemTuning());
  drive(mapping, 200, 0.0, 0.0, 100'000'000'000LL);
  const MapData map = mapping.finalize();
  ASSERT_EQ(map.floors.size(), 1u);
  SlamSystem back(lidar_config(), ext, SystemTuning());
  ASSERT_TRUE(back.load_map(map));
  drive(back, 60, 16.0, M_PI, 300'000'000'000LL);
  EXPECT_EQ(back.floor_status().floor, 0);
  EXPECT_FALSE(back.floor_status().pending);
}

// ROB-08, ADR-0180 (end to end: Scenario.AContinuedRunIsNotPublishedOffThroughARide): after a
// restart of the odometry, until a keyframe of the new session joins the floor, its correction is
// the floor's own.
TEST(MapLoad, AfterARestartTheCorrectionIsTheFloorsOwn) {
  SlamSystem slam(lidar_config(), Extrinsics(), SystemTuning());
  auto w = corridor(-3.0);
  for (int i = 0; i < 200; ++i)
    slam.add_lidar(w.scan(gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(0.1 * i, 0, 0)),
                          100'000'000'000LL + 100'000'000LL * i));
  EXPECT_EQ(slam.odometry_restarts(), 0u);
  for (int i = 0; i < 30; ++i) {
    LidarScan none;
    none.stamp = 120'000'000'000LL + 100'000'000LL * i;
    slam.add_lidar(none);
  }
  // Found again where nothing it has seen verifies: it joins no floor yet.
  slam.add_lidar(
      corridor(2.0).scan(gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(0, 0, 0)), 123'000'000'000LL));
  EXPECT_EQ(slam.odometry_restarts(), 1u);
  const auto own = slam.floor_anchor_from_odom();
  const auto now = slam.floor_from_odom();
  ASSERT_TRUE(own && now);
  EXPECT_TRUE(now->equals(*own, 1e-9));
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

// ADR-0192: on a frozen map of two floors built alike all through the place verifies on both: the
// run is not placed by a guess, opens no floor, holds a few keyframes only, and refuses a new
// floor; once the operator gives its floor it is placed there.
TEST(MapLoad, AFrozenMapIsNotAddedToAndTakesTheFloorGiven) {
  auto here = corridor(-3.0);
  const FloorData ground = mapped_floor(here);
  const MapData map = two_floors(ground, ground);
  size_t loaded = 0;
  for (const auto& f : map.floors) loaded += f.keyframes.size();
  auto said = std::make_shared<Messages>();
  SlamSystem slam(lidar_config(), Extrinsics(), SystemTuning(), said);
  ASSERT_TRUE(slam.load_map(map, std::nullopt, /*frozen=*/true));
  EXPECT_TRUE(slam.frozen());
  int k = 0;                                        // scans so far
  const auto drive = [&](double from, double to) {  // m along the corridor, 1 m/s
    const int n = static_cast<int>(std::abs(to - from) / 0.1);
    for (int i = 0; i < n; ++i, ++k)
      slam.add_lidar(
          here.scan(gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(from + (to - from) * i / n, 0, 0)),
                    200'000'000'000LL + 100'000'000LL * k));
  };
  drive(0, 12);
  EXPECT_FALSE(slam.floor_status().localized);
  EXPECT_FALSE(slam.first_localized());
  EXPECT_TRUE(said->said("frozen map: the place verifies on floors 0, 1"));
  EXPECT_EQ(slam.floor_status().num_floors, 2u);
  EXPECT_LE(slam.keyframes().size() - loaded, 10u);
  EXPECT_FALSE(slam.mark_floor_change(TransitionType::Unknown, -1, false));
  EXPECT_FALSE(slam.mark_floor_change(TransitionType::Unknown, 5, false));
  ASSERT_TRUE(slam.mark_floor_change(TransitionType::Unknown, 1, false));
  drive(12, 4);
  EXPECT_TRUE(slam.floor_status().localized);
  EXPECT_TRUE(slam.first_localized());
  EXPECT_EQ(slam.floor_status().floor, 1);
  EXPECT_EQ(slam.floor_status().num_floors, 2u);
  // Its floors stay where the map placed them.
  const auto placed = slam.loaded_placement();
  ASSERT_EQ(placed.size(), 2u);
  EXPECT_NEAR(placed.at(1).z(), 3.0, 1e-9);
}

// ADR-0192: on a frozen map one keyframe's place does not place the robot; keyframes whose places
// verify at one placement do (`frozen_confirmations`). Out of a Summit's elevator a keyframe alone
// had placed it 2-3 m off, every loop after was refused against that, and the pose ran 14 m off.
TEST(MapLoad, AFrozenMapPlacesTheRobotWhereKeyframesAgree) {
  auto here = corridor(-3.0);
  MapData map;
  map.floors.push_back(as_floor(mapped_floor(here), 0, 0, 0.0));
  const auto run = [&](int confirmations) {
    SystemTuning tuning;
    tuning.frozen_confirmations = confirmations;
    SlamSystem slam(lidar_config(), Extrinsics(), tuning, std::make_shared<Messages>());
    EXPECT_TRUE(slam.load_map(map, std::nullopt, /*frozen=*/true));
    for (int i = 0; i < 100; ++i)
      slam.add_lidar(here.scan(gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(0.1 * i, 0, 0)),
                               200'000'000'000LL + 100'000'000LL * i));
    return slam.first_localized();
  };
  const auto one = run(1), three = run(3), never = run(1000);
  ASSERT_TRUE(one);
  ASSERT_TRUE(three);
  EXPECT_GT(*three, *one);  // two keyframes more
  EXPECT_FALSE(never);
  EXPECT_EQ(SystemTuning().frozen_confirmations, 3);
}

namespace {
/// A corridor 65 m long, no two places alike; another with each `kind`.
strataslam::test::RayWorld varied_corridor(int kind) {
  strataslam::test::RayWorld w = corridor(-3.0);
  w.end_back = -35.0;
  w.boxes.clear();
  double x = -33.0;
  for (int i = kind - 1; x < 30.0; ++i, x += 1.5 + 0.7 * ((i * i * kind) % 5)) {
    const double wide = 0.4 + 0.3 * ((i * 3) % 4), deep = 0.5 + 0.4 * ((i * i + i) % 3);
    if (i % 3)
      w.boxes.push_back({{x, 3.0 - deep, -1.0}, {x + wide, 3.0, 0.5}});
    else
      w.boxes.push_back({{x, -3.0, -1.0}, {x + wide, deep - 3.0, 1.0}});
  }
  return w;
}

/// Things that stand along the corridor while the robot goes from `from` to `to` m, and that the
/// map does not have.
struct Beside {
  double from = 0.0, to = 0.0;
};

/// A run that goes on with `map`, driven from `from` to `to` m along `w`.
struct Continued {
  std::shared_ptr<Messages> said = std::make_shared<Messages>();
  SlamSystem slam;
  double placed_at = std::nan("");  ///< m, where it was placed
  double off = std::nan("");        ///< m, from where it is, at the end

  Continued(const MapData& map, strataslam::test::RayWorld w, double from, double to,
            std::optional<FloorId> start_floor = std::nullopt,
            const SystemTuning& tuning = SystemTuning(), const Beside& beside = {})
      : slam(lidar_config(), Extrinsics(), tuning, said) {
    EXPECT_TRUE(slam.load_map(map, start_floor));
    const int n = static_cast<int>(std::abs(to - from) / 0.1);
    const size_t boxes = w.boxes.size();
    for (int i = 0; i <= n; ++i) {
      const double x = from + (to - from) * i / n;
      w.boxes.resize(boxes);
      if (x >= beside.from && x < beside.to)
        for (double at = beside.from - 2.0; at < beside.to + 2.0; at += 2.0)
          w.boxes.push_back({{at, 1.2, -1.0}, {at + 0.5, 1.6, 1.0}});
      slam.add_lidar(w.scan(gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(x, 0, 0)),
                            200'000'000'000LL + 100'000'000LL * i));
      if (std::isnan(placed_at) && slam.first_localized()) placed_at = x;
    }
    if (slam.floor_from_odom() && slam.current_pose_odom())
      off = std::hypot((*slam.floor_from_odom() * *slam.current_pose_odom()).x() - to,
                       (*slam.floor_from_odom() * *slam.current_pose_odom()).y());
  }
};
}  // namespace

// ADR-0283: a run that goes on with a map was placed by the first keyframe whose place verified,
// wherever that was (audit K11). Several must agree, over some metres. It goes on where the map
// ends: its last places are searched too.
TEST(MapLoad, OneSpotDoesNotPlaceAContinuedRun) {
  const auto w = varied_corridor(1);
  MapData map;
  map.floors.push_back(as_floor(mapped_floor(w), 0, 0, 0.0));
  const Continued run(map, w, 1.0, 9.0);
  ASSERT_FALSE(std::isnan(run.placed_at));
  EXPECT_GE(run.placed_at, 1.0 + SystemTuning().continued_recognised.front().metres);
  EXPECT_LT(run.off, 0.1);
  // The first two metres of it say nothing yet.
  EXPECT_TRUE(std::isnan(Continued(map, w, 1.0, 3.0).placed_at));
}

// ADR-0283: where a part of the building has changed, more walls are missing than a few metres may
// lack. It is recognised over 10 m, if the scans fit as well as their own.
TEST(MapLoad, APlaceThatHasChangedTakesALongerWay) {
  const SystemTuning::Recognised changed = SystemTuning().continued_recognised.back();
  EXPECT_GE(changed.missing, 0.1);
  EXPECT_LE(changed.times, 1.1);
  const auto w = varied_corridor(1);
  MapData map;
  map.floors.push_back(as_floor(mapped_floor(w, 25.0), 0, 0, 0.0));
  SystemTuning tuning;
  tuning.continued_recognised = {changed};
  const Continued run(map, w, 1.0, 20.0, std::nullopt, tuning);
  ASSERT_FALSE(std::isnan(run.placed_at));
  EXPECT_GE(run.placed_at, 1.0 + changed.metres);
  EXPECT_LT(run.off, 0.1);
}

// ADR-0283: a placement recognised while another is still possible waits for that one to be ruled
// out, and that may come where the building has changed.
TEST(MapLoad, APlaceRecognisedOnceWaitsThroughWhatHasChanged) {
  const auto w = varied_corridor(1);
  MapData map;
  map.floors.push_back(as_floor(mapped_floor(w, 25.0), 0, 0, 0.0));
  const Beside changed{9.0, 13.0};
  const auto placed_at = [&](double still_missing) {
    SystemTuning tuning;
    tuning.frozen_confirmations = 24;  // it waits for these here
    tuning.continued_still.missing = still_missing;
    const Continued run(map, w, 1.0, 22.0, std::nullopt, tuning, changed);
    EXPECT_LT(run.off, 0.1);
    return run.placed_at;
  };
  const double once = placed_at(SystemTuning().continued_still.missing), again = placed_at(0.0);
  EXPECT_GT(once, changed.from);
  EXPECT_LT(once, changed.to + 1.5);
  EXPECT_GT(again, once + 0.5);
}

// ADR-0283: a restart just up the stairs found the floor below, the only one mapped where it was,
// and two real floors were one (audit K12). A floor of the map that is not mapped there, and that
// nothing shows to be built otherwise, may be the one the run is on.
TEST(MapLoad, AFloorHardlyMappedYetIsNotTakenForTheOneBelow) {
  const auto w = varied_corridor(1), other = varied_corridor(2);
  const FloorData ground = mapped_floor(w);
  const MapData arrived = two_floors(ground, mapped_floor(w, 2.0));
  const Continued up(arrived, w, 6.0, 20.0);
  EXPECT_TRUE(std::isnan(up.placed_at));
  EXPECT_EQ(up.slam.floor_status().floor, 2);  // one of its own
  EXPECT_FALSE(up.slam.floor_status().placed);
  EXPECT_TRUE(up.said->said("a place of floor 0 is seen, but the run may be on floor 1 as well"));
  // The operator knows.
  const Continued told(arrived, w, 6.0, 12.0, 0);
  EXPECT_FALSE(std::isnan(told.placed_at));
  EXPECT_LT(told.off, 0.1);
  // Floor 1 mapped there, or shown to be built otherwise: it is floor 0.
  for (const double end : {12.0, 5.0}) {
    const Continued run(two_floors(ground, mapped_floor(other, end)), w, 6.0, 12.0);
    EXPECT_FALSE(std::isnan(run.placed_at)) << end;
    EXPECT_EQ(run.slam.floor_status().floor, 0) << end;
    EXPECT_LT(run.off, 0.1) << end;
  }
}

// ADR-0283: a map saved on the stairs does not have the floor they go to.
TEST(MapLoad, AMapSavedDuringAFloorChangeDoesNotSayWhereTheRunIs) {
  const auto w = varied_corridor(1);
  MapData map;
  map.floors.push_back(as_floor(mapped_floor(w), 0, 0, 0.0));
  map.floor_change_open = true;
  const Continued run(map, w, 1.0, 12.0);
  EXPECT_TRUE(std::isnan(run.placed_at));
  EXPECT_TRUE(run.said->said("the map was saved while the robot's floor was not known"));
  EXPECT_EQ(run.slam.floor_status().floor, 1);
  EXPECT_FALSE(run.slam.floor_status().placed);
  const Continued told(map, w, 1.0, 9.0, 0);
  EXPECT_FALSE(std::isnan(told.placed_at));
  EXPECT_FALSE(told.said->said("the map was saved while"));
  EXPECT_LT(told.off, 0.1);
}

// ADR-0283: a loss before the run was placed on the map does not say it is on floor 0, where the
// levels begin.
TEST(MapLoad, AnUnplacedRunThatIsLostIsOnNoFloorOfTheMap) {
  const MapData map =
      two_floors(mapped_floor(varied_corridor(1)), mapped_floor(varied_corridor(3)));
  auto here = varied_corridor(2);
  SlamSystem slam(lidar_config(), Extrinsics(), SystemTuning(), std::make_shared<Messages>());
  ASSERT_TRUE(slam.load_map(map));
  for (int i = 0; i < 160; ++i) {
    LidarScan s = here.scan(gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(0.1 * i, 0, 0)),
                            200'000'000'000LL + 100'000'000LL * i);
    if (i >= 20 && i < 40) s.points.clear();
    slam.add_lidar(s);
  }
  EXPECT_FALSE(slam.first_localized());
  EXPECT_GE(slam.floor_status().floor, 2);
  EXPECT_FALSE(slam.floor_status().placed);
}

// ADR-0223: a run that continues a map starts anywhere on the floor given. Not relocalized where it
// starts, it is placed by its loops where `frozen_confirmations` keyframes agree, not by the first
// one that verifies: by a Summit's elevator that one was turned 68 deg, and the whole run with it.
TEST(MapLoad, AContinuedRunIsPlacedWhereKeyframesAgree) {
  const strataslam::test::RayWorld w = varied_corridor(1);
  MapData map;
  map.floors.push_back(as_floor(mapped_floor(w), 0, 0, 0.0));
  // The scan that placed the run, driving into the mapped part from 20 m before it, and back in it.
  const auto placed_at = [&](int confirmations) {
    SystemTuning tuning;
    tuning.frozen_confirmations = confirmations;
    if (confirmations == 1) tuning.continued_recognised = {{1, 0.0, 0.04, 1.5}};
    auto said = std::make_shared<Messages>();
    SlamSystem slam(lidar_config(), Extrinsics(), tuning, said);
    EXPECT_TRUE(slam.load_map(map, 0));
    auto world = w;  // the same noise in each run
    for (int i = 0; i < 520; ++i) {
      const double at = i < 320 ? -20.0 + 0.1 * i : 12.0 - 0.1 * (i - 320);
      slam.add_lidar(world.scan(gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(at, 0, 0)),
                                200'000'000'000LL + 100'000'000LL * i));
      EXPECT_FALSE(said->said("relocalized: session placed on its floor"));
      if (said->said("it places a session not relocalized")) return i;
    }
    return -1;
  };
  const int one = placed_at(1), three = placed_at(SystemTuning().frozen_confirmations);
  EXPECT_GE(one, 0);
  EXPECT_GT(three, one);  // two keyframes more
}

TEST(MapLoad, TheProfileAsksForLocalizationOnly) {
  const std::string base = "strataslam: {version: 1}\nsensors:\n  lidar: {enabled: true}\n";
  const auto r =
      load_profile_string(base + "output: {load_map: \"~/maps/first\", localization_only: true}\n");
  ASSERT_TRUE(r.ok());
  EXPECT_TRUE(r.config->output.localization_only);
  // Without the autosave a run that maps has by default; the profile written back loads too.
  EXPECT_EQ(r.config->output.autosave_period_s, 0.0);
  EXPECT_TRUE(load_profile_string(profile_to_yaml(*r.config)).ok());
  EXPECT_FALSE(load_profile_string(base + "output: {localization_only: true}\n").ok());  // no map
  // An autosave asked for is not used, and said so; not so the default, written out in the profile
  // a map is saved with.
  for (const auto& [period, said] : {std::pair{"60", 1u}, std::pair{"300", 0u}}) {
    const auto with = load_profile_string(base +
                                          "output: {load_map: x, localization_only: true, "
                                          "autosave_period_s: " +
                                          period + "}\n");
    ASSERT_TRUE(with.ok()) << period;
    EXPECT_EQ(with.config->output.autosave_period_s, 0.0);
    EXPECT_EQ(with.warnings.size(), said);
  }
  EXPECT_FALSE(load_profile_string(base).config->output.localization_only);
}
