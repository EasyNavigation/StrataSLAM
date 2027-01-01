#include "strataslam_sim/scenarios.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <map>
#include <set>
#include <sstream>
#include <stdexcept>
#include <tuple>

#include "strataslam_sim/rng.hpp"

namespace strataslam_sim {

using Eigen::Vector2d;
using strataslam::eval::AlignMode;
using strataslam::eval::TimedPose;

namespace {

strataslam::Config base_config() {
  strataslam::Config c;
  c.runtime.seed = 42;
  c.multifloor.enabled = true;
  c.multifloor.floor_height_prior = 3.0;
  return c;
}

std::shared_ptr<Trajectory> share(Trajectory t) {
  return std::make_shared<Trajectory>(std::move(t));
}

void enable_camera(ScenarioSpec& s) {
  s.sim.camera = true;
  s.slam.sensors.camera.enabled = true;
  s.slam.sensors.camera.rgb_topic = "/camera/color/image_raw";
  s.slam.sensors.camera.depth_topic = "/camera/aligned_depth_to_color/image_raw";
  s.slam.sensors.camera.info_topic = "/camera/color/camera_info";
  s.tuning.vocabulary = sim_vocabulary();
}

void enable_imu(ScenarioSpec& s) {
  s.sim.imu = true;
  s.slam.sensors.imu.enabled = true;
  s.slam.sensors.imu.topic = "/imu";
}

void enable_baro(ScenarioSpec& s) {
  s.sim.baro = true;
  s.slam.sensors.barometer.enabled = true;
  s.slam.sensors.barometer.topic = "/pressure";
}

}  // namespace

void add_cameras(ScenarioSpec& s, const std::vector<double>& yaw_deg) {
  for (const double yaw : yaw_deg) {
    SimConfig::ExtraCamera c;
    c.T_base_camera = gtsam::Pose3(gtsam::Rot3::Yaw(yaw * M_PI / 180.0), gtsam::Point3(0, 0, 0)) *
                      s.sim.extrinsics.T_base_camera;
    s.sim.extra_cameras.push_back(c);
    const std::string name = "/camera_" + std::to_string(s.sim.extra_cameras.size());
    s.slam.sensors.camera.extra_cameras.push_back({name + "/color/image_raw",
                                                   name + "/aligned_depth_to_color/image_raw",
                                                   name + "/color/camera_info"});
  }
}

std::shared_ptr<const strataslam::BowVocabulary> sim_vocabulary() {
  static const std::shared_ptr<const strataslam::BowVocabulary> vocab = [] {
    Rng rng(0xB0A5);
    std::vector<strataslam::Descriptor> d(60000);
    for (auto& desc : d)
      for (size_t w = 0; w < 4; ++w) {
        const uint64_t v = rng.next();
        for (int b = 0; b < 8; ++b) desc[w * 8 + b] = static_cast<uint8_t>(v >> (8 * b));
      }
    strataslam::BowConfig cfg;
    cfg.branching = 10;
    cfg.levels = 4;
    return std::make_shared<const strataslam::BowVocabulary>(
        strataslam::BowVocabulary::train(d, cfg));
  }();
  return vocab;
}

std::vector<TimedPose> ground_truth(const Simulator& sim, double step) {
  std::vector<TimedPose> gt;
  const double T = sim.trajectory().duration();
  for (double t = 0; t <= T; t += step)
    gt.push_back({sim.stamp_at(t), sim.trajectory().pose_at(t)});
  return gt;
}

ScenarioSpec make_scenario(const std::string& id, uint64_t seed,
                           const ScenarioVariation& variation) {
  ScenarioSpec s;
  s.id = id;
  s.slam = base_config();
  s.sim.seed = seed;
  s.sim.camera = false;
  s.sim.lidar = false;
  s.sim.imu = false;
  TrajectoryConfig tc;
  tc.seed = seed;
  if (variation.walk_speed) tc.walk_speed = *variation.walk_speed;
  if (variation.stops) std::tie(tc.stop_every_m, tc.stop_s) = *variation.stops;

  BuildingConfig bc;
  bc.seed = seed;
  if (variation.floor_height) bc.floor_height = *variation.floor_height;

  if (id == "S01") {
    s.description = "One floor, closed loop, RGB-D camera";
    bc.num_floors = 1;
    bc.with_stairs = bc.with_elevator = false;
    s.building = std::make_shared<Building>(bc);
    TrajectoryBuilder tb(*s.building, tc, 0, {3, 3}, 0.0);
    tb.walk({{29, 3}, {29, 19}, {3, 19}, {3, 3}, {16, 3}});
    s.trajectory = share(tb.build());
    enable_camera(s);
  } else if (id == "S02") {
    s.description = "One floor, closed loop, LiDAR";
    bc.num_floors = 1;
    bc.with_stairs = bc.with_elevator = false;
    s.building = std::make_shared<Building>(bc);
    TrajectoryBuilder tb(*s.building, tc, 0, {3, 3}, 0.0);
    tb.walk({{29, 3}, {29, 19}, {3, 19}, {3, 3}, {16, 3}});
    s.trajectory = share(tb.build());
    s.sim.lidar = true;
    s.slam.sensors.lidar.enabled = true;
  } else if (id == "S03") {
    s.description = "Two identical floors, stairs, camera, no IMU";
    bc.num_floors = 2;
    bc.identical_floors = true;
    bc.with_elevator = false;
    s.building = std::make_shared<Building>(bc);
    TrajectoryBuilder tb(*s.building, tc, 0, {3, 3}, 0.0);
    tb.walk({{29, 3}, {29, 19}, {3, 19}, {3, 3}, {11.0, 3}, {11.0, 0.8}}).stairs(0, true);
    // Same ring on floor 1 (identical geometry and texture), starting from the stair exit.
    tb.walk({{13.2, 3}, {29, 3}, {29, 19}, {3, 19}, {3, 3}, {13.2, 3}});
    s.trajectory = share(tb.build());
    enable_camera(s);
  } else if (id == "S16" || id == "S17") {
    s.description = id == "S16" ? "Two identical floors, ramp, the same ring walked on both, camera"
                                : "S16 with a gentle ramp (2.9 degrees, 30 m flights)";
    bc.num_floors = 2;
    bc.identical_floors = true;
    bc.with_ramp = true;
    if (id == "S17") bc.ramp_length = 30.0;
    bc.with_stairs = bc.with_elevator = false;
    s.building = std::make_shared<Building>(bc);
    TrajectoryBuilder tb(*s.building, tc, 0, {3, 3}, 0.0);
    tb.walk({{29, 3}, {29, 19}, {3, 19}, {3, 3}, {29, 3}, {29, 9.1}}).ramp(0, true);
    // Same ring on floor 1 (identical geometry and texture), from the ramp's exit.
    tb.walk({{29, 12}, {29, 19}, {3, 19}, {3, 3}, {29, 3}, {29, 10}});
    s.trajectory = share(tb.build());
    enable_camera(s);
  } else if (id == "S08") {
    s.description = "Ramp between floors, camera";
    bc.num_floors = 2;
    bc.with_ramp = true;
    bc.with_stairs = bc.with_elevator = false;
    s.building = std::make_shared<Building>(bc);
    TrajectoryBuilder tb(*s.building, tc, 0, {3, 3}, 0.0);
    tb.walk({{29, 3}, {29, 9.1}}).ramp(0, true).walk({{29, 12}, {29, 19}, {3, 19}, {3, 12}});
    s.trajectory = share(tb.build());
    enable_camera(s);
  } else if (id == "S13") {
    s.description = "Gentle ramp (2.9 degrees, 30 m flights) between floors, camera";
    bc.num_floors = 2;
    bc.with_ramp = true;
    bc.ramp_length = 30.0;
    bc.with_stairs = bc.with_elevator = false;
    s.building = std::make_shared<Building>(bc);
    TrajectoryBuilder tb(*s.building, tc, 0, {3, 3}, 0.0);
    tb.walk({{29, 3}, {29, 9.1}}).ramp(0, true).walk({{29, 12}, {29, 19}, {3, 19}, {3, 12}});
    s.trajectory = share(tb.build());
    enable_camera(s);
  } else if (id == "S10") {
    s.description = "One floor, closed loop, camera + LiDAR combined";
    bc.num_floors = 1;
    bc.with_stairs = bc.with_elevator = false;
    s.building = std::make_shared<Building>(bc);
    TrajectoryBuilder tb(*s.building, tc, 0, {3, 3}, 0.0);
    tb.walk({{29, 3}, {29, 19}, {3, 19}, {3, 3}, {16, 3}});
    s.trajectory = share(tb.build());
    enable_camera(s);
    s.sim.lidar = true;
    s.slam.sensors.lidar.enabled = true;
  } else if (id == "S07") {
    s.description =
        "Elevator without IMU or barometer, camera; floors differ in appearance; anchors + floor "
        "height prior";
    bc.num_floors = 2;
    bc.identical_floors = variation.identical_floors;
    bc.with_stairs = false;
    s.building = std::make_shared<Building>(bc);
    TrajectoryBuilder tb(*s.building, tc, 0, {3, 3}, 0.0);
    tb.walk({{29, 3}, {29, 19}, {3, 19}, {3, 3}, {21.6, 3}});
    tb.walk_facing({{21.6, 0.5}, {21.6, -1.1}}, M_PI / 2).elevator(0, 1);
    tb.walk({{21.6, 0.5}, {21.6, 3}, {29, 3}, {29, 19}, {3, 19}, {3, 3}, {21.6, 3}});
    s.trajectory = share(tb.build());
    enable_camera(s);
    s.slam.multifloor.tracking_loss_timeout = 1.5;
    s.run_fusion = true;
  } else if (id == "S11") {
    s.description =
        "Three identical floors, stairs then elevator, camera + LiDAR + IMU, full pipeline with "
        "fusion";
    bc.num_floors = 3;
    bc.identical_floors = true;
    s.building = std::make_shared<Building>(bc);
    TrajectoryBuilder tb(*s.building, tc, 0, {3, 3}, 0.0);
    tb.walk({{29, 3}, {29, 19}, {3, 19}, {3, 3}, {11.0, 3}, {11.0, 0.8}}).stairs(0, true);
    tb.walk({{13.2, 3}, {29, 3}, {29, 19}, {3, 19}, {3, 3}, {21.6, 3}});
    tb.set_cabin_level(1);
    tb.walk_facing({{21.6, 0.5}, {21.6, -1.1}}, M_PI / 2).elevator(1, 2);
    tb.walk({{21.6, 0.5}, {21.6, 3}, {29, 3}, {29, 19}, {3, 19}, {3, 3}, {21.6, 3}});
    s.trajectory = share(tb.build());
    enable_camera(s);
    enable_imu(s);
    s.sim.lidar = true;
    s.sim.lidar_beams = 32;  // a 16-beam sensor loses height in the stairwell (ADR-0015)
    s.slam.sensors.lidar.enabled = true;
    s.run_fusion = true;
  } else if (id == "S12" || id == "S14") {
    s.description =
        id == "S12" ? "One floor, 1 s camera blackout mid-floor"
                    : "S12 with wheel odometry: the blackout is carried through, no new session";
    bc.num_floors = 1;
    bc.with_stairs = bc.with_elevator = false;
    s.building = std::make_shared<Building>(bc);
    TrajectoryBuilder tb(*s.building, tc, 0, {3, 3}, 0.0);
    tb.walk({{29, 3}, {29, 19}, {3, 19}, {3, 3}, {16, 3}});
    s.trajectory = share(tb.build());
    enable_camera(s);
    s.sim.camera_blackouts = {{30.0, 31.0}};
    s.slam.multifloor.tracking_loss_timeout = 0.5;
    if (id == "S14") {
      s.sim.external_odom = true;
      s.slam.sensors.external_odometry.enabled = true;
      s.slam.sensors.external_odometry.topic = "/odom";
    }
  } else if (id == "S05" || id == "S06") {
    s.description = id == "S05" ? "Two identical floors, elevator, camera + barometer"
                                : "Two identical floors, elevator, camera + IMU";
    bc.num_floors = 2;
    bc.identical_floors = true;
    bc.with_stairs = false;
    s.building = std::make_shared<Building>(bc);
    TrajectoryBuilder tb(*s.building, tc, 0, {3, 3}, 0.0);
    // The robot backs into the cabin (facing the lobby) and walks out forwards: no turn inside the
    // cabin, where the door opening replaces the whole view anyway.
    tb.walk({{29, 3}, {29, 19}, {3, 19}, {3, 3}, {21.6, 3}});
    tb.walk_facing({{21.6, 0.5}, {21.6, -1.1}}, M_PI / 2).elevator(0, 1);
    tb.walk({{21.6, 0.5}, {21.6, 3}, {29, 3}, {29, 19}, {3, 19}, {3, 3}, {21.6, 3}});
    s.trajectory = share(tb.build());
    enable_camera(s);
    if (id == "S05")
      enable_baro(s);
    else
      enable_imu(s);
  } else if (id == "S15") {
    s.description =
        "Four identical floors, up three by elevator (IMU), back down the stairs to where the walk "
        "began, camera + LiDAR + IMU";
    bc.num_floors = 4;
    bc.identical_floors = true;
    s.building = std::make_shared<Building>(bc);
    TrajectoryBuilder tb(*s.building, tc, 0, {3, 3}, 0.0);
    tb.walk({{29, 3}, {29, 19}, {3, 19}, {3, 3}, {21.6, 3}});
    tb.walk_facing({{21.6, 0.5}, {21.6, -1.1}}, M_PI / 2).elevator(0, 3);
    tb.walk({{21.6, 0.5}, {21.6, 3}, {13.2, 3}, {13.2, 0.8}}).stairs(2, false);
    for (int level = 1; level >= 0; --level)
      tb.walk({{11.0, 3}, {13.2, 3}, {13.2, 0.8}}).stairs(level, false);
    tb.walk({{11.0, 3}, {3, 3}, {3, 19}, {29, 19}, {29, 3}});
    s.trajectory = share(tb.build());
    enable_camera(s);
    enable_imu(s);
    s.sim.lidar = true;
    s.sim.lidar_beams = 32;
    s.slam.sensors.lidar.enabled = true;
  } else if (id == "S09") {
    s.description = "Vertical flight through the atrium, camera + IMU, aerial platform";
    bc.num_floors = 3;
    bc.with_atrium = true;
    bc.with_stairs = bc.with_elevator = false;
    s.building = std::make_shared<Building>(bc);
    tc.wobble_deg = 0.3;
    TrajectoryBuilder tb(*s.building, tc, 0, {16, 11}, 0.0);
    tb.fly_to_level(0, 1.5).hold(3.0).fly_to_level(2, 1.5, 0.25).hold(6.0);
    s.trajectory = share(tb.build());
    enable_camera(s);
    enable_imu(s);
    s.slam.robot.platform = strataslam::Platform::Aerial;
    s.slam.multifloor.floor_height_prior = 3.0;
  } else {
    throw std::invalid_argument("unknown scenario " + id);
  }
  return s;
}

namespace {
class StderrLogger final : public strataslam::Logger {
 public:
  void log(strataslam::LogLevel level, const std::string& m) override {
    static const char* names[] = {"debug", "info", "warn", "error"};
    std::cerr << "[" << names[static_cast<int>(level)] << "] " << m << std::endl;
  }
};

/// Keeps the warnings and errors for the result, and passes everything on.
class WarningsLogger final : public strataslam::Logger {
 public:
  explicit WarningsLogger(std::shared_ptr<strataslam::Logger> next) : next_(std::move(next)) {}
  void log(strataslam::LogLevel level, const std::string& m) override {
    if (level >= strataslam::LogLevel::Warn) warnings.push_back(m);
    next_->log(level, m);
  }
  std::vector<std::string> warnings;

 private:
  std::shared_ptr<strataslam::Logger> next_;
};
}  // namespace

namespace {
/// Physical level a floor map was built on: the true level most of its keyframes were on.
std::optional<int> level_of_floor(const strataslam::FloorData& f, const Simulator& sim) {
  std::map<int, int> votes;
  for (const auto& k : f.keyframes) {
    const int t = sim.true_floor(k.stamp_ns);
    if (t >= 0) ++votes[t];
  }
  std::optional<int> level;
  int best = -1;
  for (const auto& [lv, n] : votes)
    if (n > best) {
      best = n;
      level = lv;
    }
  return level;
}

/// Pose4 placing a floor frame in the building: 4-DoF alignment of the floor's estimated keyframes
/// to the ground-truth positions (independent of the odometry error at the keyframe that defines
/// the frame's origin). Only the keyframes that were really on the floor's level enter (ADR-0034):
/// a keyframe recorded in an elevator cabin or on a stair is a labelling error, which
/// floor_accuracy and the collapse rate measure; in the reference placement it would drag the
/// height (an unobservable elevator ride leaves keyframes metres away from the level in the arrival
/// floor).
strataslam::Pose4 floor_frame_in_building(const strataslam::FloorData& f, const Simulator& sim) {
  const auto level = level_of_floor(f, sim);
  std::vector<Eigen::Vector3d> p, q;
  std::vector<double> dyaw;  // heading of each keyframe in the building minus in the floor frame
  const auto collect = [&](bool on_level_only) {
    p.clear();
    q.clear();
    dyaw.clear();
    for (const auto& k : f.keyframes) {
      if (on_level_only && level && sim.true_floor(k.stamp_ns) != *level) continue;
      const gtsam::Pose3 gt = sim.gt_pose(k.stamp_ns);
      p.push_back(k.t);
      q.push_back(gt.translation());
      dyaw.push_back(gt.rotation().yaw() - gtsam::Rot3(k.q).yaw());
    }
  };
  collect(true);
  if (p.size() < 3) collect(false);  // too few on the level: every keyframe
  // Keyframes that stand within a metre of each other (a flight straight up an atrium) do not fix
  // the frame's heading by their positions: their headings do.
  Eigen::Vector2d c = Eigen::Vector2d::Zero();
  for (const auto& v : p) c += v.head<2>() / static_cast<double>(p.size());
  double spread = 0;
  for (const auto& v : p) spread = std::max(spread, (v.head<2>() - c).norm());
  if (spread >= 1.0 || p.empty()) return strataslam::eval::align_4dof(p, q);
  double sx = 0, sy = 0;
  for (double a : dyaw) {
    sx += std::cos(a);
    sy += std::sin(a);
  }
  const double yaw = std::atan2(sy, sx);
  const strataslam::Pose4 R(yaw, Eigen::Vector3d::Zero());
  Eigen::Vector3d t = Eigen::Vector3d::Zero();
  for (size_t i = 0; i < p.size(); ++i) t += (q[i] - R.act(p[i])) / static_cast<double>(p.size());
  return strataslam::Pose4(yaw, t);
}
}  // namespace

std::vector<strataslam::AnchorSet> make_anchors(const Simulator& sim, const ScenarioResult& r,
                                                uint64_t seed, double sigma, AnchorChoice choice,
                                                double max_view) {
  const double H = sim.building().config().floor_height;
  // The physical level of each floor map: the user knows on which floor of the building they
  // mapped.
  std::map<strataslam::FloorId, int> level_of;
  for (const auto& f : r.map.floors)
    if (const auto lv = level_of_floor(f, sim)) level_of[f.metadata.id] = *lv;
  // Where corner `c` (level-0 coordinates) appears in floor f's map, or nothing if no keyframe of f
  // saw it.
  const auto mark_in = [&](const strataslam::FloorData& f,
                           const Eigen::Vector3d& c) -> std::optional<Eigen::Vector3d> {
    if (!level_of.count(f.metadata.id)) return std::nullopt;
    const int level = level_of.at(f.metadata.id);
    const Eigen::Vector3d world = c + Eigen::Vector3d(0, 0, level * H);
    const strataslam::KeyframeRecord* best = nullptr;
    double best_d = max_view;
    for (const auto& k : f.keyframes) {
      if (sim.true_floor(k.stamp_ns) != level) continue;
      const double d = (sim.gt_pose(k.stamp_ns).translation() - world).head<2>().norm();
      if (d < best_d) {
        best_d = d;
        best = &k;
      }
    }
    if (!best) return std::nullopt;
    const gtsam::Pose3 T_est(gtsam::Rot3(best->q), best->t);
    return T_est.transformFrom(sim.gt_pose(best->stamp_ns).transformTo(world));
  };
  std::vector<strataslam::AnchorSet> sets;
  const auto build = [&](const std::string& name, const std::vector<Eigen::Vector3d>& corners,
                         uint64_t salt) {
    strataslam::AnchorSet set;
    set.name = name;
    set.use_z = false;
    set.sigma = sigma;
    Rng rng(seed ^ salt);
    for (const auto& c : corners) {
      std::map<strataslam::FloorId, Eigen::Vector3d> marks;
      for (const auto& f : r.map.floors)
        if (const auto m = mark_in(f, c)) marks[f.metadata.id] = *m;
      if (marks.size() != r.map.floors.size())
        continue;  // a correspondence needs the corner on every floor
      for (const auto& [fid, m] : marks)
        set.points[fid].push_back(
            m + sigma * Eigen::Vector3d(rng.normal(), rng.normal(), rng.normal()));
    }
    if (!set.points.empty()) sets.push_back(set);
  };
  const auto& a = sim.building().anchors();
  if (choice.elevator) {
    std::vector<Eigen::Vector3d> corners = a.elevator_door_corners;
    corners.insert(corners.end(), a.elevator_shaft_corners.begin(), a.elevator_shaft_corners.end());
    build("elevator_shaft", corners, 0xA7C4);
  }
  if (choice.stairs) build("stair_shaft", a.stair_shaft_corners, 0x57A1);
  if (choice.building) build("building_corners", a.building_corners, 0xB01D);
  return sets;
}

FusedMetrics evaluate_placement(const Simulator& sim, const ScenarioResult& r,
                                const std::map<strataslam::FloorId, strataslam::Pose4>& placed) {
  FusedMetrics m;
  if (r.map.floors.empty()) return m;
  strataslam::FloorId root = r.map.floors.front().metadata.id;
  for (const auto& f : r.map.floors) root = std::min(root, f.metadata.id);
  std::map<strataslam::FloorId, strataslam::Pose4> truth;
  std::map<strataslam::FloorId, strataslam::Pose4> in_bldg;
  for (const auto& f : r.map.floors) in_bldg[f.metadata.id] = floor_frame_in_building(f, sim);
  const strataslam::Pose4 root_in_bldg = in_bldg.at(root);
  for (const auto& [id, X] : in_bldg) truth[id] = root_in_bldg.inverse() * X;
  // The estimate relative to the same root floor as the truth: a live map's placements are in the
  // frame of its lowest floor, a fused map's in its floor 0's.
  std::map<strataslam::FloorId, strataslam::Pose4> est;
  const auto root_placed = placed.find(root);
  if (root_placed == placed.end()) return m;
  for (const auto& [id, X] : placed) est[id] = root_placed->second.inverse() * X;
  m.transform_error = strataslam::eval::fusion_errors(est, truth);
  for (const auto& [id, e] : m.transform_error) {
    if (id == root) continue;
    m.worst_translation = std::max(m.worst_translation, e.trans_m);
    m.worst_rotation_deg = std::max(m.worst_rotation_deg, e.rot_deg);
  }
  // Height: z of every floor's keyframes in the map frame against the ground truth (relative to the
  // ground-truth height of the root floor's first keyframe).
  double z0 = 0;
  for (const auto& f : r.map.floors) {
    if (f.metadata.id != root || f.keyframes.empty()) continue;
    z0 = sim.gt_pose(f.keyframes.front().stamp_ns).z();
  }
  for (const auto& f : r.map.floors) {
    const auto it = est.find(f.metadata.id);
    if (it == est.end() || f.keyframes.empty()) continue;
    const auto level =
        level_of_floor(f, sim);  // same keyframe selection as floor_frame_in_building
    double est_z = 0, tru = 0;
    size_t n = 0;
    for (const auto& k : f.keyframes) {
      if (level && sim.true_floor(k.stamp_ns) != *level) continue;
      est_z += it->second.act(k.t).z();
      tru += sim.gt_pose(k.stamp_ns).z() - z0;
      ++n;
    }
    if (n == 0) continue;
    const double e = std::abs(est_z - tru) / n;
    m.height_error[f.metadata.id] = e;
    m.worst_height = std::max(m.worst_height, e);
  }
  return m;
}

FusedMetrics evaluate_fusion(const ScenarioSpec& spec, const Simulator& sim,
                             const ScenarioResult& r, const strataslam::FusionResult& fu) {
  (void)spec;
  return evaluate_placement(sim, r, fu.floor_to_map);
}

/// Where the node would publish the floors when the run ends, against the truth (audit C-13).
static FusedMetrics evaluate_published_placement(const Simulator& sim, const ScenarioResult& r) {
  std::map<strataslam::FloorId, strataslam::Pose4> placed;
  for (const auto& [f, T] : r.published_placement)
    placed[f] = strataslam::Pose4(T.rotation().yaw(), T.translation());
  return evaluate_placement(sim, r, placed);
}

FusedMetrics evaluate_live_placement(const Simulator& sim, const ScenarioResult& r) {
  std::map<strataslam::FloorId, strataslam::Pose4> placed;
  for (const auto& f : r.map.floors)
    if (f.metadata.placement && f.metadata.placed) {  // not placed: where the odometry left it
      const Eigen::Vector4d& v = *f.metadata.placement;
      placed[f.metadata.id] = strataslam::Pose4(v(0), v.tail<3>());
    }
  return evaluate_placement(sim, r, placed);
}

namespace {

/// Minimum fraction of the keyframes taken on a floor that must end in the map for the ATE to
/// count.
constexpr double kMinMapCoverage = 0.90;
/// A loop whose measured relative pose is this far from the true one is false. A right loop is a
/// registration of two views of one place: the worst over 10 seeds of every scenario was 0.54 m and
/// 4.3 deg (a camera's loop, S05/S06), the LiDAR's a few centimetres. A metre or ten degrees off is
/// a registration in the wrong place (an alias, a symmetric solution), whatever floor label its
/// ends carry.
constexpr double kFalseLoopM = 1.0;
constexpr double kFalseLoopDeg = 10.0;
/// Bounds on where the live map places each floor against the building (ADR-0099). Over 20 seeds of
/// every multi-floor scenario the right placements turned by 0.6 +- 0.5 deg (worst 3.0 deg, S06)
/// and the wrong ones by 89 deg or more; the misplacements the audit showed passing were metres,
/// tens of degrees or a whole level. Half a metre is a sixth of a storey: no level is mistaken
/// within it.
constexpr double kPlacementM = 1.0;
constexpr double kPlacementDeg = 5.0;
constexpr double kPlacementHeightM = 0.5;
/// Minimum fraction of the keyframes on the floor they were taken on, in every scenario: 1.0 in all
/// 320 runs of 1.4.1 (re-audit TEST-03: only S09 was held to it).
constexpr double kMinFloorAccuracy = 0.95;

/// Bounds on each floor laid on the building, and on the jumps of the robot's published pose (audit
/// F0-3, F0-4): a map leaning 20 deg, its keyframes turned round or strewn 5 m, passed. The worst
/// of three seeds of every scenario was 1.3 deg, 1.3 deg, 0.21 m and 3 deg. A camera measures a
/// ramp or stairs to 0.28 m; any other floor, to 0.10.
constexpr double kTiltDeg = 3.0;
constexpr double kAttitudeDeg = 4.0;
constexpr double kHeightWithinM = 0.25, kHeightOfClimbM = 0.45;
constexpr double kCloudOffM = 0.35;
constexpr double kJumpYawDeg = 10.0;

/// A named value of a scenario report; throws if the name is missing (never read values by
/// position).
double report_value(const strataslam::eval::Report& report, const std::string& name) {
  for (const auto& [key, value] : report.values)
    if (key == name) return value;
  throw std::logic_error("scenario report has no value '" + name + "'");
}

double p95(std::vector<double> v) {
  if (v.empty()) return 0.0;
  const auto at = v.begin() + static_cast<std::ptrdiff_t>(0.95 * (v.size() - 1));
  std::nth_element(v.begin(), at, v.end());
  return *at;
}

/// How far a point is from the surface of the building nearest to it.
double off_surface(const Building& building, const Eigen::Vector3d& p) {
  double best = std::numeric_limits<double>::infinity();
  for (const auto& b : building.boxes()) {
    if (b.dynamic || b.door) continue;
    const Eigen::Vector3d out = (b.R.transpose() * (p - b.center)).cwiseAbs() - b.half;
    const double most = out.maxCoeff();
    best = std::min(best, most > 0 ? out.cwiseMax(0.0).norm() : -most);
  }
  return best;
}

/// Shared measurements of a finished run, used by the acceptance criteria and reported.
struct Measures {
  double collapse = 0, pooled_ate = 0, worst_floor_ate = 0, worst_height_err = 0;
  double floor_accuracy = 1, floor_accuracy_all = 1;
  double map_coverage =
      1;  ///< keyframes on a floor (not mid-climb) that ended in the map / all such keyframes
  /// Of the way walked on a floor, what has a keyframe of the map on that floor near it: a run that
  /// stops making keyframes keeps `map_coverage` at 1 (re-audit MULTI-14).
  double route_coverage = 1;
  /// Each floor laid on the building by a heading and a place (gravity gives the rest): how its
  /// keyframes lean, how they are turned, how high they are, and how far its clouds are from the
  /// building's surfaces. The ATE's alignment turns a tilted floor upright, and sees no attitude
  /// (audit F0-4). The 95th centile of each.
  double tilt_deg = 0, attitude_deg = 0, height_m = 0, cloud_m = 0;
  size_t inter_session_loops = 0;
  /// Loops whose measured relative pose is far from the true one (by geometry, not by floor label):
  /// a false loop within a floor, which the collapse rate (labels only) does not see.
  size_t false_loops = 0;
  double worst_loop_error_m = 0, worst_loop_error_deg = 0;
  /// How the live map places its floors against the truth (each floor's frame in the building,
  /// relative to the root floor): what a per-floor ATE, aligned floor by floor, cannot see.
  FusedMetrics placement;
  FusedMetrics published;  ///< where the node would publish the floors at the end (audit C-13)
  /// The floors the run did not place (ADR-0168) as `strataslam fuse` places them, without
  /// anchors: by their structure about the blind point, or not at all (ADR-0170).
  FusedMetrics unplaced_fused;
  size_t unplaced = 0, unplaced_fused_placed = 0;
  /// The floors whose live place is known only to more than kPlacementM (reached across a walk
  /// the odometry did not see, re-audit C4) as `strataslam fuse` places them (ADR-0171).
  FusedMetrics gap_fused;
  size_t gap_floors = 0;
  size_t true_levels = 0;   ///< levels the trajectory stands on (not mid-climb)
  size_t true_changes = 0;  ///< times it goes from one to another
};

/// Feeds the simulated sensor stream, in time order, into a SlamSystem.
ScenarioResult run_slam(const ScenarioSpec& spec, const Simulator& sim) {
  std::shared_ptr<strataslam::Logger> logger = std::make_shared<strataslam::NullLogger>();
  if (std::getenv("STRATASLAM_VERBOSE") || strataslam::any_debug_channel())
    logger = std::make_shared<StderrLogger>();
  const auto warnings = std::make_shared<WarningsLogger>(logger);
  strataslam::SlamSystem slam(spec.slam, spec.sim.told_extrinsics(), spec.tuning, warnings);
  if (spec.load_map) {
    if (const auto loaded = slam.load_map(*spec.load_map, spec.start_floor, spec.localize_only);
        !loaded)
      throw std::runtime_error("load_map: " + loaded.error().message);
  }
  // Seconds of the trajectory, as the sensors' stamps count them.
  const auto start_at = spec.sim.start_stamp_ns + static_cast<int64_t>(spec.start_at_s * 1e9);
  const auto stop_at =
      spec.stop_at_s > 0 ? spec.sim.start_stamp_ns + static_cast<int64_t>(spec.stop_at_s * 1e9) : 0;
  using T = SensorEvent::Type;
  const auto save_every = static_cast<int64_t>(spec.save_every_s * 1e9);
  std::optional<int64_t> last_save;
  size_t saves = 0;
  // The robot as the node publishes it after each frame (ADR-0137): the floor it is drawn on is the
  // robot's, or the last one it stood on while a transition is open.
  strataslam::LiveFloorPlacement placement;
  placement.set_loaded(slam.loaded_placement());
  strataslam::OutputContinuity continuity;
  int output_floor = 0;
  size_t fused_version = 0;
  std::vector<std::pair<int64_t, gtsam::Pose3>> live_poses;
  double turned_deg = 0;
  std::optional<gtsam::Pose3> held;  // the odometry's pose, and since when
  int64_t held_since = 0;
  size_t restarts = 0;
  const auto true_yaw = [&](int64_t stamp) {
    return sim.trajectory()
        .pose_at(1e-9 * static_cast<double>(stamp - sim.stamp_at(0.0)))
        .rotation()
        .yaw();
  };
  const auto note_turn = [&](int64_t stamp, const gtsam::Pose3& pose) {
    const bool restarted = slam.odometry_restarts() != restarts;
    if (!continuity.jumps().empty() && continuity.jumps().back().stamp == stamp &&
        continuity.jumps().back().from_floor == continuity.jumps().back().to_floor) {
      const double turned =
          restarted && held
              ? std::abs(std::remainder(true_yaw(stamp) - true_yaw(held_since), 2.0 * M_PI))
              : 0.0;
      const double yaw = continuity.jumps().back().yaw_deg;
      turned_deg = std::max(turned_deg, std::min(yaw, std::abs(yaw - turned * 180.0 / M_PI)));
    }
    if (!held || !held->equals(pose, 1e-9)) held = pose, held_since = stamp;
    restarts = slam.odometry_restarts();
  };
  const auto output = [&](int64_t stamp) {
    // On a loaded map nothing is published before the run is placed on it: its odometry is not in
    // the map's frame until then (ADR-0192).
    if (spec.load_map && !slam.first_localized()) return;
    const auto pose = slam.current_pose_odom();
    const auto st = slam.floor_status();
    if (const auto fo = slam.floor_from_odom()) {
      const int cur = std::max(0, st.floor < 0 ? output_floor : static_cast<int>(st.floor));
      placement.update(cur, *fo, [&] { return slam.floor_anchor_from_odom(); });
      if (const auto online = slam.online_placement(); online.version != fused_version) {
        placement.set_fused(online.map_from_floor);
        fused_version = online.version;
      }
      if (pose) {
        continuity.add(stamp, cur, placement.map_from_odom(cur), *pose, slam.odometry_restarts());
        note_turn(stamp, *pose);
      }
      if (const auto mo = placement.map_from_odom(cur); pose && mo && st.localized)
        live_poses.emplace_back(stamp, *mo * *pose);
    }
    if (st.floor >= 0) output_floor = st.floor;
  };
  strataslam::CameraRig rig(spec.sim.extra_cameras.size());
  for (const auto& ev : sim.events()) {
    if (ev.stamp < start_at) continue;
    if (stop_at > 0 && ev.stamp > stop_at) break;
    if (save_every > 0) {
      if (!last_save) last_save = ev.stamp;
      if (ev.stamp - *last_save >= save_every) {
        slam.snapshot();
        ++saves;
        last_save = ev.stamp;
      }
    }
    switch (ev.type) {
      case T::Imu:
        slam.add_imu(sim.imu(ev.index));
        break;
      case T::Baro:
        slam.add_baro(sim.baro(ev.index));
        break;
      case T::Odom:
        slam.add_odom(sim.odom(ev.index));
        break;
      case T::Rgbd:
        if (spec.sim.extra_cameras.empty()) {
          slam.add_rgbd(sim.rgbd(ev.index));
          output(ev.stamp);
        } else {
          for (const auto& f : rig.add(ev.camera, std::make_shared<const strataslam::RgbdFrame>(
                                                      sim.rgbd(ev.index, ev.camera)))) {
            slam.add_rig(f);
            output(f.stamp());
          }
        }
        break;
      case T::Lidar: {
        const auto scan = sim.lidar(ev.index);  // comes at its sweep's end, stamped at its start
        slam.add_lidar(scan);
        output(scan.stamp);
        break;
      }
    }
  }
  ScenarioResult r;
  r.live_poses = std::move(live_poses);
  r.first_localized = slam.first_localized();
  {
    size_t loaded = 0;
    if (spec.load_map)
      for (const auto& f : spec.load_map->floors) loaded += f.keyframes.size();
    r.keyframes_added = slam.keyframes().size() - std::min(loaded, slam.keyframes().size());
  }
  r.saves = saves;
  r.output = continuity.stats();
  r.output_turned_deg = turned_deg;
  r.published_placement = placement.map_from_floor();
  // A simulated run has no profile file: profile.yaml says where its configuration comes from
  // (audit A6-04: it was empty).
  r.map = slam.finalize(
      "# generated by the simulator: scenario " + spec.id + ", seed " +
      std::to_string(spec.sim.seed) +
      "; the configuration is the scenario's (strataslam_sim/src/scenarios.cpp, make_scenario)\n");
  r.keyframes = slam.keyframes();
  r.loops = slam.loops();
  r.transitions = slam.transitions();

  r.cross_floor_candidates = slam.cross_floor_candidates_seen();
  r.warnings = std::move(warnings->warnings);
  return r;
}

FusedMetrics worst_over(const FusedMetrics& m, const std::set<strataslam::FloorId>& floors);
std::map<strataslam::FloorId, double> placement_bounds(const ScenarioResult& r);

Measures measure(const ScenarioSpec& spec, const Simulator& sim, const ScenarioResult& r) {
  Measures m;
  const auto gt = ground_truth(sim);
  std::map<strataslam::KeyframeId, int> true_floor_of;  // ground-truth floor of every keyframe
  std::map<strataslam::KeyframeId, strataslam::SessionId> session_of;
  for (const auto& k : r.keyframes) {
    true_floor_of[k.id] = sim.true_floor(k.stamp);
    session_of[k.id] = k.session;
  }
  std::vector<strataslam::eval::LoopRecord> loop_records;
  for (const auto& l : r.loops) {
    loop_records.push_back({l.from, l.to, true_floor_of[l.from], true_floor_of[l.to]});
    if (session_of[l.from] != session_of[l.to]) ++m.inter_session_loops;
  }
  m.collapse = strataslam::eval::collapse_rate(loop_records);
  {
    std::map<strataslam::KeyframeId, strataslam::Timestamp> stamp_of;
    for (const auto& k : r.keyframes) stamp_of[k.id] = k.stamp;
    for (const auto& l : r.loops) {
      const auto a = stamp_of.find(l.from), b = stamp_of.find(l.to);
      if (a == stamp_of.end() || b == stamp_of.end()) continue;
      const gtsam::Pose3 truth = sim.gt_pose(a->second).between(sim.gt_pose(b->second));
      const gtsam::Pose3 err = truth.between(l.T_from_to);
      const double et = err.translation().norm();
      const double er = gtsam::Rot3::Logmap(err.rotation()).norm() * 180.0 / M_PI;
      m.worst_loop_error_m = std::max(m.worst_loop_error_m, et);
      m.worst_loop_error_deg = std::max(m.worst_loop_error_deg, er);
      if (et > kFalseLoopM || er > kFalseLoopDeg) ++m.false_loops;
    }
  }
  m.placement = evaluate_live_placement(sim, r);
  m.published = evaluate_published_placement(sim, r);
  {
    std::set<strataslam::FloorId> not_placed;
    strataslam::FloorId root = r.map.floors.empty() ? 0 : r.map.floors.front().metadata.id;
    for (const auto& f : r.map.floors) {
      root = std::min(root, f.metadata.id);
      if (!f.metadata.placed) not_placed.insert(f.metadata.id);
    }
    m.unplaced = not_placed.size();
    std::set<strataslam::FloorId> gap;
    for (const auto& [f, bound] : placement_bounds(r))
      if (bound > kPlacementM) gap.insert(f);
    m.gap_floors = gap.size();
    strataslam::FusionOptions fo;
    fo.floor_height_prior = spec.slam.multifloor.floor_height_prior;
    if (!not_placed.empty() || !gap.empty())
      if (const auto fused = strataslam::fuse(r.map, fo); fused.ok()) {
        std::map<strataslam::FloorId, strataslam::Pose4> placed;
        std::set<strataslam::FloorId> judged{root}, gap_judged{root};
        for (const auto& [f, X] : fused.value().floor_to_map)
          if (!fused.value().unplaced.count(f)) {
            placed[f] = X;
            if (not_placed.count(f)) judged.insert(f);
          }
        for (strataslam::FloorId f : gap) gap_judged.insert(f);
        const FusedMetrics fused_err = evaluate_placement(sim, r, placed);
        m.unplaced_fused_placed = judged.size() - 1;
        m.unplaced_fused = worst_over(fused_err, judged);
        m.gap_fused = worst_over(fused_err, gap_judged);
      }
  }
  {
    std::set<int> levels;
    int last = -1;
    // Those stood on while the sensors were fed: a run that starts late (a start that moves, a map
    // continued) or stops early is judged on what it saw (G0-4).
    for (const auto& smp : spec.trajectory->samples())
      if (smp.true_floor >= 0 && smp.t >= spec.start_at_s &&
          (spec.stop_at_s <= 0 || smp.t <= spec.stop_at_s)) {
        levels.insert(smp.true_floor);
        m.true_changes += last >= 0 && smp.true_floor != last;
        last = smp.true_floor;
      }
    m.true_levels = levels.size();
  }

  // Per-floor ATE (each floor aligned on its own), pooled over keyframes.
  double sum_sq = 0;
  size_t n_all = 0;
  for (const auto& f : r.map.floors) {
    std::vector<TimedPose> est;
    for (const auto& k : f.keyframes)
      est.push_back({k.stamp_ns, gtsam::Pose3(gtsam::Rot3(k.q.toRotationMatrix()), k.t)});
    std::sort(est.begin(), est.end(),
              [](const TimedPose& a, const TimedPose& b) { return a.stamp < b.stamp; });
    const auto a = strataslam::eval::ate(est, gt, AlignMode::SE3);
    sum_sq += a.rmse * a.rmse * a.n;
    n_all += a.n;
    m.worst_floor_ate = std::max(m.worst_floor_ate, a.rmse);
  }
  m.pooled_ate = n_all ? std::sqrt(sum_sq / n_all) : 0.0;

  {
    std::vector<double> tilt, attitude, height, cloud;
    for (const auto& f : r.map.floors) {
      if (f.keyframes.empty()) continue;
      const auto level = level_of_floor(f, sim);
      const strataslam::Pose4 X = floor_frame_in_building(f, sim);
      const gtsam::Rot3 turn = gtsam::Rot3::Yaw(X.theta());
      // As many points of every floor, whatever its keyframes: enough for a 95th centile.
      const size_t every = std::max<size_t>(1, f.keyframes.size() / 40);
      size_t i = 0;
      for (const auto& k : f.keyframes) {
        ++i;
        if (!level || sim.true_floor(k.stamp_ns) != *level) continue;
        const gtsam::Pose3 truth = sim.gt_pose(k.stamp_ns);
        const gtsam::Pose3 est(turn * gtsam::Rot3(k.q.toRotationMatrix()),
                               gtsam::Point3(X.act(k.t)));
        const Eigen::Vector3d up = est.rotation().unrotate(gtsam::Point3(0, 0, 1)),
                              true_up = truth.rotation().unrotate(gtsam::Point3(0, 0, 1));
        tilt.push_back(std::acos(std::clamp(up.dot(true_up), -1.0, 1.0)) * 180.0 / M_PI);
        attitude.push_back(gtsam::Rot3::Logmap(est.rotation().between(truth.rotation())).norm() *
                           180.0 / M_PI);
        height.push_back(std::abs(est.z() - truth.z()));
        const auto c = f.clouds.find(k.id);
        if (i % every != 0 || c == f.clouds.end()) continue;
        const size_t step = std::max<size_t>(1, c->second.points.size() / 100);
        for (size_t j = 0; j < c->second.points.size(); j += step)
          cloud.push_back(off_surface(
              *spec.building, est.transformFrom(c->second.points[j].cast<double>().eval())));
      }
    }
    m.tilt_deg = p95(std::move(tilt));
    m.attitude_deg = p95(std::move(attitude));
    m.height_m = p95(std::move(height));
    m.cloud_m = p95(std::move(cloud));
  }

  // Coverage of the ATE: the ATE only sees keyframes that ended in the map, so a run that drops
  // most of its keyframes (a transition that never closes, a session never relocalized) could
  // report a tiny ATE on what is left. Keyframes taken mid-climb have no floor and are left out on
  // purpose (ADR-0025).
  {
    std::set<strataslam::KeyframeId> in_map;
    for (const auto& f : r.map.floors)
      for (const auto& k : f.keyframes) in_map.insert(k.id);
    size_t on_floor = 0, kept = 0;
    for (const auto& k : r.keyframes) {
      if (true_floor_of[k.id] < 0) continue;
      ++on_floor;
      kept += in_map.count(k.id);
    }
    m.map_coverage = on_floor ? double(kept) / on_floor : 1.0;
    constexpr double kStep = 0.5, kNear = 1.5;  // m
    std::map<int, std::vector<Eigen::Vector3d>> mapped;
    for (const auto& k : r.keyframes)
      if (const int f = true_floor_of[k.id]; f >= 0 && in_map.count(k.id))
        mapped[f].push_back(sim.gt_pose(k.stamp).translation());
    size_t steps = 0, seen = 0;
    std::optional<Eigen::Vector3d> last;
    for (const auto& smp : spec.trajectory->samples()) {
      if (smp.true_floor < 0 || smp.t < spec.start_at_s ||
          (spec.stop_at_s > 0 && smp.t > spec.stop_at_s) ||
          (last && (smp.p - *last).norm() < kStep))
        continue;
      last = smp.p;
      ++steps;
      const auto& near = mapped[smp.true_floor];
      seen += std::any_of(near.begin(), near.end(),
                          [&](const auto& p) { return (p - smp.p).norm() < kNear; });
    }
    m.route_coverage = steps ? double(seen) / steps : 1.0;
  }

  // Height of each floor frame against the true level (floor id -> level by majority of true
  // labels).
  const double H = spec.building->config().floor_height;
  for (const auto& f : r.map.floors) {
    std::map<int, int> votes;
    for (const auto& k : f.keyframes) {
      const int tf = true_floor_of[k.id];
      if (tf >= 0) ++votes[tf];
    }
    if (votes.empty() || !f.metadata.altitude_m) continue;
    int level = 0, best = -1;
    for (const auto& [lv, n] : votes)
      if (n > best) {
        best = n;
        level = lv;
      }
    m.worst_height_err = std::max(m.worst_height_err, std::abs(*f.metadata.altitude_m - level * H));
  }

  // Estimated floor id (visit order) -> true level, by majority of the true labels of its
  // keyframes.
  std::map<strataslam::FloorId, int> level_of_floor;
  for (const auto& f : r.map.floors) {
    std::map<int, int> votes;
    for (const auto& k : f.keyframes) {
      const int tf = true_floor_of[k.id];
      if (tf >= 0) ++votes[tf];
    }
    int level = -1, best = -1;
    for (const auto& [lv, n] : votes)
      if (n > best) {
        best = n;
        level = lv;
      }
    level_of_floor[f.metadata.id] = level;
  }
  // Fraction of keyframes with the right floor (ADR-0035). `floor_accuracy`, the acceptance metric,
  // ignores the +-2 s around each change of the true label (the manager needs a moment to notice
  // that a transition began or ended); `floor_accuracy_all` counts every keyframe and is reported
  // too.
  std::vector<double> label_changes;
  {
    const auto& smp = spec.trajectory->samples();
    for (size_t i = 1; i < smp.size(); ++i)
      if (smp[i].true_floor != smp[i - 1].true_floor) label_changes.push_back(smp[i].t);
  }
  size_t floor_ok = 0, floor_n = 0, all_ok = 0;
  for (const auto& k : r.keyframes) {
    const int truth = true_floor_of[k.id];
    // A keyframe taken mid-climb has no true floor: it may be on either floor of the climb
    // (ADR-0025).
    const bool ok = truth < 0 || (k.floor >= 0 && level_of_floor.count(k.floor) &&
                                  level_of_floor[k.floor] == truth);
    all_ok += ok;
    const double tk = sim.time_of(k.stamp);
    bool near_change = false;
    for (double tc2 : label_changes) near_change = near_change || std::abs(tk - tc2) < 2.0;
    if (near_change) continue;
    ++floor_n;
    floor_ok += ok;
  }
  m.floor_accuracy = floor_n ? double(floor_ok) / floor_n : 1.0;
  m.floor_accuracy_all = r.keyframes.empty() ? 1.0 : double(all_ok) / r.keyframes.size();

  return m;
}

/// The floors whose live placement can be judged: the lowest floor and those a transition some
/// sensor measured joins to it, directly or through other such floors. A floor reached by an
/// Unknown transition (no sensor saw the ride), or across a turn nothing measured (ADR-0168), is
/// placed by the fusion, not live, and so is every floor placed through it. Before, one Unknown
/// ride anywhere in the run exempted every floor (audit CIERRE-16).
std::set<strataslam::FloorId> floors_placed_by_measure(const ScenarioResult& r) {
  std::set<strataslam::FloorId> out;
  if (r.map.floors.empty()) return out;
  strataslam::FloorId root = r.map.floors.front().metadata.id;
  for (const auto& f : r.map.floors) root = std::min(root, f.metadata.id);
  out.insert(root);
  for (bool grew = true; grew;) {
    grew = false;
    for (const auto& t : r.transitions) {
      if (!t.heading_known()) continue;
      const bool from_in = out.count(t.from) > 0, to_in = out.count(t.to) > 0;
      if (from_in == to_in) continue;
      out.insert(from_in ? t.to : t.from);
      grew = true;
    }
  }
  return out;
}

/// How far off the live map may place each floor floors_placed_by_measure judges: kPlacementM, or
/// three sigma of the place of a transition not tracked through on its way from the lowest floor
/// when that is more (a walk the odometry did not see: re-audit C4, ADR-0171). The map declares
/// it; the fusion is held to kPlacementM for those floors (Measures::gap_fused).
std::map<strataslam::FloorId, double> placement_bounds(const ScenarioResult& r) {
  std::map<strataslam::FloorId, double> out;
  if (r.map.floors.empty()) return out;
  strataslam::FloorId root = r.map.floors.front().metadata.id;
  for (const auto& f : r.map.floors) root = std::min(root, f.metadata.id);
  out[root] = kPlacementM;
  for (bool grew = true; grew;) {
    grew = false;
    for (const auto& t : r.transitions) {
      if (!t.heading_known()) continue;
      const bool from_in = out.count(t.from) > 0, to_in = out.count(t.to) > 0;
      if (from_in == to_in) continue;
      const double own =
          t.continuous_tracking
              ? kPlacementM
              : std::max(kPlacementM,
                         3.0 * std::sqrt(std::max(t.covariance(1, 1), t.covariance(2, 2))));
      out[from_in ? t.to : t.from] = std::max(out[from_in ? t.from : t.to], own);
      grew = true;
    }
  }
  return out;
}

/// The worst placement errors over `floors`, the lowest of them (the reference) left out.
FusedMetrics worst_over(const FusedMetrics& m, const std::set<strataslam::FloorId>& floors) {
  FusedMetrics w;
  if (floors.empty()) return w;
  const strataslam::FloorId root = *floors.begin();
  for (const auto& [id, e] : m.transform_error) {
    if (id == root || floors.count(id) == 0) continue;
    w.worst_translation = std::max(w.worst_translation, e.trans_m);
    w.worst_rotation_deg = std::max(w.worst_rotation_deg, e.rot_deg);
  }
  for (const auto& [id, e] : m.height_error)
    if (floors.count(id) > 0) w.worst_height = std::max(w.worst_height, e);
  return w;
}

/// The acceptance criteria of every scenario (development spec 12.4; the ADRs cited where a
/// criterion was made precise). Each unmet criterion is appended to `r.failures`.
void apply_acceptance_criteria(const ScenarioSpec& spec, const Simulator& sim, const Measures& m,
                               ScenarioResult& r) {
  const auto fail = [&](const std::string& msg) { r.failures.push_back(msg); };
  // Layer 1 of the floor gate in every scenario, not only S03: the place databases (BoW and Scan
  // Context) are per floor, so no candidate of another floor may ever come up. Before, a single
  // Scan Context database for all floors passed every LiDAR scenario (audit AUD-034).
  if (r.cross_floor_candidates != 0)
    fail(std::to_string(r.cross_floor_candidates) +
         " loop candidates from another floor reached the loop search (layer 1 of the gate)");
  // In every scenario (audit TEST-01/02, ADR-0099): one floor per level the trajectory stands on,
  // no loop in the wrong place, and the live map's floors where the building has them. A floor
  // placed through a ride the map calls Unknown (no sensor saw it) has no live placement to judge:
  // the fusion places it (S07). The other floors of the run are still judged (audit CIERRE-16).
  if (r.map.floors.size() != m.true_levels)
    fail(std::to_string(r.map.floors.size()) + " floors for " + std::to_string(m.true_levels) +
         " levels");
  // As many transitions as times the trajectory changes of level: one more is a climb seen twice or
  // where there was none, with the floors still right (re-audit TEST-03: "at least one" was asked).
  if (r.transitions.size() != m.true_changes)
    fail(std::to_string(r.transitions.size()) + " transitions for " +
         std::to_string(m.true_changes) + " changes of floor");
  if (!(m.floor_accuracy >= kMinFloorAccuracy))
    fail("floor accuracy " + std::to_string(m.floor_accuracy) + " < " +
         std::to_string(kMinFloorAccuracy));
  if (m.false_loops != 0)
    fail(std::to_string(m.false_loops) + " false loops (worst " +
         std::to_string(m.worst_loop_error_m) + " m, " + std::to_string(m.worst_loop_error_deg) +
         " deg from the true relative pose)");
  // A floor the run did not place, placed by the fusion's structure about the blind point: where
  // the live map's floors are held to be (ADR-0170). One it leaves unplaced is not judged.
  if (!(m.unplaced_fused.worst_translation <= kPlacementM) ||
      !(m.unplaced_fused.worst_rotation_deg <= kPlacementDeg))
    fail("a floor the run did not place is fused " +
         std::to_string(m.unplaced_fused.worst_translation) + " m and " +
         std::to_string(m.unplaced_fused.worst_rotation_deg) + " deg off");
  // A floor whose live place is known only roughly (a walk the odometry did not see): the fusion
  // places it by its structure, where the live map's floors are held to be (ADR-0171).
  if (!(m.gap_fused.worst_translation <= kPlacementM) ||
      !(m.gap_fused.worst_rotation_deg <= kPlacementDeg))
    fail("a floor reached across a walk the odometry did not see is fused " +
         std::to_string(m.gap_fused.worst_translation) + " m and " +
         std::to_string(m.gap_fused.worst_rotation_deg) + " deg off");
  const auto at_most = [&](const std::string& what, double value, double limit,
                           const std::string& unit) {
    if (!(value <= limit))
      fail(what + " " + std::to_string(value) + " > " + std::to_string(limit) + " " + unit);
  };
  at_most("keyframes lean", m.tilt_deg, kTiltDeg, "deg");
  at_most("keyframes are turned", m.attitude_deg, kAttitudeDeg, "deg");
  const std::set<std::string> climbs{"S03", "S08", "S13", "S16", "S17"};
  at_most("height within a floor is off", m.height_m,
          climbs.count(spec.id) ? kHeightOfClimbM : kHeightWithinM, "m");
  at_most("the clouds are off the building", m.cloud_m, kCloudOffM, "m");
  at_most("the published pose turned at once", r.output_turned_deg, kJumpYawDeg, "deg");
  const std::set<strataslam::FloorId> judged = floors_placed_by_measure(r);
  if (judged.size() > 1) {
    // S15's stairs are measured 0.2 m short a flight (audit ORQ-02): its own floor height bound
    // holds until that is corrected.
    const double height_limit = spec.id == "S15" ? 0.75 : kPlacementHeightM;
    const FusedMetrics live = worst_over(m.placement, judged);
    // Each floor's place against what the map declares of it (placement_bounds).
    const std::map<strataslam::FloorId, double> bound = placement_bounds(r);
    const auto beyond = [&](const FusedMetrics& fm, const std::string& what) {
      for (const auto& [id, e] : fm.transform_error) {
        const auto b = bound.find(id);
        if (!judged.count(id) || id == *judged.begin() || b == bound.end()) continue;
        if (!(e.trans_m <= b->second))
          fail(what + " error " + std::to_string(e.trans_m) + " > " + std::to_string(b->second) +
               " m");
      }
    };
    beyond(m.placement, "floor placement");
    if (!(live.worst_rotation_deg <= kPlacementDeg))
      fail("floor placement rotation error " + std::to_string(live.worst_rotation_deg) + " > " +
           std::to_string(kPlacementDeg) + " deg");
    if (!(live.worst_height <= height_limit))
      fail("floor placement height error " + std::to_string(live.worst_height) + " > " +
           std::to_string(height_limit) + " m");
    // Where the node publishes the floors at the end (ADR-0139), held to the same bounds.
    const FusedMetrics published = worst_over(m.published, judged);
    beyond(m.published, "published floor placement");
    if (!(published.worst_rotation_deg <= kPlacementDeg))
      fail("published floor placement rotation error " +
           std::to_string(published.worst_rotation_deg) + " > " + std::to_string(kPlacementDeg) +
           " deg");
    if (!(published.worst_height <= height_limit))
      fail("published floor placement height error " + std::to_string(published.worst_height) +
           " > " + std::to_string(height_limit) + " m");
  }
  const auto check_ate = [&](double limit) {
    if (!(m.pooled_ate <= limit))
      fail("ATE RMSE " + std::to_string(m.pooled_ate) + " > " + std::to_string(limit) + " m");
    if (!(m.map_coverage >= kMinMapCoverage))
      fail("map coverage " + std::to_string(m.map_coverage) + " < " +
           std::to_string(kMinMapCoverage) + ": the ATE ignores keyframes left out of the map");
    if (!(m.route_coverage >= kMinMapCoverage))
      fail("route coverage " + std::to_string(m.route_coverage) + " < " +
           std::to_string(kMinMapCoverage) +
           ": part of the way walked on a floor is not in the map");
  };
  const auto expect_transition = [&](strataslam::TransitionType t) {
    bool found = false;
    std::string got;
    for (const auto& tr : r.transitions) {
      found = found || tr.type == t;
      got += std::string(got.empty() ? "" : ", ") + strataslam::to_string(tr.type);
    }
    if (!found)
      fail(std::string("no ") + strataslam::to_string(t) +
           " transition recorded (got: " + (got.empty() ? "none" : got) + ")");
  };
  if (spec.id == "S01" || spec.id == "S02") {
    check_ate(0.10);
    if (r.loops.empty()) fail("no loop closure accepted");
  } else if (spec.id == "S07" || spec.id == "S11") {
    check_ate(spec.id == "S07" ? 0.20 : 0.15);
    strataslam::FusionOptions fo;
    fo.floor_height_prior = spec.slam.multifloor.floor_height_prior;
    // Anchors marked on the estimated clouds with 5 cm of marking error (ADR-0034).
    AnchorChoice choice;
    choice.stairs = spec.id == "S11";
    fo.anchors = make_anchors(sim, r, spec.sim.seed, 0.05, choice);
    strataslam::FusionOptions no_anchors = fo;
    no_anchors.anchors.clear();
    const auto fused = strataslam::fuse(r.map, fo);
    if (strataslam::debug_channel("FUSION")) {
      for (const auto& set : fo.anchors) {
        std::cerr << "[debug] anchor set " << set.name << ":";
        for (const auto& [fid, pts] : set.points)
          std::cerr << " floor " << fid << " " << pts.size() << " points";
        std::cerr << "\n";
      }
      if (fused.ok()) {
        for (const auto& w : fused.value().warnings)
          std::cerr << "[debug] fusion warning: " << w << "\n";
        for (const auto& c : fused.value().constraints)
          std::cerr << "[debug] constraint " << c.kind << " " << c.label << " " << c.a << "->"
                    << c.b << " accepted " << c.accepted << " weight " << c.weight << " residual "
                    << c.residual << "\n";
      }
    }
    if (!fused.ok()) {
      fail("fusion failed: " + fused.error().message);
    } else {
      r.fusion = fused.value();
      const FusedMetrics fm = evaluate_fusion(spec, sim, r, fused.value());
      for (const auto& [fid, e] : fm.transform_error) {
        r.report.values.push_back({"fused_floor" + std::to_string(fid) + "_trans_m", e.trans_m});
        r.report.values.push_back({"fused_floor" + std::to_string(fid) + "_rot_deg", e.rot_deg});
      }
      r.report.values.push_back({"fused_trans_err_m", fm.worst_translation});
      r.report.values.push_back({"fused_rot_err_deg", fm.worst_rotation_deg});
      r.report.values.push_back({"fused_height_err_m", fm.worst_height});
      if (spec.id ==
          "S07") {  // the same map with the elevator shaft as the only anchors, for transparency
        strataslam::FusionOptions elevator_only = fo;
        AnchorChoice c;
        c.building = false;
        elevator_only.anchors = make_anchors(sim, r, spec.sim.seed, 0.05, c);
        const auto e = strataslam::fuse(r.map, elevator_only);
        if (e.ok()) {
          const FusedMetrics em = evaluate_fusion(spec, sim, r, e.value());
          r.report.values.push_back({"elevator_anchors_only_trans_err_m", em.worst_translation});
          r.report.values.push_back({"elevator_anchors_only_rot_err_deg", em.worst_rotation_deg});
        }
      }
      if (spec.id ==
          "S11") {  // the same map fused from the transitions alone, reported for transparency
        const auto bare = strataslam::fuse(r.map, no_anchors);
        if (bare.ok()) {
          const FusedMetrics bm = evaluate_fusion(spec, sim, r, bare.value());
          r.report.values.push_back({"without_anchors_trans_err_m", bm.worst_translation});
          r.report.values.push_back({"without_anchors_rot_err_deg", bm.worst_rotation_deg});
        }
      }
      if (fm.worst_translation > 0.10)
        fail("4-DoF translation error " + std::to_string(fm.worst_translation) + " > 0.10 m");
      if (fm.worst_rotation_deg > 1.0)
        fail("4-DoF rotation error " + std::to_string(fm.worst_rotation_deg) + " > 1 deg");
      if (spec.id == "S11") {
        if (fm.worst_height > 0.15)
          fail("fused floor height error " + std::to_string(fm.worst_height) + " > 0.15 m");
        if (m.collapse != 0.0) fail("collapse rate " + std::to_string(m.collapse) + " != 0");
        if (r.map.floors.size() != 3)
          fail("expected 3 submaps, got " + std::to_string(r.map.floors.size()));
      } else {
        bool unknown = false;
        for (const auto& t : r.transitions)
          unknown = unknown || t.type == strataslam::TransitionType::Unknown;
        if (!unknown) fail("no Unknown transition recorded");
        if (r.map.floors.size() != 2)
          fail("expected 2 sessions/floors, got " + std::to_string(r.map.floors.size()));
      }
    }
  } else if (spec.id == "S10") {
    check_ate(0.08);
    if (r.loops.empty()) fail("no loop closure accepted");
    // Not worse than the best single modality by more than 10 %.
    const auto isolated = [&](bool camera) {
      ScenarioSpec v = spec;
      v.id = "S10-variant";
      v.sim.camera = camera;
      v.sim.lidar = !camera;
      v.slam.sensors.camera.enabled = camera;
      v.slam.sensors.lidar.enabled = !camera;
      return report_value(run_scenario(v).report, "ate_rmse_m");
    };
    const double cam_only = isolated(true), lidar_only = isolated(false);
    r.report.values.push_back({"ate_camera_only_m", cam_only});
    r.report.values.push_back({"ate_lidar_only_m", lidar_only});
    const double best = std::min(cam_only, lidar_only);
    if (m.pooled_ate > 1.10 * best)
      fail("combined ATE " + std::to_string(m.pooled_ate) +
           " is more than 10 % worse than the best single modality " + std::to_string(best));
  } else if (spec.id == "S03") {
    if (m.collapse != 0.0) fail("collapse rate " + std::to_string(m.collapse) + " != 0");
    if (m.worst_height_err > 0.15)
      fail("floor height error " + std::to_string(m.worst_height_err) + " > 0.15 m");
    check_ate(0.15);
    if (r.map.floors.size() != 2)
      fail("expected 2 submaps, got " + std::to_string(r.map.floors.size()));
    expect_transition(strataslam::TransitionType::Stairs);
    if (r.cross_floor_candidates != 0) fail("gating layer 1 returned cross-floor candidates");
  } else if (spec.id == "S16" || spec.id == "S17") {
    // S03's criteria with a ramp. The camera measures the 11 deg ramp's 3 m to 0.10 m on average
    // and 0.34 m at worst in S08 over seeds 1001-1020; the gentle one as S13.
    if (m.collapse != 0.0) fail("collapse rate " + std::to_string(m.collapse) + " != 0");
    const double limit = spec.id == "S16" ? 0.40 : 0.25;
    if (m.worst_height_err > limit)
      fail("floor height error " + std::to_string(m.worst_height_err) + " > " +
           std::to_string(limit) + " m");
    check_ate(0.15);
    if (r.map.floors.size() != 2)
      fail("expected 2 submaps, got " + std::to_string(r.map.floors.size()));
    expect_transition(strataslam::TransitionType::Ramp);
    if (r.cross_floor_candidates != 0) fail("gating layer 1 returned cross-floor candidates");
  } else if (spec.id == "S08" || spec.id == "S13") {
    expect_transition(strataslam::TransitionType::Ramp);
    check_ate(0.15);
    if (r.map.floors.size() != 2)
      fail("expected 2 submaps, got " + std::to_string(r.map.floors.size()));
    // A 2.9 degree ramp climbs slower than the calm speed: the whole 3 m must still be measured.
    // The relative pose of a ramp is in the gravity-aligned frames: its height is the climb, not a
    // component of the displacement in the tilted body frame of the keyframe at the foot of the
    // ramp.
    for (const auto& tr : r.transitions)
      if (tr.type == strataslam::TransitionType::Ramp && tr.relative && tr.delta_z &&
          std::abs((*tr.relative)[3] - *tr.delta_z) > 0.5)
        fail("ramp relative height " + std::to_string((*tr.relative)[3]) +
             " m against a climb of " + std::to_string(*tr.delta_z) + " m");
    if (spec.id == "S13" && m.worst_height_err > 0.25)
      fail("floor height error " + std::to_string(m.worst_height_err) + " > 0.25 m");
  } else if (spec.id == "S15") {
    // ADR-0059: the odometry restarted after the ride at the height it measured, so the floor
    // reached again by the stairs links to its keyframes at their height, and closes a loop with
    // them (a recorded walk: left at the height before the ride, they were a floor off and
    // every loop with the start was rejected).
    expect_transition(strataslam::TransitionType::Elevator);
    expect_transition(strataslam::TransitionType::Stairs);
    check_ate(0.30);
    // The odometry reads each flight about 0.2 m short (S11: 0.21 m for one), and the landings
    // between them add up: 0.58 m on the third, the same before this ADR.
    if (m.worst_height_err > 0.75)
      fail("floor height error " + std::to_string(m.worst_height_err) + " > 0.75 m");
    if (m.inter_session_loops == 0)
      fail("no loop closure between the walk before the ride and the one after the stairs");
    if (m.collapse != 0.0) fail("collapse rate " + std::to_string(m.collapse) + " != 0");
  } else if (spec.id == "S05" || spec.id == "S06") {
    expect_transition(strataslam::TransitionType::Elevator);
    check_ate(0.15);
    const double limit = spec.id == "S05" ? 0.25 : 0.50;
    if (m.worst_height_err > limit)
      fail("floor height error " + std::to_string(m.worst_height_err) + " > " +
           std::to_string(limit) + " m");
    if (spec.id == "S05" && m.collapse != 0.0)
      fail("collapse rate " + std::to_string(m.collapse) + " != 0");
    if (r.map.floors.size() != 2)
      fail("expected 2 submaps, got " + std::to_string(r.map.floors.size()));
  } else if (spec.id == "S09") {
    expect_transition(strataslam::TransitionType::Aerial);
    check_ate(0.15);
  } else if (spec.id == "S14") {
    check_ate(0.15);
    if (r.map.floors.size() != 1) fail("a blackout must not create a floor");
    if (r.map.floors.empty() || r.map.floors[0].metadata.sessions.size() != 1)
      fail("the wheel odometry must carry the pose through the blackout: no new session");
  } else if (spec.id == "S12") {
    check_ate(0.15);
    if (m.inter_session_loops < 1) fail("the new session was not reconnected by a loop closure");
    if (r.map.floors.size() != 1) fail("a blackout must not create a floor");
    if (r.map.floors.empty() || r.map.floors[0].metadata.sessions.size() < 2)
      fail("no new session was opened after the blackout");
  }
}

void assess(const ScenarioSpec& spec, const Simulator& sim, ScenarioResult& r);

}  // namespace

ScenarioResult run_scenario(const ScenarioSpec& spec) {
  Simulator sim(spec.building, spec.trajectory, spec.sim);
  ScenarioResult r = run_slam(spec, sim);
  assess(spec, sim, r);
  return r;
}

void assess_scenario(const ScenarioSpec& spec, ScenarioResult& r) {
  const Simulator sim(spec.building, spec.trajectory, spec.sim);
  assess(spec, sim, r);
}

namespace {

void assess(const ScenarioSpec& spec, const Simulator& sim, ScenarioResult& r) {
  r.failures.clear();
  const Measures m = measure(spec, sim, r);
  r.report.title = spec.id + " - " + spec.description;
  r.report.values = {{"floor_accuracy", m.floor_accuracy},
                     {"floor_accuracy_all", m.floor_accuracy_all},
                     {"ate_rmse_m", m.pooled_ate},
                     {"ate_worst_floor_m", m.worst_floor_ate},
                     {"tilt_p95_deg", m.tilt_deg},
                     {"attitude_p95_deg", m.attitude_deg},
                     {"height_p95_m", m.height_m},
                     {"cloud_off_p95_m", m.cloud_m},
                     {"map_coverage", m.map_coverage},
                     {"route_coverage", m.route_coverage},
                     {"keyframes", double(r.keyframes.size())},
                     {"loops_accepted", double(r.loops.size())},
                     {"inter_session_loops", double(m.inter_session_loops)},
                     {"collapse_rate", m.collapse},
                     {"floor_height_err_m", m.worst_height_err},
                     {"floors", double(r.map.floors.size())},
                     {"transitions", double(r.transitions.size())},
                     {"cross_floor_candidates", double(r.cross_floor_candidates)},
                     {"false_loops", double(m.false_loops)},
                     {"loop_err_worst_m", m.worst_loop_error_m},
                     {"loop_err_worst_deg", m.worst_loop_error_deg},
                     {"placement_err_m", m.placement.worst_translation},
                     {"placement_rot_deg", m.placement.worst_rotation_deg},
                     {"placement_height_err_m", m.placement.worst_height},
                     {"published_placement_err_m", m.published.worst_translation},
                     {"published_placement_rot_deg", m.published.worst_rotation_deg},
                     {"published_placement_height_err_m", m.published.worst_height},
                     {"unplaced_floors", double(m.unplaced)},
                     {"unplaced_fused_placed", double(m.unplaced_fused_placed)},
                     {"unplaced_fused_err_m", m.unplaced_fused.worst_translation},
                     {"unplaced_fused_rot_deg", m.unplaced_fused.worst_rotation_deg},
                     {"gap_floors", double(m.gap_floors)},
                     {"gap_fused_err_m", m.gap_fused.worst_translation},
                     {"gap_fused_rot_deg", m.gap_fused.worst_rotation_deg},
                     {"true_levels", double(m.true_levels)},
                     {"true_changes", double(m.true_changes)},
                     {"output_jump_max_m", r.output.max_m},
                     {"output_jump_p99_m", r.output.p99_m},
                     {"output_jump_max_yaw_deg", r.output.max_yaw_deg},
                     {"output_turned_deg", r.output_turned_deg},
                     {"output_floor_change_jump_m", r.output.floor_change_max_m},
                     {"output_floor_change_jump_vertical_m", r.output.floor_change_max_vertical_m}};
  apply_acceptance_criteria(spec, sim, m, r);
}

}  // namespace

}  // namespace strataslam_sim
