// One run of a floor change (or of none) under conditions the scenarios keep fixed, and what its
// map says of the floors against the truth. scripts/floor_sweep.py runs many of them with two
// builds, the published version's and this one's, and compares. Usage:
//   strataslam_floor_sweep key=value...
//     kind=elev|stairs|ramp|flat|updown|fly   updown: stairs 0->1->2->1, floors built alike; fly: a
//       drone across a hall, hover= s, up two storeys and down again
//     seed= sensors=cam,lidar,imu,baro H= prior=<m>|none same=1|0 (floors built alike)
//     espeed= eaccel= (the cabin's, m/s and m/s^2) speed= (walking) laps= (flat) ramp_len= beams=
//     platform=handheld|ground at=<n> (the floor change the windows are about, 0 the first)
//     dark=<a>:<b>   camera and LiDAR see nothing
//     imu_gap= imu_freeze= imu_nan= baro_gap= baro_freeze= baro_nan=<a>:<b>
//       windows: from a s after the floor change starts to b s after it ends; +<a>:<d>: from a s
//       after it starts, for d s; @<a>:<b>: seconds of the run
//     imu_back=<t>:<by> all_back=<t>:<by>   clocks set back by so many seconds at t
//     baro_ramp=<t>:<s>:<Pa>   the pressure drifts that much in so long
// Prints one JSON line.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <iostream>
#include <limits>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "strataslam/common/logging.hpp"
#include "strataslam/pipeline/slam_system.hpp"
#include "strataslam_sim/scenarios.hpp"
#include "strataslam_sim/simulator.hpp"

using namespace strataslam_sim;
using strataslam::Timestamp;

namespace {

struct Log final : strataslam::Logger {
  bool print = false;
  double t = 0;
  int warnings = 0;
  void log(strataslam::LogLevel level, const std::string& m) override {
    if (level >= strataslam::LogLevel::Warn) ++warnings;
    if (print) std::fprintf(stderr, "[%7.2f %d] %s\n", t, static_cast<int>(level), m.c_str());
  }
};

std::vector<double> numbers(const std::string& v) {
  std::vector<double> n;
  for (size_t p = 0; p <= v.size();) {
    const size_t e = std::min(v.find(':', p), v.size());
    n.push_back(std::stod(v.substr(p, e - p)));
    p = e + 1;
  }
  return n;
}

}  // namespace

int main(int argc, char** argv) {
  std::map<std::string, std::string> o{
      {"kind", "elev"},   {"seed", "1"},    {"sensors", "cam,imu"}, {"H", "3.0"},
      {"prior", "3.0"},   {"same", "1"},    {"espeed", "1.0"},      {"eaccel", "0.5"},
      {"speed", "1.0"},   {"laps", "2"},    {"ramp_len", "30"},     {"beams", "32"},
      {"platform", ""},   {"at", "0"},      {"dark", ""},           {"imu_gap", ""},
      {"imu_freeze", ""}, {"imu_nan", ""},  {"baro_gap", ""},       {"baro_freeze", ""},
      {"baro_nan", ""},   {"imu_back", ""}, {"all_back", ""},       {"baro_ramp", ""},
      {"log", "0"},       {"hover", "6"}};
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    const size_t e = a.find('=');
    if (e == std::string::npos || !o.count(a.substr(0, e))) {
      std::cerr << "unknown argument " << a << "\n";
      return 2;
    }
    o[a.substr(0, e)] = a.substr(e + 1);
  }
  const auto num = [&](const char* k) { return std::stod(o[k]); };
  const auto has = [&](const char* s) { return o["sensors"].find(s) != std::string::npos; };
  const std::string kind = o["kind"];

  ScenarioSpec s;
  s.slam.runtime.seed = 42;
  s.slam.runtime.threads = 1;
  s.slam.multifloor.enabled = true;
  s.slam.multifloor.floor_height_prior.reset();
  if (o["prior"] != "none") s.slam.multifloor.floor_height_prior = num("prior");
  if (o["platform"] == "ground") s.slam.robot.platform = strataslam::Platform::Ground;
  if (kind == "fly") s.slam.robot.platform = strataslam::Platform::Aerial;
  const uint64_t seed = std::stoull(o["seed"]);
  TrajectoryConfig tc;
  tc.seed = seed;
  tc.walk_speed = num("speed");
  tc.elevator_speed = num("espeed");
  tc.elevator_accel = num("eaccel");
  BuildingConfig bc;
  bc.seed = seed;
  bc.identical_floors = num("same") > 0;
  bc.floor_height = num("H");
  bc.num_floors = kind == "flat" ? 1 : kind == "updown" || kind == "fly" ? 3 : 2;
  bc.with_elevator = kind == "elev";
  bc.with_stairs = kind == "stairs" || kind == "updown";
  bc.with_ramp = kind == "ramp";
  bc.with_atrium = kind == "fly";
  if (kind == "fly") tc.wobble_deg = 0.3;
  if (bc.with_ramp) bc.ramp_length = num("ramp_len");
  s.building = std::make_shared<Building>(bc);
  const Eigen::Vector2d start = kind == "fly" ? Eigen::Vector2d(12, 11) : Eigen::Vector2d(3, 3);
  TrajectoryBuilder tb(*s.building, tc, 0, start, 0.0);
  if (kind == "elev") {
    tb.walk({{29, 3}, {29, 19}, {3, 19}, {3, 3}, {21.6, 3}});
    tb.walk_facing({{21.6, 0.5}, {21.6, -1.1}}, M_PI / 2).elevator(0, 1);
    tb.walk({{21.6, 0.5}, {21.6, 3}, {29, 3}, {29, 19}, {3, 19}, {3, 3}, {21.6, 3}});
  } else if (kind == "stairs") {
    tb.walk({{29, 3}, {29, 19}, {3, 19}, {3, 3}, {11.0, 3}, {11.0, 0.8}}).stairs(0, true);
    tb.walk({{13.2, 3}, {29, 3}, {29, 19}, {3, 19}, {3, 3}, {13.2, 3}});
  } else if (kind == "updown") {
    tb.walk({{29, 3}, {29, 19}, {3, 19}, {3, 3}, {11.0, 3}, {11.0, 0.8}}).stairs(0, true);
    tb.walk({{13.2, 3}, {29, 3}, {29, 19}, {3, 19}, {3, 3}, {11.0, 3}, {11.0, 0.8}})
        .stairs(1, true);
    tb.walk({{13.2, 3}, {29, 3}, {29, 19}, {3, 19}, {3, 3}, {13.2, 3}, {13.2, 0.8}})
        .stairs(1, false);
    tb.walk({{11.0, 3}, {29, 3}, {29, 19}, {3, 19}, {3, 3}, {13.2, 3}});
  } else if (kind == "ramp") {
    tb.walk({{29, 3}, {29, 19}, {3, 19}, {3, 3}, {29, 3}, {29, 9.1}}).ramp(0, true);
    tb.walk({{29, 12}, {29, 19}, {3, 19}, {3, 3}, {29, 3}, {29, 10}});
  } else if (kind == "flat") {
    for (int l = 0; l < static_cast<int>(num("laps")); ++l)
      tb.walk({{29, 3}, {29, 19}, {3, 19}, {3, 3}, {21.6, 3}});
  } else if (kind == "fly") {
    tb.fly_to_level(0, 1.5).hold(2.0).walk({{16, 11}}).hold(num("hover"));
    tb.fly_to_level(2, 1.5, 0.25).hold(num("hover"));
    tb.fly_to_level(0, 1.5, 0.25).hold(num("hover")).walk({{12, 11}});
  } else {
    std::cerr << "unknown kind\n";
    return 2;
  }
  s.trajectory = std::make_shared<Trajectory>(tb.build());

  // The floor changes of the run, and the windows about one of them.
  std::vector<std::pair<double, double>> changes;
  for (const auto& q : s.trajectory->samples()) {
    if (q.true_floor >= 0) continue;
    if (changes.empty() || q.t - changes.back().second > 1.0) changes.push_back({q.t, q.t});
    changes.back().second = q.t;
  }
  const size_t at = static_cast<size_t>(num("at"));
  const auto window = [&](const char* k) -> std::pair<double, double> {
    std::string v = o[k];
    if (v.empty()) return {-1.0, -1.0};
    const char from = v[0];
    const auto n = numbers(from == '@' || from == '+' ? v.substr(1) : v);
    if (from == '@' || at >= changes.size()) return {n.at(0), n.at(1)};
    if (from == '+') return {changes[at].first + n.at(0), changes[at].first + n.at(0) + n.at(1)};
    return {changes[at].first + n.at(0), changes[at].second + n.at(1)};
  };
  const auto in = [](const std::pair<double, double>& w, double t) {
    return t >= w.first && t < w.second;
  };

  s.sim.seed = seed;
  s.sim.camera = has("cam");
  s.sim.lidar = has("lidar");
  s.sim.imu = has("imu");
  s.sim.baro = has("baro");
  s.sim.lidar_beams = static_cast<int>(num("beams"));
  auto& sensors = s.slam.sensors;
  if (s.sim.camera) {
    sensors.camera.enabled = true;
    sensors.camera.rgb_topic = "/camera/color/image_raw";
    sensors.camera.depth_topic = "/camera/aligned_depth_to_color/image_raw";
    sensors.camera.info_topic = "/camera/color/camera_info";
    s.tuning.vocabulary = sim_vocabulary();
  }
  sensors.lidar.enabled = s.sim.lidar;
  sensors.imu.enabled = s.sim.imu;
  sensors.imu.topic = "/imu";
  sensors.barometer.enabled = s.sim.baro;
  sensors.barometer.topic = "/pressure";
  if (const auto dark = window("dark"); dark.second > dark.first) {
    s.sim.camera_blackouts = {dark};
    s.sim.lidar_blackouts = {dark};
  }
  if (const auto w = window("imu_gap"); w.second > w.first) s.sim.imu_gaps = {w};
  if (const auto w = window("imu_freeze"); w.second > w.first) s.sim.imu_freezes = {w};
  const auto imu_nan = window("imu_nan"), baro_gap = window("baro_gap"),
             baro_freeze = window("baro_freeze"), baro_nan = window("baro_nan");
  const auto imu_back = o["imu_back"].empty() ? std::vector<double>() : numbers(o["imu_back"]);
  const auto all_back = o["all_back"].empty() ? std::vector<double>() : numbers(o["all_back"]);
  const auto ramp = o["baro_ramp"].empty() ? std::vector<double>() : numbers(o["baro_ramp"]);

  const Simulator sim(s.building, s.trajectory, s.sim);
  const auto log = std::make_shared<Log>();
  log->print = num("log") > 0;
  strataslam::SlamSystem slam(s.slam, s.sim.told_extrinsics(), s.tuning, log);
  const auto back = [](const std::vector<double>& b, double t) {
    return !b.empty() && t >= b[0] ? static_cast<Timestamp>(b[1] * 1e9) : Timestamp{0};
  };
  std::map<strataslam::KeyframeId, int> level;  // of each keyframe, the true one
  std::map<strataslam::KeyframeId, double> true_z;
  double last_pressure = 0;
  using T = SensorEvent::Type;
  for (const auto& ev : sim.events()) {
    const double t = log->t = sim.time_of(ev.stamp);
    const Timestamp set_back = back(all_back, t);
    switch (ev.type) {
      case T::Imu: {
        auto m = sim.imu(ev.index);
        m.stamp -= set_back + back(imu_back, t);
        if (in(imu_nan, t)) m.accel.x() = std::numeric_limits<double>::quiet_NaN();
        slam.add_imu(m);
        break;
      }
      case T::Baro: {
        auto m = sim.baro(ev.index);
        m.stamp -= set_back;
        if (in(baro_gap, t)) break;
        if (!ramp.empty() && t > ramp[0])
          m.pressure_pa += ramp[2] * std::min(1.0, (t - ramp[0]) / std::max(ramp[1], 1e-3));
        if (in(baro_freeze, t))
          m.pressure_pa = last_pressure;
        else
          last_pressure = m.pressure_pa;
        if (in(baro_nan, t)) m.pressure_pa = std::numeric_limits<double>::quiet_NaN();
        slam.add_baro(m);
        break;
      }
      case T::Rgbd: {
        auto m = sim.rgbd(ev.index);
        m.stamp -= set_back;
        slam.add_rgbd(m);
        break;
      }
      case T::Lidar: {
        auto m = sim.lidar(ev.index);
        m.stamp -= set_back;
        slam.add_lidar(m);
        break;
      }
      case T::Odom:
        break;
    }
    if (ev.type != T::Rgbd && ev.type != T::Lidar) continue;
    const auto& kfs = slam.keyframes();
    for (auto k = kfs.rbegin(); k != kfs.rend() && !level.count(k->id); ++k) {
      level[k->id] = sim.true_floor(k->stamp + set_back);
      true_z[k->id] = sim.gt_pose(k->stamp + set_back).z();
    }
  }
  const auto map = slam.finalize("");

  // Each floor of the map: the true level most of its keyframes are on, and how many are of others.
  std::set<int> levels;
  for (const auto& q : s.trajectory->samples())
    if (q.true_floor >= 0) levels.insert(q.true_floor);
  size_t mixed = 0, kfs = 0;
  double height_error = 0, kf_z_error = 0;
  std::map<int, int> known_copies, copies;
  for (const auto& f : map.floors) {
    std::map<int, size_t> n;
    for (const auto& k : f.keyframes)
      if (const auto l = level.find(k.id); l != level.end() && l->second >= 0) ++n[l->second];
    kfs += f.keyframes.size();
    if (n.empty()) continue;
    const auto most =
        std::max_element(n.begin(), n.end(), [](auto& a, auto& b) { return a.second < b.second; });
    for (const auto& [l, count] : n)
      if (l != most->first) mixed += count;
    ++copies[most->first];
    if (!f.metadata.height_known) continue;
    ++known_copies[most->first];
    const double base = map.floors.front().metadata.altitude_m.value_or(0.0);
    const double err = f.metadata.altitude_m.value_or(0.0) - base - most->first * bc.floor_height;
    if (std::abs(err) > std::abs(height_error)) height_error = err;
    // How far the floor's keyframes wander from their height over it: a flat floor sinks.
    if (!f.keyframes.empty() && true_z.count(f.keyframes.front().id)) {
      const double first = f.keyframes.front().t.z() - true_z.at(f.keyframes.front().id);
      for (const auto& k : f.keyframes)
        if (const auto z = true_z.find(k.id); z != true_z.end() && level.at(k.id) >= 0)
          kf_z_error = std::max(kf_z_error, std::abs(k.t.z() - z->second - first));
    }
  }
  int again = 0, guessed = 0;  // floors that are a level's second copy: as if measured, or said
  for (const auto& [l, c] : copies) {
    const int known = known_copies.count(l) ? known_copies.at(l) : 0;
    again += std::max(0, known - 1);
    guessed += c - std::max(known, 1);
  }
  size_t cross = 0;
  for (const auto& l : slam.loops()) {
    const auto a = level.find(l.from), b = level.find(l.to);
    cross += a != level.end() && b != level.end() && a->second >= 0 && b->second >= 0 &&
             a->second != b->second;
  }
  const char* verdict = mixed > 2 || cross > 0          ? "MERGED"
                        : again > 0                     ? "FALSE_FLOOR"
                        : copies.size() < levels.size() ? "MISSING"
                        : std::abs(height_error) > 0.5  ? "HEIGHT"
                        : kf_z_error > 0.5              ? "SUNK"
                        : guessed > 0                   ? "SPLIT"
                                                        : "OK";
  std::printf(
      "{\"verdict\":\"%s\",\"levels\":%zu,\"floors\":%zu,\"mixed_kfs\":%zu,\"kfs\":%zu,"
      "\"cross_loops\":%zu,\"loops\":%zu,\"again\":%d,\"guessed\":%d,\"height_err\":%.2f,"
      "\"kf_z_err\":%.2f,\"warnings\":%d,\"transitions\":[",
      verdict, levels.size(), map.floors.size(), mixed, kfs, cross, slam.loops().size(), again,
      guessed, height_error, kf_z_error, log->warnings);
  bool first = true;
  for (const auto& t : slam.transitions()) {
    std::printf("%s\"%s %d>%d %s\"", first ? "" : ",", strataslam::to_string(t.type), t.from, t.to,
                t.delta_z ? std::to_string(*t.delta_z).substr(0, 5).c_str() : "?");
    first = false;
  }
  std::printf("]}\n");
  return 0;
}
