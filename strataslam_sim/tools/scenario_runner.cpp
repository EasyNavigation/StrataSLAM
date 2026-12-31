// Runs one scenario with a given seed and thread count and prints one JSON line with every reported
// metric and the acceptance failures; optionally writes the map. Used by scripts/run_seeds.py for
// the multi-seed acceptance (ADR-0035) and for bit-exact determinism checks. Usage:
// strataslam_scenario_runner <Sxx> <seed> [threads] [map_out_dir] [--pixel-sigma px] [--image WxH]
//     [--baro-fault t0:t1:pa]... [--imu-freeze t0:t1]... [--imu-saturate accel:gyro]
//     [--imu-vibration amp:hz[:z]] [--floor-height m] [--start-at s] [--imu-gap t0:t1]...
//     [--camera-blackout t0:t1]... [--gyro-bias x:y:z] [--imu-mount-error r:p:y]
//     [--camera-mount-error r:p:y] [--lidar-mount-error r:p:y] [--camera-late s] [--lidar-late s]
//     [--walk-speed m/s] [--cameras yaw[,yaw]...] [--identical]
//   --pixel-sigma / --image change the simulated camera (default 0.5 px, 320x240) for noise
//   studies. The others inject the sensor faults of SimConfig (re-audit G0-4): a pressure offset in
//   [t0, t1) s (t1 = inf: a step that stays), a frozen IMU, its output clipped, a vibration (":z":
//   along the IMU's z only);
//   --floor-height builds the scenario's building with floors this far apart (3 m otherwise);
//   --start-at feeds the sensors from that second of the trajectory on: a start that moves;
//   --imu-gap silences the IMU, --camera-blackout the camera, --gyro-bias adds a held bias (rad/s),
//   --imu-mount-error (--camera-..., --lidar-...) turns the real sensor from its TF (deg),
//   --camera-late and --lidar-late stamp it late (s), --walk-speed walks slower or faster (re-audit
//   G0-3), --identical builds every floor alike (S07's differ);
//   --cameras gives the robot more cameras, each turned this much from the first (deg, ADR-0242):
//   90,-90,180 is one a side. --camera-blackout blinds the first alone.
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "strataslam/io/map_io.hpp"
#include "strataslam_sim/scenarios.hpp"

namespace {

std::string json_escape(const std::string& s) {
  std::string e;
  for (char c : s) {
    if (c == '"' || c == '\\') e += '\\';
    if (c == '\n') {
      e += "\\n";
      continue;
    }
    e += c;
  }
  return e;
}

}  // namespace

int main(int argc, char** argv) {
  std::vector<std::string> pos;
  double pixel_sigma = -1;
  int width = 0, height = 0;
  std::vector<strataslam_sim::SimConfig::BaroFault> baro_faults;
  std::vector<std::pair<double, double>> imu_freezes;
  double saturation[2] = {-1, -1}, vibration[2] = {-1, -1};
  bool vibration_z = false;
  strataslam_sim::ScenarioVariation variation;
  double start_at = 0;
  std::vector<std::pair<double, double>> imu_gaps, camera_blackouts;
  double gyro_bias[3] = {0, 0, 0}, mount_error[3] = {0, 0, 0};
  double camera_error[3] = {0, 0, 0}, lidar_error[3] = {0, 0, 0}, camera_late = 0, lidar_late = 0;
  std::vector<double> cameras;
  bool bad = false;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    const bool has_value = i + 1 < argc;
    double x[3];
    if (a == "--pixel-sigma" && has_value) {
      pixel_sigma = std::atof(argv[++i]);
    } else if (a == "--image" && has_value &&
               std::sscanf(argv[++i], "%dx%d", &width, &height) == 2) {
    } else if (a == "--baro-fault" && has_value) {
      bad = bad || std::sscanf(argv[++i], "%lf:%lf:%lf", &x[0], &x[1], &x[2]) != 3;
      baro_faults.push_back({x[0], x[1], x[2]});
    } else if (a == "--imu-freeze" && has_value) {
      bad = bad || std::sscanf(argv[++i], "%lf:%lf", &x[0], &x[1]) != 2;
      imu_freezes.emplace_back(x[0], x[1]);
    } else if (a == "--imu-saturate" && has_value) {
      bad = bad || std::sscanf(argv[++i], "%lf:%lf", &saturation[0], &saturation[1]) != 2;
    } else if (a == "--imu-vibration" && has_value) {
      char axis = 0;
      bad = bad || std::sscanf(argv[++i], "%lf:%lf:%c", &vibration[0], &vibration[1], &axis) < 2;
      vibration_z = axis == 'z';
    } else if (a == "--floor-height" && has_value) {
      bad = bad || std::sscanf(argv[++i], "%lf", &x[0]) != 1 || !(x[0] > 0.0);
      variation.floor_height = x[0];
    } else if (a == "--start-at" && has_value) {
      bad = bad || std::sscanf(argv[++i], "%lf", &start_at) != 1 || !(start_at >= 0.0);
    } else if (a == "--imu-gap" && has_value) {
      bad = bad || std::sscanf(argv[++i], "%lf:%lf", &x[0], &x[1]) != 2;
      imu_gaps.emplace_back(x[0], x[1]);
    } else if (a == "--camera-blackout" && has_value) {
      bad = bad || std::sscanf(argv[++i], "%lf:%lf", &x[0], &x[1]) != 2;
      camera_blackouts.emplace_back(x[0], x[1]);
    } else if (a == "--cameras" && has_value) {
      std::stringstream list(argv[++i]);
      for (std::string yaw; std::getline(list, yaw, ',');)
        cameras.push_back(std::atof(yaw.c_str()));
    } else if (a == "--gyro-bias" && has_value) {
      bad = bad ||
            std::sscanf(argv[++i], "%lf:%lf:%lf", &gyro_bias[0], &gyro_bias[1], &gyro_bias[2]) != 3;
    } else if (a == "--imu-mount-error" && has_value) {
      bad = bad || std::sscanf(argv[++i], "%lf:%lf:%lf", &mount_error[0], &mount_error[1],
                               &mount_error[2]) != 3;
    } else if ((a == "--camera-mount-error" || a == "--lidar-mount-error") && has_value) {
      double* e = a == "--camera-mount-error" ? camera_error : lidar_error;
      bad = bad || std::sscanf(argv[++i], "%lf:%lf:%lf", &e[0], &e[1], &e[2]) != 3;
    } else if ((a == "--camera-late" || a == "--lidar-late") && has_value) {
      bad = bad ||
            std::sscanf(argv[++i], "%lf", a == "--camera-late" ? &camera_late : &lidar_late) != 1;
    } else if (a == "--identical") {
      variation.identical_floors = true;
    } else if (a == "--walk-speed" && has_value) {
      bad = bad || std::sscanf(argv[++i], "%lf", &x[0]) != 1 || !(x[0] > 0.0);
      variation.walk_speed = x[0];
    } else {
      pos.push_back(a);
    }
  }
  if (pos.size() < 2 || bad) {
    std::fprintf(
        stderr,
        "usage: %s <Sxx> <seed> [threads] [map_out_dir] [--pixel-sigma px] [--image WxH]\n"
        "  [--baro-fault t0:t1:pa]... [--imu-freeze t0:t1]... [--imu-saturate accel:gyro]\n"
        "  [--imu-vibration amp:hz[:z]] [--floor-height m] [--start-at s] [--imu-gap t0:t1]...\n"
        "  [--camera-blackout t0:t1]... [--gyro-bias x:y:z] [--imu-mount-error r:p:y]\n"
        "  [--camera-mount-error r:p:y] [--lidar-mount-error r:p:y] [--camera-late s]\n"
        "  [--lidar-late s] [--walk-speed m/s] [--cameras yaw[,yaw]...] [--identical]\n",
        argv[0]);
    return 2;
  }
  const std::string id = pos[0];
  const uint64_t seed = std::strtoull(pos[1].c_str(), nullptr, 10);
  auto spec = strataslam_sim::make_scenario(id, seed, variation);
  if (pos.size() > 2) spec.slam.runtime.threads = std::atoi(pos[2].c_str());
  if (pixel_sigma >= 0) spec.sim.pixel_sigma = pixel_sigma;
  spec.sim.camera_mount_error_deg = {camera_error[0], camera_error[1], camera_error[2]};
  spec.sim.lidar_mount_error_deg = {lidar_error[0], lidar_error[1], lidar_error[2]};
  spec.sim.camera_clock_offset_s = camera_late;
  spec.sim.lidar_clock_offset_s = lidar_late;
  if (width > 0 && height > 0) {
    spec.sim.image_width = width;
    spec.sim.image_height = height;
  }
  if (!cameras.empty()) strataslam_sim::add_cameras(spec, cameras);
  spec.start_at_s = start_at;
  for (const auto& w : imu_gaps) spec.sim.imu_gaps.push_back(w);
  for (const auto& w : camera_blackouts) spec.sim.camera_blackouts.push_back(w);
  spec.sim.gyro_bias_extra = Eigen::Vector3d(gyro_bias[0], gyro_bias[1], gyro_bias[2]);
  spec.sim.imu_mount_error_deg = Eigen::Vector3d(mount_error[0], mount_error[1], mount_error[2]);
  for (const auto& f : baro_faults) spec.sim.baro_faults.push_back(f);
  for (const auto& w : imu_freezes) spec.sim.imu_freezes.push_back(w);
  if (saturation[0] >= 0) {
    spec.sim.accel_saturation = saturation[0];
    spec.sim.gyro_saturation = saturation[1];
  }
  if (vibration[0] >= 0) {
    spec.sim.vibration_accel = vibration[0];
    spec.sim.vibration_hz = vibration[1];
    spec.sim.vibration_z_only = vibration_z;
  }
  const auto r = strataslam_sim::run_scenario(spec);
  std::printf("{\"scenario\":\"%s\",\"seed\":%llu,\"threads\":%d,\"passed\":%s,\"values\":{",
              json_escape(id).c_str(), static_cast<unsigned long long>(seed),
              spec.slam.runtime.threads, r.passed() ? "true" : "false");
  bool first = true;
  for (const auto& [k, v] : r.report.values) {
    // Python's json module reads NaN/Infinity; a bare "nan" would not parse.
    if (std::isfinite(v))
      std::printf("%s\"%s\":%.10g", first ? "" : ",", json_escape(k).c_str(), v);
    else
      std::printf("%s\"%s\":%s", first ? "" : ",", json_escape(k).c_str(),
                  std::isnan(v) ? "NaN" : (v > 0 ? "Infinity" : "-Infinity"));
    first = false;
  }
  std::printf("},\"failures\":[");
  first = true;
  for (const auto& f : r.failures) {
    std::printf("%s\"%s\"", first ? "" : ",", json_escape(f).c_str());
    first = false;
  }
  std::printf("]}\n");
  if (pos.size() > 3) {
    const auto w = strataslam::write_map(pos[3], r.map);
    if (!w) {
      std::fprintf(stderr, "write_map: %s\n", w.error().message.c_str());
      return 1;
    }
  }
  return 0;
}
