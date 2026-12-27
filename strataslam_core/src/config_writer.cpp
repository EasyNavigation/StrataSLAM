// A configuration written as a profile: every option, in the loader's sections and spellings, so
// that loading it gives the same configuration (a scenario's settings written beside its bag).
#include <charconv>
#include <map>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "strataslam/config/config_loader.hpp"

namespace strataslam {

namespace {

/// The shortest text that reads back as the same double.
std::string num(double v) {
  char buf[32];
  const auto r = std::to_chars(buf, buf + sizeof(buf), v);
  return std::string(buf, r.ptr);
}

/// Double-quoted, so that no string reads back as a number, a boolean or null.
std::string str(const std::string& s) {
  std::string out = "\"";
  for (const char c : s) {
    if (c == '"' || c == '\\') out += '\\';
    out += c;
  }
  return out + "\"";
}

const char* boolean(bool b) { return b ? "true" : "false"; }

const char* platform(Platform p) {
  switch (p) {
    case Platform::Ground:
      return "ground";
    case Platform::Aerial:
      return "aerial";
    case Platform::Handheld:
      break;
  }
  return "handheld";
}

const char* tri(int v) { return v == 0 ? "auto" : v == 1 ? "true" : "false"; }

const char* odometry_from(OdometryFrom o) {
  switch (o) {
    case OdometryFrom::Camera:
      return "camera";
    case OdometryFrom::Lidar:
      return "lidar";
    case OdometryFrom::External:
      return "external";
    case OdometryFrom::Auto:
      break;
  }
  return "auto";
}

const char* loop_closure_from(LoopClosureFrom l) {
  switch (l) {
    case LoopClosureFrom::Camera:
      return "camera";
    case LoopClosureFrom::Lidar:
      return "lidar";
    case LoopClosureFrom::Both:
      return "both";
    case LoopClosureFrom::Auto:
      break;
  }
  return "auto";
}

const char* level_mode(LevelMode m) {
  switch (m) {
    case LevelMode::Single:
      return "single";
    case LevelMode::Planar:
      return "planar";
    case LevelMode::Floors:
      break;
  }
  return "floors";
}

/// The options of a profile written by `profile_to_yaml` (two spaces a level), by path, in order.
std::vector<std::pair<std::string, std::string>> options(const std::string& yaml) {
  std::vector<std::pair<std::string, std::string>> out;
  std::vector<std::string> stack;
  std::istringstream in(yaml);
  for (std::string line; std::getline(in, line);) {
    const size_t indent = line.find_first_not_of(' ');
    const size_t colon = line.find(':');
    if (indent == std::string::npos || colon == std::string::npos) continue;
    stack.resize(indent / 2);
    stack.push_back(line.substr(indent, colon - indent));
    if (colon + 1 == line.size()) continue;  // a section
    std::string path;
    for (const auto& k : stack) path += (path.empty() ? "" : ".") + k;
    out.emplace_back(path, line.substr(colon + 2));
  }
  return out;
}

}  // namespace

std::vector<std::string> profile_changes(const Config& config, const Config& base) {
  std::map<std::string, std::string> before;
  for (auto& [k, v] : options(profile_to_yaml(base))) before[k] = v;
  std::vector<std::string> out;
  for (const auto& [k, v] : options(profile_to_yaml(config))) {
    const auto it = before.find(k);
    if (it != before.end() && it->second == v) continue;
    std::string line = k;
    line += ": ";
    line += v;
    out.push_back(std::move(line));
  }
  return out;
}

std::string profile_to_yaml(const Config& c) {
  std::ostringstream o;
  o << "strataslam:\n  version: " << c.version << "\n";

  const auto& r = c.robot;
  o << "robot:\n"
    << "  platform: " << platform(r.platform) << "\n"
    << "  base_frame: " << str(r.base_frame) << "\n"
    << "  odom_frame: " << str(r.odom_frame) << "\n"
    << "  map_frame: " << str(r.map_frame) << "\n";

  const auto& s = c.sensors;
  o << "sensors:\n";
  o << "  camera:\n"
    << "    enabled: " << boolean(s.camera.enabled) << "\n"
    << "    time_offset: " << num(s.camera.time_offset) << "\n"
    << "    rgb_topic: " << str(s.camera.rgb_topic) << "\n"
    << "    depth_topic: " << str(s.camera.depth_topic) << "\n"
    << "    info_topic: " << str(s.camera.info_topic) << "\n"
    << "    depth_min: " << num(s.camera.depth_min) << "\n"
    << "    depth_max: " << num(s.camera.depth_max) << "\n"
    << "    features: " << (s.camera.features == FeatureType::Xfeat ? "xfeat" : "orb") << "\n"
    << "    max_features: " << s.camera.max_features << "\n"
    << "    extra_cameras: [";
  for (size_t k = 0; k < s.camera.extra_cameras.size(); ++k) {
    const CameraTopics& t = s.camera.extra_cameras[k];
    o << (k ? ", " : "") << "{rgb_topic: " << str(t.rgb_topic)
      << ", depth_topic: " << str(t.depth_topic) << ", info_topic: " << str(t.info_topic) << "}";
  }
  o << "]\n";
  o << "  lidar:\n"
    << "    enabled: " << boolean(s.lidar.enabled) << "\n"
    << "    time_offset: " << num(s.lidar.time_offset) << "\n"
    << "    topic: " << str(s.lidar.topic) << "\n"
    << "    type: " << (s.lidar.type == LidarType::Planar ? "2d" : "3d") << "\n"
    << "    min_range: " << num(s.lidar.min_range) << "\n"
    << "    max_range: " << num(s.lidar.max_range) << "\n"
    << "    deskew: " << tri(static_cast<int>(s.lidar.deskew)) << "\n"
    << "    max_tilt_deg: " << (s.lidar.max_tilt_deg ? num(*s.lidar.max_tilt_deg) : "auto") << "\n"
    << "    keyframe_voxel: " << (s.lidar.keyframe_voxel ? num(*s.lidar.keyframe_voxel) : "auto")
    << "\n"
    << "    drop_moving: " << boolean(s.lidar.drop_moving) << "\n"
    << "    extra_topics: [";
  for (size_t k = 0; k < s.lidar.extra_topics.size(); ++k)
    o << (k ? ", " : "") << str(s.lidar.extra_topics[k]);
  o << "]\n";
  o << "  imu:\n"
    << "    enabled: " << boolean(s.imu.enabled) << "\n"
    << "    time_offset: " << num(s.imu.time_offset) << "\n"
    << "    topic: " << str(s.imu.topic) << "\n"
    << "    floor_changes: " << boolean(s.imu.floor_changes) << "\n"
    << "    backup_topic: " << str(s.imu.backup_topic) << "\n"
    << "    accel_bias: ";
  if (s.imu.accel_bias) {
    const auto& b = *s.imu.accel_bias;
    o << "[" << num(b[0]) << ", " << num(b[1]) << ", " << num(b[2]) << "]\n";
  } else {
    o << (s.imu.accel_bias_auto ? "auto" : "false") << "\n";
  }
  o << "    gravity_priors: " << tri(static_cast<int>(s.imu.gravity_priors)) << "\n"
    << "    gyro_deskew: " << tri(static_cast<int>(s.imu.gyro_deskew)) << "\n";
  o << "    noise:\n"
    << "      accel_noise_density: " << num(s.imu.noise.accel_noise_density) << "\n"
    << "      gyro_noise_density: " << num(s.imu.noise.gyro_noise_density) << "\n"
    << "      accel_random_walk: " << num(s.imu.noise.accel_random_walk) << "\n"
    << "      gyro_random_walk: " << num(s.imu.noise.gyro_random_walk) << "\n";
  o << "  barometer:\n"
    << "    enabled: " << boolean(s.barometer.enabled) << "\n"
    << "    time_offset: " << num(s.barometer.time_offset) << "\n"
    << "    topic: " << str(s.barometer.topic) << "\n"
    << "    reference_topic: " << str(s.barometer.reference_topic) << "\n"
    << "    temperature_k: " << num(s.barometer.temperature_k) << "\n"
    << "    settle_time_s: " << num(s.barometer.settle_time_s) << "\n"
    << "    max_vertical_speed: " << num(s.barometer.max_vertical_speed) << "\n"
    << "    jump_margin_m: " << num(s.barometer.jump_margin_m) << "\n"
    << "    step_confirm_s: " << num(s.barometer.step_confirm_s) << "\n";
  o << "  external_odometry:\n"
    << "    enabled: " << boolean(s.external_odometry.enabled) << "\n"
    << "    time_offset: " << num(s.external_odometry.time_offset) << "\n"
    << "    topic: " << str(s.external_odometry.topic) << "\n"
    << "    frame: " << str(s.external_odometry.frame) << "\n"
    << "    prior: " << tri(static_cast<int>(s.external_odometry.prior)) << "\n";
  o << "  gnss:\n"
    << "    enabled: " << boolean(s.gnss.enabled) << "\n"
    << "    correct_map: " << boolean(s.gnss.correct_map) << "\n"
    << "    time_offset: " << num(s.gnss.time_offset) << "\n"
    << "    topic: " << str(s.gnss.topic) << "\n";

  const auto& f = c.fusion;
  o << "fusion:\n"
    << "  odometry_from: " << odometry_from(f.odometry_from) << "\n"
    << "  loop_closure_from: " << loop_closure_from(f.loop_closure_from) << "\n";
  // Written only when it was set: written, it is a choice, and without a camera a warning.
  if (f.colorize_cloud_explicit) o << "  colorize_cloud: " << boolean(f.colorize_cloud) << "\n";
  o << "  colorize_views: " << f.colorize_views << "\n"
    << "  colorize_image_scale: " << num(f.colorize_image_scale) << "\n"
    << "  colorize_memory_mb: " << f.colorize_memory_mb << "\n"
    << "  vocabulary: " << str(f.vocabulary) << "\n";

  const auto& m = c.multifloor;
  o << "multifloor:\n"
    << "  mode: " << level_mode(m.mode) << "\n"
    << "  floor_height_prior: " << (m.floor_height_prior ? num(*m.floor_height_prior) : "null")
    << "\n"
    << "  split_on_tracking_loss: " << boolean(m.split_on_tracking_loss) << "\n"
    << "  tracking_loss_timeout: " << num(m.tracking_loss_timeout) << "\n"
    << "  min_vertical_change: " << num(m.min_vertical_change) << "\n";

  const auto& out = c.output;
  o << "output:\n"
    << "  map_dir: " << str(out.map_dir) << "\n"
    << "  voxel_size: " << num(out.voxel_size) << "\n"
    << "  keyframe_translation: " << num(out.keyframe_translation) << "\n"
    << "  keyframe_rotation_deg: " << num(out.keyframe_rotation_deg) << "\n"
    << "  publish_tf: " << boolean(out.publish_tf) << "\n"
    << "  fuse_on_save: " << boolean(out.fuse_on_save) << "\n"
    << "  grid: " << boolean(out.grid) << "\n"
    << "  traversability:\n"
    << "    enabled: " << boolean(out.traversability.enabled) << "\n"
    << "    max_step: " << num(out.traversability.max_step) << "\n"
    << "    max_slope_deg: " << num(out.traversability.max_slope_deg) << "\n"
    << "    max_roughness: " << num(out.traversability.max_roughness) << "\n"
    << "    height: " << num(out.traversability.height) << "\n"
    << "    width: " << num(out.traversability.width) << "\n"
    << "  autosave_period_s: " << num(out.autosave_period_s) << "\n"
    << "  load_map: " << str(out.load_map) << "\n"
    << "  start_floor: " << out.start_floor << "\n"
    << "  localization_only: " << boolean(out.localization_only) << "\n";

  o << "runtime:\n"
    << "  seed: " << c.runtime.seed << "\n"
    << "  threads: " << c.runtime.threads << "\n";
  return o.str();
}

}  // namespace strataslam
