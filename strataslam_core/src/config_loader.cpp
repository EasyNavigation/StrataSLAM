#include "strataslam/config/config_loader.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <initializer_list>
#include <set>
#include <sstream>
#include <utility>

namespace strataslam {

std::string Diagnostic::format() const {
  return path.empty() ? "config error: " + message : "config error: " + path + ": " + message;
}

namespace {

struct Diagnostics {
  std::vector<Diagnostic> errors;
  std::vector<Diagnostic> warnings;
  void error(const std::string& path, const std::string& msg) { errors.push_back({path, msg}); }
  void warn(const std::string& path, const std::string& msg) { warnings.push_back({path, msg}); }
  std::set<std::string>* keys =
      nullptr;  ///< when set, every key path a section knows (profile_keys())
};

size_t edit_distance(const std::string& a, const std::string& b) {
  std::vector<size_t> prev(b.size() + 1), cur(b.size() + 1);
  for (size_t j = 0; j <= b.size(); ++j) prev[j] = j;
  for (size_t i = 1; i <= a.size(); ++i) {
    cur[0] = i;
    for (size_t j = 1; j <= b.size(); ++j) {
      const size_t sub = prev[j - 1] + (a[i - 1] == b[j - 1] ? 0 : 1);
      cur[j] = std::min({prev[j] + 1, cur[j - 1] + 1, sub});
    }
    std::swap(prev, cur);
  }
  return prev[b.size()];
}

/// Typed, key-tracking view over a YAML mapping. `finish()` reports unknown keys.
class Section {
 public:
  Section(const YAML::Node& node, std::string path, Diagnostics* diag)
      : node_(node), path_(std::move(path)), diag_(diag) {
    if (node_.IsDefined() && !node_.IsNull() && !node_.IsMap()) {
      // The top level is reported once, by the loader ("the profile must be a YAML map").
      if (!path_.empty()) diag_->error(path_, "expected a map");
      node_ = YAML::Node();
    }
  }

  const std::string& path() const { return path_; }
  bool present(const char* key) {
    known_.insert(key);
    return node_.IsMap() && node_[key].IsDefined();
  }
  std::string child_path(const char* key) const { return path_.empty() ? key : path_ + "." + key; }

  Section sub(const char* key) {
    known_.insert(key);
    YAML::Node n = node_.IsMap() ? node_[key] : YAML::Node();
    return Section(n, child_path(key), diag_);
  }
  bool has_sub(const char* key) {
    known_.insert(key);
    return node_.IsMap() && node_[key].IsDefined();
  }

  template <typename T>
  void get(const char* key, T& out) {
    known_.insert(key);
    if (!node_.IsMap()) return;
    YAML::Node n = node_[key];
    if (!n.IsDefined()) return;
    if (!n.IsScalar()) {
      diag_->error(child_path(key), "expected a scalar value");
      return;
    }
    try {
      out = n.as<T>();
    } catch (const YAML::Exception&) {
      diag_->error(child_path(key), std::string("invalid value: \"") + n.Scalar() + "\"");
    }
  }

  void get(const char* key, std::optional<double>& out) {
    known_.insert(key);
    if (!node_.IsMap()) return;
    YAML::Node n = node_[key];
    if (!n.IsDefined()) return;
    if (n.IsNull() || n.Scalar() == "null" || n.Scalar() == "~") {
      out.reset();
      return;
    }
    if (!n.IsScalar()) {
      diag_->error(child_path(key), "expected a scalar value");
      return;
    }
    try {
      out = n.as<double>();
    } catch (const YAML::Exception&) {
      diag_->error(child_path(key), std::string("invalid value: \"") + n.Scalar() + "\"");
    }
  }

  /// The text of a scalar value; none for a list, a map or an absent key.
  std::optional<std::string> scalar(const char* key) {
    known_.insert(key);
    if (!node_.IsMap()) return std::nullopt;
    YAML::Node n = node_[key];
    if (!n.IsDefined() || !n.IsScalar()) return std::nullopt;
    return n.Scalar();
  }

  /// A list of three numbers, `[x, y, z]`.
  void get(const char* key, std::array<double, 3>& out) {
    known_.insert(key);
    if (!node_.IsMap()) return;
    YAML::Node n = node_[key];
    if (!n.IsDefined()) return;
    if (!n.IsSequence() || n.size() != 3) {
      diag_->error(child_path(key), "expected a list of three numbers, [x, y, z]");
      return;
    }
    try {
      for (size_t k = 0; k < 3; ++k) out[k] = n[k].as<double>();
    } catch (const YAML::Exception&) {
      diag_->error(child_path(key), "expected a list of three numbers, [x, y, z]");
    }
  }

  /// A list of strings, `[a, b]`.
  void get(const char* key, std::vector<std::string>& out) {
    known_.insert(key);
    if (!node_.IsMap()) return;
    YAML::Node n = node_[key];
    if (!n.IsDefined() || n.IsNull()) return;
    if (!n.IsSequence()) {
      diag_->error(child_path(key), "expected a list of names, [a, b]");
      return;
    }
    std::vector<std::string> v;
    for (const auto& e : n) {
      if (!e.IsScalar()) {
        diag_->error(child_path(key), "expected a list of names, [a, b]");
        return;
      }
      v.push_back(e.Scalar());
    }
    out = std::move(v);
  }

  /// A list of maps, each a section of its own (`key[i]`). Its keys are not profile keys.
  std::vector<Section> list(const char* key) {
    known_.insert(key);
    std::vector<Section> out;
    if (!node_.IsMap()) return out;
    YAML::Node n = node_[key];
    if (!n.IsDefined() || n.IsNull()) return out;
    if (!n.IsSequence()) {
      diag_->error(child_path(key), "expected a list, one item for each");
      return out;
    }
    for (size_t i = 0; i < n.size(); ++i)
      out.emplace_back(n[i], child_path(key) + "[" + std::to_string(i) + "]", diag_);
    return out;
  }

  template <typename E>
  void get_enum(const char* key, E& out, std::initializer_list<std::pair<const char*, E>> table) {
    known_.insert(key);
    if (!node_.IsMap()) return;
    YAML::Node n = node_[key];
    if (!n.IsDefined()) return;
    const std::string s = n.IsScalar() ? n.Scalar() : "";
    std::string allowed;
    for (const auto& kv : table) {
      if (s == kv.first) {
        out = kv.second;
        return;
      }
      allowed += (allowed.empty() ? "" : ", ") + std::string(kv.first);
    }
    diag_->error(child_path(key), "invalid value: \"" + s + "\" (allowed: " + allowed + ")");
  }

  /// A key that profiles no longer have: an error that says what to write instead (not listed by
  /// profile_keys()).
  void removed(const char* key, const std::string& instead) {
    removed_.insert(key);
    if (node_.IsMap() && node_[key].IsDefined())
      diag_->error(child_path(key), "removed: " + instead);
  }

  void finish() {
    if (diag_->keys) {
      for (const auto& k : known_) diag_->keys->insert(child_path(k.c_str()));
    }
    if (!node_.IsMap()) return;
    for (const auto& kv : node_) {
      if (!kv.first.IsScalar()) {  // `? {a: 1} : x` (a complex key): not a profile key
        diag_->error(path_.empty() ? std::string("(root)") : path_, "keys must be plain names");
        continue;
      }
      const std::string key = kv.first.as<std::string>();
      if (known_.count(key) || removed_.count(key)) continue;
      std::string msg = "unknown key";
      size_t best = 3;
      std::string suggestion;
      for (const auto& k : known_) {
        const size_t d = edit_distance(key, k);
        if (d < best) {
          best = d;
          suggestion = k;
        }
      }
      if (!suggestion.empty()) msg += "; did you mean \"" + suggestion + "\"?";
      diag_->error(child_path(key.c_str()), msg);
    }
  }

 private:
  YAML::Node node_;
  std::string path_;
  Diagnostics* diag_;
  std::set<std::string> known_;
  std::set<std::string> removed_;
};

void check_positive(Diagnostics* d, const std::string& path, double v) {
  if (!(v > 0.0)) d->error(path, "must be positive");
}

void parse_robot(Section s, RobotConfig& r) {
  s.get_enum("platform", r.platform,
             {{"handheld", Platform::Handheld},
              {"ground", Platform::Ground},
              {"aerial", Platform::Aerial}});
  s.get("base_frame", r.base_frame);
  s.get("odom_frame", r.odom_frame);
  s.get("map_frame", r.map_frame);
  s.finish();
}

/// A sensor's clock against the others': within a second, a stamp's error and not another clock.
void check_time_offset(Diagnostics* d, const std::string& path, double v) {
  if (!(std::abs(v) <= 1.0)) d->error(path, "s, at most 1 either way (another clock is no offset)");
}

void parse_camera(Section s, CameraConfig& c, Diagnostics* d) {
  c.enabled = true;  // a present section means enabled unless stated otherwise
  s.get("enabled", c.enabled);
  s.removed("preset",
            "camera presets were removed (ADR-0053): write the camera's topics, depth range and "
            "IMU in the profile "
            "(docs/user/profiles.md lists the values of the tested cameras)");
  s.get("rgb_topic", c.rgb_topic);
  s.get("depth_topic", c.depth_topic);
  s.get("info_topic", c.info_topic);
  s.get("depth_min", c.depth_min);
  s.get("depth_max", c.depth_max);
  s.get_enum("features", c.features, {{"orb", FeatureType::Orb}, {"xfeat", FeatureType::Xfeat}});
  s.get("max_features", c.max_features);
  if (c.enabled) {
    const char* topics[] = {"rgb_topic", "depth_topic", "info_topic"};
    const std::string* vals[] = {&c.rgb_topic, &c.depth_topic, &c.info_topic};
    for (int i = 0; i < 3; ++i) {
      if (vals[i]->empty()) {
        d->error(s.child_path(topics[i]), "required");
      }
    }
    check_positive(d, s.child_path("depth_min"), c.depth_min);
    if (!(c.depth_min < c.depth_max)) {
      d->error(s.child_path("depth_min"), "must be less than depth_max");
    }
    if (c.max_features <= 0) d->error(s.child_path("max_features"), "must be positive");
  }
  std::set<std::string> depths{c.depth_topic};
  c.extra_cameras.clear();
  for (Section& e : s.list("extra_cameras")) {
    CameraTopics t;
    std::string* vals[] = {&t.rgb_topic, &t.depth_topic, &t.info_topic};
    const char* topics[] = {"rgb_topic", "depth_topic", "info_topic"};
    for (int i = 0; i < 3; ++i) {
      e.get(topics[i], *vals[i]);
      if (c.enabled && vals[i]->empty()) d->error(e.child_path(topics[i]), "required");
    }
    if (c.enabled && !t.depth_topic.empty() && !depths.insert(t.depth_topic).second)
      d->error(e.child_path("depth_topic"), "\"" + t.depth_topic + "\" is another camera's");
    e.finish();
    c.extra_cameras.push_back(std::move(t));
  }
  if (c.enabled && !c.extra_cameras.empty() && c.features != FeatureType::Orb)
    d->error(s.child_path("extra_cameras"),
             "only with features: orb: the others come from outside, of one camera");
  s.get("time_offset", c.time_offset);
  check_time_offset(d, s.child_path("time_offset"), c.time_offset);
  s.finish();
}

void parse_lidar(Section s, LidarConfig& l, Diagnostics* d) {
  l.enabled = true;
  s.get("enabled", l.enabled);
  s.get("topic", l.topic);
  s.get_enum("type", l.type, {{"3d", LidarType::ThreeD}, {"2d", LidarType::Planar}});
  s.get("min_range", l.min_range);
  s.get("max_range", l.max_range);
  s.get_enum(
      "deskew", l.deskew,
      {{"auto", DeskewMode::Auto}, {"true", DeskewMode::True}, {"false", DeskewMode::False}});
  const auto auto_or = [&](const char* key, std::optional<double>& value, const auto& valid,
                           const char* wanted) {
    if (!s.present(key)) return;
    const auto v = s.scalar(key);
    char* end = nullptr;
    const double x = v ? std::strtod(v->c_str(), &end) : 0.0;
    if (v && end != v->c_str() && *end == '\0' && valid(x))
      value = x;
    else if (!v || *v != "auto")
      d->error(s.child_path(key), wanted);
  };
  auto_or(
      "max_tilt_deg", l.max_tilt_deg, [](double x) { return x > 0.0 && x <= 90.0; },
      "auto or degrees, more than 0 and at most 90");
  auto_or(
      "keyframe_voxel", l.keyframe_voxel, [](double x) { return x >= 0.02 && x <= 1.0; },
      "auto or m, from 0.02 to 1");
  s.get("drop_moving", l.drop_moving);
  if (l.enabled && l.drop_moving && l.type == LidarType::Planar)
    d->warn(s.child_path("drop_moving"), "not used: it needs a 3D LiDAR");
  if (l.enabled) {
    if (l.topic.empty()) d->error(s.child_path("topic"), "required");
    if (l.min_range < 0.0) d->error(s.child_path("min_range"), "must not be negative");
    if (!(l.min_range < l.max_range)) {
      d->error(s.child_path("min_range"), "must be less than max_range");
    }
  }
  s.get("time_offset", l.time_offset);
  check_time_offset(d, s.child_path("time_offset"), l.time_offset);
  s.get("extra_topics", l.extra_topics);
  if (l.enabled && !l.extra_topics.empty()) {
    const std::string at = s.child_path("extra_topics");
    if (l.type != LidarType::ThreeD)
      d->error(at, "only with a 3D LiDAR (type: 3d): a planar scanner's sweeps are not merged");
    std::set<std::string> seen{l.topic};
    for (const auto& t : l.extra_topics) {
      if (t.empty())
        d->error(at, "a topic must not be empty");
      else if (t == l.topic)
        d->error(at, "\"" + t + "\" is the primary's topic");
      else if (!seen.insert(t).second)
        d->error(at, "\"" + t + "\" is listed twice");
    }
  }
  s.finish();
}

void parse_imu(Section s, ImuConfig& i, Diagnostics* d) {
  i.enabled = true;
  s.get("enabled", i.enabled);
  s.get("topic", i.topic);
  s.get("floor_changes", i.floor_changes);
  if (const auto v = s.scalar("accel_bias")) {
    if (*v == "auto")
      i.accel_bias_auto = true;
    else if (*v == "false")
      i.accel_bias_auto = false;
    else
      d->error(s.child_path("accel_bias"),
               "expected a list of three numbers, [x, y, z], auto or false");
  } else if (s.present("accel_bias")) {
    i.accel_bias_auto = false;  // given: it is the calibration
    std::array<double, 3> b{0.0, 0.0, 0.0};
    s.get("accel_bias", b);
    i.accel_bias = b;
    for (double v : b)
      if (!(std::abs(v) <= 2.0))
        d->error(s.child_path("accel_bias"),
                 "m/s^2, at most 2 per axis: a larger offset is no bias (is the unit right?)");
  }
  s.get_enum(
      "gyro_deskew", i.gyro_deskew,
      {{"auto", DeskewMode::Auto}, {"true", DeskewMode::True}, {"false", DeskewMode::False}});
  s.get_enum("gravity_priors", i.gravity_priors,
             {{"auto", GravityPriors::Auto},
              {"true", GravityPriors::True},
              {"false", GravityPriors::False}});
  s.removed("noise_preset",
            "camera presets were removed (ADR-0053): give the IMU noise in `noise:` (or leave it "
            "out for the "
            "nominal values)");
  if (s.has_sub("noise")) {
    Section n = s.sub("noise");
    n.get("accel_noise_density", i.noise.accel_noise_density);
    n.get("gyro_noise_density", i.noise.gyro_noise_density);
    n.get("accel_random_walk", i.noise.accel_random_walk);
    n.get("gyro_random_walk", i.noise.gyro_random_walk);
    n.finish();
    const std::pair<const char*, double> vals[] = {
        {"accel_noise_density", i.noise.accel_noise_density},
        {"gyro_noise_density", i.noise.gyro_noise_density},
        {"accel_random_walk", i.noise.accel_random_walk},
        {"gyro_random_walk", i.noise.gyro_random_walk}};
    for (const auto& kv : vals) check_positive(d, n.child_path(kv.first), kv.second);
  }
  if (i.enabled && i.topic.empty()) d->error(s.child_path("topic"), "required");
  s.get("time_offset", i.time_offset);
  check_time_offset(d, s.child_path("time_offset"), i.time_offset);
  s.get("backup_topic", i.backup_topic);
  if (i.enabled && !i.backup_topic.empty() && i.backup_topic == i.topic)
    d->error(s.child_path("backup_topic"), "is the primary's topic");
  s.finish();
}

void parse_barometer(Section s, BarometerConfig& b, Diagnostics* d) {
  b.enabled = true;
  s.get("enabled", b.enabled);
  s.get("topic", b.topic);
  s.get("reference_topic", b.reference_topic);
  s.get("temperature_k", b.temperature_k);
  s.get("settle_time_s", b.settle_time_s);
  s.get("max_vertical_speed", b.max_vertical_speed);
  s.get("jump_margin_m", b.jump_margin_m);
  s.get("step_confirm_s", b.step_confirm_s);
  if (b.enabled) {
    if (b.topic.empty()) d->error(s.child_path("topic"), "required");
    check_positive(d, s.child_path("temperature_k"), b.temperature_k);
    check_positive(d, s.child_path("settle_time_s"), b.settle_time_s);
    // 0 turns the rate gate off (ADR-0155); a negative speed would hold every sample.
    if (!(b.max_vertical_speed >= 0.0))
      d->error(s.child_path("max_vertical_speed"), "must be 0 (no gate) or positive");
    check_positive(d, s.child_path("jump_margin_m"), b.jump_margin_m);
    check_positive(d, s.child_path("step_confirm_s"), b.step_confirm_s);
  }
  s.get("time_offset", b.time_offset);
  check_time_offset(d, s.child_path("time_offset"), b.time_offset);
  s.finish();
}

void parse_external_odometry(Section s, ExternalOdometryConfig& e, Diagnostics* d) {
  e.enabled = true;
  s.get("enabled", e.enabled);
  s.get("topic", e.topic);
  s.get("frame", e.frame);
  s.get_enum("prior", e.prior,
             {{"auto", OdometryPrior::Auto},
              {"true", OdometryPrior::True},
              {"false", OdometryPrior::False}});
  if (e.enabled && e.topic.empty() == e.frame.empty()) {
    d->error(s.path(),
             "needs either a topic (nav_msgs/Odometry) or a frame (TF frame -> robot.base_frame)");
  }
  s.get("time_offset", e.time_offset);
  check_time_offset(d, s.child_path("time_offset"), e.time_offset);
  s.finish();
}

void parse_gnss(Section s, GnssConfig& g, Diagnostics* d) {
  g.enabled = true;
  s.get("enabled", g.enabled);
  s.get("topic", g.topic);
  if (g.enabled && g.topic.empty()) d->error(s.path(), "needs a topic (sensor_msgs/NavSatFix)");
  s.get("correct_map", g.correct_map);
  s.get("time_offset", g.time_offset);
  check_time_offset(d, s.child_path("time_offset"), g.time_offset);
  s.finish();
}

void parse_sensors(Section ms, Config& cfg, Diagnostics* d) {
  if (ms.has_sub("camera")) parse_camera(ms.sub("camera"), cfg.sensors.camera, d);
  if (ms.has_sub("lidar")) parse_lidar(ms.sub("lidar"), cfg.sensors.lidar, d);
  if (ms.has_sub("imu")) parse_imu(ms.sub("imu"), cfg.sensors.imu, d);
  if (ms.has_sub("barometer")) parse_barometer(ms.sub("barometer"), cfg.sensors.barometer, d);
  if (ms.has_sub("external_odometry")) {
    parse_external_odometry(ms.sub("external_odometry"), cfg.sensors.external_odometry, d);
  }
  if (ms.has_sub("gnss")) parse_gnss(ms.sub("gnss"), cfg.sensors.gnss, d);
  ms.finish();
}

void parse_fusion(Section s, FusionConfig& f) {
  s.get_enum("odometry_from", f.odometry_from,
             {{"auto", OdometryFrom::Auto},
              {"camera", OdometryFrom::Camera},
              {"lidar", OdometryFrom::Lidar},
              {"external", OdometryFrom::External}});
  s.get_enum("loop_closure_from", f.loop_closure_from,
             {{"auto", LoopClosureFrom::Auto},
              {"camera", LoopClosureFrom::Camera},
              {"lidar", LoopClosureFrom::Lidar},
              {"both", LoopClosureFrom::Both}});
  f.colorize_cloud_explicit = s.present("colorize_cloud");
  s.get("colorize_cloud", f.colorize_cloud);
  s.get("colorize_views", f.colorize_views);
  s.get("colorize_image_scale", f.colorize_image_scale);
  s.get("colorize_memory_mb", f.colorize_memory_mb);
  s.get("vocabulary", f.vocabulary);
  s.finish();
}

void parse_multifloor(Section s, MultifloorConfig& m, Diagnostics* d) {
  const bool has_enabled = s.present("enabled"), has_mode = s.present("mode");
  s.get("enabled", m.enabled);
  s.get_enum("mode", m.mode,
             {{"floors", LevelMode::Floors},
              {"single", LevelMode::Single},
              {"planar", LevelMode::Planar}});
  if (has_enabled && has_mode && m.enabled != (m.mode == LevelMode::Floors)) {
    d->error(s.child_path("enabled"),
             "contradicts mode (enabled: false is mode: single; give only mode)");
  }
  if (has_enabled && !has_mode && !m.enabled) m.mode = LevelMode::Single;
  m.enabled = m.mode == LevelMode::Floors;
  s.get("floor_height_prior", m.floor_height_prior);
  s.get("split_on_tracking_loss", m.split_on_tracking_loss);
  s.get("tracking_loss_timeout", m.tracking_loss_timeout);
  s.get("min_vertical_change", m.min_vertical_change);
  if (m.floor_height_prior)
    check_positive(d, s.child_path("floor_height_prior"), *m.floor_height_prior);
  check_positive(d, s.child_path("tracking_loss_timeout"), m.tracking_loss_timeout);
  check_positive(d, s.child_path("min_vertical_change"), m.min_vertical_change);
  s.finish();
}

void parse_traversability(Section s, TraversabilityOutput& t, Diagnostics* d) {
  s.get("enabled", t.enabled);
  s.get("max_step", t.max_step);
  s.get("max_slope_deg", t.max_slope_deg);
  s.get("max_roughness", t.max_roughness);
  s.get("height", t.height);
  s.get("width", t.width);
  check_positive(d, s.child_path("max_step"), t.max_step);
  if (!(t.max_slope_deg > 0.0 && t.max_slope_deg < 90.0))
    d->error(s.child_path("max_slope_deg"), "must be in (0, 90)");
  check_positive(d, s.child_path("max_roughness"), t.max_roughness);
  check_positive(d, s.child_path("height"), t.height);
  check_positive(d, s.child_path("width"), t.width);
  s.finish();
}

void parse_output(Section s, OutputConfig& o, Diagnostics* d) {
  s.get("map_dir", o.map_dir);
  s.get("voxel_size", o.voxel_size);
  s.get("keyframe_translation", o.keyframe_translation);
  s.get("keyframe_rotation_deg", o.keyframe_rotation_deg);
  s.get("publish_tf", o.publish_tf);
  s.get("fuse_on_save", o.fuse_on_save);
  s.get("grid", o.grid);
  parse_traversability(s.sub("traversability"), o.traversability, d);
  s.get("autosave_period_s", o.autosave_period_s);
  s.get("load_map", o.load_map);
  s.get("start_floor", o.start_floor);
  s.get("localization_only", o.localization_only);
  if (o.localization_only && o.load_map.empty())
    d->error(s.child_path("localization_only"), "localizes on a saved map: set load_map");
  if (o.start_floor < -1) d->error(s.child_path("start_floor"), "must be -1 (any) or a floor id");
  if (o.start_floor >= 0 && o.load_map.empty())
    d->error(s.child_path("start_floor"), "is the floor of a loaded map: set load_map");
  if (o.map_dir.empty()) d->error(s.child_path("map_dir"), "must not be empty");
  if (!(o.voxel_size >= 0.005 && o.voxel_size <= 1.0)) {
    d->error(s.child_path("voxel_size"), "must be in [0.005, 1.0]");
  }
  check_positive(d, s.child_path("keyframe_translation"), o.keyframe_translation);
  if (!(o.keyframe_rotation_deg > 0.0 && o.keyframe_rotation_deg <= 180.0)) {
    d->error(s.child_path("keyframe_rotation_deg"), "must be in (0, 180]");
  }
  if (!(o.autosave_period_s == 0.0 ||
        (o.autosave_period_s >= 10.0 && o.autosave_period_s <= 86400.0)))
    d->error(s.child_path("autosave_period_s"), "must be 0 (never) or in [10, 86400] s");
  if (o.localization_only) {
    // Not said of the default, which a saved map's profile has written out.
    if (o.autosave_period_s != 0.0 && o.autosave_period_s != OutputConfig().autosave_period_s)
      d->warn(s.child_path("autosave_period_s"),
              "not used with localization_only: the map is frozen, nothing is saved");
    o.autosave_period_s = 0.0;
  }
  s.finish();
}

void parse_runtime(Section s, RuntimeConfig& r, Diagnostics* d) {
  s.get("seed", r.seed);
  s.get("threads", r.threads);
  if (r.threads < 0) d->error(s.child_path("threads"), "must not be negative");
  s.finish();
}

void cross_validate(const Config& c, Diagnostics* d) {
  const auto& s = c.sensors;
  if (!s.camera.enabled && !s.lidar.enabled) {
    d->error("sensors", "at least one sensor must be enabled (camera or lidar)");
  }
  const auto require = [&](bool cond, const char* path, const char* value, const char* needs) {
    if (!cond) {
      d->error(path, std::string("\"") + value + "\" requires " + needs + ": true");
    }
  };
  switch (c.fusion.odometry_from) {
    case OdometryFrom::Camera:
      require(s.camera.enabled, "fusion.odometry_from", "camera", "sensors.camera.enabled");
      break;
    case OdometryFrom::Lidar:
      require(s.lidar.enabled, "fusion.odometry_from", "lidar", "sensors.lidar.enabled");
      break;
    case OdometryFrom::External:
      d->error("fusion.odometry_from",
               "\"external\" is not an odometry source: the external odometry is the motion prior "
               "of the tracking (keep odometry_from camera, lidar or auto; with a LiDAR, "
               "external_odometry.prior: true)");
      break;
    case OdometryFrom::Auto:
      break;
  }
  // A planar scanner measures the motion in its plane only: the robot must move in it (ADR-0066).
  if (s.lidar.enabled && s.lidar.type == LidarType::Planar &&
      c.robot.platform != Platform::Ground) {
    d->error(
        "sensors.lidar.type",
        "\"2d\" requires robot.platform: ground (a planar scan measures x, y and heading only)");
  }
  if (s.external_odometry.enabled && !resolve_modes(c).odometry_prior) {
    d->warn("sensors.external_odometry",
            s.external_odometry.prior == OdometryPrior::False
                ? "prior: false: it is not used"
                : "with LiDAR odometry it is used only with prior: true (the LiDAR's motion prior, "
                  "carrying the pose through a loss; ADR-0071)");
  }
  switch (c.fusion.loop_closure_from) {
    case LoopClosureFrom::Camera:
      require(s.camera.enabled, "fusion.loop_closure_from", "camera", "sensors.camera.enabled");
      break;
    case LoopClosureFrom::Lidar:
      require(s.lidar.enabled, "fusion.loop_closure_from", "lidar", "sensors.lidar.enabled");
      break;
    case LoopClosureFrom::Both:
      require(s.camera.enabled, "fusion.loop_closure_from", "both", "sensors.camera.enabled");
      require(s.lidar.enabled, "fusion.loop_closure_from", "both", "sensors.lidar.enabled");
      break;
    case LoopClosureFrom::Auto:
      break;
  }
  // Only when asked for: it is on by default, and a LiDAR-only profile need not say no (audit
  // A7-06).
  if (c.fusion.colorize_views < 0 || c.fusion.colorize_views > 32)
    d->error("fusion.colorize_views", "must be in [0, 32] (0: each keyframe's own image only)");
  {
    // 1/n of the image in each direction: every n-th pixel (n = 1..4). 0.333 is a third.
    const double sc = c.fusion.colorize_image_scale, n = sc > 0 ? 1.0 / sc : 0.0;
    if (!(n >= 1.0 && n <= 4.0 && std::abs(n - std::round(n)) < 0.01))
      d->error("fusion.colorize_image_scale", "must be 1, 0.5, 0.333 or 0.25");
  }
  if (c.fusion.colorize_memory_mb < 1)
    d->error("fusion.colorize_memory_mb", "must be at least 1 (colorize_views: 0 keeps no image)");
  if (c.fusion.colorize_cloud && c.fusion.colorize_cloud_explicit && !s.camera.enabled) {
    d->warn("fusion.colorize_cloud", "without an enabled camera the cloud is not colourized");
  }
  if (c.multifloor.mode == LevelMode::Planar && c.robot.platform != Platform::Ground) {
    d->error(
        "multifloor.mode",
        "\"planar\" requires robot.platform: ground (a hand-held or flying sensor changes height)");
  }
  if (!c.output.load_map.empty() && resolve_modes(c).odometry != OdometrySource::Lidar)
    d->error("output.load_map", "needs the LiDAR's odometry (fusion.odometry_from: auto or lidar)");
  // Asked for and not used (audit NODO-16).
  if (c.output.localization_only && c.output.fuse_on_save)
    d->warn("output.fuse_on_save", "not used with localization_only: nothing is saved");
  if (c.output.localization_only && c.output.traversability.enabled)
    d->warn("output.traversability", "not used with localization_only: nothing is saved");
  if (c.output.traversability.enabled && !c.output.grid)
    d->warn("output.traversability",
            "without output.grid it does not know the cells the rays crossed: fewer are free");
  if (s.imu.gyro_deskew == DeskewMode::True &&
      !(s.imu.enabled && s.lidar.enabled && s.lidar.deskew != DeskewMode::False))
    d->warn("sensors.imu.gyro_deskew",
            "not used: it needs the IMU and a LiDAR with its deskew (sensors.lidar.deskew)");
  if (!s.imu.enabled && !s.imu.backup_topic.empty())
    d->warn("sensors.imu.backup_topic", "not used without the IMU (sensors.imu.enabled)");
  if (!s.imu.enabled && s.imu.gravity_priors == GravityPriors::True)
    d->warn("sensors.imu.gravity_priors", "not used without the IMU (sensors.imu.enabled)");
  if (c.robot.platform == Platform::Aerial && !s.imu.enabled) {
    d->warn("robot.platform",
            "aerial platform without an IMU: the flight estimate is not reliable (strong warning)");
  }
}

/// The sections of a profile, in order; `top` is the document's root section.
void parse_root(Section& top, const YAML::Node& root, const char* head_key, Config& cfg,
                Diagnostics* d) {
  Section head = top.sub(head_key);
  head.get("version", cfg.version);
  head.finish();
  if (!root[head_key].IsDefined()) {
    d->error("strataslam", "required section is missing");
  } else if (cfg.version != 1) {
    d->error(std::string(head_key) + ".version", "unsupported profile version (supported: 1)");
  }
  parse_robot(top.sub("robot"), cfg.robot);
  parse_sensors(top.sub("sensors"), cfg, d);
  parse_fusion(top.sub("fusion"), cfg.fusion);
  parse_multifloor(top.sub("multifloor"), cfg.multifloor, d);
  parse_output(top.sub("output"), cfg.output, d);
  parse_runtime(top.sub("runtime"), cfg.runtime, d);
  top.finish();
}

}  // namespace

std::vector<std::string> profile_keys() {
  // Every section present, so that every parser runs and says which keys it knows; the sensors are
  // disabled, so nothing is required of them. A sensor section added to the loader shows up here by
  // its name (`has_sub`).
  const YAML::Node root = YAML::Load(
      "{strataslam: {version: 1}, robot: {}, sensors: {camera: {enabled: false}, lidar: {enabled: "
      "false}, "
      "imu: {enabled: false, noise: {}}, barometer: {enabled: false}, external_odometry: {enabled: "
      "false}, gnss: {enabled: false}}, "
      "fusion: {}, multifloor: {}, output: {}, runtime: {}}");
  std::set<std::string> keys;
  Diagnostics d;
  d.keys = &keys;
  Config cfg;
  Section top(root, "", &d);
  parse_root(top, root, "strataslam", cfg, &d);
  return {keys.begin(), keys.end()};
}

ResolvedModes resolve_modes(const Config& c) {
  const auto& s = c.sensors;
  ResolvedModes m{};
  switch (c.fusion.odometry_from) {
    case OdometryFrom::Camera:
      m.odometry = OdometrySource::Camera;
      break;
    case OdometryFrom::Lidar:
      m.odometry = OdometrySource::Lidar;
      break;
    case OdometryFrom::External:
      m.odometry = OdometrySource::External;
      break;
    case OdometryFrom::Auto:  // the external odometry is a prior of the camera, never the odometry
      m.odometry = s.lidar.enabled ? OdometrySource::Lidar : OdometrySource::Camera;
      break;
  }
  const auto& ext = s.external_odometry;
  m.odometry_prior = ext.enabled && m.odometry != OdometrySource::External &&
                     (ext.prior == OdometryPrior::True ||
                      (ext.prior == OdometryPrior::Auto && m.odometry == OdometrySource::Camera));
  m.verify_loop_with_lidar = false;
  switch (c.fusion.loop_closure_from) {
    case LoopClosureFrom::Camera:
      m.loop_closure = LoopSource::Camera;
      break;
    case LoopClosureFrom::Lidar:
      m.loop_closure = LoopSource::Lidar;
      break;
    case LoopClosureFrom::Both:
      m.loop_closure = LoopSource::Both;
      break;
    case LoopClosureFrom::Auto:
      if (s.camera.enabled && s.lidar.enabled) {
        m.loop_closure = LoopSource::Camera;
        m.verify_loop_with_lidar = true;
      } else {
        m.loop_closure = s.lidar.enabled ? LoopSource::Lidar : LoopSource::Camera;
      }
      break;
  }
  // A flying robot's accelerometer offset is seldom measured against the floors (out of reach): its
  // gravity neither holds the keyframes nor bounds the LiDAR tightly (ADR-0189).
  const bool aerial = c.robot.platform == Platform::Aerial;
  m.gravity_priors = s.imu.gravity_priors == GravityPriors::True ||
                     (s.imu.gravity_priors == GravityPriors::Auto && !aerial);
  m.lidar_max_tilt_deg = s.lidar.max_tilt_deg.value_or(aerial ? 4.0 : 1.0);
  m.lidar_keyframe_voxel =
      s.lidar.keyframe_voxel.value_or(s.lidar.type == LidarType::Planar ? 0.05 : 0.3);
  // Nor without the LiDAR's deskew: every sweep was held for an IMU that nothing read.
  m.gyro_deskew =
      s.imu.enabled && s.lidar.enabled && s.lidar.deskew != DeskewMode::False &&
      (s.imu.gyro_deskew == DeskewMode::True || (s.imu.gyro_deskew == DeskewMode::Auto && aerial));
  return m;
}

namespace {

/// A key written twice in one map: YAML says it is an error, yaml-cpp keeps the first silently (a
/// block of settings pasted at the end of a profile did nothing; audit A4A5-07, A7-04). Reported
/// with its path.
void find_duplicate_keys(const YAML::Node& n, const std::string& path,
                         std::vector<std::string>* dups) {
  if (n.IsMap()) {
    std::set<std::string> seen;
    for (const auto& kv : n) {
      const std::string key = kv.first.IsScalar() ? kv.first.Scalar() : std::string("?");
      std::string child = path;
      if (!child.empty()) child += '.';
      child += key;
      if (!seen.insert(key).second) dups->push_back(child);
      find_duplicate_keys(kv.second, child, dups);
    }
  } else if (n.IsSequence()) {
    for (size_t i = 0; i < n.size(); ++i) {
      std::string item = path;
      item += '[';
      item += std::to_string(i);
      item += ']';
      find_duplicate_keys(n[i], item, dups);
    }
  }
}

}  // namespace

ConfigResult load_profile_string(const std::string& yaml) {
  Diagnostics d;
  ConfigResult result;
  YAML::Node root;
  // Errors about the file as a whole carry the path "(profile)", never an empty one (audit A7-05).
  try {
    const std::vector<YAML::Node> docs = YAML::LoadAll(yaml);
    if (docs.size() > 1) {
      result.errors.push_back(
          {"(profile)", "the file holds " + std::to_string(docs.size()) +
                            " YAML documents (separated by ---): a profile is one document"});
      return result;
    }
    root = docs.empty() ? YAML::Node() : docs.front();
  } catch (const YAML::Exception& e) {
    result.errors.push_back({"(profile)", std::string("invalid YAML: ") + e.what()});
    return result;
  }
  {
    std::vector<std::string> dups;
    find_duplicate_keys(root, "", &dups);
    for (const auto& k : dups)
      result.errors.push_back({k, "written twice (only one value can hold)"});
    if (!dups.empty()) return result;
  }

  Config cfg;
  try {
    Section top(root, "", &d);
    if (!root.IsMap()) {
      d.error("(profile)", "the profile must be a YAML map");
    } else {
      // Profiles written before the project was renamed (0.2.x) have an `easyslam:` header: still
      // accepted, with a warning, unless the new header is also present.
      const bool legacy_head = !root["strataslam"].IsDefined() && root["easyslam"].IsDefined();
      const char* head_key = legacy_head ? "easyslam" : "strataslam";
      if (legacy_head)
        d.warn("easyslam", "the project is now StrataSLAM: rename this section to \"strataslam\"");
      parse_root(top, root, head_key, cfg, &d);
      cross_validate(cfg, &d);
    }
  } catch (const YAML::Exception& e) {
    // Every malformed input should have its own message above; this keeps the promise that
    // validation returns errors and never throws, for the shapes nobody thought of.
    d.error("", std::string("invalid profile structure: ") + e.what());
  }

  result.errors = std::move(d.errors);
  result.warnings = std::move(d.warnings);
  if (result.errors.empty()) result.config = cfg;
  return result;
}

ConfigResult load_profile_file(const std::string& path) {
  std::ifstream in(path);
  if (!in) {
    ConfigResult r;
    r.errors.push_back({"", "cannot open the profile: " + path});
    return r;
  }
  std::stringstream ss;
  ss << in.rdbuf();
  ConfigResult r = load_profile_string(ss.str());
  // A vocabulary next to the profile is found wherever the command is run from ("~" is the node's
  // to expand).
  if (r.config) {
    std::string& v = r.config->fusion.vocabulary;
    if (!v.empty() && v != "default" && v[0] != '/' && v[0] != '~') {
      v = (std::filesystem::path(path).parent_path() / v).lexically_normal().string();
    }
  }
  return r;
}

}  // namespace strataslam
