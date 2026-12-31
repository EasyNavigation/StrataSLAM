#include <gtest/gtest.h>
#include <unistd.h>

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <map>
#include <optional>
#include <regex>
#include <set>
#include <sstream>
#include <string>

#include "strataslam/config/config_loader.hpp"

using namespace strataslam;

namespace {

const char* kBase = R"(
strataslam: {version: 1}
sensors:
  lidar: {enabled: true}
)";

std::string with(const std::string& extra) { return std::string(kBase) + extra; }

std::vector<std::string> errors_of(const ConfigResult& r) {
  std::vector<std::string> out;
  for (const auto& e : r.errors) out.push_back(e.format());
  return out;
}

bool has_error(const ConfigResult& r, const std::string& text) {
  const auto e = errors_of(r);
  return std::find(e.begin(), e.end(), text) != e.end();
}

}  // namespace

TEST(Profiles, EveryShippedProfileValidates) {
  for (const char* name : {"ground_camera", "ground_lidar", "ground_lidar_camera_imu",
                           "ground_lidar_camera_imu_baro", "ground_scan_camera_imu",
                           "handheld_camera_imu", "aerial_lidar_camera_imu", "aerial_lidar_imu"}) {
    const auto r = load_profile_file(std::string(STRATASLAM_PROFILE_DIR) + "/" + name + ".yaml");
    EXPECT_TRUE(r.ok()) << name << ": " << (r.errors.empty() ? "" : r.errors[0].format());
  }
}

// What the documentation's page that writes profiles gives for its samples
// (scripts/check_profile_builder.mjs) is valid, without a warning.
TEST(Profiles, WhatTheProfileBuilderWritesIsValid) {
  int seen = 0;
  for (const auto& f : std::filesystem::directory_iterator(
           std::string(STRATASLAM_PROFILE_DIR) + "/../../strataslam_core/test/profile_builder")) {
    const auto r = load_profile_file(f.path().string());
    EXPECT_TRUE(r.ok()) << f.path() << ": " << (r.errors.empty() ? "" : r.errors[0].format());
    EXPECT_TRUE(r.warnings.empty()) << f.path() << ": " << r.warnings[0].format();
    ++seen;
  }
  EXPECT_GE(seen, 10);
}

TEST(Profiles, ExampleValuesParsed) {
  const auto r =
      load_profile_file(std::string(STRATASLAM_PROFILE_DIR) + "/handheld_camera_imu.yaml");
  ASSERT_TRUE(r.ok());
  const Config& c = *r.config;
  EXPECT_TRUE(c.sensors.camera.enabled);
  EXPECT_EQ(c.sensors.camera.rgb_topic, "/camera/color/image_raw");
  EXPECT_EQ(c.sensors.imu.topic, "/camera/imu");
  EXPECT_EQ(c.runtime.seed, 42u);
}

TEST(Profiles, TheAerialLidarTemplateIsSetForFlyingOutdoors) {
  const auto r = load_profile_file(std::string(STRATASLAM_PROFILE_DIR) + "/aerial_lidar_imu.yaml");
  ASSERT_TRUE(r.ok());
  const Config& c = *r.config;
  EXPECT_EQ(c.robot.platform, Platform::Aerial);
  EXPECT_FALSE(c.sensors.camera.enabled);
  EXPECT_TRUE(c.sensors.imu.enabled);
  EXPECT_FALSE(c.sensors.imu.floor_changes);
  EXPECT_DOUBLE_EQ(c.sensors.lidar.min_range, 1.0);  // beyond the drone's own arms
  EXPECT_EQ(c.multifloor.mode, LevelMode::Single);
}

TEST(Profiles, NullFloorHeightPrior) {
  const auto r = load_profile_file(std::string(STRATASLAM_PROFILE_DIR) + "/ground_lidar.yaml");
  ASSERT_TRUE(r.ok());
  EXPECT_FALSE(r.config->multifloor.floor_height_prior.has_value());
}

namespace {

// The shipped profiles are templates: every option of a profile, active when the example uses it,
// commented (`# key: value`) with its default otherwise.
const char* kTemplates[] = {"ground_camera",           "ground_lidar",
                            "ground_lidar_camera_imu", "ground_lidar_camera_imu_baro",
                            "ground_scan_camera_imu",  "handheld_camera_imu",
                            "aerial_lidar_camera_imu", "aerial_lidar_imu"};

struct OptionLine {
  size_t index;  ///< line number in the file
  int indent;    ///< YAML indentation of the key, `#` included for a commented one
  std::string path;
  bool commented;
  bool commented_parent;  ///< inside a commented section: uncommented with it, not alone
};

std::vector<std::string> read_lines(const std::string& path) {
  std::ifstream in(path);
  std::vector<std::string> lines;
  for (std::string l; std::getline(in, l);) lines.push_back(l);
  return lines;
}

/// The options of a profile, active or commented, with their dotted paths. Explanatory comments
/// never start with "name:", so a line that does is an option (and the test below checks that the
/// loader knows it).
std::vector<OptionLine> option_lines(const std::vector<std::string>& lines) {
  static const std::regex re(R"(^( *)(#( +))?([a-z_]+):(\s.*)?$)");
  std::vector<OptionLine> out;
  std::vector<OptionLine> stack;
  for (size_t i = 0; i < lines.size(); ++i) {
    std::smatch m;
    if (!std::regex_match(lines[i], m, re)) continue;
    const bool commented = m[2].matched;
    const int indent = static_cast<int>(m[1].length() + (commented ? m[3].length() - 1 : 0));
    while (!stack.empty() && stack.back().indent >= indent) stack.pop_back();
    OptionLine o{i, indent, m[4].str(), commented, !stack.empty() && stack.back().commented};
    if (!stack.empty()) o.path = stack.back().path + "." + o.path;
    stack.push_back(o);
    out.push_back(o);
  }
  return out;
}

std::string join(const std::vector<std::string>& lines) {
  std::string t;
  for (const auto& l : lines) t += l + "\n";
  return t;
}

}  // namespace

// Every option the loader knows is in every template, once (a new option has to be added to them),
// and every commented line that looks like an option is one.
TEST(Profiles, TheTemplatesHoldEveryOption) {
  const auto keys = profile_keys();
  ASSERT_GT(keys.size(), 40u);
  ASSERT_TRUE(std::count(keys.begin(), keys.end(), "sensors.imu.noise.gyro_random_walk"));
  for (const char* name : kTemplates) {
    const auto opts_ =
        option_lines(read_lines(std::string(STRATASLAM_PROFILE_DIR) + "/" + name + ".yaml"));
    std::map<std::string, int> seen;
    for (const auto& o : opts_) {
      ++seen[o.path];
      EXPECT_TRUE(std::count(keys.begin(), keys.end(), o.path))
          << name << ": \"" << o.path << "\" is not an option";
    }
    for (const auto& k : keys) {
      if (k == "multifloor.enabled")
        continue;  // the old spelling of `mode` (false = single), contradicts it
      EXPECT_EQ(seen[k], 1) << name << ": option \"" << k
                            << "\" should appear once, active or commented";
    }
  }
}

// The reference page has every option the loader knows, once and under its section, with its
// default; and no other.
TEST(Profiles, TheReferencePageHasEveryOptionWithItsDefault) {
  Config defaults;
  defaults.fusion.colorize_cloud_explicit = true;  // written only when set
  std::map<std::string, std::string> written;
  const std::regex line(R"(^( *)([a-z_]+): (.+)$)"), section(R"(^( *)([a-z_]+):$)");
  std::vector<std::string> stack;
  std::istringstream yaml(profile_to_yaml(defaults));
  for (std::string l; std::getline(yaml, l);) {
    std::smatch m;
    const bool value = std::regex_match(l, m, line);
    if (!value && !std::regex_match(l, m, section)) continue;
    stack.resize(m[1].length() / 2);
    stack.push_back(m[2]);
    std::string path;
    for (const auto& k : stack) path += (path.empty() ? "" : ".") + k;
    if (value) written[path] = m[3];
  }

  std::map<std::string, std::string> documented;
  const std::regex heading(R"(^##+ `([a-z_.]+)`$)"), any_heading(R"(^##+ .*)");
  const std::regex row(R"(^\| `([a-z_]+)` \|[^|]*\|[^|]*\|([^|]*)\|.*)");
  std::string at;
  for (const auto& l :
       read_lines(std::string(STRATASLAM_PROFILE_DIR) + "/../../docs/user/profile-options.md")) {
    std::smatch m;
    if (std::regex_match(l, m, heading)) {
      at = m[1];
    } else if (std::regex_match(l, any_heading)) {
      at.clear();
    } else if (std::regex_match(l, m, row)) {
      ASSERT_FALSE(at.empty()) << "a row outside the section of an option: " << l;
      const std::string path = at + "." + m[1].str();
      EXPECT_EQ(documented.count(path), 0u) << path << " is there twice";
      documented[path] = m[2];
    }
  }

  std::set<std::string> keys, sections;
  for (const auto& k : profile_keys()) {
    keys.insert(k);
    if (const auto dot = k.rfind('.'); dot != std::string::npos) sections.insert(k.substr(0, dot));
  }
  for (const auto& k : keys) {
    // A section is a heading; one inside another sensor's or output's table is a row of it too.
    if (sections.count(k)) continue;
    EXPECT_EQ(documented.count(k), 1u) << k << " is not in the page";
  }
  const std::regex quoted(R"(.*`([^`]*)`.*)");
  for (const auto& [path, cell] : documented) {
    EXPECT_TRUE(keys.count(path)) << path << " is not an option";
    std::smatch m;
    if (sections.count(path)) continue;
    ASSERT_TRUE(std::regex_match(cell, m, quoted)) << path << " has no default: " << cell;
    if (cell.find("with the section") != std::string::npos || path == "multifloor.enabled")
      continue;  // a sensor's section turns it on; the old spelling of `mode` is not written
    ASSERT_TRUE(written.count(path)) << path;
    std::string want = written[path], got = m[1];
    if (want.size() >= 2 && want.front() == '"' && got != "\"\"")
      want = want.substr(1, want.size() - 2);
    char *a = nullptr, *b = nullptr;
    const double x = std::strtod(want.c_str(), &a), y = std::strtod(got.c_str(), &b);
    if (a != want.c_str() && *a == '\0' && b != got.c_str() && *b == '\0')
      EXPECT_DOUBLE_EQ(x, y) << path;
    else
      EXPECT_EQ(want, got) << path;
  }
}

// Options that replace one another: uncommenting one comments out the other where it is active, as
// the template says ("give a topic or a frame, not both").
const std::map<std::string, std::string> kAlternatives = {
    {"sensors.external_odometry.topic", "sensors.external_odometry.frame"},
    {"sensors.external_odometry.frame", "sensors.external_odometry.topic"}};

// Uncommenting any one commented option (a commented section with its keys) leaves a valid profile:
// the defaults and examples in the comments are real values, and no option is commented out of a
// place where it cannot go. The values of a disabled sensor are only checked once it is enabled:
// the loader skips them, as it does for the user.
TEST(Profiles, EveryCommentedOptionOfTheTemplatesIsValidWhenUncommented) {
  for (const char* name : kTemplates) {
    const auto lines = read_lines(std::string(STRATASLAM_PROFILE_DIR) + "/" + name + ".yaml");
    ASSERT_TRUE(load_profile_string(join(lines)).ok()) << name;
    const auto opts_ = option_lines(lines);
    int tried = 0;
    for (size_t k = 0; k < opts_.size(); ++k) {
      const auto& o = opts_[k];
      if (!o.commented || o.commented_parent) continue;
      auto edited = lines;
      const auto uncomment = [&](size_t i) { edited[i].erase(edited[i].find('#'), 2); };
      uncomment(o.index);
      if (const auto alt = kAlternatives.find(o.path); alt != kAlternatives.end())
        for (const auto& other : opts_)
          if (other.path == alt->second && !other.commented)
            edited[other.index].insert(static_cast<size_t>(other.indent), "# ");
      for (size_t c = k + 1;
           c < opts_.size() && opts_[c].commented_parent && opts_[c].indent > o.indent; ++c)
        uncomment(opts_[c].index);
      const auto r = load_profile_string(join(edited));
      EXPECT_TRUE(r.ok()) << name << ": uncommenting \"" << o.path
                          << "\": " << (r.errors.empty() ? "" : r.errors[0].format());
      ++tried;
    }
    EXPECT_GT(tried, 5) << name;
  }
}

TEST(Rules, NeedsCameraOrLidar) {
  const auto r =
      load_profile_string("strataslam: {version: 1}\nsensors:\n  imu: {enabled: true}\n");
  EXPECT_TRUE(
      has_error(r, "config error: sensors: at least one sensor must be enabled (camera or lidar)"));
}

TEST(Rules, ExternalOdometryNeedsATopicOrAFrame) {
  auto r = load_profile_string(with("  external_odometry: {enabled: true}\n"));
  EXPECT_TRUE(has_error(r,
                        "config error: sensors.external_odometry: needs either a topic "
                        "(nav_msgs/Odometry) or a frame (TF frame -> robot.base_frame)"));
  r = load_profile_string(
      with("  external_odometry: {enabled: true, topic: /odom, frame: odom}\n"));
  EXPECT_TRUE(has_error(r,
                        "config error: sensors.external_odometry: needs either a topic "
                        "(nav_msgs/Odometry) or a frame (TF frame -> robot.base_frame)"));
  r = load_profile_string(with("  external_odometry: {enabled: true, frame: odom}\n"));
  EXPECT_TRUE(r.ok());
  EXPECT_EQ(r.config->sensors.external_odometry.frame, "odom");
}

TEST(Rules, TheAccelerometerBiasIsThreeNumbersInMetresPerSecondSquared) {
  const auto imu = [](const std::string& bias) {
    return load_profile_string(
        "strataslam: {version: 1}\nsensors: {lidar: {enabled: true, topic: /points}, imu: "
        "{enabled: true, topic: /imu, accel_bias: " +
        bias + "}}\n");
  };
  auto r = imu("[-0.04, -0.01, -0.29]");
  ASSERT_TRUE(r.ok());
  ASSERT_TRUE(r.config->sensors.imu.accel_bias.has_value());
  EXPECT_DOUBLE_EQ((*r.config->sensors.imu.accel_bias)[0], -0.04);
  EXPECT_DOUBLE_EQ((*r.config->sensors.imu.accel_bias)[2], -0.29);
  EXPECT_TRUE(has_error(imu("[0.1, 0.2]"),
                        "config error: sensors.imu.accel_bias: expected a list of three numbers, "
                        "[x, y, z]"));
  EXPECT_FALSE(r.config->sensors.imu.accel_bias_auto);  // given: the calibration
  EXPECT_TRUE(has_error(imu("0.3"),
                        "config error: sensors.imu.accel_bias: expected a list of three numbers, "
                        "[x, y, z], auto or false"));
  // auto (the default): measured against the floors and applied (ADR-0074); false: only said.
  r = imu("auto");
  ASSERT_TRUE(r.ok());
  EXPECT_TRUE(r.config->sensors.imu.accel_bias_auto);
  EXPECT_FALSE(r.config->sensors.imu.accel_bias.has_value());
  r = imu("false");
  ASSERT_TRUE(r.ok());
  EXPECT_FALSE(r.config->sensors.imu.accel_bias_auto);
  r = load_profile_string(
      "strataslam: {version: 1}\nsensors: {lidar: {enabled: true, topic: /points}, imu: "
      "{enabled: true, topic: /imu}}\n");
  ASSERT_TRUE(r.ok());
  EXPECT_TRUE(r.config->sensors.imu.accel_bias_auto);
  EXPECT_TRUE(has_error(imu("[0, 0, 9.8]"),
                        "config error: sensors.imu.accel_bias: m/s^2, at most 2 per axis: a "
                        "larger offset is no bias (is the unit right?)"));
}

// auto: the gyroscope deskews an aerial platform's sweeps (ADR-0188); on it, whose accelerometer's
// offset is seldom measured against the floors, the IMU's gravity holds no keyframe's roll and
// pitch and bounds the LiDAR's within 4 deg, not 1 (ADR-0189). Given, either is the profile's.
TEST(Rules, TheGravityPriorsAndTheLidarTiltBoundAreAutoOrGiven) {
  const auto load = [](const std::string& platform, const std::string& lidar,
                       const std::string& imu) {
    return load_profile_string("strataslam: {version: 1}\nrobot: {platform: " + platform +
                               "}\nsensors: {lidar: {enabled: true, topic: /points" + lidar +
                               "}, imu: {enabled: true, topic: /imu" + imu + "}}\n");
  };
  auto r = load("ground", "", "");
  ASSERT_TRUE(r.ok()) << errors_of(r).front();
  EXPECT_EQ(r.config->sensors.imu.gravity_priors, GravityPriors::Auto);
  EXPECT_FALSE(r.config->sensors.lidar.max_tilt_deg.has_value());
  EXPECT_TRUE(resolve_modes(*r.config).gravity_priors);
  EXPECT_EQ(resolve_modes(*r.config).lidar_max_tilt_deg, 1.0);
  EXPECT_FALSE(resolve_modes(*r.config).gyro_deskew);
  r = load("ground", "", ", gyro_deskew: true");
  ASSERT_TRUE(r.ok()) << errors_of(r).front();
  EXPECT_TRUE(resolve_modes(*r.config).gyro_deskew);
  r = load("aerial", "", ", gyro_deskew: false");
  ASSERT_TRUE(r.ok()) << errors_of(r).front();
  EXPECT_FALSE(resolve_modes(*r.config).gyro_deskew);
  r = load_profile_string(  // without the IMU, no gyroscope
      "strataslam: {version: 1}\nrobot: {platform: aerial}\nsensors: {lidar: {enabled: true, "
      "topic: /points}, imu: {enabled: false, topic: /imu}}\n");
  ASSERT_TRUE(r.ok()) << errors_of(r).front();
  EXPECT_FALSE(resolve_modes(*r.config).gyro_deskew);
  r = load("ground", "", "");
  for (const char* p : {"handheld", "ground"}) {
    r = load(p, ", max_tilt_deg: auto", ", gravity_priors: auto");
    ASSERT_TRUE(r.ok()) << errors_of(r).front();
    EXPECT_TRUE(resolve_modes(*r.config).gravity_priors) << p;
    EXPECT_EQ(resolve_modes(*r.config).lidar_max_tilt_deg, 1.0) << p;
  }
  r = load("aerial", "", "");
  ASSERT_TRUE(r.ok()) << errors_of(r).front();
  EXPECT_FALSE(resolve_modes(*r.config).gravity_priors);
  EXPECT_EQ(resolve_modes(*r.config).lidar_max_tilt_deg, 4.0);
  EXPECT_TRUE(resolve_modes(*r.config).gyro_deskew);  // ADR-0188
  r = load("aerial", ", max_tilt_deg: 2.5", ", gravity_priors: true");
  ASSERT_TRUE(r.ok()) << errors_of(r).front();
  EXPECT_TRUE(resolve_modes(*r.config).gravity_priors);
  EXPECT_EQ(resolve_modes(*r.config).lidar_max_tilt_deg, 2.5);
  r = load("ground", "", ", gravity_priors: false");
  ASSERT_TRUE(r.ok()) << errors_of(r).front();
  EXPECT_FALSE(resolve_modes(*r.config).gravity_priors);
  for (const char* bad : {"0", "-1", "90.5", "level"})
    EXPECT_TRUE(has_error(load("ground", std::string(", max_tilt_deg: ") + bad, ""),
                          "config error: sensors.lidar.max_tilt_deg: auto or degrees, more than 0 "
                          "and at most 90"))
        << bad;
  EXPECT_TRUE(load("ground", ", max_tilt_deg: 90", "").ok());
  EXPECT_FALSE(load("ground", "", ", gravity_priors: maybe").ok());
  EXPECT_FALSE(load("ground", "", ", gyro_deskew: maybe").ok());
}

// The cell a LiDAR keyframe's cloud is kept at (ADR-0203): the scanner's own, or given.
TEST(Rules, TheLidarKeyframesCellIsAutoOrGiven) {
  const auto load = [](const std::string& lidar) {
    return load_profile_string(
        "strataslam: {version: 1}\nrobot: {platform: ground}\nsensors: {lidar: {enabled: true, "
        "topic: /points" +
        lidar + "}}\n");
  };
  const auto cell = [&](const std::string& lidar) {
    const auto r = load(lidar);
    EXPECT_TRUE(r.ok()) << lidar;
    return r.ok() ? resolve_modes(*r.config).lidar_keyframe_voxel : -1.0;
  };
  EXPECT_EQ(cell(""), 0.3);
  EXPECT_EQ(cell(", keyframe_voxel: auto"), 0.3);
  EXPECT_EQ(cell(", type: 2d"), 0.05);
  EXPECT_EQ(cell(", keyframe_voxel: 0.1"), 0.1);
  EXPECT_EQ(cell(", type: 2d, keyframe_voxel: 0.02"), 0.02);
  EXPECT_EQ(cell(", keyframe_voxel: 1"), 1.0);
  for (const char* bad : {"0", "0.01", "-0.3", "1.5", "fine"})
    EXPECT_TRUE(has_error(load(std::string(", keyframe_voxel: ") + bad),
                          "config error: sensors.lidar.keyframe_voxel: auto or m, from 0.02 to 1"))
        << bad;
}

// What goes along with the robot is left out only when the profile asks for it (ADR-0232).
TEST(Rules, WhatGoesAlongIsLeftOutWhenAskedForAndOfA3dLidarOnly) {
  const auto load = [](const std::string& lidar) {
    return load_profile_string(
        "strataslam: {version: 1}\nrobot: {platform: ground}\nsensors: {lidar: {enabled: true, "
        "topic: /points" +
        lidar + "}}\n");
  };
  const auto warned = [](const ConfigResult& res, const char* path) {
    return std::any_of(res.warnings.begin(), res.warnings.end(),
                       [&](const auto& w) { return w.path == path; });
  };
  auto r = load("");
  ASSERT_TRUE(r.ok());
  EXPECT_FALSE(r.config->sensors.lidar.drop_moving);
  r = load(", drop_moving: true");
  ASSERT_TRUE(r.ok());
  EXPECT_TRUE(r.config->sensors.lidar.drop_moving);
  EXPECT_FALSE(warned(r, "sensors.lidar.drop_moving"));
  EXPECT_TRUE(warned(load(", type: 2d, drop_moving: true"), "sensors.lidar.drop_moving"));
  EXPECT_FALSE(load(", drop_moving: maybe").ok());
}

TEST(Rules, ExternalOdometryIsAPriorOfTheTrackingNotAnOdometry) {
  auto r = load_profile_string(with(
      "  external_odometry: {enabled: true, topic: /odom}\nfusion: {odometry_from: external}\n"));
  EXPECT_TRUE(has_error(r,
                        "config error: fusion.odometry_from: \"external\" is not an odometry "
                        "source: the external odometry is the motion prior of the tracking (keep "
                        "odometry_from camera, lidar or auto; with a LiDAR, "
                        "external_odometry.prior: true)"));
  const auto lidar = [](const std::string& prior) {
    return load_profile_string(
        "strataslam: {version: 1}\nsensors: {lidar: {enabled: true, topic: /points}, "
        "external_odometry: {enabled: true, frame: odom" +
        prior + "}}\n");
  };
  const auto warned = [](const auto& res, const std::string& text) {
    return std::any_of(res.warnings.begin(), res.warnings.end(),
                       [&](const auto& w) { return w.format().find(text) != std::string::npos; });
  };
  // auto: the camera's prior only; with a LiDAR it is ignored, and the profile is told how not to.
  r = lidar("");
  ASSERT_TRUE(r.ok());
  EXPECT_FALSE(resolve_modes(*r.config).odometry_prior);
  EXPECT_TRUE(warned(r, "with LiDAR odometry it is used only with prior: true"));
  // true: the LiDAR's prior (ADR-0071).
  r = lidar(", prior: true");
  ASSERT_TRUE(r.ok());
  EXPECT_TRUE(resolve_modes(*r.config).odometry_prior);
  EXPECT_FALSE(warned(r, "external_odometry"));
  // With a camera: auto is its prior, false is not.
  const auto camera = [](const std::string& prior) {
    return load_profile_string(
        "strataslam: {version: 1}\nsensors: {camera: {rgb_topic: a, depth_topic: b, info_topic: "
        "c}, external_odometry: {enabled: true, topic: /odom" +
        prior + "}}\n");
  };
  r = camera("");
  ASSERT_TRUE(r.ok());
  EXPECT_TRUE(resolve_modes(*r.config).odometry_prior) << "auto: the camera's prior";
  r = camera(", prior: false");
  ASSERT_TRUE(r.ok());
  EXPECT_FALSE(resolve_modes(*r.config).odometry_prior);
  r = lidar(", prior: maybe");
  EXPECT_FALSE(r.ok());
}

TEST(Rules, OdometryFromRequiresSensor) {
  auto r = load_profile_string(with("fusion: {odometry_from: camera}\n"));
  EXPECT_TRUE(has_error(
      r, "config error: fusion.odometry_from: \"camera\" requires sensors.camera.enabled: true"));
  r = load_profile_string(
      "strataslam: {version: 1}\nsensors: {camera: {rgb_topic: a, depth_topic: b, info_topic: "
      "c}}\nfusion: {odometry_from: lidar}\n");
  EXPECT_TRUE(has_error(
      r, "config error: fusion.odometry_from: \"lidar\" requires sensors.lidar.enabled: true"));
}

TEST(Rules, LevelModes) {
  auto r = load_profile_string(with(""));
  ASSERT_TRUE(r.ok());
  EXPECT_EQ(r.config->multifloor.mode, LevelMode::Floors);
  EXPECT_TRUE(r.config->multifloor.enabled);
  r = load_profile_string(with("multifloor: {enabled: false}\n"));  // profiles from before `mode`
  ASSERT_TRUE(r.ok());
  EXPECT_EQ(r.config->multifloor.mode, LevelMode::Single);
  EXPECT_FALSE(r.config->multifloor.enabled);
  r = load_profile_string(with("multifloor: {mode: single}\n"));
  ASSERT_TRUE(r.ok());
  EXPECT_FALSE(r.config->multifloor.enabled);
  r = load_profile_string(with("multifloor: {enabled: true, mode: planar}\n"));
  EXPECT_TRUE(has_error(r,
                        "config error: multifloor.enabled: contradicts mode (enabled: false is "
                        "mode: single; give only mode)"));
  r = load_profile_string(
      with("multifloor: {mode: planar}\n"));  // the default platform is handheld
  EXPECT_TRUE(has_error(r,
                        "config error: multifloor.mode: \"planar\" requires robot.platform: ground "
                        "(a hand-held or flying sensor "
                        "changes height)"));
  r = load_profile_string(with("robot: {platform: ground}\nmultifloor: {mode: planar}\n"));
  ASSERT_TRUE(r.ok());
  EXPECT_EQ(r.config->multifloor.mode, LevelMode::Planar);
  EXPECT_FALSE(r.config->multifloor.enabled);
}

TEST(Rules, ColorizeWithoutCameraWarnsOnly) {
  const auto r = load_profile_string(with("fusion: {colorize_cloud: true}\n"));
  EXPECT_TRUE(r.ok());
  ASSERT_EQ(r.warnings.size(), 1u);
  EXPECT_EQ(r.warnings[0].path, "fusion.colorize_cloud");
}

// The profile can name its visual vocabulary (before, only the launch could: a camera-only profile
// run without `vocabulary:=` closed no loop, with one warning at start-up). A relative path is the
// profile's folder, so a profile and its vocabulary can travel together; absolute and "~" paths are
// kept (the node expands "~").
TEST(Rules, TheVocabularyComesFromTheProfileRelativeToItsFolder) {
  EXPECT_EQ(load_profile_string(with("")).config->fusion.vocabulary, "");
  EXPECT_EQ(
      load_profile_string(with("fusion: {vocabulary: vocab.bin}\n")).config->fusion.vocabulary,
      "vocab.bin");
  const std::filesystem::path dir = std::filesystem::temp_directory_path() /
                                    ("strataslam_vocab_test_" + std::to_string(::getpid()));
  std::filesystem::create_directories(dir / "profiles");
  const auto load = [&](const std::string& vocabulary) {
    std::ofstream(dir / "profiles" / "p.yaml")
        << with("fusion: {vocabulary: \"" + vocabulary + "\"}\n");
    const auto r = load_profile_file((dir / "profiles" / "p.yaml").string());
    EXPECT_TRUE(r.ok());
    return r.config ? r.config->fusion.vocabulary : std::string("<invalid>");
  };
  EXPECT_EQ(load("vocab.bin"), (dir / "profiles" / "vocab.bin").string());
  EXPECT_EQ(load("../vocabularies/office.bin"), (dir / "vocabularies" / "office.bin").string());
  EXPECT_EQ(load("/opt/vocab.bin"), "/opt/vocab.bin");
  EXPECT_EQ(load("~/vocab.bin"), "~/vocab.bin");
  EXPECT_EQ(load("default"),
            "default");  // the shipped one, found by the node (ADR-0054), not a file here
  std::filesystem::remove_all(dir);
}

TEST(Rules, AerialWithoutImuWarns) {
  const auto r = load_profile_string(with("robot: {platform: aerial}\n"));
  EXPECT_TRUE(r.ok());
  const bool found = std::any_of(r.warnings.begin(), r.warnings.end(),
                                 [](const Diagnostic& d) { return d.path == "robot.platform"; });
  EXPECT_TRUE(found);
}

// What a profile asks for and is not used is said, and what cannot run is refused at the start, not
// once the data comes (audit NODO-16).
TEST(Rules, WhatIsNotUsedIsSaid) {
  const std::string head = "strataslam: {version: 1}\n";
  const auto warned = [](const ConfigResult& r, const char* path) {
    EXPECT_TRUE(r.ok()) << path;
    return std::any_of(r.warnings.begin(), r.warnings.end(),
                       [&](const Diagnostic& d) { return d.path == path; });
  };
  auto r = load_profile_string(
      head + "sensors:\n  lidar: {enabled: true, deskew: false}\n  imu: {gyro_deskew: true}\n");
  EXPECT_TRUE(warned(r, "sensors.imu.gyro_deskew"));
  EXPECT_FALSE(resolve_modes(*r.config).gyro_deskew);
  r = load_profile_string(
      head +
      "sensors:\n  lidar: {enabled: true}\n  imu: {enabled: false, backup_topic: /b, "
      "gravity_priors: true}\n");
  EXPECT_TRUE(warned(r, "sensors.imu.backup_topic"));
  EXPECT_TRUE(warned(r, "sensors.imu.gravity_priors"));
  r = load_profile_string(head +
                          "sensors:\n  lidar: {enabled: true}\noutput: {load_map: m, "
                          "localization_only: true, fuse_on_save: true, "
                          "traversability: {enabled: true}}\n");
  EXPECT_TRUE(warned(r, "output.fuse_on_save"));
  EXPECT_TRUE(warned(r, "output.traversability"));
  // The openings and the free cells are read in the grids.
  r = load_profile_string(with("output: {traversability: {enabled: true}}\n"));
  EXPECT_FALSE(warned(r, "output.traversability"));
  r = load_profile_string(with("output: {grid: false, traversability: {enabled: true}}\n"));
  EXPECT_TRUE(warned(r, "output.traversability"));
  r = load_profile_string(head + "sensors: {camera: {enabled: true}}\noutput: {load_map: m}\n");
  EXPECT_TRUE(has_error(r,
                        "config error: output.load_map: needs the LiDAR's odometry "
                        "(fusion.odometry_from: auto or lidar)"));
}

TEST(Rules, NumericRanges) {
  auto r = load_profile_string(with("output: {voxel_size: 2.0}\n"));
  EXPECT_TRUE(has_error(r, "config error: output.voxel_size: must be in [0.005, 1.0]"));
  r = load_profile_string(with("output: {voxel_size: 0.001}\n"));
  EXPECT_TRUE(has_error(r, "config error: output.voxel_size: must be in [0.005, 1.0]"));
  // An autosave every few seconds would spend the run saving; 0 is never (audit ROB-08).
  for (const char* v : {"5", "-1", ".nan", "100000"}) {
    r = load_profile_string(with(std::string("output: {autosave_period_s: ") + v + "}\n"));
    EXPECT_TRUE(has_error(
        r, "config error: output.autosave_period_s: must be 0 (never) or in [10, 86400] s"))
        << v;
  }
  EXPECT_EQ(load_profile_string(with("")).config->output.autosave_period_s, 300.0);  // ADR-0217
  EXPECT_FALSE(load_profile_string(with("")).config->output.traversability.enabled);
  for (const char* v : {"max_step: 0", "max_roughness: -0.1", "height: .nan", "width: 0"}) {
    const std::string option = std::string(v).substr(0, std::string(v).find(':'));
    r = load_profile_string(with(std::string("output: {traversability: {") + v + "}}\n"));
    EXPECT_TRUE(
        has_error(r, "config error: output.traversability." + option + ": must be positive"))
        << v;
  }
  r = load_profile_string(with("output: {traversability: {max_slope_deg: 90}}\n"));
  EXPECT_TRUE(
      has_error(r, "config error: output.traversability.max_slope_deg: must be in (0, 90)"));
  for (const char* v : {"0", "10", "300"})
    EXPECT_TRUE(
        load_profile_string(with(std::string("output: {autosave_period_s: ") + v + "}\n")).ok())
        << v;
  r = load_profile_string(
      "strataslam: {version: 1}\nsensors:\n  lidar: {min_range: 5, max_range: 2}\n");
  EXPECT_TRUE(has_error(r, "config error: sensors.lidar.min_range: must be less than max_range"));
  r = load_profile_string(
      "strataslam: {version: 1}\nsensors:\n  camera: {rgb_topic: a, depth_topic: b, info_topic: c, "
      "depth_min: 7, depth_max: 6}\n");
  EXPECT_TRUE(has_error(r, "config error: sensors.camera.depth_min: must be less than depth_max"));
  r = load_profile_string(with("multifloor: {tracking_loss_timeout: -1}\n"));
  EXPECT_TRUE(has_error(r, "config error: multifloor.tracking_loss_timeout: must be positive"));
  // A sensor's clock against the others' (audit FUS-15): a second at most, either way.
  for (const char* v : {"1.5", "-2", ".nan"}) {
    r = load_profile_string(
        std::string("strataslam: {version: 1}\nsensors:\n  lidar: {topic: /p, time_offset: ") + v +
        "}\n");
    EXPECT_TRUE(has_error(r,
                          "config error: sensors.lidar.time_offset: s, at most 1 either way "
                          "(another clock is no offset)"))
        << v;
  }
}

TEST(Rules, UnknownKeySuggestion) {
  const auto r = load_profile_string(
      "strataslam: {version: 1}\nsensors:\n  camra: {enabled: true}\n  lidar: {enabled: true}\n");
  EXPECT_TRUE(has_error(r, "config error: sensors.camra: unknown key; did you mean \"camera\"?"));
  EXPECT_FALSE(r.config.has_value());
}

TEST(Rules, UnknownKeyWithoutSuggestion) {
  const auto r = load_profile_string(with("zzzzzzzz: 1\n"));
  EXPECT_TRUE(has_error(r, "config error: zzzzzzzz: unknown key"));
}

TEST(Rules, AllErrorsAreReported) {
  const auto r = load_profile_string(R"(
strataslam: {version: 1}
sensors:
  camra: {enabled: true}
  external_odometry: {enabled: true}
output: {voxel_size: 5}
)");
  EXPECT_GE(r.errors.size(), 4u);  // unknown key, no sensor, missing topic, voxel size
  EXPECT_TRUE(
      has_error(r, "config error: sensors: at least one sensor must be enabled (camera or lidar)"));
  EXPECT_TRUE(has_error(r,
                        "config error: sensors.external_odometry: needs either a topic "
                        "(nav_msgs/Odometry) or a frame (TF frame -> robot.base_frame)"));
  EXPECT_TRUE(has_error(r, "config error: output.voxel_size: must be in [0.005, 1.0]"));
}

TEST(Rules, InvalidEnumAndLidar2d) {
  auto r = load_profile_string(with("robot: {platform: submarine}\n"));
  EXPECT_TRUE(has_error(r,
                        "config error: robot.platform: invalid value: \"submarine\" (allowed: "
                        "handheld, ground, aerial)"));
  r = load_profile_string("strataslam: {version: 1}\nsensors:\n  lidar: {type: 4d}\n");
  EXPECT_TRUE(
      has_error(r, "config error: sensors.lidar.type: invalid value: \"4d\" (allowed: 3d, 2d)"));
}

// A planar scanner (ADR-0066): read as such, and only on a robot that moves in its plane.
TEST(Rules, Lidar2dNeedsAGroundRobot) {
  auto r = load_profile_string(
      "strataslam: {version: 1}\nsensors:\n  lidar: {enabled: true, topic: /scan, type: 2d}\n");
  EXPECT_TRUE(has_error(r,
                        "config error: sensors.lidar.type: \"2d\" requires robot.platform: ground "
                        "(a planar scan measures x, y and heading only)"));
  r = load_profile_string(
      "strataslam: {version: 1}\nrobot: {platform: ground}\nsensors:\n  lidar: {enabled: true, "
      "topic: /scan, type: 2d}\n");
  ASSERT_TRUE(r.ok()) << errors_of(r).front();
  EXPECT_EQ(r.config->sensors.lidar.type, LidarType::Planar);
  EXPECT_EQ(load_profile_string(kBase).config->sensors.lidar.type, LidarType::ThreeD);
}

TEST(Rules, BadYamlAndMissingHeader) {
  auto r = load_profile_string("strataslam: [unclosed");
  ASSERT_FALSE(r.ok());
  EXPECT_EQ(r.errors[0].message.rfind("invalid YAML", 0), 0u);
  r = load_profile_string("sensors:\n  lidar: {enabled: true}\n");
  EXPECT_TRUE(has_error(r, "config error: strataslam: required section is missing"));
  r = load_profile_string("strataslam: {version: 2}\nsensors:\n  lidar: {enabled: true}\n");
  EXPECT_TRUE(
      has_error(r, "config error: strataslam.version: unsupported profile version (supported: 1)"));
}

TEST(Rules, ProfilesFromBeforeTheRenameLoadWithAWarning) {
  // 0.2.x profiles start with `easyslam:`.
  auto r = load_profile_string("easyslam: {version: 1}\nsensors:\n  lidar: {enabled: true}\n");
  ASSERT_TRUE(r.ok());
  EXPECT_TRUE(std::any_of(r.warnings.begin(), r.warnings.end(),
                          [](const Diagnostic& w) { return w.path == "easyslam"; }));
  r = load_profile_string("easyslam: {version: 2}\nsensors:\n  lidar: {enabled: true}\n");
  EXPECT_TRUE(
      has_error(r, "config error: easyslam.version: unsupported profile version (supported: 1)"));
  // Both headers: the new one is read and the old one is an unknown key, as any other.
  r = load_profile_string(
      "strataslam: {version: 1}\neasyslam: {version: 1}\nsensors:\n  lidar: {enabled: true}\n");
  EXPECT_FALSE(r.ok());
}

// Camera presets were removed (ADR-0053): the profile is the whole configuration. A profile written
// with them says what to write instead, rather than "unknown key", and is not accepted with values
// it no longer gets.
TEST(Rules, PresetKeysOfOldProfilesSayWhatToWriteInstead) {
  auto r = load_profile_string(
      "strataslam: {version: 1}\nsensors:\n  camera: {preset: realsense_d435i}\n  imu: "
      "{noise_preset: explicit}\n");
  EXPECT_FALSE(r.ok());
  const auto e = errors_of(r);
  const auto find = [&](const std::string& prefix) {
    return std::any_of(e.begin(), e.end(),
                       [&](const std::string& m) { return m.rfind(prefix, 0) == 0; });
  };
  EXPECT_TRUE(
      find("config error: sensors.camera.preset: removed: camera presets were removed (ADR-0053)"))
      << ::testing::PrintToString(e);
  EXPECT_TRUE(find(
      "config error: sensors.imu.noise_preset: removed: camera presets were removed (ADR-0053)"))
      << ::testing::PrintToString(e);
  for (const auto& m : e) EXPECT_EQ(m.find("unknown key"), std::string::npos) << m;
  const auto keys = profile_keys();
  EXPECT_FALSE(
      std::count(keys.begin(), keys.end(), "sensors.camera.preset"));  // not an option any more
  EXPECT_FALSE(std::count(keys.begin(), keys.end(), "sensors.imu.noise_preset"));
}

// A GNSS receiver: enabled by its section, on /gps/fix unless told; an empty topic is an error.
TEST(Rules, AGnssReceiverNeedsATopic) {
  const std::string base = "strataslam: {version: 1}\nsensors:\n  lidar: {topic: /points}\n";
  auto r = load_profile_string(base + "  gnss:\n");
  ASSERT_TRUE(r.ok()) << (r.errors.empty() ? "" : r.errors[0].format());
  EXPECT_TRUE(r.config->sensors.gnss.enabled);
  EXPECT_EQ(r.config->sensors.gnss.topic, "/gps/fix");
  EXPECT_TRUE(r.config->sensors.gnss.correct_map);
  r = load_profile_string(base + "  gnss: {topic: \"\"}\n");
  EXPECT_TRUE(has_error(r, "config error: sensors.gnss: needs a topic (sensor_msgs/NavSatFix)"));
  EXPECT_FALSE(load_profile_string(base).config->sensors.gnss.enabled);
}

TEST(Rules, ACameraNeedsItsThreeTopics) {
  const auto r =
      load_profile_string("strataslam: {version: 1}\nsensors:\n  camera: {enabled: true}\n");
  for (const char* t : {"rgb_topic", "depth_topic", "info_topic"}) {
    EXPECT_TRUE(has_error(r, std::string("config error: sensors.camera.") + t + ": required")) << t;
  }
}

TEST(Rules, TheImuNoiseIsTheProfilesOrTheNominalDefaults) {
  const char* cam =
      "strataslam: {version: 1}\nsensors:\n  camera: {rgb_topic: /c, depth_topic: /d, info_topic: "
      "/i}\n";
  auto r = load_profile_string(std::string(cam) +
                               "  imu:\n");  // an empty section: enabled, with every default
  ASSERT_TRUE(r.ok()) << (r.errors.empty() ? "" : r.errors[0].format());
  EXPECT_TRUE(r.config->sensors.imu.enabled);
  EXPECT_EQ(r.config->sensors.imu.topic, "/imu");
  EXPECT_DOUBLE_EQ(r.config->sensors.imu.noise.gyro_noise_density, 1.7e-4);
  r = load_profile_string(std::string(cam) +
                          "  imu: {topic: /my/imu, noise: {gyro_noise_density: 0.01}}\n");
  ASSERT_TRUE(r.ok());
  EXPECT_EQ(r.config->sensors.imu.topic, "/my/imu");
  EXPECT_DOUBLE_EQ(r.config->sensors.imu.noise.gyro_noise_density, 0.01);
  EXPECT_DOUBLE_EQ(r.config->sensors.imu.noise.accel_noise_density,
                   2.0e-3);  // the others keep their defaults
  // Audit AUD-007 (a camera without an imu section raised a yaml-cpp exception): no section, no IMU
  // (ADR-0002).
  r = load_profile_string(cam);
  ASSERT_TRUE(r.ok());
  EXPECT_FALSE(r.config->sensors.imu.enabled);
}

TEST(Rules, ComplexKeysAreErrorsNotExceptions) {
  // Found by the audit's fuzzer: `? key: value` makes a map the key, which used to throw.
  const auto r = load_profile_string(
      "strataslam: {version: 1}\nrobot:\n  platform: ground\n? odom_frame: odom\n  map_frame: map\n"
      "sensors:\n  lidar: {topic: /points}\n");
  EXPECT_FALSE(r.ok());
  EXPECT_TRUE(has_error(r, "config error: (root): keys must be plain names"))
      << (r.errors.empty() ? "" : r.errors[0].format());
}

TEST(Rules, EverySensorSectionMustBeAMap) {
  // Audit AUD-018: a scalar or a list in place of a sensor section was accepted as "present".
  for (const std::string preset :
       {"", "  camera: {rgb_topic: /c, depth_topic: /d, info_topic: /i}\n"}) {
    for (const std::string section : {"imu", "barometer", "lidar", "external_odometry"}) {
      for (const std::string value : {"5", "true", "[1, 2]", "/imu"}) {
        const std::string yaml =
            "strataslam: {version: 1}\nsensors:\n" + preset +
            (preset.empty() && section != "lidar" ? "  lidar: {topic: /points}\n" : "") + "  " +
            section + ": " + value + "\n";
        const auto r = load_profile_string(yaml);
        EXPECT_FALSE(r.ok()) << yaml;
        EXPECT_TRUE(has_error(r, "config error: sensors." + section + ": expected a map")) << yaml;
      }
    }
  }
  const auto r = load_profile_string("strataslam: {version: 1}\nsensors:\n  camera: 5\n");
  EXPECT_TRUE(has_error(r, "config error: sensors.camera: expected a map"));
}

TEST(Modes, EveryCombinationOfTheSpecTable) {
  // Spec 8.3, all eight camera x LiDAR x external-odometry combinations with `auto` (audit
  // AUD-024).
  struct Row {
    bool cam, lidar, ext;
    OdometrySource odom;
    LoopSource loop;
    bool verify_with_lidar;
  };
  const Row rows[] = {
      {true, false, false, OdometrySource::Camera, LoopSource::Camera, false},
      {false, true, false, OdometrySource::Lidar, LoopSource::Lidar, false},
      {true, true, false, OdometrySource::Lidar, LoopSource::Camera, true},
      {false, false, false, OdometrySource::Camera, LoopSource::Camera,
       false},  // rejected by the validator
      // The external odometry is a prior of the camera tracking, never the odometry (ADR-0043).
      {true, false, true, OdometrySource::Camera, LoopSource::Camera, false},
      {false, true, true, OdometrySource::Lidar, LoopSource::Lidar, false},
      {true, true, true, OdometrySource::Lidar, LoopSource::Camera, true},
      {false, false, true, OdometrySource::Camera, LoopSource::Camera,
       false},  // rejected by the validator
  };
  for (const auto& r : rows) {
    Config c;
    c.sensors.camera.enabled = r.cam;
    c.sensors.lidar.enabled = r.lidar;
    c.sensors.external_odometry.enabled = r.ext;
    const auto m = resolve_modes(c);
    EXPECT_EQ(m.odometry, r.odom) << r.cam << r.lidar << r.ext;
    EXPECT_EQ(m.loop_closure, r.loop) << r.cam << r.lidar << r.ext;
    EXPECT_EQ(m.verify_loop_with_lidar, r.verify_with_lidar) << r.cam << r.lidar << r.ext;
  }
  // An explicit `loop_closure_from` wins and never adds the LiDAR verification.
  for (const auto& [from, loop] : {std::pair{LoopClosureFrom::Camera, LoopSource::Camera},
                                   std::pair{LoopClosureFrom::Lidar, LoopSource::Lidar},
                                   std::pair{LoopClosureFrom::Both, LoopSource::Both}}) {
    Config c;
    c.sensors.camera.enabled = c.sensors.lidar.enabled = true;
    c.fusion.loop_closure_from = from;
    const auto m = resolve_modes(c);
    EXPECT_EQ(m.loop_closure, loop);
    EXPECT_FALSE(m.verify_loop_with_lidar);
  }
  // An explicit `odometry_from` wins over the external odometry.
  for (const auto& [from, odom] : {std::pair{OdometryFrom::Camera, OdometrySource::Camera},
                                   std::pair{OdometryFrom::Lidar, OdometrySource::Lidar}}) {
    Config c;
    c.sensors.camera.enabled = c.sensors.lidar.enabled = c.sensors.external_odometry.enabled = true;
    c.fusion.odometry_from = from;
    EXPECT_EQ(resolve_modes(c).odometry, odom);
  }
}

TEST(Modes, ResolutionTable) {
  const auto cam = [] {
    Config c;
    c.sensors.camera.enabled = true;
    return c;
  };
  const auto lid = [] {
    Config c;
    c.sensors.lidar.enabled = true;
    return c;
  };

  auto m = resolve_modes(cam());
  EXPECT_EQ(m.odometry, OdometrySource::Camera);
  EXPECT_EQ(m.loop_closure, LoopSource::Camera);
  EXPECT_FALSE(m.verify_loop_with_lidar);

  m = resolve_modes(lid());
  EXPECT_EQ(m.odometry, OdometrySource::Lidar);
  EXPECT_EQ(m.loop_closure, LoopSource::Lidar);

  Config both = cam();
  both.sensors.lidar.enabled = true;
  m = resolve_modes(both);
  EXPECT_EQ(m.odometry, OdometrySource::Lidar);
  EXPECT_EQ(m.loop_closure, LoopSource::Camera);
  EXPECT_TRUE(m.verify_loop_with_lidar);

  Config ext = lid();
  ext.sensors.external_odometry.enabled = true;
  m = resolve_modes(ext);
  EXPECT_EQ(m.odometry, OdometrySource::Lidar);
  EXPECT_EQ(m.loop_closure, LoopSource::Lidar);

  Config forced = both;
  forced.fusion.odometry_from = OdometryFrom::Camera;
  forced.fusion.loop_closure_from = LoopClosureFrom::Both;
  m = resolve_modes(forced);
  EXPECT_EQ(m.odometry, OdometrySource::Camera);
  EXPECT_EQ(m.loop_closure, LoopSource::Both);
}

namespace {
bool error_at(const ConfigResult& r, const std::string& path) {
  return std::any_of(r.errors.begin(), r.errors.end(),
                     [&](const Diagnostic& e) { return e.path == path; });
}
}  // namespace

// Audit A7-08: ranges that had no test of their own.
TEST(Rules, MoreNumericRanges) {
  const char* cam =
      "strataslam: {version: 1}\nsensors:\n  camera: {rgb_topic: a, depth_topic: b, info_topic: "
      "c, ";
  EXPECT_TRUE(error_at(load_profile_string(std::string(cam) + "depth_min: 0, depth_max: 6}\n"),
                       "sensors.camera.depth_min"));
  EXPECT_TRUE(error_at(load_profile_string(std::string(cam) + "depth_min: -1, depth_max: 6}\n"),
                       "sensors.camera.depth_min"));
  EXPECT_TRUE(error_at(
      load_profile_string("strataslam: {version: 1}\nsensors:\n  lidar: {min_range: -1}\n"),
      "sensors.lidar.min_range"));
  EXPECT_TRUE(error_at(load_profile_string(with("output: {keyframe_translation: 0}\n")),
                       "output.keyframe_translation"));
  EXPECT_TRUE(error_at(load_profile_string(with("output: {keyframe_rotation_deg: -5}\n")),
                       "output.keyframe_rotation_deg"));
  EXPECT_TRUE(error_at(load_profile_string(with("multifloor: {min_vertical_change: 0}\n")),
                       "multifloor.min_vertical_change"));
  EXPECT_TRUE(error_at(load_profile_string(with("multifloor: {floor_height_prior: -3}\n")),
                       "multifloor.floor_height_prior"));
  EXPECT_TRUE(error_at(load_profile_string(with("runtime: {threads: -2}\n")), "runtime.threads"));
  EXPECT_TRUE(error_at(load_profile_string("strataslam: {version: 1}\nsensors:\n  lidar: {enabled: "
                                           "true}\n  barometer: {settle_time_s: 0}\n"),
                       "sensors.barometer.settle_time_s"));
}

// Audit A4A5-07 / A7-04 / A7-05: a key written twice, a second YAML document and a top level that
// is not a map are errors with a path, not silently ignored.
TEST(Rules, DuplicateKeysExtraDocumentsAndTopLevelErrors) {
  auto r = load_profile_string(with("output: {voxel_size: 0.05}\noutput: {voxel_size: 0.5}\n"));
  EXPECT_TRUE(has_error(r, "config error: output: written twice (only one value can hold)"))
      << errors_of(r).front();
  r = load_profile_string(with("debug:\n  disable_floor_gating: true\nstrataslam: {version: 1}\n"));
  EXPECT_TRUE(has_error(r, "config error: strataslam: written twice (only one value can hold)"));
  r = load_profile_string(with("output: {voxel_size: 0.05, voxel_size: 0.1}\n"));
  EXPECT_TRUE(
      has_error(r, "config error: output.voxel_size: written twice (only one value can hold)"));
  r = load_profile_string(std::string(kBase) + "---\noutput: {voxel_size: 0.5}\n");
  ASSERT_EQ(r.errors.size(), 1u);
  EXPECT_EQ(r.errors[0].path, "(profile)");
  r = load_profile_string("- a\n- b\n");
  ASSERT_EQ(r.errors.size(), 1u) << errors_of(r).front();
  EXPECT_EQ(errors_of(r)[0], "config error: (profile): the profile must be a YAML map");
  r = load_profile_string("strataslam: [unclosed\n");
  ASSERT_FALSE(r.errors.empty());
  EXPECT_EQ(r.errors[0].path, "(profile)");
}

// Audit A7-06: colourising is on by default; a LiDAR-only profile gets the "no camera" warning only
// if it asked for it.
TEST(Rules, ColourWarningOnlyWhenAskedFor) {
  const auto has_warning = [](const ConfigResult& r) {
    return std::any_of(r.warnings.begin(), r.warnings.end(),
                       [](const Diagnostic& w) { return w.path == "fusion.colorize_cloud"; });
  };
  EXPECT_FALSE(has_warning(load_profile_string(kBase)));
  EXPECT_TRUE(has_warning(load_profile_string(with("fusion: {colorize_cloud: true}\n"))));
}

// The colouring's resources (ADR-0069): 0-32 views, the images at 1/1 to 1/4.
TEST(Rules, ColourViewsAndImageScale) {
  auto r = load_profile_string(with("fusion: {colorize_views: 0, colorize_image_scale: 0.5}\n"));
  ASSERT_TRUE(r.ok()) << errors_of(r).front();
  EXPECT_EQ(r.config->fusion.colorize_views, 0);
  EXPECT_DOUBLE_EQ(r.config->fusion.colorize_image_scale, 0.5);
  // A third, written with the three digits the message and the guide give.
  EXPECT_TRUE(load_profile_string(with("fusion: {colorize_image_scale: 0.333}\n")).ok());
  EXPECT_EQ(load_profile_string(kBase).config->fusion.colorize_views, 8);
  r = load_profile_string(with("fusion: {colorize_views: -1, colorize_image_scale: 0.4}\n"));
  EXPECT_TRUE(has_error(r,
                        "config error: fusion.colorize_views: must be in [0, 32] (0: each "
                        "keyframe's own image only)"));
  EXPECT_TRUE(
      has_error(r, "config error: fusion.colorize_image_scale: must be 1, 0.5, 0.333 or 0.25"));
}

// The memory for the images kept for colouring (ADR-0134): 1024 MB unless set, at least 1.
TEST(Rules, ColourImagesMemory) {
  EXPECT_EQ(load_profile_string(kBase).config->fusion.colorize_memory_mb, 1024);
  auto r = load_profile_string(with("fusion: {colorize_memory_mb: 256}\n"));
  ASSERT_TRUE(r.ok()) << errors_of(r).front();
  EXPECT_EQ(r.config->fusion.colorize_memory_mb, 256);
  r = load_profile_string(with("fusion: {colorize_memory_mb: 0}\n"));
  EXPECT_TRUE(has_error(r,
                        "config error: fusion.colorize_memory_mb: must be at least 1 "
                        "(colorize_views: 0 keeps no image)"));
}

namespace {

/// The key paths of a profile written by `profile_to_yaml` (two spaces a level), sections included.
std::set<std::string> written_keys(const std::string& yaml) {
  std::set<std::string> keys;
  std::vector<std::string> stack;
  std::istringstream in(yaml);
  for (std::string line; std::getline(in, line);) {
    const size_t indent = line.find_first_not_of(' ');
    const size_t colon = line.find(':');
    if (indent == std::string::npos || colon == std::string::npos) continue;
    stack.resize(indent / 2);
    stack.push_back(line.substr(indent, colon - indent));
    std::string path;
    for (const auto& k : stack) path += (path.empty() ? "" : ".") + k;
    keys.insert(path);
  }
  return keys;
}

/// Every option away from its default (and the strings that YAML would read as something else).
Config unusual_config() {
  Config c;
  c.robot = {Platform::Ground, "true", "odom: x", "map \"quoted\""};
  auto& s = c.sensors;
  s.camera = {true, "/rgb", "/depth", "/info", 0.25, 7.5, FeatureType::Xfeat, 600, 0.03, {}};
  s.lidar = {true, "/scan", LidarType::Planar, 0.1, 30.0, DeskewMode::False, -0.05, 3.5, 0.12,
             true, {}};
  s.imu.enabled = true;
  s.imu.topic = "/imu/data";
  s.imu.floor_changes = false;
  s.imu.accel_bias = std::array<double, 3>{0.1, -0.02, 1e-7};
  s.imu.accel_bias_auto = false;
  s.imu.noise = {1e-3, 2e-4, 0.1, 3e-6};
  s.imu.time_offset = 0.002;
  s.imu.gravity_priors = GravityPriors::False;
  s.imu.gyro_deskew = DeskewMode::True;
  s.barometer = {true, "/baro", "/baro_ref", 290.5, 3.0, 7.5, 0.8, 1.5, 0.4};
  s.external_odometry = {true, "/odom", "", OdometryPrior::True, -1.0};
  s.gnss = {true, "/rover/fix", 0.25, false};
  c.fusion.odometry_from = OdometryFrom::Lidar;
  c.fusion.loop_closure_from = LoopClosureFrom::Both;
  c.fusion.colorize_cloud = false;
  c.fusion.colorize_cloud_explicit = true;
  c.fusion.colorize_views = 0;
  c.fusion.colorize_image_scale = 0.25;
  c.fusion.colorize_memory_mb = 512;
  c.fusion.vocabulary = "/vocab.bin";
  c.multifloor.mode = LevelMode::Planar;
  c.multifloor.enabled = false;
  c.multifloor.floor_height_prior = 3.92;
  c.multifloor.split_on_tracking_loss = false;
  c.multifloor.tracking_loss_timeout = 0.5;
  c.multifloor.min_vertical_change = 1.2;
  c.output = {"/maps/x", 0.1,         0.5, 15.0, false, true, false, {true, 0.12, 22.5, 0.03, 1.4},
              120.0,     "/maps/old", 2};
  c.runtime = {18446744073709551615ULL, 1};
  return c;
}

}  // namespace

// A configuration written as a profile reads back as itself, every option and every spelling.
TEST(ProfileWriter, ReadsBackAsTheSameConfiguration) {
  const Config c = unusual_config();
  const std::string yaml = profile_to_yaml(c);
  const auto r = load_profile_string(yaml);
  ASSERT_TRUE(r.ok()) << errors_of(r).front() << "\n" << yaml;
  const Config& b = *r.config;
  EXPECT_EQ(profile_to_yaml(b), yaml);
  EXPECT_EQ(b.robot.platform, Platform::Ground);
  EXPECT_EQ(b.robot.base_frame, "true");
  EXPECT_EQ(b.robot.odom_frame, "odom: x");
  EXPECT_EQ(b.robot.map_frame, "map \"quoted\"");
  EXPECT_EQ(b.sensors.camera.features, FeatureType::Xfeat);
  EXPECT_EQ(b.sensors.lidar.type, LidarType::Planar);
  EXPECT_EQ(b.sensors.lidar.deskew, DeskewMode::False);
  ASSERT_TRUE(b.sensors.imu.accel_bias.has_value());
  EXPECT_EQ((*b.sensors.imu.accel_bias)[2], 1e-7);
  EXPECT_EQ(b.sensors.imu.noise.gyro_random_walk, 3e-6);
  EXPECT_EQ(b.sensors.barometer.reference_topic, "/baro_ref");
  EXPECT_EQ(b.sensors.external_odometry.prior, OdometryPrior::True);
  EXPECT_EQ(b.sensors.camera.time_offset, 0.03);
  EXPECT_EQ(b.sensors.lidar.time_offset, -0.05);
  EXPECT_EQ(b.sensors.imu.time_offset, 0.002);
  EXPECT_EQ(b.sensors.imu.gravity_priors, GravityPriors::False);
  EXPECT_EQ(b.sensors.imu.gyro_deskew, DeskewMode::True);
  EXPECT_EQ(b.sensors.lidar.max_tilt_deg, 3.5);
  EXPECT_EQ(b.sensors.lidar.keyframe_voxel, 0.12);
  EXPECT_TRUE(b.sensors.lidar.drop_moving);
  EXPECT_EQ(b.sensors.barometer.time_offset, 0.4);
  EXPECT_EQ(b.sensors.barometer.max_vertical_speed, 7.5);
  EXPECT_EQ(b.sensors.barometer.jump_margin_m, 0.8);
  EXPECT_EQ(b.sensors.barometer.step_confirm_s, 1.5);
  EXPECT_EQ(b.sensors.external_odometry.time_offset, -1.0);
  EXPECT_TRUE(b.sensors.gnss.enabled);
  EXPECT_EQ(b.sensors.gnss.topic, "/rover/fix");
  EXPECT_EQ(b.sensors.gnss.time_offset, 0.25);
  EXPECT_FALSE(b.sensors.gnss.correct_map);
  EXPECT_EQ(b.fusion.odometry_from, OdometryFrom::Lidar);
  EXPECT_EQ(b.fusion.loop_closure_from, LoopClosureFrom::Both);
  EXPECT_EQ(b.fusion.colorize_memory_mb, 512);
  EXPECT_FALSE(b.fusion.colorize_cloud);
  EXPECT_EQ(b.multifloor.mode, LevelMode::Planar);
  EXPECT_EQ(b.multifloor.floor_height_prior, 3.92);
  EXPECT_EQ(b.output.publish_tf, false);
  EXPECT_TRUE(b.output.fuse_on_save);
  EXPECT_TRUE(b.output.traversability.enabled);
  EXPECT_EQ(b.output.traversability.max_step, 0.12);
  EXPECT_EQ(b.output.traversability.max_slope_deg, 22.5);
  EXPECT_EQ(b.output.traversability.max_roughness, 0.03);
  EXPECT_EQ(b.output.traversability.height, 1.4);
  EXPECT_EQ(b.output.autosave_period_s, 120.0);
  EXPECT_EQ(b.runtime.seed, 18446744073709551615ULL);
}

// What the defaults leave out reads back too: no height prior, the bias measured or only said, the
// colouring the default (written, it would be a choice and warn without a camera).
TEST(ProfileWriter, KeepsTheChoicesLeftToTheNode) {
  Config c;
  c.sensors.lidar.enabled = true;
  c.multifloor.floor_height_prior.reset();
  for (const bool bias_auto : {true, false}) {
    c.sensors.imu.accel_bias_auto = bias_auto;
    const auto r = load_profile_string(profile_to_yaml(c));
    ASSERT_TRUE(r.ok()) << errors_of(r).front();
    EXPECT_TRUE(r.warnings.empty()) << r.warnings.front().message;
    EXPECT_FALSE(r.config->multifloor.floor_height_prior.has_value());
    EXPECT_FALSE(r.config->sensors.imu.accel_bias.has_value());
    EXPECT_EQ(r.config->sensors.imu.accel_bias_auto, bias_auto);
    EXPECT_TRUE(r.config->fusion.colorize_cloud);
    EXPECT_FALSE(r.config->fusion.colorize_cloud_explicit);
  }
  for (const Platform p : {Platform::Handheld, Platform::Ground, Platform::Aerial}) {
    c.robot.platform = p;
    c.sensors.imu.enabled = true;  // an aerial platform without one is warned about
    const auto r = load_profile_string(profile_to_yaml(c));
    ASSERT_TRUE(r.ok()) << errors_of(r).front();
    EXPECT_EQ(r.config->robot.platform, p);
  }
}

// Every option the loader knows is written (an option added to the loader has to be added to the
// writer), and nothing else.
TEST(ProfileWriter, WritesEveryOption) {
  std::set<std::string> expected;
  for (const auto& k : profile_keys())
    if (k != "multifloor.enabled") expected.insert(k);  // the old spelling of `mode`
  EXPECT_EQ(written_keys(profile_to_yaml(unusual_config())), expected);
}

// What a configuration changes from another, as profile lines: what a scenario's report lists.
TEST(ProfileWriter, ListsTheChangesFromTheDefaults) {
  EXPECT_TRUE(profile_changes(Config{}).empty());
  Config c;
  c.sensors.lidar.enabled = true;
  c.multifloor.tracking_loss_timeout = 0.5;
  c.multifloor.floor_height_prior.reset();
  c.robot.platform = Platform::Ground;
  EXPECT_EQ(profile_changes(c),
            (std::vector<std::string>{"robot.platform: ground", "sensors.lidar.enabled: true",
                                      "multifloor.floor_height_prior: null",
                                      "multifloor.tracking_loss_timeout: 0.5"}));
  Config base = c;
  base.sensors.lidar.enabled = false;
  EXPECT_EQ(profile_changes(c, base), (std::vector<std::string>{"sensors.lidar.enabled: true"}));
  c.fusion.colorize_cloud_explicit = true;  // written only when set: a change of its own
  EXPECT_EQ(profile_changes(c, base).back(), "fusion.colorize_cloud: true");
}

// Every value of every choice is written as the loader spells it (`odometry_from: external` is no
// valid profile, but a configuration that holds it is still written as it is).
TEST(ProfileWriter, WritesEveryChoiceAsTheLoaderSpellsIt) {
  Config c;
  c.robot.platform = Platform::Ground;
  c.sensors.camera = {true, "/rgb", "/depth", "/info"};
  c.sensors.lidar.enabled = true;
  c.sensors.external_odometry = {true, "/odom", "", OdometryPrior::Auto};
  const auto reads_back = [](const Config& cfg) {
    const auto r = load_profile_string(profile_to_yaml(cfg));
    EXPECT_TRUE(r.ok()) << (r.ok() ? "" : errors_of(r).front());
    return r.ok() ? *r.config : Config{};
  };
  for (const auto o : {OdometryFrom::Auto, OdometryFrom::Camera, OdometryFrom::Lidar}) {
    c.fusion.odometry_from = o;
    EXPECT_EQ(reads_back(c).fusion.odometry_from, o);
  }
  c.fusion.odometry_from = OdometryFrom::External;
  EXPECT_NE(profile_to_yaml(c).find("  odometry_from: external\n"), std::string::npos);
  c.fusion.odometry_from = OdometryFrom::Auto;
  for (const auto l : {LoopClosureFrom::Auto, LoopClosureFrom::Camera, LoopClosureFrom::Lidar,
                       LoopClosureFrom::Both}) {
    c.fusion.loop_closure_from = l;
    EXPECT_EQ(reads_back(c).fusion.loop_closure_from, l);
  }
  for (const auto m : {LevelMode::Floors, LevelMode::Single, LevelMode::Planar}) {
    c.multifloor.mode = m;
    EXPECT_EQ(reads_back(c).multifloor.mode, m);
  }
  for (const auto d : {DeskewMode::Auto, DeskewMode::True, DeskewMode::False}) {
    c.sensors.lidar.deskew = d;
    EXPECT_EQ(reads_back(c).sensors.lidar.deskew, d);
  }
  for (const auto g : {GravityPriors::Auto, GravityPriors::True, GravityPriors::False}) {
    c.sensors.imu.gravity_priors = g;
    EXPECT_EQ(reads_back(c).sensors.imu.gravity_priors, g);
  }
  for (const auto d : {DeskewMode::Auto, DeskewMode::True, DeskewMode::False}) {
    c.sensors.imu.gyro_deskew = d;
    EXPECT_EQ(reads_back(c).sensors.imu.gyro_deskew, d);
  }
  c.sensors.lidar.max_tilt_deg.reset();
  EXPECT_FALSE(reads_back(c).sensors.lidar.max_tilt_deg.has_value());
  c.sensors.lidar.keyframe_voxel.reset();
  EXPECT_FALSE(reads_back(c).sensors.lidar.keyframe_voxel.has_value());
  for (const auto p : {OdometryPrior::Auto, OdometryPrior::True, OdometryPrior::False}) {
    c.sensors.external_odometry.prior = p;
    EXPECT_EQ(reads_back(c).sensors.external_odometry.prior, p);
  }
  for (const auto f : {FeatureType::Orb, FeatureType::Xfeat}) {
    c.sensors.camera.features = f;
    EXPECT_EQ(reads_back(c).sensors.camera.features, f);
  }
  for (const auto t : {LidarType::ThreeD, LidarType::Planar}) {
    c.sensors.lidar.type = t;
    EXPECT_EQ(reads_back(c).sensors.lidar.type, t);
  }
  c.sensors.lidar.type = LidarType::ThreeD;
  c.sensors.lidar.extra_topics = {"/lidar_b/points", "/lidar c"};
  EXPECT_EQ(reads_back(c).sensors.lidar.extra_topics, c.sensors.lidar.extra_topics);
  c.sensors.lidar.extra_topics.clear();
  EXPECT_TRUE(reads_back(c).sensors.lidar.extra_topics.empty());
  c.sensors.camera.features = FeatureType::Orb;
  c.sensors.camera.extra_cameras = {{"/rear/color", "/rear/depth", "/rear/info"},
                                    {"/left color", "/left/depth", "/left/info"}};
  EXPECT_EQ(reads_back(c).sensors.camera.extra_cameras, c.sensors.camera.extra_cameras);
  c.sensors.camera.extra_cameras.clear();
  EXPECT_TRUE(reads_back(c).sensors.camera.extra_cameras.empty());
  c.sensors.imu.backup_topic = "/zed/imu";
  EXPECT_EQ(reads_back(c).sensors.imu.backup_topic, "/zed/imu");
}

// A backup IMU is another topic (ADR-0196).
TEST(Rules, ABackupImuIsAnotherTopic) {
  const auto load = [](const std::string& imu) {
    return load_profile_string(
        "strataslam: {version: 1}\nrobot: {platform: ground}\nsensors: {lidar: {enabled: true, "
        "topic: /points}, imu: {enabled: true, topic: /imu" +
        imu + "}}\n");
  };
  auto r = load(", backup_topic: /imu2");
  ASSERT_TRUE(r.ok()) << errors_of(r).front();
  EXPECT_EQ(r.config->sensors.imu.backup_topic, "/imu2");
  r = load("");
  ASSERT_TRUE(r.ok());
  EXPECT_TRUE(r.config->sensors.imu.backup_topic.empty());
  EXPECT_TRUE(has_error(load(", backup_topic: /imu"),
                        "config error: sensors.imu.backup_topic: is the primary's topic"));
}

// More LiDARs join the primary (ADR-0195): 3D ones, each topic once and none the primary's.
TEST(Rules, ExtraLidarsAreOtherThreeDTopics) {
  const auto load = [](const std::string& lidar) {
    return load_profile_string(
        "strataslam: {version: 1}\nrobot: {platform: ground}\nsensors: {lidar: {enabled: true, "
        "topic: /a" +
        lidar + "}}\n");
  };
  auto r = load(", extra_topics: [/b, /c]");
  ASSERT_TRUE(r.ok()) << errors_of(r).front();
  EXPECT_EQ(r.config->sensors.lidar.extra_topics, (std::vector<std::string>{"/b", "/c"}));
  r = load("");
  ASSERT_TRUE(r.ok());
  EXPECT_TRUE(r.config->sensors.lidar.extra_topics.empty());
  EXPECT_TRUE(load(", extra_topics: []").ok());
  EXPECT_TRUE(has_error(load(", extra_topics: [/b, /a]"),
                        "config error: sensors.lidar.extra_topics: \"/a\" is the primary's topic"));
  EXPECT_TRUE(has_error(load(", extra_topics: [/b, /b]"),
                        "config error: sensors.lidar.extra_topics: \"/b\" is listed twice"));
  EXPECT_TRUE(has_error(load(", extra_topics: [\"\"]"),
                        "config error: sensors.lidar.extra_topics: a topic must not be empty"));
  EXPECT_TRUE(
      has_error(load(", extra_topics: /b"),
                "config error: sensors.lidar.extra_topics: expected a list of names, [a, b]"));
  EXPECT_TRUE(
      has_error(load(", extra_topics: [[/b]]"),
                "config error: sensors.lidar.extra_topics: expected a list of names, [a, b]"));
  EXPECT_TRUE(
      has_error(load(", type: 2d, extra_topics: [/b]"),
                "config error: sensors.lidar.extra_topics: only with a 3D LiDAR (type: 3d): "
                "a planar scanner's sweeps are not merged"));
}

// More cameras (ADR-0242): each with its three topics, and none another camera's.
TEST(Rules, ExtraCamerasHaveTheirOwnTopics) {
  const auto load = [](const std::string& extra) {
    return load_profile_string(
        "strataslam: {version: 1}\nrobot: {platform: ground}\nsensors: {camera: {rgb_topic: /c, "
        "depth_topic: /d, info_topic: /i" +
        extra + "}}\n");
  };
  auto r = load(
      ", extra_cameras: [{rgb_topic: /c2, depth_topic: /d2, info_topic: /i2}, {rgb_topic: /c3, "
      "depth_topic: /d3, info_topic: /i3}]");
  ASSERT_TRUE(r.ok()) << errors_of(r).front();
  ASSERT_EQ(r.config->sensors.camera.extra_cameras.size(), 2u);
  EXPECT_EQ(r.config->sensors.camera.extra_cameras[1], (CameraTopics{"/c3", "/d3", "/i3"}));
  EXPECT_TRUE(load("").config->sensors.camera.extra_cameras.empty());
  EXPECT_TRUE(load(", extra_cameras: []").ok());
  EXPECT_TRUE(has_error(load(", extra_cameras: [{rgb_topic: /c2, depth_topic: /d2}]"),
                        "config error: sensors.camera.extra_cameras[0].info_topic: required"));
  EXPECT_TRUE(has_error(
      load(", extra_cameras: [{rgb_topic: /c2, depth_topic: /d, info_topic: /i2}]"),
      "config error: sensors.camera.extra_cameras[0].depth_topic: \"/d\" is another camera's"));
  EXPECT_TRUE(
      has_error(load(", extra_cameras: /c2"),
                "config error: sensors.camera.extra_cameras: expected a list, one item for each"));
  EXPECT_TRUE(has_error(load(", extra_cameras: [/c2]"),
                        "config error: sensors.camera.extra_cameras[0]: expected a map"));
  EXPECT_TRUE(has_error(load(", extra_cameras: [{rgb_topic: /c2, depth_topic: /d2, info_topic: "
                             "/i2, depth_max: 3}]"),
                        "config error: sensors.camera.extra_cameras[0].depth_max: unknown key"));
  EXPECT_TRUE(has_error(load(", features: xfeat, extra_cameras: [{rgb_topic: /c2, depth_topic: "
                             "/d2, info_topic: /i2}]"),
                        "config error: sensors.camera.extra_cameras: only with features: orb: the "
                        "others come from outside, of one camera"));
}
