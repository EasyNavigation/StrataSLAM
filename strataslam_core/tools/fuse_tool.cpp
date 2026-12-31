// Offline floor fusion of a saved map: reads <map_dir>, writes <map_dir>/fused/.
// Usage: fuse_tool <map_dir> [--anchors anchors.yaml] [--floor-height-prior m|none]
#include <cmath>
#include <cstdio>
#include <exception>
#include <optional>
#include <sstream>
#include <string>

#include "strataslam/fusion/fusion.hpp"

namespace {

int usage(const char* program) {
  std::fprintf(stderr,
               "usage: %s <map_dir> [--anchors file.yaml] [--floor-height-prior m|none] "
               "[--stacking on|off] [--same-level A,B;C,D]\n",
               program);
  return 2;
}

/// A height in metres, above 0; none of `text` that is no such number.
bool read_height(const std::string& text, double* height) {
  try {
    size_t read = 0;
    *height = std::stod(text, &read);
    return read == text.size() && std::isfinite(*height) && *height > 0.0;
  } catch (const std::exception&) {
    return false;
  }
}

int run(int argc, char** argv) {
  if (argc < 2) return usage(argv[0]);
  const std::string dir = argv[1];
  strataslam::FusionOptions opt;
  bool height_given = false;
  for (int i = 2; i < argc; i += 2) {
    const std::string k = argv[i];
    if (i + 1 == argc) {
      std::fprintf(stderr, "%s: a value is missing\n", k.c_str());
      return usage(argv[0]);
    }
    const std::string v = argv[i + 1];
    if (k == "--anchors") {
      const auto a = strataslam::load_anchors(v);
      if (!a) {
        std::fprintf(stderr, "%s\n", a.error().message.c_str());
        return 1;
      }
      opt.anchors = a.value();
    } else if (k == "--same-level") {  // "2,3;0,4"
      std::stringstream ss(v);
      std::string pair;
      while (std::getline(ss, pair, ';')) {
        strataslam::SameLevel s;
        if (std::sscanf(pair.c_str(), "%d,%d", &s.a, &s.b) != 2) {
          std::fprintf(stderr, "bad --same-level pair '%s' (expected A,B)\n", pair.c_str());
          return 2;
        }
        opt.same_level.push_back(s);
      }
    } else if (k == "--stacking") {
      if (v != "on" && v != "off") {
        std::fprintf(stderr, "bad --stacking '%s' (expected on or off)\n", v.c_str());
        return 2;
      }
      opt.auto_stacking = (v == "on");
    } else if (k == "--floor-height-prior") {
      double height = 0.0;
      const bool none = v == "none";
      if (!none && !read_height(v, &height)) {
        std::fprintf(stderr, "bad --floor-height-prior '%s' (expected metres, above 0, or none)\n",
                     v.c_str());
        return 2;
      }
      height_given = true;
      opt.floor_height_prior = none ? std::nullopt : std::optional<double>(height);
    } else {
      std::fprintf(stderr, "unknown option '%s'\n", k.c_str());
      return usage(argv[0]);
    }
  }
  const auto map = strataslam::read_map(dir);
  if (!map) {
    std::fprintf(stderr, "%s\n", map.error().message.c_str());
    return 1;
  }
  if (!height_given) {  // the map's own profile gives it (ADR-0280)
    opt.floor_height_prior = strataslam::floor_height_of_profile(map.value().profile_yaml);
    if (opt.floor_height_prior && map.value().floors.size() > 1)
      std::fprintf(stderr,
                   "floor height %g m, from the map's profile (--floor-height-prior none fuses "
                   "without it)\n",
                   *opt.floor_height_prior);
  }
  const auto result = strataslam::fuse_and_write(dir, map.value(), opt);
  if (!result) {
    std::fprintf(stderr, "%s\n", result.error().message.c_str());
    return 1;
  }
  for (const auto& warn : result.value().warnings)
    std::fprintf(stderr, "warning: %s\n", warn.c_str());
  std::string yaml = result.value().transforms_yaml();
  if (yaml.empty() || yaml.back() != '\n') yaml += '\n';
  std::printf("%s# written to %s/fused\n", yaml.c_str(), dir.c_str());
  return 0;
}

}  // namespace

int main(int argc, char** argv) {
  try {
    return run(argc, argv);
  } catch (const std::exception& e) {
    std::fprintf(stderr, "%s: %s\n", argc > 1 ? argv[1] : argv[0], e.what());
    return 1;
  }
}
