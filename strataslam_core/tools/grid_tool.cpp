// Occupancy grids of a saved map (ADR-0193), as the node writes them at save time: reads <map_dir>,
// writes <out_dir>/floor_<k>.pgm and .yaml (default <map_dir>/export).
// Usage: grid_tool <map_dir> [--out dir] [--resolution m] [--min-height m] [--max-height m]
#include <cstdio>
#include <filesystem>
#include <string>

#include "strataslam/io/map_io.hpp"
#include "strataslam/mapping/occupancy_grid.hpp"

int main(int argc, char** argv) {
  if (argc < 2 || argc % 2 != 0) {
    std::fprintf(stderr,
                 "usage: %s <map_dir> [--out dir] [--resolution m] [--min-height m] "
                 "[--max-height m]\n",
                 argv[0]);
    return 2;
  }
  const std::string dir = argv[1];
  std::string out = dir + "/export";
  strataslam::GridOptions opt;
  for (int i = 2; i + 1 < argc; i += 2) {
    const std::string k = argv[i], v = argv[i + 1];
    try {
      if (k == "--out")
        out = v;
      else if (k == "--resolution")
        opt.resolution = std::stod(v);
      else if (k == "--min-height")
        opt.min_height = std::stod(v), opt.from_ground = false;
      else if (k == "--max-height")
        opt.max_height = std::stod(v), opt.from_ground = false;
      else {
        std::fprintf(stderr, "unknown option %s\n", k.c_str());
        return 2;
      }
    } catch (const std::exception&) {
      std::fprintf(stderr, "%s: not a number: %s\n", k.c_str(), v.c_str());
      return 2;
    }
  }
  const auto map = strataslam::read_map(dir);
  if (!map) {
    std::fprintf(stderr, "%s\n", map.error().message.c_str());
    return 1;
  }
  std::filesystem::create_directories(out);
  int failed = 0;
  for (const auto& f : map.value().floors) {
    const auto g = strataslam::floor_grid(f, opt);
    const std::string pgm = out + "/" + strataslam::floor_directory(f.metadata.id) + ".pgm";
    const auto w = g ? strataslam::write_grid(g.value(), pgm) : strataslam::Result<void>(g.error());
    if (!w) {
      std::fprintf(stderr, "floor %d: %s\n", f.metadata.id, w.error().message.c_str());
      ++failed;
      continue;
    }
    std::printf("%s: %d x %d cells\n", pgm.c_str(), g.value().cols, g.value().rows);
  }
  return failed ? 1 : 0;
}
