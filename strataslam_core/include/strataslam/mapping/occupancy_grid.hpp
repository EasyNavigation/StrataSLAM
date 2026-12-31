#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "strataslam/common/result.hpp"
#include "strataslam/io/map_io.hpp"

namespace strataslam {

/// What an occupancy grid of a floor takes as obstacles: the points between `min_height` and
/// `max_height` above the base of the keyframe that saw them (m), in cells of `resolution` m, the
/// grid `margin` m beyond the farthest of them. As `strataslam export --format grid`.
struct GridOptions {
  double resolution = 0.05;
  double min_height = 0.05;
  double max_height = 2.0;
  double margin = 0.5;
  /// With the base well above the ground the keyframes see (a hand-held rig, a drone, a base frame
  /// on top of the robot) the band is taken from that ground instead, from kGroundClear to
  /// `max_height` above it: measured from a base at 1.2 m it reached the ceiling and missed what
  /// stands on the floor (ADR-0275). False: from the base, whatever it stands on.
  bool from_ground = true;
  /// Memory for the counts: a grid that takes more is refused, or with `coarsen` made with cells
  /// twice as large until it fits.
  uint64_t max_bytes = 4ull << 30;
  bool coarsen = false;
};

/// A floor's occupancy grid (ADR-0068, ADR-0193), as `strataslam_tools.grid` builds it: the
/// height band cut into layers of 0.1 m, each cell of each layer counting the keyframes whose
/// points hit it and those whose rays, from the sensor to a point, crossed it (each keyframe
/// once, and not as crossed where it hit).
struct OccupancyGrid {
  int rows = 0, cols = 0, layers = 0;
  double resolution = 0.05;
  double origin_x = 0.0, origin_y = 0.0;  ///< the lower-left corner of cell (0, 0), floor frame
  double min_height = 0.05, max_height = 2.0;  ///< the band, over the base of each keyframe (m)
  std::vector<uint16_t> hits, passes;          ///< [layer][row][col], row 0 at the lowest y

  /// The largest over its layers of the fraction of a cell's observations that hit it; NaN where
  /// no layer was observed. Row 0 at the lowest y.
  std::vector<double> occupancy() const;
  /// The PGM's pixels, top row first: 0 occupied ... 254 free, 205 unknown (nav2's trinary).
  std::vector<uint8_t> image() const;
};

/// m above the ground, the lowest obstacle of a band measured from it: the base's height over it
/// changes from step to step.
constexpr double kGroundClear = 0.2;

/// How high the ground the keyframes see lies over their base (m, negative: under it), when the
/// base stands well above it; 0 for a base on the ground or near it, or with no ground in sight.
double ground_under_base(const FloorData& floor);

/// The grid of a floor from its keyframes and their clouds (and depth clouds), rays from
/// `cloud_origin` / `depth_origin` (from the base, horizontal, in a map without them). An error
/// for clouds in the sensor's frame (a map written before `cloud_frame`, ADR-0062) or no point
/// within the band.
Result<OccupancyGrid> floor_grid(const FloorData& floor, const GridOptions& options = {});

/// `<pgm>` and the YAML beside it (same name, `.yaml`), as nav2's map_server loads them.
Result<void> write_grid(const OccupancyGrid& grid, const std::string& pgm);

/// The grid of `floor` written into its folder of the map saved in `map_dir`
/// (`floor_<k>/occupancy.pgm` and `.yaml`): what was written, or why not.
std::string write_floor_grid(const std::string& map_dir, const FloorData& floor,
                             const GridOptions& options = {});

}  // namespace strataslam
