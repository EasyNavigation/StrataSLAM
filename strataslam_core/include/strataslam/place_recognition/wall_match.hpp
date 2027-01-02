#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <vector>

namespace strataslam {

/// How much of what a scan sees stands where a map has it (ADR-0283). Only its walls count: the
/// ground and the ceiling are the same everywhere in a building, and with them in, a scan fits a
/// corridor built alike as well as its own.
struct WallMatchConfig {
  double max_range = 15.0;    ///< m, of the scan's points: farther, its rings are far apart
  double voxel = 0.1;         ///< m: one point of the scan in each
  double neighborhood = 0.4;  ///< m, of a point, that its plane is fitted to
  double reach = 0.2;         ///< m: a wall of the map this near is the one the scan sees
  double bin_deg = 2.0;       ///< of what a scan of the map saw from where it stood
  double beyond = 0.3;        ///< m past a point that it saw: it saw through there
};

/// A scan of the map, `T` from its frame (the LiDAR's) to the map's.
struct PlacedScan {
  const std::vector<Eigen::Vector3f>* points = nullptr;
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
};
/// What a map says of a scan's walls, as shares of them (1 and 0 without walls or map).
struct WallMatch {
  double missing = 1.0;  ///< farther than `reach` from every point of the map: it may not have
                         ///< been there, or seen it
  double denied = 0.0;   ///< missing, and a scan of the map saw through where they are
};

/// The points of `scan` on upright surfaces (`up`: the vertical, in its frame), thinned.
std::vector<Eigen::Vector3f> wall_points(const std::vector<Eigen::Vector3f>& scan,
                                         const Eigen::Vector3d& up, const WallMatchConfig& config);

/// `walls`, put in the map's frame by `T_map_scan`, against the scans of the map around.
WallMatch match_walls(const std::vector<Eigen::Vector3f>& walls,
                      const Eigen::Isometry3d& T_map_scan, const std::vector<PlacedScan>& map,
                      const WallMatchConfig& config);

}  // namespace strataslam
