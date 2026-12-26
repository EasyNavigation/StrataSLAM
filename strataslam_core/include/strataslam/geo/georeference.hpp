#pragma once

#include <Eigen/Core>
#include <optional>
#include <set>
#include <utility>
#include <vector>

#include "strataslam/io/map_io.hpp"
#include "strataslam/sensors/measurements.hpp"

namespace strataslam {

/// How the map is fitted to its GNSS fixes (ADR-0191).
struct GeoreferenceTuning {
  /// s: a fix is placed on the trajectory between two of its poses (keyframes, revisits) of one
  /// floor and one session at most this far apart, or within `edge_s` of one at its ends.
  double max_gap_s = 10.0;
  double edge_s = 0.5;
  /// m: a fix agrees with a fit within this much horizontally, and within `inlier_vertical_m` of
  /// the agreeing fixes' median height. A receiver's own covariance is no bound: the Summit XL's
  /// claimed 22 m where its fixes were within 1-2 m of the map.
  double inlier_horizontal_m = 2.0;
  double inlier_vertical_m = 4.0;
  /// The horizontal bound grows, and the vertical one with it, up to `max_inlier_m` while the
  /// errors of the fixes within it reach past it: a bound of 2 m on a receiver 5 m off keeps the
  /// few fixes that happen to agree, and says a sigma several times under its error (audit
  /// MAPA-06).
  double max_inlier_m = 40.0;
  /// m: two fixes this far apart on the map at least propose a fit.
  double min_pair_m = 10.0;
  int ransac_iterations = 2000;
  /// Below these, the map is not georeferenced.
  size_t min_fixes = 10;
  double max_heading_sigma_deg = 5.0;
  /// m: the standard deviations taken for a receiver that gave no covariance.
  double unknown_sigma_horizontal_m = 5.0, unknown_sigma_vertical_m = 10.0;
};

/// A fix with a position, and how far off it may be (m): as its receiver says, or, when that said
/// nothing, the tuning's.
bool usable(const GnssFix& fix);
double sigma_of(const GnssFix& fix, bool horizontal, const GeoreferenceTuning& tuning = {});

/// Whether each fix moved from the one before as the odometry did. A reflection puts one fix tens
/// of metres off and the next is right again: neither that one nor the first after it agrees with
/// its neighbour. A receiver that stays off, as after a new set of satellites, agrees again at its
/// second fix.
class FixStep {
 public:
  /// The antenna at the fix by the odometry (its frame), the fix (east, north, up), its horizontal
  /// sigma (m), and the turn from the odometry's frame to the Earth's, when it is known: without it
  /// only the distances are compared. False for the first.
  bool agrees(const Eigen::Vector3d& by_odometry, const Eigen::Vector3d& enu, double sigma,
              const std::optional<Eigen::Matrix3d>& R_enu_odom);

 private:
  struct Fix {
    Eigen::Vector3d by_odometry, enu;
    double sigma;
  };
  std::optional<Fix> last_;
};

/// A fix and where its antenna was on the map frame.
struct PlacedFix {
  GnssFix fix;
  Eigen::Vector3d antenna_in_map = Eigen::Vector3d::Zero();
};

/// The fit of the map frame to `placed` (the map's z up, as its floors are gravity-aligned): the
/// heading and the origin's east, north and up, RANSAC on pairs of fixes then weighted least
/// squares on those that agree, the covariance from their residuals. `residuals` and `used` get one
/// entry per placed fix (horizontal, vertical m). `received` counts every fix, placed or not.
Georeference fit_georeference(const std::vector<PlacedFix>& placed, size_t received,
                              std::vector<Eigen::Vector2d>* residuals, std::vector<bool>* used,
                              const GeoreferenceTuning& tuning = {});

/// What a map loaded brings of the runs before this one. Its fixes keep the keyframe each was
/// placed by, and a fix of this run is placed on this run's poses alone: by its stamp only, two
/// runs whose clocks overlap (a simulated time from 0, a robot without a clock of its own, the
/// same bag again) swapped their fixes (audit MAPA-07).
struct EarlierRuns {
  struct Fix {
    GnssFix fix;
    KeyframeId keyframe = 0;
    Eigen::Vector3d antenna_in_keyframe = Eigen::Vector3d::Zero();
  };
  std::vector<Fix> fixes;
  std::set<SessionId> sessions;
  std::set<std::pair<Timestamp, KeyframeId>> revisits;  ///< (stamp, anchor)

  /// The fixes and the poses of `floor`, as saved.
  void add(const FloorData& floor);
};

/// Places each of `fixes` on `map`'s trajectory (a fix off it, before the first pose, in a gap or
/// a fix without a position, is left out; one on a floor not placed is kept but not used), fills
/// each floor's `gnss` and the map's `georef` (none without fixes). A floor's `gnss` already there
/// is replaced: pass every fix of the map, those of earlier runs in `earlier`.
void georeference_map(MapData& map, const std::vector<GnssFix>& fixes,
                      const GeoreferenceTuning& tuning = {}, const EarlierRuns& earlier = {});

}  // namespace strataslam
