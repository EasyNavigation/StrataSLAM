#pragma once

#include <Eigen/Core>
#include <optional>
#include <string>

#include "strataslam/geometry/pose4.hpp"
#include "strataslam/io/point_cloud.hpp"

namespace strataslam {

/// Floors of a building share structure along the vertical (walls, shafts, columns, the footprint
/// itself), so two floor maps can be registered against each other. This is the general way to
/// remove the drift that the odometry accumulates along a ramp or a stairwell; it assumes nothing
/// about the shape of the building and it refuses to answer when the structure does not decide the
/// alignment (floors that do not stack, repetitive layouts, too little structure).
struct StackingOptions {
  double cell = 0.4;   ///< m, raster resolution of the first, coarse search
  double z_min = 0.4;  ///< m above the floor frame: points between z_min and z_max are structure
  double z_max = 3.0;  ///< (floor, furniture and ceilings are left out)
  double search_radius = 25.0;   ///< m around the initial relative position
  double yaw_window_deg = 30.0;  ///< +- around the initial relative heading
  double yaw_step_deg = 1.5;
  int min_cells = 150;      ///< occupied cells needed on each floor
  double min_score = 0.35;  ///< fraction of the smaller structure that lies on the other one
  double peak_ratio =
      1.25;  ///< best score over the best score elsewhere: below it the answer is ambiguous
  double exclusion_m = 3.0;      ///< "elsewhere": farther than this ...
  double exclusion_deg = 6.0;    ///< ... or turned by more than this from the best pose
  bool allow_ambiguous = false;  ///< return the best pose flagged `ambiguous` instead of refusing
                                 ///< (to report candidates)
  /// How far the initial relative pose can be off, one sigma (unset: unknown), as the transitions
  /// that chained it measured it. When the best pose lies within `prior_sigmas` of them of the
  /// initial one, a pose outside that region competes no more: the transitions rule it out. It
  /// never makes a match where there was none, and a best pose outside the region is judged
  /// against every other, as without it (ADR-0088).
  std::optional<double> prior_xy_sigma;   ///< m
  std::optional<double> prior_yaw_sigma;  ///< rad
  double prior_sigmas = 3.0;
  double prior_min_xy = 1.0;       ///< m: the region is never narrower than this ...
  double prior_min_yaw_deg = 3.0;  ///< ... nor than this
  /// A point both floors' frames know, up to how far apart (ADR-0170): where the body was when a
  /// turn nothing measured cut the odometry between them. Only the poses that put `in_b` within
  /// `reach` m of `in_a` (2D, in each floor's frame) compete, at any heading: the others would have
  /// the body jump. Search the headings and translations that allow (`yaw_window_deg`,
  /// `search_radius`) around an initial pose that keeps the point.
  struct Pivot {
    Eigen::Vector2d in_a = Eigen::Vector2d::Zero(), in_b = Eigen::Vector2d::Zero();
    double reach = 0.0;
  };
  std::optional<Pivot> pivot;
};

struct StackingMatch {
  Pose4 a_to_b;      ///< pose of floor b's frame in floor a's frame (the height is the initial one)
  double score = 0;  ///< fraction of the smaller structure explained by the other floor
  double runner_up = 0;  ///< best score at a distinct pose (the prior allows, when it decided)
  /// The best score at a distinct pose the prior ruled out (0: none, or no prior used).
  double ruled_out = 0;
  bool ambiguous = false;  ///< only with `allow_ambiguous`: another pose scores almost as well
  int cells_a = 0, cells_b = 0;
  Eigen::Matrix4d covariance =
      Eigen::Matrix4d::Identity();  ///< (yaw, x, y, z); z carries no information
};

/// Registers floor b's structure on floor a's around `initial_a_to_b` (relative pose, e.g. chained
/// through the transitions). Returns nothing, and says why in `why`, when the match is not
/// trustworthy.
std::optional<StackingMatch> match_floor_structure(
    const PointCloud& a, const PointCloud& b, const Pose4& initial_a_to_b,
    const StackingOptions& options = StackingOptions(), std::string* why = nullptr);

/// The direction of a floor's walls (ADR-0225), in its frame and modulo a quarter turn: most
/// buildings are laid out on two axes, the same on every floor.
struct WallDirection {
  double yaw = 0;        ///< rad, in [0, pi/2)
  double share = 0;      ///< fraction of the straight stretches within 3 deg of it
  double elsewhere = 0;  ///< the same about the best direction 8 deg or more away
  /// Whether the walls say it: a round building's, or one of several wings, do not.
  bool clear() const { return share >= 0.45 && share >= 2.5 * elsewhere; }
};
/// None with too few straight stretches.
std::optional<WallDirection> wall_direction(const PointCloud& cloud,
                                            const StackingOptions& options = StackingOptions());

/// The best score of floor b's structure on floor a's over the translations around `a_to_b`, at its
/// heading and up to a yaw step either side; 0 with too little structure.
double heading_score(const PointCloud& a, const PointCloud& b, const Pose4& a_to_b,
                     const StackingOptions& options = StackingOptions());

/// The turn a heading lost between two floors needs, as their walls tell it (ADR-0225).
struct WallTurn {
  double turn = 0;               ///< rad, to add to the heading of floor b in floor a's frame
  double before = 0, after = 0;  ///< the structures' score at the heading given and at the walls'
  /// Adds it to the covariance (yaw, x, y, z) of where the body arrived, `travelled` m from where
  /// it left: the heading is the walls', the place as uncertain as the turn lost may have moved it.
  void widen(Eigen::Matrix4d& covariance, double travelled) const;
};
/// None when the walls of either floor (`wall_direction`) are not clear, agree with `a_to_b`
/// within 3 deg or are farther off it than `yaw_window_deg`, or when the structures do not lie on
/// each other a tenth better along them, the body kept where it arrived (`body_in_b`).
std::optional<WallTurn> turn_to_walls(const PointCloud& a, const std::optional<WallDirection>& wa,
                                      const PointCloud& b, const std::optional<WallDirection>& wb,
                                      const Pose4& a_to_b, const Eigen::Vector3d& body_in_b,
                                      const StackingOptions& options = StackingOptions());
/// `a_to_b` turned by `turn` about where the body arrived, which stays where it is.
Pose4 turned_about(const Pose4& a_to_b, double turn, const Eigen::Vector3d& body_in_b);

}  // namespace strataslam
