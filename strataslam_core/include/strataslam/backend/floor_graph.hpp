#pragma once

#include <gtsam/geometry/Pose3.h>
#include <gtsam/nonlinear/ISAM2.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>

#include <map>
#include <memory>
#include <optional>
#include <unordered_map>
#include <utility>
#include <vector>

#include "strataslam/common/result.hpp"
#include "strataslam/common/types.hpp"
#include "strataslam/geometry/pose4.hpp"
#include "strataslam/io/map_io.hpp"

namespace strataslam {

struct BackendConfig {
  double odom_sigma_trans = 0.02;  ///< m, per-keyframe odometry
  double odom_sigma_rot = 0.004;   ///< rad
  double degraded_scale = 10.0;    ///< noise multiplier when tracking is Degraded
  double loop_sigma_trans = 0.05;
  double loop_sigma_rot = 0.01;
  double loop_cauchy_k = 1.0;       ///< robust kernel parameter (whitened units)
  double bridge_sigma_trans = 1.0;  ///< weak link between consecutive sessions of a floor
  double bridge_sigma_rot = 0.2;
  /// A link across a frontend restart spans the time the body moved unseen: its uncertainty grows
  /// with that time, at the speed before the loss and at least at bridge_speed (walking pace), and
  /// turning up to bridge_turn_rate.
  double bridge_speed = 1.4;      ///< m/s
  double bridge_turn_rate = 0.3;  ///< rad/s
  /// The odometry drifts with the distance it travels: a bridge spanning that much of it (the body
  /// went round other floors before coming back) is no tighter across the floor than this per
  /// metre. Its heading and height keep their sigmas (ADR-0093).
  double bridge_drift = 0.05;          ///< m of horizontal uncertainty per m travelled
  double baro_sigma = 0.10;            ///< m, per consecutive-keyframe barometric height difference
  double gravity_sigma = 0.02;         ///< rad, attitude prior from a quasi-static IMU window
  double plane_sigma = 0.01;           ///< m, planar mode: height of the base in the floor frame
  double plane_attitude_sigma = 0.01;  ///< rad, planar mode: roll and pitch of the base
  double mahalanobis_chi2 = 22.46;     ///< chi2(6 dof) at 0.999
  /// deg: a loop closure that turns the graph by more than this is refused whatever the gate says.
  /// The gate is linear in the error, and wrong far from it: a half turn with the heading known to
  /// 40 deg (a Degraded corridor's x10, after 110 m) passed it (re-audit C2, ADR-0176).
  double loop_max_turn_deg = 90.0;
  /// A loaded map's keyframes are held at their saved poses by a prior of these sigmas: the map
  /// loaded is the reference the run adds to (ADR-0146).
  double map_sigma_rot = 1e-3;    ///< rad
  double map_sigma_trans = 1e-3;  ///< m
  /// A receiver's errors last: its fixes `gnss_every_s` apart count as one every two of
  /// `gnss_error_lasts_s` (ADR-0230).
  double gnss_error_lasts_s = 60.0;
  double gnss_every_s = 5.0;
  /// Robust kernel of the fixes (whitened units): at 1, those that showed 30 m of drift were taken
  /// for reflections.
  double gnss_cauchy_k = 3.0;
  size_t gnss_min_fixes = 10;     ///< before they place the floor on the Earth
  double gnss_min_span = 5.0;     ///< and the ground they cover, in sigmas of theirs ...
  double gnss_min_span_m = 20.0;  ///< ... and in m
  double gnss_tilt_sigma = 0.02;  ///< rad, how far from level a floor's frame may be
  /// The run's fixes hold its floors. A step the LiDAR doubts may then be short by a good part of
  /// itself, scan after scan (a motorway: 1.0 m seen of every 2.2, for 20 s), and `degraded_scale`
  /// is too stiff for that and lets its turn loose: the fixes bent the road instead of making it
  /// longer, or were left out. It is `gnss_degraded_slip` of its length instead, and its turn
  /// `gnss_degraded_rot_scale` times the nominal.
  bool gnss_holds = false;
  double gnss_degraded_slip = 0.5;
  double gnss_degraded_rot_scale = 2.0;
};

/// Pose graph of one floor (submap): keyframe poses in the floor frame, iSAM2 incremental
/// optimization and batch optimization when the floor is closed.
class FloorGraph {
 public:
  FloorGraph(FloorId id, const gtsam::Pose3& T_odom_floor, const BackendConfig& config);

  FloorId id() const { return id_; }
  const gtsam::Pose3& T_odom_floor() const { return T_odom_floor_; }
  Pose4 origin() const;  ///< floor frame origin in the odometry frame as Pose4

  struct Node {
    KeyframeId id;
    Timestamp stamp;
    SessionId session;
    gtsam::Pose3 initial;  ///< T_floor_base from odometry
  };

  /// `bridge_from` = previous keyframe of an earlier session to link with a weak factor.
  /// `bridge_blind_s`: how long the odometry was blind between the two (seconds); unknown, the
  /// time between the keyframes. `bridge_travel_m`: how far the odometry carried the body between
  /// them, horizontally (none: not known, nothing added).
  ///
  /// Every change to the graph is one step (ADR-0100): a measurement that is not finite is refused
  /// before anything changes (a non-finite `baro_dz` drops only its own factor), and an update the
  /// solver throws on, or one that leaves a pose non-finite, is undone. On an error the keyframe is
  /// not in the graph and the graph is as it was.
  /// `odom_shape`: the odometry step's covariance as a multiple of the nominal one (base frame,
  /// [rot, trans]): larger along what the scans did not observe (ADR-0103). Without it the step's
  /// covariance is `noise_scale`^2 times the nominal.
  Result<void> add_keyframe(
      KeyframeId id, Timestamp stamp, SessionId session, const gtsam::Pose3& T_floor_base,
      std::optional<KeyframeId> odom_from, const gtsam::Pose3& odom_rel, double noise_scale,
      std::optional<KeyframeId> bridge_from, std::optional<double> baro_dz = std::nullopt,
      std::optional<double> bridge_blind_s = std::nullopt,
      std::optional<double> bridge_travel_m = std::nullopt,
      const std::optional<Eigen::Matrix<double, 6, 6>>& odom_shape = std::nullopt);
  /// A saved map's keyframes (`initial`: their poses in the floor frame) and its edges, into an
  /// empty graph (ADR-0146). Each keyframe is held at its pose (`map_sigma_*`); the edges between
  /// two of them are added as they were saved, their information as written. Nothing is kept on
  /// an error.
  Result<void> load(const std::vector<Node>& nodes, const std::vector<EdgeRecord>& edges);
  /// Gravity-attitude prior on one keyframe: `up_body` is the measured up direction (any length
  /// but zero; refused when zero or not finite).
  Result<void> add_gravity(KeyframeId id, const Eigen::Vector3d& up_body, double sigma_rad);
  /// Up in a keyframe's frame, by the IMU.
  struct Up {
    KeyframeId id = 0;
    Eigen::Vector3d up = Eigen::Vector3d::UnitZ();
    double sigma_rad = 0.0;
  };
  /// The IMU's vertical was off by the same turn of the body all along (its accelerometer's offset,
  /// or a mounting off its TF, once measured): the gravity priors of the keyframes from `from` on
  /// are turned by `turn`, those of `ups` (keyframe, up already right, sigma) added, and the floor
  /// optimized again, free to tilt about its first keyframe where they tell its level (ADR-0274).
  /// On an error the graph stays as it was.
  Result<void> relevel(KeyframeId from, const gtsam::Rot3& turn, const std::vector<Up>& ups);
  /// Planar mode: the keyframe's base stays on the floor's plane (height 0 in the floor frame) with
  /// `up_body` up.
  Result<void> add_plane(KeyframeId id, const Eigen::Vector3d& up_body);
  /// A GNSS fix (ADR-0230): the antenna, at `antenna` in the keyframe's frame, was at `enu` (m,
  /// east, north and up of a point the whole run shares), give or take `sigma_h` and `sigma_v`. The
  /// fixes wait until they cover enough ground to say where the floor is on the Earth and which way
  /// it looks; then they, and every one after them, hold the keyframes to it.
  Result<void> add_gnss(KeyframeId id, const Eigen::Vector3d& antenna, const Eigen::Vector3d& enu,
                        double sigma_h, double sigma_v);
  /// The floor's frame in east, north and up, once its fixes have told it.
  std::optional<gtsam::Pose3> T_enu_floor() const;
  /// Loop closure measurement T_from_to between two keyframes of this floor.
  Result<void> add_loop(KeyframeId from, KeyframeId to, const gtsam::Pose3& T_from_to,
                        bool check_consistency);
  /// Squared Mahalanobis distance of a loop measurement against the current estimate. `exact`:
  /// with the whole graph's marginals instead of iSAM2's Bayes tree (a measurement, re-audit
  /// CIERRE-04: the debug channel GATE logs both).
  double loop_mahalanobis2(KeyframeId from, KeyframeId to, const gtsam::Pose3& T_from_to,
                           bool exact = false) const;
  /// The joint covariance of two keyframes' poses (12 x 12, `a` first, each [rot, trans]); `exact`
  /// as above.
  gtsam::Matrix joint_covariance(KeyframeId a, KeyframeId b, bool exact = false) const;

  bool has(KeyframeId id) const { return nodes_.count(id) > 0; }
  size_t size() const { return nodes_.size(); }
  gtsam::Pose3 pose(KeyframeId id) const;
  /// deg, how far a loop closure `from` -> `to` measured as `T_from_to` turns the graph's estimate
  /// of the second keyframe from the first.
  double loop_turn_deg(KeyframeId from, KeyframeId to, const gtsam::Pose3& T_from_to) const;
  std::vector<KeyframeId> keyframe_ids() const;  ///< chronological order
  void sort_by_stamp();                          ///< after keyframes were inserted out of order
  const Node& node(KeyframeId id) const { return nodes_.at(id); }

  /// Full Levenberg-Marquardt optimization of the stored graph; refreshes the estimates. On a
  /// failure (the solver throws or returns a non-finite pose) the estimates stay as they were.
  Result<void> optimize_batch();
  /// The poses optimize_batch would leave, the graph left as it is: for a map saved during the run
  /// (ADR-0101). Where the solver fails, the incremental estimate (as optimize_batch keeps it).
  std::map<KeyframeId, gtsam::Pose3> batch_poses() const;
  /// This floor as it is, without its solver: to read (`batch_poses` included) in another thread
  /// while this one goes on (ADR-0202). Not to be added to.
  std::shared_ptr<const FloorGraph> frozen() const;
  /// ISAM2's whole estimate, computed again: what `pose` gives, kept by what each update changed
  /// (ADR-0200). A measurement, for the tests.
  std::map<KeyframeId, gtsam::Pose3> solver_poses() const;

  std::vector<EdgeRecord> edge_records() const { return edges_; }

 private:
  /// A new ISAM2 over the whole graph, linearized at the current estimate; `refresh_estimate`
  /// takes its solution as the estimate.
  void rebuild_isam(bool refresh_estimate = true);
  /// Adds `factors` (and the new `values`) to the graph and to ISAM2 as one step: if ISAM2 throws,
  /// or the estimate it returns is not finite, the graph and the estimate are put back and ISAM2
  /// is rebuilt from them. `relinearize` extra ISAM2 iterations after the update.
  static gtsam::ISAM2Params isam_params();
  /// Levenberg-Marquardt on the stored graph from the current estimate; nothing changes.
  Result<gtsam::Values> solve_batch() const;
  Result<void> commit(const gtsam::NonlinearFactorGraph& factors, const gtsam::Values& values,
                      int relinearize = 0);
  /// Rotation and translation sigmas of a bridge from `from` to a keyframe at `stamp` of `session`,
  /// the odometry blind for `blind_s` between them (unknown: the whole time between them).
  std::pair<double, double> bridge_sigmas(KeyframeId from, Timestamp stamp, SessionId session,
                                          std::optional<double> blind_s) const;

  FloorId id_;
  gtsam::Pose3 T_odom_floor_;
  BackendConfig cfg_;
  std::unique_ptr<gtsam::ISAM2> isam_;
  gtsam::NonlinearFactorGraph graph_;  // all factors (for batch optimization / marginals)
  gtsam::Values estimate_;
  /// ISAM2's correction of each pose when `estimate_` took it: a pose whose correction and
  /// linearization point are the same is the same. Empty: `estimate_` is not ISAM2's.
  std::unordered_map<gtsam::Key, gtsam::Vector6> delta_;
  std::map<KeyframeId, Node> nodes_;
  std::vector<KeyframeId> order_;
  std::vector<EdgeRecord> edges_;
  struct Fix {
    KeyframeId keyframe = 0;
    Eigen::Vector3d antenna, enu;
    double sigma_h = 0.0, sigma_v = 0.0;
  };
  std::vector<Fix> waiting_fixes_;  ///< until they place the floor
};

}  // namespace strataslam
