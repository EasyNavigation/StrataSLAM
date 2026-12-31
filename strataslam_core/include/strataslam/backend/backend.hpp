#pragma once

#include <map>
#include <memory>
#include <optional>
#include <utility>
#include <vector>

#include "strataslam/backend/floor_graph.hpp"
#include "strataslam/common/logging.hpp"
#include "strataslam/frontend/frontend.hpp"

namespace strataslam {

struct KeyframeInput {
  KeyframeId id = 0;
  Timestamp stamp = 0;
  SessionId session = 0;
  FloorId floor = kUnassignedFloor;  ///< -1 while a floor change is in progress
  gtsam::Pose3 T_odom_base;          ///< pose in the odometry frame
  TrackingState tracking = TrackingState::Good;
  /// LiDAR: what the scans since the previous keyframe did not observe, or observed weakly (base
  /// frame, [rot, trans]): the mean over those scans of their unit projectors (ADR-0103). The
  /// step's variance along a direction all of them missed is `degraded_scale`^2 times the nominal,
  /// a part of them that part of it; nominal along the rest. Without it, a Degraded keyframe's
  /// step is `degraded_scale` times the nominal in every direction.
  std::optional<Eigen::Matrix<double, 6, 6>> unobserved;
  std::vector<Eigen::Vector3f> cloud;  ///< downsampled scan in the sensor frame (may be empty)
  gtsam::Pose3 T_base_sensor;          ///< sensor extrinsic used for `cloud`
  std::optional<double> baro_height;   ///< filtered barometric height at the keyframe (m)
  std::optional<Eigen::Vector3d>
      up_body;  ///< measured up direction (base frame): the IMU at rest, or in motion (up_sigma)
  /// rad, the uncertainty of `up_body` when it is not the quasi-static one (BackendConfig's
  /// gravity_sigma otherwise).
  std::optional<double> up_sigma;
  std::optional<Eigen::Vector3d>
      plane_up;  ///< planar mode: the base stays on the floor's plane, with this up
};

struct AcceptedLoop {
  KeyframeId from, to;
  FloorId from_floor, to_floor;  ///< floors the backend assigned (equal unless gating is off)
  gtsam::Pose3 T_from_to;        ///< the relative pose the loop measured (base frames)
};

/// Owns one FloorGraph per floor. There is no code path that adds a loop between different floors
/// (three independent layers, each covered by a test):
///   1. candidate search only indexes keyframes of the current floor (see `floor_of`/pipeline),
///   2. `verify_loop_allowed` rejects pairs with different or unassigned floors,
///   3. `FloorGraph::add_loop` refuses a factor whose endpoints are not both nodes of that graph
///      (graph membership, independent of the floor labels layer 2 compares).
class Backend {
 public:
  Backend(const BackendConfig& config,
          std::shared_ptr<Logger> logger = std::make_shared<NullLogger>());

  /// Inserts a keyframe. Keyframes with floor -1 are registered (they belong to transitions) but
  /// join no graph. Creates the floor graph on first use, with its origin at this keyframe. On an
  /// error (a pose that is not finite, a graph update refused) nothing of it is kept (ADR-0100).
  Result<void> add_keyframe(const KeyframeInput& kf, std::optional<KeyframeId> odom_from,
                            const gtsam::Pose3& odom_rel, std::optional<KeyframeId> bridge_from);
  /// A saved floor (ADR-0146): its graph, new, placed at `T_odom_floor` in the run's odometry
  /// frame, its keyframes at their saved poses (`kfs[i].T_odom_base` is `T_odom_floor` times the
  /// keyframe's pose in the floor), and its saved edges. An error, and nothing kept, for a floor
  /// already in the backend or a keyframe id already used.
  Result<void> load_floor(FloorId floor, const gtsam::Pose3& T_odom_floor,
                          const std::vector<KeyframeInput>& kfs,
                          const std::vector<EdgeRecord>& edges);
  void add_gravity(KeyframeId id, const Eigen::Vector3d& up_body, double sigma_rad);
  /// FloorGraph::relevel on every floor, for its keyframes from `from` on (ADR-0274).
  void relevel(KeyframeId from, const gtsam::Rot3& turn, const std::vector<FloorGraph::Up>& ups);
  /// FloorGraph::add_gnss on the floor of `id`; true when its fixes hold that floor.
  bool add_gnss(KeyframeId id, const Eigen::Vector3d& antenna, const Eigen::Vector3d& enu,
                double sigma_h, double sigma_v);

  /// Assigns keyframes that were registered without a floor (a session whose floor was pending) to
  /// `floor`, in order, using the recorded odometry between them. `bridge_from` links the first
  /// one to an earlier keyframe of that floor with a weak factor, or, if `bridge_is_odometry` and
  /// both are in the same session, with the odometry between them (motion that was tracked
  /// continuously).
  Result<void> promote_to_floor(const std::vector<KeyframeId>& ids, FloorId floor,
                                std::optional<KeyframeId> bridge_from,
                                bool bridge_is_odometry = false);

  /// Keyframes tracked through a ramp or stairs (chronological `ids`, no floor yet) are placed on
  /// the floor they arrived at, chained backwards from `next`, the first keyframe of that floor
  /// (already in its graph), so that the floor frame keeps its origin on the floor and the climb is
  /// in the map.
  Result<void> promote_transit_before(const std::vector<KeyframeId>& ids, FloorId floor,
                                      KeyframeId next);

  /// A session relocalized onto a floor: `T_odom_session` takes the poses of its odometry to the
  /// odometry frame of the map. Its frontend restarted after a tracking loss at the pose before
  /// it, which is not where the body was if it moved blind (a turn with no gyroscope): its
  /// keyframes, those already recorded and those to come, enter their graph from where the
  /// relocalization puts them. The odometry between them is unchanged.
  void correct_session(SessionId session, const gtsam::Pose3& T_odom_session);

  /// A floor reached again, with the odometry's height drifted since it was last on it: the
  /// keyframes of `session` that join `floor` from now on are raised by `dz` in its frame (lowered
  /// when negative), the odometry between them unchanged. Replaces an earlier shift of the pair.
  void level_floor_session(FloorId floor, SessionId session, double dz);
  /// The pose in `floor`'s frame at which a keyframe of `session` at `T_odom_base` would join it,
  /// before any level_floor_session shift; none while the floor has no graph.
  std::optional<gtsam::Pose3> floor_pose(FloorId floor, SessionId session,
                                         const gtsam::Pose3& T_odom_base) const;

  /// A new session's odometry starts after `blind_s` seconds in which it saw nothing (a tracking
  /// loss), or 0 when it was restarted at a pose it followed (a ride the odometry did not see the
  /// height of). A bridge into a session links across the blind time of the sessions in between:
  /// sessions not declared count the whole time between the bridged keyframes (ADR-0085, 0086).
  void start_session(SessionId session, double blind_s);
  /// The odometry's frame moved: a pose `T` it gave in `session` is `M * T` in it now. The graphs
  /// stay as they are.
  void odometry_moved(SessionId session, const gtsam::Pose3& M);

  /// Layer 2: floors must be equal and assigned.
  Result<void> verify_loop_allowed(KeyframeId a, KeyframeId b) const;
  /// Layers 2 and 3 and the consistency check of `add_loop`, without adding the loop: a loop
  /// verified further only if it would be added (ADR-0104).
  Result<void> loop_consistent(KeyframeId from, KeyframeId to, const gtsam::Pose3& T_from_to) const;
  /// Layer 3 + insertion. `T_from_to` is the measured relative pose between the base frames.
  /// `consistency_checked`: `loop_consistent` passed it against the graph as it stands.
  Result<void> add_loop(KeyframeId from, KeyframeId to, const gtsam::Pose3& T_from_to,
                        bool consistency_checked = false);

  bool has_keyframe(KeyframeId id) const { return registry_.count(id) > 0; }
  /// Forgets a keyframe registered without a floor (in no graph): a run on a frozen map drops the
  /// keyframes of a session that is not placed yet but the latest (ADR-0192). False, and nothing
  /// changed, for one that is in a graph or not registered.
  bool forget_unassigned(KeyframeId id);
  FloorId floor_of(KeyframeId id) const;
  std::vector<FloorId> floors() const;
  /// Read-only: every insertion goes through the backend, which applies the floor gate (audit
  /// A4A5-05: a mutable FloorGraph& let a caller insert a keyframe of another floor and then close
  /// a loop to it).
  const FloorGraph& floor(FloorId id) const { return *graphs_.at(id); }
  /// Pose in the odometry frame of the (optimized) keyframe, or the recorded odometry for -1.
  gtsam::Pose3 pose_odom(KeyframeId id) const;
  const std::vector<AcceptedLoop>& loops() const { return loops_; }
  const std::vector<Eigen::Vector3f>* cloud(KeyframeId id) const;
  const KeyframeInput& keyframe(KeyframeId id) const { return registry_.at(id); }
  std::vector<KeyframeId> keyframe_ids() const { return order_; }

  /// Batch optimization of every floor; a floor whose optimization fails keeps its incremental
  /// estimate (logged).
  void optimize_all();

 private:
  /// Puts a registered keyframe into its floor's graph. On an error the graph is as it was (a
  /// graph this call created is removed again); a gravity or plane prior that is refused is only
  /// logged, the keyframe stays.
  Result<void> insert_into_graph(const KeyframeInput& kf, std::optional<KeyframeId> odom_from,
                                 const gtsam::Pose3& odom_rel,
                                 std::optional<KeyframeId> bridge_from);

  BackendConfig cfg_;
  std::shared_ptr<Logger> log_;
  std::map<FloorId, std::unique_ptr<FloorGraph>> graphs_;
  std::map<KeyframeId, KeyframeInput> registry_;
  std::vector<KeyframeId> order_;
  std::vector<AcceptedLoop> loops_;
  std::map<SessionId, gtsam::Pose3> session_correction_;  ///< see correct_session
  /// The odometry pose of a keyframe of `session`, with the session's correction.
  gtsam::Pose3 corrected(SessionId session, const gtsam::Pose3& T_odom_base) const;
  std::map<SessionId, double> session_blind_s_;                  ///< see start_session
  std::map<std::pair<FloorId, SessionId>, double> level_shift_;  ///< see level_floor_session
  /// How far the odometry carried the base horizontally between keyframes `a` and `b`, in the
  /// order they were added: the steps between consecutive keyframes of one session (a restart's
  /// jump is a new frame, not motion).
  double travel_between(KeyframeId a, KeyframeId b) const;
  /// The blind time between a keyframe of `from` and one of `to` (later), when every session
  /// started in between was declared.
  std::optional<double> blind_between(SessionId from, SessionId to) const;
};

}  // namespace strataslam
