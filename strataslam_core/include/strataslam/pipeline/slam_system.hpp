#pragma once

#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <vector>

#include "strataslam/backend/backend.hpp"
#include "strataslam/common/logging.hpp"
#include "strataslam/common/result.hpp"
#include "strataslam/config/config.hpp"
#include "strataslam/floors/floor_manager.hpp"
#include "strataslam/frontend/lidar_frontend.hpp"
#include "strataslam/frontend/visual_frontend.hpp"
#include "strataslam/io/map_io.hpp"
#include "strataslam/place_recognition/bow.hpp"
#include "strataslam/place_recognition/scan_context.hpp"
#include "strataslam/place_recognition/wall_match.hpp"
#include "strataslam/sensors/camera_rig.hpp"
#include "strataslam/sensors/measurements.hpp"

namespace strataslam {

/// Tunables that are not part of the user profile.
struct SystemTuning {
  BackendConfig backend;
  LidarFrontendConfig lidar;
  VisualFrontendConfig visual;
  /// Visual vocabulary (trained with `strataslam vocab train`). Without it visual loop closure is
  /// off.
  std::shared_ptr<const BowVocabulary> vocabulary;
  double bow_min_score = 0.04;  ///< candidate generation threshold
  int bow_max_candidates = 4;
  double bow_exclude_recent_s = 10.0;  ///< same-session keyframes this recent are not candidates
  /// Nor those this little path back, m: at 0.25 m/s, 10 s are 2.5 m, and a keyframe on a ramp's
  /// foot closed a "loop" with the corridor just walked (re-audit C7, ADR-0162).
  double bow_exclude_recent_m = 5.0;
  int visual_loop_min_inliers = 30;  ///< PnP inliers required to accept a visual loop
  double max_relevel_deg =
      3.0;  ///< largest attitude correction from a ground plane at a frontend restart
  double max_relevel_imu_deg = 10.0;  ///< largest one from the IMU at rest
  /// rad, the attitude prior of a keyframe taken in motion, from the accelerometer's mean over the
  /// last 2 s (ADR-0073): a walk's own accelerations, which average out over many keyframes.
  double moving_gravity_sigma = 0.05;
  FloorManagerConfig
      floors;  ///< thresholds not exposed in the profile (floor_height_prior etc. come from it)
  int pending_keyframes_for_new_floor =
      8;  ///< unlocalized keyframes after a loss before a new floor is opened
  /// s, the shortest floor change: an elevator's doors close, it rides a floor and they open (8-10
  /// s); a flight of stairs takes longer. A session lost with less than this between the last
  /// keyframe before the loss and the first after it is on the floor it left (ADR-0105).
  double min_floor_change_s = 6.0;
  /// A session kept on its floor after a loss is relocalized no farther from where it was lost
  /// than this many times the body's speed (the faster of before the loss and since), over the
  /// time it was blind, plus `blind_reach_margin` (ADR-0105).
  double blind_speed_factor = 2.0;
  double blind_reach_margin = 2.0;  ///< m
  ScanContextConfig scan_context;
  /// GICP inlier fraction required to accept a LiDAR loop.
  double loop_min_fitness = 0.55;
  /// GICP mean residual per inlier always accepted for a LiDAR loop.
  double loop_max_mean_error = 0.12;
  /// Above it, accepted up to this many times the residual of the scan against its own
  /// predecessors (ADR-0057).
  double loop_max_error_ratio = 4.0;
  /// Minimum keyframes between accepted loops.
  int loop_cooldown_keyframes = 8;
  /// Overloaded (`set_load_shedding`), the loops and the revisits are searched only while a search
  /// is foreseen to hold the poses for less than this (s; 0: none is searched), and for this share
  /// of the time at most (ADR-0199).
  double overload_search_s = 0.25;
  double overload_search_share = 0.25;
  /// Neighbours merged on each side of the candidate.
  int loop_submap_radius = 2;
  /// A LiDAR loop or relocalization whose registration has a rival, another pose where the scan
  /// fits the candidate's submap as well, is refused: the place repeats (ADR-0104).
  LidarFrontend::RivalSearch loop_rival;
  /// A LiDAR keyframe where a keyframe of the same session and floor, at least
  /// `revisit_min_age_s` older, already stands (within `revisit_distance` and
  /// `revisit_angle_deg` in the graph) is not added when the scan registers on the map there within
  /// `revisit_max_correction` of the graph: the next keyframe is linked from that one by the
  /// registration (ADR-0135). A route driven again adds no keyframes. 0 m: every keyframe added.
  double revisit_distance = 0.5;  ///< m
  double revisit_angle_deg = 20.0;
  double revisit_min_age_s = 10.0;
  double revisit_max_correction = 0.2;  ///< m
  double revisit_max_correction_deg = 3.0;
  /// On a frozen map (ADR-0192) a keyframe of the map this near is tried as above: a robot does
  /// not drive the map's route to the decimetre, and off it each keyframe added is one more to
  /// carry.
  double frozen_anchor_distance = 2.0;  ///< m
  double frozen_anchor_angle_deg = 45.0;
  /// On a frozen map, keyframes whose places verify at one placement of the robot, twice as many
  /// as at any other, that place it there: a single one could be an elevator hall's twin spot, and
  /// nothing on a frozen map moves a wrong placement back. Once the place verified on several
  /// floors together (floors built alike) and no floor is given, `frozen_alike_confirmations`.
  int frozen_confirmations = 3;
  int frozen_alike_confirmations = 5;
  /// A run that goes on with a map is placed as on a frozen one (ADR-0283), by keyframes that far
  /// apart: those of one spot agree on a place built alike as well as on the right one.
  double continued_vote_spread = 3.0;  ///< m, by the camera
  /// By the LiDAR, where the map has the walls its scans see and they fit it as well as they fit
  /// each other: of its latest keyframes beside the map's, `looks` or more over `metres` or more,
  /// half lack at most `missing` of their walls in it, and their residual is at most `times` their
  /// own (the geometric mean). Any of these is enough: fewer that fit to the last wall, or a longer
  /// way where the building has changed since. A corridor the map does not have is like one that it
  /// has to the last wall, and only the residual tells: from 1.13 times, where the right place has
  /// 0.6 to 1.1.
  struct Recognised {
    int looks;
    double metres, missing, times;
  };
  std::vector<Recognised> continued_recognised = {
      {8, 2.0, 0.01, 1.1}, {12, 2.0, 0.04, 1.1}, {12, 10.0, 0.1, 1.1}};
  /// One recognised so stays it while its latest keyframes fit this well: it may have waited only
  /// for another floor to be ruled out, and the building has changed farther on.
  Recognised continued_still = {8, 0.0, 0.1, 2.0};
  int continued_latest = 16;  ///< keyframes judged, more if they take in fewer metres
  /// Another placement is possible while it lacks at most this. On another floor, also until the
  /// tries whose walls the map saw through (more than `continued_max_denied` of them) are
  /// `continued_denied_times` those that find them.
  double continued_max_missing = 0.04;
  double continued_max_denied = 0.005;
  double continued_denied_times = 1.5;
  double continued_says_nothing = 5.0;  ///< times its own residual: no try against
  WallMatchConfig wall_match;
};

/// The geometric test a LiDAR loop's registration must pass to be accepted (ADR-0057): enough of
/// the scan fits the candidate's submap, the geometry is not degenerate, and the residual is within
/// the fixed bound or, above it, within `loop_max_error_ratio` times the residual of this scan
/// against its own predecessors. `reference_error` gives that residual (none: not known); it is
/// asked only when the fixed bound is exceeded, since it costs a registration.
bool lidar_loop_accepted(const TrackingQuality& quality, double mean_error,
                         const SystemTuning& tuning,
                         const std::function<std::optional<double>()>& reference_error);

/// A gravity prior of `sigma_rad` may be taken now: the base's own acceleration by the odometry
/// (`base_accel`, m/s^2; none: not known) leans the IMU's specific force by less than the prior
/// allows (a / g). Not a hand-held rig's: its odometry carries its gait (ADR-0166, ADR-0183).
bool gravity_prior_allowed(Platform platform, const std::optional<Eigen::Vector3d>& base_accel,
                           double sigma_rad);

struct KeyframeInfo {
  KeyframeId id = 0;
  Timestamp stamp = 0;
  SessionId session = 0;
  FloorId floor = kUnassignedFloor;
  gtsam::Pose3 T_odom_base;  ///< pose from the frontend when the keyframe was created
};

/// What the pipeline refused at its input or lost on the way, by cause (ADR-0100). A refused sample
/// or frame costs only itself: before, one NaN IMU sample left the pose NaN for good and one
/// barometer reading of 0 Pa left the session without a map.
struct InputRejections {
  size_t imu_invalid = 0;    ///< not finite, or beyond any IMU's range
  size_t imu_stamp = 0;      ///< stamp not after the previous sample's
  size_t imu_frozen = 0;     ///< the same sample repeated exactly: a frozen driver (ADR-0186)
  size_t imu_saturated = 0;  ///< force at the accelerometer's full scale, not read (ADR-0187)
  size_t baro_invalid = 0;   ///< pressure not finite or outside 30-120 kPa (rover and base)
  size_t baro_stamp = 0;     ///< stamp not after the previous sample's
  size_t baro_jump = 0;      ///< held: a height jump faster than any vertical motion (ADR-0155)
  size_t odom_invalid = 0;   ///< pose not finite
  size_t odom_stamp = 0;     ///< stamp not after the last one kept
  size_t odom_jump = 0;      ///< held: a pose further than any motion from the track (ADR-0185)
  size_t gnss_invalid = 0;   ///< a GNSS fix, covariance or antenna place not finite
  size_t rgbd_invalid = 0;   ///< image sizes that do not match, intrinsics or keypoints not finite
  size_t rgbd_stamp = 0;     ///< stamp not after the previous frame's
  size_t lidar_stamp = 0;    ///< stamp not after the previous scan's
  size_t lidar_points = 0;   ///< points that were not finite, taken out of their scans
  size_t frontend_pose = 0;  ///< a frontend pose that was not finite, taken as a tracking loss
  size_t keyframes = 0;      ///< keyframes the graph refused (its update undone)
  size_t total() const {
    return imu_invalid + imu_stamp + imu_frozen + imu_saturated + baro_invalid + baro_stamp +
           baro_jump + odom_invalid + odom_stamp + odom_jump + gnss_invalid + rgbd_invalid +
           rgbd_stamp + lidar_stamp + lidar_points + frontend_pose + keyframes;
  }
};

/// The online SLAM pipeline: sensor callbacks in, floors/keyframes/loops out. ROS-free.
/// The wall time one stage of the processing took, over several frames (ADR-0199).
struct StageTime {
  uint64_t count = 0;
  double total_s = 0.0, max_s = 0.0, last_s = 0.0;
  double mean_s() const { return count > 0 ? total_s / static_cast<double>(count) : 0.0; }
};
struct StageTimes {
  StageTime frame;         ///< a scan or image, whole (the two below included)
  StageTime tracking;      ///< its registration: the odometry
  StageTime verification;  ///< a loop's, a revisit's or a relocalization's candidate by the LiDAR
};

class SlamSystem {
 public:
  SlamSystem(const Config& config, const Extrinsics& extrinsics, const SystemTuning& tuning = {},
             std::shared_ptr<Logger> logger = std::make_shared<NullLogger>());
  ~SlamSystem();

  void add_imu(const ImuSample& s);
  /// An IMU sample ahead of the data before it: only its gyroscope's rate is kept, to deskew the
  /// LiDAR sweep it was taken in (ADR-0188). A scan recorded at its sweep's start comes before the
  /// IMU samples of its sweep; the node holds it until they have been previewed, and gives them
  /// with `add_imu` after it, in the order they came. `add_imu` previews its sample too.
  void preview_imu(const ImuSample& s);
  void add_baro(const BaroSample& s);
  /// A sample of the fixed base station (`barometer.reference_topic`): the rover's height becomes
  /// differential.
  void add_baro_reference(const BaroSample& s);
  void add_odom(const OdomMeasurement& s);
  /// A GNSS fix (`sensors.gnss`): kept, and at each save placed on the trajectory to place the map
  /// on the Earth (`georef.yaml`, `gps.csv`, ADR-0191). It moves no pose. A map loaded keeps its
  /// fixes.
  void add_gnss(const GnssFix& f);
  void add_rgbd(const RgbdFrame& f);
  /// What several cameras saw at one time (`sensors.camera.extra_cameras`, ADR-0242; CameraRig puts
  /// it together). With one camera, the same as `add_rgbd`.
  void add_rig(const RigFrame& f);
  /// Where the `i`-th extra camera is, for one not known when the system was made: before its first
  /// view.
  void place_extra_camera(size_t i, const gtsam::Pose3& T_base_camera);
  void add_lidar(const LidarScan& s);

  const std::vector<KeyframeInfo>& keyframes() const;
  const std::vector<AcceptedLoop>& loops() const;
  const std::vector<TransitionRecord>& transitions() const;
  FloorId current_floor() const;
  SessionId current_session() const;
  TrackingQuality tracking_quality() const;
  std::optional<gtsam::Pose3> current_pose_odom() const;  ///< latest frontend pose
  /// Covariance of `current_pose_odom()` in the odometry's frame, [x y z, rotation about x y z]:
  /// what the odometry has drifted since it started, more where the scans do not observe the motion
  /// and with the time it is lost or rides a cabin (ADR-0197). Positive definite.
  Eigen::Matrix<double, 6, 6> odometry_covariance() const;
  /// The base's velocity in its own frame by the odometry (m/s, rad/s): the mean of its last three
  /// frames. None while it is lost or just restarted.
  struct Velocity {
    Eigen::Vector3d linear = Eigen::Vector3d::Zero(), angular = Eigen::Vector3d::Zero();
  };
  std::optional<Velocity> velocity() const;
  /// What the camera tracking did with each keypoint of the last RGB-D frame (empty before its map
  /// starts); nullopt when the camera is not the odometry source (its keypoints then only serve
  /// loop closures). With several cameras, of the one that leads the frame.
  std::optional<std::vector<KeypointUse>> keypoint_use() const;
  /// Altitude of a floor's level above floor 0 (m) as the floor manager measured it (barometer, IMU
  /// or odometry): the height between floors also when the odometry did not see the change
  /// (elevator, a tracking loss), unlike the odometry frame. nullopt for an unknown floor.
  std::optional<double> floor_altitude(FloorId floor) const;
  /// Filtered barometric height since start-up (m), once a barometer has reported.
  std::optional<double> baro_height() const;
  /// Samples, frames and keyframes refused so far (see InputRejections).
  const InputRejections& input_rejections() const;
  const Backend& backend() const;

  /// Candidates that place recognition returned from a floor other than the current one. The
  /// per-floor databases make this impossible by construction; the counter exists so a test can
  /// check that the first gating layer never has to be rescued by the later ones.
  size_t cross_floor_candidates_seen() const;

  /// The caller cannot keep up with the frames: until told otherwise, the loops and the revisits,
  /// most of a keyframe's time, are searched only as `SystemTuning::overload_search_s` and
  /// `overload_search_share` allow (a keyframe is added instead of a revisit). The tracking, the
  /// floors, a relocalization and a frozen map's anchors go on (ADR-0199).
  void set_load_shedding(bool on);
  /// Keyframes added without a loop search because of it.
  size_t loop_searches_shed() const;
  /// What each stage took since the last call.
  StageTimes take_stage_times();

  /// LiDAR loops and relocalizations refused because another pose fitted as well (ADR-0104).
  size_t ambiguous_loops_refused() const;
  /// LiDAR keyframes not added because a keyframe of the map already stood there (ADR-0135).
  size_t revisit_keyframes_skipped() const;
  /// Lost sessions whose place verified on two floors or more (each left unplaced, a floor of its
  /// own; ADR-0105, ADR-0106) or at two places of one floor (left unplaced, ADR-0177).
  size_t ambiguous_relocalizations() const;
  /// Lost sessions whose floor change could go unseen (no height sensor sending all along, blind
  /// for as long as one takes) and whose place verified only on the floor they left: each left
  /// unplaced, a floor of its own (re-audit C4).
  size_t unknown_floor_relocalizations() const;
  /// Floor changes whose height the odometry lost, back at the height they left: the session after
  /// each was placed by its place, or opened a floor of its own (audit PIPE-04).
  size_t height_lost_transitions() const;
  /// Times the LiDAR's motion over each second left the wheels' (the LiDAR's prior) by more than
  /// their veto allows for 5 s on end, its registration not vetoed: people walking with the robot
  /// it took for still, the wheels slipping or their scale wrong (ADR-0190). Each is said.
  size_t odometry_disagreements() const;
  struct FloorStatus {
    FloorState state = FloorState::OnFloor;
    FloorId floor = 0;     ///< -1 while a transition is in progress or the floor is pending
    bool pending = false;  ///< a session whose floor is not known yet
    size_t num_floors = 1;
    double altitude = 0;  ///< m above floor 0
    SessionId session = 0;
    std::optional<TransitionType> last_transition;
    /// False on a floor whose height above floor 0 nothing measured: opened by a change nothing
    /// measured, a storey up by a guess, or reached from such a floor (ADR-0174).
    bool height_known = true;
    /// False on a floor nothing places against the others: reached across a turn nothing
    /// measured (ADR-0168), opened by a run on a loaded map that was not relocalized (ADR-0178),
    /// or reached from such a floor. `floor_anchor_from_odom()` gives none for it.
    bool placed = true;
    /// The robot's place on the map is known: false while a session waits for its relocalization
    /// (the run's first on a loaded map, after a loss, on a frozen map after a floor change).
    bool localized = true;
  };
  FloorStatus floor_status() const;
  /// T_floor_odom of the active floor (the TF `floor_<k> -> odom`), if a floor graph exists: the
  /// graph's correction of the odometry at the floor's latest keyframe, so that the robot drawn
  /// from its odometry stands where the optimized map puts it (REP-105, as `map -> odom` in other
  /// SLAM stacks). It changes with every loop closure.
  std::optional<gtsam::Pose3> floor_from_odom() const;
  /// How many times the odometry was restarted (a tracking loss, a ride the odometry did not see):
  /// each restart puts it at the pose the graph corrected, `odom` jumps by the correction and
  /// floor_from_odom() with it (ADR-0180).
  size_t odometry_restarts() const;
  /// The floor's fixed anchor: where the odometry was when the floor was opened. It places the
  /// floors against each other (`map -> floor_<k>`) and does not move with the corrections. None
  /// on a floor reached across a turn nothing measured (ADR-0168): the odometry does not place it.
  std::optional<gtsam::Pose3> floor_anchor_from_odom() const;
  /// Where every floor stands in `map` (T_map_floor, floor 0 being `map`) as the map's fusion
  /// places them, from the transitions between floors, their measured heights and the floor height
  /// prior, with each floor's keyframes where its graph has them now (audit C-13). The placement
  /// fixed when a floor appeared (floor_anchor_from_odom) keeps the drift of the route to it; this
  /// one follows every transition and loop. Computed again when a transition is recorded, a loop
  /// closes or a floor appears; empty with one floor or when the fusion fails. A floor whose
  /// transitions the fusion rejected and placed by the height prior alone is left out: it keeps its
  /// fixed placement. `version` changes with each computation.
  struct OnlinePlacement {
    std::map<FloorId, gtsam::Pose3> map_from_floor;
    size_t version = 0;
  };
  OnlinePlacement online_placement() const;
  /// Optimized keyframe poses (stamp, T_floor_base) of a floor, in insertion order.
  std::vector<std::pair<Timestamp, gtsam::Pose3>> floor_path(FloorId floor) const;
  /// Voxelized cloud of a floor in its own frame, rebuilt from the optimized keyframe poses.
  /// `max_points` (0: all): when the floor's keyframes hold more points, each keyframe's cloud is
  /// thinned evenly (every k-th point) before merging. A live view's cloud: building a 1 km drive's
  /// floor from every point took 2 s, which the node's budget turned into a refresh every 25 s.
  std::vector<Eigen::Vector3f> floor_cloud(FloorId floor, double voxel,
                                           size_t max_points = 0) const;
  /// The same with the colours each keyframe's own image gave it (no colours without any), for the
  /// live view; the saved map also colours points from the images around (ADR-0069).
  PointCloud floor_cloud_colored(FloorId floor, double voxel, size_t max_points = 0) const;
  /// Operator request: close the current session and start a new one on the same floor.
  void new_session();
  /// Operator request (`~/mark_floor_change`): the robot is now on floor `target`, one already
  /// mapped, whose graph and places it joins; or on a new floor a storey above the current one
  /// (`target` -1), below with `below`. An error for a target that is no floor or the current one.
  Result<void> mark_floor_change(TransitionType type = TransitionType::Unknown, FloorId target = -1,
                                 bool below = false);

  /// End of the run: decides what is still open (a transition, a session not relocalized),
  /// optimizes every floor in batch and returns the map in the on-disk model. The live state is
  /// closed: call it once, when the run is over.
  MapData finalize(const std::string& profile_yaml = "");
  /// The map as it stands, for a save during the run (ADR-0101): every floor optimized in batch on
  /// a copy, nothing of the live state changed. What is still undecided stays out of it, as it
  /// stays open in the run: the keyframes of a transition not finished and of a session not
  /// relocalized yet (their number is `undecided_keyframes()`).
  MapData snapshot(const std::string& profile_yaml = "") const;
  /// The same map in two steps (ADR-0202): this call takes what it is made of, in milliseconds, and
  /// the task returned makes it, in another thread if wished while the system goes on. The system
  /// must outlive the task.
  std::function<MapData()> snapshot_task(const std::string& profile_yaml = "") const;
  /// Before the first sample: the run continues the saved map `map` (ADR-0146). Its floors, their
  /// keyframes and clouds, its transitions and its levels are the run's from the start, the
  /// keyframes held at their saved poses: the map loaded is the reference. The run's first session
  /// is placed on it by relocalization, on any floor; until then its keyframes wait, as after a
  /// tracking loss, and a session that does not relocalize gets a floor of its own. With
  /// `start_floor` the run starts on that floor: placed by relocalization on it, or kept on it,
  /// unlinked, until a loop links it. The map saved at the end has both. Supported for a map of
  /// the LiDAR's odometry, run with the LiDAR's odometry; the camera's places are not loaded. After
  /// an error the system may hold part of the map: it is not to be run (the node stops).
  ///
  /// `frozen` (ADR-0192): the run only localizes on the map. No floor is opened: a session that
  /// does not relocalize keeps trying (its keyframes but the first and the latest dropped), a
  /// floor change ends in a session relocalized on the floor reached, and a change to a level the
  /// map does not have is not localized until it comes back. A keyframe where one of the map
  /// stands is not added, the chain re-anchored on it (ADR-0135 over the map's keyframes). The
  /// floors stay where the map placed them. The node saves nothing of such a run.
  Result<void> load_map(const MapData& map, std::optional<FloorId> start_floor = std::nullopt,
                        bool frozen = false);
  /// Since `load_map` with `frozen`: the run localizes on a map it does not change.
  bool frozen() const;
  /// Where a loaded map placed its floors (T_map_floor; those it did not place left out): the
  /// published `map` is its floor 0's frame, whichever floor the run starts on.
  std::map<FloorId, gtsam::Pose3> loaded_placement() const;
  /// The stamp at which the robot was first placed on the map, if it was.
  std::optional<Timestamp> first_localized() const;
  /// Keyframes still waiting for a floor: those of an open transition or of a session not
  /// relocalized yet. The cabin's keyframes of a ride that ended are on no floor and not counted:
  /// they stay out of the map for good.
  size_t undecided_keyframes() const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace strataslam
