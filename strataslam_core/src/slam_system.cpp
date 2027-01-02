#include "strataslam/pipeline/slam_system.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <deque>
#include <functional>
#include <limits>
#include <optional>
#include <set>
#include <string>
#include <thread>
#include <unordered_map>
#include <utility>
#include <vector>

#include "strataslam/backend/odometry_uncertainty.hpp"
#include "strataslam/common/version.hpp"
#include "strataslam/floors/floor_slope.hpp"
#include "strataslam/floors/ride_heading.hpp"
#include "strataslam/floors/transition_frame.hpp"
#include "strataslam/fusion/floor_stacking.hpp"
#include "strataslam/fusion/fusion.hpp"
#include "strataslam/geo/geodesy.hpp"
#include "strataslam/geo/georeference.hpp"
#include "strataslam/geometry/gravity.hpp"
#include "strataslam/mapping/colorize.hpp"
#include "strataslam/mapping/voxel_grid.hpp"
#include "strataslam/sensors/barometer.hpp"
#include "strataslam/sensors/gyro_scale.hpp"
#include "strataslam/sensors/height_witness.hpp"
#include "strataslam/sensors/imu_mount.hpp"
#include "strataslam/sensors/input_checks.hpp"
#include "strataslam/sensors/odom_gate.hpp"
#include "strataslam/sensors/stamp_watch.hpp"

namespace strataslam {

bool gravity_prior_allowed(Platform platform, const std::optional<Eigen::Vector3d>& base_accel,
                           double sigma_rad) {
  return platform == Platform::Handheld || !base_accel ||
         base_accel->norm() <= sigma_rad * kStandardGravity;
}

bool lidar_loop_accepted(const TrackingQuality& quality, double mean_error,
                         const SystemTuning& tuning,
                         const std::function<std::optional<double>()>& reference_error) {
  // Degraded: the geometry leaves the registration ambiguous (a corridor slides along itself).
  if (quality.fitness < tuning.loop_min_fitness || quality.state == TrackingState::Degraded)
    return false;
  if (mean_error <= tuning.loop_max_mean_error) return true;
  // The residual of a right registration depends on the sensor and the scene (an HDL-64 in a
  // street leaves more than a LiDAR indoors): above the fixed bound, the loop is compared with the
  // residual of this scan against its own predecessors, a registration known to be right.
  const auto ref = reference_error ? reference_error() : std::nullopt;
  return ref && mean_error <= tuning.loop_max_error_ratio * *ref;
}

// Its members are grouped by what they serve, not by size: there is one per run, so the padding
// that order leaves (some 70 bytes) costs nothing.
namespace {
/// Adds the time it lives to a stage's.
class StageTimer {
 public:
  explicit StageTimer(StageTime& stage) : stage_(stage) {}
  ~StageTimer() {
    const double t =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - start_).count();
    ++stage_.count;
    stage_.total_s += t;
    stage_.max_s = std::max(stage_.max_s, t);
    stage_.last_s = t;
  }
  StageTimer(const StageTimer&) = delete;
  StageTimer& operator=(const StageTimer&) = delete;

 private:
  StageTime& stage_;
  std::chrono::steady_clock::time_point start_ = std::chrono::steady_clock::now();
};
}  // namespace

namespace {
/// Every k-th element of `v` (k > 1; callers keep `v` itself for k <= 1, without a copy).
template <class T>
std::vector<T> every_kth(const std::vector<T>& v, size_t k) {
  std::vector<T> out;
  out.reserve(v.size() / k + 1);
  for (size_t i = 0; i < v.size(); i += k) out.push_back(v[i]);
  return out;
}
}  // namespace

struct SlamSystem::Impl {  // NOLINT(clang-analyzer-optin.performance.Padding)
  Config cfg;
  Extrinsics ext;
  SystemTuning tuning;
  std::shared_ptr<Logger> log;
  ResolvedModes modes;

  std::unique_ptr<LidarFrontend> lidar_fe;
  std::unique_ptr<VisualFrontend> visual_fe;
  OdometryFrontend* odom_fe = nullptr;  // the frontend that provides odometry
  Backend backend;
  OdometryUncertainty uncertainty;  ///< of last_pose, in the odometry's frame
  FloorManager mgr;
  std::unique_ptr<BaroFilter> baro_filter;
  std::deque<OdomMeasurement>
      ext_odom;  // the robot's own odometry (wheels), the last seconds of it
  StampWatch odom_stamps;
  OdomJumpGate odom_gate;              // its jumps (ADR-0185)
  std::vector<GnssFix> gnss;           // every GNSS fix of the run, placed at each save (ADR-0191)
  EarlierRuns earlier_gnss;            // and what the loaded map brings of the runs before it
  std::deque<GnssFix> fixes_to_tie;    // until the scans either side of them (ADR-0230)
  std::optional<Geodetic> enu_origin;  // the first fix tied: what the others are measured from
  std::set<FloorId> floors_on_earth;   // whose fixes hold them
  FixStep fix_step;                    // each against the one before (ADR-0234)
  Timestamp fix_tied = 0;              // of the last one tied ...
  gtsam::Point3 fix_tied_at{0, 0, 0};  // ... and where, in the odometry's frame
  std::optional<double> baro_h;
  std::deque<ImuSample> imu_buf;        // recent IMU samples (last ~3 s), corrected (sign, scale)
  std::unique_ptr<ImuMount> imu_mount;  // learns how the IMU is really mounted
  bool waited_for_turns_bias = false;   // GravityTracker::waiting_for_turns_bias, the last sample
  GravityTracker gravity;               // up in the base frame, from the IMU
  bool imu_checked = false;             // the start-up check of gravity against the TF has run
  bool imu_trusted = false;  // its samples are used: the TF agreed, or the mounting was learned
  bool imu_learned = false;  // the mounting was learned from the motion (no more checks)
  FrameLean frame_lean;      // the odometry frame's, until then (ADR-0218)
  FloorSlope floor_slope;    // a hand-held LiDAR's, against its walls (ADR-0248)
  Eigen::Vector2d slope_from = Eigen::Vector2d::Zero(), slope_way = Eigen::Vector2d::Zero();
  HeightWitness witness;        // the height gained while the odometry is lost (ADR-0281)
  Timestamp witness_shift = 0;  // what its samples' stamps are moved by, to the frames' clock
  // When the odometry last saw that the body was on a floor and in no cabin: out of a confined
  // space, for a LiDAR; walking, for a camera, to which a cabin stands still.
  Timestamp on_floor_at = 0;
  std::deque<std::pair<Timestamp, double>> odom_z;  // the odometry's height (check_witness)
  Timestamp unseen_at = 0;       // when the odometry last saw no more than a cabin, if that
  Timestamp floor_known_at = 0;  // when a floor change was last decided
  std::optional<TransitionFrame> floor_frame;  // from on_floor_at, as tr_frame
  /// The last stand long enough for a floor change, from walking to walking, not yet looked at
  /// (check_stand). 0: none.
  struct Stand {
    Timestamp from = 0, until = 0;
  } stand;
  bool provisional_up_said = false;  // rides measured on a provisional vertical (ADR-0157)
  bool gyro_bias_said = false;       // a gyroscope bias left in the integration was said (ADR-0156)
  // Height sensors still sending: a sample since the last frame, and the frame time (the frontend's
  // clock, not the sensor's) when one last came. A silent IMU or barometer sees no floor change.
  bool imu_since_frame = false, baro_since_frame = false;
  bool imu_silent = false, baro_silent = false;
  // The IMU's gaps of the last kGapWindow (stamp, seconds missing), its period followed from its
  // stamps, and whether too much of it is missing now (watch_imu_gaps).
  std::deque<std::pair<Timestamp, double>> imu_gaps;
  double imu_period_s = 0.0;
  Timestamp imu_watch_start = 0;
  bool imu_gappy = false;
  double imu_sign = 1.0, imu_scale = 1.0;
  double gyro_scale = 1.0;  // of the gyroscope's rates, by its turns (ADR-0261)
  GyroScale gyro_turns;
  Timestamp imu_frame = 0, baro_frame = 0, watch_start = 0;
  // Refused inputs (ADR-0100), and the stamp of the previous sample or frame of each stream.
  InputRejections rejected;
  std::optional<Timestamp> prev_imu, prev_baro, prev_rgbd, prev_lidar;
  // A frozen IMU driver (imu_frozen): its last raw sample, how many times in a row it repeated,
  // and whether the source showed itself noise-free in its first samples.
  std::optional<ImuSample> imu_last_raw;
  int imu_repeats = 0, imu_samples_seen = 0;
  bool imu_noise_free = false;
  // A frozen barometer (baro_frozen): the first sample of the run of equal ones, the altitude
  // then, how many followed, and whether the source repeated itself from the start.
  std::optional<BaroSample> baro_run_from;
  double baro_run_alt = 0.0;
  int baro_repeats = 0, baro_samples_seen = 0;
  bool baro_noise_free = false;
  bool baro_is_frozen = false;
  // An accelerometer at its full scale (accel_saturated): per axis, the largest value read, the
  // stamps it was read at over the last second, and the full scale once known.
  std::array<double, 3> sat_max{0.0, 0.0, 0.0};
  std::array<std::deque<Timestamp>, 3> sat_hits;
  std::array<std::optional<double>, 3> sat_clip;
  std::deque<Timestamp> saturated_stamps;   // samples whose force was not read, the last minutes
  std::deque<Timestamp> full_scale_stamps;  // those at the full scale, over the last kBlindWindow
  bool accel_blind = false;  // at it for most of that time: no force read, no ride seen (ADR-0244)
  Timestamp gravity_wait = 0;  // the first sample used since the gravity was to be found
  bool no_gravity = false;     // it was not for kNoGravity: no ride seen either (ADR-0269)
  // The frame time (the frontend's clock) at which the IMU and the barometer last sent: their
  // gravity and height are used only while fresh (ADR-0100; before, a sensor that stopped left its
  // last value in use for the rest of the session, audit FUS-07).
  bool imu_arrived = false, baro_arrived = false;
  std::optional<Timestamp> imu_fresh_at, baro_fresh_at;
  Timestamp last_fe_stamp =
      0;  // stamp of the last valid frontend pose (rotations for the IMU mounting)
  Timestamp turn_start =
      0;  // the rotations are paired with the gyroscope over windows of about 1 s
  Eigen::Vector3d turn_sum = Eigen::Vector3d::Zero();
  // The base's acceleration over the same windows, for the IMU's heading: velocity at the start,
  // sum of w x v dt, sum of up dt.
  std::optional<Eigen::Vector3d> win_v0, last_v;
  std::deque<Eigen::Vector3d> recent_v;  // the last per-frame velocities: their mean is last_v
  // The base's rate and velocity by the odometry, frame by frame over its last second, for the
  // gravity tracker and the IMU's rest (track_motion), and the stamp of the frame before (0 after a
  // loss or a restart).
  struct BaseVelocity {
    Timestamp stamp;
    Eigen::Vector3d w, v;
  };
  std::deque<BaseVelocity> vel_recent;
  Timestamp vel_stamp = 0;
  Eigen::Vector3d win_w_x_v = Eigen::Vector3d::Zero(), win_up = Eigen::Vector3d::Zero();
  // The IMU since the floor manager last took it (take_vertical_accel). Kept only where it takes
  // them, and 10 min at most: in `mode: single|planar` it never does and the samples grew by 39 MB
  // an hour (audit ROB-09).
  std::deque<ImuSample> imu_since_update;
  bool imu_on_frames_clock = false;  // its samples came with frames of their stamp (ADR-0255)
  // The floor manager's last sample: frames far apart (scans the node dropped, a slow frontend)
  // are bridged from it at the IMU's pace (bridge_to).
  std::optional<FloorSample> last_floor_sample;
  // A LiDAR with a camera: the frames of the last half second, for each keyframe's image (its
  // keypoints, the colours of its scan, a planar scanner's depth: ADR-0068), the one nearest to it
  // in time (ADR-0081). The newest frame is not it: a camera's stamps may run ahead of the
  // scanner's (100 ms on the Tiago) or behind (a ZED's frames come 130-150 ms after their stamps,
  // the newest one 100-240 ms older than the sweep), and frames come every 30-70 ms.
  // One list per camera, the primary's first (ADR-0242).
  std::vector<std::deque<std::shared_ptr<const RgbdFrame>>> recent_cams;
  // The LiDAR's poses of the last second, in one odometry frame (cleared when the frontend
  // restarts or is lost): where the base was when a keyframe's image was taken.
  std::deque<std::pair<Timestamp, gtsam::Pose3>> scan_poses;
  /// The same of a camera that follows the motion: for the fixes between them (ADR-0230).
  std::deque<std::pair<Timestamp, gtsam::Pose3>> frame_poses;
  // Only when colorizing, within `fusion.colorize_memory_mb` (ADR-0134).
  ColorImageStore keyframe_images{0};
  bool color_budget_said = false;
  // The colours of each keyframe's cloud from its own image, and which points it saw (only when
  // colorizing): a camera's from the pixels its points came from (ADR-0068), a LiDAR's from the
  // image taken with the scan. The map's colours start from these (ADR-0069).
  struct KfColors {
    std::vector<std::array<uint8_t, 3>> rgb;
    std::vector<bool> seen;
  };
  std::map<KeyframeId, KfColors> keyframe_colors;
  // The LiDAR's intensity of each point of a keyframe's cloud, when it gives one (ADR-0193).
  std::map<KeyframeId, std::vector<float>> keyframe_intensity;
  // A planar scanner with a camera: each keyframe's depth cloud in its base frame, the 3D of the
  // map that the scan cannot see (ADR-0068). The scan stays the keyframe's cloud (loops, grid).
  std::map<KeyframeId, PointCloud> depth_clouds;
  bool gravity_done = false;
  /// The start was levelled on the floor it saw, and the provisional vertical has not agreed with
  /// it yet (attitude_up).
  bool provisional_in_doubt = false;
  /// Up in the base frame as the start was levelled, carried by the gyroscope to that stamp.
  std::optional<std::pair<Timestamp, Eigen::Vector3d>> levelled_up;
  Timestamp first_frame = 0;  // of the odometry's sensor, while waiting to level the start
  // The frame being processed, so that a frontend restart can re-level on it.
  const RgbdFrame* cur_rgbd = nullptr;
  size_t cur_camera = 0;  // whose it is: the primary's, or the extra's that leads (ADR-0242)
  const LidarScan* cur_scan = nullptr;
  std::vector<KeyframeInfo> kfs;
  std::vector<TransitionRecord> transitions;
  std::map<FloorId, ScanContextDatabase> sc_db;
  std::map<KeyframeId, ScanContext> sc_of;
  std::map<FloorId, BowDatabase> bow_db;
  // The path each session had travelled at each of its keyframes, m, between keyframes' odometry
  // positions: a loop closes a way gone and come back, not the last metres (ADR-0162).
  std::unordered_map<KeyframeId, double> path_at;
  struct PathEnd {
    SessionId session = 0;
    Eigen::Vector3d position = Eigen::Vector3d::Zero();
    double path_m = 0;
    bool set = false;
  } path_end;
  struct VisualKf {
    std::vector<RgbKeypoint> keypoints;
    std::vector<std::optional<Eigen::Vector3d>> p_cam;
    CameraIntrinsics K;
    gtsam::Pose3 T_base_cam;  // the camera when the image was taken, in the keyframe's base frame
    size_t camera = 0;
    std::vector<VisualKf> others;  // of the other cameras, with several (ADR-0242)

    size_t views() const { return 1 + others.size(); }
    const VisualKf& view(size_t i) const { return i == 0 ? *this : others.at(i - 1); }
  };
  static VisualKf visual_of(const VisualKeyframeData& d) {
    VisualKf v{d.keypoints, d.p_cam, d.K, d.T_base_cam, d.camera, {}};
    for (const auto& o : d.others) v.others.push_back(visual_of(o));
    return v;
  }
  std::map<KeyframeId, VisualKf> visual_kf;
  /// What the camera saw at the keyframes of the map loaded, saved again with them (ARQ-03).
  std::map<KeyframeId, VisualPayload> loaded_visual;

  KeyframeId next_kf = 0;
  SessionId session = 0;
  int since_loop = 1000;
  bool shedding = false;      ///< the caller is behind: searches only as they fit (ADR-0199)
  size_t loops_shed = 0;      ///< keyframes whose loop search was left out for it
  mutable StageTimes stages;  ///< since the last take_stage_times

  using Clock = std::chrono::steady_clock;
  static double seconds(Clock::duration d) { return std::chrono::duration<double>(d).count(); }
  /// Overloaded, a search (of loops, of a revisit) may hold the poses `overload_search_s`, and the
  /// searches take `overload_search_share` of the time. Its length is foreseen from the tracking's,
  /// which every frame measures, and how many times longer the last ones took: on a machine at its
  /// limit, trying one to know would be the delay to avoid.
  double tracking_s = 0.0;     ///< a frame's tracking, lately
  double search_ratio = 10.0;  ///< a search's time over it, lately
  Clock::time_point search_start, next_search;
  bool search_fits() const {
    return !shedding ||
           (Clock::now() >= next_search && search_ratio * tracking_s <= tuning.overload_search_s);
  }
  /// Between a search's candidates.
  bool search_goes_on() const {
    return !shedding || seconds(Clock::now() - search_start) <= tuning.overload_search_s;
  }
  /// What a search takes, for the next ones.
  struct SearchCost {
    explicit SearchCost(Impl& s) : impl(s) { impl.search_start = Clock::now(); }
    ~SearchCost() {
      const auto now = Clock::now();
      const auto took = now - impl.search_start;
      impl.next_search = now + std::chrono::duration_cast<Clock::duration>(
                                   took * (1.0 / impl.tuning.overload_search_share - 1.0));
      if (impl.tracking_s > 0.0)
        impl.search_ratio += 0.2 * (seconds(took) / impl.tracking_s - impl.search_ratio);
    }
    SearchCost(const SearchCost&) = delete;
    SearchCost& operator=(const SearchCost&) = delete;
    Impl& impl;
  };
  void note_tracking() {
    const double t = stages.tracking.last_s;
    tracking_s = tracking_s > 0.0 ? tracking_s + 0.1 * (t - tracking_s) : t;
  }
  std::optional<KeyframeId> last_kf;  // last keyframe of the current session
  std::optional<KeyframeId>
      bridge_from;  // keyframe of the target floor to link the next keyframe to
  std::map<FloorId, KeyframeId> last_kf_on_floor;
  std::vector<KeyframeId>
      transit_kfs;  // keyframes created while a transition was open (no floor yet)
  std::map<FloorId, KeyframeId> last_kf_in_graph;  // keyed like the backend's graphs (all floors
                                                   // share one in the control mode)
  // The keyframe each floor was first reached at: where its level is, in the floor's frame.
  std::map<FloorId, KeyframeId> level_kf;
  std::optional<gtsam::Pose3> last_pose;
  std::optional<gtsam::Pose3> last_kf_pose;
  Timestamp lost_since = 0;
  bool unlevelled = false;        ///< restarted with a tilt not known (ADR-0251)
  Timestamp seen_unlevelled = 0;  ///< the first scan followed since; 0: none
  double speed_at_loss =
      0.0;  // m/s, how fast the scans moved when the tracking was lost (scan_speed)
  // Last pose the frontend tracked as Good: a loss is usually preceded by a few Degraded frames
  // whose pose (in particular the attitude) is the least reliable one to restart from.
  std::optional<std::pair<Timestamp, gtsam::Pose3>> last_good;
  Timestamp last_pose_stamp = 0;    // of last_pose
  Timestamp unseen_ride_since = 0;  ///< 0: no ride the odometry does not see under way
  Timestamp restart_stamp = 0;      // of the frame the frontend was last restarted at
  size_t restarts = 0;              // of the frontend (odometry_restarts)
  // The LiDAR's motion against the wheels' over the last second (ADR-0190): the poses of both at
  // each scan the wheels were the prior of, since the last restart.
  struct WheelCheck {
    Timestamp t;
    gtsam::Pose3 lidar, wheels;
  };
  std::deque<WheelCheck> wheel_window;
  size_t wheel_window_restarts = 0;
  Timestamp wheels_disagree_since = -1;  // -1: they agree
  bool disagreement_said = false;
  size_t odometry_disagreements = 0;
  Timestamp frame_stamp = 0;  // of the frame being processed
  // The body's attitude carried by the gyroscope alone (base frame, bias removed), every 20 ms over
  // the last 5 minutes: a frontend restarts from the last pose turned by what the body turned while
  // the odometry was blind (a person turning round in an elevator cabin: on a recorded ride the
  // second floor was mapped heading back the way the first had come).
  std::deque<std::pair<Timestamp, Eigen::Quaterniond>> gyro_att;
  // The gyroscope's rates as they came, in the IMU frame, ahead of the rest (preview_imu): the
  // turn over a LiDAR sweep (ADR-0188).
  std::deque<std::pair<Timestamp, Eigen::Vector3d>> gyro_preview;
  StampWatch imu_stamps, preview_stamps;
  // Unaligned: a 16-byte aligned member here pads the struct (clang-analyzer Padding).
  Eigen::Quaternion<double, Eigen::DontAlign> gyro_q =
      Eigen::Quaternion<double, Eigen::DontAlign>::Identity();
  Timestamp gyro_last = 0;
  size_t cross_floor_seen = 0;
  mutable size_t ambiguous_loops = 0;  // counted in verify_lidar (const)
  size_t ambiguous_relocalizations = 0;
  size_t unknown_floor_relocalizations = 0;
  size_t height_lost_transitions = 0;
  // The odometry's attitude over the last minute of tracking out of confined spaces, in the
  // frontend's current frame (cleared at its restarts): the gyroscope's heading drift against it.
  std::deque<std::pair<Timestamp, gtsam::Rot3>> heading_obs;
  // The turn across an elevator's ride by the gyroscope, taken once the robot is
  // RideHeading::kWindowS away from it in time (ADR-0224): the last ride's, until then.
  RideHeading ride_heading;
  struct RideToTurn {
    size_t transition = 0;  // in `transitions`
    bool new_floor = false;
    double moving_s = 0.0;  // since the arrival
  };
  std::optional<RideToTurn> ride_to_turn;
  // The last floor change, whose heading the walls of the floor reached may still tell
  // (ADR-0229): as they are mapped, until the body has walked `kWallsFar` on it.
  struct ChangeToWalls {
    size_t transition = 0;  // in `transitions`
    bool new_floor = false;
    double walked = 0.0;  // m on the floor reached
    double next = 0.0;    // m, of the next look at them
    double looked = 0.0;  // m, of the last one
    gtsam::Pose3 last;    // the odometry's pose at the last keyframe on it
    PointCloud left;      // the floor left, which does not change meanwhile
    std::optional<WallDirection> left_walls;
  };
  std::optional<ChangeToWalls> change_to_walls;
  /// The body's heading from its last keyframe's at the scans taken in motion on a floor, over
  /// places mapped before too, where no keyframe is taken.
  struct HeadingMark {
    Timestamp stamp = 0;
    FloorId floor = 0;
    KeyframeId kf = 0;
    gtsam::Rot3 from_kf;
    double moving_s = 0.0;  // since the mark before
  };
  std::deque<HeadingMark> heading_marks;
  gtsam::Pose3 marked_pose;
  size_t rides_turned = 0;
  // What a floor's place in the odometry frame is turned by since, about its arrival.
  std::map<FloorId, Pose4> floor_turned;
  std::optional<OdomMeasurement> still_from;  // the wheels at the last scan
  double held_drift = 0.0;      // rad/s: heading_drift() when the odometry's frame last changed
  Timestamp last_confined = 0;  // of the last scan that saw a confined space
  /// From the end of a ride until the scans come out of the cabin and its door: the keyframes are
  /// no place and look for no loop, a cabin being alike on every floor (ADR-0209).
  bool leaving_cabin = false;
  // The IMU's gravity against the floors the LiDAR sees (check_accel_bias): per sample, the
  // horizontal components of their difference in the base frame, and the base's heading.
  std::vector<TiltLook> tilt_samples;
  Timestamp last_tilt_check = 0;
  MountingTilt mounting_tilt;  // the same looks, for a tilt of the whole IMU (ADR-0233)
  std::optional<std::pair<Timestamp, gtsam::Rot3>> tilt_look;  // the last look, by the odometry
  bool tilt_remounted = false;                                 // turned by it, once
  bool tilt_reported = false;
  /// The angle the turns put between the IMU and the odometry's sensor, by the last estimate of the
  /// mounting: a tilt between gravity and the LiDAR's floors that the turns show too is a TF's,
  /// not the accelerometer's (check_accel_bias).
  std::optional<double> turns_off_deg;
  // What the LiDAR's scans since the last keyframe did not observe, odometry frame (ADR-0103).
  Eigen::Matrix<double, 6, 6> unobserved_odom = Eigen::Matrix<double, 6, 6>::Zero();
  int unobserved_scans = 0;
  VerticalNoise vertical_noise;  ///< the IMU's vertical noise (watch_vertical_noise)
  bool vibration_reported = false;
  // The accelerometer's 2 s mean against the same floors, over the last minutes
  // (learn_moving_offset): what the keyframes' gravity in motion is corrected by.
  TiltOffset moving_tilt;
  Timestamp last_moving_check = 0;
  // m/s^2, IMU frame: subtracted from every accelerometer sample. The profile's calibration, or
  // the offset measured against the floors with `accel_bias: auto` (ADR-0072, ADR-0074).
  std::optional<Eigen::Vector3d> accel_bias;
  /// A hand-held sensor's recent heights and the floor the LiDAR saw under it: picking it up or
  /// putting it down (a table, the floor) is told from a floor change by the floor staying.
  struct LiftSample {
    Timestamp stamp = 0;
    Eigen::Vector3d sensor = Eigen::Vector3d::Zero();  ///< the LiDAR's position (odometry frame)
    std::optional<double> ground;                      ///< height of the floor under it
  };
  std::deque<LiftSample> lift_hist;
  std::optional<Timestamp> lift_trigger;  ///< a lift seen starting, until it settles
  int lift_sign = 0;                      ///< +1 picked up, -1 put down
  /// What a drone's height over the ground is taken from (hold_height_over_ground).
  struct OverGround {
    struct Floor {
      double ground = 0.0;  ///< its height (odometry frame)
      double first = 0.0;   ///< the drone's over it at which nothing is taken out
    };
    std::map<FloorId, Floor> floors;  ///< whose ground was seen
    FloorId over = -1;                ///< the one it flies low over; -1: none
    double lifted = 0.0;              ///< taken out of the altitude now
  };
  OverGround drone;

  /// The floor transition under way, from its start: how the restarts in it moved the odometry's
  /// frame (ADR-0086).
  std::optional<TransitionFrame> tr_frame;
  /// Floors reached only across a turn nothing measured (ADR-0168): not placed in `map` by the
  /// odometry.
  std::set<FloorId> unplaced;
  /// Floors whose height above floor 0 nothing measured: opened by a change nothing measured, a
  /// storey up by a guess (ADR-0167), or reached from such a floor (ADR-0174).
  std::set<FloorId> height_unknown;
  /// Keyframes made places of their floor (register_place): the others, a cabin's or a climb's,
  /// are saved as no place (ADR-0179).
  std::set<KeyframeId> places;
  static constexpr double kUnknownPlaceSigmaM = 50.0;  ///< as an Unknown transition's
  /// The stamp of the sample the floor manager decided its last event on.
  Timestamp event_stamp = 0;
  /// The odometry lost before a ride it did not see started, nothing tracked since (a camera dark
  /// at the cabin's door): from the last keyframe before the loss to the ride's start. The ride
  /// that follows is no continuous transition (re-audit C4).
  struct {
    Timestamp since = 0, until = 0;
  } lost_before_ride;
  // A floor change in progress whose record is completed by the first keyframe on the new floor.
  struct OpenTransition {
    bool active = false;
    TransitionType type = TransitionType::Unknown;
    FloorId from = 0, to = 0;
    double dz = 0;
    HeightSource height_source = HeightSource::Unknown;
    double gap_sigma = 0;    ///< m, what the IMU's gaps leave its height unknown by (ADR-0208)
    double noise_sigma = 0;  ///< m, of it, what its noise does (ADR-0270)
    bool continuous = false;
    bool dz_from_sensor =
        false;  ///< the odometry did not see the height change: use `dz` in the relative pose
    bool tracking_gap = false;  ///< tracking was lost and restarted during the climb
    /// s the body may have walked blind across it: before a ride the odometry did not see
    /// (lost_before_ride) and after its end, until the first keyframe on the floor reached (C4).
    double blind_walk_s = 0.0;
    Timestamp ended_at = 0;  ///< the stamp of the transition's end
    /// And nothing measured the turn while it was blind (no gyroscope): the restart took the body
    /// as not having turned (ADR-0168).
    bool turn_unknown = false;
    double blind_s = 0.0;      ///< the time blind in that gap
    double blind_climb = 0.0;  ///< m, what it may have climbed meanwhile, not measured
    /// Where the odometry restarted after that one blind turn, in the frame of now, and how far the
    /// body may have gone while blind (blind_reach_from): the transition's blind point (ADR-0170).
    /// Unset when there was none, or more than one.
    std::optional<gtsam::Pose3> blind_at;
    double blind_reach = 0.0;
    int blind_turns = 0;     ///< restarts with nothing measuring the turn
    bool new_floor = false;  ///< reaches a floor no keyframe stood on yet
    std::optional<KeyframeId> kf_before;
    std::optional<TransitionFrame> frame;  ///< from the transition's start (tr_frame)
    /// The arrival is on the floor's level: its place was seen there, or the transition measured
    /// the level within its tolerance (level_arrival).
    bool on_level = false;
  } open_tr;
  /// Where the keyframes' verified places put a session: a floor and the session's placement, with
  /// the keyframes that voted for it.
  struct Hypothesis {
    FloorId floor = -1;
    gtsam::Pose3 T_odom_session;
    int votes = 0;
    int last_try = 0;
    /// The latest keyframes it puts beside one of the map, the last first (ADR-0283): where, how
    /// many times the residual on the run's own keyframes theirs is there, and the shares of their
    /// walls that the map lacks and that it saw through.
    struct Look {
      gtsam::Point3 at;
      double times, missing, denied;
      bool there;  ///< the scan stays where the placement puts it
    };
    std::deque<Look> looks = {};
    /// It was recognised once: what came after, with another placement still possible, does not
    /// take it back on its own.
    bool recognised = false;
    /// How they fit: the geometric mean of the one, the medians of the others.
    struct Fit {
      int looks = 0;
      double times = 1.0, missing = 1.0, denied = 1.0;
    };
    Fit fit(size_t latest) const {
      const size_t n = std::min(latest, looks.size());
      if (n == 0) return {};
      double sum = 0.0;
      std::vector<double> missing, denied;
      for (size_t i = 0; i < n; ++i) {
        sum += std::log(looks[i].times);
        missing.push_back(looks[i].missing);
        denied.push_back(looks[i].denied);
      }
      const auto median = [n](std::vector<double>& v) {
        std::nth_element(v.begin(), v.begin() + static_cast<long>(n / 2), v.end());
        return v[n / 2];
      };
      return {static_cast<int>(n), std::exp(sum / static_cast<double>(n)), median(missing),
              median(denied)};
    }
    /// The looks that find their walls in the map, and those whose it saw through instead. One that
    /// stays there and fits `nothing` times worse than its own saw mostly what the map does not
    /// have there yet: it says neither.
    std::pair<int, int> for_and_against(double missing, double denied, double nothing) const {
      int agree = 0, deny = 0;
      for (const Look& l : looks) {
        agree += l.missing <= missing ? 1 : 0;
        deny += l.missing > missing && l.denied > denied && !(l.there && l.times > nothing) ? 1 : 0;
      }
      return {agree, deny};
    }
    /// The latest looks that take in a stretch of `apart` m (0: they do not yet).
    size_t over(double apart) const {
      for (size_t i = 0; i < looks.size(); ++i)
        if ((looks[i].at - looks.front().at).norm() >= apart) return i + 1;
      return 0;
    }
    /// Where the odometry had the first of its keyframes, and how far from it another was.
    std::optional<gtsam::Point3> first_at = std::nullopt;
    double spread = 0.0;
    /// The last keyframe that was for or against: it says it once, though its loops are searched by
    /// the LiDAR and by the camera.
    std::optional<KeyframeId> last_kf = std::nullopt;
  };
  // A session whose floor is not known yet (after a tracking loss): placed by relocalization, or
  // on a new floor when relocalization keeps failing.
  struct Pending {
    std::vector<KeyframeId> kfs;
    std::optional<KeyframeId> kf_before;
    FloorId from_floor = 0;
    bool active = false;
    bool in_transition = false;  ///< started inside stairs or a ramp the odometry was measuring
    bool baro_cues = false;      ///< the barometer was measuring all along
    /// The body was last seen walking a floor, or its floor change was decided, at `lost_at`, and
    /// the odometry sees it again since `seen_at` (0: not yet).
    Timestamp lost_at = 0, seen_at = 0;
    Timestamp dark_from = 0;                     ///< the odometry's last good frame before the loss
    std::optional<TransitionFrame> floor_frame;  ///< from `lost_at`, as tr_frame
    /// The last keyframe (or good frame, if later) before a loss, until a keyframe comes.
    Timestamp blind_start = 0;
    double blind_s = 0.0;      ///< the longest time without a keyframe across a loss
    double blind_climb = 0.0;  ///< m, up or down, that it may have climbed while blind
    std::optional<double> blind_climb_rate;  ///< m/s, up or down, the last one seen
    double blind_sum_s = 0.0;                ///< all of them
    /// Opened by a floor change whose height the odometry lost, back at the height it left
    /// (audit PIPE-04): not lost, but its floor no more known than after a loss.
    bool height_lost = false;
    /// A restart in it had nothing measuring the turn while blind (no gyroscope, ADR-0168).
    bool turn_unmeasured = false;
    /// Where the odometry restarted after the first such restart, in the frame of now, and how many
    /// there were (ADR-0170).
    std::optional<gtsam::Pose3> blind_at;
    double blind_reach = 0.0;  ///< m, how far the body may have gone from it (blind_reach_from)
    double scan_speed = 0.0;   ///< m/s, the fastest its scans moved at before a loss (scan_speed)
    int blind_turns = 0;
    /// The run's first session on a loaded map (ADR-0146): placed on its level when relocalized.
    bool on_loaded_map = false;
    /// And the operator said its floor (`start_floor`): kept on it.
    bool floor_given = false;
    /// Other floors the place verified on meanwhile: nothing then checks the floor given, or it
    /// contradicts it (re-audit ROB-12, ADR-0181).
    std::set<FloorId> verified_elsewhere;
    bool verified_given = false;  ///< and on the floor given, though not enough to place it
    /// On a loaded map: floors its place verified on together (floors built alike). One of them
    /// alone later says only that the others' candidates were not found that time (audit PIPE-04).
    std::set<FloorId> alike;
    /// On a loaded map, no place found yet: the floor of its own that the floor change under way
    /// left, and how many of its keyframes are there (ADR-0283).
    std::optional<FloorId> left;
    size_t left_kfs = 0;
    /// On a loaded map: where the keyframes' verified places put the session (ADR-0192, ADR-0283).
    std::vector<Hypothesis> hypotheses;
    int tries = 0;  ///< keyframes tried
    /// On a loaded map: said once that the session keeps trying, and that floors are alike.
    bool searching_said = false;
    bool alike_said = false;
    /// Its place verified at two places of one floor (ADR-0177).
    bool ambiguous = false;
  } pending;
  /// The session pending when a ride started and nothing was tracked since its loss, left out
  /// while the ride may explain it: it is pending again if there was no ride (stairs in the dark
  /// felt as two, one a flight, and two floors were one: audit K1).
  std::optional<Pending> before_ride;
  /// A place a keyframe verified at: a vote for where it puts the session.
  struct Vote {
    FloorId floor;
    KeyframeId cand;
    gtsam::Pose3 rel;
  };
  /// A session kept on its floor where the odometry restarted, no place found for it: a weak link
  /// ties it to the sessions before, and its first loop with them places it (ADR-0204).
  struct Unplaced {
    bool ambiguous = false;  ///< its scans fit two places of the floor
    std::vector<Hypothesis> hypotheses;
    int tries = 0;  ///< keyframes whose place verified
    KeyframeId first_kf = 0;
    /// Back on a floor by a ride followed all along: the ride placed it, and is the first
    /// hypothesis's first vote (ADR-0210).
    bool by_ride = false;
    bool contested = false;  ///< said that its loops put it elsewhere
    /// A run's on a loaded map, which may have started anywhere on the floor given (ADR-0283).
    bool anywhere = false;
  };
  std::map<SessionId, Unplaced> unplaced_sessions;
  /// On the floor given of a loaded map, where on it nothing has said yet.
  bool nowhere_yet(SessionId id) const {
    const auto it = unplaced_sessions.find(id);
    return it != unplaced_sessions.end() && it->second.anywhere;
  }
  /// The open transition left a floor of a loaded map before the run was placed on it.
  bool left_unplaced() const {
    return open_tr.kf_before && nowhere_yet(backend.keyframe(*open_tr.kf_before).session);
  }
  bool ambiguous_session(SessionId id) const {
    const auto it = unplaced_sessions.find(id);
    return it != unplaced_sessions.end() && it->second.ambiguous;
  }

  // ---------------- a frozen map (ADR-0192) ----------------
  /// The run localizes on a loaded map it does not change.
  bool frozen = false;
  /// The loaded map's keyframes are those with an id below this.
  KeyframeId loaded_kf_end = 0;
  /// When the robot was first placed on the map.
  std::optional<Timestamp> localized_at;
  /// The map loaded was saved while its robot's floor was not known (MapData::floor_change_open).
  bool loaded_mid_change = false;
  /// The floor manager's level is the map's: the run was placed on the map since, or started on a
  /// floor given. Until then a floor change does not say which floor it reached.
  bool level_known = true;
  /// T_map_floor of each floor of a loaded map that it placed.
  std::map<FloorId, gtsam::Pose3> loaded_placement;
  /// A floor of the map: one the map loaded has a graph of.
  bool mapped_floor(FloorId f) const {
    if (f < 0) return false;
    const auto fl = backend.floors();
    return std::find(fl.begin(), fl.end(), f) != fl.end();
  }
  /// The keyframes of a session waiting for its place on a frozen map but its first (where
  /// `pending_reach` measures from) and its latest `pending_keyframes_for_new_floor`: the others
  /// are forgotten, so that a robot that is not localized for an hour does not hold an hour of
  /// clouds.
  void trim_pending() {
    const auto keep = static_cast<size_t>(std::max(1, tuning.pending_keyframes_for_new_floor));
    if (pending.kfs.size() <= keep + 1) return;
    const auto from = pending.kfs.begin() + 1;
    const auto to = pending.kfs.end() - static_cast<std::ptrdiff_t>(keep);
    for (auto it = from; it != to; ++it) forget_keyframe(*it);
    pending.kfs.erase(from, to);
  }
  /// A keyframe on no floor (pending, or of a floor change on a frozen map) forgotten for good.
  void forget_keyframe(KeyframeId id) {
    if (!backend.forget_unassigned(id)) return;
    kfs.erase(
        std::remove_if(kfs.begin(), kfs.end(), [id](const KeyframeInfo& k) { return k.id == id; }),
        kfs.end());
    path_at.erase(id);
    keyframe_colors.erase(id);
    keyframe_intensity.erase(id);
    visual_kf.erase(id);
    depth_clouds.erase(id);
  }
  /// On a frozen map the robot reached floor `f` (a floor change ended): its place there is not
  /// known until a relocalization on that floor finds it. The keyframes of the change are dropped.
  void await_place_on(FloorId f) {
    for (KeyframeId id : transit_kfs) forget_keyframe(id);
    transit_kfs.clear();
    for (KeyframeId id : pending.kfs) forget_keyframe(id);
    const std::set<FloorId> alike = pending.alike;
    start_pending(f);
    pending.kf_before.reset();  // anywhere on the floor: a ride does not say where it opens
    pending.floor_given = level_known;
    if (!level_known) {
      // From a level that was never the map's: any floor, as at the start.
      pending.baro_cues = false;
      pending.lost_at = 0;
      pending.on_loaded_map = true;
      pending.alike = alike;
    }
    if (!level_known)
      log->log(LogLevel::Info,
               "frozen map: on a floor not known, not localized until a place of the map is found");
    else if (mapped_floor(f))
      log->log(LogLevel::Info,
               strprintf("frozen map: on floor %d, not localized until a place of it is found", f));
    else
      log->log(LogLevel::Warn,
               strprintf("frozen map: a level the map does not have (%.2f m above floor 0): not "
                         "localized until the robot is back on a floor of the map",
                         mgr.altitude()));
  }

  static BackendConfig backend_config(const Config& c, const SystemTuning& t) {
    BackendConfig b = t.backend;
    b.gnss_holds = c.sensors.gnss.enabled && c.sensors.gnss.correct_map;
    return b;
  }
  static FloorManagerConfig floor_config(const Config& c, FloorManagerConfig base) {
    base.floor_height_prior = c.multifloor.floor_height_prior;
    base.min_vertical_change = c.multifloor.min_vertical_change;
    base.tracking_loss_timeout = c.multifloor.tracking_loss_timeout;
    base.aerial_platform = c.robot.platform == Platform::Aerial;
    base.ground_platform = c.robot.platform == Platform::Ground;
    base.handheld_platform = c.robot.platform == Platform::Handheld;
    return base;
  }

  Impl(const Config& c, const Extrinsics& e, const SystemTuning& t, std::shared_ptr<Logger> l)
      : cfg(c),
        ext(e),
        tuning(t),
        log(std::move(l)),
        backend(backend_config(c, t), log),
        uncertainty(t.backend, c.output.keyframe_translation,
                    c.output.keyframe_rotation_deg * M_PI / 180.0),
        mgr(floor_config(c, t.floors)) {
    mgr.set_logger(log);
    gravity.set_fast_convergence(cfg.robot.platform == Platform::Ground);
    gravity.set_wait_for_turns_bias(cfg.robot.platform != Platform::Ground);
    witness.set_rolling(cfg.robot.platform == Platform::Ground);
    // Known limitation B-4 (docs/user/troubleshooting.md): a carried rig's odometry height drifts
    // 2-5 cm a metre walked, as fast as a gentle ramp climbs, and the odometry alone cannot tell
    // them apart. A LiDAR that sees walls tells most of it (ADR-0248); a barometer, all.
    if (cfg.multifloor.enabled && cfg.robot.platform == Platform::Handheld &&
        !cfg.sensors.barometer.enabled && log)
      log->log(
          LogLevel::Warn,
          "floors: a hand-held rig without a barometer: the odometry's height drift (2-5 cm "
          "a metre walked) looks like a gentle ramp, and after a walked climb the floor change "
          "may stay open or the level reached be misplaced (a known limitation, "
          "docs/user/troubleshooting.md). A 3D LiDAR tells most of it from the walls it sees; a "
          "barometer tells them apart");
    keyframe_images =
        ColorImageStore(static_cast<std::size_t>(std::max(1, cfg.fusion.colorize_memory_mb)) << 20);
    if (const auto& b = cfg.sensors.imu.accel_bias)
      accel_bias = Eigen::Vector3d((*b)[0], (*b)[1], (*b)[2]);
    modes = resolve_modes(cfg);
    const int threads =
        cfg.runtime.threads > 0
            ? cfg.runtime.threads
            : static_cast<int>(std::max(1u, std::thread::hardware_concurrency() / 2));
    LidarFrontendConfig lc = tuning.lidar;
    lc.min_range = cfg.sensors.lidar.min_range;
    lc.max_range = cfg.sensors.lidar.max_range;
    lc.keyframe_translation = cfg.output.keyframe_translation;
    lc.keyframe_rotation_deg = cfg.output.keyframe_rotation_deg;
    lc.threads = threads;
    lc.deskew = cfg.sensors.lidar.deskew != DeskewMode::False;
    lc.ground_contact = cfg.robot.platform == Platform::Ground;
    lc.max_tilt_error_deg = modes.lidar_max_tilt_deg;
    lc.keyframe_cloud_voxel = modes.lidar_keyframe_voxel;
    lc.drop_moving = lc.drop_moving || cfg.sensors.lidar.drop_moving;
    if (cfg.sensors.lidar.type == LidarType::Planar) {
      // A planar scanner (ADR-0066): a few hundred points a sweep, a few metres to the walls, all
      // of them in one plane. Its sampling is that of an indoor map (5 cm, the scanner's own
      // spacing at a few metres) and its local map the reach of its range; the plane is registered
      // alone.
      lc.planar_scan = true;
      lc.scan_voxel = 0.05;
      lc.map_voxel = 0.05;
      lc.max_correspondence = 0.5;
      lc.min_points = 30;  // 1.5 m of wall: what a sweep keeps at arm's length of an obstacle
      lc.map_radius = std::min(lc.map_radius, 2.0 * cfg.sensors.lidar.max_range);
    }
    tuning.lidar = lc;
    if (cfg.sensors.lidar.enabled) lidar_fe = std::make_unique<LidarFrontend>(lc, ext.T_base_lidar);

    VisualFrontendConfig vc = tuning.visual;
    vc.tracker.depth.depth_min = cfg.sensors.camera.depth_min;
    vc.tracker.depth.depth_max = cfg.sensors.camera.depth_max;
    vc.tracker.keyframe_translation = cfg.output.keyframe_translation;
    vc.tracker.keyframe_rotation_deg = cfg.output.keyframe_rotation_deg;
    vc.tracker.threads = threads;
    vc.on_ground = cfg.robot.platform == Platform::Ground;
    tuning.visual = vc;
    if (cfg.sensors.camera.enabled)
      visual_fe = std::make_unique<VisualFrontend>(vc, ext.T_base_camera, ext.T_base_extra_cameras);
    recent_cams.resize(1 + ext.T_base_extra_cameras.size());

    if (cfg.sensors.imu.enabled) imu_mount = std::make_unique<ImuMount>(ext.T_base_imu.rotation());
    if (cfg.sensors.barometer.enabled)
      baro_filter = std::make_unique<BaroFilter>(
          cfg.sensors.barometer.temperature_k, cfg.sensors.barometer.settle_time_s,
          BaroJumpGate{cfg.sensors.barometer.max_vertical_speed,
                       cfg.sensors.barometer.jump_margin_m, cfg.sensors.barometer.step_confirm_s});
    odom_fe = modes.odometry == OdometrySource::Camera
                  ? static_cast<OdometryFrontend*>(visual_fe.get())
                  : static_cast<OdometryFrontend*>(lidar_fe.get());
  }

  /// The external odometry at `t`, interpolated between its two samples around it; nullopt outside
  /// them (a stamp up to kTolerance after the last sample takes the last one: the odometry may
  /// trail the camera).
  std::optional<OdomMeasurement> ext_odom_at(Timestamp t) const {
    constexpr Timestamp kTolerance = 50'000'000;  // ns
    if (ext_odom.empty() || t < ext_odom.front().stamp || t > ext_odom.back().stamp + kTolerance)
      return std::nullopt;
    if (t >= ext_odom.back().stamp) return OdomMeasurement{t, ext_odom.back().pose};
    const auto b =
        std::lower_bound(ext_odom.begin(), ext_odom.end(), t,
                         [](const OdomMeasurement& m, Timestamp v) { return m.stamp < v; });
    if (b->stamp == t || b == ext_odom.begin()) return OdomMeasurement{t, b->pose};
    const auto a = std::prev(b);
    const double alpha =
        static_cast<double>(t - a->stamp) / static_cast<double>(b->stamp - a->stamp);
    return OdomMeasurement{t, a->pose.interpolateRt(b->pose, alpha)};
  }

  FloorId current_floor() const { return pending.active ? kUnassignedFloor : mgr.floor(); }

  /// The LiDAR of a keyframe stood upright, its heading kept, when it is mounted over 5 deg off the
  /// vertical; none when it is mounted level. The place descriptor is a view from above: made in
  /// the frame of a sensor mounted tilted it was another at each heading, and the loop was not
  /// proposed (audit PIPE-11, ADR-0278). By the mounting, not by each scan's lean: in the hand it
  /// would come and go from one keyframe to the next.
  static gtsam::Rot3 upright(const KeyframeInput& kf) {
    constexpr double kLevelDeg = 5.0;
    const gtsam::Rot3 mounted = kf.T_base_sensor.rotation();
    if (mounted.matrix()(2, 2) > std::cos(kLevelDeg * M_PI / 180.0)) return {};
    const gtsam::Rot3 R = kf.T_odom_base.rotation() * mounted;
    return gtsam::Rot3::Yaw(-heading_of(R.matrix())) * R;
  }
  ScanContext place_of(const KeyframeInput& kf) const {
    const gtsam::Rot3 R = upright(kf);
    if (R.equals(gtsam::Rot3(), 1e-12)) return make_scan_context(kf.cloud, tuning.scan_context);
    return make_scan_context(
        transform_points(kf.cloud, gtsam::Pose3(R, gtsam::Point3(0, 0, 0)).matrix()),
        tuning.scan_context);
  }
  /// The turn of `query`'s LiDAR in the candidate's that their descriptors' match says.
  gtsam::Rot3 turn_to(const ScanContextDatabase::Candidate& c, const KeyframeInput& query) const {
    return upright(backend.keyframe(c.id)).inverse() * gtsam::Rot3::Yaw(c.match.yaw) *
           upright(query);
  }

  ScanContextDatabase& sc_for(FloorId f) {
    auto it = sc_db.find(f);
    if (it == sc_db.end()) it = sc_db.emplace(f, ScanContextDatabase(tuning.scan_context)).first;
    return it->second;
  }
  BowDatabase& bow_for(FloorId f) {
    auto it = bow_db.find(f);
    if (it == bow_db.end()) it = bow_db.emplace(f, BowDatabase(tuning.vocabulary)).first;
    return it->second;
  }

  // ---------------- planar mode ----------------

  bool planar() const { return cfg.multifloor.mode == LevelMode::Planar; }

  /// Planar mode: up in the base frame, from the IMU's gravity (a base on suspension tilts as it
  /// accelerates), else the base's own z (a level base).
  Eigen::Vector3d plane_up() const {
    if (imu_trusted)
      if (const auto u = gravity.up()) return *u;
    return Eigen::Vector3d::UnitZ();
  }

  /// Planar mode: the frontend's pose moved onto the plane of the floor (the odometry frame's z =
  /// 0, where the run started): x, y and heading kept, height and attitude imposed. The frontend's
  /// own drift in z and in roll and pitch never reaches the map.
  void to_plane(FrontendResult& r) const {
    if (!planar() || !r.valid) return;
    const gtsam::Pose3 p(level_to(r.T_odom_base.rotation(), plane_up()),
                         gtsam::Point3(r.T_odom_base.x(), r.T_odom_base.y(), 0.0));
    if (last_pose) r.delta = last_pose->between(p);
    r.T_odom_base = p;
  }

  /// The LiDAR's motion over the last second against the wheels' when they are its prior
  /// (ADR-0190). Beyond the frontend's veto (`odom_veto_m` + `odom_veto_ratio` of the wheels'
  /// distance) for 5 s on end, the registration followed something the wheels did not: people
  /// walking with the robot it took for still (re-audit PIPE-12), the wheels slipping or their
  /// scale wrong. Each time, it is counted and said; the pose is left to the registration.
  void check_against_wheels(Timestamp t, const gtsam::Pose3& lidar, const OdomMeasurement* odom) {
    constexpr Timestamp kWindow = 1'000'000'000;  // ns
    // A LiDAR held by a lift's moving doors left the wheels for up to 3 s on the Summit XL's
    // recordings; a group walking with the robot, for 11 s at a time (ADR-0190).
    constexpr Timestamp kHeld = 5'000'000'000;
    if (!odom || wheel_window_restarts != restarts ||
        (!wheel_window.empty() && t - wheel_window.back().t > kWindow)) {
      wheel_window.clear();
      wheel_window_restarts = restarts;
      wheels_disagree_since = -1;
      disagreement_said = false;
      if (!odom) return;
    }
    wheel_window.push_back({t, lidar, odom->pose});
    while (wheel_window.size() > 2 && wheel_window[1].t <= t - kWindow) wheel_window.pop_front();
    const WheelCheck& from = wheel_window.front();
    if (t - from.t < kWindow) return;
    // On the floor's plane: the wheels do not see a ride's height.
    const gtsam::Point3 l = from.lidar.between(lidar).translation();
    const gtsam::Point3 w = from.wheels.between(odom->pose).translation();
    const Eigen::Vector2d by_lidar(l.x(), l.y()), by_wheels(w.x(), w.y());
    const double off = (by_lidar - by_wheels).norm();
    const auto& fe = tuning.lidar;
    if (off <= fe.odom_veto_m + fe.odom_veto_ratio * by_wheels.norm()) {
      wheels_disagree_since = -1;
      disagreement_said = false;
      return;
    }
    if (wheels_disagree_since < 0) wheels_disagree_since = t;
    if (disagreement_said || t - wheels_disagree_since < kHeld) return;
    disagreement_said = true;
    ++odometry_disagreements;
    log->log(LogLevel::Warn,
             strprintf("LiDAR odometry: for %.0f s it has left the wheels (over the last second it "
                       "moved %.2f m, the wheels %.2f m, %.2f m apart): it followed something the "
                       "wheels did not, such as people walking with the robot, or the wheels "
                       "slipped; the map may be stretched or shortened here (%zu so far)",
                       1e-9 * static_cast<double>(t - wheels_disagree_since), by_lidar.norm(),
                       by_wheels.norm(), off, odometry_disagreements));
  }

  // ---------------- Input checks (ADR-0100) ----------------

  /// Counts a refused input; warns at the first, the tenth, the hundredth... of each cause.
  void refuse(size_t& counter, const char* what, size_t n = 1) {
    const size_t before = counter;
    counter += n;
    for (size_t p = 1; p <= counter; p *= 10)
      if (p > before) {
        log->log(LogLevel::Warn, strprintf("%s (%zu so far)", what, counter));
        break;
      }
  }
  /// A stream's stamp after its previous one; the previous is the last received, kept or not, so a
  /// single stamp that jumps (a clock glitch) costs one more sample, not the stream.
  /// A driver that froze repeats its last sample, bit for bit, with new stamps; the gyroscope's
  /// frozen rate was integrated as a turn and the frozen force taken for gravity: a floor 6.2 m
  /// off its height, or lost (re-audit FUS-21). A real IMU's noise makes even two equal samples in
  /// a row rare; a noise-free one (a simulator's, a test's) repeats whenever the motion does not
  /// change. So the source is judged over its first kLearnSamples: three equal in a row there
  /// make it noise-free, and nothing is judged frozen; else kFrozenRun equal in a row are a
  /// frozen driver, and the samples from then on are dropped until one changes.
  bool imu_frozen(const ImuSample& m) {
    constexpr int kLearnSamples = 400, kNoiseFreeRun = 2, kFrozenRun = 10;
    const bool same =
        imu_last_raw && m.accel == imu_last_raw->accel && m.gyro == imu_last_raw->gyro;
    imu_repeats = same ? imu_repeats + 1 : 0;
    imu_last_raw = m;
    if (imu_samples_seen < kLearnSamples) {
      ++imu_samples_seen;
      if (imu_repeats >= kNoiseFreeRun) imu_noise_free = true;
      return false;
    }
    if (imu_noise_free || imu_repeats < kFrozenRun) return false;
    if (imu_repeats == kFrozenRun && log)
      log->log(LogLevel::Warn,
               strprintf("IMU: %d samples in a row repeat the same values exactly, newly stamped "
                         "(a frozen driver): dropped as missing until it changes (ADR-0186)",
                         kFrozenRun + 1));
    return true;
  }
  /// A barometer whose driver repeats its last reading, newly stamped: it reads level whatever the
  /// body climbs, and its word was taken against the odometry's (stairs of 3 m closed as no floor
  /// change, two floors merged: audit MULTI-03). A noisy one repeats itself by chance only. One
  /// that repeated itself from the start (a simulator's without noise, a coarse one) is frozen
  /// where it still does a metre up the climb the odometry measures, which the coarsest resolves.
  bool baro_frozen(const BaroSample& b) {
    constexpr int kLearnSamples = 100, kNoiseFreeRun = 2, kFrozenRun = 20;
    constexpr double kLeastS = 2.0, kClimb = 1.0;  // s, m
    const bool same = baro_run_from && b.pressure_pa == baro_run_from->pressure_pa;
    if (baro_samples_seen < kLearnSamples) {
      ++baro_samples_seen;
      baro_noise_free = baro_noise_free || (same && baro_repeats + 1 >= kNoiseFreeRun);
    }
    if (!same) {
      if (std::exchange(baro_is_frozen, false))
        log->log(LogLevel::Info, "barometer: its pressure changes again");
      baro_run_from = b;
      baro_run_alt = mgr.altitude();
      baro_repeats = 0;
      return false;
    }
    ++baro_repeats;
    const double run = (b.stamp - baro_run_from->stamp) * 1e-9;
    const bool climbed = mgr.state() == FloorState::InTransition &&
                         !mgr.in_unobserved_transition() &&
                         std::abs(mgr.altitude() - baro_run_alt) > kClimb;
    if (!baro_is_frozen && !climbed &&
        (baro_noise_free || baro_repeats < kFrozenRun || run < kLeastS))
      return false;
    if (!std::exchange(baro_is_frozen, true)) {
      baro_fresh_at.reset();
      log->log(LogLevel::Warn,
               strprintf("barometer: the same pressure exactly for %.1f s, newly stamped (a frozen "
                         "driver): taken as silent until it changes",
                         run));
    }
    return true;
  }
  /// An accelerometer past its range reads its full scale, the same value sample after sample, and
  /// every peak of a vibration is cut there: the force's mean, its size and a ride's push came out
  /// wrong (S06 with a 3 m/s^2 vibration and a +-11 m/s^2 range: an elevator ride measured -18.8 m,
  /// three floors for two, re-audit FUS-22). A noisy force does not read its largest value twice,
  /// a full scale reads nothing else: an axis's largest value read ten times within a second, over
  /// 1.1 g (no IMU's range is below 2 g), is its full scale; a sample with any axis at it is
  /// saturated: its gyroscope is used, its force not (ADR-0187). A source without noise (ADR-0186)
  /// repeats any force: it is not judged.
  bool accel_saturated(const ImuSample& m) {
    constexpr Timestamp kWindow = 1'000'000'000;
    constexpr size_t kHits = 10;
    bool saturated = false;
    for (int i = 0; i < 3; ++i) {
      const double v = std::abs(m.accel[i]);
      if (const auto& clip = sat_clip[i]) {
        saturated = saturated || v >= *clip;
        continue;
      }
      if (imu_noise_free) continue;
      if (v > sat_max[i]) {
        sat_max[i] = v;
        sat_hits[i].clear();
      }
      if (v != sat_max[i]) continue;
      sat_hits[i].push_back(m.stamp);
      while (m.stamp - sat_hits[i].front() > kWindow) sat_hits[i].pop_front();
      if (sat_hits[i].size() >= kHits && v >= 1.1 * kStandardGravity) {
        sat_clip[i] = v;
        saturated = true;
        if (imu_mount) imu_mount->scale_unmeasurable();
        if (log)
          log->log(LogLevel::Warn,
                   strprintf("IMU: its accelerometer reads %.2f m/s^2 on its %c axis %zu times "
                             "within a second, never more: its full scale. Samples at it "
                             "are not read for the gravity, the accelerometer's scale nor the "
                             "rides (a ride through them is not measured by the IMU); a larger "
                             "range in the driver, or damping the IMU, avoids it (ADR-0187)",
                             v, "xyz"[i], kHits));
      }
    }
    return saturated;
  }
  /// Whether the accelerometer is at its full scale for most of the last two seconds, counting as
  /// such what lies between two samples at it less than a tenth of a second apart (a vibration's
  /// peaks). What it reads in between is what is left of a cut vibration, not the force: none of
  /// it is read then, and a ride would go unseen, as with the IMU silent (ADR-0244).
  bool accel_blinded(Timestamp stamp, bool at_full_scale) {
    constexpr Timestamp kBlindWindow = 2'000'000'000, kBetween = 100'000'000;
    if (at_full_scale) full_scale_stamps.push_back(stamp);
    while (!full_scale_stamps.empty() && stamp - full_scale_stamps.front() > kBlindWindow)
      full_scale_stamps.pop_front();
    if (full_scale_stamps.empty() && !accel_blind) return false;
    Timestamp at_it = 0;
    for (size_t i = 1; i < full_scale_stamps.size(); ++i) {
      const Timestamp dt = full_scale_stamps[i] - full_scale_stamps[i - 1];
      if (dt <= kBetween) at_it += dt;
    }
    if (!accel_blind && at_it > kBlindWindow / 2) {
      accel_blind = true;
      // A vertical that had not converged came from what a cut vibration leaves: none is better,
      // and it starts again once the force is read. One that had is carried by the gyroscope.
      if (!gravity.up()) gravity.reset();
      log->log(LogLevel::Warn,
               "IMU: its accelerometer is at its full scale most of the time: its force is not "
               "read, floor changes it would measure go unnoticed until it is back in its range, "
               "and a tracking loss may be one");
    } else if (accel_blind && at_it < kBlindWindow / 4) {
      accel_blind = false;
      log->log(LogLevel::Info, "IMU: its accelerometer is back in its range");
    }
    return accel_blind;
  }
  /// How many samples had a force that was not read from `from` to `to`, both included.
  size_t saturated_between(Timestamp from, Timestamp to) const {
    return static_cast<size_t>(
        std::upper_bound(saturated_stamps.begin(), saturated_stamps.end(), to) -
        std::lower_bound(saturated_stamps.begin(), saturated_stamps.end(), from));
  }
  /// The vertical acceleration of samples, `values` them one by one and `sum` theirs added up:
  /// their mean; none with any at the full scale, whose cut peaks pull it (a vibration's, 0.25
  /// m/s^2 for one of 3 m/s^2 cut at 11 m/s^2, re-audit FUS-22), as if the IMU had been silent.
  /// Their median, or as many left out at either end, were no better: over a tenth of a second a
  /// vibration's samples are not even about its centre, and either was off by 0.3-0.8 m/s^2 where
  /// the mean of the uncut ones was not (ADR-0187).
  static std::optional<double> vertical_of(const std::vector<double>& values, double sum,
                                           size_t saturated) {
    if (values.empty() || saturated > 0) return std::nullopt;
    return sum / static_cast<double>(values.size());
  }
  static bool advances(std::optional<Timestamp>& prev, Timestamp stamp) {
    const bool ok = !prev || stamp > *prev;
    prev = stamp;
    return ok;
  }
  /// The sensor's samples have reached a frame's stamp: frames that come late, several at once,
  /// have none between them and yet nothing is missing (ADR-0255).
  static bool reached(const std::optional<Timestamp>& last, Timestamp stamp) {
    return last && *last >= stamp;
  }
  /// At each frame: which of the IMU and the barometer sent since the previous one.
  void note_fresh(Timestamp stamp) {
    align_witness(stamp);
    if (prev_imu && *prev_imu <= stamp + kClocksApart) imu_on_frames_clock = true;
    if (imu_arrived || reached(prev_imu, stamp)) imu_fresh_at = stamp;
    if (baro_arrived || reached(prev_baro, stamp)) baro_fresh_at = stamp;
    imu_arrived = baro_arrived = false;
  }
  static constexpr Timestamp kClocksApart = 2'000'000'000;  // ns
  /// A frame comes late when the IMU is this far past its stamp (ADR-0257). Less than that is the
  /// sensors' own delays, and the IMU's last sample is taken as the frame's.
  static constexpr Timestamp kLate = 700'000'000;  // ns
  bool frame_late(Timestamp stamp) const {
    return imu_on_frames_clock && !imu_buf.empty() && imu_buf.back().stamp - stamp > kLate;
  }
  /// The last sample a frame's own time reaches.
  std::deque<ImuSample>::const_reverse_iterator imu_at(Timestamp stamp) const {
    auto it = imu_buf.rbegin();
    if (frame_late(stamp))
      while (it != imu_buf.rend() && it->stamp > stamp) ++it;
    return it;
  }
  /// Up in the base frame at a frame's stamp: the tracker's is at the IMU's last sample, and the
  /// rig may have turned since a late frame was taken: turned back by the gyroscope.
  std::optional<Eigen::Vector3d> up_at(Timestamp stamp, std::optional<Eigen::Vector3d> up) const {
    if (!up || !frame_late(stamp)) return up;
    if (const auto turn = gyro_delta(stamp, imu_buf.back().stamp)) return turn->rotate(*up);
    return up;
  }
  static constexpr Timestamp kImuFresh = 1'000'000'000, kBaroFresh = 2'000'000'000;  // ns
  bool imu_fresh(Timestamp stamp) const {
    return imu_fresh_at && stamp - *imu_fresh_at <= kImuFresh;
  }
  std::optional<double> fresh_baro(Timestamp stamp) const {
    if (!baro_fresh_at || stamp - *baro_fresh_at > kBaroFresh) return std::nullopt;
    return baro_h;
  }
  /// A frontend pose that is not finite is a tracking loss, not a pose (ADR-0100).
  void check_frontend(FrontendResult& r) {
    if (r.valid && !valid_pose(r.T_odom_base)) {
      r.valid = false;
      refuse(rejected.frontend_pose, "frontend: pose not finite, taken as a tracking loss");
    }
  }

  // ---------------- IMU, gravity, barometer ----------------

  /// Up in the base frame as the platform defines it (a ground robot's base is parallel to the
  /// floor), else from the odometry's attitude: the reference for the IMU's gravity before its
  /// mounting is known.
  Eigen::Vector3d reference_up(const gtsam::Pose3& T_odom_base) const {
    if (cfg.robot.platform == Platform::Ground) return Eigen::Vector3d::UnitZ();
    return T_odom_base.rotation().matrix().transpose() * Eigen::Vector3d::UnitZ();
  }

  /// One IMU sample into the pipeline, corrected by what is known of the mounting.
  /// `track_gravity` false: a sample the gravity tracker has already had (replayed after a mounting
  /// was learned).
  void use_imu(const ImuSample& raw, bool track_gravity = true, bool accel_valid = true) {
    ImuSample m = raw;
    m.accel *= imu_sign * imu_scale;
    m.gyro *= gyro_scale;
    imu_buf.push_back(m);
    // Those no frame has reached yet are kept past that: a scan 3 s late found none of its own, and
    // the LiDAR's height went without the IMU's (ADR-0257).
    constexpr Timestamp kKeepUnused = 10'000'000'000;
    constexpr Timestamp kKeep = 3'000'000'000;  // 600 samples at 200 Hz
    while (
        imu_buf.size() > 600 && m.stamp - imu_buf.front().stamp > kKeep &&
        (imu_buf.front().stamp <= last_pose_stamp || m.stamp - imu_buf.front().stamp > kKeepUnused))
      imu_buf.pop_front();
    if (cfg.multifloor.enabled && cfg.sensors.imu.floor_changes) {
      // Without frames for that long (a sensor down) a ride's acceleration is long over.
      constexpr Timestamp kKeepSinceUpdate = 600'000'000'000;
      imu_since_update.push_back(m);
      while (m.stamp - imu_since_update.front().stamp > kKeepSinceUpdate)
        imu_since_update.pop_front();
    }
    const Eigen::Matrix3d R = ext.T_base_imu.rotation().matrix();
    if (track_gravity) {
      gravity.add(m.stamp, R * m.accel, R * m.gyro, accel_valid);
      watch_gravity(m.stamp);
    }
    // A start that moved: said once its gravity, held back until its integral had learned the
    // bias the turns show, bounds the attitude (ADR-0173).
    const bool waiting = gravity.waiting_for_turns_bias();
    if (waited_for_turns_bias && !waiting && gravity.up())
      log->log(LogLevel::Info,
               strprintf("IMU: its gravity bounds the attitude from now on: the integration has "
                         "learned the gyroscope's bias the turns show (%.3f rad/s)",
                         gravity.gyro_bias().norm()));
    waited_for_turns_bias = waiting;
    integrate_gyro(m.stamp, R * m.gyro);
    if (!track_gravity || !accel_valid || !cfg.multifloor.enabled || !cfg.sensors.imu.floor_changes)
      return;
    if (const auto up = gravity.up() ? gravity.up() : gravity.up_provisional())
      witness.add(m.stamp + witness_shift, (R * m.accel).dot(*up) - kStandardGravity);
  }
  /// At a frame: the witness's samples are stamped by the frames' clock, also where the IMU's is
  /// another (set back alone).
  void align_witness(Timestamp stamp) {
    if (!imu_arrived || !prev_imu) return;
    const Timestamp off = stamp - (*prev_imu + witness_shift);
    if (std::abs(off) <= kClocksApart || (off < 0 && imu_on_frames_clock && witness_shift == 0))
      return;
    witness_shift += off;
    witness.clear();
  }

  /// Its gravity is found in the first sample whose force is a tenth of g off it at most. A strong
  /// horizontal vibration (0.8-0.9 g) leaves none: nothing measures a ride then, and a tracking
  /// loss in a cabin was taken for no floor change, two floors merged with nothing said (re-audit
  /// FUS-05, ADR-0269).
  void watch_gravity(Timestamp stamp) {
    constexpr Timestamp kNoGravity = 5'000'000'000;
    if (gravity.started()) {
      gravity_wait = 0;
      if (std::exchange(no_gravity, false))
        log->log(LogLevel::Info, "IMU: its gravity was found, it measures floor changes again");
      return;
    }
    if (gravity_wait == 0 || stamp < gravity_wait) gravity_wait = stamp;
    if (no_gravity || accel_blind || stamp - gravity_wait < kNoGravity) return;
    no_gravity = true;
    log->log(LogLevel::Warn,
             "IMU: no gravity in its force for 5 s, which is never near 9.8 m/s^2 (a strong "
             "vibration, or its scale or unit is wrong): floor changes it would measure go "
             "unnoticed, and a tracking loss may be one. Damping the IMU, or a barometer, "
             "avoids it");
  }

  void integrate_gyro(Timestamp stamp, const Eigen::Vector3d& gyro_base) {
    if (stamp <= gyro_last) return;
    ride_heading.gyro(stamp, gyro_base.z());
    if (gyro_last != 0) {
      const double dt = std::min((stamp - gyro_last) * 1e-9, 0.1);
      const Eigen::Vector3d w = (gyro_base - gravity.gyro_bias()) * dt;
      const double angle = w.norm();
      if (angle > 0)
        gyro_q = (gyro_q * Eigen::Quaterniond(Eigen::AngleAxisd(angle, w / angle))).normalized();
    }
    gyro_last = stamp;
    constexpr Timestamp kStep = 20'000'000, kKeep = 300'000'000'000;
    if (gyro_att.empty() || stamp - gyro_att.back().first >= kStep)
      gyro_att.push_back({stamp, gyro_q});
    while (gyro_att.front().first < stamp - kKeep) gyro_att.pop_front();
  }

  /// The IMU's clock was set back: what was kept by the old one is of another time.
  void imu_clock_back(Timestamp now) {
    gyro_last = 0;
    gyro_att.clear();
    imu_buf.clear();
    imu_gaps.clear();
    saturated_stamps.clear();
    imu_watch_start = 0;
    witness.clear();
    // The vertical it had found goes on: kept by the old clock, it was settled again only once the
    // new one had caught up, and no ride was measured meanwhile (audit FUS-01).
    gravity.clock_set_back(now);
  }

  void note_preview(const ImuSample& raw) {
    if (!raw.gyro.allFinite()) return;
    switch (preview_stamps.add(raw.stamp)) {  // one corrupt stamp is not the clock's (ADR-0212)
      case StampWatch::Step::Drop:
        return;
      case StampWatch::Step::Back:
        gyro_preview.clear();
        break;
      case StampWatch::Step::Ok:
        break;
    }
    gyro_preview.push_back({raw.stamp, raw.gyro});
    constexpr Timestamp kKeep = 2'000'000'000;
    while (gyro_preview.front().first < raw.stamp - kKeep) gyro_preview.pop_front();
  }

  /// The gyroscope's turn from `from` to `from + k step` for k = 0..n, in the base frame at `from`,
  /// from its previewed rates (each held since the sample before it, as `integrate_gyro` takes
  /// them): none if they do not cover it. A ground robot's IMU whose heading is not learned: the
  /// yaw alone, as `gyro_delta`.
  std::vector<gtsam::Rot3> sweep_turns(Timestamp from, Timestamp step, int n) const {
    constexpr Timestamp kSlack = 20'000'000;  // ns: one record step
    const Timestamp to = from + step * n;
    if (gyro_preview.empty() || gyro_preview.front().first > from ||
        gyro_preview.back().first + kSlack < to)
      return {};
    const Eigen::Matrix3d R = ext.T_base_imu.rotation().matrix();
    const Eigen::Vector3d bias = gravity.gyro_bias();
    const bool yaw_only = cfg.robot.platform == Platform::Ground && !imu_learned;
    auto it = std::upper_bound(gyro_preview.begin(), gyro_preview.end(), from,
                               [](Timestamp v, const auto& e) { return v < e.first; });
    Eigen::Quaterniond q = Eigen::Quaterniond::Identity();
    Timestamp t = from;
    std::vector<gtsam::Rot3> out;
    out.reserve(static_cast<size_t>(n) + 1);
    for (int k = 0; k <= n; ++k) {
      const Timestamp target = from + step * k;
      while (t < target) {
        const bool past = it == gyro_preview.end();
        const Eigen::Vector3d& rate = past ? std::prev(it)->second : it->second;
        const Timestamp end = past ? target : std::min(it->first, target);
        const Eigen::Vector3d w = (gyro_scale * R * rate - bias) * ((end - t) * 1e-9);
        if (w.norm() > 0) q = q * Eigen::Quaterniond(Eigen::AngleAxisd(w.norm(), w.normalized()));
        t = end;
        if (!past && t >= it->first) ++it;
      }
      const gtsam::Rot3 turn(q.normalized().toRotationMatrix());
      out.push_back(yaw_only ? gtsam::Rot3::Yaw(turn.yaw()) : turn);
    }
    return out;
  }

  /// The gyroscope's record covers `from` to `to`, but for its last samples still on their way. One
  /// gone silent read as a body that had not turned (ADR-0251).
  bool gyro_covers(Timestamp from, Timestamp to) const {
    constexpr Timestamp kOnTheWay = 500'000'000;  // ns
    return !gyro_att.empty() && from != 0 && to > from && from >= gyro_att.front().first &&
           to - gyro_last <= kOnTheWay;
  }

  /// What the body turned from `from` to `to` by the gyroscope (in the body frame at `from`), when
  /// its record covers them and the IMU's mounting can be trusted for it: on a ground robot, only
  /// once its heading has been learned (a TF turned half around reverses the roll and pitch rates).
  std::optional<gtsam::Rot3> gyro_turn(Timestamp from, Timestamp to) const {
    if (!imu_trusted || (cfg.robot.platform == Platform::Ground && !imu_learned))
      return std::nullopt;
    if (!gyro_covers(from, to)) return std::nullopt;
    const auto at = [&](Timestamp t) {
      auto it = std::upper_bound(gyro_att.begin(), gyro_att.end(), t,
                                 [](Timestamp v, const auto& e) { return v < e.first; });
      return it == gyro_att.begin() ? it->second : std::prev(it)->second;
    };
    return gtsam::Rot3((at(from).conjugate() * at(to)).toRotationMatrix());
  }

  /// What the body turned between two frames by the gyroscope, interpolated between its records,
  /// when they cover both stamps (the IMU has reached `to`).
  /// A ground robot's IMU whose heading is not learned yet (ADR-0058) still measures the turn about
  /// the vertical, which that heading does not change: the yaw alone, for the LiDAR's scans (an
  /// elevator ride before the heading was learned had none, and a registration turned 21 deg in one
  /// scan as the robot backed into the cabin).
  /// `whole`: its roll and pitch too, about axes that are off by that heading.
  std::optional<gtsam::Rot3> gyro_delta(Timestamp from, Timestamp to, bool whole = false) const {
    constexpr Timestamp kSlack = 20'000'000;  // ns: one record step
    const bool heading_unknown = cfg.robot.platform == Platform::Ground && !imu_learned;
    const bool yaw_only = heading_unknown && !whole;
    if (gyro_last + kSlack < to) return std::nullopt;
    if (heading_unknown ? !imu_trusted || !gyro_covers(from, to) : !gyro_turn(from, to))
      return std::nullopt;
    const auto at = [&](Timestamp t) {
      auto it = std::upper_bound(gyro_att.begin(), gyro_att.end(), t,
                                 [](Timestamp v, const auto& e) { return v < e.first; });
      // Past the last record (kept every 20 ms): towards the attitude of the last sample, or a turn
      // of up to 20 ms is lost in every scan, and they add up (120 deg/s: 2.4 deg per scan).
      if (it == gyro_att.end()) {
        const auto& [tb, qb] = gyro_att.back();
        if (gyro_last <= tb) return Eigen::Quaterniond(qb);
        const double f =
            std::min(1.0, static_cast<double>(t - tb) / static_cast<double>(gyro_last - tb));
        return Eigen::Quaterniond(qb).slerp(f, Eigen::Quaterniond(gyro_q));
      }
      const Eigen::Quaterniond q1 = it->second, q0 = std::prev(it)->second;
      return q0.slerp(static_cast<double>(t - std::prev(it)->first) /
                          static_cast<double>(it->first - std::prev(it)->first),
                      q1);
    };
    const gtsam::Rot3 turn((at(from).conjugate() * at(to)).toRotationMatrix());
    return yaw_only ? gtsam::Rot3::Yaw(turn.yaw()) : turn;
  }

  /// rad/s: how much faster the gyroscope turns about the vertical than the LiDAR odometry, from
  /// the ends of the last minute out of confined spaces that the gyroscope's record covers (0
  /// beyond 1 deg/s: not a drift). With less than 20 s of it since the odometry's frame changed (a
  /// restart), the one measured before: the drift is the gyroscope's. Until this a restart zeroed
  /// it for up to a minute, and a 28 s ride in an elevator cabin turned by the whole of a
  /// 0.2 deg/s bias.
  double heading_drift() const {
    if (heading_obs.size() < 2 || gyro_att.empty()) return held_drift;
    const auto first = std::lower_bound(
        heading_obs.begin(), heading_obs.end(), gyro_att.front().first,
        [](const std::pair<Timestamp, gtsam::Rot3>& o, Timestamp t) { return o.first < t; });
    if (first == heading_obs.end()) return held_drift;
    const auto& [t0, R0] = *first;
    const auto& [t1, R1] = heading_obs.back();
    const double span = (t1 - t0) * 1e-9;
    if (span < 20.0) return held_drift;
    const auto turn = gyro_turn(t0, t1);
    if (!turn) return held_drift;
    // About the world's vertical, whatever the body's axes (a hand-held rig may point one up).
    const double d = gtsam::Rot3::Logmap((R0 * *turn) * R1.inverse()).z() / span;
    return std::abs(d) < M_PI / 180.0 ? d : 0.0;
  }

  /// The accelerometer's mean over 2 s against the floors the LiDAR sees, over the last minutes
  /// and at headings all round (a sloping floor reads at each heading the other way and cancels;
  /// an offset of the IMU's turns with the body and stays): what the keyframes' gravity in motion
  /// (ADR-0073) is corrected by. The calibration (accel_bias, or measured once by
  /// check_accel_bias) holds the accelerometer at rest; a hand-held IMU, within 0.2 deg of the
  /// floors on a table, read 1.5 deg off them in its bearer's hand, and that prior tilted every
  /// keyframe walked by as much: each corridor went down 2.5 cm a metre in the map (ADR-0083).
  void learn_moving_offset(const LidarScan& scan, const FrontendResult& r) {
    if (!cfg.sensors.imu.enabled || !imu_trusted || mgr.in_unobserved_transition()) return;
    if (cfg.robot.platform == Platform::Ground && !imu_learned) return;  // its tilt's direction
    if (!imu_fresh(scan.stamp)) return;  // gone silent, its last vertical is not this scan's
    if (scan.stamp - last_moving_check < 1'000'000'000 || quasi_static_up()) return;  // in motion
    last_moving_check = scan.stamp;
    const auto up = mean_up(2'000'000'000);
    if (!up) return;
    const Eigen::Matrix3d R_bl = ext.T_base_lidar.rotation().matrix();
    const auto n =
        estimate_up_from_ground_plane(scan.points, R_bl.transpose() * *up, cfg.runtime.seed, 10.0);
    if (!n) return;
    if (moving_tilt.add(up->normalized() - R_bl * *n, r.T_odom_base.rotation().yaw()) &&
        debug_channel("IMU"))
      log->log(LogLevel::Debug,
               strprintf("IMU: in motion %.2f deg off the floors",
                         std::asin(std::min(1.0, moving_tilt.offset().norm())) * 180.0 / M_PI));
  }

  /// The accelerometer's offset, measured against the floors (ADR-0072): once a second, up by the
  /// IMU against the normal of the floor below the LiDAR, both in the base frame (not in a cabin
  /// the IMU measures a ride in: its accelerations are the ride's). An
  /// offset of the accelerometer is fixed in the body and shows at every heading; a sloping floor
  /// is fixed in the world and turns with the heading, so over headings all round its median is
  /// the offset. Said once in the log, with the `imu.accel_bias` it asks for, and with `accel_bias:
  /// auto` applied from then on (ADR-0074).
  void check_accel_bias(Timestamp stamp, const std::vector<Eigen::Vector3f>& points,
                        const gtsam::Pose3& T_base_sensor, const FrontendResult& r) {
    constexpr double kMaxTiltDeg = 10.0;
    if (tilt_reported || !cfg.sensors.imu.enabled || !imu_trusted || mgr.in_unobserved_transition())
      return;
    if (cfg.robot.platform == Platform::Ground && !imu_learned) return;  // its tilt's direction
    if (!gravity.up() || imu_buf.empty() || !imu_fresh(stamp)) return;
    if (stamp - last_tilt_check < 1'000'000'000) return;
    last_tilt_check = stamp;
    // The accelerometer itself, its mean over the last 2 s (the gait's accelerations average out
    // there): the gravity tracker's up turns the offset round with the gyroscope at each turn and
    // the accelerometer brings it back only over its time constant.
    const auto up = mean_up(2'000'000'000);
    if (!up) return;
    const Eigen::Matrix3d R_bl = T_base_sensor.rotation().matrix();
    const auto n = estimate_up_from_ground_plane(points, R_bl.transpose() * *up, cfg.runtime.seed,
                                                 kMaxTiltDeg);
    if (!n) return;
    const Eigen::Vector3d d = up->normalized() - R_bl * *n;
    tilt_samples.push_back({d.x(), d.y(), r.T_odom_base.rotation().yaw()});
    Eigen::Vector3d by_gyro = Eigen::Vector3d::Zero(), by_odometry = Eigen::Vector3d::Zero();
    if (tilt_look)
      if (const auto turn = gyro_turn(tilt_look->first, stamp)) {
        by_gyro = gtsam::Rot3::Logmap(*turn);
        by_odometry = gtsam::Rot3::Logmap(tilt_look->second.between(r.T_odom_base.rotation()));
      }
    tilt_look = {stamp, r.T_odom_base.rotation()};
    mounting_tilt.add(d, r.T_odom_base.rotation().yaw(), by_gyro, by_odometry);
    const bool may_apply = cfg.sensors.imu.accel_bias_auto && !cfg.sensors.imu.accel_bias;
    if (may_apply && !tilt_remounted)
      if (const auto b = mounting_tilt.tilt()) {
        turn_mounting_by(*b);
        return;
      }
    judge_accel_bias(60);  // a minute on floors
  }

  /// What the looks of check_accel_bias say of the accelerometer's offset, once there are
  /// `min_samples` of them: at the end of a session fewer will do, for it is then or never.
  void judge_accel_bias(size_t min_samples) {
    if (tilt_reported || !cfg.sensors.imu.enabled || !imu_trusted ||
        tilt_samples.size() < min_samples)
      return;
    // Headings all round, over which the ground's slope cancels.
    const auto fit = fit_tilt(tilt_samples);
    if (!fit || fit->weight < 0.75 * static_cast<double>(tilt_samples.size())) return;
    const auto median = [&](double TiltLook::*m) {
      std::vector<double> v;
      v.reserve(tilt_samples.size());
      for (const auto& t : tilt_samples) v.push_back(t.*m);
      const auto mid = v.begin() + static_cast<std::ptrdiff_t>(v.size() / 2);
      std::nth_element(v.begin(), mid, v.end());
      return *mid;
    };
    const Eigen::Vector3d d_med(median(&TiltLook::dx), median(&TiltLook::dy), 0.0);
    const double deg = std::asin(std::min(1.0, d_med.norm())) * 180.0 / M_PI;
    tilt_reported = true;
    // The specific force that makes that tilt, back in the IMU's own frame and units.
    const Eigen::Vector3d add = imu_sign / imu_scale *
                                ext.T_base_imu.rotation().matrix().transpose() *
                                (kStandardGravity * d_med);
    const Eigen::Vector3d b = accel_bias.value_or(Eigen::Vector3d::Zero()) + add;
    constexpr double kNoticeDeg = 0.5;  // a floor's own unevenness and the fits' noise
    if (deg < kNoticeDeg) {
      log->log(LogLevel::Info,
               strprintf("IMU: its gravity agrees with the floors the %s sees (%.2f deg, %zu "
                         "looks at all headings)",
                         eye(), deg, tilt_samples.size()));
      return;
    }
    // `accel_bias: auto`: applied from now on. A sloping floor cannot read like this (over headings
    // all round it cancels); a LiDAR mounted off its TF does, and then levelling the IMU on the
    // LiDAR's floors is still what keeps them level in the map. Beyond 3 deg it is no
    // accelerometer's offset (a BMI270's is 1.7): a TF to fix, only said (ADR-0074).
    constexpr double kMaxAutoDeg = 3.0;
    if (cfg.sensors.imu.accel_bias_auto && !cfg.sensors.imu.accel_bias && deg <= kMaxAutoDeg) {
      accel_bias = b;
      // What is already held moves with it: the samples of the last seconds (the mean up of a
      // keyframe) and the tracker's up, which would otherwise take three time constants.
      const Eigen::Vector3d step = imu_sign * imu_scale * add;
      for (auto& m : imu_buf) m.accel -= step;
      gravity.shift_up(-d_med);
      moving_tilt.reset();  // measured against the accelerometer before the shift
      // What was mapped before, only by an offset beyond the looks' own scatter: a sensor carried
      // in the hand scatters 2 to 5 deg, and levelling recorded walks by the 0.7 deg read over them
      // put the way back to a floor up to 2 m off it.
      if (d_med.norm() > 2.0 * fit->sigma) relevel_mapped(levelling(d_med));
      log->log(LogLevel::Warn,
               strprintf("IMU: its gravity is %.1f deg from the floors the %s sees (median of "
                         "%zu looks at all headings): levelled on them, applied from now on "
                         "(accel_bias: auto). %s; to have it from the start, set imu.accel_bias: "
                         "[%.3f, %.3f, %.3f] (ADR-0074)",
                         deg, eye(), tilt_samples.size(), cause(deg).c_str(), b.x(), b.y(), b.z()));
      return;
    }
    // Over that, and the turns lean to the same side: its mounting, though not over the 3 deg by
    // the margin that a single corner asks for (ADR-0233).
    if (cfg.sensors.imu.accel_bias_auto && !cfg.sensors.imu.accel_bias && !tilt_remounted &&
        d_med.norm() < 0.5 && mounting_tilt.turns_show(d_med)) {
      tilt_reported = false;  // what is left is measured again
      turn_mounting_by(d_med);
      return;
    }
    log->log(LogLevel::Warn,
             strprintf("IMU: its gravity is %.1f deg from the floors the %s sees (median of %zu "
                       "looks at all headings): every metre travelled climbs %.0f mm. %s; if the "
                       "floors are level and the TFs right, set imu.accel_bias: [%.3f, %.3f, %.3f] "
                       "(ADR-0072)",
                       deg, eye(), tilt_samples.size(), 1000.0 * std::tan(deg * M_PI / 180.0),
                       cause(deg).c_str(), b.x(), b.y(), b.z()));
  }

  /// The turn that brings an up with the horizontal components `d` back to the vertical.
  static gtsam::Rot3 levelling(const Eigen::Vector3d& d) {
    if (d.head<2>().norm() < 1e-9) return {};
    return gtsam::Rot3::AxisAngle(gtsam::Unit3(d.y(), -d.x(), 0.0),
                                  std::asin(std::min(1.0, d.head<2>().norm())));
  }

  /// What was mapped before the IMU's vertical was found `turn` off is levelled as what comes after
  /// it: its keyframes' verticals, turned by that, hold them (ADR-0274). Corrected from then on
  /// only, a camera or an accelerometer 2 deg off left the first floor mapped tilted, and the floor
  /// reached from its far end 1.3 to 2.9 m out of place.
  void relevel_mapped(const gtsam::Rot3& turn) {
    if (frozen || !modes.gravity_priors || uncorrected_ups.empty()) return;
    for (auto& u : uncorrected_ups) u.up = turn.rotate(u.up);
    backend.relevel(loaded_kf_end, turn, uncorrected_ups);
    frame_up = up_in_odometry(turn);
    uncorrected_ups.clear();
    // The floors reached so far, placed again from where each was left, now that the floor left is
    // level, by what the odometry travelled in between.
    std::set<FloorId> seen;
    for (const auto& t : transitions) {
      seen.insert(t.from);
      if (!seen.insert(t.to).second || !t.relative || t.kf_before < loaded_kf_end) continue;
      place_from_floor_left(t);
    }
    ++rides_turned;  // the floors' placement is to be told again
  }
  std::vector<FloorGraph::Up> uncorrected_ups;
  std::optional<Eigen::Vector3d> frame_up;  ///< of the odometry's frame, still to be levelled by it

  /// The corrected vertical in the odometry's frame: the mean over the session's last keyframes,
  /// as the attitude of a moving body is right on average only. As many as its local map is made
  /// of: a LiDAR's sees all round it, a camera's what is ahead. Not the IMU's own tilt: a LiDAR's
  /// odometry leans by less. Without enough of them, that tilt (`turn`).
  std::optional<Eigen::Vector3d> up_in_odometry(const gtsam::Rot3& turn) const {
    const int most = modes.odometry == OdometrySource::Camera ? 10 : 20;
    constexpr int kLeast = 5;
    if (!last_pose) return std::nullopt;
    std::map<KeyframeId, Eigen::Vector3d> moving;
    for (const auto& u : uncorrected_ups) moving[u.id] = u.up;
    Eigen::Vector3d sum = Eigen::Vector3d::Zero();
    int n = 0;
    for (auto k = kfs.rbegin(); k != kfs.rend() && n < most && k->session == session; ++k) {
      const auto it = moving.find(k->id);
      const auto up = it != moving.end() ? it->second : backend.keyframe(k->id).up_body;
      if (up) sum += k->T_odom_base.rotation() * up->normalized(), ++n;
    }
    const gtsam::Rot3& now = last_pose->rotation();
    if (n < kLeast) return now * turn.rotate(now.unrotate(Eigen::Vector3d::UnitZ()));
    return sum.normalized();
  }

  /// The odometry's frame levelled too, turned about the body with its local map (ADR-0279). Left
  /// tilted, the attitude was pulled to the new vertical against a map of the old one, and what the
  /// two disagreed in came out as motion: 0.5 m down in the 4 m before an elevator, a camera 5 deg
  /// off its IMU. Lost, in a cabin or without a place yet, it waits.
  void level_frame() {
    if (!odom_fe || !last_pose || !last_kf || lost_since != 0 || pending.active || planar() ||
        unplaced_sessions.count(session) || mgr.in_unobserved_transition())
      return;
    if (!frame_up) return;
    // A stair or ramp under way is levelled from its foot: the height it has made so far is, in
    // part or whole, the lean's, and measured on from the body it opened a floor that is not there.
    const gtsam::Rot3 A = levelling(*frame_up);
    const gtsam::Point3 about = mgr.in_observed_transition() && tr_frame
                                    ? tr_frame->start.translation()
                                    : last_pose->translation();
    const gtsam::Pose3 M(A, about - A * about);
    mgr.odometry_levelled();
    frame_up.reset();
    odom_fe->moved(M);
    backend.odometry_moved(session, M);
    for (auto& k : kfs)
      if (k.session == session) k.T_odom_base = M * k.T_odom_base;
    const auto move = [&](std::optional<gtsam::Pose3>& T) {
      if (T) T = M * *T;
    };
    for (auto* T : {&last_pose, &last_kf_pose, &pending.blind_at, &open_tr.blind_at}) move(*T);
    for (auto* f : {&tr_frame, &open_tr.frame, &floor_frame, &pending.floor_frame})
      if (*f) (*f)->moved(M);
    if (last_good) last_good->second = M * last_good->second;
    if (change_to_walls) change_to_walls->last = M * change_to_walls->last;
    for (auto* poses : {&scan_poses, &frame_poses})
      for (auto& [t, T] : *poses) T = M * T;
    for (auto& [t, H] : heading_obs) H = M.rotation() * H;
    if (imu_mount) imu_mount->new_frame();
    frame_lean.restart();
    floor_slope.restart();
    last_fe_stamp = 0;
    vel_stamp = 0;
    if (debug_channel("IMU"))
      log->log(LogLevel::Debug, strprintf("the odometry's frame is levelled by %.1f deg",
                                          gtsam::Rot3::Logmap(M.rotation()).norm() * 180.0 / M_PI));
  }

  /// The floor reached by `t` placed from where its graph has the keyframe it was left from, by
  /// what the odometry travelled in between.
  void place_from_floor_left(const TransitionRecord& t) {
    if (!t.relative || backend.floor_of(t.kf_before) != t.from ||
        backend.floor_of(t.kf_after) != t.to)
      return;
    const auto placed_at = [&](KeyframeId id, FloorId f) {
      const gtsam::Pose3 T = backend.floor(f).pose(id);
      const auto R = T.rotation().matrix();
      return placed_origin(f) * Pose4(heading_of(R), T.translation());
    };
    const auto& r = *t.relative;
    const Pose4 X = placed_at(t.kf_before, t.from) *
                    Pose4(r[0], Eigen::Vector3d(r[1], r[2], r[3])) *
                    placed_at(t.kf_after, t.to).inverse();
    const auto it = floor_turned.find(t.to);
    floor_turned[t.to] = it == floor_turned.end() ? X : X * it->second;
  }

  /// The IMU stands tilted on the base: `d`, the horizontal components its up has on a level floor.
  /// Its mounting is turned by that, the gyroscope's with it, and what is left is measured again
  /// (ADR-0233).
  void turn_mounting_by(const Eigen::Vector3d& d) {
    // About the horizontal axis that brings that up back to the vertical.
    const double angle = std::asin(std::min(1.0, d.head<2>().norm()));
    const gtsam::Rot3 turn = levelling(d);
    const gtsam::Rot3 R = turn * ext.T_base_imu.rotation();
    const gtsam::Vector3 rpy = R.rpy() * 180.0 / M_PI;
    log->log(
        LogLevel::Warn,
        strprintf(
            "IMU: it stands %.1f deg tilted from its TF (its gravity against the floors "
            "at %zu looks, and its gyroscope at the turns): its mounting is corrected "
            "from now on, and what was mapped before is levelled with it. Correct the TF from the "
            "base to the IMU to roll %.2f, pitch %.2f, yaw %.2f deg (or the %s's, if "
            "that is the one off) and map again (ADR-0233)",
            angle * 180.0 / M_PI, tilt_samples.size(), rpy.x(), rpy.y(), rpy.z(), eye()));
    remount(R, imu_sign, imu_scale);
    relevel_mapped(turn);
    tilt_remounted = true;
    tilt_samples.clear();
    mounting_tilt.reset();
    tilt_look.reset();
  }

  /// The calibration in use, as `calibration.yaml` of the map (audit FUS-12: the map kept neither
  /// the extrinsics used nor what was learned of the IMU): each sensor's TF as the run used it
  /// (x, y, z in m; roll, pitch, yaw in deg), and for the IMU where its mounting came from, the
  /// accelerometer's sign, scale and offset applied, the gyroscope's bias and the turns' view.
  std::string calibration_yaml() const {
    const auto pose = [](const gtsam::Pose3& T) {
      const gtsam::Vector3 rpy = T.rotation().rpy() * 180.0 / M_PI;
      return strprintf("{xyz: [%.4f, %.4f, %.4f], rpy_deg: [%.3f, %.3f, %.3f]}", T.x(), T.y(),
                       T.z(), rpy.x(), rpy.y(), rpy.z());
    };
    std::string y = "# The calibration this run used, as it ended (written by StrataSLAM).\n";
    y += "extrinsics:\n";
    if (cfg.sensors.camera.enabled) y += "  base_camera: " + pose(ext.T_base_camera) + "\n";
    if (cfg.sensors.camera.enabled && !ext.T_base_extra_cameras.empty()) {
      y += "  base_extra_cameras:\n";
      for (const auto& T : ext.T_base_extra_cameras) y += "    - " + pose(T) + "\n";
    }
    if (cfg.sensors.lidar.enabled) y += "  base_lidar: " + pose(ext.T_base_lidar) + "\n";
    if (!cfg.sensors.imu.enabled) return y;
    y += "  base_imu: " + pose(ext.T_base_imu) + "\n";
    y += "imu:\n";
    y += strprintf("  mounting: %s\n", imu_learned   ? "learned"
                                       : imu_trusted ? "tf"
                                                     : "not trusted");
    y += strprintf("  accel_sign: %.0f\n  accel_scale: %.5f\n", imu_sign, imu_scale);
    const Eigen::Vector3d b = accel_bias.value_or(Eigen::Vector3d::Zero());
    y += strprintf("  accel_bias: [%.4f, %.4f, %.4f]\n", b.x(), b.y(), b.z());
    y += strprintf("  gyro_scale: %.5f\n", gyro_scale);
    const Eigen::Vector3d g = gravity.gyro_bias();
    y += strprintf("  gyro_bias_base: [%.5f, %.5f, %.5f]\n", g.x(), g.y(), g.z());
    if (turns_off_deg) y += strprintf("  turns_from_tf_deg: %.2f\n", *turns_off_deg);
    if (const auto d = vertical_noise.density(); d)
      y += strprintf("  vertical_noise_density: %.4f\n", *d);
    return y;
  }

  /// The sensors mounted elsewhere than when a map was made (its `calibration.yaml`), in words;
  /// empty when they agree within what a re-measured mounting differs by. Two TFs for one sensor
  /// tilt or shift the new part of the map against the old one, and nothing said it (audit FUS-15).
  std::string mounting_changed(const std::string& calibration) const {
    constexpr double kShift = 0.05, kTurnDeg = 1.0;
    std::string said;
    try {
      const YAML::Node e = YAML::Load(calibration)["extrinsics"];
      if (!e) return {};
      const auto compare = [&](const char* key, const char* name, const gtsam::Pose3& now) {
        const YAML::Node n = e[key];
        if (!n || !n["xyz"] || !n["rpy_deg"]) return;
        const auto t = n["xyz"].as<std::vector<double>>(),
                   a = n["rpy_deg"].as<std::vector<double>>();
        if (t.size() != 3 || a.size() != 3) return;
        const gtsam::Pose3 then(
            gtsam::Rot3::RzRyRx(a[0] * M_PI / 180.0, a[1] * M_PI / 180.0, a[2] * M_PI / 180.0),
            gtsam::Point3(t[0], t[1], t[2]));
        const gtsam::Pose3 d = then.between(now);
        const double shift = (then.translation() - now.translation()).norm(),
                     turn = d.rotation().axisAngle().second * 180.0 / M_PI;
        if (shift <= kShift && std::abs(turn) <= kTurnDeg) return;
        said += strprintf("%sthe %s %.2f m and %.1f deg", said.empty() ? "" : ", ", name, shift,
                          std::abs(turn));
      };
      if (cfg.sensors.lidar.enabled) compare("base_lidar", "LiDAR", ext.T_base_lidar);
      if (cfg.sensors.camera.enabled) compare("base_camera", "camera", ext.T_base_camera);
    } catch (const YAML::Exception&) {
      return {};  // a file edited by hand: no comparison
    }
    if (said.empty()) return {};
    return "the map was made with the sensors mounted elsewhere (" + said +
           " from this run's TF): if they were not moved, one of the two TFs is wrong and the new "
           "part will not match the old one";
  }

  /// The sensor whose odometry the IMU is compared with, for the messages.
  const char* eye() const { return modes.odometry == OdometrySource::Camera ? "camera" : "LiDAR"; }

  /// What makes the IMU's gravity `deg` off the LiDAR's floors over headings all round: the turns
  /// tell a TF's error, which turns the gyroscope against the LiDAR's odometry too, from the
  /// accelerometer's offset, which does not. A LiDAR 2 deg off its TF was blamed on the
  /// accelerometer, and the TF never checked (audit, VERIFY 1.5).
  std::string cause(double deg) const {
    if (turns_off_deg && *turns_off_deg >= std::max(1.0, 0.3 * deg))
      return strprintf(
          "The turns put the IMU %.1f deg from the %s too: a TF is off (the "
          "%s's or the IMU's), not the accelerometer; check them",
          *turns_off_deg, eye(), eye());
    if (turns_off_deg)
      return strprintf(
          "The turns put the IMU within %.1f deg of the %s: an accelerometer "
          "offset, more likely than a TF",
          *turns_off_deg, eye());
    return strprintf("An accelerometer offset or a TF off (the %s's or the IMU's) does that",
                     eye());
  }

  /// The wheels between two scans: the gyroscope's rate while they stand still is its error.
  void note_still(const std::optional<OdomMeasurement>& odom) {
    if (odom && still_from && odom->stamp > still_from->stamp) {
      const double dt = (odom->stamp - still_from->stamp) * 1e-9;
      const gtsam::Pose3 moved = still_from->pose.between(odom->pose);
      if (moved.translation().norm() <= tuning.lidar.still_speed * dt &&
          gtsam::Rot3::Logmap(moved.rotation()).norm() <= tuning.lidar.still_turn * dt)
        ride_heading.still(still_from->stamp, odom->stamp);
    }
    still_from = odom;
  }

  void observe_heading(Timestamp stamp, const gtsam::Rot3& R) {
    constexpr Timestamp kKeep = 60'000'000'000;  // ns
    heading_obs.emplace_back(stamp, R);
    while (heading_obs.front().first < stamp - kKeep) heading_obs.pop_front();
  }

  /// After the first second: does gravity, through the TF, point up? On a ground robot it must; if
  /// it does not, the TF or the driver's sign convention is wrong and the IMU waits until its
  /// mounting is learned from the motion.
  void check_imu_against_tf() {
    const auto& recent = imu_mount->recent();
    if (recent.size() < 10 || (recent.back().stamp - recent.front().stamp) * 1e-9 < 1.0) return;
    imu_checked = true;
    const Eigen::Vector3d g = ext.T_base_imu.rotation().matrix() * imu_mount->mean_accel();
    const double angle = std::acos(std::clamp(g.normalized().z(), -1.0, 1.0)) * 180.0 / M_PI;
    imu_trusted = cfg.robot.platform != Platform::Ground || angle < 30.0;
    if (!imu_trusted) {
      log->log(LogLevel::Warn, strprintf("IMU: gravity is %.0f deg away from up by the TF (the TF "
                                         "or the driver's sign convention is "
                                         "wrong); not used until its mounting is learned from the "
                                         "motion (the robot must turn)",
                                         angle));
      return;
    }
    constexpr double kMoved = 0.05;  // m, in that second
    if (cfg.robot.platform == Platform::Ground && last_pose &&
        last_pose->translation().norm() > kMoved)
      gravity.set_moved();
    for (const auto& m : recent) use_imu(m);
  }

  /// The odometry's covariance after a tracked frame, before `last_pose` is this one's (ADR-0197).
  /// `f` is what the frontend was given. A tilt whose direction is not known (`up_tilt_only`)
  /// holds the attitude within the bound and the two tilts, the IMU's and the odometry's, as if
  /// they were opposite.
  void follow_uncertainty(const FrontendResult& r, Timestamp stamp, const SensorFrame& f) {
    // Weakly observed is not unobserved: a robot parked in a corridor is seen to stand.
    const bool carried = r.quality.translation_facing < tuning.lidar.min_facing_points ||
                         r.quality.rotation_facing < tuning.lidar.min_facing_points;
    if (last_pose)
      uncertainty.moved(*last_pose, r.T_odom_base, r.quality.state, r.unobserved,
                        carried ? (stamp - last_pose_stamp) * 1e-9 : 0.0);
    if (planar()) {
      uncertainty.hold_height(tuning.backend.plane_sigma);
      uncertainty.hold_attitude(tuning.backend.plane_attitude_sigma);
    } else if (f.up_base) {
      const double tilt =
          f.up_tilt_only ? std::acos(std::clamp(f.up_base->normalized().z(), -1.0, 1.0)) : 0.0;
      uncertainty.hold_attitude(modes.lidar_max_tilt_deg * M_PI / 180.0 + 2.0 * tilt);
    }
    if (!mgr.in_unobserved_transition())
      unseen_ride_since = 0;
    else if (unseen_ride_since == 0)
      unseen_ride_since = stamp;
  }

  /// The base's velocity and rate by the odometry, kept over its last second (base_acceleration).
  /// A ground or flying robot's own acceleration goes to the gravity tracker: w x v of its mean
  /// rate and velocity over the last five frames, and the change of its speed (velocity_change); a
  /// sustained turn is taken out of the specific force (ADR-0089), and while the base accelerates
  /// the accelerometer is held back (ADR-0166). Means of the same frames: the gyroscope's rate of
  /// the moment, times a velocity that lags it, was noise.
  /// Taken out only while the IMU's mounting can be trusted for it: on a ground robot once its
  /// heading on the base has been learned (a TF turned half around reads the turn's acceleration
  /// the other way, and taking it out would double it); until then a fast turn only holds the
  /// accelerometer back (on the synthetic car, 9 s of turning before the heading was learned left a
  /// 2 deg lean, a minute to fade). A multirotor tilts into every acceleration, its accelerometer
  /// along its own z (ADR-0183). Not for a hand-held sensor: on hand-held rigs every way of taking
  /// its turns out or holding the accelerometer back moved the results both ways and opened a false
  /// level, with no gain in all.
  void track_motion(const FrontendResult& r, Timestamp stamp) {
    const double dt = (stamp - vel_stamp) * 1e-9;
    if (vel_stamp == 0 || dt <= 1e-3 || dt > 0.5) {
      vel_recent.clear();
    } else {
      vel_recent.push_back(
          {stamp, gtsam::Rot3::Logmap(r.delta.rotation()) / dt, r.delta.translation() / dt});
      constexpr Timestamp kKeep = 1'000'000'000;  // ns
      while (vel_recent.size() > 2 && stamp - vel_recent.front().stamp > kKeep)
        vel_recent.pop_front();
      constexpr double kWalking = 0.3;  // m/s, over that second
      Eigen::Vector3d v_mean = Eigen::Vector3d::Zero();
      for (const auto& k : vel_recent) v_mean += k.v / static_cast<double>(vel_recent.size());
      if (r.confined) unseen_at = stamp;
      check_witness(stamp, r.T_odom_base.z());
      const bool seen = modes.odometry == OdometrySource::Lidar
                            ? !r.confined
                            : v_mean.head<2>().norm() > kWalking;
      if (seen) {
        if (on_floor_at != 0 && (stamp - on_floor_at) * 1e-9 >= tuning.min_floor_change_s)
          stand = {on_floor_at, stamp - HeightWitness::kAfter};
        on_floor_at = stamp;
        floor_frame = TransitionFrame{gtsam::Pose3(), r.T_odom_base};
      }
      if (cfg.robot.platform != Platform::Handheld) {
        Eigen::Vector3d w = Eigen::Vector3d::Zero(), v = Eigen::Vector3d::Zero();
        const size_t n = std::min<size_t>(5, vel_recent.size());
        for (auto it = vel_recent.end() - static_cast<std::ptrdiff_t>(n); it != vel_recent.end();
             ++it) {
          w += it->w;
          v += it->v;
        }
        Eigen::Vector3d a = (w / n).cross(v / n);
        if (const auto dv = velocity_change()) a += *dv;
        // A ground robot's IMU heading is unknown until learned; a flying one's is the TF's.
        gravity.set_turn_acceleration(
            stamp, a, imu_trusted && (cfg.robot.platform != Platform::Ground || imu_learned));
      }
    }
    vel_stamp = stamp;
  }

  /// The change of the base's velocity by the odometry (base frame, m/s^2), over its last second
  /// of frames: the mean of the newer half against the older's. None with fewer than six frames or
  /// after a loss.
  std::optional<Eigen::Vector3d> velocity_change() const {
    if (vel_recent.size() < 6) return std::nullopt;
    const size_t h = vel_recent.size() / 2;
    Eigen::Vector3d v_old = Eigen::Vector3d::Zero(), v_new = Eigen::Vector3d::Zero();
    double t_old = 0, t_new = 0;
    const Timestamp t0 = vel_recent.front().stamp;
    for (size_t i = 0; i < h; ++i) {
      const auto& o = vel_recent[i];
      const auto& n = vel_recent[vel_recent.size() - h + i];
      v_old += o.v;
      v_new += n.v;
      t_old += (o.stamp - t0) * 1e-9;
      t_new += (n.stamp - t0) * 1e-9;
    }
    const double span = (t_new - t_old) / static_cast<double>(h);
    if (span < 0.2) return std::nullopt;
    return Eigen::Vector3d((v_new - v_old) / static_cast<double>(h) / span);
  }

  /// The base's own acceleration by the odometry (base frame, m/s^2, gravity excluded): the change
  /// of its velocity plus w x v of its mean rate and velocity over the same second.
  std::optional<Eigen::Vector3d> base_acceleration() const {
    const auto dv = velocity_change();
    if (!dv) return std::nullopt;
    Eigen::Vector3d w = Eigen::Vector3d::Zero(), v = Eigen::Vector3d::Zero();
    for (const auto& b : vel_recent) {
      w += b.w;
      v += b.v;
    }
    const double n = static_cast<double>(vel_recent.size());
    return Eigen::Vector3d(*dv + (w / n).cross(v / n));
  }

  /// gravity_prior_allowed by the odometry's acceleration of the base. A hand-held rig's priors are
  /// not held back: on Elevator-VIGS that dropped the priors that kept two runs level (Office3
  /// 0.84 -> 1.36 m, Station2 0.25 -> 0.47 m; ADR-0166).
  bool base_still_for(double sigma_rad) const {
    return gravity_prior_allowed(cfg.robot.platform, base_acceleration(), sigma_rad);
  }

  /// The odometry turned the base between the last valid pose and this one: summed over about a
  /// second (where the rotation stands out of the per-frame noise and a small time offset between
  /// the sensors does not matter) and paired with the gyroscope for the IMU mounting. Over the same
  /// windows the base's acceleration, dv/dt + w x v in the base frame, is paired with the
  /// accelerometer for the heading of the IMU, which the turns of a ground robot do not show.
  void learn_imu_mounting(const FrontendResult& r, Timestamp stamp) {
    if (!imu_mount || imu_learned) return;
    constexpr Timestamp kWindow = 1'000'000'000;  // ns
    const Eigen::Vector3d up =
        r.T_odom_base.rotation().matrix().transpose() * Eigen::Vector3d::UnitZ();
    if (!last_fe_stamp) {
      turn_start = stamp;
      turn_sum.setZero();
      win_v0.reset();
      last_v.reset();
      recent_v.clear();
      win_w_x_v.setZero();
      win_up.setZero();
    } else {
      const Eigen::Vector3d rotvec = gtsam::Rot3::Logmap(r.delta.rotation());
      turn_sum += rotvec;
      const double dt = (stamp - last_fe_stamp) * 1e-9;
      if (dt > 1e-3) {
        const Eigen::Vector3d v = r.delta.translation() / dt;
        // The velocity at a window's edges is a mean over the last half second or so: one frame's
        // registration jitter, differentiated, would bury the robot's own acceleration.
        recent_v.push_back(v);
        if (recent_v.size() > 5) recent_v.pop_front();
        Eigen::Vector3d v_mean = Eigen::Vector3d::Zero();
        for (const auto& x : recent_v) v_mean += x;
        v_mean /= static_cast<double>(recent_v.size());
        if (!win_v0) win_v0 = last_v ? *last_v : v_mean;
        win_w_x_v += rotvec.cross(v);  // (w dt) x v
        win_up += up * dt;
        last_v = v_mean;
      }
    }
    last_fe_stamp = stamp;
    if (stamp - turn_start < kWindow) return;
    imu_mount->add_base_rotation(turn_start, stamp, turn_sum, reference_up(r.T_odom_base));
    if (win_v0 && last_v) {
      const double window_s = (stamp - turn_start) * 1e-9;
      imu_mount->add_base_motion(turn_start, stamp, (*last_v - *win_v0 + win_w_x_v) / window_s,
                                 win_up.normalized(),
                                 r.T_odom_base.rotation().yaw() - 0.5 * turn_sum.z());
    }
    turn_start = stamp;
    turn_sum.setZero();
    win_v0 = last_v;
    win_w_x_v.setZero();
    win_up.setZero();
    const auto e = imu_mount->estimate();
    if (!e) return;
    turns_off_deg = e->turns_deg;
    // The gyroscope's bias the turns show, against the one the integration takes off (set only by a
    // start at rest): what is left turns up as a tilt of the map, and a mounting "confirmed" by
    // the turns says nothing of it (audit CIERRE-12: 0.02 rad/s left, a false floor at +1.96 m
    // under "mounting confirmed"; 0.01 rad/s passed). Said once; nothing it does changes. A bias is
    // there between the turns too: one the turns alone show is their own error (ADR-0205).
    constexpr double kBiasLeft = 0.005;  // rad/s; the turns resolve it to about 0.002
    const double bias_left = e->bias_left(gravity.gyro_bias());
    const bool bias_unsubtracted = bias_left > kBiasLeft;
    gravity.set_turns_bias(e->R_base_imu.matrix() * e->gyro_bias);
    if (bias_unsubtracted && !gyro_bias_said) {
      gyro_bias_said = true;
      log->log(LogLevel::Warn,
               strprintf("IMU: the turns show a gyroscope bias of %.3f rad/s that the integration "
                         "does not take off (it is measured only at a start at rest): it tilts "
                         "the map and can draw false floors. Start at rest for a second, or "
                         "calibrate the gyroscope",
                         bias_left));
    }
    if (debug_channel("IMU"))
      log->log(LogLevel::Debug,
               strprintf("IMU mounting: %.0f deg turned, %.1f deg from the TF by the turns "
                         "(unexplained %.3f, by the TF %.3f), gyro bias %.4f rad/s, motion energy "
                         "%.2f, explained %.2f, heading %.1f deg (unexplained %.3f, by the TF "
                         "%.3f)",
                         e->turned_deg, e->turns_deg, e->residual, e->residual_tf,
                         e->gyro_bias.norm(), e->motion_energy, e->explained, e->yaw_deg,
                         e->heading_residual, e->heading_residual_tf));
    // Compared with the mounting in use (the TF's, or one learned before the heading was seen). A
    // rotation the turns alone give replaces it only if the TF leaves clearly more of them
    // unexplained (ADR-0102): on a recorded run an IMU whose factory TF was right learned 10 deg
    // from the turns, then 48.5 deg with the heading, and the map got two false levels.
    const bool heading_moved =
        e->yaw_observed && std::abs(e->yaw_deg) >= 20.0 && !e->heading_tf_fits();
    const bool wrong =
        (gtsam::Rot3::Logmap(ext.T_base_imu.rotation().between(e->R_base_imu)).norm() * 180.0 /
                 M_PI >
             10.0 &&
         (heading_moved || !e->tf_fits())) ||
        e->accel_sign != imu_sign || std::abs(e->accel_scale / imu_scale - 1.0) > 0.03;
    if (!e->yaw_observed && imu_trusted && !wrong)
      return;  // agrees so far: learning goes on until the accelerations show the heading
    imu_learned = e->yaw_observed;
    const bool stamps_off = e->yaw_observed && e->stamps_off();
    if (stamps_off)
      log->log(LogLevel::Warn,
               strprintf("IMU: it does not follow the body's motion (it leaves %.0f%% of the turns "
                         "unexplained, and %.0f%% of the accelerations at any heading): its stamps "
                         "may be late or early (sensors.imu.time_offset)",
                         100.0 * e->residual, 100.0 * e->heading_residual));
    if (imu_trusted && !wrong) {
      // Confirmed only when it is the TF within what the turns resolve; a few degrees off, which
      // they do not rule out either, tilt the map (audit FUS-01: a TF 5 deg off read 2.5 deg off
      // and was "confirmed", and S06 got a false floor; a TF 3 deg off read 1.5 deg, clean runs at
      // most 0.5 deg), so they are said.
      constexpr double kConfirmDeg = 1.0;
      if (e->tf_error_deg <= kConfirmDeg && bias_unsubtracted)
        log->log(LogLevel::Info,
                 strprintf("IMU: mounting agrees with the TF (%.1f deg, %.0f deg of turning), but "
                           "the gyroscope's bias above is left in",
                           e->tf_error_deg, e->turned_deg));
      else if (e->tf_error_deg <= kConfirmDeg)
        log->log(LogLevel::Info,
                 strprintf("IMU: mounting confirmed by the motion (%.1f deg from the TF, %.0f deg "
                           "of turning)%s",
                           e->tf_error_deg, e->turned_deg,
                           std::abs(e->yaw_deg) < 5.0 || !e->yaw_observed || stamps_off
                               ? ""
                               : strprintf(", but for its heading, which reads %.0f deg off: under "
                                           "%.0f deg the motion does not tell it",
                                           e->yaw_deg, ImuMount::kHeadingResolutionDeg)
                                     .c_str()));
      else
        log->log(
            LogLevel::Warn,
            strprintf("IMU: the motion puts its mounting %.1f deg from the TF (%.0f deg of "
                      "turning; unexplained by the TF %.0f%% of the turns, by the motion's "
                      "%.0f%%): the TF is kept. The motion may see only part of a TF's error (half "
                      "of it on some walks), and a TF off by a few degrees tilts the map: check it",
                      e->tf_error_deg, e->turned_deg, 100.0 * e->residual_tf, 100.0 * e->residual));
      return;
    }
    log->log(LogLevel::Warn,
             strprintf("IMU: mounting learned from %.0f deg of turning%s: %.1f deg from the TF%s, "
                       "gravity scaled by %.3f; used from now on",
                       e->turned_deg,
                       e->yaw_observed ? " and the accelerations" : " (heading still the TF's)",
                       e->tf_error_deg,
                       e->accel_sign < 0 ? ", accelerometer reports gravity pointing down" : "",
                       e->accel_scale));
    remount(e->R_base_imu, e->accel_sign, e->accel_scale);
  }

  /// The gyroscope reads every turn some percent short or long of what the LiDAR's odometry does
  /// (ADR-0261): its rates are put right from now on, and its record with them. A LiDAR measures
  /// angles; a camera's turn is as good as its focal length, and does not correct a gyroscope.
  void learn_gyro_scale(const FrontendResult::Turns& t) {
    const auto reads = gyro_turns.add(t.dt, t.gyro, t.lidar);
    if (!reads) return;
    const bool first = gyro_scale == 1.0;
    const double k = 1.0 / *reads;
    gyro_turns.rescale(k);
    imu_mount->rescale_gyro(k);
    gyro_scale *= k;
    gravity.rescale_gyro(k);
    ride_heading.rescale(k);
    for (auto& m : imu_buf) m.gyro *= k;
    // The record: each of its steps, turned `k` times as much about its axis.
    const auto step = [k](const Eigen::Quaterniond& a, const Eigen::Quaterniond& b) {
      const Eigen::AngleAxisd turn((a.conjugate() * b).normalized());
      return Eigen::Quaterniond(Eigen::AngleAxisd(k * turn.angle(), turn.axis()));
    };
    if (!gyro_att.empty()) {
      Eigen::Quaterniond before = gyro_att.front().second, now = before;
      for (auto& [at, q] : gyro_att) {
        now = (now * step(before, q)).normalized();
        before = q;
        q = now;
      }
      gyro_q = (now * step(before, gyro_q)).normalized();
    }
    log->log(first ? LogLevel::Warn : LogLevel::Debug,
             strprintf("IMU: its gyroscope reads %.1f %% %s than the %s turns: its rates "
                       "are multiplied by %.3f from now on. Check the gyroscope's range or units "
                       "in its driver (ADR-0261)",
                       100.0 * std::abs(1.0 - 1.0 / gyro_scale), gyro_scale > 1.0 ? "less" : "more",
                       eye(), gyro_scale));
  }

  /// The IMU goes on as mounted so on the base, with that sign and scale: what is held of it is
  /// turned into the new mounting.
  void remount(const gtsam::Rot3& R_base_imu, double accel_sign, double accel_scale) {
    // The gravity tracker keeps its state, turned into the new mounting, unless the accelerometer's
    // sign was wrong (its up was down) or it has none yet.
    const bool keep_gravity = imu_trusted && gravity.started() && accel_sign == imu_sign;
    const Eigen::Matrix3d dR = R_base_imu.matrix() * ext.T_base_imu.rotation().matrix().transpose();
    ext.T_base_imu = gtsam::Pose3(R_base_imu, ext.T_base_imu.translation());
    mgr.imu_rescaled(keep_gravity ? accel_scale / imu_scale : 0.0);
    witness.rescaled(keep_gravity ? accel_scale / imu_scale : 0.0);
    imu_sign = accel_sign;
    imu_scale = accel_scale;
    imu_buf.clear();
    imu_since_update.clear();
    moving_tilt.reset();  // in the mounting before
    // The gyroscope's record, turned into the new mounting: through it the rates are dR times the
    // old ones, so each turn R becomes dR R dR^T. Cleared, the heading drift went unmeasured for a
    // minute, or was taken from the few seconds after (ADR-0080).
    const Eigen::Quaterniond qd(dR);
    for (auto& [t, q] : gyro_att) q = (qd * q * qd.conjugate()).normalized();
    gyro_q = (qd * gyro_q * qd.conjugate()).normalized();
    if (keep_gravity)
      gravity.rotate(dR);
    else
      gravity.reset();
    imu_trusted = true;
    for (const auto& m : imu_mount->recent()) use_imu(m, /*track_gravity=*/!keep_gravity);
  }

  /// Up direction in the base frame if the last 0.4 s of IMU data are quasi-static, else nullopt.
  /// Up in the base frame from the accelerometer's mean over the last `window` ns (corrected
  /// samples); none with fewer than 20 samples.
  std::optional<Eigen::Vector3d> mean_up(Timestamp window) const {
    if (imu_buf.empty()) return std::nullopt;
    Eigen::Vector3d a = Eigen::Vector3d::Zero();
    size_t n = 0;
    const auto last = imu_at(frame_stamp);
    if (last == imu_buf.rend()) return std::nullopt;
    for (auto it = last; it != imu_buf.rend() && last->stamp - it->stamp <= window; ++it, ++n)
      a += it->accel;
    // Cut at the full scale, the rest of a vibration has another mean (ADR-0187).
    if (n < 20 || a.norm() < 1e-6 || saturated_between(last->stamp - window, last->stamp) > 0)
      return std::nullopt;
    return (ext.T_base_imu.rotation().matrix() * a).normalized();
  }

  std::optional<Eigen::Vector3d> quasi_static_up() const {
    if (imu_buf.size() < 40) return std::nullopt;
    // The IMU alone cannot tell rest from a horizontal acceleration, which barely changes the
    // specific force's size (1.7 m/s^2: 0.15 of 9.8): a car speeding up in a straight line passed
    // for at rest, its prior 10 deg off (ADR-0166). The odometry's acceleration within the prior's
    // sigma.
    if (!base_still_for(tuning.backend.gravity_sigma)) return std::nullopt;
    const auto last = imu_at(frame_stamp).base();
    if (last - imu_buf.begin() < 40) return std::nullopt;
    // 40 samples, and 0.2 s of them: at 1 kHz they were 40 ms, less than one sway (audit FUS-18).
    constexpr Timestamp kLookBack = 200'000'000;
    auto first = last - 40;
    while (first != imu_buf.begin() && (last - 1)->stamp - (first - 1)->stamp <= kLookBack) --first;
    std::vector<ImuSample> w(first, last);
    const auto g = estimate_gravity_from_imu(w, 0.03, 0.15);
    if (!g) return std::nullopt;
    return ext.T_base_imu.rotation().matrix() * g->up_body;  // IMU frame -> base frame
  }

  /// Aligns the odometry frame with gravity before its first frame: from the IMU at rest over its
  /// last half second, otherwise from the dominant ground plane of the frame's cloud. When neither
  /// is there yet and the IMU can level it, it waits for one (frames arrive before the IMU has half
  /// a second: a camera that starts with it, looking at the ceiling or held upright) and for a
  /// moment at rest (a hand-held sensor), skipping the frames meanwhile (false), up to `kWait` from
  /// the first frame. It does not wait when the frame shows the floor: a start that is already
  /// moving accelerates in a straight line without turning, which the IMU cannot tell from a tilt
  /// (S06 walks off at 0.8 m/s^2: 4.7 deg of pitch, a corridor climbed as a 2.3 m ramp). A ground
  /// robot's IMU is not used for it: until the accelerations have shown its heading, a TF that has
  /// it turned half around reads every tilt backwards (ADR-0058: a Summit XL's 0.46 deg became a
  /// start 0.9 deg off and a fourth floor), and a ground robot sees the ground plane it stands on.
  bool init_gravity(const std::vector<Eigen::Vector3f>& cloud, const gtsam::Pose3& T_base_sensor,
                    Timestamp stamp) {
    constexpr Timestamp kWindow = 500'000'000, kWait = 2'000'000'000;  // ns
    if (!first_frame) first_frame = stamp;
    const bool imu_levels = cfg.sensors.imu.enabled && cfg.robot.platform != Platform::Ground;
    std::optional<Eigen::Vector3d> up_base;
    if (imu_levels) {
      if (!imu_buf.empty() && imu_buf.back().stamp - imu_buf.front().stamp >= kWindow) {
        std::vector<ImuSample> w;
        for (const auto& m : imu_buf)
          if (m.stamp >= imu_buf.back().stamp - kWindow) w.push_back(m);
        if (const auto g = estimate_gravity_from_imu(w, 0.05, 0.5))
          up_base = ext.T_base_imu.rotation().matrix() * g->up_body;
      }
    }
    if (!up_base && !cloud.empty()) {
      const Eigen::Matrix3d R_bs = T_base_sensor.rotation().matrix();
      const auto up_sensor = estimate_up_from_ground_plane(
          cloud, R_bs.transpose() * Eigen::Vector3d::UnitZ(), cfg.runtime.seed);
      // Applied however small: the start has no attitude of its own to keep, and one cloud measures
      // the vertical within about 0.03 deg (a LiDAR sweep, about 0.15 deg: it averages the attitude
      // over 0.1 s of motion). Rounding a sub-degree tilt to level (a 0.5-degree threshold, as the
      // re-levelling has) left the simulator's 0.43-degree start tilt in every keyframe: S13 lost
      // 0.14 m of floor height on average and S07 3 seeds in 20.
      if (up_sensor) up_base = (R_bs * *up_sensor).normalized();
    }
    if (!up_base && imu_levels && stamp - first_frame < kWait) return false;
    gravity_done = true;
    if (!up_base) {
      log->log(
          LogLevel::Warn,
          imu_levels
              ? "no gravity alignment: the IMU did not rest for half a second at the start and "
                "no ground plane was seen; the map starts at the sensor's attitude"
              : "no gravity alignment: no ground plane was seen at the start; the map starts "
                "at the sensor's attitude");
      return true;
    }
    if (!odom_fe) return true;
    const gtsam::Pose3 T_init(rotation_from_up(*up_base), gtsam::Point3(0, 0, 0));
    odom_fe->reset(T_init);
    provisional_in_doubt = cfg.robot.platform == Platform::Ground;
    levelled_up = {stamp, up_base->normalized()};
    log->log(LogLevel::Info, "gravity alignment applied");
    return true;
  }

  /// Gravity-free vertical acceleration, averaged over the IMU samples since the last update: the
  /// specific force along up as the IMU's own gravity tracker gives it (base frame), so that it
  /// does not depend on the odometry's attitude (a start that could not be levelled leaves the
  /// odometry frame tilted: 20 deg read as -0.6 m/s^2, a lift that never was). None until that
  /// gravity can be trusted (at once after a start at rest, else after the tracker has converged).
  /// The IMU's vertical noise, vibration included, against what a ride it measures can stand:
  /// said once, when a 10 s ride would be uncertain by more than a quarter of the smallest floor
  /// change (audit FUS-14: floors 0.6 m off, or merged, with nothing said).
  void watch_vertical_noise(const std::vector<double>& vertical, double dt_s) {
    if (vibration_reported) return;
    vertical_noise.add(vertical, dt_s);
    const auto density = vertical_noise.density();
    if (!density) return;
    vibration_reported = true;  // judged once, on the first minute or so of data
    constexpr double kRideS = 10.0;
    const double sigma = VerticalNoise::ride_sigma(*density, kRideS);
    if (sigma <= 0.25 * cfg.multifloor.min_vertical_change) return;
    log->log(LogLevel::Warn,
             strprintf("IMU: its vertical noise is %.3f m/s^2/sqrt(Hz), vibration included (the "
                       "profile says %.4f): a %.0f s ride it measures alone is uncertain by %.2f "
                       "m, so a floor's height from it can be that far off, or a ride missed. A "
                       "barometer measures heights without it",
                       *density, cfg.sensors.imu.noise.accel_noise_density, kRideS, sigma));
  }

  /// The base's acceleration along up, gravity taken out, averaged over the IMU samples in
  /// (from, to]: the LiDAR frontend's vertical between two scans (ADR-0132). None without samples
  /// or before the IMU's gravity can be trusted.
  std::optional<double> vertical_accel_between(Timestamp from, Timestamp to) const {
    const auto up = up_at(to, gravity.up());
    if (!up || to <= from) return std::nullopt;
    const Eigen::Matrix3d R_bi = ext.T_base_imu.rotation().matrix();
    double sum = 0;
    size_t n = 0;
    for (auto it = imu_buf.rbegin(); it != imu_buf.rend() && it->stamp > from; ++it) {
      if (it->stamp > to) continue;
      sum += (R_bi * it->accel).dot(*up) - kStandardGravity;
      ++n;
    }
    if (n == 0 || saturated_between(from + 1, to) > 0) return std::nullopt;
    return sum / static_cast<double>(n);
  }

  /// The IMU's vertical that bounds a frontend's roll and pitch. Before its gravity has settled
  /// after a start that moved (31 s), its provisional vertical: without any, the LiDAR odometry of
  /// a Summit XL started 3 s into a recording pitched down 30 deg as it drove off and opened a 6 m
  /// descent on one floor (re-audit A18, D-3, ADR-0164); started at rest, the settled gravity held
  /// it. Its own error is left to the floor manager (FloorSample::attitude_slope_error).
  /// Not at once after a settling in a turn, which leans it (GravityTracker::settled_turning), nor
  /// while it disagrees with a start levelled on the floor by more than it can be off itself: a
  /// recording that starts as the robot speeds up (1.3 m/s^2 for its first second) has a vertical
  /// 9 deg off, which pitched a camera's odometry up by 7 and opened a climb. That error is gone in
  /// three of the loop's time constants, and then it bounds whatever it says (ADR-0243). Until then
  /// the vertical of the start, carried by the gyroscope, does: with none, the LiDAR odometry of a
  /// Summit XL replayed from 4 s into a recording, in a turn, pitched down 5.5 deg for half a
  /// minute and opened a 1.6 m ramp on one floor (ADR-0273).
  void attitude_up(SensorFrame& f) {
    constexpr double kDoubtDeg = 3.0;  // a Summit XL's was 2.6 deg off after a second
    constexpr double kDoubtS = 3.0 * GravityTracker::kConvergeTauS;
    f.up_base = up_at(f.stamp, gravity.up());
    if (f.up_base || !provisional_bounds()) return;
    const auto up = gravity.up_provisional();
    if (up && provisional_in_doubt) {
      std::optional<Eigen::Vector3d> start;
      if (levelled_up)
        if (const auto turn = gyro_delta(levelled_up->first, f.stamp, /*whole=*/true))
          start = turn->unrotate(levelled_up->second).normalized();
      const Eigen::Vector3d up_odom =
          start       ? *start
          : last_pose ? Eigen::Vector3d(last_pose->rotation().matrix().row(2).transpose())
                      : Eigen::Vector3d::UnitZ();
      // From the odometry's where the gyroscope's record does not go back to the start.
      levelled_up = {f.stamp, up_odom};
      const double off = std::acos(std::clamp(up_odom.dot(*up), -1.0, 1.0)) * 180.0 / M_PI;
      if ((off > kDoubtDeg || gravity.settled_turning()) &&
          (f.stamp - first_frame) * 1e-9 < kDoubtS) {
        f.up_base = start;
        return;
      }
      provisional_in_doubt = false;
    }
    f.up_base = up;
  }
  /// Whether the provisional vertical bounds the attitude: on a ground robot, whose accelerations
  /// are a vehicle's. A hand-held rig's first second is a gait's, and its provisional vertical,
  /// bounding the odometry, made a 1.15 m false climb in S11.
  bool provisional_bounds() const { return cfg.robot.platform == Platform::Ground; }

  /// The floor manager steps once a frame, with the IMU's mean since the previous one. Frames far
  /// apart average a ride's push and brake away: with the scans 5-7 s apart (the node short of CPU
  /// dropped them) an elevator ride went unseen, or measured +5.4 m for +3.7 (re-audit C13, V2-01).
  /// Past kBridgeAfter since the last sample, the manager is stepped first every kBridgeStep
  /// through the IMU in between, the odometry held where the last frame left it: what it did in
  /// between is not known, and the next frame brings it as it did without the steps.
  static constexpr Timestamp kBridgeStep = 100'000'000, kBridgeAfter = 300'000'000;  // ns
  /// Returns whether a step ended a transition (or lost tracking): the steps stop there, the IMU
  /// after it left for the next frame.
  bool bridge_to(const FloorSample& next) {
    if (!last_floor_sample || imu_since_update.empty() || !cfg.sensors.imu.floor_changes)
      return false;
    const FloorSample prev = *last_floor_sample;
    if (next.stamp - prev.stamp <= kBridgeAfter || next.stamp <= prev.stamp) return false;
    const auto trusted = gravity.up();
    const auto up = up_at(next.stamp, trusted ? trusted : gravity.up_provisional());
    if (!up) return false;
    const Eigen::Matrix3d R_bi = ext.T_base_imu.rotation().matrix();
    for (Timestamp t = prev.stamp + kBridgeStep; t + kBridgeStep / 2 < next.stamp;
         t += kBridgeStep) {
      double sum = 0;
      std::vector<double> values;
      const Timestamp first = imu_since_update.empty() ? t : imu_since_update.front().stamp;
      Timestamp last = first;
      while (!imu_since_update.empty() && imu_since_update.front().stamp <= t) {
        values.push_back((R_bi * imu_since_update.front().accel).dot(*up) - kStandardGravity);
        sum += values.back();
        last = imu_since_update.front().stamp;
        imu_since_update.pop_front();
      }
      // None: the IMU lost there too, or at its full scale: nothing to step with.
      const auto vertical = vertical_of(values, sum, saturated_between(first, last));
      if (!vertical) continue;
      FloorSample b = prev;
      b.stamp = t;
      b.tracking_ok = prev.tracking_ok && next.tracking_ok;
      b.baro_height = next.baro_height;
      b.ground_z.reset();
      b.bridged = true;
      b.imu_vertical_accel = vertical;
      event_stamp = t;
      const FloorEvent ev = mgr.update(b);
      on_floor_event(ev);
      // A ride ended (the frontend restarted, the altitude rebased): the steps' held pose is from
      // before it, so they stop there; the IMU after it is the next frame's.
      if (ev.kind == FloorEvent::Kind::TransitionEnded || ev.kind == FloorEvent::Kind::TrackingLost)
        return true;
    }
    return false;
  }

  /// The mean vertical acceleration of the IMU's samples up to `stamp`, the frame's, since the
  /// last frame that took them. The later ones wait for the next frame: live, the IMU comes in a
  /// thread of its own and the frames may wait for the wheels, and taken by the first frame after
  /// them the others had none and a ride read short or was lost (ADR-0198).
  std::optional<double> take_vertical_accel(Timestamp stamp) {
    if (!cfg.sensors.imu.floor_changes)
      imu_since_update.clear();  // the IMU gives the attitude only
    // Before the gravity can be trusted for the attitude (31 s after a start that moved), its
    // provisional up measures the rides: without it an elevator in the first half minute went
    // unmeasured and its two floors were one, in silence (VERIFY-01, ADR-0157).
    const auto trusted = gravity.up();
    const auto up = up_at(stamp, trusted ? trusted : gravity.up_provisional());
    // An IMU whose clock runs seconds ahead of the frames' has no sample at the frame's stamp:
    // taken as they come, as before. Frames that come seconds late look the same for as long as
    // they do: those of a clock that was seen to be the IMU's still have theirs waiting (ADR-0255).
    const bool ahead =
        !imu_since_update.empty() && imu_since_update.back().stamp > stamp + kClocksApart;
    const bool clocks_apart =
        ahead && (!imu_on_frames_clock || imu_since_update.front().stamp > stamp + kClocksApart);
    auto end = std::upper_bound(imu_since_update.begin(), imu_since_update.end(), stamp,
                                [](Timestamp t, const ImuSample& m) { return t < m.stamp; });
    if (clocks_apart) end = imu_since_update.end();
    const std::vector<ImuSample> taken(imu_since_update.begin(), end);
    imu_since_update.erase(imu_since_update.begin(), end);
    if (taken.empty() || !up) return std::nullopt;
    if (!trusted && !provisional_up_said) {
      provisional_up_said = true;
      log->log(LogLevel::Info,
               "IMU: no start at rest, so its gravity settles over the first half minute; until "
               "then floor changes are measured along a provisional vertical");
    }
    const Eigen::Matrix3d R_bi = ext.T_base_imu.rotation().matrix();
    std::vector<double> vertical;
    vertical.reserve(taken.size());
    for (const auto& m : taken) vertical.push_back((R_bi * m.accel).dot(*up) - kStandardGravity);
    double sum = 0;
    for (double a : vertical) sum += a;
    // With a force at full scale among them, none (ADR-0187).
    const auto robust =
        vertical_of(vertical, sum, saturated_between(taken.front().stamp, taken.back().stamp));
    if (!robust) return std::nullopt;
    const double az = *robust;
    if (trusted && vertical.size() > 1)  // a provisional vertical takes in horizontal motion
      watch_vertical_noise(vertical, (taken.back().stamp - taken.front().stamp) * 1e-9 /
                                         static_cast<double>(vertical.size() - 1));
    if (debug_channel("IMU") && std::abs(az) > 0.5) {
      const auto& m0 = taken.front();
      const Eigen::Vector3d f = R_bi * m0.accel;
      log->log(LogLevel::Debug,
               strprintf("imu az=%.2f n=%zu first a=(%.2f %.2f %.2f) base=(%.2f %.2f %.2f) "
                         "up=(%.2f %.2f %.2f)",
                         az, taken.size(), m0.accel.x(), m0.accel.y(), m0.accel.z(), f.x(), f.y(),
                         f.z(), up->x(), up->y(), up->z()));
    }
    return az;
  }

  // ---------------- keyframes ----------------

  /// The image for the LiDAR keyframe at `stamp` (the newest of `scan_poses`): of the frames
  /// received, the one nearest to it in time that the LiDAR's motion places, and the camera when it
  /// was taken in the keyframe's base frame (ADR-0081). Older, between the poses of the scans
  /// around it, as far back as they go; up to 150 ms newer, along the motion of the last scan
  /// interval (an extrapolation, ADR-0068). Without a scan before it (the start, a restart), within
  /// 150 ms, taken as at the scan. `camera`: of which one (CameraView).
  std::optional<std::pair<std::shared_ptr<const RgbdFrame>, gtsam::Pose3>> keyframe_image(
      Timestamp stamp, size_t camera) const {
    constexpr Timestamp kNewer = 150'000'000;  // ns
    if (scan_poses.empty() || scan_poses.back().first != stamp) return std::nullopt;
    const gtsam::Pose3& X = scan_poses.back().second;
    const auto interpolate = [](const gtsam::Pose3& A, const gtsam::Pose3& B, double frac) {
      return A * gtsam::Pose3::Expmap(gtsam::Pose3::Logmap(A.between(B)) * frac);
    };
    // The base at `t` relative to the keyframe's.
    const auto base_at = [&](Timestamp t) -> std::optional<gtsam::Pose3> {
      const size_t n = scan_poses.size();
      if (n < 2) {
        if (std::llabs(t - stamp) <= kNewer) return gtsam::Pose3();
        return std::nullopt;
      }
      if (t > stamp + kNewer || t < scan_poses.front().first) return std::nullopt;
      const auto& [ta, A] = scan_poses[n - 2];
      if (t >= ta) {  // the last interval, or beyond it
        const double frac = static_cast<double>(t - ta) / static_cast<double>(stamp - ta);
        return X.between(interpolate(A, X, frac));
      }
      for (size_t i = n - 2; i > 0; --i) {
        const auto& [t0, P0] = scan_poses[i - 1];
        const auto& [t1, P1] = scan_poses[i];
        if (t >= t0 && t <= t1)
          return X.between(
              interpolate(P0, P1, static_cast<double>(t - t0) / static_cast<double>(t1 - t0)));
      }
      return std::nullopt;
    };
    std::optional<std::pair<std::shared_ptr<const RgbdFrame>, gtsam::Pose3>> best;
    for (const auto& c : recent_cams[camera]) {
      if (best && std::llabs(c->stamp - stamp) >= std::llabs(best->first->stamp - stamp)) continue;
      if (const auto O = base_at(c->stamp)) best.emplace(c, *O * ext.camera(camera));
    }
    return best;
  }

  /// The first keyframe on a floor reached again by a transition that ended on the floor's level
  /// (open_tr.on_level): that is where the floor was first reached, at the height its keyframe has
  /// in the floor's frame. The odometry's height carries the drift it gathered since, on the other
  /// floors: the keyframes of this session join the floor from that level, not from the drift. A
  /// ramp round trip through a mezzanine came back to it 2.5 m over its first visit (the odometry
  /// climbed 3.7 m too much on the way up to the top floor, the barometer had the levels right):
  /// linked to the first visit by a bridge alone, the mezzanine stood 2.5 m over itself, and the
  /// floors' fusion took the bridge for the truth and rejected the ramps' transitions. Not a level
  /// matched only through the uncertainty its transitions gathered: stairs that closed on a
  /// landing, 3.3 m down a 4.6 m flight (1.05 m from the level), would put the landing on the
  /// floor and the floor itself, reached a moment later, 3.3 m under it.
  ///
  /// A floor is not flat: where the robot comes back over a place of it already mapped (the last
  /// one of the climb, the latest first), the height is that place's (ADR-0266). A legged robot
  /// left a floor 1 m over its first keyframe, up a few steps, came back by the same stairs and was
  /// put 1 m under them.
  void level_arrival(const KeyframeInput& in) {
    const auto lk = level_kf.find(in.floor);
    if (lk == level_kf.end() || backend.floor_of(lk->second) != in.floor) return;
    const auto& g = backend.floor(in.floor);
    const auto now = backend.floor_pose(in.floor, in.session, in.T_odom_base);
    if (!now) return;
    // How much higher the floor is where `T_odom_base` stands on it, if it was mapped there.
    const auto above = [&](const gtsam::Pose3& T_odom_base) {
      constexpr double kThere = 1.0;   // m, in plan
      constexpr double kStorey = 1.5;  // m: more is another flight over the same place
      const auto here = backend.floor_pose(in.floor, in.session, T_odom_base);
      double nearest = kThere;
      std::optional<double> up;
      if (!here) return up;
      for (const KeyframeId k : g.keyframe_ids()) {
        const Eigen::Vector3d d = g.pose(k).translation() - here->translation();
        if (d.head<2>().norm() >= nearest || std::abs(d.z()) >= kStorey) continue;
        nearest = d.head<2>().norm();
        up = d.z();
      }
      return up;
    };
    auto up = above(in.T_odom_base);
    for (auto id = transit_kfs.rbegin(); !up && id != transit_kfs.rend(); ++id) {
      const auto& k = backend.keyframe(*id);
      if (k.session == in.session) up = above(k.T_odom_base);
    }
    const bool mapped = up.has_value();
    const double level = g.pose(lk->second).z();
    const double dz = up.value_or(level - now->z());
    backend.level_floor_session(in.floor, in.session, dz);
    if (mapped) mgr.arrived_above(now->z() + dz - level);
    log->log(LogLevel::Info, strprintf("floor %d reached again: its %s, %+.2f m from the "
                                       "odometry's height",
                                       in.floor, mapped ? "height there" : "level", dz));
  }

  /// A LiDAR keyframe on a route already mapped (ADR-0135): a keyframe of this session and floor,
  /// old enough not to be the one just behind, stands within `revisit_distance` and
  /// `revisit_angle_deg` of where the graph puts the scan, and the scan registers on the map around
  /// it (its neighbours, as a loop does) within `revisit_max_correction` of that. Then no keyframe
  /// is added: the chain is re-anchored on that keyframe, so that the next one added is linked from
  /// it by this registration (the pose output follows it too). Before, a route driven again added
  /// keyframes as the first time, and the memory and the loop search grew with the time driven, not
  /// the area mapped (audit PERF-02: 290 keyframes a lap of 83 m, lap after lap). Not while a floor
  /// change, a loss or a restart is open, nor after scans that did not observe a direction.
  bool anchor_on_revisit(const FrontendResult& r, const std::vector<Eigen::Vector3f>& cloud,
                         Timestamp stamp) {
    if (!(tuning.revisit_distance > 0.0) || !last_kf || !last_kf_pose || restart_stamp == stamp)
      return false;
    if (!frozen && !search_fits()) return false;
    const FloorId f = current_floor();
    if (f < 0 || open_tr.active || pending.active || !transit_kfs.empty() ||
        mgr.state() != FloorState::OnFloor || !unobserved_odom.isZero(0.0) || r.confined ||
        r.quality.state != TrackingState::Good)
      return false;
    const auto floors = backend.floors();
    if (std::find(floors.begin(), floors.end(), f) == floors.end()) return false;
    const FloorGraph& g = backend.floor(f);
    if (!g.has(*last_kf)) return false;
    const gtsam::Pose3 X_now = g.pose(*last_kf) * last_kf_pose->between(r.T_odom_base);
    const Timestamp min_age = static_cast<Timestamp>(std::llround(tuning.revisit_min_age_s * 1e9));
    std::optional<KeyframeId> best;
    double best_d = frozen ? std::max(tuning.revisit_distance, tuning.frozen_anchor_distance)
                           : tuning.revisit_distance;
    const double max_angle =
        frozen ? std::max(tuning.revisit_angle_deg, tuning.frozen_anchor_angle_deg)
               : tuning.revisit_angle_deg;
    for (KeyframeId j : g.keyframe_ids()) {
      const KeyframeInput& k = backend.keyframe(j);
      // On a frozen map the map's own keyframes too, whatever their stamps (another recording's).
      const bool of_map = frozen && j < loaded_kf_end;
      if (!of_map && (k.session != session || k.stamp + min_age > stamp)) continue;
      const gtsam::Pose3 d = g.pose(j).between(X_now);
      const double dist = d.translation().norm();
      if (dist <= best_d && gtsam::Rot3::Logmap(d.rotation()).norm() * 180.0 / M_PI <= max_angle) {
        best_d = dist;
        best = j;
      }
    }
    if (!best) return false;
    const SearchCost cost(*this);
    KeyframeInput cur;
    // An id no keyframe takes: verify_lidar's reference residual is cached by id.
    cur.id = std::numeric_limits<KeyframeId>::max() - 1;
    cur.stamp = stamp;
    cur.session = session;
    cur.floor = f;
    cur.cloud = cloud;
    cur.T_base_sensor = ext.T_base_lidar;
    const gtsam::Pose3 guess = g.pose(*best).between(X_now);
    const auto rel = verify_lidar(cur, *best, gtsam::Rot3(), &g, nullptr, {}, &X_now);
    if (!rel) return false;
    const gtsam::Pose3 c = guess.between(*rel);
    if (c.translation().norm() > tuning.revisit_max_correction ||
        gtsam::Rot3::Logmap(c.rotation()).norm() * 180.0 / M_PI > tuning.revisit_max_correction_deg)
      return false;
    // Coming from a keyframe just added, the registration closes the loop to it: without the
    // factor nothing would tie the route's end to the place it came back to (an anchor that
    // follows another needs none, both are in the graph).
    if (!anchored()) {
      const gtsam::Pose3 T_anchor_last = *rel * r.T_odom_base.between(*last_kf_pose);
      if (!backend.loop_consistent(*best, *last_kf, T_anchor_last).ok() ||
          !backend.add_loop(*best, *last_kf, T_anchor_last, /*consistency_checked=*/true).ok())
        return false;
      since_loop = 0;
    }
    // The anchor's pose in this odometry frame, as the registration places the scan from it.
    last_kf = best;
    last_kf_pose = r.T_odom_base * rel->inverse();
    anchor = best;
    unobserved_scans = 0;  // the scans since the anchor, all observed (checked above)
    revisits.push_back({stamp, f, *best, *rel});
    skipped = Skipped{r, cloud, stamp, f};
    ++revisit_skipped;
    if (debug_channel("TRACK"))
      log->log(LogLevel::Debug,
               strprintf("revisit t=%.2f: no keyframe, anchored on kf %lu (%.2f m away, "
                         "registration %.3f m from the graph)",
                         stamp * 1e-9, static_cast<unsigned long>(*best), best_d,
                         c.translation().norm()));
    return true;
  }
  size_t revisit_skipped = 0;
  /// The scans anchored instead of added, for the saved trajectory: where each was from its anchor.
  struct Revisit {
    Timestamp stamp;
    FloorId floor;
    KeyframeId anchor;
    gtsam::Pose3 T_anchor_base;
  };
  std::vector<Revisit> revisits;
  /// The latest keyframe not added. A floor change or a loss that starts while the chain is
  /// anchored adds it first: they take the last keyframe of the floor as where they started, its
  /// odometry pose and its time, and the anchor's are those of the first pass.
  struct Skipped {
    FrontendResult r;
    std::vector<Eigen::Vector3f> cloud;
    Timestamp stamp;
    FloorId floor;
  };
  std::optional<Skipped> skipped;
  void add_skipped() {
    if (!anchored() || !skipped) return;
    Skipped k = std::move(*skipped);
    skipped.reset();
    if (!revisits.empty() && revisits.back().stamp == k.stamp) revisits.pop_back();
    if (insert_keyframe(k.r, std::move(k.cloud), ext.T_base_lidar, k.stamp, std::nullopt, k.floor))
      --revisit_skipped;
  }
  std::optional<KeyframeId> anchor;  // the keyframe the chain was re-anchored on, until the next
  /// Whether the chain goes on from a keyframe it was re-anchored on (ADR-0135).
  bool anchored() const { return anchor && last_kf && *anchor == *last_kf && last_kf_pose; }

  /// False when the graph refused the keyframe (ADR-0100): it is not made, and its id goes to the
  /// next one.
  bool insert_keyframe(const FrontendResult& r, std::vector<Eigen::Vector3f> cloud,
                       const gtsam::Pose3& T_base_sensor, Timestamp stamp,
                       std::optional<VisualKf> vis, std::optional<FloorId> floor = std::nullopt) {
    KeyframeInput in;
    in.id = next_kf++;
    in.stamp = stamp;
    in.session = session;
    in.floor = floor ? *floor : current_floor();  // `floor`: a keyframe added late (add_skipped)
    // Restarted at this very frame (a floor event): its pose is the restart's, not the one the
    // frontend measured before it (raised by a ride's height since; on a recorded ride the first
    // keyframe of floor 1 was bridged 17.7 m under the next).
    const gtsam::Pose3 T_odom_base =
        restart_stamp == stamp && last_pose ? *last_pose : r.T_odom_base;
    in.T_odom_base = T_odom_base;
    in.tracking = r.quality.state;
    if (r.unobserved) {
      // What the scans since the previous keyframe did not observe, in this keyframe's frame.
      Eigen::Matrix<double, 6, 6> R6 = Eigen::Matrix<double, 6, 6>::Zero();
      R6.block<3, 3>(0, 0) = R6.block<3, 3>(3, 3) = T_odom_base.rotation().matrix();
      in.unobserved = R6.transpose() * unobserved_odom * R6 /
                      static_cast<double>(std::max(1, unobserved_scans));
    }
    unobserved_odom.setZero();
    unobserved_scans = 0;
    in.cloud = std::move(cloud);
    in.T_base_sensor = T_base_sensor;
    in.baro_height = fresh_baro(stamp);
    const bool imu_now = imu_fresh(stamp);
    // Not on a ground robot whose IMU heading is not learned yet: a TF that has it turned half
    // around reads every tilt backwards, and these priors tilted the floor its keyframes were on
    // (0.6 deg, a 2.5 m drop over 120 m that the odometry did not have).
    // Not on an aerial platform unless the profile asks: its accelerometer's offset is seldom
    // measured against the floors, out of the LiDAR's reach (ADR-0189).
    if (imu_now && modes.gravity_priors && (cfg.robot.platform != Platform::Ground || imu_learned))
      in.up_body = quasi_static_up();
    // In motion, with a calibrated accelerometer, its mean over the last 2 s, looser (ADR-0073).
    // Uncalibrated, its offset (0.5-1.5 deg on recorded hand-held rides) would tilt every floor by
    // that much, where the frontend's 1 deg bound leaves the LiDAR room to find the level (two
    // recorded walks came out 0.3-0.7 m worse with it). Without it a walk's keyframes had no
    // attitude in the graph, only relative motions, which bend at almost no cost: a loop that did
    // not close in height was closed by tilting the floor (a hand-held rig's floor 0 sank 2.3 m
    // over 40 m to absorb its two staircases' 0.7 m). Not the gravity tracker's up: with an
    // accelerometer offset it turns the offset round with the gyroscope at each turn and brings it
    // back over its time constant, a heading-dependent tilt that bent recorded floors by 0.2-0.3 m.
    // The mean has the offset the start was levelled with. Not in a ride the IMU measures (the
    // cabin accelerates), nor on a ground robot whose IMU heading is not learned yet.
    std::optional<Eigen::Vector3d> up_to_correct;
    if (!in.up_body && imu_now && modes.gravity_priors && imu_trusted &&
        !mgr.in_unobserved_transition() && (cfg.robot.platform != Platform::Ground || imu_learned))
      // Not while the base accelerates by more than the prior allows: the mean leans with it.
      if (const auto up = mean_up(2'000'000'000);
          up && base_still_for(tuning.moving_gravity_sigma)) {
        if (accel_bias) {
          in.up_body =
              (up->normalized() - moving_tilt.offset()).normalized();  // learn_moving_offset
          in.up_sigma = tuning.moving_gravity_sigma;
        } else {
          up_to_correct = up;  // kept until its offset is measured (relevel_mapped)
        }
      }
    if (planar()) in.plane_up = plane_up();
    gtsam::Pose3 rel;
    std::optional<KeyframeId> odom_from;
    if (last_kf && last_kf_pose) {
      odom_from = last_kf;
      rel = last_kf_pose->between(T_odom_base);
    }
    // Every keyframe entering an existing graph must be connected: without an odometry predecessor
    // it is linked to the previous keyframe of that graph with the weak bridge factor.
    std::optional<KeyframeId> link = bridge_from;
    if (in.floor >= 0 && !odom_from && !link && last_kf_in_graph.count(in.floor))
      link = last_kf_in_graph[in.floor];
    if (in.floor >= 0 && open_tr.active && open_tr.on_level && open_tr.to == in.floor &&
        open_tr.from != open_tr.to)
      level_arrival(in);
    auto added = backend.add_keyframe(in, odom_from, rel, link);
    if (!added) {
      // Before, the keyframe was kept with half of the graph's update in it, and every update of
      // that floor threw from then on.
      ++rejected.keyframes;
      log->log(LogLevel::Error, added.error().message);
      keyframe_colors.erase(in.id);
      keyframe_intensity.erase(in.id);
      next_kf = in.id;
      return false;
    }
    if (in.floor >= 0 && !level_kf.count(in.floor)) level_kf[in.floor] = in.id;
    if (up_to_correct)
      uncorrected_ups.push_back({in.id, *up_to_correct, tuning.moving_gravity_sigma});
    kfs.push_back({in.id, stamp, session, in.floor, T_odom_base});
    if (!path_end.set || path_end.session != session)
      path_end = PathEnd{session, T_odom_base.translation(), 0.0, true};
    path_end.path_m += (T_odom_base.translation() - path_end.position).norm();
    path_end.position = T_odom_base.translation();
    path_at[in.id] = path_end.path_m;
    ride_heading.mark(stamp);
    last_kf = in.id;
    last_kf_pose = T_odom_base;
    anchor.reset();
    skipped.reset();
    if (in.floor >= 0) bridge_from.reset();
    ++since_loop;
    if (vis) visual_kf[in.id] = *vis;

    if (in.floor >= 0) {
      last_kf_on_floor[in.floor] = in.id;
      last_kf_in_graph[in.floor] = in.id;
      const bool back_by_ride = open_tr.active && open_tr.to == in.floor && !open_tr.new_floor &&
                                open_tr.dz_from_sensor && open_tr.continuous &&
                                !open_tr.tracking_gap && link.has_value();
      // From a floor where nobody knew where it was: nor is it known here.
      const bool from_unplaced =
          open_tr.active && open_tr.to == in.floor && !open_tr.new_floor && left_unplaced();
      const bool arrived_continuously = open_tr.active && open_tr.continuous &&
                                        open_tr.to == in.floor && open_tr.from != open_tr.to;
      finish_open_transition(in);
      if (arrived_continuously) place_transit_keyframes(in);
      if (from_unplaced && !unplaced.count(in.floor))
        unplaced_sessions.emplace(in.session, Unplaced{true, {}, 0, in.id, false, false, true});
      if (back_by_ride && !unplaced.count(in.floor) && !unplaced_sessions.count(in.session)) {
        Unplaced u;
        u.hypotheses = {{in.floor, backend.pose_odom(in.id) * in.T_odom_base.inverse(), 1, 0}};
        u.first_kf = in.id;
        u.by_ride = true;
        unplaced_sessions.emplace(in.session, std::move(u));
      }
      walk_to_walls(in);
      if (leaving_cabin) return true;
      if (since_loop >= tuning.loop_cooldown_keyframes && !search_fits()) {
        ++loops_shed;
      } else if (since_loop >= tuning.loop_cooldown_keyframes) {
        // `both`: the LiDAR first, then the camera if no LiDAR loop was accepted (until this fix
        // `both` behaved as `lidar`: the camera was never tried).
        const bool lidar_loops = modes.loop_closure != LoopSource::Camera && lidar_fe;
        const bool camera_loops = modes.loop_closure == LoopSource::Camera ||
                                  modes.loop_closure == LoopSource::Both || !lidar_fe;
        const SearchCost cost(*this);
        if (lidar_loops) try_lidar_loop(in);
        if (camera_loops && vis && since_loop >= tuning.loop_cooldown_keyframes)
          try_visual_loop(in, *vis);
      }
      register_place(in.id);
    } else if (pending.active) {
      pending.kfs.push_back(in.id);
      // Blind from the last keyframe before the loss to this, the first keyframe after it.
      if (pending.blind_start != 0) {
        const double blind = (in.stamp - pending.blind_start) * 1e-9;
        pending.blind_s = std::max(pending.blind_s, blind);
        pending.blind_sum_s += blind;
        pending.blind_start = 0;
      }
      resolve_pending(in, vis);
    } else {
      transit_kfs.push_back(in.id);
    }
    return true;
  }

  /// A transition that closed on the floor it started on, with continuous tracking, was not a floor
  /// change (a slope of the terrain, a curb): its keyframes belong to that floor and are chained to
  /// the last keyframe before it by the odometry they were tracked with.
  /// A keyframe the floor's graph refused stays out of it: no place of the floor, nor the one the
  /// next hangs from (audit ROB-09).
  bool joined(KeyframeId id, FloorId floor) const {
    return backend.has_keyframe(id) && backend.keyframe(id).floor == floor;
  }

  void absorb_transit_keyframes(FloorId floor) {
    if (transit_kfs.empty()) return;
    std::optional<KeyframeId> before;
    if (last_kf_on_floor.count(floor)) before = last_kf_on_floor[floor];
    const auto r =
        backend.promote_to_floor(transit_kfs, floor, before, /*bridge_is_odometry=*/true);
    if (!r) log->log(LogLevel::Error, r.error().message);
    for (KeyframeId id : transit_kfs) {
      if (!joined(id, floor)) continue;
      for (auto& k : kfs)
        if (k.id == id) k.floor = floor;
      register_place(id);
      last_kf_on_floor[floor] = id;
      last_kf_in_graph[floor] = id;
    }
    transit_kfs.clear();
  }

  /// The keyframes tracked through a ramp or stairs stay in the map: those on the lower half of the
  /// climb (by altitude) go to the floor it left, chained forward from the last keyframe there; the
  /// rest go to the floor it arrived at (`first` is its first keyframe, already in its graph),
  /// chained backwards from it.
  void place_transit_keyframes(const KeyframeInput& first) {
    if (transit_kfs.empty()) return;
    const FloorId from = open_tr.from, to = first.floor;
    const double z_from = open_tr.kf_before ? backend.keyframe(*open_tr.kf_before).T_odom_base.z()
                                            : first.T_odom_base.z();
    const double z_mid = 0.5 * (z_from + first.T_odom_base.z());
    const bool rising = first.T_odom_base.z() >= z_from;
    std::size_t split = 0;  // transit_kfs[0, split) leave on `from`
    // A climb broken by a tracking loss splits at the restart: each part is chained by its own
    // odometry to the floor it touches (the motion during the loss is unknown).
    const auto session_change =
        open_tr.kf_before ? std::find_if(transit_kfs.begin(), transit_kfs.end(),
                                         [&](KeyframeId id) {
                                           return backend.keyframe(id).session !=
                                                  backend.keyframe(*open_tr.kf_before).session;
                                         })
                          : transit_kfs.end();
    if (session_change != transit_kfs.end()) {
      split = static_cast<std::size_t>(session_change - transit_kfs.begin());
    } else {
      while (split < transit_kfs.size()) {
        const double z = backend.keyframe(transit_kfs[split]).T_odom_base.z();
        if (rising ? z >= z_mid : z <= z_mid) break;
        ++split;
      }
    }
    const auto mid = transit_kfs.begin() + static_cast<std::ptrdiff_t>(split);
    const std::vector<KeyframeId> low(transit_kfs.begin(), mid), high(mid, transit_kfs.end());
    auto mark = [&](const std::vector<KeyframeId>& ids, FloorId floor) {
      for (KeyframeId id : ids) {
        if (!joined(id, floor)) continue;
        for (auto& k : kfs)
          if (k.id == id)
            k.floor = floor;  // not a loop candidate: a scan taken mid-climb makes a poor place
      }
    };
    if (!low.empty() && open_tr.kf_before) {
      const auto r =
          backend.promote_to_floor(low, from, open_tr.kf_before, /*bridge_is_odometry=*/true);
      if (!r)
        log->log(LogLevel::Error, r.error().message);
      else
        mark(low, from);
    }
    const std::vector<KeyframeId>& rest = open_tr.kf_before ? high : transit_kfs;
    if (!rest.empty()) {
      const auto r = backend.promote_transit_before(rest, to, first.id);
      if (!r)
        log->log(LogLevel::Error, r.error().message);
      else
        mark(rest, to);
    }
    transit_kfs.clear();
  }

  /// A transition closed at a plateau the robot left the other way (ADR-0136): the way back opens
  /// its own transition at the next sample, before a keyframe can be taken on the floor reached,
  /// and the transition was never recorded (its keyframes stayed in transit). The last keyframe of
  /// the climb taken on the plateau, by `until`, is that floor's first: the climb before it is
  /// placed as a transition's keyframes are, those taken after it stay for the way back.
  void arrive_on_plateau(Timestamp until) {
    std::vector<KeyframeId> after;
    while (!transit_kfs.empty() && backend.keyframe(transit_kfs.back()).stamp > until) {
      after.insert(after.begin(), transit_kfs.back());
      transit_kfs.pop_back();
    }
    const auto keep_in_transit = [&] {
      transit_kfs.insert(transit_kfs.end(), after.begin(), after.end());
    };
    if (transit_kfs.empty() || !open_tr.active) {
      keep_in_transit();
      return;
    }
    const KeyframeId id = transit_kfs.back();
    KeyframeInput first = backend.keyframe(id);
    first.floor = open_tr.to;
    std::optional<KeyframeId> link = bridge_from;
    if (!link && last_kf_in_graph.count(first.floor)) link = last_kf_in_graph[first.floor];
    if (open_tr.on_level) level_arrival(first);
    if (const auto r = backend.promote_to_floor({id}, first.floor, link); !r) {
      log->log(LogLevel::Error, r.error().message);
      keep_in_transit();
      return;
    }
    transit_kfs.pop_back();
    for (auto& k : kfs)
      if (k.id == id) k.floor = first.floor;
    if (!level_kf.count(first.floor)) level_kf[first.floor] = id;
    register_place(id);
    last_kf_on_floor[first.floor] = id;
    last_kf_in_graph[first.floor] = id;
    bridge_from.reset();
    finish_open_transition(first);
    place_transit_keyframes(first);
    transit_kfs = after;
  }

  void finish_open_transition(const KeyframeInput& first_on_new_floor) {
    if (!open_tr.active || first_on_new_floor.floor != open_tr.to) return;
    TransitionRecord t;
    t.type = open_tr.type;
    t.from = open_tr.from;
    t.to = open_tr.to;
    t.kf_before = open_tr.kf_before.value_or(first_on_new_floor.id);
    t.kf_after = first_on_new_floor.id;
    t.transit = transit_kfs;  // the keyframes on the way (ADR-0193)
    t.delta_z = open_tr.dz;
    t.height_source = open_tr.height_source;
    // A gap in the tracking leaves the climb measured (the frontend restarted at the last pose) but
    // the horizontal motion during the loss unknown: the relative pose is kept, with a wide
    // covariance.
    t.continuous_tracking = open_tr.continuous && !open_tr.tracking_gap;
    t.covariance = transition_covariance(open_tr.type, t.continuous_tracking);
    // Blind while it walked, at the cabin's doors (re-audit C4: 2.2 s before a ride and 3 s after
    // it, the floor reached 1.06 m off, its place declared known to 5 cm): its place is known to
    // as far as the body may have walked, taken as three sigma (blind_reach_from).
    if (open_tr.tracking_gap && open_tr.blind_walk_s > 0.0) {
      const Timestamp from = open_tr.kf_before && backend.has_keyframe(*open_tr.kf_before)
                                 ? backend.keyframe(*open_tr.kf_before).stamp
                                 : first_on_new_floor.stamp;
      const double reach =
          blind_reach_from(from, from + static_cast<Timestamp>(open_tr.blind_walk_s * 1e9));
      t.covariance(1, 1) = t.covariance(2, 2) = std::max(t.covariance(1, 1), reach * reach / 9.0);
      log->log(LogLevel::Warn,
               strprintf("floor %d reached with the odometry blind %.1f s on foot about the %s "
                         "(the walk %s not seen): its place against floor %d is known to %.1f m",
                         t.to, open_tr.blind_walk_s, to_string(open_tr.type),
                         open_tr.type == TransitionType::Elevator ? "into or out of the cabin"
                                                                  : "on either side",
                         t.from, reach));
    }
    // Blind with nothing measuring the turn (no gyroscope), the restart took the body as not
    // having turned: a camera blind 2.2 s in a ramp's U-turn placed the floor 43 m and 90 deg off,
    // its heading declared known to 8.6 deg (re-audit C8, MULTI-18). Its heading and place are
    // unknown, and so is a new floor's place in `map` until something measured links it: it is
    // not placed by the odometry across it (floor_anchor_from_odom, online_placement; ADR-0168).
    const bool turn_unknown = open_tr.tracking_gap && open_tr.turn_unknown;
    if (turn_unknown) {
      t.covariance(0, 0) = M_PI * M_PI;
      t.covariance(1, 1) = t.covariance(2, 2) = kUnknownPlaceSigmaM * kUnknownPlaceSigmaM;
      // The odometry is right on either side of the blind turn: the floor reached is it turned by
      // an unknown angle about where the body was, which the fusion's structure match uses to tell
      // apart the headings a symmetric building fits at (ADR-0170).
      if (open_tr.blind_at) {
        const gtsam::Pose3& a = first_on_new_floor.T_odom_base;
        const Eigen::Matrix3d R = a.rotation().matrix();
        const double yaw = heading_of(R);
        const Eigen::Vector3d d = open_tr.blind_at->translation() - a.translation();
        t.blind_point =
            std::array<double, 3>{std::cos(yaw) * d.x() + std::sin(yaw) * d.y(),
                                  -std::sin(yaw) * d.x() + std::cos(yaw) * d.y(), d.z()};
        t.blind_reach_m = open_tr.blind_reach;
      }
    }
    if ((turn_unknown || unplaced.count(t.from) || left_unplaced()) && open_tr.new_floor) {
      unplaced.insert(t.to);
      log->log(LogLevel::Warn,
               turn_unknown
                   ? strprintf("floor %d reached blind for %.1f s with nothing measuring the turn "
                               "(no gyroscope): its heading and place against floor %d are "
                               "unknown, and it is not placed in the map frame until a "
                               "measurement links it (anchors: `strataslam fuse --anchors`)",
                               t.to, open_tr.blind_s, t.from)
                   : strprintf("floor %d reached from floor %d, whose place is unknown: not "
                               "placed in the map frame either",
                               t.to, t.from));
    } else if (!turn_unknown && !unplaced.count(t.from) && !left_unplaced()) {
      unplaced.erase(t.to);  // reached again from a placed floor, across a measured turn
    }
    // Double-integrated, the IMU's height is known to a share of itself (kImuRideRelError of the
    // floor manager): a 9 m ride was said to be known as well as one of 3 (re-audit MULTI-09).
    if (open_tr.type == TransitionType::Elevator && open_tr.height_source == HeightSource::Imu) {
      const double s = std::min(kKnownHeightSigmaM, kImuRideRelError * std::abs(open_tr.dz));
      t.covariance(3, 3) = std::max(t.covariance(3, 3), s * s);
    }
    // What it climbed blind is its speed before it, kept: it may as well have come to a landing at
    // once or gone up the faster, half of it either way (a camera blind 8.7 s in a stairwell: 0.8
    // to 1.2 m too high, said to be known to 0.15; ADR-0271).
    const double climb_sigma = 0.5 * open_tr.blind_climb;
    t.covariance(3, 3) += climb_sigma * climb_sigma;
    if (open_tr.gap_sigma > 0)
      t.covariance(3, 3) = std::max(t.covariance(3, 3), open_tr.gap_sigma * open_tr.gap_sigma);
    // Its height measured from a floor whose own height nothing measured (ADR-0174), or by a ride
    // whose push or brake fell in the IMU's gaps (ADR-0208).
    if (open_tr.gap_sigma > kKnownHeightSigmaM) {
      if (open_tr.new_floor) height_unknown.insert(t.to);
      log->log(LogLevel::Warn,
               strprintf("the ride from floor %d to floor %d (%.2f m) was measured by an IMU with "
                         "%s: its height may be off by %.1f m%s",
                         t.from, t.to, open_tr.dz,
                         open_tr.noise_sigma > 0.7 * open_tr.gap_sigma
                             ? "too much noise or vibration"
                             : "gaps where the cabin pushed or braked",
                         3.0 * open_tr.gap_sigma,
                         open_tr.new_floor ? ", and the floor's is not known" : ""));
    } else if (climb_sigma > kKnownHeightSigmaM) {
      if (open_tr.new_floor) height_unknown.insert(t.to);
      log->log(
          LogLevel::Warn,
          strprintf("floor %d reached from floor %d with up to %.1f m of the %.1f m climbed blind: "
                    "its height may be off by %.1f m%s",
                    t.to, t.from, open_tr.blind_climb, std::abs(open_tr.dz), 2.0 * climb_sigma,
                    open_tr.new_floor ? ", and the floor's is not known" : ""));
    } else if (height_unknown.count(t.from) && open_tr.new_floor) {
      height_unknown.insert(t.to);
      log->log(LogLevel::Warn,
               strprintf("floor %d reached from floor %d, whose height is a guess: its height "
                         "above floor 0 is not known either",
                         t.to, t.from));
    }
    if (open_tr.continuous && open_tr.kf_before) {
      // The keyframe before was recorded in the frame the odometry had then; the arrival is
      // tracked in the one the restarts left (ADR-0086: before, a ride's relative pose carried the
      // graph's correction at the depart, 1.45 m on a recorded ride, and the fusion rejected it).
      t.relative = transition_relative(
          backend.keyframe(*open_tr.kf_before).T_odom_base, open_tr.frame,
          first_on_new_floor.T_odom_base,
          open_tr.dz_from_sensor ? std::optional<double>(open_tr.dz) : std::nullopt);
    }
    if (ride_to_turn) turn_ride();  // off again before it had moved enough: by what there is
    look_at_walls(/*last=*/true);
    transitions.push_back(t);
    if (t.type == TransitionType::Elevator && t.continuous_tracking && t.relative &&
        !turn_unknown && cfg.robot.platform == Platform::Ground)
      ride_to_turn = RideToTurn{transitions.size() - 1, open_tr.new_floor, 0.0};
    if (open_tr.new_floor && !floor_turned.count(t.to)) {
      // Placed from the floor left, it is turned with it.
      const auto it = floor_turned.find(t.from);
      if (it != floor_turned.end()) floor_turned.emplace(t.to, it->second);
      // Corrected by its loops, or levelled since it was mapped, the floor left is no longer where
      // the odometry had it (ADR-0274).
      if (t.relative) place_from_floor_left(t);
    }
    if (t.relative && !turn_unknown && !frozen && t.from != t.to) {
      ChangeToWalls change;
      change.transition = transitions.size() - 1;
      change.new_floor = open_tr.new_floor;
      change.next = kWallsNear;
      change.last = first_on_new_floor.T_odom_base;
      change_to_walls = std::move(change);
    }
    open_tr.active = false;
    open_tr.frame.reset();
  }

  /// A floor's origin in the odometry frame, turned by what its ride was (ride_heading).
  Pose4 placed_origin(FloorId f) const {
    const Pose4 X = backend.floor(f).origin();
    const auto it = floor_turned.find(f);
    return it == floor_turned.end() ? X : it->second * X;
  }

  /// A scan tracked on a floor: its heading is kept when the body moved, and the ride behind takes
  /// its turn once it has moved for long enough away from it.
  void mark_heading(Timestamp stamp, const gtsam::Pose3& T_odom_base) {
    if (cfg.robot.platform != Platform::Ground || leaving_cabin || !last_kf || !last_kf_pose ||
        open_tr.active || pending.active || !transit_kfs.empty() ||
        mgr.state() != FloorState::OnFloor)
      return;
    const FloorId f = backend.floor_of(*last_kf);
    if (f < 0) return;
    constexpr double kMoved = 0.1, kTurned = 5.0 * M_PI / 180.0;
    const gtsam::Pose3 d = marked_pose.between(T_odom_base);
    if (d.translation().norm() < kMoved && gtsam::Rot3::Logmap(d.rotation()).norm() < kTurned)
      return;
    marked_pose = T_odom_base;
    const double since = heading_marks.empty() ? 0.0 : (stamp - heading_marks.back().stamp) * 1e-9;
    heading_marks.push_back({stamp, f, *last_kf,
                             last_kf_pose->rotation().between(T_odom_base.rotation()),
                             std::min(since, 1.0)});  // more than that apart, it stood
    while (heading_marks.front().stamp < stamp - RideHeading::kMemory) heading_marks.pop_front();
    ride_heading.mark(stamp);
    if (!ride_to_turn) return;
    ride_to_turn->moving_s += heading_marks.back().moving_s;
    if (ride_to_turn->moving_s > RideHeading::kWindowS) turn_ride();
  }

  /// The ride waiting for it takes the turn the gyroscope gives between the headings either side of
  /// it (ADR-0224), and a floor it reached first turns about the arrival with it.
  void turn_ride() {
    const RideToTurn ride = *ride_to_turn;
    ride_to_turn.reset();
    TransitionRecord& t = transitions[ride.transition];
    if (!t.relative || !backend.has_keyframe(t.kf_before) || !backend.has_keyframe(t.kf_after))
      return;
    constexpr Timestamp kApart = 20'000'000'000;  // ns between scans in motion: another stretch
    const Timestamp arrived = backend.keyframe(t.kf_after).stamp;
    const auto heading = [&](const HeadingMark& m) -> std::optional<RideHeading::Heading> {
      if (!backend.has_keyframe(m.kf) || backend.floor_of(m.kf) != m.floor) return std::nullopt;
      return RideHeading::Heading{m.stamp,
                                  (backend.floor(m.floor).pose(m.kf).rotation() * m.from_kf).yaw()};
    };
    // The stretches inside a floor up to the ride, and the scans either side of it: back from it to
    // the floor before, and on from it.
    std::vector<std::vector<RideHeading::Heading>> runs;
    std::vector<RideHeading::Heading> before, after;
    std::optional<FloorId> on;
    double moving = 0.0;
    for (const HeadingMark& m : heading_marks) {
      const auto h = heading(m);
      if (!h) continue;
      if (m.stamp >= arrived) {
        if (m.floor != t.to || moving > RideHeading::kWindowS) break;
        moving += m.moving_s;
        after.push_back(*h);
        continue;
      }
      if (on != m.floor || h->stamp - runs.back().back().stamp > kApart) runs.emplace_back();
      on = m.floor;
      runs.back().push_back(*h);
    }
    moving = 0.0;
    for (auto m = heading_marks.rbegin(); m != heading_marks.rend(); ++m) {
      if (m->stamp >= arrived) continue;
      if (m->floor != t.from || moving > RideHeading::kWindowS) break;
      moving += m->moving_s;
      if (const auto h = heading(*m)) before.push_back(*h);
    }
    std::reverse(before.begin(), before.end());
    const auto floors_turn = ride_heading.floors_turn(runs, before, after);
    if (!floors_turn) return;
    const auto yaw_in_floor = [&](KeyframeId id, FloorId f) {
      return backend.floor(f).pose(id).rotation().yaw();
    };
    const double turn =
        *floors_turn + yaw_in_floor(t.kf_after, t.to) - yaw_in_floor(t.kf_before, t.from);
    const double change = std::remainder(turn - (*t.relative)[0], 2.0 * M_PI);
    // More than the scans can have lost there: one of the two is wrong, and not by a little.
    constexpr double kMost = 5.0 * M_PI / 180.0;
    log->log(LogLevel::Info,
             strprintf("ride from floor %d to floor %d: its turn by the gyroscope is %+.2f deg off "
                       "the scans'%s",
                       t.from, t.to, change * 180.0 / M_PI,
                       std::abs(change) > kMost ? ": the scans' is kept" : ", taken"));
    if (std::abs(change) > kMost) return;
    (*t.relative)[0] = std::remainder(turn, 2.0 * M_PI);
    ++rides_turned;
    if (!ride.new_floor) return;
    const auto placed = floor_turned.find(t.to);
    const Pose4 base = placed == floor_turned.end() ? Pose4() : placed->second;
    const double off = std::remainder(*floors_turn - (backend.floor(t.to).origin().theta() -
                                                      backend.floor(t.from).origin().theta()),
                                      2.0 * M_PI);
    const Pose4 X = backend.floor(t.to).origin();
    const auto moved = [](const Pose4& T, const Eigen::Vector3d& p) {
      return Eigen::Vector3d((T * Pose4(0.0, p)).translation());
    };
    const Eigen::Vector3d at = moved(X, backend.floor(t.to).pose(t.kf_after).translation());
    const Pose4 about(off, at - moved(Pose4(off, Eigen::Vector3d::Zero()), at));
    floor_turned[t.to] = base * about;
  }

  static constexpr double kWallsNear = 15.0, kWallsFar = 150.0;  // m

  /// A floor's structure as its graph has it now, thinned: what its walls are told from.
  PointCloud floor_structure(FloorId f) const {
    constexpr size_t kMost = 2'000'000;  // points looked at
    const FloorGraph& g = backend.floor(f);
    const size_t k = thinning(g, kMost);
    VoxelAccumulator acc(0.1);
    const auto add = [&](const std::vector<Eigen::Vector3f>& pts, const gtsam::Pose3& T) {
      acc.add(k > 1 ? every_kth(pts, k) : pts, T.matrix(), {}, {0, 0, 0});
    };
    for (const KeyframeId id : g.keyframe_ids()) {
      if (const auto* cloud = backend.cloud(id))
        add(*cloud, g.pose(id) * backend.keyframe(id).T_base_sensor);
      if (const auto d = depth_clouds.find(id); d != depth_clouds.end())
        add(d->second.points, g.pose(id));
    }
    PointCloud c;
    c.points = acc.points();
    return c;
  }

  /// A keyframe on a floor: the walls of the one reached are looked at again once enough more of
  /// it has been walked.
  void walk_to_walls(const KeyframeInput& kf) {
    if (!change_to_walls || transitions[change_to_walls->transition].to != kf.floor) return;
    ChangeToWalls& c = *change_to_walls;
    c.walked += (kf.T_odom_base.translation() - c.last.translation()).norm();
    c.last = kf.T_odom_base;
    if (c.walked >= c.next) look_at_walls(false);
  }

  /// The heading of the last floor change against the walls of the two floors (ADR-0229): what
  /// `fuse` does with the whole map (ADR-0225), while it is being made. `last`: the body is leaving
  /// the floor.
  void look_at_walls(bool last) {
    if (!change_to_walls) return;
    ChangeToWalls& c = *change_to_walls;
    TransitionRecord& t = transitions[c.transition];
    if (c.walked < (last ? 1.1 * c.looked : c.next) || !t.relative ||
        !backend.has_keyframe(t.kf_before) || !backend.has_keyframe(t.kf_after) ||
        backend.floor_of(t.kf_before) != t.from || backend.floor_of(t.kf_after) != t.to) {
      if (last) change_to_walls.reset();
      return;
    }
    const auto t0 = std::chrono::steady_clock::now();
    const StackingOptions opt;
    if (c.left.points.empty()) {
      c.left = floor_structure(t.from);
      c.left_walls = wall_direction(c.left, opt);
    }
    const auto place = [&](KeyframeId id, FloorId f) {
      const gtsam::Pose3 X = backend.floor(f).pose(id);
      return Pose4(X.rotation().yaw(), X.translation());
    };
    const Pose4 left = place(t.kf_before, t.from), arrived = place(t.kf_after, t.to);
    const auto& r = *t.relative;
    const Pose4 a_to_b = left * Pose4(r[0], Eigen::Vector3d(r[1], r[2], r[3])) * arrived.inverse();
    std::optional<WallTurn> w;
    if (c.left_walls && c.left_walls->clear()) {
      const PointCloud here = floor_structure(t.to);
      w = turn_to_walls(c.left, c.left_walls, here, wall_direction(here, opt), a_to_b,
                        arrived.translation(), opt);
    }
    if (debug_channel("WALLS"))
      log->log(
          LogLevel::Debug,
          strprintf("walls %d->%d after %.0f m: %s, %.0f ms", t.from, t.to, c.walked,
                    w ? strprintf("%.1f deg", w->turn * 180.0 / M_PI).c_str() : "nothing",
                    std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0)
                        .count()));
    if (w) turn_change(t, *w, arrived.translation(), c.new_floor);
    c.looked = c.walked;
    c.next = 1.5 * c.walked;
    if (last || c.next > kWallsFar) change_to_walls.reset();
  }

  /// A floor change takes the heading the walls gave it, and a floor it reached first turns about
  /// the arrival with it.
  void turn_change(TransitionRecord& t, const WallTurn& w, const Eigen::Vector3d& arrived,
                   bool new_floor) {
    if (!t.relative) return;
    log->log(
        LogLevel::Info,
        strprintf("%s from floor %d to floor %d: its heading was %.1f deg off the walls of the "
                  "two, whose structures fit better along them (score %.2f against %.2f): "
                  "the walls' heading taken",
                  to_string(t.type), t.from, t.to, std::abs(w.turn) * 180.0 / M_PI, w.after,
                  w.before));
    auto& r = *t.relative;
    r[0] = std::remainder(r[0] + w.turn, 2.0 * M_PI);
    w.widen(t.covariance, Eigen::Vector3d(r[1], r[2], r[3]).norm());
    ++rides_turned;
    if (ride_to_turn && &transitions[ride_to_turn->transition] == &t) ride_to_turn.reset();
    if (!new_floor) return;
    const Eigen::Vector3d at = placed_origin(t.to).act(arrived);
    const Pose4 about(w.turn, at - Pose4(w.turn, Eigen::Vector3d::Zero()).act(at));
    const auto it = floor_turned.find(t.to);
    floor_turned[t.to] = it == floor_turned.end() ? about : about * it->second;
  }

  /// The fixes between two of the last scans, each at the odometry's pose then, hold the floor's
  /// graph by its last keyframe (ADR-0230): one every few seconds of motion, its errors lasting.
  void tie_fixes(const std::deque<std::pair<Timestamp, gtsam::Pose3>>& poses, bool confined) {
    while (!fixes_to_tie.empty() && !poses.empty() &&
           fixes_to_tie.front().stamp <= poses.back().first) {
      const GnssFix f = fixes_to_tie.front();
      fixes_to_tie.pop_front();
      if (confined || !last_kf || !last_kf_pose || open_tr.active || pending.active ||
          mgr.state() != FloorState::OnFloor || f.stamp < poses.front().first)
        continue;
      const FloorId floor = backend.floor_of(*last_kf);
      if (floor < 0) continue;
      const auto after = std::find_if(poses.begin(), poses.end(),
                                      [&](const auto& p) { return p.first >= f.stamp; });
      gtsam::Pose3 T = after->second;
      if (after != poses.begin()) {
        const auto& [t0, P0] = *std::prev(after);
        const double u = static_cast<double>(f.stamp - t0) / static_cast<double>(after->first - t0);
        T = P0.retract(u * P0.localCoordinates(after->second));
      }
      const Geodetic at{f.latitude_deg, f.longitude_deg, f.altitude_m};
      if (!enu_origin) enu_origin = at;
      const Eigen::Vector3d enu = geodetic_to_enu(*enu_origin, at);
      // A lone fix off by tens of metres outweighs a stretch the odometry doubts, and the map went
      // with it until the next ones (ADR-0234).
      std::optional<Eigen::Matrix3d> R_enu_odom;
      if (const auto E = backend.floor(floor).T_enu_floor())
        R_enu_odom = (E->rotation() * backend.floor(floor).pose(*last_kf).rotation() *
                      last_kf_pose->rotation().inverse())
                         .matrix();
      if (!fix_step.agrees(T.transformFrom(gtsam::Point3(f.antenna)), enu, sigma_of(f, true),
                           R_enu_odom))
        continue;
      if (fix_tied != 0 &&
          f.stamp - fix_tied < static_cast<Timestamp>(tuning.backend.gnss_every_s * 1e9))
        continue;
      constexpr double kMoved = 1.0;  // m: standing, a receiver says the same again
      if (fix_tied != 0 && (T.translation() - fix_tied_at).norm() < kMoved) continue;
      const bool holds = backend.add_gnss(
          *last_kf, last_kf_pose->between(T).transformFrom(gtsam::Point3(f.antenna)), enu,
          sigma_of(f, true), sigma_of(f, false));
      fix_tied = f.stamp;
      fix_tied_at = T.translation();
      if (holds && floors_on_earth.insert(floor).second)
        log->log(LogLevel::Info,
                 strprintf("gnss: floor %d is held to the receiver's fixes from now on "
                           "(sensors.gnss.correct_map)",
                           floor));
    }
  }

  static Eigen::Matrix4d transition_covariance(TransitionType type, bool continuous) {
    // (yaw, x, y, z) standard deviations per transition kind.
    double sy = 0.05, sx = 0.10, sz = 0.10;
    switch (type) {
      case TransitionType::Stairs:  // z: LiDAR drifts in stairwells
      case TransitionType::Ramp:
        sy = 0.03;
        sx = 0.10;
        sz = 0.15;
        break;
      case TransitionType::Elevator:
        sy = 0.03;
        sx = 0.05;
        sz = 0.20;
        break;  // z from the barometer / IMU
      case TransitionType::Aerial:
        sy = 0.05;
        sx = 0.15;
        sz = 0.15;
        break;
      case TransitionType::Unknown:
        sy = 3.14;
        sx = 50.0;
        sz = 1.0;
        break;
    }
    if (!continuous && type != TransitionType::Unknown) {
      sy *= 5;
      sx *= 5;
    }
    Eigen::Matrix4d C = Eigen::Matrix4d::Zero();
    C(0, 0) = sy * sy;
    C(1, 1) = sx * sx;
    C(2, 2) = sx * sx;
    C(3, 3) = sz * sz;
    return C;
  }

  static std::string floor_list(const std::set<FloorId>& floors) {
    std::string out;
    for (const FloorId f : floors) out += (out.empty() ? "" : ", ") + std::to_string(f);
    return out;
  }

  /// Adds the keyframe to the place-recognition databases of its own floor only.
  void register_place(KeyframeId id) {
    const KeyframeInput& in = backend.keyframe(id);
    if (in.floor < 0) return;
    places.insert(id);
    if (lidar_fe && !in.cloud.empty() && modes.loop_closure != LoopSource::Camera) {
      ScanContext sc = place_of(in);
      sc_for(in.floor).add(in.id, sc);
      sc_of[in.id] = std::move(sc);
    }
    const auto it = visual_kf.find(id);
    if (it != visual_kf.end() && tuning.vocabulary) {
      const auto path = path_at.find(in.id);
      for (size_t v = 0; v < it->second.views(); ++v)
        bow_for(in.floor).add(in.id, in.session, in.stamp, bow_of(it->second.view(v)),
                              path != path_at.end() ? path->second : 0.0, v);
    }
  }

  // ---------------- place recognition ----------------

  /// A place that looks like one of a keyframe's images: which of its images, and of whose.
  struct VisualCandidate {
    KeyframeId id;
    double score;
    size_t cur_view, cand_view;
  };
  /// The places that look like any of `vis`'s images, the likest first: with several cameras, what
  /// one saw going is recognized by another coming back (ADR-0242). As BowDatabase::query.
  std::vector<VisualCandidate> visual_candidates(const BowDatabase& db, const VisualKf& vis,
                                                 SessionId of_session, Timestamp stamp,
                                                 double exclude_recent_s, double path_m = 0.0,
                                                 double exclude_recent_m = 0.0) const {
    std::vector<VisualCandidate> out;
    for (size_t v = 0; v < vis.views(); ++v)
      for (const auto& c :
           db.query(bow_of(vis.view(v)), of_session, stamp, exclude_recent_s, tuning.bow_min_score,
                    static_cast<size_t>(tuning.bow_max_candidates), path_m, exclude_recent_m))
        out.push_back({c.id, c.score, v, c.view});
    if (vis.views() < 2) return out;
    // As many as with one camera, each keyframe by its two views most alike: verified one by one,
    // all of four cameras' took 140 ms a keyframe.
    std::stable_sort(out.begin(), out.end(),
                     [](const auto& a, const auto& b) { return a.score > b.score; });
    std::set<KeyframeId> places;
    out.erase(std::remove_if(out.begin(), out.end(),
                             [&](const auto& c) { return !places.insert(c.id).second; }),
              out.end());
    if (out.size() > static_cast<size_t>(tuning.bow_max_candidates))
      out.resize(static_cast<size_t>(tuning.bow_max_candidates));
    return out;
  }

  /// PnP verification of a visual candidate: relative base pose T_cand_cur, or nullopt.
  std::optional<gtsam::Pose3> verify_visual(const VisualKf& cur, const VisualCandidate& c) const {
    const auto it = visual_kf.find(c.id);
    if (it == visual_kf.end() || c.cand_view >= it->second.views()) return std::nullopt;
    const VisualKf& vis = cur.view(c.cur_view);
    const VisualKf& cand = it->second.view(c.cand_view);
    std::vector<PnPCorrespondence> corr;
    for (size_t i = 0; i < vis.keypoints.size(); ++i) {
      int best = -1, best_d = 1 << 20, second = 1 << 20;
      for (size_t j = 0; j < cand.keypoints.size(); ++j) {
        if (!cand.p_cam[j]) continue;
        const int dist =
            hamming_distance(vis.keypoints[i].descriptor, cand.keypoints[j].descriptor);
        if (dist < best_d) {
          second = best_d;
          best_d = dist;
          best = static_cast<int>(j);
        } else if (dist < second)
          second = dist;
      }
      if (best < 0 || best_d > tuning.visual.tracker.max_hamming ||
          best_d > tuning.visual.tracker.ratio * second)
        continue;
      const std::optional<Eigen::Vector3d>& p_best = cand.p_cam[best];
      if (!p_best) continue;
      corr.push_back({*p_best, Eigen::Vector2d(vis.keypoints[i].u, vis.keypoints[i].v)});
    }
    const auto T_cam_obj =
        verify_loop_pnp(corr, vis.K, tuning.visual_loop_min_inliers,
                        tuning.visual.tracker.ransac_reprojection_px * pixel_scale(vis.K), 300);
    if (!T_cam_obj) return std::nullopt;
    // T_cam_obj maps candidate-camera points to the current camera: T_curcam_candcam. Each camera
    // where it was when its image was taken (ADR-0081).
    const gtsam::Pose3 T_candcam_curcam = T_cam_obj->inverse();
    return cand.T_base_cam * T_candcam_curcam * vis.T_base_cam.inverse();
  }

  BowVector bow_of(const VisualKf& vis) const {
    std::vector<Descriptor> d;
    d.reserve(vis.keypoints.size());
    for (const auto& k : vis.keypoints) d.push_back(k.descriptor);
    return tuning.vocabulary->transform(d);
  }

  /// Visual loop closure: BoW candidates (current floor only), PnP verification with >= 30 inliers.
  void try_visual_loop(const KeyframeInput& cur, const VisualKf& vis) {
    if (!tuning.vocabulary) return;
    const auto path = path_at.find(cur.id);
    const auto cands =
        visual_candidates(bow_for(cur.floor), vis, cur.session, cur.stamp,
                          tuning.bow_exclude_recent_s, path != path_at.end() ? path->second : 0.0,
                          path != path_at.end() ? tuning.bow_exclude_recent_m : 0.0);
    if (debug_channel("LOOPS") && !cands.empty())
      log->log(LogLevel::Debug,
               strprintf("visual loop kf %lu: %zu BoW candidates, best score %.3f",
                         static_cast<unsigned long>(cur.id), cands.size(), cands.front().score));
    std::vector<Vote> votes;  // for the place of a session not placed yet (ADR-0204)
    for (const auto& c : cands) {
      if (!search_goes_on()) break;
      if (!backend.has_keyframe(c.id) || of_unknown_place(cur, c.id)) continue;
      if (backend.floor_of(c.id) != cur.floor) {
        ++cross_floor_seen;
        continue;  // belt and braces: the database is the floor's own
      }
      auto rel = verify_visual(vis, c);
      if (debug_channel("LOOPS"))
        log->log(LogLevel::Debug,
                 strprintf("visual loop kf %lu -> %lu: PnP %s", static_cast<unsigned long>(cur.id),
                           static_cast<unsigned long>(c.id), rel ? "verified" : "rejected"));
      if (!rel) continue;
      bool checked = false;  // the consistency, before the LiDAR's search for a rival
      if (modes.verify_loop_with_lidar && lidar_fe && !cur.cloud.empty()) {
        // Camera loop candidates are verified (and refined) with LiDAR registration.
        const FloorGraph* fg = cur.floor >= 0 && backend.floor_of(c.id) == cur.floor
                                   ? &backend.floor(cur.floor)
                                   : nullptr;
        const auto refined = verify_lidar(
            cur, c.id, gtsam::Rot3(), fg, &*rel,
            [&](const gtsam::Pose3& r) { return backend.loop_consistent(c.id, cur.id, r).ok(); });
        if (!refined) continue;
        rel = refined;
        checked = true;
      }
      if (votes_for_place(cur, c.id)) {
        if (checked || backend.loop_consistent(c.id, cur.id, *rel))
          votes.push_back({cur.floor, c.id, *rel});
        continue;
      }
      if (backend.add_loop(c.id, cur.id, *rel, checked)) {
        since_loop = 0;
        log->log(LogLevel::Info, "visual loop closure accepted");
        break;
      }
    }
    add_placing_loop(cur, votes);
  }

  /// GICP verification of a LiDAR candidate against a submap around it. `admits`: whether the
  /// result would be taken (the backend's consistency check of a loop, the reach of a session
  /// relocalized on its floor), asked before the search for a rival, which costs several
  /// registrations: only a loop or a relocalization that would be taken pays for it
  /// (ADR-0104; on a hand-held rig revisiting a room, most verified candidates are refused by the
  /// graph, and the search made the run three times as long).
  std::optional<gtsam::Pose3> verify_lidar(
      const KeyframeInput& cur, KeyframeId cand_id, const gtsam::Rot3& turn, const FloorGraph* fg,
      const gtsam::Pose3* init_rel_base = nullptr,
      const std::function<bool(const gtsam::Pose3&)>& admits = {},
      const gtsam::Pose3* cur_pose = nullptr) const {
    const StageTimer timer(stages.verification);
    const gtsam::Pose3 T_lc = ext.T_base_lidar;
    std::vector<Eigen::Vector3f> submap;
    gtsam::Pose3 init_graph;
    bool have_graph_init = false;
    // `cur_pose`: where the graph would put a scan that is not one of its keyframes (ADR-0135).
    if (fg && fg->has(cand_id) && (fg->has(cur.id) || cur_pose)) {
      const gtsam::Pose3 Xc = fg->pose(cand_id);
      const auto ids = fg->keyframe_ids();
      const auto it = std::find(ids.begin(), ids.end(), cand_id);
      if (it == ids.end()) return std::nullopt;
      const long pos = it - ids.begin();
      for (long k = std::max<long>(0, pos - tuning.loop_submap_radius);
           k <= std::min<long>(static_cast<long>(ids.size()) - 1, pos + tuning.loop_submap_radius);
           ++k) {
        const auto* cl = backend.cloud(ids[k]);
        if (!cl || backend.floor_of(ids[k]) != backend.floor_of(cand_id)) continue;
        const gtsam::Pose3 T_cand_k_lidar = (Xc * T_lc).between(fg->pose(ids[k]) * T_lc);
        const auto w = transform_points(*cl, T_cand_k_lidar.matrix());
        submap.insert(submap.end(), w.begin(), w.end());
      }
      init_graph = (Xc * T_lc).between((cur_pose ? *cur_pose : fg->pose(cur.id)) * T_lc);
      have_graph_init = true;
    } else {
      const auto* cl = backend.cloud(cand_id);
      if (!cl) return std::nullopt;
      submap = *cl;
    }
    const gtsam::Pose3 init_yaw(turn, gtsam::Point3(0, 0, 0));
    LidarFrontend::RegistrationOutput best;
    bool have = false;
    std::vector<gtsam::Pose3> inits{init_yaw};
    if (have_graph_init) inits.insert(inits.begin(), init_graph);
    if (init_rel_base)
      inits = {T_lc.inverse() * (*init_rel_base) * T_lc};  // the visual estimate as the only guess
    // A planar scanner registers x, y and heading and holds the rest at the guess: two sweeps of
    // one level are in one plane, so the guess is put in it (a camera's estimate has a few
    // centimetres and tenths of a degree out of it, which the registration would keep and the graph
    // refuse).
    if (tuning.lidar.planar_scan)
      for (gtsam::Pose3& init : inits)
        init = gtsam::Pose3(gtsam::Rot3::Yaw(init.rotation().yaw()),
                            gtsam::Point3(init.x(), init.y(), 0.0));
    // Prepared once for every start and the search for a rival (audit PERF-06).
    const auto clouds = LidarFrontend::prepare_clouds(submap, cur.cloud, tuning.lidar);
    for (const gtsam::Pose3& init : inits) {
      auto out = LidarFrontend::register_clouds(*clouds, init, tuning.lidar);
      if (!have || out.quality.fitness > best.quality.fitness) {
        best = out;
        have = true;
      }
    }
    // Fitness, geometry and residual (ADR-0057); the reference residual is kept for the log.
    double ref = -1.0;
    const bool accepted = have && lidar_loop_accepted(best.quality, best.mean_error, tuning, [&] {
                            const auto r = reference_error(cur, fg);
                            if (r) ref = *r;
                            return r;
                          });
    if (debug_channel("LOOPS"))
      log->log(LogLevel::Debug,
               strprintf("loop verify kf %lu -> %lu: fitness=%.3f (min %.3f) mean_error=%.3f (max "
                         "%.3f, or %.1f x reference %.3f) degraded=%d",
                         static_cast<unsigned long>(cur.id), static_cast<unsigned long>(cand_id),
                         have ? best.quality.fitness : -1.0, tuning.loop_min_fitness,
                         have ? best.mean_error : -1.0, tuning.loop_max_mean_error,
                         tuning.loop_max_error_ratio, ref,
                         have && best.quality.state == TrackingState::Degraded));
    if (!accepted) return std::nullopt;
    gtsam::Pose3 rel = T_lc * best.T_target_source * T_lc.inverse();
    if (admits && !admits(rel)) return std::nullopt;
    // A repeated place (pilasters every few metres, a symmetric room) fits the scan as well
    // elsewhere: fitness and residual are those of the alias as much as the place's (ADR-0104).
    if (const auto rival =
            LidarFrontend::rival_solution(*clouds, best, tuning.lidar, tuning.loop_rival)) {
      ++ambiguous_loops;
      if (debug_channel("LOOPS")) {
        const gtsam::Pose3 d = best.T_target_source.between(rival->T_target_source);
        log->log(
            LogLevel::Debug,
            strprintf("loop verify kf %lu -> %lu: ambiguous, another solution %.2f m / %.1f deg "
                      "away fits as well (fitness=%.3f mean_error=%.3f)",
                      static_cast<unsigned long>(cur.id), static_cast<unsigned long>(cand_id),
                      d.translation().norm(),
                      gtsam::Rot3::Logmap(d.rotation()).norm() * 180.0 / M_PI,
                      rival->quality.fitness, rival->mean_error));
      }
      return std::nullopt;
    }
    return rel;
  }

  /// The place of a keyframe is seen more than once on its floor (a corridor's bays built alike):
  /// its own scan fits another keyframe where the graph says it is not (ADR-0272). Such a place
  /// says what the robot sees, not where it is: the bay it was lost in may be one the map does not
  /// have yet, which no comparison of the scan with the map can tell.
  struct Repeats {
    std::optional<double> period;  ///< m, how far apart the nearest two are, facing alike
    /// Where it fits turned round (a ring's opposite corner), with its pose there from that
    /// keyframe: no row of bays, that may go on past the map.
    struct Turned {
      KeyframeId kf;
      gtsam::Pose3 from_kf;
      double error;  ///< m, the mean residual there
    };
    std::vector<Turned> turned;
  };
  const Repeats& place_repeats(KeyframeId id) const {
    constexpr double kApart = 3.0;  // m: nearer, the two scans are of one place
    const auto known = repeated_places.find(id);
    if (known != repeated_places.end()) return known->second;
    Repeats& found = repeated_places[id];
    const KeyframeInput& kf = backend.keyframe(id);
    const FloorId f = backend.floor_of(id);
    const auto db = sc_db.find(f);
    if (kf.cloud.empty() || db == sc_db.end()) return found;
    const gtsam::Pose3 X = backend.pose_odom(id);
    const auto elsewhere = [&](KeyframeId c) {
      return backend.has_keyframe(c) && backend.floor_of(c) == f &&
             (backend.pose_odom(c).translation() - X.translation()).norm() >= kApart;
    };
    const ScanContext sc = place_of(kf);
    for (const auto& c : db->second.query(sc, std::numeric_limits<KeyframeId>::max(), elsewhere)) {
      std::optional<gtsam::Pose3> off;  // where the scan fits, from where the graph puts it
      gtsam::Pose3 from_c;
      // Against the keyframes around it, as a loop, but not from where the graph puts the scan: it
      // is there that it fits, and elsewhere is what is asked.
      const gtsam::Pose3 turned_there(turn_to(c, kf), gtsam::Point3(0, 0, 0));
      const gtsam::Pose3 there = ext.T_base_lidar * turned_there * ext.T_base_lidar.inverse();
      verify_lidar(kf, c.id, turn_to(c, kf), &backend.floor(f), &there, [&](const gtsam::Pose3& r) {
        if (!backend.loop_consistent(c.id, id, r).ok())
          off = backend.pose_odom(c.id).between(X).between(r);
        from_c = r;
        return false;  // no more to know: neither a rival nor a loop is wanted
      });
      if (!off) continue;
      const bool turned = gtsam::Rot3::Logmap(off->rotation()).norm() * 180.0 / M_PI >
                          tuning.loop_rival.min_turn_deg;
      const double d = off->translation().norm();
      // Nearer than another solution of a loop may be: the map's own error, not another place. The
      // keyframes of a loaded map are held where it has them, and a centimetre is inconsistent.
      if (!turned && d < tuning.loop_rival.min_offset) continue;
      if (debug_channel("LOOPS"))
        log->log(LogLevel::Debug,
                 strprintf("the place of kf %lu repeats %s: its scan fits kf %lu",
                           static_cast<unsigned long>(id),
                           turned ? "turned round" : strprintf("%.1f m away", d).c_str(),
                           static_cast<unsigned long>(c.id)));
      if (turned)
        found.turned.push_back({c.id, from_c, fit_error(kf, c.id, from_c)});
      else
        found.period = std::min(found.period.value_or(d), d);
    }
    return found;
  }
  /// `cur` fits `cand`'s place, `rel` from it. How far from there another one is that it would fit
  /// as well (m; 0: one of the map that it does fit, turned round); none when there is none.
  std::optional<double> another_place(const KeyframeInput& cur, KeyframeId cand,
                                      const gtsam::Pose3& rel) const {
    const Repeats& other = place_repeats(cand);
    if (other.period) return other.period;
    const FloorId f = backend.floor_of(cand);
    for (const auto& t : other.turned) {
      bool fits = false;
      const gtsam::Pose3 there = t.from_kf * rel;
      verify_lidar(cur, t.kf, gtsam::Rot3(), &backend.floor(f), &there, [&](const gtsam::Pose3&) {
        fits = true;
        return false;  // that is all that is asked
      });
      if (fits) return 0.0;
    }
    return std::nullopt;
  }
  mutable std::map<KeyframeId, Repeats> repeated_places;
  /// The mean residual of `kf` on keyframe `cand` alone, where `rel` puts it; 0 when it does not
  /// fit there.
  double fit_error(const KeyframeInput& kf, KeyframeId cand, const gtsam::Pose3& rel) const {
    const auto fit = cloud_fit(kf, cand, ext.T_base_lidar.inverse() * rel * ext.T_base_lidar);
    return fit && fit->fitness >= tuning.loop_min_fitness ? fit->error : 0.0;
  }

  /// Mean residual of `cur` registered against the submap of the keyframes before it, from their
  /// graph poses: what a right registration of this scan leaves in this place. Computed once per
  /// keyframe; none for the first keyframe of a floor.
  std::optional<double> reference_error(const KeyframeInput& cur, const FloorGraph* fg) const {
    if (ref_error_kf == cur.id) return ref_error;
    ref_error_kf = cur.id;
    ref_error.reset();
    if (!fg || !fg->has(cur.id)) return ref_error;
    const auto ids = fg->keyframe_ids();
    const auto it = std::find(ids.begin(), ids.end(), cur.id);
    if (it == ids.end() || it == ids.begin()) return ref_error;
    const gtsam::Pose3 T_lc = ext.T_base_lidar;
    const long prev = it - ids.begin() - 1;
    const gtsam::Pose3 Xp = fg->pose(ids[prev]) * T_lc;
    std::vector<Eigen::Vector3f> submap;
    // As many keyframes as the loop submap (2 * radius + 1), all on the side already mapped.
    for (long k = std::max<long>(0, prev - 2L * tuning.loop_submap_radius); k <= prev; ++k) {
      const auto* cl = backend.cloud(ids[k]);
      if (!cl) continue;
      const auto w = transform_points(*cl, Xp.between(fg->pose(ids[k]) * T_lc).matrix());
      submap.insert(submap.end(), w.begin(), w.end());
    }
    const auto out = LidarFrontend::register_clouds(
        submap, cur.cloud, Xp.between(fg->pose(cur.id) * T_lc), tuning.lidar);
    if (out.quality.state != TrackingState::Lost && out.mean_error > 0.0)
      ref_error = out.mean_error;
    return ref_error;
  }
  mutable KeyframeId ref_error_kf = std::numeric_limits<KeyframeId>::max();
  mutable std::optional<double> ref_error;

  void try_lidar_loop(const KeyframeInput& cur) {
    if (cur.cloud.empty()) return;
    const ScanContext sc = place_of(cur);
    // The last places before a blind restart as well, for a session that has no place yet: without
    // them only the room built like the one it was lost in was found (ADR-0204).
    const auto unplaced_from = unplaced_sessions.find(cur.session);
    const auto cands = sc_for(cur.floor).query(
        sc, unplaced_from != unplaced_sessions.end() ? unplaced_from->second.first_kf : 0);
    const FloorGraph& fg = backend.floor(cur.floor);
    if (debug_channel("LOOPS") && !cands.empty())
      log->log(LogLevel::Debug, strprintf("loop kf %lu: %zu scan-context candidates",
                                          static_cast<unsigned long>(cur.id), cands.size()));
    std::vector<Vote> votes;  // for the place of a session not placed yet (ADR-0204)
    for (const auto& c : cands) {
      if (!search_goes_on()) break;
      if (!backend.has_keyframe(c.id) || of_unknown_place(cur, c.id)) continue;
      if (backend.floor_of(c.id) != cur.floor) {
        ++cross_floor_seen;
        continue;
      }
      bool consistent = true;
      const auto rel =
          verify_lidar(cur, c.id, turn_to(c, cur), &fg, nullptr, [&](const gtsam::Pose3& r) {
            return consistent = backend.loop_consistent(c.id, cur.id, r).ok();
          });
      if (!rel) {
        if (!consistent && debug_channel("LOOPS"))
          log->log(LogLevel::Debug,
                   strprintf("loop kf %lu -> %lu: backend rejected",
                             static_cast<unsigned long>(cur.id), static_cast<unsigned long>(c.id)));
        continue;
      }
      if (votes_for_place(cur, c.id)) {
        votes.push_back({cur.floor, c.id, *rel});
        continue;
      }
      const bool accepted = backend.add_loop(c.id, cur.id, *rel, /*consistency_checked=*/true).ok();
      if (debug_channel("LOOPS"))
        log->log(LogLevel::Debug,
                 strprintf("loop kf %lu -> %lu: backend %s", static_cast<unsigned long>(cur.id),
                           static_cast<unsigned long>(c.id), accepted ? "accepted" : "rejected"));
      if (accepted) {
        since_loop = 0;
        log->log(LogLevel::Info, "loop closure accepted");
        break;
      }
    }
    add_placing_loop(cur, votes);
    if (since_loop > 0 && votes.empty() && unplaced_from == unplaced_sessions.end())
      try_loop_driven_back(cur);
  }

  /// A route driven back the other way (ADR-0237): seen by a scanner that does not see all around
  /// (a robot's front LiDAR, the body behind it), a place looks another from the other side, and
  /// the scan context finds none. The graph knows it is near: its nearest keyframe there, facing
  /// the other way, is registered from where the graph puts the two, and taken as any loop is.
  void try_loop_driven_back(const KeyframeInput& cur) {
    constexpr double kNear = 3.0;                  // m, in the plane
    constexpr Timestamp kMinAge = 30'000'000'000;  // ns: not a turn on the spot
    const FloorGraph& g = backend.floor(cur.floor);
    if (!g.has(cur.id) || since_driven_back++ < tuning.loop_cooldown_keyframes || !search_goes_on())
      return;
    const gtsam::Pose3 X = g.pose(cur.id);
    std::optional<KeyframeId> best;
    double best_d = kNear;
    for (KeyframeId j : g.keyframe_ids()) {
      const KeyframeInput& k = backend.keyframe(j);
      if (k.session != cur.session || k.stamp + kMinAge > cur.stamp || k.cloud.empty()) continue;
      const gtsam::Pose3 d = g.pose(j).between(X);
      const double dist = std::hypot(d.x(), d.y());
      if (dist < best_d && std::abs(d.rotation().yaw()) > M_PI / 2) {
        best_d = dist;
        best = j;
      }
    }
    if (!best) return;
    since_driven_back = 0;
    const auto rel = verify_lidar(
        cur, *best, gtsam::Rot3::Yaw(g.pose(*best).between(X).rotation().yaw()), &g, nullptr,
        [&](const gtsam::Pose3& r) { return backend.loop_consistent(*best, cur.id, r).ok(); });
    const bool taken =
        rel && backend.add_loop(*best, cur.id, *rel, /*consistency_checked=*/true).ok();
    if (debug_channel("LOOPS"))
      log->log(LogLevel::Debug, strprintf("loop kf %lu -> %lu: driven back, %.2f m away, %s",
                                          static_cast<unsigned long>(cur.id),
                                          static_cast<unsigned long>(*best), best_d,
                                          taken ? "accepted"
                                          : rel ? "rejected"
                                                : "not verified"));
    if (!taken) return;
    since_loop = 0;
    log->log(LogLevel::Info, "loop closure accepted");
  }
  int since_driven_back = 1000;

  // ---------------- sessions with an unknown floor ----------------

  void start_pending(FloorId from_floor) {
    add_skipped();  // ADR-0135
    pending = Pending{};
    pending.active = true;
    pending.from_floor = from_floor;
    pending.kf_before = last_kf_on_floor.count(from_floor)
                            ? std::optional<KeyframeId>(last_kf_on_floor[from_floor])
                            : std::nullopt;
    pending.in_transition = mgr.in_observed_transition();
    pending.baro_cues = baro_live();
    pending.floor_frame = floor_frame;
  }

  bool baro_live() const {
    return cfg.sensors.barometer.enabled && !baro_silent && baro_frame != 0;
  }
  bool imu_live() const {
    return cfg.sensors.imu.enabled && cfg.sensors.imu.floor_changes && !imu_silent &&
           !accel_blind && !no_gravity && imu_frame != 0;
  }
  /// A height sensor of the profile (barometer, IMU measuring floor changes) is still sending.
  bool height_cues_live() const { return baro_live() || imu_live(); }

  /// What the height sensors say of the pending session's floor. `Kept`: no floor change can have
  /// happened while it was lost. The barometer measures any, and the manager opens its transition.
  /// The IMU opens one for a cabin that starts as most do, and is no proof against the others:
  /// stairs climbed on foot, a slow or gentle cabin, a push that fell in a gap of its samples. Two
  /// floors were merged by each (audit K1). It says `Kept` where the height it measured between the
  /// loss and now, as far off as it may be, is under half a storey. `Wait`: too soon to say.
  /// `Changed`: it is over that, and clearly so.
  enum class FloorSeen { Kept, Changed, Unknown, Wait };
  FloorSeen imu_says(Timestamp from, Timestamp until, Timestamp now) const {
    if (from >= until) return FloorSeen::Kept;
    const auto c = witness.change(from, until, now);
    if (!c) return FloorSeen::Unknown;
    if (debug_channel("FLOORS"))
      log->log(LogLevel::Debug, strprintf("the IMU measured %.2f m (sigma %.2f) in %.1f s unseen",
                                          c->dz, c->sigma, (until - from) * 1e-9));
    const double dz = std::abs(c->dz);
    // Under half a storey for sure; or none as far as it can tell, and sure to be no whole one.
    if (dz + 3.0 * c->sigma < half_storey() ||
        (dz < 2.0 * c->sigma && dz + 3.0 * c->sigma < 1.5 * half_storey()))
      return FloorSeen::Kept;
    return dz > std::max(half_storey(), 2.0 * c->sigma) ? FloorSeen::Changed : FloorSeen::Unknown;
  }
  FloorSeen sensors_say(Timestamp now) const {
    if (pending.baro_cues && baro_live()) return FloorSeen::Kept;
    if (!imu_live() || pending.lost_at == 0) return FloorSeen::Unknown;
    const Timestamp seen = pending.seen_at == 0 ? now : pending.seen_at;
    if (blind_too_short() && (seen - pending.lost_at) * 1e-9 < tuning.min_floor_change_s)
      return FloorSeen::Kept;
    if (pending.seen_at == 0 || !HeightWitness::settled(pending.seen_at, now))
      return FloorSeen::Wait;
    return imu_says(pending.lost_at, seen, now);
  }
  double half_storey() const {
    return 0.5 * cfg.multifloor.floor_height_prior.value_or(kLowStorey);
  }
  /// The height the IMU measured while the pending session was lost, known to half a storey.
  std::optional<double> pending_climb(Timestamp now) const {
    if (pending.baro_cues || !imu_live() || pending.lost_at == 0 || pending.seen_at == 0)
      return std::nullopt;
    const auto c = witness.change(pending.lost_at, pending.seen_at, now);
    if (!c || 3.0 * c->sigma > half_storey()) return std::nullopt;
    return c->dz;
  }
  static constexpr double kLowStorey = 2.2;  // m

  /// The pending session is a run's on a loaded map that no place has been found for: it may be
  /// anywhere on the map, or off it.
  bool anywhere_on_map() const {
    return pending.active && pending.on_loaded_map && !pending.kf_before;
  }
  /// No floor change can have happened while the pending session was lost: a height sensor would
  /// have seen it, there is no other floor, or the session went without a keyframe for less than
  /// the shortest one takes (`SystemTuning::min_floor_change_s`).
  bool floor_kept() const {
    if (pending.floor_given || !cfg.multifloor.enabled) return true;
    if (anywhere_on_map()) return false;  // none to have kept: a loss does not say which it is on
    const FloorSeen s = sensors_say(last_pose_stamp);
    return s == FloorSeen::Kept || (s == FloorSeen::Unknown && blind_too_short());
  }
  /// The body leaves the floor too soon after the loss for the IMU to have said (a flight that lost
  /// its camera at the take-off). It leaves from a stand or a walk, neither up nor down, so what
  /// was measured until then says as much.
  bool floor_kept_to_leave() const {
    const Timestamp left = mgr.left_at();
    return left != 0 && sensors_say(last_pose_stamp) == FloorSeen::Wait &&
           imu_says(pending.lost_at, left - HeightWitness::kAfter, left) == FloorSeen::Kept;
  }
  bool blind_too_short() const {
    return pending.kf_before && !pending.height_lost && pending.blind_s < tuning.min_floor_change_s;
  }

  /// m/s, how fast the scans of the last second moved; 0 with less than half a second of them.
  double scan_speed() const {
    if (scan_poses.size() < 2) return 0.0;
    const double dt =
        static_cast<double>(scan_poses.back().first - scan_poses.front().first) * 1e-9;
    return dt > 0.5
               ? (scan_poses.back().second.translation() - scan_poses.front().second.translation())
                         .norm() /
                     dt
               : 0.0;
  }

  /// m, how far the body may have gone while the pending session was blind: `blind_speed_factor`
  /// times the faster of its speeds before the loss (its last 3 s of keyframes) and since (the
  /// session's keyframes), over all the time it was blind, plus `blind_reach_margin` and 5 % of the
  /// way since (the odometry's drift). Unknown without a keyframe before the loss or a measured
  /// blind time.
  std::optional<double> pending_reach() const {
    if (!pending.kf_before || pending.kfs.empty() || pending.blind_sum_s <= 0.0)
      return std::nullopt;
    constexpr double kWindow = 3.0;  // s
    constexpr double kDrift = 0.05;  // of the way
    const auto speed = [](const KeyframeInfo& a, const KeyframeInfo& b) {
      const double dt = (b.stamp - a.stamp) * 1e-9;
      return dt > 0.5 ? (b.T_odom_base.translation() - a.T_odom_base.translation()).norm() / dt
                      : 0.0;
    };
    const auto at = [&](KeyframeId id) {
      return std::find_if(kfs.begin(), kfs.end(),
                          [&](const KeyframeInfo& k) { return k.id == id; });
    };
    double v = 0.0;
    const auto last = at(*pending.kf_before);
    if (last != kfs.end()) {
      auto first = last;
      while (first != kfs.begin() && std::prev(first)->session == last->session &&
             (last->stamp - std::prev(first)->stamp) * 1e-9 <= kWindow)
        --first;
      v = speed(*first, *last);
    }
    // A route driven again adds no keyframes (ADR-0135): its last ones do not say how fast.
    if (v == 0.0) v = pending.scan_speed;
    double way = 0.0;
    const auto from = at(pending.kfs.front());
    if (from != kfs.end()) {
      for (auto it = from; std::next(it) != kfs.end(); ++it)
        way += (std::next(it)->T_odom_base.translation() - it->T_odom_base.translation()).norm();
      v = std::max(v, speed(*from, kfs.back()));
    }
    return tuning.blind_speed_factor * v * pending.blind_sum_s + tuning.blind_reach_margin +
           kDrift * way;
  }

  /// m, how far the body may have gone from the pose it was restarted at, blind from `from` to
  /// `to`: `blind_speed_factor` times its speed over the keyframes of the 3 s before (2 m/s without
  /// them), plus `blind_reach_margin` (ADR-0170). Not pending_reach's: the time since the last
  /// keyframe counts there, and none is made on a ramp (S13: 28 s for a loss of 2 s).
  double blind_reach_from(Timestamp from, Timestamp to) const {
    constexpr double kWindow = 3.0, kUnknownSpeed = 2.0;  // s, m/s
    double v = kUnknownSpeed;
    auto last = kfs.end();
    for (auto it = kfs.begin(); it != kfs.end(); ++it)
      if (it->stamp <= from) last = it;
    if (last != kfs.end()) {
      auto first = last;
      while (first != kfs.begin() && std::prev(first)->session == last->session &&
             (last->stamp - std::prev(first)->stamp) * 1e-9 <= kWindow)
        --first;
      const double dt = (last->stamp - first->stamp) * 1e-9;
      if (dt > 0.5)
        v = (last->T_odom_base.translation() - first->T_odom_base.translation()).norm() / dt;
    }
    return tuning.blind_speed_factor * v * std::max(0.0, (to - from) * 1e-9) +
           tuning.blind_reach_margin;
  }

  /// Per frame: which height sensors have sent since the last one, said in the log when one falls
  /// silent and when it comes back.
  /// An IMU that measures floor changes, missing a tenth or more of the last 10 s in gaps (each
  /// over 2.5 periods): a ride's push or brake may fall in one, and the ride go unseen or be
  /// mismeasured. Said when it starts and when it ends. With the node short of CPU 10-23 % of the
  /// IMU was lost before the node, rides went unseen or read +5.4 m for +3.7, and the log blamed
  /// only the driver or the transport (re-audit C13, V2-01). Silence (2 s or more, no sample) is
  /// watch_height_sensors's.
  void watch_imu_gaps(Timestamp stamp, Timestamp prev) {
    if (!cfg.multifloor.enabled || !cfg.sensors.imu.floor_changes) return;
    constexpr Timestamp kGapWindow = 10'000'000'000;
    constexpr double kGappy = 0.10, kComplete = 0.03;
    constexpr double kSilenceS = 2.0;  // a silence is watch_height_sensors's, said apart
    // Shorter gaps hide no ride's push (a second or more): a recorded IMU at 400 Hz missed 10 % in
    // gaps of 10-40 ms, and was warned of on all 16 Elevator-VIGS runs for nothing.
    constexpr double kShortGapS = 0.1;
    if (imu_watch_start == 0) imu_watch_start = stamp;
    if (prev != 0 && stamp > prev) {
      const double dt = (stamp - prev) * 1e-9;
      if (imu_period_s > 0.0 && dt > 2.5 * imu_period_s) {
        if (dt > kShortGapS && dt < kSilenceS) imu_gaps.push_back({stamp, dt - imu_period_s});
      } else {
        imu_period_s = imu_period_s > 0.0 ? imu_period_s + 0.05 * (dt - imu_period_s) : dt;
      }
    }
    while (!imu_gaps.empty() && imu_gaps.front().first < stamp - kGapWindow) imu_gaps.pop_front();
    if (stamp - imu_watch_start < kGapWindow) return;
    double missing = 0.0, longest = 0.0;
    for (const auto& g : imu_gaps) {
      missing += g.second;
      longest = std::max(longest, g.second);
    }
    const double share = missing / (kGapWindow * 1e-9);
    if (!imu_gappy && share >= kGappy) {
      imu_gappy = true;
      log->log(
          LogLevel::Warn,
          strprintf("IMU: %.0f %% of the last 10 s missing (gaps up to %.2f s): a floor change "
                    "it measures may go unseen or be mismeasured until it is complete again. "
                    "The driver, the transport, or this process short of CPU lost them",
                    100.0 * share, longest));
    } else if (imu_gappy && share < kComplete) {
      imu_gappy = false;
      log->log(LogLevel::Info, "IMU: complete again");
    }
  }

  void watch_height_sensors(Timestamp stamp) {
    constexpr Timestamp kSilence = 2'000'000'000;
    if (watch_start == 0) watch_start = stamp;
    imu_since_frame = imu_since_frame || reached(prev_imu, stamp);
    baro_since_frame = baro_since_frame || reached(prev_baro, stamp);
    const auto watch = [&](bool enabled, bool& since, Timestamp& last, bool& silent,
                           const char* name) {
      if (!enabled) return;
      if (since) {
        if (silent)
          log->log(LogLevel::Info,
                   strprintf("%s: data again after %.1f s", name, (stamp - last) * 1e-9));
        silent = false;
        last = stamp;
      } else if (!silent && stamp - (last ? last : watch_start) > kSilence) {
        silent = true;
        log->log(LogLevel::Warn,
                 strprintf("%s: no data for %.1f s: floor changes it would measure go unnoticed "
                           "until it comes back, and a tracking loss may be one",
                           name, (stamp - (last ? last : watch_start)) * 1e-9));
      }
      since = false;
    };
    watch(cfg.sensors.imu.enabled && cfg.sensors.imu.floor_changes, imu_since_frame, imu_frame,
          imu_silent, "IMU");
    watch(cfg.sensors.barometer.enabled, baro_since_frame, baro_frame, baro_silent, "barometer");
    // A height sensor silent at any time during a loss cannot say that no floor change happened:
    // checked only when the session tries to relocalize, a 6.8 s gap of the IMU in an elevator's
    // cabin had ended by then, and the ride was taken for no floor change (re-audit C4, FUS-04).
    if (pending.active) pending.baro_cues = pending.baro_cues && baro_live();
  }

  /// Tries to place the pending session on an existing floor (relocalization); otherwise opens a
  /// new floor after enough unlocalized keyframes (transition recorded as `Unknown`).
  void resolve_pending(const KeyframeInput& cur, const std::optional<VisualKf>& vis) {
    // Lost in the middle of stairs or a ramp the odometry was measuring: the frontend restarted at
    // the last pose, so the height is still continuous and the climb goes on. The session is not an
    // unobservable floor change; the transition decides its floor when it ends (on_floor_event).
    // Relocalizing here would snap a half-way keyframe onto the floor it looks like. So would it in
    // a ride the IMU or the barometer is measuring, which an odometry-opened transition becomes
    // when the odometry is lost in the cabin: a glass cabin looks onto the floor it left
    // (a recorded ride: relocalized on floor 0 half-way up, the ride was dropped).
    if (mgr.state() == FloorState::InTransition) return;
    // Nor in the cabin after it: it looks the same on every floor of a loaded map (ADR-0209).
    if (frozen && leaving_cabin) return;
    // Back at the height it left by jumps, not by a way down the odometry followed: which floor it
    // is on is unknown, and so is the place of one floor that would decide it (floors built alike
    // look the same at the same spot, and the only floor in the map then verifies: audit PIPE-04,
    // a second floor placed on the first). A floor of its own, as a loss without a place.
    if (rode_unseen()) return;
    if (pending.height_lost && !frozen) {
      give_up_pending();
      return;
    }
    // With a barometer or an IMU sending a floor change cannot go unnoticed, so a tracking loss is
    // not one: the session stays on its floor; with `multifloor.enabled: false` there is no other
    // floor to go to. Otherwise (none, or silent since the loss) the change is unobservable and
    // every floor is a relocalization candidate (and a failure to relocalize opens a new floor).
    // Blind for less than a floor change takes (a 4 s blackout of the LiDAR walking a floor) the
    // session is on its floor as surely as with a height sensor (audit PIPE-01: it was placed on
    // another floor built alike, the first that verified).
    const bool same_floor = floor_kept();
    if (!same_floor && sensors_say(last_pose_stamp) == FloorSeen::Wait) return;
    // Relocalization may legitimately look at every floor: it decides which floor this session is
    // on. As the loop closures: the LiDAR first, then the camera, each as `loop_closure_from` says;
    // a camera's candidate verified (and refined) by the LiDAR. Until ADR-0081 a keyframe with an
    // image was relocalized by the camera alone, unverified: a LiDAR's keyframes seldom had one.
    // The camera's odometry relocalizes by the camera, as before (its keyframes' clouds are the
    // camera's).
    const std::optional<double> climb = same_floor || pending.on_loaded_map || frozen
                                            ? std::nullopt
                                            : pending_climb(last_pose_stamp);
    const auto at_height = [&](FloorId f) {
      return !climb || std::abs(mgr.level_altitude(f) - mgr.level_altitude(pending.from_floor) -
                                *climb) < half_storey();
    };
    const bool lidar_kf = lidar_fe && modes.odometry == OdometrySource::Lidar && !cur.cloud.empty();
    // On a loaded map by the LiDAR too: its keyframes keep their clouds, not what the camera needs
    // (the map has no intrinsics), ADR-0146.
    const bool lidar_reloc =
        lidar_kf && (modes.loop_closure != LoopSource::Camera || pending.on_loaded_map || frozen);
    const bool anywhere = !frozen && anywhere_on_map();
    const bool camera_reloc =
        vis && tuning.vocabulary && (modes.loop_closure != LoopSource::Lidar || !lidar_kf);
    // Each floor's first verified candidate. A place that verifies on two floors or more does not
    // tell which one the session is on: floors built alike look the same at the same spot, and
    // the first floor tried, in the order of their ids, won (audit PIPE-01: 142 keyframes of floor
    // 2 placed on floor 0, 18 loops across floors). One floor places the session; two or more
    // leave it pending, and without a place of one floor it gets a floor of its own.
    std::map<FloorId, std::pair<KeyframeId, gtsam::Pose3>> found;
    // Every candidate is verified, not each floor's first: two places of one floor that both fit
    // (two rooms built alike) do not tell where the session is any more than two floors do (re-
    // audit C3: placed in the twin room 22 m away, the first that verified, and 7-14 false loops
    // followed). Floors where the verified places put the session apart (farther than a rival
    // solution of a loop, `loop_rival`) are torn: the session is not placed on them.
    std::set<FloorId> torn;
    std::string torn_at;  // where, for the warning
    const auto admissible = [&](KeyframeId cand) {
      const FloorId f = backend.floor_of(cand);
      return f >= 0 && (!same_floor || f == pending.from_floor) && (anywhere || !torn.count(f)) &&
             at_height(f);
    };
    // On a loaded map every verified place is a vote for where it puts the session.
    std::vector<Vote> votes;
    const auto verified = [&](KeyframeId cand, const gtsam::Pose3& rel) {
      const FloorId f = backend.floor_of(cand);
      if (frozen || anywhere) votes.push_back({f, cand, rel});
      const auto [it, first] = found.emplace(f, std::make_pair(cand, rel));
      if (first) return;
      const gtsam::Pose3 d = (backend.pose_odom(it->second.first) * it->second.second)
                                 .between(backend.pose_odom(cand) * rel);
      if (d.translation().norm() > tuning.loop_rival.min_offset ||
          gtsam::Rot3::Logmap(d.rotation()).norm() * 180.0 / M_PI >
              tuning.loop_rival.min_turn_deg) {
        if (torn.insert(f).second)
          torn_at += strprintf("%s%.1f m / %.0f deg apart on floor %d (kf %lu and kf %lu)",
                               torn_at.empty() ? "" : ", ", d.translation().norm(),
                               gtsam::Rot3::Logmap(d.rotation()).norm() * 180.0 / M_PI, f,
                               static_cast<unsigned long>(it->second.first),
                               static_cast<unsigned long>(cand));
      }
    };
    // Kept on its floor, the session is also near where it was lost: no farther than the body
    // could go blind. Its keyframe before the loss, which the place recognition never offers (the
    // most recent places are not candidates), is tried first, from where the odometry puts the
    // session; a place farther than that reach is another that looks the same (audit PIPE-01: a
    // corridor's bay 16 m along, a ring building's side across it, both after 4 s blind).
    const std::optional<double> reach = same_floor ? pending_reach() : std::nullopt;
    const auto moved_to = [&](KeyframeId cand, const gtsam::Pose3& rel) {
      const gtsam::Pose3 T_odom_session =
          backend.pose_odom(cand) * rel * backend.keyframe(cur.id).T_odom_base.inverse();
      const gtsam::Point3 start = backend.keyframe(pending.kfs.front()).T_odom_base.translation();
      return (T_odom_session.transformFrom(start) - start).norm();
    };
    const auto reachable = [&](KeyframeId cand, const gtsam::Pose3& rel) {
      if (!reach) return true;
      const double moved = moved_to(cand, rel);
      if (moved <= *reach) return true;
      if (debug_channel("LOOPS"))
        log->log(LogLevel::Debug,
                 strprintf("relocalization kf %lu -> %lu: %.1f m from where the session was lost, "
                           "beyond the %.1f m it could go blind",
                           static_cast<unsigned long>(cur.id), static_cast<unsigned long>(cand),
                           moved, *reach));
      return false;
    };
    if (reach && lidar_reloc && admissible(*pending.kf_before) &&
        backend.has_keyframe(*pending.kf_before)) {
      const KeyframeId before = *pending.kf_before;
      const gtsam::Pose3 guess =
          backend.pose_odom(before).between(backend.keyframe(cur.id).T_odom_base);
      const auto reaches = [&](const gtsam::Pose3& rel) { return reachable(before, rel); };
      if (const auto rel = verify_lidar(cur, before, gtsam::Rot3(), nullptr, &guess, reaches))
        verified(before, *rel);
    }
    if (lidar_reloc) {
      const ScanContext sc = place_of(cur);
      // The floor the operator gave is the only candidate; the others are tried for what the
      // place says of it.
      const auto checks_given = [&](KeyframeId cand) {
        const FloorId f = backend.floor_of(cand);
        return pending.on_loaded_map && pending.floor_given && f >= 0 && f != pending.from_floor &&
               !pending.verified_elsewhere.count(f);
      };
      // The most recent places are this session's own, but for those of a map loaded: what the run
      // that saved it saw last, where the one that goes on with it starts.
      const KeyframeId before = same_floor           ? std::numeric_limits<KeyframeId>::max()
                                : anywhere || frozen ? loaded_kf_end
                                                     : KeyframeId{0};
      for (auto& [floor_key, db] : sc_db)
        for (const auto& c : db.query(sc, before))
          if (admissible(c.id)) {
            const auto reaches = [&](const gtsam::Pose3& rel) { return reachable(c.id, rel); };
            if (const auto rel =
                    verify_lidar(cur, c.id, turn_to(c, cur), nullptr, nullptr, reaches))
              verified(c.id, *rel);
          } else if (checks_given(c.id) && verify_lidar(cur, c.id, turn_to(c, cur), nullptr)) {
            pending.verified_elsewhere.insert(backend.floor_of(c.id));
          }
    }
    if (camera_reloc) {
      for (auto& [floor_key, db] : bow_db) {
        for (const auto& c : visual_candidates(db, *vis, cur.session, cur.stamp, 0.0)) {
          if (!admissible(c.id)) continue;
          auto rel = verify_visual(*vis, c);
          if (rel && modes.verify_loop_with_lidar && lidar_kf)
            rel = verify_lidar(cur, c.id, gtsam::Rot3(), nullptr, &*rel);
          if (rel && reachable(c.id, *rel)) verified(c.id, *rel);
        }
      }
    }
    if (frozen) {
      vote_frozen(cur, votes);
      return;
    }
    if (anywhere) {
      vote_on_map(cur, std::move(votes), same_floor, camera_reloc);
      return;
    }
    // A floor change unobservable (no height sensor sending all along the loss, blind for as long
    // as one takes): a place that verifies on the floor left only does not say the session is still
    // there. Floors built alike look the same at the same spot, and the floor left, the last one
    // seen, is the one such a place verifies on (re-audit C4: an elevator ride with the IMU silent
    // was "relocalized" on the floor it left, and 38 loops joined two real floors). The floor is
    // unknown: a floor of its own, as when the place verifies on two floors. Another floor alone
    // places it there; a run on a loaded map relocalizes on any floor (ADR-0146).
    if (!same_floor && !pending.on_loaded_map && found.size() == 1 &&
        found.begin()->first == pending.from_floor) {
      ++unknown_floor_relocalizations;
      log->log(LogLevel::Warn,
               strprintf("relocalization: the place verifies only on floor %d, the one left, but "
                         "a floor change could go unseen (blind %.1f s, no height sensor sending "
                         "all along): its floor is unknown, a floor of its own",
                         pending.from_floor, pending.blind_s));
      give_up_pending();
      return;
    }
    // Nor does a place of a third floor that an other floor has as well: the other's was not found
    // this time (audit C9: lost on the stairs from floor 1 to 2, all three built alike, and placed
    // on floor 0). The height the IMU measured tells them apart.
    if (!same_floor && !pending.on_loaded_map && !climb && found.size() == 1) {
      const auto& [f, match] = *found.begin();
      if (const auto other = alike_elsewhere(cur, match, lidar_reloc, camera_reloc)) {
        ++ambiguous_relocalizations;
        log->log(LogLevel::Warn,
                 strprintf("relocalization ambiguous: the place that verifies, on floor %d, is the "
                           "same on floor %d: the session is left unplaced, a floor of its own",
                           f, *other));
        give_up_pending();
        return;
      }
    }
    if (!torn.empty()) {
      // At two places of one floor: as at two floors, a later keyframe that verifies at one of
      // them only says the other's candidate was not found that time.
      ++ambiguous_relocalizations;
      log->log(LogLevel::Warn, "relocalization ambiguous: the place verifies at two places " +
                                   torn_at + " (rooms built alike?): the session is not placed");
      pending.ambiguous = true;
      give_up_pending();
      return;
    }
    if (found.size() == 1 && same_floor && lidar_reloc) {
      // One place verifies, but the map has it more than once: a bay of a corridor built alike,
      // and the session may be in one the map does not have. Not when the next one is farther than
      // the body could go blind (ADR-0272).
      const auto& [cand, rel] = found.begin()->second;
      const auto period = another_place(cur, cand, rel);
      if (period && (!reach || *period <= *reach + moved_to(cand, rel))) {
        ++ambiguous_relocalizations;
        log->log(LogLevel::Warn,
                 strprintf("relocalization ambiguous: the place that verifies (kf %lu) repeats "
                           "%.1f m away on floor %d (a corridor's bays built alike?): the session "
                           "is not placed",
                           static_cast<unsigned long>(cand), *period, found.begin()->first));
        pending.ambiguous = true;
        give_up_pending();
        return;
      }
    }
    if (found.size() == 1) {
      const auto& [target, match] = *found.begin();
      place_pending_on(target, match.first, cur.id, match.second);
      return;
    }
    if (found.size() > 1) {
      // On two floors or more: floors built alike are told apart by a height sensor, not by a
      // later place that verifies on one of them only, which says only that the other's candidate
      // was not found that time (audit PIPE-04: ambiguous between floors 0 and 1 for a few
      // keyframes, then placed on floor 1 by one, a storey off, and 25 loops followed).
      ++ambiguous_relocalizations;
      std::string floors;
      for (const auto& [f, m] : found) floors += (floors.empty() ? "" : ", ") + std::to_string(f);
      log->log(LogLevel::Warn, "relocalization ambiguous: the place verifies on floors " + floors +
                                   ": the session is left unplaced, a floor of its own");
      give_up_pending();
      return;
    }
    if (static_cast<int>(pending.kfs.size()) >= tuning.pending_keyframes_for_new_floor)
      give_up_pending();
  }

  /// How well a keyframe's cloud fits another's, started from `init` (LiDAR to LiDAR).
  struct CloudFit {
    double fitness = 0.0, error = 0.0;
    gtsam::Pose3 T_cand_kf;  ///< LiDAR to LiDAR
  };
  std::optional<CloudFit> cloud_fit(const KeyframeInput& kf, KeyframeId cand,
                                    gtsam::Pose3 init) const {
    const auto* target = backend.cloud(cand);
    if (!target || kf.cloud.empty()) return std::nullopt;
    if (tuning.lidar.planar_scan)
      init = gtsam::Pose3(gtsam::Rot3::Yaw(init.rotation().yaw()),
                          gtsam::Point3(init.x(), init.y(), 0.0));
    const auto clouds = LidarFrontend::prepare_clouds(*target, kf.cloud, tuning.lidar);
    const auto out = LidarFrontend::register_clouds(*clouds, init, tuning.lidar);
    return CloudFit{out.quality.fitness, out.mean_error, out.T_target_source};
  }

  /// Another floor that looks the same where the session was found: about as well as the session
  /// fits there, which is not the bar of a loop, that a floor built alike misses by a hair.
  std::optional<FloorId> alike_elsewhere(const KeyframeInput& cur,
                                         const std::pair<KeyframeId, gtsam::Pose3>& match,
                                         bool by_lidar, bool by_camera) const {
    const KeyframeId id = match.first;
    const KeyframeInput& kf = backend.keyframe(id);
    const FloorId own = backend.floor_of(id);
    if (by_lidar && !kf.cloud.empty()) {
      constexpr double kAsWell = 2.0;
      const gtsam::Pose3 T_lc = ext.T_base_lidar;
      const auto here = cloud_fit(cur, id, T_lc.inverse() * match.second * T_lc);
      const double bar = std::max(tuning.loop_max_mean_error, here ? kAsWell * here->error : 0.0);
      const auto alike = [&](KeyframeId k, const gtsam::Pose3& init) {
        const auto fit = cloud_fit(kf, k, init);
        if (fit && debug_channel("LOOPS"))
          log->log(LogLevel::Debug,
                   strprintf("alike? kf %lu on %lu: fitness=%.3f mean_error=%.3f (max %.3f)",
                             static_cast<unsigned long>(id), static_cast<unsigned long>(k),
                             fit->fitness, fit->error, bar));
        return fit && fit->fitness >= tuning.loop_min_fitness && fit->error <= bar;
      };
      // Above or below it first, as the odometry stacks them, then wherever it looks the same.
      constexpr double kNear = 3.0;  // m
      const gtsam::Pose3 at = backend.pose_odom(id);
      std::map<FloorId, std::pair<double, KeyframeId>> nearest;
      for (const auto& k : backend.keyframe_ids()) {
        const FloorId f = backend.floor_of(k);
        if (f < 0 || f == own || !backend.cloud(k)) continue;
        const double d = (backend.pose_odom(k).translation() - at.translation()).head<2>().norm();
        const auto n = nearest.emplace(f, std::pair{d, k}).first;
        if (d < n->second.first) n->second = {d, k};
      }
      for (const auto& [f, n] : nearest) {
        if (n.first > kNear) continue;
        const gtsam::Pose3 p = backend.pose_odom(n.second);
        const gtsam::Pose3 guess = gtsam::Pose3(p.rotation(), {p.x(), p.y(), at.z()}).between(at);
        if (alike(n.second, T_lc.inverse() * guess * T_lc)) return f;
      }
      const ScanContext sc = place_of(kf);
      for (const auto& [f, db] : sc_db)
        if (f != own)
          for (const auto& c : db.query(sc))
            if (alike(c.id, gtsam::Pose3(turn_to(c, kf), gtsam::Point3(0, 0, 0)))) return f;
    }
    const auto vis = visual_kf.find(id);
    if (by_camera && vis != visual_kf.end())
      for (const auto& [f, db] : bow_db)
        if (f != own)
          for (const auto& c : visual_candidates(db, vis->second, kf.session, kf.stamp, 0.0))
            if (verify_visual(vis->second, c)) return f;
    return std::nullopt;
  }

  /// One vote a keyframe for each placement, whichever keyframe of the map gave it: the first
  /// verified (the keyframe before the loss, then the place recognition's best). The placement each
  /// index of `hs` was voted for with.
  std::map<size_t, const Vote*> count_votes(std::vector<Hypothesis>& hs, int now,
                                            const KeyframeInput& cur,
                                            const std::vector<Vote>& votes) const {
    std::map<size_t, const Vote*> voted;  // hypothesis -> this keyframe's vote
    for (const auto& v : votes) {
      const gtsam::Pose3 T =
          backend.pose_odom(v.cand) * v.rel * backend.keyframe(cur.id).T_odom_base.inverse();
      size_t i = 0;
      for (; i < hs.size(); ++i) {
        if (hs[i].floor != v.floor) continue;
        const gtsam::Pose3 d = hs[i].T_odom_session.between(T);
        if (d.translation().norm() <= tuning.loop_rival.min_offset &&
            gtsam::Rot3::Logmap(d.rotation()).norm() * 180.0 / M_PI <=
                tuning.loop_rival.min_turn_deg)
          break;
      }
      if (i == hs.size()) hs.push_back({v.floor, T, 0, now});
      if (voted.emplace(i, &v).second) {
        const gtsam::Point3 at = backend.keyframe(cur.id).T_odom_base.translation();
        if (!hs[i].first_at) hs[i].first_at = at;
        hs[i].spread = std::max(hs[i].spread, (at - hs[i].first_at.value_or(at)).norm());
        if (hs[i].last_kf != cur.id) ++hs[i].votes;
        hs[i].last_kf = cur.id;
        hs[i].last_try = now;
        hs[i].T_odom_session = T;  // the latest: it follows the odometry's drift
      }
    }
    return voted;
  }
  /// The most voted placement (hs not empty), and the votes of the next.
  static std::pair<size_t, int> most_voted(const std::vector<Hypothesis>& hs) {
    size_t best = 0;
    for (size_t i = 1; i < hs.size(); ++i)
      if (hs[i].votes > hs[best].votes) best = i;
    int second = 0;
    for (size_t i = 0; i < hs.size(); ++i)
      if (i != best) second = std::max(second, hs[i].votes);
    return {best, second};
  }
  /// A placement no keyframe voted for lately is forgotten.
  void forget_unvoted(std::vector<Hypothesis>& hs, int now) const {
    const int keep = 2 * std::max(1, tuning.pending_keyframes_for_new_floor);
    hs.erase(std::remove_if(hs.begin(), hs.end(),
                            [&](const Hypothesis& h) { return now - h.last_try > keep; }),
             hs.end());
  }

  /// The loop that places a session no relocalization placed (ADR-0204), from every loop of this
  /// keyframe with the sessions before that the graph allows. The link to them is weak: it allows
  /// a room built alike 20 m away as well, and the first loop that verified placed the session.
  /// Loops that put it at one place do; once two places fit, the one where `frozen_confirmations`
  /// keyframes verify, twice as many as at any other.
  std::optional<Vote> placing_loop(const KeyframeInput& cur, const std::vector<Vote>& votes) {
    Unplaced& u = unplaced_sessions.at(cur.session);
    const int now = ++u.tries;
    const auto voted = count_votes(u.hypotheses, now, cur, votes);
    if (u.by_ride) return loop_after_ride(u, now, voted);
    if (u.anywhere) {
      const auto placed = agreed(u.hypotheses, voted, tuning.frozen_confirmations, by_lidar(cur));
      forget_unvoted(u.hypotheses, now);
      return placed;
    }
    if (!u.ambiguous && voted.size() > 1) {
      u.ambiguous = true;
      log->log(LogLevel::Warn,
               "loop closure ambiguous: a session not relocalized fits two places of its floor "
               "(rooms built alike?): it is placed where more of its keyframes verify");
    }
    std::optional<Vote> placed;
    if (!voted.empty()) {
      const auto [best, second] = most_voted(u.hypotheses);
      const auto it = voted.find(best);
      if (it != voted.end() &&
          (!u.ambiguous || (u.hypotheses[best].votes >= tuning.frozen_confirmations &&
                            u.hypotheses[best].votes >= 2 * second)))
        placed = *it->second;
    }
    forget_unvoted(u.hypotheses, now);
    return placed;
  }
  /// The first loop of a session back on a floor by a ride followed all along (ADR-0210): one that
  /// puts it where the ride did is taken; elsewhere, `frozen_confirmations` keyframes must put it
  /// there, twice as many as where the ride did.
  std::optional<Vote> loop_after_ride(Unplaced& u, int now,
                                      const std::map<size_t, const Vote*>& voted) {
    u.hypotheses.front().last_try = now;  // the ride's is not forgotten
    std::optional<Vote> placed;
    if (const auto ride = voted.find(0); ride != voted.end()) {
      placed = *ride->second;
    } else if (!voted.empty()) {
      const auto [best, second] = most_voted(u.hypotheses);
      const int votes = u.hypotheses[best].votes;
      const auto it = voted.find(best);
      if (it != voted.end() && votes >= tuning.frozen_confirmations && votes >= 2 * second) {
        placed = *it->second;
      } else if (!u.contested) {
        u.contested = true;
        const gtsam::Pose3 d = u.hypotheses.front().T_odom_session.between(
            u.hypotheses[voted.begin()->first].T_odom_session);
        log->log(LogLevel::Info,
                 strprintf("the first loop after the ride puts the robot elsewhere than the ride "
                           "(%.1f m, %.0f deg): it waits for others to agree",
                           d.translation().norm(),
                           gtsam::Rot3::Logmap(d.rotation()).norm() * 180.0 / M_PI));
      }
    }
    forget_unvoted(u.hypotheses, now);
    return placed;
  }
  /// A loop between two sessions is a vote for the place of `cur`'s, not placed yet; its own
  /// keyframes place nothing.
  bool votes_for_place(const KeyframeInput& cur, KeyframeId cand) const {
    return unplaced_sessions.count(cur.session) > 0 &&
           backend.keyframe(cand).session != cur.session;
  }
  /// The place of a session whose scans fit two is not known: another session's keyframe that
  /// looks like one of its own does not say which.
  bool of_unknown_place(const KeyframeInput& cur, KeyframeId cand) const {
    const SessionId other = backend.keyframe(cand).session;
    return other != cur.session && ambiguous_session(other) &&
           !unplaced_sessions.count(cur.session);
  }
  void add_placing_loop(const KeyframeInput& cur, std::vector<Vote> votes) {
    // A place the map has more than once does not say where the session is (ADR-0272). A ride that
    // placed it says which of them.
    if (unplaced_sessions.count(cur.session) && unplaced_sessions.at(cur.session).anywhere)
      check_votes(unplaced_sessions.at(cur.session).hypotheses,
                  unplaced_sessions.at(cur.session).tries, cur, votes, /*floors=*/false);
    else if (!votes.empty() && !unplaced_sessions.at(cur.session).by_ride && !cur.cloud.empty())
      votes.erase(std::remove_if(
                      votes.begin(), votes.end(),
                      [&](const Vote& v) { return another_place(cur, v.cand, v.rel).has_value(); }),
                  votes.end());
    if (votes.empty()) return;
    const auto v = placing_loop(cur, votes);
    if (!v || !backend.add_loop(v->cand, cur.id, v->rel, /*consistency_checked=*/true)) return;
    since_loop = 0;
    if (unplaced_sessions.at(cur.session).anywhere && !localized_at) localized_at = cur.stamp;
    log->log(LogLevel::Info, unplaced_sessions.at(cur.session).by_ride
                                 ? "loop closure accepted"
                                 : "loop closure accepted: it places a session not relocalized");
    // Tied to a session that is not placed itself, it is placed with it only.
    const auto other = unplaced_sessions.find(backend.keyframe(v->cand).session);
    if (other == unplaced_sessions.end())
      unplaced_sessions.erase(cur.session);
    else
      unplaced_sessions[cur.session] =
          Unplaced{other->second.ambiguous, {}, 0, unplaced_sessions.at(cur.session).first_kf};
  }

  /// A frozen map's relocalization (ADR-0192): each keyframe's verified places are votes for where
  /// they put the session, a floor and a placement (within `loop_rival` of each other). The session
  /// is placed where `frozen_confirmations` keyframes voted, twice as many as for any other
  /// placement; after the place verified on several floors together (floors built alike, unless
  /// the floor is given), `frozen_alike_confirmations`. Nothing moves a frozen map's placement
  /// back, so one keyframe does not decide: out of a Summit's elevator one placed it 2-3 m off, the
  /// loops after were refused against it and the pose ran 14 m off along a corridor; floors alike
  /// in an elevator hall verify on one floor at a time, and the wrong one five keyframes in a row.
  void vote_frozen(const KeyframeInput& cur, const std::vector<Vote>& votes) {
    auto& hs = pending.hypotheses;
    const int now = ++pending.tries;
    std::set<FloorId> floors;
    for (const auto& v : votes) floors.insert(v.floor);
    if (floors.size() > 1 && !pending.floor_given) {
      ++ambiguous_relocalizations;
      pending.alike.insert(floors.begin(), floors.end());
      if (!pending.alike_said) {
        pending.alike_said = true;
        log->log(
            LogLevel::Warn,
            strprintf("frozen map: the place verifies on floors %s (floors built alike?): the "
                      "robot is placed where %d keyframes verify, twice as many as anywhere "
                      "else, or on the floor given (`output.start_floor`, ~/mark_floor_change)",
                      floor_list(floors).c_str(), tuning.frozen_alike_confirmations));
      }
    }
    const auto voted = count_votes(hs, now, cur, votes);
    if (!hs.empty()) {
      const auto [best, second] = most_voted(hs);
      const bool alike = !pending.floor_given && !pending.alike.empty();
      const int needed = alike ? tuning.frozen_alike_confirmations : tuning.frozen_confirmations;
      if (debug_channel("LOOPS"))
        log->log(LogLevel::Debug,
                 strprintf("frozen map: kf %lu: %zu placement(s); the most voted on floor %d, %d "
                           "keyframe(s) (needed %d), the next %d",
                           static_cast<unsigned long>(cur.id), hs.size(), hs[best].floor,
                           hs[best].votes, needed, second));
      // Placed by this keyframe's vote, in the odometry's frame as it is now: placed by an earlier
      // voter's, the session took the tilt the frontend's restart after a ride had levelled off
      // since (2.4 m of height 60 m on).
      const auto it = voted.find(best);
      if (it != voted.end() && hs[best].votes >= needed && hs[best].votes >= 2 * second) {
        const Vote& v = *it->second;
        if (alike || second > 0)
          log->log(LogLevel::Info,
                   strprintf("frozen map: placed on floor %d, where %d keyframes verified (%d at "
                             "any other place)",
                             v.floor, hs[best].votes, second));
        say_floor_unchecked();
        place_pending_on(v.floor, v.cand, cur.id, v.rel);
        return;
      }
    }
    forget_unvoted(hs, now);
    if (static_cast<int>(pending.kfs.size()) >= tuning.pending_keyframes_for_new_floor)
      give_up_pending();
  }

  // ---------------- a run that goes on with a map (ADR-0283) ----------------

  bool same_placement(FloorId fa, const gtsam::Pose3& a, FloorId fb, const gtsam::Pose3& b) const {
    const gtsam::Pose3 d = a.between(b);
    return fa == fb && d.translation().norm() <= tuning.loop_rival.min_offset &&
           gtsam::Rot3::Logmap(d.rotation()).norm() * 180.0 / M_PI <=
               tuning.loop_rival.min_turn_deg;
  }
  /// The mean residual of `cur` on the run's own keyframes `apart` m from it or the next farther:
  /// what a right place leaves of its scan. The least of a few, as a scan taken in a turn fits
  /// none. 0 without any.
  double own_error(const KeyframeInput& cur, double apart) const {
    constexpr int kFew = 3;
    const gtsam::Pose3 T_odom = backend.keyframe(cur.id).T_odom_base;
    const auto residual = [&](KeyframeId k) {
      const gtsam::Pose3 rel = backend.keyframe(k).T_odom_base.between(T_odom);
      const auto fit = cloud_fit(cur, k, ext.T_base_lidar.inverse() * rel * ext.T_base_lidar);
      return fit ? fit->error : 0.0;
    };
    std::optional<std::pair<double, KeyframeId>> farthest;
    double least = 0.0;
    int seen = 0;
    for (KeyframeId k = cur.id; k > loaded_kf_end && seen < kFew;) {
      --k;
      if (!backend.has_keyframe(k) || !backend.cloud(k)) continue;
      if (backend.keyframe(k).session != cur.session) break;
      const double d =
          (backend.keyframe(k).T_odom_base.translation() - T_odom.translation()).norm();
      if (!farthest || d > farthest->first) farthest = {d, k};
      if (d < apart) continue;
      ++seen;
      const double e = residual(k);
      if (e > 0.0 && (least == 0.0 || e < least)) least = e;
    }
    return seen == 0 && farthest ? residual(farthest->second) : least;
  }
  /// The votes of `cur` for where a run on a loaded map is, one for each placement. By the LiDAR
  /// every placement is looked at with each keyframe, those its scan also fits included (the
  /// opposite corner of a ring): where one puts `cur` beside a keyframe of the map, how its scan
  /// fits there tells it from the others and from a place the map does not have (`agreed`).
  void check_votes(std::vector<Hypothesis>& hs, int now, const KeyframeInput& cur,
                   std::vector<Vote>& votes, bool floors) const {
    const gtsam::Pose3 T_odom = backend.keyframe(cur.id).T_odom_base;
    const gtsam::Pose3 T_lc = ext.T_base_lidar;
    const auto placement = [&](const Vote& v) {
      return backend.pose_odom(v.cand) * v.rel * T_odom.inverse();
    };
    constexpr double kBeside = 2.0;  // m: what the one sees, the other does
    std::vector<Vote> one_each;
    for (const Vote& v : votes)
      if (std::none_of(one_each.begin(), one_each.end(), [&](const Vote& o) {
            return same_placement(o.floor, placement(o), v.floor, placement(v));
          }))
        one_each.push_back(v);
    votes.clear();
    if (!by_lidar(cur)) {
      votes = std::move(one_each);
      return;
    }
    const auto look_at = [&](FloorId f, const gtsam::Pose3& T) {
      for (const Hypothesis& h : hs)
        if (same_placement(h.floor, h.T_odom_session, f, T)) return;
      hs.push_back({f, T, 0, now});
    };
    for (const Vote& v : one_each) {
      const Repeats& other = place_repeats(v.cand);
      // A row of bays may go on past the map: it says what the robot sees, not where it is.
      if (other.period) continue;
      votes.push_back(v);
      look_at(v.floor, placement(v));
      for (const auto& t : other.turned)
        look_at(v.floor, backend.pose_odom(t.kf) * t.from_kf * v.rel * T_odom.inverse());
      if (!floors) continue;
      const gtsam::Pose3 at = placement(v) * T_odom;
      const double over = at.z() - backend.pose_odom(v.cand).z();
      for (FloorId g : backend.floors()) {
        if (g == v.floor || unplaced.count(g)) continue;
        if (const auto k = nearest_over(g, at.translation().head<2>(), kBeside))
          look_at(g,
                  gtsam::Pose3(at.rotation(), {at.x(), at.y(), backend.pose_odom(*k).z() + over}) *
                      T_odom.inverse());
      }
    }
    const auto walls = walls_of(cur);
    constexpr double kStep = 0.5;  // m
    std::map<int, double> own_at;  // its own residual, by how many steps the other scan is off
    for (Hypothesis& h : hs) {
      // One that is not it by now is looked at now and then: each look costs two registrations.
      constexpr int kSure = 8, kSeldom = 4;
      constexpr double kNotIt = 0.15;  // of the walls missing
      const auto before = h.fit(static_cast<size_t>(tuning.continued_latest));
      if (before.looks >= kSure && before.missing > kNotIt && now % kSeldom != 0) continue;
      const gtsam::Pose3 at = h.T_odom_session * T_odom;
      std::optional<KeyframeId> beside;
      double nearest = kBeside;
      for (KeyframeId k : backend.floor(h.floor).keyframe_ids()) {
        if (k >= loaded_kf_end || !backend.cloud(k)) continue;
        const double d = (backend.pose_odom(k).translation() - at.translation()).norm();
        if (d < nearest) {
          nearest = d;
          beside = k;
        }
      }
      if (!beside) continue;  // where the map has nothing, it says nothing
      const int apart = static_cast<int>(std::lround(nearest / kStep));
      auto known = own_at.find(apart);
      if (known == own_at.end()) known = own_at.emplace(apart, own_error(cur, apart * kStep)).first;
      const double own = known->second;
      const auto fit =
          cloud_fit(cur, *beside, T_lc.inverse() * backend.pose_odom(*beside).between(at) * T_lc);
      if (!fit || own <= 0.0) continue;
      const Vote v{h.floor, *beside, T_lc * fit->T_cand_kf * T_lc.inverse()};
      constexpr double kElsewhere = 3.0;  // it fits none, or a place beside this one
      const bool there = fit->fitness >= tuning.loop_min_fitness && fit->error > 0.0 &&
                         same_placement(h.floor, h.T_odom_session, v.floor, placement(v));
      constexpr double kLeast = 0.05;  // below it a residual is how the scans sample the walls
      const double ratio = std::max(fit->error, kLeast) / std::max(own, kLeast);
      const double times = there ? ratio : std::max(kElsewhere, ratio);
      h.last_try = now;
      const WallMatch seen = walls_on(walls, h.floor, backend.pose_odom(*beside) * v.rel * T_lc);
      const double missing = there ? seen.missing : 1.0;
      constexpr size_t kKept = 200;
      h.looks.push_front({T_odom.translation(), times, missing, seen.denied, there});
      if (h.looks.size() > kKept) h.looks.pop_back();
      h.recognised = h.recognised || recognised(h);
      const auto sofar = h.fit(static_cast<size_t>(tuning.continued_latest));
      if (debug_channel("LOOPS"))
        log->log(LogLevel::Debug,
                 strprintf("kf %lu at %.1f %.1f %.0f deg of floor %d: mean_error=%.3f on the map "
                           "%.1f m off, %.3f on its own: in all, %.2f times; %.3f of its walls "
                           "missing: %.3f; denied %.3f: %.3f",
                           static_cast<unsigned long>(cur.id), at.x(), at.y(),
                           at.rotation().yaw() * 180.0 / M_PI, h.floor, fit->error, nearest, own,
                           sofar.times, missing, sofar.missing, seen.denied, sofar.denied));
      if (there &&
          (missing <= tuning.continued_max_missing ||
           fit->error <= std::max(tuning.loop_max_mean_error, own)) &&
          std::none_of(votes.begin(), votes.end(), [&](const Vote& o) {
            return same_placement(h.floor, h.T_odom_session, o.floor, placement(o));
          }))
        votes.push_back(v);
    }
  }
  /// What the map loaded has around `at`, seen from a few of its places, in the floors' odometry
  /// frame: one scan does not see behind what stood beside it.
  std::vector<PlacedScan> map_around(FloorId f, const gtsam::Point3& at) const {
    constexpr double kAround = 4.0, kApart = 0.5;  // m
    constexpr size_t kPlaces = 6;
    std::vector<std::pair<double, KeyframeId>> near;
    for (KeyframeId k : backend.floor(f).keyframe_ids()) {
      if (k >= loaded_kf_end || !backend.cloud(k)) continue;
      const double d = (backend.pose_odom(k).translation() - at).norm();
      if (d < kAround) near.emplace_back(d, k);
    }
    std::sort(near.begin(), near.end());
    std::vector<PlacedScan> taken;
    for (const auto& [d, k] : near) {
      if (taken.size() == kPlaces) break;
      const gtsam::Pose3 T = backend.pose_odom(k) * ext.T_base_lidar;
      if (std::any_of(taken.begin(), taken.end(), [&](const PlacedScan& t) {
            return (t.T.translation() - T.translation()).norm() < kApart;
          }))
        continue;
      taken.push_back({backend.cloud(k), iso(T)});
    }
    return taken;
  }
  /// The walls a keyframe saw, in its cloud's frame.
  std::vector<Eigen::Vector3f> walls_of(const KeyframeInput& kf) const {
    const gtsam::Rot3 R = (kf.T_odom_base * ext.T_base_lidar).rotation();
    return wall_points(kf.cloud, R.unrotate(gtsam::Point3(0, 0, 1)), tuning.wall_match);
  }
  /// What floor `f` says of them, their cloud at `T_odom_lidar`.
  WallMatch walls_on(const std::vector<Eigen::Vector3f>& walls, FloorId f,
                     const gtsam::Pose3& T_odom_lidar) const {
    return match_walls(walls, iso(T_odom_lidar), map_around(f, T_odom_lidar.translation()),
                       tuning.wall_match);
  }
  static Eigen::Isometry3d iso(const gtsam::Pose3& p) { return Eigen::Isometry3d(p.matrix()); }
  /// The map has the walls the run sees, and they fit about as well as its own.
  bool recognised(const Hypothesis& h, const SystemTuning::Recognised& r) const {
    const size_t n = h.over(r.metres);
    if (n == 0) return false;
    const auto fit = h.fit(std::max(n, static_cast<size_t>(tuning.continued_latest)));
    return fit.looks >= r.looks && fit.missing <= r.missing && fit.times <= r.times;
  }
  /// In any of the ways of `continued_recognised`.
  bool recognised(const Hypothesis& h) const {
    return std::any_of(tuning.continued_recognised.begin(), tuning.continued_recognised.end(),
                       [&](const SystemTuning::Recognised& r) { return recognised(h, r); });
  }
  bool by_lidar(const KeyframeInput& cur) const {
    return lidar_fe && modes.odometry == OdometrySource::Lidar && !cur.cloud.empty();
  }
  /// The vote of this keyframe for the placement the others agree with: `needed` keyframes of
  /// several spots. By the LiDAR, where their scans fit as well as they fit each other, and
  /// clearly better than at any other placement: where the map has not been, the run sees a place
  /// like one it has (the other side of a ring of corridors), and it fits there not quite as well.
  /// By the camera, twice as many as at any other.
  std::optional<Vote> agreed(const std::vector<Hypothesis>& hs,
                             const std::map<size_t, const Vote*>& voted, int needed, bool lidar,
                             std::optional<std::pair<FloorId, FloorId>>* alike = nullptr) const {
    if (hs.empty()) return std::nullopt;
    size_t best = most_voted(hs).first;
    const auto lately = [&](const Hypothesis& h) {
      return h.fit(static_cast<size_t>(tuning.continued_latest));
    };
    const auto there = [&](const Hypothesis& h) {
      return h.recognised && (recognised(h) || recognised(h, tuning.continued_still));
    };
    if (lidar)
      for (const auto& [i, v] : voted)
        if (there(hs[i]) && (!there(hs[best]) || lately(hs[i]).times < lately(hs[best]).times))
          best = i;
    const Hypothesis& h = hs[best];
    bool clear = !lidar || there(h);
    int second = 0;
    for (size_t i = 0; i < hs.size(); ++i) {
      if (i == best) continue;
      second = std::max(second, hs[i].votes);
      // Another is ruled out where the walls are not in the map. On another floor, only if in most
      // of its looks the map saw through where they are: of a floor just reached it has little
      // yet, and where its stairs end a scan does not fit well.
      const auto fit = lately(hs[i]);
      if (!lidar || !clear || fit.looks == 0) continue;
      clear = fit.missing > tuning.continued_max_missing && !there(hs[i]);
      if (clear && hs[i].floor != h.floor) {
        const auto [agree, deny] =
            hs[i].for_and_against(tuning.continued_max_missing, tuning.continued_max_denied,
                                  tuning.continued_says_nothing);
        clear = deny > 0 && deny >= tuning.continued_denied_times * agree;
      }
      if (!clear && alike && hs[i].floor != h.floor) *alike = {h.floor, hs[i].floor};
    }
    if (!lidar) clear = h.votes >= 2 * second;
    if (debug_channel("LOOPS"))
      log->log(LogLevel::Debug,
               strprintf("on the map: %zu placement(s); the best on floor %d, %d keyframe(s) over "
                         "%.1f m (needed %d), %.2f times their own residual, %.3f of the walls "
                         "missing: %s",
                         hs.size(), h.floor, h.votes, h.spread, needed, lately(h).times,
                         lately(h).missing, clear ? "clear" : "not clear"));
    const auto it = voted.find(best);
    if (it == voted.end() || !clear || h.votes < needed ||
        (!lidar && h.spread < tuning.continued_vote_spread))
      return std::nullopt;
    return *it->second;
  }

  /// Floor `f` is not `g` where both are mapped: their keyframes over each other do not fit, in two
  /// places at least and more than do.
  bool told_apart(FloorId f, FloorId g) const {
    const auto key = std::minmax(f, g);
    const auto known = floors_apart.find(key);
    if (known != floors_apart.end()) return known->second;
    bool& apart = floors_apart[key];
    if (unplaced.count(f) || unplaced.count(g)) return apart;  // where they are is not known
    constexpr double kOver = 1.5, kSpot = 3.0;                 // m
    constexpr int kSpots = 8;
    const gtsam::Pose3 T_lc = ext.T_base_lidar;
    std::vector<Eigen::Vector2d> looked;
    int differ = 0, alike = 0;
    for (KeyframeId a : backend.floor(f).keyframe_ids()) {
      if (static_cast<int>(looked.size()) >= kSpots) break;
      const gtsam::Pose3 A = backend.pose_odom(a);
      const Eigen::Vector2d at = A.translation().head<2>();
      if (!backend.cloud(a) || !places.count(a) ||
          std::any_of(looked.begin(), looked.end(),
                      [&](const Eigen::Vector2d& l) { return (l - at).norm() < kSpot; }))
        continue;
      const auto b = nearest_over(g, at, kOver);
      if (!b) continue;
      looked.push_back(at);
      const gtsam::Pose3 B = backend.pose_odom(*b);
      const gtsam::Pose3 rel = gtsam::Pose3(B.rotation(), {B.x(), B.y(), A.z()}).between(A);
      const auto fit = cloud_fit(backend.keyframe(a), *b, T_lc.inverse() * rel * T_lc);
      if (!fit) continue;
      const WallMatch seen = walls_on(walls_of(backend.keyframe(a)), g, B * T_lc * fit->T_cand_kf);
      if (seen.missing > tuning.continued_max_missing && seen.denied > tuning.continued_max_denied)
        ++differ;
      else if (seen.missing <= tuning.continued_max_missing)
        ++alike;
    }
    apart = differ >= 2 && differ > alike;
    log->log(LogLevel::Debug,
             strprintf("floors %d and %d: %d place(s) alike, %d not", f, g, alike, differ));
    return apart;
  }
  mutable std::map<std::pair<FloorId, FloorId>, bool> floors_apart;
  /// The keyframe of floor `f` nearest to `at` on the plan, `within` m; one that is a place.
  std::optional<KeyframeId> nearest_over(FloorId f, const Eigen::Vector2d& at,
                                         double within) const {
    std::optional<KeyframeId> best;
    for (KeyframeId k : backend.floor(f).keyframe_ids()) {
      if (!backend.cloud(k) || !places.count(k)) continue;
      const double d = (backend.pose_odom(k).translation().head<2>() - at).norm();
      if (d > within) continue;
      within = d;
      best = k;
    }
    return best;
  }
  /// Another floor of the map the run may be on as well as on the one where its place was found:
  /// one that looks the same there, or that the map does not have there and does not show to be
  /// built otherwise. A restart just up the stairs found the floor below, the only one mapped so
  /// far, and two floors were one (audit K12).
  std::optional<FloorId> other_floor(const KeyframeInput& cur, const Vote& v,
                                     bool by_camera) const {
    // By the LiDAR, the floors mapped there are placements looked at as any other (`check_votes`).
    if (!by_lidar(cur))
      if (const auto f = alike_elsewhere(cur, {v.cand, v.rel}, !cur.cloud.empty(), by_camera))
        return f;
    const Eigen::Vector2d at = backend.pose_odom(v.cand).translation().head<2>();
    constexpr double kThere = 3.0;  // m, as alike_elsewhere looks
    for (FloorId g : backend.floors()) {
      if (g == v.floor) continue;
      const bool mapped =
          !unplaced.count(g) && !unplaced.count(v.floor) && nearest_over(g, at, kThere).has_value();
      if (!mapped && !told_apart(v.floor, g)) return g;
    }
    return std::nullopt;
  }

  /// A run that goes on with a map is placed where several of its keyframes, apart from each other,
  /// agree that it is, and nowhere else: one keyframe placed it on the other side of a ring of
  /// corridors, 16 m off and turned round, and everything it mapped with it (audit K11). Until then
  /// it waits, a while longer while there is a placement to confirm.
  void vote_on_map(const KeyframeInput& cur, std::vector<Vote> votes, bool same_floor,
                   bool by_camera) {
    constexpr size_t kPatience = 4;      // times pending_keyframes_for_new_floor
    constexpr double kFarEnough = 30.0;  // m: floors built alike, and its own start, tell by then
    auto& hs = pending.hypotheses;
    const int now = ++pending.tries;
    pending.verified_given = pending.verified_given || !votes.empty();
    check_votes(hs, now, cur, votes, !same_floor);
    if (!same_floor) {
      std::vector<Vote> sure;
      for (const Vote& v : votes) {
        // Saved between two floors: the one it was going to may not be in the map.
        const auto other =
            loaded_mid_change ? std::optional<FloorId>(v.floor) : other_floor(cur, v, by_camera);
        if (!other) {
          sure.push_back(v);
          continue;
        }
        pending.alike.insert({v.floor, *other});
        say_alike(v.floor, *other);
      }
      votes = std::move(sure);
    }
    const auto voted = count_votes(hs, now, cur, votes);
    const bool alike = !same_floor && !pending.alike.empty();
    std::optional<std::pair<FloorId, FloorId>> both;
    if (const auto v = agreed(
            hs, voted, alike ? tuning.frozen_alike_confirmations : tuning.frozen_confirmations,
            by_lidar(cur), &both)) {
      say_floor_unchecked();
      place_pending_on(v->floor, v->cand, cur.id, v->rel);
      return;
    }
    if (both) say_alike(both->first, both->second);
    forget_unvoted(hs, now);
    const auto few = static_cast<size_t>(std::max(1, tuning.pending_keyframes_for_new_floor));
    if (pending.kfs.size() < (hs.empty() ? few : kPatience * few)) return;
    // On a floor of its own no loop places it any more, and on the one it stays on one that does
    // bends what it mapped until then. Nothing does on a map saved between two floors.
    if (hs.empty() || (loaded_mid_change && !same_floor) || pending_driven() >= kFarEnough)
      give_up_pending();
  }

  /// The run may be on floor `f` or on `g`: said once.
  void say_alike(FloorId f, FloorId g) {
    if (std::exchange(pending.alike_said, true)) return;
    ++ambiguous_relocalizations;
    log->log(LogLevel::Warn,
             loaded_mid_change
                 ? strprintf("a place of floor %d is seen, but the map was saved during a floor "
                             "change, and the floor it went to may look the same: give the floor "
                             "the run starts on (`output.start_floor`)",
                             f)
                 : strprintf("a place of floor %d is seen, but the run may be on floor %d as well "
                             "(floors built alike, or not mapped there): it is placed where the "
                             "map tells them apart, or on the floor given (`output.start_floor`)",
                             f, g));
  }
  /// How far the pending session has gone by its odometry, in metres.
  double pending_driven() const {
    double far = 0.0;
    for (size_t i = 1; i < pending.kfs.size(); ++i)
      far += (backend.keyframe(pending.kfs[i]).T_odom_base.translation() -
              backend.keyframe(pending.kfs[i - 1]).T_odom_base.translation())
                 .norm();
    return far;
  }

  /// The pending session's body stood while the IMU measured a floor change, and was out of sight
  /// for less than one takes on foot: it rode a cabin that opened no transition, one slower or
  /// gentler than rides are recognised by. Taken for the elevator it is, its height the IMU's.
  bool rode_unseen() {
    if (frozen || !pending.active || !pending.kf_before || pending.kfs.empty() ||
        pending.in_transition || pending.floor_given || !cfg.multifloor.enabled ||
        mgr.last_floor() != pending.from_floor || pending.baro_cues || !imu_live() ||
        pending.lost_at == 0 || pending.seen_at == 0)
      return false;
    if (pending.dark_from != 0 &&
        (pending.seen_at - pending.dark_from) * 1e-9 >= tuning.min_floor_change_s)
      return false;  // on foot, up stairs
    const auto c = witness.change(pending.lost_at, pending.seen_at, last_pose_stamp);
    if (!c || c->sigma > kKnownHeightSigmaM || !c->surely_over(half_storey())) return false;
    const FloorEvent ev = mgr.ride_found(c->dz, c->sigma);
    if (ev.kind == FloorEvent::Kind::None) return false;
    log->log(LogLevel::Info,
             strprintf("a ride found once over: %.1f m by the IMU in the %.0f s the "
                       "body stood",
                       c->dz, (pending.seen_at - pending.lost_at) * 1e-9));
    if (pending.dark_from != 0) lost_before_ride = {pending.dark_from, pending.seen_at};
    tr_frame = pending.floor_frame;
    event_stamp = last_pose_stamp;
    on_floor_event(ev);
    return true;
  }

  /// Relocalization gave up (enough keyframes without a match, or the end of the run): with height
  /// sensors the session stays on its floor, otherwise the change was unobservable and it gets a
  /// new floor.
  void give_up_pending() {
    if (rode_unseen()) return;
    if (frozen) {
      // A frozen map opens no floor and places no session it did not relocalize: the session keeps
      // trying, with its latest keyframes (ADR-0192).
      trim_pending();
      if (!pending.searching_said) {
        pending.searching_said = true;
        log->log(LogLevel::Warn, "frozen map: not localized yet; still trying");
      }
      return;
    }
    if (floor_kept()) {
      // Not relocalized, but the height sensors saw no change: a new session of the same floor.
      const FloorId f = pending.from_floor;
      if (pending.verified_given)
        say_floor_unchecked();
      else if (pending.floor_given && !pending.verified_elsewhere.empty())
        log->log(LogLevel::Warn,
                 strprintf("start floor %d: the place verified on floor(s) %s, never on floor %d: "
                           "is `output.start_floor` right? The run is kept on floor %d as given",
                           f, floor_list(pending.verified_elsewhere).c_str(), f, f));
      const bool cues = !blind_too_short();
      const double blind = pending.blind_s;  // commit_pending clears the session
      mgr.set_floor(f);
      keep_on_floor(f);
      log->log(LogLevel::Info,
               !cfg.multifloor.enabled
                   ? "relocalization failed: session kept on the only level (multifloor disabled)"
               : cues
                   ? "relocalization failed with height sensors active: session kept on its floor"
                   : strprintf("relocalization failed: blind %.1f s, too short for a floor change: "
                               "session kept on its floor",
                               blind));
      return;
    }
    open_own_floor();
  }
  /// The floor the operator gave looks as another does where the run is: nothing checks it.
  void say_floor_unchecked() {
    if (!pending.floor_given || pending.verified_elsewhere.empty()) return;
    log->log(LogLevel::Warn,
             strprintf("start floor %d: the place verifies on floor(s) %s as well (floors built "
                       "alike?): nothing checks the floor given (`output.start_floor`)",
                       pending.from_floor, floor_list(pending.verified_elsewhere).c_str()));
  }

  /// The pending session stays on floor `f`, where on it not known: its loops place it.
  void keep_on_floor(FloorId f) {
    const std::optional<KeyframeId> before =
        last_kf_on_floor.count(f) ? std::optional<KeyframeId>(last_kf_on_floor[f]) : std::nullopt;
    if (before) {
      // A run's first session on a loaded map may start anywhere on the floor, and one place that
      // verifies does not say where (ADR-0223): it is placed where several keyframes agree.
      const bool anywhere = anywhere_on_map();
      const bool ambiguous =
          pending.ambiguous || anywhere || ambiguous_session(backend.keyframe(*before).session);
      for (KeyframeId id : pending.kfs)
        unplaced_sessions[backend.keyframe(id).session] =
            Unplaced{ambiguous, {}, 0, pending.kfs.front(), false, false, anywhere};
      if (anywhere) {  // what its keyframes have said so far holds
        Unplaced& u = unplaced_sessions[backend.keyframe(pending.kfs.back()).session];
        u.hypotheses = pending.hypotheses;
        u.tries = pending.tries;
      }
    }
    commit_pending(f, before);
  }

  /// The pending session on a floor of its own, which nothing measured the way to: a new one, or
  /// `left`, which a floor change left and was opened as it started.
  void open_own_floor(std::optional<FloorId> left = std::nullopt) {
    const bool height_lost = pending.height_lost;  // commit_pending clears the session
    // Nothing of the run before it on a map loaded (its odometry starts where the map's frame is,
    // not where the run is): nothing ties the floor to the map's.
    const bool loaded = anywhere_on_map();
    const std::optional<double> climb = loaded ? std::nullopt : pending_climb(last_pose_stamp);
    const bool measured = climb && std::abs(*climb) > half_storey();
    const FloorId f = left     ? *left
                      : loaded ? mgr.open_unlinked_floor()
                               : mgr.open_new_floor(measured ? climb : std::nullopt);
    floor_known_at = last_pose_stamp;
    height_unknown.insert(f);
    TransitionRecord t;
    t.type = TransitionType::Unknown;
    t.from = pending.from_floor;
    t.to = f;
    // Without a keyframe of its own, one of the floor the transition is said to be from.
    t.kf_after = pending.kfs.empty() ? last_kf_on_floor[pending.from_floor] : pending.kfs.front();
    t.kf_before = pending.kf_before.value_or(t.kf_after);
    t.continuous_tracking = false;
    // nullopt without a prior nor an IMU
    t.delta_z = measured ? climb : cfg.multifloor.floor_height_prior;
    t.covariance = transition_covariance(TransitionType::Unknown, false);
    transitions.push_back(t);
    // Nor does anything place it in `map`, nor one left from a floor not placed (re-audit B-1,
    // ARQ-01: placed there all the same, 20 m off; ADR-0178).
    const bool unlinked = loaded || unplaced.count(pending.from_floor) > 0;
    if (unlinked) unplaced.insert(f);
    commit_pending(f, std::nullopt);
    log->log(LogLevel::Warn,
             height_lost
                 ? "the floor change's height was lost: opened a new floor (unobservable change)"
                 : "relocalization failed: opened a new floor (unobservable change)");
    log->log(LogLevel::Warn,
             strprintf("floor %d: its height above floor 0 is a guess (a storey above floor %d, "
                       "nothing measured it); the map marks it so until anchors or the fusion "
                       "measure it",
                       f, t.from));
    if (unlinked)
      log->log(LogLevel::Warn,
               strprintf("floor %d: nothing ties it to the map's floors (%s): it is not placed "
                         "in the map frame until anchors or the fusion place it",
                         f,
                         loaded ? "the run was not relocalized on the map loaded"
                                : "reached from a floor not placed"));
  }

  /// End of the run: nothing is left undecided, so that every keyframe ends in the map (audit
  /// AUD-022: a transition still open when the run ended left 307 of 328 keyframes out). An open
  /// transition is decided as when its time limit runs out; a session still pending is given up on
  /// as when relocalization gives up.
  void resolve_at_end() {
    if (mgr.state() == FloorState::InTransition) {
      const FloorEvent ev = mgr.finish();
      if (ev.kind == FloorEvent::Kind::TransitionEnded) {
        log->log(LogLevel::Info, "end of the run with a floor transition open: decided now");
        // Its arrival as decided: a level reached again replaces the new one (ADR-0073).
        const FloorEvent done = on_floor_event(ev);
        // No keyframe of the arrival floor will come: the keyframes of the climb are its first
        // ones.
        if (!transit_kfs.empty() && done.from != done.to) {
          const KeyframeId first = transit_kfs.front();
          absorb_transit_keyframes(done.to);
          finish_open_transition(backend.keyframe(first));
        }
      }
    }
    if (pending.active && !pending.kfs.empty() && !frozen) {
      log->log(LogLevel::Info, "end of the run with a session not relocalized yet");
      give_up_pending();
    }
  }

  /// The keyframes kept on the floor given that no place ever said where on it they are: the map
  /// has them where the odometry left them, across what was mapped before.
  void say_never_placed() {
    std::map<FloorId, int> left;
    for (const auto& k : kfs)
      if (k.id >= loaded_kf_end && k.floor >= 0 && nowhere_yet(k.session)) ++left[k.floor];
    for (const auto& [f, n] : left)
      log->log(LogLevel::Warn,
               strprintf("%d keyframes of this run are on floor %d, but no place of the map loaded "
                         "was recognised: they are not where they belong on it",
                         n, f));
  }

  /// `rel` is the pose of `cur` seen from `cand`, a keyframe of `target`. The pending sessions'
  /// odometry restarted at the pose before the loss, wrong by whatever the body did blind (a turn
  /// without a gyroscope came back a quarter turn off, and the relocalizing loop, measured against
  /// that, failed the consistency check: the session stayed where the restart put it, and so did
  /// every loop after). The relocalization says where `cur` is: the sessions enter the floor from
  /// there.
  void place_pending_on(FloorId target, KeyframeId cand, KeyframeId cur, const gtsam::Pose3& rel) {
    if (!localized_at) localized_at = backend.keyframe(cur).stamp;
    level_known = true;
    const gtsam::Pose3 T_odom_session =
        backend.pose_odom(cand) * rel * backend.keyframe(cur).T_odom_base.inverse();
    // Placed on a session that is not placed itself, it is with it only (ADR-0204).
    const auto on = unplaced_sessions.find(backend.keyframe(cand).session);
    const std::optional<Unplaced> unplaced_there =
        on != unplaced_sessions.end()
            ? std::optional<Unplaced>(Unplaced{on->second.ambiguous, {}, 0, pending.kfs.front()})
            : std::nullopt;
    for (KeyframeId id : pending.kfs) {
      backend.correct_session(backend.keyframe(id).session, T_odom_session);
      if (unplaced_there) unplaced_sessions[backend.keyframe(id).session] = *unplaced_there;
    }
    // On a loaded map the run's height starts at no level: it is the level's it is placed on.
    if (pending.on_loaded_map)
      mgr.place_on_level(target);
    else
      mgr.set_floor(target);
    commit_pending(target,
                   last_kf_on_floor.count(target) ? std::optional<KeyframeId>(cand) : std::nullopt);
    if (const auto added = backend.add_loop(cand, cur, rel)) {
      since_loop = 0;
      log->log(LogLevel::Info, "relocalized: session placed on its floor");
    } else {
      log->log(LogLevel::Warn, "relocalization: " + added.error().message);
    }
  }

  /// `places`: whether its keyframes become places of the floor, candidates of its loops and
  /// relocalizations (not those taken in an elevator's cabin, ADR-0107).
  void commit_pending(FloorId floor, std::optional<KeyframeId> bridge, bool places = true) {
    const auto r = backend.promote_to_floor(pending.kfs, floor, bridge);
    if (!r) log->log(LogLevel::Error, r.error().message);
    if (!pending.kfs.empty() && !level_kf.count(floor)) level_kf[floor] = pending.kfs.front();
    for (KeyframeId id : pending.kfs) {
      if (!joined(id, floor)) continue;
      for (auto& k : kfs)
        if (k.id == id) k.floor = floor;
      if (places) register_place(id);
      last_kf_on_floor[floor] = id;
      last_kf_in_graph[floor] = id;
    }
    pending = Pending{};
  }

  // ---------------- tracking loss and floor events ----------------

  /// Restarts the active frontend at the corrected pose and tells the floor manager that the height
  /// jump of the restart is a correction, not motion.
  /// `pose` with its roll and pitch replaced by the measured gravity, yaw and position kept: from
  /// the IMU when it is at rest, else (if `ground_plane`) from the horizontal plane of the current
  /// frame. Unchanged when neither is available. A restarted frontend otherwise keeps the attitude
  /// error of the pose it restarts from, and every keyframe of the new floor inherits it as a tilt
  /// that the 4-DoF fusion cannot remove (ADR-0033).
  static constexpr double kMinGroundRelevelDeg =
      0.5;  ///< below this a ground-plane correction is noise

  gtsam::Pose3 relevel(const gtsam::Pose3& pose, bool ground_plane) const {
    std::optional<Eigen::Vector3d> up_base;
    const char* source = "the IMU";
    bool up_from_imu = false;
    constexpr Timestamp kImuFresh = 500'000'000;  // ns: an IMU gone silent says nothing of now
    if (cfg.sensors.imu.enabled && imu_buf.size() >= 2 &&
        frame_stamp - imu_buf.back().stamp < kImuFresh) {
      // The last second of IMU, if the robot was really at rest (strict: a robot that just stopped
      // walking or a cabin that starts moving still accelerates by a few tenths of m/s^2).
      std::vector<ImuSample> w;
      const auto last = imu_at(frame_stamp);
      for (auto it = last; it != imu_buf.rend() && (last->stamp - it->stamp) * 1e-9 <= 1.0; ++it)
        w.push_back(*it);
      if (w.size() >= kMinRestSamples && (w.front().stamp - w.back().stamp) * 1e-9 >= 0.8)
        if (const auto g = estimate_gravity_from_imu(w, 0.02, 0.15)) {
          up_base = ext.T_base_imu.rotation().matrix() * g->up_body;
          up_from_imu = true;
        }
    }
    if (!up_base && ground_plane && (cur_rgbd || cur_scan)) {
      const gtsam::Pose3& T_bs = cur_rgbd ? ext.camera(cur_camera) : ext.T_base_lidar;
      const std::vector<Eigen::Vector3f> cloud =
          cur_rgbd ? depth_to_cloud(cur_rgbd->depth, cur_rgbd->K, 4, tuning.visual.tracker.depth)
                   : cur_scan->points;
      const Eigen::Matrix3d R_bs = T_bs.rotation().matrix();
      // Up as currently estimated, in the sensor frame; the plane must be within 10 deg of it.
      const Eigen::Vector3d up_sensor_now =
          R_bs.transpose() * pose.rotation().matrix().transpose() * Eigen::Vector3d::UnitZ();
      if (const auto u =
              estimate_up_from_ground_plane(cloud, up_sensor_now, cfg.runtime.seed, 10.0))
        up_base = R_bs * *u;
      source = "the ground plane";
    }
    if (!up_base) return pose;
    const gtsam::Rot3 R = level_to(pose.rotation(), *up_base);
    const double correction_deg =
        gtsam::Rot3::Logmap(pose.rotation().between(R)).norm() * 180.0 / M_PI;
    // A ground plane can be the wrong surface (a slanted one taken for the floor): its correction
    // is bounded by a plausible attitude drift. The IMU, strictly at rest, is trusted further (a
    // LiDAR odometry inside an elevator cabin can drift several degrees).
    const double bound = up_from_imu ? tuning.max_relevel_imu_deg : tuning.max_relevel_deg;
    // One cloud gives the vertical within 0.1-0.3 deg: a smaller correction is the fit's own noise,
    // and applying it would replace a good attitude by a slightly worse one at every restart (S11
    // lost 3 of 20 seeds that way once the ground was found reliably below the sensor). Only a real
    // drift is corrected.
    if (!up_from_imu && correction_deg < kMinGroundRelevelDeg) return pose;
    if (correction_deg > bound) {
      log->log(
          LogLevel::Info,
          strprintf("frontend restart: gravity from %s %.1f deg away from the attitude, not used",
                    source, correction_deg));
      return pose;
    }
    log->log(LogLevel::Info, strprintf("frontend restart re-levelled by %.2f deg (gravity from %s)",
                                       correction_deg, source));
    return gtsam::Pose3(R, pose.translation());
  }

  /// Restarts the odometry at the corrected last pose, re-levelled. `climb_dz` is a vertical motion
  /// the robot is assumed to have made meanwhile: it raises the restart pose and, unlike the
  /// backend's correction, is not compensated in the manager, so the altitude moves by it.
  /// `rebase_dz` raises it too, as a height the manager has already counted (a ride the IMU or the
  /// barometer measured): the altitude stays, and the odometry's z is the height again.
  /// Returns whether the gyroscope measured the turn since the last pose (false: none, or no
  /// restart).
  bool restart_frontend(double climb_dz = 0.0, bool level = true, double rebase_dz = 0.0,
                        std::optional<double> arrival_z = std::nullopt) {
    if (!odom_fe || !last_pose) return false;
    odom_z.clear();
    gtsam::Pose3 start = corrected_last_pose();
    gtsam::Pose3 before = *last_pose;  // the last pose, turned as the body turned meanwhile
    const auto turn = gyro_turn(last_pose_stamp, frame_stamp);
    if (turn) {
      if (debug_channel("TRACK"))
        log->log(LogLevel::Debug,
                 strprintf("restart: the gyroscope turned the body by %.1f deg in %.1f s blind",
                           gtsam::Rot3::Logmap(*turn).norm() * 180.0 / M_PI,
                           (frame_stamp - last_pose_stamp) * 1e-9));
      start = gtsam::Pose3(start.rotation() * *turn, start.translation());
      before = gtsam::Pose3(before.rotation() * *turn, before.translation());
    }
    // On stairs or a ramp the visible "ground" is the slope: only the IMU may re-level there.
    const gtsam::Pose3 corrected = level ? relevel(start, !mgr.in_observed_transition()) : start;
    // `arrival_z`: where the body is known to be (a ground robot off an elevator), whatever the
    // odometry made of the ride.
    const double rebase = arrival_z ? *arrival_z - corrected.z() - climb_dz : rebase_dz;
    mgr.odometry_rebased(corrected.z() - last_pose->z() + rebase);
    for (auto& known : drone.floors) known.second.ground += corrected.z() - last_pose->z() + rebase;
    const gtsam::Pose3 restart(corrected.rotation(),
                               corrected.translation() + gtsam::Point3(0, 0, climb_dz + rebase));
    odom_fe->reset(restart);
    frame_up.reset();
    frame_lean.restart();
    floor_slope.restart();
    slope_way.setZero();
    ++restarts;
    if (imu_mount) imu_mount->new_frame();
    // The frame changed: a transition's poses from before follow it. The turn the gyroscope
    // measured is the body's, not the frame's: counted as the frame's, a flight that lost the
    // camera while turning had its floor placed 9 deg off by its transition.
    for (auto* f : {&tr_frame, &open_tr.frame, &floor_frame, &pending.floor_frame})
      if (*f) (*f)->restarted(before, restart);
    for (auto* b : {&pending.blind_at, &open_tr.blind_at})
      if (*b) **b = restart * before.inverse() * **b;
    held_drift = heading_drift();
    heading_obs.clear();  // another frame
    scan_poses.clear();
    frame_poses.clear();
    vel_stamp = 0;  // the first increment after a restart is not the body's motion
    uncertainty.restarted(*last_pose, restart, (frame_stamp - last_pose_stamp) * 1e-9,
                          turn.has_value(), restart.z() - before.z());
    last_pose = restart;
    last_pose_stamp = frame_stamp;
    restart_stamp = frame_stamp;
    return turn.has_value();
  }

  /// The latest pose expressed in the optimized frame: the last keyframe's optimized pose plus the
  /// motion since it. Restarting a frontend from this (rather than from the raw odometry pose) does
  /// not carry the drift that the backend has already corrected into the new session or floor.
  gtsam::Pose3 corrected_last_pose() const {
    if (!last_pose) return gtsam::Pose3();
    if (!last_kf || !backend.has_keyframe(*last_kf)) return *last_pose;
    const KeyframeInput& k = backend.keyframe(*last_kf);
    if (k.floor < 0) return *last_pose;
    // From the anchor's pose in this odometry frame: after a revisit (ADR-0135) the last keyframe
    // is an older one, whose own odometry pose has the drift since in it.
    const gtsam::Pose3& O = anchored() && last_kf_pose ? *last_kf_pose : k.T_odom_base;
    const gtsam::Pose3 c = backend.pose_odom(*last_kf) * O.between(*last_pose);
    if (debug_channel("TRACK")) {
      const auto rpy = c.rotation().rpy();
      log->log(
          LogLevel::Debug,
          strprintf(
              "restart raw=(%.2f %.2f %.2f) corrected=(%.2f %.2f %.2f) rpy_deg=(%.2f %.2f %.2f)",
              last_pose->x(), last_pose->y(), last_pose->z(), c.x(), c.y(), c.z(), rpy.x() * 57.3,
              rpy.y() * 57.3, rpy.z() * 57.3));
    }
    return c;
  }

  /// A hand turned the rig while it was lost, and without a gyroscope nothing says how much: the
  /// map went on 17 to 35 deg tilted, and a level corridor climbed 50 m (ADR-0251). `r`, the first
  /// scan the restarted odometry follows, is taken again with the floor in it for level. With none
  /// in sight it is not taken, until kWaitForFloor.
  void level_restart(const SensorFrame& f, FrontendResult& r) {
    if (!unlevelled) return;
    if (!r.valid || !last_pose) {
      seen_unlevelled = 0;  // blind still
      return;
    }
    constexpr Timestamp kWaitForFloor = 10'000'000'000;  // ns
    if (seen_unlevelled == 0) seen_unlevelled = f.stamp;
    const Eigen::Matrix3d R_bl = ext.T_base_lidar.rotation().matrix();
    const auto up = estimate_up_tilted(f.lidar->points, R_bl.transpose() * Eigen::Vector3d::UnitZ(),
                                       cfg.runtime.seed);
    if (up) {
      const gtsam::Rot3 R = level_to(last_pose->rotation(), R_bl * *up);
      log->log(
          LogLevel::Info,
          strprintf("lost without a gyroscope: restarted level by the floor in sight, %.1f "
                    "deg from the attitude before",
                    gtsam::Rot3::Logmap(last_pose->rotation().between(R)).norm() * 180.0 / M_PI));
      last_pose = gtsam::Pose3(R, last_pose->translation());
      odom_fe->reset(*last_pose);
      r = odom_fe->process(f);
      unlevelled = false;
    } else if (f.stamp - seen_unlevelled < kWaitForFloor) {
      odom_fe->reset(*last_pose);
      r = FrontendResult{};
    } else {
      log->log(LogLevel::Warn,
               "lost without a gyroscope and no floor in sight: the map goes on at the attitude "
               "from before, and may be tilted");
      unlevelled = false;
    }
  }

  /// Without an IMU nothing holds a hand-held LiDAR's roll and pitch, and a level corridor went
  /// down 5 m in 80 m. Its walls are plumb: where they tell the vertical both ways, the odometry's
  /// frame is turned about the body until its own is theirs, a little a keyframe (ADR-0253).
  void level_by_walls(FrontendResult& r, Timestamp stamp) {
    if (cfg.robot.platform != Platform::Handheld || !lidar_fe || (imu_trusted && imu_fresh(stamp)))
      return;
    const auto up = floor_slope.up();
    if (!up) return;
    constexpr double kEnough = 0.5 * M_PI / 180.0, kStep = 1.0 * M_PI / 180.0;
    const double off = std::acos(std::clamp(up->z(), -1.0, 1.0));
    if (off < kEnough) return;
    const Eigen::Vector3d axis = up->cross(Eigen::Vector3d::UnitZ()).normalized();
    const gtsam::Rot3 R(Eigen::AngleAxisd(std::min(off, kStep), axis).toRotationMatrix());
    const gtsam::Point3 at = r.T_odom_base.translation();
    const gtsam::Pose3 M(R, at - R.rotate(at));
    lidar_fe->moved(M);
    odom_z.clear();
    floor_slope.moved(M);
    r.T_odom_base = M * r.T_odom_base;
    if (last_pose) last_pose = r.T_odom_base;
    if (last_good && last_good->first == stamp) last_good->second = r.T_odom_base;
    if (debug_channel("ALT"))
      log->log(LogLevel::Debug,
               strprintf("walls: levelled, the odometry was %.2f deg off", off * 180.0 / M_PI));
  }

  /// On a floor, the height the odometry sees says how far off the IMU's is.
  void check_witness(Timestamp stamp, double z) {
    if (!imu_live() || pending.active || mgr.state() != FloorState::OnFloor) {
      odom_z.clear();
      return;
    }
    constexpr Timestamp kEach = 250'000'000, kAgain = 3'000'000'000;  // ns
    if (!odom_z.empty() && stamp - odom_z.back().first < kEach) return;
    odom_z.emplace_back(stamp, z);
    const Timestamp to = stamp - HeightWitness::kBefore;
    if (to - odom_z.front().first < HeightWitness::kBefore + HeightWitness::kLearned) return;
    const auto at = [&](Timestamp t) {
      return *std::lower_bound(odom_z.begin(), odom_z.end(), t,
                               [](const auto& a, Timestamp when) { return a.first < when; });
    };
    const auto a = at(to - HeightWitness::kLearned), b = at(to);
    witness.learn(a.first, b.first, stamp, b.second - a.second);
    while (!odom_z.empty() &&
           odom_z.front().first < to - HeightWitness::kLearned - HeightWitness::kBefore + kAgain)
      odom_z.pop_front();
  }

  void seen_again(Timestamp stamp) {
    if (pending.active && pending.seen_at == 0) pending.seen_at = stamp;
  }

  /// The body walks again after it stood for as long as a floor change takes, the odometry on a
  /// floor all along: it may have ridden a cabin too slow or gentle to open a ride, or one whose
  /// push or brake fell in a gap of the IMU, and the cabin stood still to the odometry (audit K1).
  /// Whether its floor is unknown: the IMU measured a change, or could not while nothing else saw
  /// the floor.
  bool floor_lost_standing(Timestamp now, bool ride_over = false) {
    const Stand s = std::exchange(stand, {});
    if (s.from == 0 || floor_known_at > s.from || frozen || !cfg.multifloor.enabled ||
        baro_live() || !imu_live())
      return false;
    // Lost before the ride or in it: what it was blind for is asked when it is placed, and the ride
    // that followed here.
    if (pending.active && (!ride_over || pending.in_transition || pending.height_lost))
      return false;
    // An odometry that saw more than a cabin all along saw that it stood there, whatever the IMU
    // makes of a rig handled (five of 16 recorded elevators got a floor that is not there).
    if (unseen_at < s.from) return false;
    // Nothing was lost, so a height that could be an error says nothing: a robot that shook 1.15 m
    // out of its IMU while it manoeuvred got two floors that are not there. An error by the
    // samples' noise alone: what the accelerometer wanders may hide a slow ride.
    constexpr double kClearly = 4.0;
    const auto c = witness.change(s.from, s.until, now);
    if (c && debug_channel("FLOORS"))
      log->log(LogLevel::Debug, strprintf("the IMU measured %.2f m (noise %.2f, sigma %.2f) in the "
                                          "%.1f s the body stood",
                                          c->dz, c->noise, c->sigma, (s.until - s.from) * 1e-9));
    const bool changed = c && std::abs(c->dz) > std::max(half_storey(), kClearly * c->noise);
    if (!changed && witness.covers(s.from - HeightWitness::kBefore, now)) return false;
    lost_standing(s);
    return true;
  }
  void lost_standing(const Stand& s) {
    start_pending(mgr.last_floor());
    pending.height_lost = true;
    pending.lost_at = s.from;
    pending.seen_at = s.until;
    ++height_lost_transitions;
    log->log(LogLevel::Warn,
             strprintf("the body stood %.0f s and the IMU measured a floor change then, or was "
                       "silent: the floor it is on is unknown",
                       (s.until - s.from) * 1e-9));
  }

  void handle_lost(Timestamp stamp) {
    odom_z.clear();
    add_skipped();      // ADR-0135
    last_fe_stamp = 0;  // the next rotation for the IMU mounting starts at the next valid pose
    vel_stamp = 0;      // and the next turn for the gravity tracker
    if (lost_since == 0) {
      lost_since = stamp;
      speed_at_loss = scan_speed();
    }
    scan_poses.clear();  // the motion while lost is not known
    frame_poses.clear();
    unseen_at = stamp;
    const double lost_s = (stamp - lost_since) * 1e-9;
    if (mgr.in_unobserved_transition()) {
      // The lift explains the loss; the frontend restarts when it ends. Not once out of the cabin
      // (the scans stopped being confined a moment ago): its local map is the cabin, it would stay
      // lost, and the ride, not seeing the walk out of it, would go on integrating the IMU. It
      // restarts there, turned by the gyroscope, the session going on.
      constexpr Timestamp kOutOfCabin = 30'000'000'000;  // ns
      // Nor with a gap of the IMU since it was last seen walking: the ride's push or its brake may
      // have fallen in it, and a ride not seen to end kept the odometry lost for the rest of a run
      // (audit MULTI-02).
      const bool out =
          last_confined > 0 && stamp - last_confined < kOutOfCabin && stamp != last_confined;
      const bool gap = !baro_live() && on_floor_at != 0 && !witness.covers(on_floor_at, stamp);
      if ((out || gap) && lost_s > cfg.multifloor.tracking_loss_timeout && last_pose && odom_fe) {
        restart_frontend(0.0, /*level=*/false);
        last_kf.reset();
        last_kf_pose.reset();
        lost_since = 0;
      }
      return;
    }
    if (cfg.multifloor.split_on_tracking_loss && lost_s > cfg.multifloor.tracking_loss_timeout &&
        last_pose && odom_fe) {
      // New session, restarting at the last known pose; its floor is decided by relocalization. A
      // further loss while a session is already pending restarts the frontend but keeps the list.
      if (!pending.active) {
        // In a transition the odometry's error opened on a level floor, what it did blind was taken
        // for the rest of it: down the stairs in the dark, the floor below was the one left.
        if (const FloorEvent idle = mgr.end_idle_transition();
            idle.kind != FloorEvent::Kind::None) {
          event_stamp = stamp;
          on_floor_event(idle);
        }
        if (!pending.active) start_pending(mgr.last_floor());
      }
      pending.seen_at = 0;
      pending.scan_speed = std::max(pending.scan_speed, speed_at_loss);
      // Restart from the last Good pose (the degraded frames before a loss drift, mostly in
      // attitude).
      const bool seen_since_restart = last_pose_stamp > restart_stamp;
      Timestamp blind_since = lost_since;
      if (last_good &&
          (lost_since - last_good->first) * 1e-9 < cfg.multifloor.tracking_loss_timeout) {
        last_pose = last_good->second;
        last_pose_stamp = last_good->first;
        blind_since = last_good->first;
      }
      // Standing when it was lost, it may have been riding a cabin already, still to the odometry.
      // Not one that never walked: its floor is the one the run started on.
      if (pending.dark_from == 0) pending.dark_from = std::max(blind_since, floor_known_at);
      if (pending.lost_at == 0)
        pending.lost_at =
            std::max({on_floor_at == 0 ? blind_since : std::min(blind_since, on_floor_at),
                      floor_known_at, Timestamp{1}});
      // Unobserved since the last keyframe before the loss, not only since the last good frame:
      // none is made standing still, nor riding a cabin the odometry sees still, and a ride may end
      // in a short loss at its doors (a camera's: lost 1.8 s after a ride it tracked as standing).
      if (pending.blind_start == 0) {
        pending.blind_start = blind_since;
        const std::optional<KeyframeId> last_kf_before =
            pending.kfs.empty() ? pending.kf_before : std::optional<KeyframeId>(pending.kfs.back());
        if (last_kf_before && backend.has_keyframe(*last_kf_before))
          pending.blind_start =
              std::min(pending.blind_start, backend.keyframe(*last_kf_before).stamp);
        // One may still be made there (the pose's noise): from the first of those at one place.
        constexpr double kStoodStill = 0.3;  // m
        for (auto k = pending.kfs.rbegin(); k != pending.kfs.rend(); ++k) {
          if (!backend.has_keyframe(*k) ||
              backend.pose_odom(*k).range(backend.pose_odom(pending.kfs.back())) > kStoodStill)
            break;
          pending.blind_start = std::min(pending.blind_start, backend.keyframe(*k).stamp);
        }
      }
      // Lost in the middle of stairs or a ramp: the climb did not stop while the camera was blind.
      const double climb_rate = mgr.climb_rate();
      const double climbed = climb_rate * (stamp - blind_since) * 1e-9;
      // Lost again with nothing seen since the last restart, no rate is known: what may have been
      // climbed is still at the last one that was.
      if (seen_since_restart || !pending.blind_climb_rate)
        pending.blind_climb_rate = std::abs(climb_rate);
      pending.blind_climb += *pending.blind_climb_rate * (stamp - blind_since) * 1e-9;
      if (!restart_frontend(climbed)) {
        pending.turn_unmeasured = true;
        if (cfg.robot.platform == Platform::Handheld && odom_fe == lidar_fe.get())
          unlevelled = true;
        if (pending.blind_turns++ == 0) {
          pending.blind_at = last_pose;
          pending.blind_reach = blind_reach_from(blind_since, stamp);
        }
      }
      last_kf.reset();
      last_kf_pose.reset();
      ++session;
      backend.start_session(session, (stamp - blind_since) * 1e-9);
      lost_since = 0;
      // Between a transition's end and the first keyframe on the floor reached: its relative pose
      // spans the walk not seen (a camera dark out of the cabin, re-audit C4).
      if (open_tr.active && open_tr.from != open_tr.to) {
        open_tr.tracking_gap = true;
        open_tr.blind_walk_s +=
            std::max<Timestamp>(0, stamp - std::max(blind_since, open_tr.ended_at)) * 1e-9;
      }
      log->log(LogLevel::Warn, "tracking lost: new session (floor pending)");
    }
  }

  /// The end of the transition just closed (its last transit keyframes) seen again on `level`: a
  /// keyframe of that level the place recognition finds and the registration verifies, the
  /// registration's own height between them within the level tolerance. That height is measured
  /// against the structure itself, not through the odometry's stairs: a mezzanine looking down
  /// onto the floor below registers 1-2 m above it. Returns the height difference (ADR-0073).
  std::optional<double> arrival_on_level(FloorId level) {
    if (sc_db.count(level) == 0 && bow_db.count(level) == 0) return std::nullopt;
    constexpr size_t kTried = 6;  // the last keyframes, on the level reached
    for (size_t k = 0; k < std::min(kTried, transit_kfs.size()); ++k) {
      const KeyframeInput& cur = backend.keyframe(transit_kfs[transit_kfs.size() - 1 - k]);
      std::vector<std::pair<KeyframeId, gtsam::Pose3>> found;
      if (lidar_fe && !cur.cloud.empty() && sc_db.count(level)) {
        const ScanContext sc = place_of(cur);
        for (const auto& c : sc_for(level).query(sc))
          if (const auto rel = verify_lidar(cur, c.id, turn_to(c, cur), nullptr))
            found.emplace_back(c.id, *rel);
      }
      const auto vis = visual_kf.find(cur.id);
      if (found.empty() && vis != visual_kf.end() && tuning.vocabulary && bow_db.count(level)) {
        for (const auto& c :
             visual_candidates(bow_for(level), vis->second, cur.session, cur.stamp, 0.0))
          if (const auto rel = verify_visual(vis->second, c)) found.emplace_back(c.id, *rel);
      }
      for (const auto& [cand, rel] : found) {
        // Up in the candidate's frame: the level graph is gravity-aligned.
        const FloorGraph& g = backend.floor(level);
        const gtsam::Rot3 R = g.has(cand) ? g.pose(cand).rotation() : gtsam::Rot3();
        const double dz = (R.matrix() * rel.translation()).z();
        if (debug_channel("FLOORS"))
          log->log(LogLevel::Debug,
                   strprintf("arrival kf %lu seen from kf %lu of level %d: %.2f m above it",
                             static_cast<unsigned long>(cur.id), static_cast<unsigned long>(cand),
                             level, dz));
        if (std::abs(dz) <= mgr.level_tolerance()) return dz;
      }
    }
    return std::nullopt;
  }

  /// Whether the end of the transition just closed stands on `level` and on none of `rivals`,
  /// levels less than a storey from it (ADR-0236): the walls seen from its last keyframes against
  /// each level's, as `strataslam fuse` compares floors (ADR-0031). A place seen from both, or from
  /// neither, tells nothing.
  bool walls_of_level(FloorId level, const std::vector<FloorId>& rivals) {
    constexpr double kFlat = 0.4;       // m of height, the keyframes of the climb left out
    constexpr double kMinScore = 0.6;   // of the walls seen, on the level's
    constexpr double kOverRival = 1.5;  // times the score on any rival
    constexpr double kVoxel = 0.2;      // m, half the matcher's cell
    if (transit_kfs.empty()) return false;
    const KeyframeInput& end = backend.keyframe(transit_kfs.back());
    const auto upright = [](const gtsam::Pose3& p) {
      return gtsam::Pose3(gtsam::Rot3::Yaw(p.rotation().yaw()), p.translation());
    };
    const gtsam::Pose3 O = upright(end.T_odom_base);
    PointCloud here;
    {
      VoxelAccumulator acc(kVoxel);
      for (KeyframeId id : transit_kfs) {
        const KeyframeInput& k = backend.keyframe(id);
        if (std::abs(k.T_odom_base.z() - end.T_odom_base.z()) > kFlat) continue;
        if (const auto* c = backend.cloud(id))
          acc.add(*c, (O.between(k.T_odom_base) * k.T_base_sensor).matrix(), {}, {0, 0, 0});
      }
      here.points = acc.points();
    }
    // Its score on a level's walls, and whether they fit it as well elsewhere.
    const auto match = [&](FloorId f) -> std::optional<StackingMatch> {
      const auto last = last_kf_on_floor.find(f);
      if (last == last_kf_on_floor.end()) return std::nullopt;
      const FloorGraph& g = backend.floor(f);
      if (!g.has(last->second)) return std::nullopt;
      const gtsam::Pose3 X =
          g.pose(last->second) * backend.keyframe(last->second).T_odom_base.inverse() * O;
      PointCloud there;
      VoxelAccumulator acc(kVoxel);
      for (KeyframeId id : g.keyframe_ids())
        if (const auto* c = backend.cloud(id))
          acc.add(*c, (g.pose(id) * backend.keyframe(id).T_base_sensor).matrix(), {}, {0, 0, 0});
      there.points = acc.points();
      StackingOptions so;
      so.allow_ambiguous = true;
      return match_floor_structure(
          there, here, Pose4(X.rotation().yaw(), Eigen::Vector3d(X.x(), X.y(), 0.0)), so);
    };
    const auto on = match(level);
    double rival = 0.0;
    for (FloorId r : rivals)
      if (const auto m = match(r)) rival = std::max(rival, m->score);
    log->log(LogLevel::Info,
             strprintf("its walls are %.0f %% of floor %d's%s, %.0f %% of the "
                       "other's",
                       on ? 100.0 * on->score : 0.0, level,
                       on && on->ambiguous ? " (elsewhere as well)" : "", 100.0 * rival));
    return on && !on->ambiguous && on->score >= kMinScore && on->score >= kOverRival * rival;
  }

  /// Returns the event as it was decided: its arrival may be revised to a level seen again.
  FloorEvent on_floor_event(FloorEvent ev) {
    if (ev.kind != FloorEvent::Kind::None) add_skipped();  // ADR-0135
    if (ev.kind == FloorEvent::Kind::TransitionEnded && pending.active && pending.left) {
      const FloorId own = *pending.left;
      pending.left.reset();
      if (ev.from == ev.to) {  // it left nothing, and its place is looked for as before
        mgr.forget_unlinked_floor(pending.from_floor);
        ev.from = ev.to = pending.from_floor;
      } else {
        const auto climb = pending.kfs.begin() + static_cast<std::ptrdiff_t>(pending.left_kfs);
        transit_kfs.assign(climb, pending.kfs.end());
        pending.kfs.erase(climb, pending.kfs.end());
        open_own_floor(own);
      }
    }
    bool seen_on_level = false;
    // A new level near an existing one: the place decides (ADR-0073).
    if (ev.kind == FloorEvent::Kind::TransitionEnded && ev.near_level >= 0 && ev.from != ev.to) {
      const double dz_level = mgr.level_altitude(ev.to) - mgr.level_altitude(ev.near_level);
      if (ev.level_ambiguous) {
        if (walls_of_level(ev.near_level, ev.rivals) && mgr.revise_arrival(ev.near_level)) {
          log->log(LogLevel::Info,
                   strprintf("floor %d reached again: its place is seen (the climb measured "
                             "%+.2f m from it)",
                             ev.near_level, dz_level));
          ev.to = ev.near_level;
          ev.level_ambiguous = false;
          seen_on_level = true;
        }
      } else if (const auto dz = arrival_on_level(ev.near_level);
                 dz && mgr.revise_arrival(ev.near_level)) {
        log->log(LogLevel::Info,
                 strprintf("floor %d reached again: its place is seen %.2f m from it (the stairs "
                           "measured %.2f m)",
                           ev.near_level, *dz, dz_level));
        ev.to = ev.near_level;
        seen_on_level = true;
      } else {
        log->log(LogLevel::Info,
                 strprintf("a new level %.2f m from floor %d: not seen as the same place", dz_level,
                           ev.near_level));
      }
    }
    // A session pending after a loss on a floor it is known to have kept (a height sensor sending,
    // or blind too briefly for a floor change): the robot leaves that floor now, so the session's
    // keyframes so far are that floor's. Left pending, the climb's keyframes joined them, and the
    // floor reached took the first of them, still on the floor left, as its own (a flight that lost
    // its camera at the take-off: the climb in the floor reached, a storey off in the fusion).
    if (ev.kind == FloorEvent::Kind::TransitionStarted && !frozen && anywhere_on_map() &&
        !floor_kept()) {
      // A run on a loaded map leaves the floor it started on before a place said which one it is.
      // Taken for the map's floor 0, a storey up was floor 1, and the run was joined to it there:
      // what it measures is from a floor of its own, if it does reach another.
      pending.left = mgr.open_unlinked_floor();
      pending.left_kfs = pending.kfs.size();
      ev.from = *pending.left;
    }
    if (ev.kind == FloorEvent::Kind::TransitionStarted && pending.active && !pending.kfs.empty() &&
        ev.from == pending.from_floor && (floor_kept() || floor_kept_to_leave()) && !frozen)
      keep_on_floor(pending.from_floor);
    if (ev.kind == FloorEvent::Kind::TransitionStarted && !tr_frame)
      tr_frame = TransitionFrame{gtsam::Pose3(), last_pose ? *last_pose : gtsam::Pose3()};
    // Ended: the frame goes with the transition it closes (open_tr), or nowhere.
    std::optional<TransitionFrame> ended_frame;
    if (ev.kind == FloorEvent::Kind::TransitionEnded) std::swap(ended_frame, tr_frame);
    if (ev.kind == FloorEvent::Kind::TransitionStarted)
      log->log(LogLevel::Info,
               std::string("floor transition started") +
                   (ev.vertical_unobserved ? " (height change not seen by the odometry)" : ""));
    if (ev.kind == FloorEvent::Kind::TransitionEnded)
      log->log(LogLevel::Info, std::string("floor transition ended: ") + to_string(ev.type) + " " +
                                   std::to_string(ev.from) + "->" + std::to_string(ev.to) +
                                   " dz=" + std::to_string(ev.delta_z));
    if (ev.kind == FloorEvent::Kind::TransitionStarted && ev.vertical_unobserved && last_pose &&
        odom_fe) {
      // The height change is invisible to the odometry (elevator): restart the frontend now, so
      // that it cannot match the old floor's map against an identical-looking arrival floor. Not
      // re-levelled here: the cabin is about to accelerate; it is at the arrival (TransitionEnded).
      // A session of its own, as after every restart: the frontend starts again from the pose the
      // graph corrected, and the motion across it is not the odometry's. Chained by odometry when
      // the ride proved false (back on the floor it left), the keyframes after it carried the
      // graph's correction as motion: a hand-held rig walking a building, its IMU suspecting
      // rides, jumped 4.4 m in 0.2 s after loop closures had corrected its drift.
      restart_frontend(0.0, /*level=*/false);
      // A LiDAR says by itself when it sees no more than a cabin (confined); a camera does not.
      if (modes.odometry != OdometrySource::Lidar) unseen_at = event_stamp;
      last_kf.reset();
      last_kf_pose.reset();
      ++session;
      backend.start_session(session, 0.0);  // restarted where it was: not blind
      lost_before_ride = {};
      if (pending.active && pending.kfs.empty() && !pending.left) {
        // Lost before the ride and nothing tracked since: the walk into the cabin was not seen.
        if (pending.blind_start != 0) lost_before_ride = {pending.blind_start, event_stamp};
        if (!frozen) {  // a frozen map's session waits for its place still
          before_ride = std::move(pending);
          pending = Pending{};
        }
      }
      return ev;
    }
    if (ev.kind != FloorEvent::Kind::TransitionEnded) return ev;
    if (ev.from != ev.to) floor_known_at = event_stamp;
    const auto lost_before = lost_before_ride;
    lost_before_ride = {};
    if (ev.from == ev.to && ev.type == TransitionType::Unknown && !ev.ride_follows && before_ride &&
        !pending.active) {
      pending = std::move(*before_ride);
      pending.kfs = std::exchange(transit_kfs, {});
      if (!pending.kfs.empty() && pending.blind_start != 0) {
        const Timestamp seen = backend.keyframe(pending.kfs.front()).stamp;
        const double blind = (seen - pending.blind_start) * 1e-9;
        pending.blind_s = std::max(pending.blind_s, blind);
        pending.blind_sum_s += blind;
        pending.blind_start = 0;
        if (pending.seen_at == 0) pending.seen_at = seen;
      }
    }
    if (!ev.ride_follows) before_ride.reset();
    if (ev.from == ev.to && ev.type == TransitionType::Unknown && ev.height_lost &&
        cfg.multifloor.enabled && !height_cues_live() && !ev.ride_follows && !pending.active) {
      // Back at the height it left, but the odometry lost the height on the way (it jumped faster
      // than a body climbs): a 16-ring LiDAR on a stair landing took the floor above for the copy
      // of it it had just left, and two floors built alike were drawn as one, 26 loops a storey
      // off (audit PIPE-04). Without a height sensor its floor is unknown: the climb's keyframes
      // stay on the floor it left; those from its last jump on, and what follows, are a floor of
      // their own (resolve_pending), not chained to the floor left. On the floor above until the
      // transition settled, they were drawn on the floor left (25 keyframes of the audit's walk).
      std::vector<KeyframeId> after;
      while (!transit_kfs.empty() &&
             backend.keyframe(transit_kfs.back()).stamp >= ev.height_lost_at) {
        after.insert(after.begin(), transit_kfs.back());
        transit_kfs.pop_back();
      }
      absorb_transit_keyframes(ev.to);
      start_pending(ev.from);
      pending.height_lost = true;
      pending.kfs = after;  // tracked throughout: the odometry between them holds
      ++height_lost_transitions;
      log->log(LogLevel::Warn,
               "the odometry lost the height of a floor change and came back to the height it "
               "left: the floor it is on is unknown");
      return ev;
    }
    if (ev.from == ev.to && ev.type == TransitionType::Unknown && !ev.ride_follows) {
      const Timestamp from = stand.from, until = stand.until;
      // Those of a session lost before the ride wait with it.
      std::vector<KeyframeId> lost = pending.active ? pending.kfs : std::vector<KeyframeId>();
      if (floor_lost_standing(event_stamp, /*ride_over=*/true)) {
        std::vector<KeyframeId> after;  // as above
        while (!transit_kfs.empty() && backend.keyframe(transit_kfs.back()).stamp >= until) {
          after.insert(after.begin(), transit_kfs.back());
          transit_kfs.pop_back();
        }
        // Those of the stand itself are the cabin's, or through its doors: of neither floor.
        while (!transit_kfs.empty() && backend.keyframe(transit_kfs.back()).stamp > from)
          transit_kfs.pop_back();
        absorb_transit_keyframes(ev.to);
        lost.erase(
            std::remove_if(lost.begin(), lost.end(),
                           [&](KeyframeId id) { return backend.keyframe(id).stamp < until; }),
            lost.end());
        pending.kfs = std::move(lost);
        pending.kfs.insert(pending.kfs.end(), after.begin(), after.end());
        return ev;
      }
    }
    if (ev.from == ev.to && ev.type == TransitionType::Unknown) {
      // The height came back to where the transition started: no floor change, nothing to record.
      // Its keyframes join the floor (a pending session keeps waiting for its relocalization, as
      // before). Ended by a ride the IMU measures from now on, a session lost before it was on
      // the floor the ride leaves: the ride's end would otherwise place it on the floor it reaches.
      if (ev.ride_follows && pending.active && !frozen && !anywhere_on_map())
        commit_pending(pending.from_floor,
                       last_kf_on_floor.count(pending.from_floor)
                           ? std::optional<KeyframeId>(last_kf_on_floor[pending.from_floor])
                           : std::nullopt);
      if (!pending.active) absorb_transit_keyframes(ev.to);
      return ev;
    }
    if (ev.from == ev.to && ev.continuous_tracking && !ev.needs_frontend_reset && !pending.active) {
      log->log(LogLevel::Info,
               "height change was not a floor change: keeping its keyframes on floor " +
                   std::to_string(ev.to));
      absorb_transit_keyframes(ev.to);
      return ev;
    }
    if (frozen) {
      // A frozen map records no floor change and opens no floor: the robot is placed on the floor
      // reached by a relocalization there, as after a loss (ADR-0192). A ride the odometry did not
      // see restarts it as below.
      if (ev.needs_frontend_reset && last_pose && odom_fe) {
        std::optional<double> arrival_z;
        if (cfg.robot.platform == Platform::Ground && ended_frame)
          arrival_z = ended_frame->start.z() + ev.delta_z;
        restart_frontend(0.0, true, ev.reset_dz, arrival_z);
        uncertainty.loosen_height(ev.gap_sigma);
        leaving_cabin = last_confined != 0 && last_confined == last_pose_stamp;
        last_kf.reset();
        last_kf_pose.reset();
        ++session;
        backend.start_session(session, 0.0);
      }
      if (odom_fe) odom_fe->request_keyframe();
      // By a height that fits no floor of the map because it was not measured well (the IMU's gaps,
      // ADR-0208), or fits two: any of them.
      if (ev.level_ambiguous || (ev.gap_sigma > kKnownHeightSigmaM && !mapped_floor(ev.to)))
        level_known = false;
      await_place_on(ev.to);
      return ev;
    }
    // A ramp or stairs tracked continuously keeps its keyframes for the floor it arrives at. Not a
    // ride the odometry did not see, even tracked: the keyframes in the cabin have the height it
    // left (a recorded ride: one was placed on the floor reached, 17.7 m under the next).
    if (!(ev.continuous_tracking && ev.from != ev.to) || ev.needs_frontend_reset)
      transit_kfs.clear();
    if (odom_fe)
      odom_fe
          ->request_keyframe();  // the new floor needs its first keyframe even if the robot hovers
    open_tr = OpenTransition{};
    open_tr.active = true;
    open_tr.type = ev.type;
    open_tr.from = ev.from;
    open_tr.to = ev.to;
    open_tr.dz = ev.delta_z;
    open_tr.height_source = ev.height_source;
    open_tr.gap_sigma = ev.gap_sigma;
    open_tr.noise_sigma = ev.noise_sigma;
    open_tr.continuous = ev.continuous_tracking;
    open_tr.dz_from_sensor = ev.needs_frontend_reset || ev.found_late;
    leaving_cabin =
        ev.needs_frontend_reset && last_confined != 0 && last_confined == last_pose_stamp;
    open_tr.frame = ended_frame;
    open_tr.ended_at = event_stamp;
    if (lost_before.since != 0 && lost_before.until > lost_before.since) {
      open_tr.tracking_gap = true;
      open_tr.blind_walk_s += (lost_before.until - lost_before.since) * 1e-9;
    }
    open_tr.on_level =
        seen_on_level || std::abs(mgr.level_altitude(ev.from) + ev.delta_z -
                                  mgr.level_altitude(ev.to)) <= mgr.level_tolerance();
    if (last_kf_on_floor.count(ev.from)) open_tr.kf_before = last_kf_on_floor[ev.from];
    open_tr.new_floor = !last_kf_on_floor.count(ev.to);
    // Returning to a floor that already has keyframes: link with a weak factor in its own graph.
    if (last_kf_on_floor.count(ev.to)) bridge_from = last_kf_on_floor[ev.to];
    if (ev.needs_frontend_reset && last_pose && odom_fe) {
      // The odometry saw no vertical motion (elevator, manual change): restart the frontend at the
      // same pose (clearing the old floor's map), raised by the height the manager measured and
      // told it is no motion (it is not counted twice). Left at the height before the ride, the
      // odometry's z linked a floor reached again by the stairs to its keyframes 15 m off
      // (a recorded walk: back on floor 0, its loop closures with the start were rejected).
      // A ground robot rode standing on the cabin's floor: it arrives as high above the new floor
      // as it left the old one, whatever the odometry made of the cabin (ADR-0086: on a recorded
      // ride it rose 0.2 m when the doors opened, and the floor reached was mapped that high).
      std::optional<double> arrival_z;
      if (cfg.robot.platform == Platform::Ground && open_tr.frame)
        arrival_z = open_tr.frame->start.z() + ev.delta_z;
      restart_frontend(0.0, true, ev.reset_dz, arrival_z);
      uncertainty.loosen_height(ev.gap_sigma);
      last_kf.reset();
      last_kf_pose.reset();
      ++session;
      backend.start_session(session, 0.0);  // restarted where it was: not blind
    }
    if (ev.arrival_until != 0 && ev.continuous_tracking && !ev.needs_frontend_reset &&
        !pending.active)
      arrive_on_plateau(ev.arrival_until);
    if (pending.active && pending.in_transition && ev.continuous_tracking && ev.from != ev.to) {
      // Lost and restarted in the middle of this climb: its keyframes are the rest of the climb, so
      // they are transit keyframes, placed by height when the first keyframe of the new floor
      // arrives (which also records the transition from the last keyframe before the climb).
      transit_kfs.insert(transit_kfs.end(), pending.kfs.begin(), pending.kfs.end());
      open_tr.tracking_gap = true;
      open_tr.turn_unknown = open_tr.turn_unknown || pending.turn_unmeasured;
      open_tr.blind_s = std::max(open_tr.blind_s, pending.blind_sum_s);
      open_tr.blind_climb += pending.blind_climb;
      if (pending.blind_turns > 0) {
        open_tr.blind_turns += pending.blind_turns;
        open_tr.blind_at = open_tr.blind_turns == 1 ? pending.blind_at : std::nullopt;
        open_tr.blind_reach = pending.blind_reach;
      }
      pending = Pending{};
    }
    if (pending.active) {
      // The manager knows the floor now: the pending keyframes belong to it.
      if (pending.kfs.empty()) {
        pending = Pending{};
      } else {
        const KeyframeId first = pending.kfs.front();
        const bool had_level = level_kf.count(ev.to) > 0;
        // Taken in the cabin of a ride the odometry did not see (below), they are no place: a cabin
        // looks the same on every floor, and they stand under the floor's level, where the cabin
        // was. Back in the cabin upstairs, a camera's session lost there was relocalized onto the
        // cabin downstairs: a loop a storey off, and the floor's height measured by the barometer
        // turned false in the fusion (audit MULTI-18).
        commit_pending(ev.to,
                       last_kf_on_floor.count(ev.to)
                           ? std::optional<KeyframeId>(last_kf_on_floor[ev.to])
                           : std::nullopt,
                       /*places=*/!ev.needs_frontend_reset);
        if (ev.needs_frontend_reset) {
          // A ride the odometry did not see: the restart above raised it by the height measured,
          // and only the keyframes after it carry the climb. The pending ones were taken in the
          // cabin, before the ride or during it, as high as the odometry left them: the floor's
          // own frame has them where they were, under its level. The transition (whose height is
          // the whole ride, from the keyframe before it) and the floor's level wait for the first
          // keyframe after the restart. Closed on the first pending one, the climb was counted
          // twice: once by the transition, once by the floor's frame (a simulated ride: the
          // floors' fusion put the floor reached 2.95 m over its level, ADR-0098).
          if (!had_level) level_kf.erase(ev.to);
        } else {
          finish_open_transition(backend.keyframe(first));
        }
      }
    }
    return ev;
  }

  /// Height of the floor under the LiDAR (odometry frame): the lowest dense horizontal layer of the
  /// returns within 2.5 m around it and at least 0.2 m below it, past the profile's min_range (the
  /// person and the rig). A table top or a step is higher than the floor; a layer of a few points
  /// is not a floor.
  /// k of the every-k-th thinning that keeps a floor's keyframe points within `max_points`.
  size_t thinning(const FloorGraph& g, size_t max_points) const;

  std::optional<double> ground_under(const LidarScan& scan, const gtsam::Pose3& T_odom_lidar,
                                     double kRadius = 2.5) const {
    constexpr double kBelow = 0.2, kBin = 0.05;
    const Eigen::Matrix3d R = T_odom_lidar.rotation().matrix();
    const Eigen::Vector3d& t = T_odom_lidar.translation();
    const double min_range = cfg.sensors.lidar.min_range;
    std::vector<double> z;
    for (size_t i = 0; i < scan.points.size(); i += 2) {
      const Eigen::Vector3d p = scan.points[i].cast<double>();
      if (p.norm() < min_range) continue;
      const Eigen::Vector3d w = R * p + t;
      if (w.z() < t.z() - kBelow && std::hypot(w.x() - t.x(), w.y() - t.y()) < kRadius)
        z.push_back(w.z());
    }
    if (z.size() < 30) return std::nullopt;
    const double lo = *std::min_element(z.begin(), z.end());
    const auto n = static_cast<size_t>((t.z() - kBelow - lo) / kBin) + 1;
    std::vector<int> hist(n, 0);
    for (double v : z) ++hist[std::min(n - 1, static_cast<size_t>((v - lo) / kBin))];
    const int peak = *std::max_element(hist.begin(), hist.end());
    if (peak < 20) return std::nullopt;
    for (size_t k = 0; k < n; ++k)
      if (hist[k] >= std::max(20, peak / 5)) return lo + (static_cast<double>(k) + 0.5) * kBin;
    return std::nullopt;
  }

  /// A hand-held sensor picked up or put down (a table, the floor), told from a floor change by the
  /// floor the LiDAR sees under it staying. Triggered strictly: within 0.8 s the sensor moved 0.3 m
  /// or more up or down, at least twice as much as across, the floor under it within 0.10 m. A lift
  /// goes at 1-1.5 m/s straight up (a recorded one: 0.94 m in 0.6 s off the ground); stairs
  /// and ramps take the floor with the sensor, go at 0.2-0.3 m/s and mostly across, and an elevator
  /// takes its cabin. Then the whole lift is measured, from the rest before it (the lowest or
  /// highest height in the 2 s before the trigger) to where the sensor settles (0.4 s within 6 cm),
  /// less what the floor under it moved between the two (up to 0.4 m: a sensor put on the floor
  /// sees it at a grazing angle, and the floor around may slope; 0.34 m on a recorded walk, which
  /// left a pick-up without its put-down and a false level): the floor manager holds its altitude
  /// by that, and a transition the lift opened ends on its floor. A hand-held rig's walk is then on
  /// its floor, in the map and its loop closures, instead of in a transition that only the next
  /// stairs close (120 s on one recorded walk; another was picked up and put down six times).
  void detect_lift(const LidarScan& scan, const FrontendResult& r) {
    if (cfg.robot.platform != Platform::Handheld || !cfg.multifloor.enabled) return;
    constexpr Timestamp kKeep = 4'000'000'000, kTrigger = 800'000'000, kBefore = 2'000'000'000,
                        kSettle = 400'000'000, kGiveUp = 5'000'000'000;
    constexpr double kMinLift = 0.3, kTriggerFloor = 0.10, kFloorKept = 0.4, kStill = 0.06;
    const gtsam::Pose3 T = r.T_odom_base * ext.T_base_lidar;
    lift_hist.push_back({scan.stamp, T.translation(), ground_under(scan, T)});
    while (lift_hist.front().stamp < scan.stamp - kKeep) lift_hist.pop_front();
    const LiftSample& now = lift_hist.back();
    if (!lift_trigger) {
      if (!now.ground) return;
      const double g_now = now.ground.value_or(0.0);
      for (const LiftSample& then : lift_hist) {
        if (then.stamp < now.stamp - kTrigger || !then.ground || &then == &now) continue;
        const Eigen::Vector3d d = now.sensor - then.sensor;
        if (std::abs(d.z()) >= kMinLift &&
            std::abs(g_now - then.ground.value_or(0.0)) <= kTriggerFloor &&
            std::abs(d.z()) >= 2.0 * d.head<2>().norm()) {
          lift_trigger = now.stamp;
          lift_sign = d.z() > 0 ? 1 : -1;
          break;
        }
      }
      return;
    }
    if (now.stamp - *lift_trigger > kGiveUp) {  // it never settled: not a lift
      lift_trigger.reset();
      return;
    }
    // Settled: the last 0.4 s within 6 cm; the lift ends at their first sample.
    if (now.stamp - lift_hist.front().stamp < kSettle) return;
    double lo = now.sensor.z(), hi = lo;
    size_t end = lift_hist.size() - 1;
    for (size_t k = lift_hist.size(); k > 0; --k) {
      const LiftSample& h = lift_hist[k - 1];
      if (h.stamp < now.stamp - kSettle) break;
      lo = std::min(lo, h.sensor.z());
      hi = std::max(hi, h.sensor.z());
      end = k - 1;
    }
    if (hi - lo > kStill) return;
    size_t start = end;
    for (size_t k = 0; k < lift_hist.size(); ++k)
      if (lift_hist[k].stamp >= *lift_trigger - kBefore && lift_hist[k].stamp <= *lift_trigger &&
          lift_sign * lift_hist[k].sensor.z() < lift_sign * lift_hist[start].sensor.z())
        start = k;
    std::optional<double> g0, g1;  // the floor seen nearest the start (back) and the end (on)
    for (size_t k = start + 1; k > 0 && !g0; --k) g0 = lift_hist[k - 1].ground;
    for (size_t k = end; k < lift_hist.size() && !g1; ++k) g1 = lift_hist[k].ground;
    lift_trigger.reset();
    if (!g0 || !g1) return;
    const double floor_moved = g1.value_or(0.0) - g0.value_or(0.0);
    const double dz = lift_hist[end].sensor.z() - lift_hist[start].sensor.z();
    if (std::abs(floor_moved) > kFloorKept || lift_sign * dz < kMinLift) return;
    const double lift = dz - floor_moved;
    // A transition the lift opened began after its start, or up to 3 s before by the IMU: its
    // vertical-acceleration window opens on the lift's push (as on a recorded hand-held walk).
    const FloorEvent ev = mgr.device_lifted(lift, lift_hist[start].stamp - 3'000'000'000);
    lift_hist.clear();
    log->log(LogLevel::Info, strprintf("the sensor was %s %.2f m over the same floor: not a floor "
                                       "change",
                                       lift > 0 ? "picked up" : "put down", std::abs(lift)));
    if (ev.kind != FloorEvent::Kind::None) on_floor_event(ev);
  }

  /// A drone's height is not its floor's: one that climbs 1.2 m and flies on over the same floor
  /// opened a level there (audit MULTI-10, ADR-0277). While it flies low over a floor's ground, the
  /// altitude the floor manager follows is that floor's, wherever it comes from. A storey up, that
  /// ground may be another floor's, seen down an atrium: the altitude is the drone's.
  void hold_height_over_ground(const LidarScan& scan, const FrontendResult& r) {
    if (cfg.robot.platform != Platform::Aerial || !cfg.multifloor.enabled || r.confined) return;
    constexpr double kStorey = 3.5, kLowAgain = 3.0, kSame = 0.3, kStep = 0.15;
    const gtsam::Pose3 T = r.T_odom_base * ext.T_base_lidar;
    // Seen farther away the higher it flies; close under it first, where a table is no floor.
    auto ground = ground_under(scan, T);
    if (!ground) ground = ground_under(scan, T, 8.0);
    const auto is_of = [&](FloorId f) {
      const auto it = drone.floors.find(f);
      return it != drone.floors.end() && ground && std::abs(*ground - it->second.ground) < kSame;
    };
    FloorId seen = is_of(drone.over) ? drone.over : -1;
    for (const auto& known : drone.floors)
      if (seen < 0 && is_of(known.first)) seen = known.first;
    if (ground && seen < 0 && mgr.state() == FloorState::OnFloor &&
        !drone.floors.count(mgr.floor())) {
      seen = mgr.floor();
      drone.floors[seen] = {*ground, T.z() - *ground - drone.lifted};
    }
    double lifted = drone.lifted;
    if (ground && seen >= 0 && T.z() - *ground < (seen == drone.over ? kStorey : kLowAgain)) {
      auto& of = drone.floors[seen];
      lifted = T.z() - *ground - of.first;
      of.ground += 0.01 * (*ground - of.ground);  // the odometry's height drifts, slowly
      drone.over = seen;
    } else if (drone.over >= 0 && T.z() - drone.floors[drone.over].ground >= kStorey) {
      lifted = 0.0;  // the ground in sight or not
      drone.over = -1;
    }
    const double change = lifted - drone.lifted;
    if (drone.over >= 0 ? std::abs(change) < kStep : change == 0.0) return;
    drone.lifted = lifted;
    if (debug_channel("FLOORS"))
      log->log(LogLevel::Debug,
               strprintf("the drone %.2f m high%s: %.2f m taken out of its altitude", T.z(),
                         drone.over < 0 ? ", over no floor's ground"
                                        : strprintf(", over floor %d's ground", drone.over).c_str(),
                         lifted));
    // Of the floor it is on, the device's; of another, or a storey up, the way there.
    if (drone.over < 0 || drone.over != mgr.last_floor()) {
      mgr.altitude_given_back(-change);
      return;
    }
    const FloorEvent ev = mgr.device_lifted(change, scan.stamp - 3'000'000'000);
    if (ev.kind != FloorEvent::Kind::None) on_floor_event(ev);
  }

  void feed_manager(const FrontendResult& r, Timestamp stamp) {
    // `multifloor.enabled: false`: one level, the floor manager never leaves floor 0 (an outdoor
    // drive has slopes, not floors). A tracking loss still splits sessions (handle_lost).
    if (!cfg.multifloor.enabled) return;
    watch_height_sensors(stamp);
    FloorSample fs;
    fs.stamp = stamp;
    fs.tracking_ok = r.valid;
    fs.vertical_observed = !r.confined;
    if (r.valid) {
      fs.position = r.T_odom_base.translation();
      fs.up_axis = Eigen::Vector3d(r.T_odom_base.rotation().matrix().col(2));
    }
    fs.baro_height = fresh_baro(stamp);
    // The attitude bounded by a provisional vertical (a start that moved, ADR-0164): the odometry's
    // slope may carry that vertical's error.
    if (!gravity.up() && gravity.up_provisional() && provisional_bounds())
      fs.attitude_slope_error = std::tan(GravityTracker::kProvisionalTiltDeg * M_PI / 180.0);
    // Until the IMU's heading is learned only the tilt's size is bounded, and the frame may lean:
    // what the IMU does not see of the odometry's tilt is no slope (ADR-0218).
    if (const auto up = gravity.up();
        up && r.valid && cfg.robot.platform == Platform::Ground && !imu_learned)
      fs.attitude_slope_error = frame_lean.add(
          stamp, *up, r.T_odom_base.rotation().matrix().transpose() * Eigen::Vector3d::UnitZ());
    // The heading learned, the IMU's tilt along the way is the slope the robot is on, which tells a
    // gentle ramp from the odometry's drift (ADR-0235).
    if (const auto up = gravity.up();
        up && r.valid && cfg.robot.platform == Platform::Ground && imu_learned) {
      fs.imu_tilt = up->head<2>() / std::max(up->z(), 0.5);
      fs.heading = r.T_odom_base.rotation().yaw();
    }
    if (r.valid && cfg.robot.platform == Platform::Handheld) {
      // The way is that of the last half metre: a scan's own step is the gait's.
      const Eigen::Vector2d here = fs.position.head<2>();
      if ((here - slope_from).norm() > 0.5) {
        slope_way = (here - slope_from).normalized();
        slope_from = here;
      }
      if (!slope_way.isZero()) fs.wall_slope = floor_slope.along(slope_way);
    }
    if (bridge_to(fs)) {
      // The frame's pose is from before what the steps decided (a ride ended, the frontend
      // restarted): fed now it would be a jump. The next frame goes on, not bridged from here.
      last_floor_sample.reset();
      return;
    }
    fs.imu_vertical_accel = take_vertical_accel(stamp);
    // The floor the last scan saw under a hand-held rig (detect_lift): it tells the device's height
    // from the floor's.
    if (r.valid && !r.confined && !lift_hist.empty() &&
        stamp - lift_hist.back().stamp < 200'000'000)
      fs.ground_z = lift_hist.back().ground;
    last_floor_sample = fs;
    event_stamp = stamp;
    on_floor_event(mgr.update(fs));
    if (mgr.state() == FloorState::OnFloor) floor_lost_standing(stamp);
  }

  /// All a map is made of, taken at one moment in a few milliseconds: `build` may run in another
  /// thread while the system goes on (ADR-0202). What changes later is copied: the graphs without
  /// their solvers, the transitions, the calibration. What a keyframe of a floor was made with (its
  /// cloud, its colours, its descriptors) never changes nor goes away while the system lives, and
  /// is pointed at: copying it is most of a save's time and memory.
  struct MapSource {
    struct Floor {
      FloorMetadata metadata;
      std::shared_ptr<const FloorGraph> graph;
    };
    struct Keyframe {
      const KeyframeInput* in = nullptr;
      const KfColors* colors = nullptr;
      const std::vector<float>* intensity = nullptr;
      const VisualKf* visual = nullptr;
      const ScanContext* sc = nullptr;
      const PointCloud* depth = nullptr;
      const VisualPayload* loaded_visual = nullptr;
    };
    Config cfg;
    Extrinsics ext;
    ResolvedModes modes;
    double sc_max_range = 0.0;
    std::string profile_yaml, calibration_yaml;
    std::vector<TransitionRecord> transitions;
    std::vector<Revisit> revisits;
    std::vector<GnssFix> gnss;
    EarlierRuns earlier_gnss;
    std::vector<Floor> floors;
    std::unordered_map<KeyframeId, Keyframe> keyframes;  ///< the floors'
    ColorImageStore images{0};                           ///< the images are shared
    bool batch = false;
    bool floor_change_open = false;

    const Keyframe& kf(KeyframeId id) const { return keyframes.at(id); }
    MapData build() const;
    /// The colours of keyframe `id`'s cloud in the saved map: its own image's, and for the points
    /// it did not see, the images of up to 8 other keyframes of its floor within 6 m, nearest
    /// first, where the point lies on the surface the image measured (ADR-0069). Empty without any.
    /// `pose_of`: where each keyframe of the floor stands in the map being written.
    std::vector<std::array<uint8_t, 3>> map_colors(
        const FloorGraph& g, const std::function<gtsam::Pose3(KeyframeId)>& pose_of, KeyframeId id,
        const std::vector<Eigen::Vector3f>& cloud) const {
      const size_t kViews = static_cast<size_t>(std::max(0, cfg.fusion.colorize_views));
      constexpr double kRadius = 6.0;  // m
      KfColors k;
      const KfColors* own = kf(id).colors;
      if (own && own->rgb.size() == cloud.size() && own->seen.size() == cloud.size()) {
        k = *own;
      } else if (images.empty()) {
        return {};
      } else {
        k.rgb.assign(cloud.size(), {128, 128, 128});
        k.seen.assign(cloud.size(), false);
      }
      if (!images.empty() && std::find(k.seen.begin(), k.seen.end(), false) != k.seen.end()) {
        const gtsam::Pose3 Xi = pose_of(id) * kf(id).in->T_base_sensor;
        std::vector<std::pair<double, KeyframeId>> near;
        for (KeyframeId j : g.keyframe_ids()) {
          bool any = false;
          for (size_t c = 0; c <= ext.T_base_extra_cameras.size(); ++c)
            any = any || images.find(j, c);
          if (j == id || !any) continue;
          const double d = (pose_of(j).translation() - pose_of(id).translation()).norm();
          if (d <= kRadius) near.push_back({d, j});
        }
        std::sort(near.begin(), near.end());
        if (near.size() > kViews) near.resize(kViews);
        std::vector<ColorView> views;
        views.reserve(near.size());
        for (const auto& [d, j] : near) {
          const VisualKf* v = kf(j).visual;
          for (size_t c = 0; c <= ext.T_base_extra_cameras.size(); ++c) {
            const RgbdFrame* image = images.find(j, c);
            if (!image) continue;
            gtsam::Pose3 T_base_cam = ext.camera(c);
            for (size_t i = 0; v && i < v->views(); ++i)
              if (v->view(i).camera == c) T_base_cam = v->view(i).T_base_cam;
            views.push_back({(pose_of(j) * T_base_cam).inverse() * Xi, image});
          }
        }
        colorize_from_views(cloud, views, cfg.sensors.camera.depth_max, 0.3, &k.rgb, &k.seen);
      }
      if (std::find(k.seen.begin(), k.seen.end(), true) == k.seen.end()) return {};
      return std::move(k.rgb);
    }
  };
  /// `batch`: the poses of a batch optimization of each floor run on copies (a save during the run,
  /// ADR-0101); otherwise the floors' estimates as they are (after `finalize`'s own optimization).
  std::shared_ptr<const MapSource> map_source(const std::string& profile_yaml, bool batch) const;
  /// A floor's metadata as the map saves it: its id, its level's altitude and where the odometry
  /// left it against the lowest floor (`root_origin`, ADR-0064).
  FloorMetadata floor_metadata(FloorId f, const Pose4& root_origin) const;
  /// What the fusion of the floors needs of the map and nothing else: the transitions and every
  /// floor's metadata and keyframe poses as the graphs have them now, without clouds (audit C-13).
  MapData placement_map() const;

  // The floors' placements the fusion found online (SlamSystem::online_placement) and what they
  // were computed from: a new transition, loop or floor computes them again.
  struct OnlinePlacementCache {
    std::vector<TransitionRecord> transitions;  // all of each: one may change in place
    size_t turned = 0, loops = 0, floors = 0;
    bool computed = false;
    SlamSystem::OnlinePlacement result;
  } online;
};

SlamSystem::SlamSystem(const Config& c, const Extrinsics& e, const SystemTuning& t,
                       std::shared_ptr<Logger> l)
    : impl_(std::make_unique<Impl>(c, e, t, std::move(l))) {}
SlamSystem::~SlamSystem() = default;

namespace {
/// A measurement on the common clock: its stamp plus its sensor's `time_offset` (ADR-0126). A copy
/// only when there is an offset.
template <class T>
const T& on_common_clock(const T& m, double offset_s, std::optional<T>& moved) {
  if (offset_s == 0.0) return m;
  moved = m;
  moved->stamp += static_cast<Timestamp>(std::llround(offset_s * 1e9));
  return *moved;
}
}  // namespace

void SlamSystem::add_imu(const ImuSample& given) {
  auto& s = *impl_;
  std::optional<ImuSample> moved;
  const ImuSample& raw = on_common_clock(given, s.cfg.sensors.imu.time_offset, moved);
  if (!s.cfg.sensors.imu.enabled) return;
  // One NaN sample used to leave the mounting and the pose NaN for good (ADR-0100).
  const Timestamp before = s.prev_imu.value_or(0);
  // One stamp of the future stopped the gyroscope's turn until the clock got there, and a corner
  // turned meanwhile stayed 90 deg off in the LiDAR's map (ADR-0268).
  switch (s.imu_stamps.add(raw.stamp)) {
    case StampWatch::Step::Ok:
      break;
    case StampWatch::Step::Back:
      s.imu_clock_back(raw.stamp);
      break;
    case StampWatch::Step::Drop:
      return s.refuse(
          s.rejected.imu_stamp,
          "IMU: sample not after the last one kept (out of order, or far off), dropped");
  }
  if (!valid_imu(raw))  // as missing: an IMU that sends only those measures nothing (FUS-03)
    return s.refuse(s.rejected.imu_invalid, "IMU: sample not finite or out of range, dropped");
  if (s.imu_frozen(raw)) {
    // As missing: the next sample that changes comes after a gap (watch_imu_gaps).
    return s.refuse(s.rejected.imu_frozen,
                    "IMU: the same sample repeated exactly, newly stamped (a frozen driver), "
                    "dropped as missing until it changes");
  }
  s.prev_imu = raw.stamp;
  s.imu_arrived = true;
  s.note_preview(raw);
  s.watch_imu_gaps(raw.stamp, before);
  // The accelerometer's calibration, in its own frame, before anything reads it (the mounting,
  // the gravity, the vertical acceleration): ADR-0072.
  s.imu_since_frame = true;
  ImuSample m = raw;
  if (s.accel_bias) m.accel -= *s.accel_bias;
  const bool at_full_scale = s.accel_saturated(raw);
  const bool saturated = s.accel_blinded(raw.stamp, at_full_scale) || at_full_scale;
  if (at_full_scale) ++s.rejected.imu_saturated;
  if (saturated) {
    s.saturated_stamps.push_back(raw.stamp);
    constexpr Timestamp kKeep = 600'000'000'000;
    while (raw.stamp - s.saturated_stamps.front() > kKeep) s.saturated_stamps.pop_front();
  }
  if (!saturated) s.imu_mount->add_imu(m);  // the mounting and the scale from its force
  if (!s.imu_checked)
    s.check_imu_against_tf();
  else if (s.imu_trusted)
    s.use_imu(m, true, !saturated);
}

void SlamSystem::preview_imu(const ImuSample& given) {
  auto& s = *impl_;
  if (!s.cfg.sensors.imu.enabled) return;
  std::optional<ImuSample> moved;
  s.note_preview(on_common_clock(given, s.cfg.sensors.imu.time_offset, moved));
}

void SlamSystem::add_baro(const BaroSample& given) {
  auto& s = *impl_;
  std::optional<BaroSample> moved;
  const BaroSample& b = on_common_clock(given, s.cfg.sensors.barometer.time_offset, moved);
  if (!s.baro_filter) return;
  // One reading of 0 Pa used to leave the height NaN and the session without a map (ADR-0100).
  const std::optional<Timestamp> before = s.prev_baro;
  if (!Impl::advances(s.prev_baro, b.stamp))
    return s.refuse(s.rejected.baro_stamp, "barometer: sample not after the previous one, dropped");
  if (!s.baro_filter->accepts(b.pressure_pa)) {
    s.prev_baro = before;  // as missing: one that sends only those measures nothing (FUS-03)
    return s.refuse(s.rejected.baro_invalid,
                    "barometer: pressure not finite or outside 30-120 kPa in its unit, dropped");
  }
  if (s.baro_frozen(b)) {
    s.prev_baro = before;
    return;
  }
  const bool unit_known = s.baro_filter->unit_scale().has_value();
  s.baro_since_frame = true;
  s.baro_arrived = true;
  s.baro_h = s.baro_filter->update(b.stamp, b.pressure_pa);
  if (s.baro_filter->last_outcome() == BaroFilter::Outcome::Held)
    s.refuse(s.rejected.baro_jump,
             "barometer: height jumped faster than any vertical motion (a spike, or a pressure "
             "step until it holds), sample held");
  else if (s.baro_filter->last_outcome() == BaroFilter::Outcome::StepTaken && s.log)
    s.log->log(LogLevel::Warn,
               strprintf("barometer: a pressure step of %.2f m of height with no motion that fast "
                         "(a door, the ventilation) taken into its reference (ADR-0155)",
                         s.baro_filter->last_step_m()));
  if (!unit_known && s.baro_filter->unit_scale().value_or(1.0) != 1.0 && s.log)
    s.log->log(
        LogLevel::Info,
        strprintf("barometer: its pressures are not in pascals (first %.6g): read as Pa x %g, "
                  "the unit a pressure near sea level is in (ADR-0100)",
                  b.pressure_pa, *s.baro_filter->unit_scale()));
}
void SlamSystem::add_baro_reference(const BaroSample& b) {
  auto& s = *impl_;
  if (!s.baro_filter) return;
  if (!s.baro_filter->accepts_base_station(b.pressure_pa))
    return s.refuse(
        s.rejected.baro_invalid,
        "barometer base station: pressure not finite or outside 30-120 kPa in its unit, "
        "dropped");
  s.baro_filter->set_base_station(b.pressure_pa);
}

void SlamSystem::add_gnss(const GnssFix& given) {
  auto& s = *impl_;
  std::optional<GnssFix> moved;
  const GnssFix& f = on_common_clock(given, s.cfg.sensors.gnss.time_offset, moved);
  if (!s.cfg.sensors.gnss.enabled) return;
  if (!std::isfinite(f.latitude_deg) || !std::isfinite(f.longitude_deg) ||
      !std::isfinite(f.altitude_m) || !f.covariance.allFinite() || !f.antenna.allFinite())
    return s.refuse(s.rejected.gnss_invalid,
                    "gnss: fix, covariance or antenna place not finite, dropped");
  s.gnss.push_back(f);
  if (s.cfg.sensors.gnss.correct_map && !s.frozen && usable(f)) s.fixes_to_tie.push_back(f);
}

void SlamSystem::add_odom(const OdomMeasurement& given) {
  auto& s = *impl_;
  std::optional<OdomMeasurement> moved;
  const OdomMeasurement& m =
      on_common_clock(given, s.cfg.sensors.external_odometry.time_offset, moved);
  if (!s.cfg.sensors.external_odometry.enabled) return;
  // One stamp of the future refused every pose after it until the clock got there.
  switch (s.odom_stamps.add(m.stamp)) {
    case StampWatch::Step::Ok:
      break;
    case StampWatch::Step::Back:
      s.ext_odom.clear();
      break;
    case StampWatch::Step::Drop:
      return s.refuse(
          s.rejected.odom_stamp,
          "odometry: pose not after the last one kept (out of order or repeated), dropped");
  }
  if (!valid_pose(m.pose))
    return s.refuse(s.rejected.odom_invalid,
                    "odometry: pose not finite, too far to be on the Earth, or its quaternion no "
                    "rotation, dropped");
  // A pose further from the odometry's own track than any motion is held: dropped if a spike,
  // re-anchored if a reset (ADR-0185).
  const auto kept = s.odom_gate.update(m);
  if (s.odom_gate.last_outcome() == OdomJumpGate::Outcome::Held)
    s.refuse(s.rejected.odom_jump,
             "odometry: pose jumped further than any motion (a spike, or a reset until it holds), "
             "held");
  else if (s.odom_gate.last_outcome() == OdomJumpGate::Outcome::StepTaken && s.log)
    s.log->log(
        LogLevel::Warn,
        strprintf("odometry: it jumped %.2f m and %.1f deg and went on from there (a reset of "
                  "its driver, or a relocalization in its own frame): taken as a reset, its "
                  "poses re-anchored to go on from the track (ADR-0185)",
                  s.odom_gate.last_step_m(), s.odom_gate.last_step_deg()));
  for (const auto& k : kept) s.ext_odom.push_back(k);
  constexpr Timestamp kKeep = 10'000'000'000;  // ns
  while (!s.ext_odom.empty() && s.ext_odom.front().stamp < m.stamp - kKeep) s.ext_odom.pop_front();
}

namespace {
constexpr Timestamp kKeepPoses = 1'000'000'000;  // ns, of the scans' and the frames'
}

void SlamSystem::add_rgbd(const RgbdFrame& f) {
  RigFrame one;  // the caller's frame, not a copy: gone when this returns
  one.views.push_back({0, std::shared_ptr<const RgbdFrame>(std::shared_ptr<void>(), &f)});
  add_rig(one);
}

void SlamSystem::place_extra_camera(size_t i, const gtsam::Pose3& T_base_camera) {
  auto& s = *impl_;
  s.ext.T_base_extra_cameras.at(i) = T_base_camera;
  if (s.visual_fe) s.visual_fe->place_extra_camera(i, T_base_camera);
}

void SlamSystem::add_rig(const RigFrame& given) {
  auto& s = *impl_;
  if (!s.visual_fe) return;
  const StageTimer timer(s.stages.frame);
  const size_t cameras = 1 + s.ext.T_base_extra_cameras.size();
  // An image shorter than its size made the depth lookups read past it (ADR-0100). Another
  // camera's leaves the rest of the frame.
  RigFrame rig;
  for (const CameraView& v : given.views) {
    if (!v.frame || v.camera >= cameras) continue;
    if (!valid_rgbd(*v.frame)) {
      s.refuse(s.rejected.rgbd_invalid,
               "camera: image sizes that do not match, or intrinsics or keypoints not "
               "finite: frame dropped");
      continue;
    }
    rig.views.push_back(v);
    std::optional<RgbdFrame> moved;
    on_common_clock(*v.frame, s.cfg.sensors.camera.time_offset, moved);
    if (moved) rig.views.back().frame = std::make_shared<const RgbdFrame>(std::move(*moved));
  }
  if (rig.views.empty()) return;
  const RgbdFrame& f = *rig.views.front().frame;
  const size_t lead = rig.views.front().camera;
  const gtsam::Pose3& T_base_lead = s.ext.camera(lead);
  if (!Impl::advances(s.prev_rgbd, f.stamp))
    return s.refuse(s.rejected.rgbd_stamp, "camera: frame not after the previous one, dropped");
  if (s.modes.odometry != OdometrySource::Camera) {
    // For the LiDAR's keyframes: their keypoints (loop closure candidates), colours and, with a
    // planar scanner, depth. Half a second of them (a bound on memory: colour and depth each).
    constexpr Timestamp kKeepCams = 500'000'000;  // ns
    for (const CameraView& v : rig.views) {
      auto& recent = s.recent_cams[v.camera];
      const bool owned = v.frame.use_count() > 0;  // not the caller's (add_rgbd)
      recent.push_back(owned ? v.frame : std::make_shared<const RgbdFrame>(*v.frame));
      while (recent.front()->stamp < f.stamp - kKeepCams) recent.pop_front();
    }
    return;
  }
  s.note_fresh(f.stamp);
  if (!s.gravity_done &&
      !s.init_gravity(depth_to_cloud(f.depth, f.K, 4, s.tuning.visual.tracker.depth), T_base_lead,
                      f.stamp))
    return;  // waiting for the IMU to level the start
  s.frame_stamp = f.stamp;
  s.cur_rgbd = &f;
  s.cur_camera = lead;
  struct Clear {
    const RgbdFrame*& p;
    ~Clear() { p = nullptr; }
  } clear_rgbd{s.cur_rgbd};
  s.level_frame();
  SensorFrame sf;
  sf.stamp = f.stamp;
  sf.rgbd = &f;
  if (cameras > 1) sf.rig = &rig;
  const auto odom = s.modes.odometry_prior ? s.ext_odom_at(f.stamp) : std::nullopt;
  if (odom) sf.odom = &*odom;
  if (s.planar())
    sf.up_base = s.plane_up();  // also bounds the tracking's own tilt
  else if (s.imu_trusted && s.imu_fresh(f.stamp))
    s.attitude_up(sf);
  FrontendResult r = [&] {
    const StageTimer tracking(s.stages.tracking);
    return s.visual_fe->process(sf);
  }();
  s.note_tracking();
  s.check_frontend(r);
  s.to_plane(r);
  if (r.valid && !s.lidar_fe && f.stamp - s.last_tilt_check >= 1'000'000'000)
    s.check_accel_bias(f.stamp, depth_to_cloud(f.depth, f.K, 4, s.tuning.visual.tracker.depth),
                       T_base_lead, r);
  if (debug_channel("TRACK"))
    s.log->log(
        LogLevel::Debug,
        strprintf("track t=%.2f kps=%zu valid=%d inl=%d state=%d floor=%d pend=%d",
                  (f.stamp - 1000000000000LL) * 1e-9, f.keypoints.size(), r.valid,
                  r.quality.inliers, int(r.quality.state), s.current_floor(), s.pending.active));
  if (!r.valid) {
    s.handle_lost(f.stamp);
    s.feed_manager(r, f.stamp);
    return;
  }
  s.lost_since = 0;
  s.seen_again(f.stamp);
  s.follow_uncertainty(r, f.stamp, sf);
  s.last_pose = r.T_odom_base;
  s.last_pose_stamp = f.stamp;
  if (r.quality.state == TrackingState::Good) s.last_good = {f.stamp, r.T_odom_base};
  s.learn_imu_mounting(r, f.stamp);
  s.track_motion(r, f.stamp);
  s.feed_manager(r, f.stamp);
  s.frame_poses.emplace_back(f.stamp, *s.last_pose);
  while (s.frame_poses.front().first < f.stamp - kKeepPoses) s.frame_poses.pop_front();
  s.tie_fixes(s.frame_poses, false);
  if (r.is_keyframe) {
    const VisualKeyframeData& kd = s.visual_fe->last_keyframe();
    // One cloud, in the leading camera's frame, with what every camera saw.
    std::vector<Eigen::Vector3f> cloud = kd.cloud;
    for (const auto& o : kd.others) {
      const auto pts = transform_points(o.cloud, kd.T_base_cam.between(o.T_base_cam).matrix());
      cloud.insert(cloud.end(), pts.begin(), pts.end());
    }
    // Each point of the keyframe's cloud takes the colour of the pixel it came from (ADR-0068:
    // before, `colorize_cloud` coloured LiDAR points only, and a camera's map had no colour).
    const bool coloured = std::any_of(rig.views.begin(), rig.views.end(),
                                      [](const CameraView& v) { return !v.frame->rgb.empty(); });
    if (s.cfg.fusion.colorize_cloud && coloured) {
      Impl::KfColors& kc = s.keyframe_colors[s.next_kf];
      kc = {};
      for (size_t i = 0; i < rig.views.size(); ++i) {
        const VisualKeyframeData& d = i == 0 ? kd : kd.others[i - 1];
        const RgbdFrame& image = *rig.views[i].frame;
        std::vector<std::array<uint8_t, 3>> rgb(d.cloud.size(), {128, 128, 128});
        std::vector<bool> seen(d.cloud.size(), false);
        if (!image.rgb.empty())
          rgb = colorize_points(d.cloud, gtsam::Pose3(), image.K, image.rgb, nullptr, 0.3, 20.0,
                                {128, 128, 128}, &seen);
        kc.rgb.insert(kc.rgb.end(), rgb.begin(), rgb.end());
        kc.seen.insert(kc.seen.end(), seen.begin(), seen.end());
      }
    }
    s.insert_keyframe(r, std::move(cloud), T_base_lead, f.stamp, Impl::visual_of(kd));
  }
}

void SlamSystem::set_load_shedding(bool on) { impl_->shedding = on; }
size_t SlamSystem::loop_searches_shed() const { return impl_->loops_shed; }
StageTimes SlamSystem::take_stage_times() { return std::exchange(impl_->stages, {}); }

void SlamSystem::add_lidar(const LidarScan& given) {
  auto& s = *impl_;
  const StageTimer timer(s.stages.frame);
  std::optional<LidarScan> moved;
  const LidarScan& in_scan = on_common_clock(given, s.cfg.sensors.lidar.time_offset, moved);
  if (!s.lidar_fe || s.modes.odometry != OdometrySource::Lidar) return;
  if (!Impl::advances(s.prev_lidar, in_scan.stamp))
    return s.refuse(s.rejected.lidar_stamp, "LiDAR: scan not after the previous one, dropped");
  // Points that are not finite are taken out (a copy only when there is one).
  std::optional<LidarScan> cleaned;
  if (!std::all_of(in_scan.points.begin(), in_scan.points.end(),
                   [](const Eigen::Vector3f& p) { return p.allFinite(); })) {
    cleaned = in_scan;
    s.refuse(s.rejected.lidar_points, "LiDAR: points not finite, taken out of their scans",
             drop_nonfinite_points(*cleaned));
  }
  const LidarScan& scan = cleaned ? *cleaned : in_scan;
  s.note_fresh(scan.stamp);
  if (!s.gravity_done && !s.init_gravity(scan.points, s.ext.T_base_lidar, scan.stamp))
    return;  // waiting for the IMU to level the start
  s.frame_stamp = scan.stamp;
  s.cur_scan = &scan;
  struct Clear {
    const LidarScan*& p;
    ~Clear() { p = nullptr; }
  } clear_scan{s.cur_scan};
  s.level_frame();
  SensorFrame f;
  f.stamp = scan.stamp;
  f.lidar = &scan;
  // The robot's own odometry, when the profile makes it the LiDAR's prior (ADR-0071).
  const auto odom = s.modes.odometry_prior ? s.ext_odom_at(scan.stamp) : std::nullopt;
  if (odom) f.odom = &*odom;
  if (s.cfg.robot.platform == Platform::Ground) s.note_still(odom);
  // A ground robot's turns leave the IMU's heading on the base unobserved, and with it the
  // direction of every tilt the IMU reports: its gravity bounds the LiDAR's attitude once the
  // accelerations have shown that heading (ADR-0058). Before, a TF that has the IMU turned half
  // around reads every slope backwards, but not steeper: the size of the tilt bounds it until then
  // (out of an elevator cabin the Summit XL's odometry took 7 deg of pitch on the level, a 2.7 m
  // ramp in 55 s, on a bag too short to show the heading).
  if (!s.planar() && s.imu_trusted && s.imu_fresh(scan.stamp)) {
    s.attitude_up(f);
    f.up_tilt_only = s.cfg.robot.platform == Platform::Ground && !s.imu_learned;
    // The IMU's vertical, for the scans whose height the registration does not hold (ADR-0132);
    // a ground robot's base keeps to its floor (ADR-0131).
    if (s.cfg.robot.platform != Platform::Ground && s.last_pose)
      f.vertical_accel = s.vertical_accel_between(s.last_pose_stamp, scan.stamp);
  }
  // The gyroscope's turn since the last pose, its heading drift (measured against the odometry out
  // of confined spaces) taken out: the rotation of a scan in an elevator cabin, where the
  // registration's goes wrong by tens of degrees as the person turns round in it.
  std::optional<gtsam::Rot3> raw_turn, R_prev;
  if (s.last_pose) {
    R_prev = s.last_pose->rotation();
    raw_turn = s.gyro_delta(s.last_pose_stamp, scan.stamp);
  }
  const double turn_s = (scan.stamp - s.last_pose_stamp) * 1e-9;
  if (raw_turn && R_prev) {
    const gtsam::Rot3& R = *R_prev;
    // Projected on the rotations: a product of matrices is not one to the last digit, and in a
    // confined space nothing else re-estimates the rotation it gives.
    f.gyro_delta = gtsam::Rot3::ClosestTo(
        (R.inverse() * gtsam::Rot3::Yaw(-s.heading_drift() * turn_s) * R * *raw_turn).matrix());
  }
  // The gyroscope's turn over the sweep, every 10 ms, when it covers the sweep (ADR-0188): a
  // sweep deskewed at the scans' velocity took the turn it changed in at the velocity before, and
  // put the pose that much after its stamp (20 to 40 ms on a drone's turns, NTU VIRAL).
  if (s.modes.gyro_deskew && s.imu_trusted && !scan.time_offsets_s.empty()) {
    constexpr Timestamp kStep = 10'000'000;  // ns
    const double sweep = *std::max_element(scan.time_offsets_s.begin(), scan.time_offsets_s.end());
    if (sweep > 0.0 && sweep < 0.5) {
      f.sweep_turn = s.sweep_turns(scan.stamp, kStep, static_cast<int>(std::ceil(sweep / 0.01)));
      f.sweep_turn_step = 0.01;
    }
  }
  FrontendResult r = [&] {
    const StageTimer tracking(s.stages.tracking);
    return s.lidar_fe->process(f);
  }();
  s.level_restart(f, r);
  s.note_tracking();
  s.check_frontend(r);
  if (r.confined) s.last_confined = scan.stamp;
  if (r.valid && !r.confined) s.leaving_cabin = false;
  if (r.valid && !r.confined) {
    s.observe_heading(scan.stamp, r.T_odom_base.rotation());
    s.check_accel_bias(scan.stamp, scan.points, s.ext.T_base_lidar, r);
    s.learn_moving_offset(scan, r);
  }
  if (debug_channel("GYRO") && r.valid && f.gyro_delta && R_prev)
    s.log->log(LogLevel::Debug,
               strprintf("gyro t=%.3f confined=%d drift=%.3f deg/s turn=%.3f of the gyroscope's "
                         "%.3f deg, registration off the gyroscope by %.2f deg",
                         scan.stamp * 1e-9, int(r.confined), s.heading_drift() * 180.0 / M_PI,
                         R_prev->between(r.T_odom_base.rotation()).yaw() * 180.0 / M_PI,
                         f.gyro_delta->yaw() * 180.0 / M_PI,
                         gtsam::Rot3::Logmap(
                             f.gyro_delta->between(R_prev->between(r.T_odom_base.rotation())))
                                 .norm() *
                             180.0 / M_PI));
  s.to_plane(r);
  if (debug_channel("TRACK"))
    s.log->log(
        LogLevel::Debug,
        strprintf(
            "scan t=%.2f pts=%zu valid=%d inl=%d fit=%.3f eig=%.4f facing_t=%.0f facing_r=%.0f "
            "up=%.0f imu_h=%d conf=%d state=%d yaw=%.2f z=%.3f",
            scan.stamp * 1e-9, scan.points.size(), r.valid, r.quality.inliers, r.quality.fitness,
            r.quality.min_eigenvalue, r.quality.translation_facing, r.quality.rotation_facing,
            r.quality.up_facing, int(r.quality.height_from_imu), int(r.confined),
            int(r.quality.state), r.valid ? r.T_odom_base.rotation().yaw() * 180.0 / M_PI : 0.0,
            r.valid ? r.T_odom_base.z() : 0.0));
  if (!r.valid) {
    s.wheel_window.clear();
    s.handle_lost(scan.stamp);
    s.feed_manager(r, scan.stamp);
    return;
  }
  s.check_against_wheels(scan.stamp, r.T_odom_base, f.odom);
  s.lost_since = 0;
  s.seen_again(scan.stamp);
  s.follow_uncertainty(r, scan.stamp, f);
  s.last_pose = r.T_odom_base;
  s.last_pose_stamp = scan.stamp;
  if (r.unobserved) {  // in the odometry frame until the keyframe (ADR-0103)
    Eigen::Matrix<double, 6, 6> R6 = Eigen::Matrix<double, 6, 6>::Zero();
    R6.block<3, 3>(0, 0) = R6.block<3, 3>(3, 3) = r.T_odom_base.rotation().matrix();
    s.unobserved_odom += R6 * *r.unobserved * R6.transpose();
    ++s.unobserved_scans;
  }
  if (r.quality.state == TrackingState::Good) s.last_good = {scan.stamp, r.T_odom_base};
  if (r.turns && s.imu_mount) s.learn_gyro_scale(*r.turns);
  s.learn_imu_mounting(r, scan.stamp);
  s.track_motion(r, scan.stamp);
  if (r.valid && r.is_keyframe && s.cfg.robot.platform == Platform::Handheld)
    s.floor_slope.add(r.T_odom_base * s.ext.T_base_lidar, s.lidar_fe->last_keyframe_cloud());
  if (r.valid && r.is_keyframe) s.level_by_walls(r, scan.stamp);
  s.feed_manager(r, scan.stamp);
  // A floor change starting while the chain is anchored: the keyframe not added is (ADR-0135).
  if (s.mgr.state() != FloorState::OnFloor || s.pending.active) s.add_skipped();
  // Also in a confined scan: a sensor put on the floor sees only what is near (a recorded walk:
  // 17 s unseen, the put-down closed as a ramp and a level). In a cabin the odometry
  // sees no vertical motion, so it cannot look like a lift.
  s.detect_lift(scan, r);
  s.hold_height_over_ground(scan, r);
  // The pose the keyframe takes: the restart's when the frontend restarted at this scan.
  s.scan_poses.emplace_back(scan.stamp, *s.last_pose);
  while (s.scan_poses.front().first < scan.stamp - kKeepPoses) s.scan_poses.pop_front();
  if (!r.confined) s.mark_heading(scan.stamp, *s.last_pose);
  s.tie_fixes(s.scan_poses, r.confined);
  if (r.is_keyframe && s.anchor_on_revisit(r, s.lidar_fe->last_keyframe_cloud(), scan.stamp))
    return;
  if (r.is_keyframe) {
    // The image nearest to the sweep in time, the camera where it was when it was taken
    // (ADR-0081): a ZED's newest frame is 100-240 ms older than the sweep, and until this none
    // within 60 ms of it had arrived: no keypoints, no colours. At 0.5 m/s, 200 ms is 10 cm.
    struct Image {
      size_t camera;
      std::shared_ptr<const RgbdFrame> frame;
      gtsam::Pose3 T_base_cam;
    };
    std::vector<Image> images;  // one of each camera that has it (ADR-0242)
    std::optional<Impl::VisualKf> vis;
    for (size_t c = 0; s.visual_fe && c < s.recent_cams.size(); ++c) {
      const auto image = s.keyframe_image(scan.stamp, c);
      if (!image) continue;
      images.push_back({c, image->first, image->second});
      const VisualObservation obs = make_observation(*image->first, s.tuning.visual.tracker.depth);
      Impl::VisualKf v{obs.keypoints, obs.p_cam, image->first->K, image->second, c, {}};
      if (!vis)
        vis = std::move(v);
      else
        vis->others.push_back(std::move(v));
    }
    const KeyframeId id = s.next_kf;
    const bool added = s.insert_keyframe(r, s.lidar_fe->last_keyframe_cloud(), s.ext.T_base_lidar,
                                         scan.stamp, vis);
    if (added && !s.lidar_fe->last_keyframe_intensity().empty())
      s.keyframe_intensity[id] = s.lidar_fe->last_keyframe_intensity();
    if (!added) return;
    for (const Image& image : images) {
      const RgbdFrame& img = *image.frame;
      const gtsam::Pose3& T_base_cam = image.T_base_cam;
      if (s.cfg.fusion.colorize_cloud && !img.rgb.empty()) {
        // The scan's colours from this image, as the map had them at save time (now also live).
        if (const auto* cloud = s.backend.cloud(id)) {
          const gtsam::Pose3 T_cam_lidar = T_base_cam.inverse() * s.ext.T_base_lidar;
          const auto known = s.keyframe_colors.find(id);
          if (known == s.keyframe_colors.end()) {
            Impl::KfColors& kc = s.keyframe_colors[id];
            kc.rgb = colorize_points(*cloud, T_cam_lidar, img.K, img.rgb, &img.depth, 0.3, 20.0,
                                     {128, 128, 128}, &kc.seen);
          } else {  // what the cameras before it did not see
            Impl::KfColors& kc = known->second;
            std::vector<bool> seen;
            const auto rgb = colorize_points(*cloud, T_cam_lidar, img.K, img.rgb, &img.depth, 0.3,
                                             20.0, {128, 128, 128}, &seen);
            for (size_t i = 0; i < rgb.size(); ++i) {
              if (kc.seen[i] || !seen[i]) continue;
              kc.rgb[i] = rgb[i];
              kc.seen[i] = true;
            }
          }
        }
        // Kept for the other keyframes' points at save time, at the profile's scale (ADR-0069).
        if (s.cfg.fusion.colorize_views > 0 && !s.kfs.empty() && s.kfs.back().id == id) {
          const auto& kf = s.kfs.back();
          const auto dropped = s.keyframe_images.add(
              id, kf.session, kf.floor, kf.T_odom_base * T_base_cam,
              std::make_shared<RgbdFrame>(decimate_frame(
                  img, static_cast<int>(std::lround(1.0 / s.cfg.fusion.colorize_image_scale)))),
              image.camera);
          if (!dropped.empty() && !s.color_budget_said) {
            s.color_budget_said = true;
            s.log->log(LogLevel::Info,
                       strprintf("the keyframes' images for colouring reached "
                                 "fusion.colorize_memory_mb (%d MB): from now on the ones a newer "
                                 "image repeats are dropped first, then the oldest (ADR-0134)",
                                 s.cfg.fusion.colorize_memory_mb));
          }
        }
      }
      // A planar scanner sees one line of the room: the 3D of the map is the camera's depth, placed
      // by the scan's pose (ADR-0068).
      if (s.tuning.lidar.planar_scan && !img.depth.meters.empty()) {
        PointCloud cloud = depth_map_cloud(img, s.tuning.visual.cloud_stride,
                                           s.tuning.visual.tracker.depth, T_base_cam);
        PointCloud& all = s.depth_clouds[id];
        const bool fits = all.points.empty() || (all.colors.empty() == cloud.colors.empty());
        all.points.insert(all.points.end(), cloud.points.begin(), cloud.points.end());
        if (fits)
          all.colors.insert(all.colors.end(), cloud.colors.begin(), cloud.colors.end());
        else
          all.colors.clear();  // one camera without colour: none of the keyframe's
      }
    }
  }
}

SlamSystem::FloorStatus SlamSystem::floor_status() const {
  const auto& s = *impl_;
  FloorStatus st;
  st.state = s.pending.active ? FloorState::Lost : s.mgr.state();
  st.floor = s.current_floor();
  st.pending = s.pending.active;
  st.num_floors = s.mgr.num_floors();
  st.altitude = s.mgr.altitude();
  st.session = s.session;
  if (!s.transitions.empty()) st.last_transition = s.transitions.back().type;
  st.height_known = st.floor < 0 || !s.height_unknown.count(st.floor);
  st.placed = st.floor < 0 || !s.unplaced.count(st.floor);
  // On a frozen map a floor change ends with a relocalization on the floor reached: between
  // floors the robot is not localized either (a cabin rises unseen by the odometry).
  st.localized = !s.pending.active && !(s.frozen && s.mgr.state() == FloorState::InTransition) &&
                 !s.nowhere_yet(s.session);
  return st;
}

std::optional<gtsam::Pose3> SlamSystem::floor_anchor_from_odom() const {
  const auto& s = *impl_;
  const FloorId f = s.mgr.last_floor();
  const auto fl = s.backend.floors();
  if (std::find(fl.begin(), fl.end(), f) == fl.end() || s.unplaced.count(f)) return std::nullopt;
  return s.backend.floor(f).T_odom_floor().inverse();
}

std::optional<gtsam::Pose3> SlamSystem::floor_from_odom() const {
  const auto& s = *impl_;
  const FloorId f = s.mgr.last_floor();
  const auto fl = s.backend.floors();
  if (std::find(fl.begin(), fl.end(), f) == fl.end()) return std::nullopt;
  const FloorGraph& g = s.backend.floor(f);
  const auto ids = g.keyframe_ids();
  if (ids.empty()) return g.T_odom_floor().inverse();
  // The optimized pose of the latest keyframe against the odometry's when it was taken: the
  // drift the graph has corrected so far (zero until a loop closes). Heading and position only:
  // both frames are levelled by gravity, and the keyframe's own roll and pitch (a robot on a
  // ramp, 3.5 deg on a Summit XL recording) would tilt the whole odometry frame about the
  // keyframe and lift points tens of metres away by metres.
  // After a revisit (ADR-0135), the keyframe the chain was re-anchored on, where the registration
  // put the odometry.
  // On a frozen map the run's latest keyframe on it: the map's keyframes may be stamped later than
  // the run's (another recording), and the floor's last in time would then be one of them.
  const auto latest = s.last_kf_in_graph.find(f);
  KeyframeId at = s.frozen && latest != s.last_kf_in_graph.end() && g.has(latest->second)
                      ? latest->second
                      : ids.back();
  gtsam::Pose3 O = s.backend.keyframe(at).T_odom_base;
  if (s.anchored() && s.last_kf && s.last_kf_pose && g.has(*s.last_kf)) {
    at = *s.last_kf;
    O = *s.last_kf_pose;
  } else if (s.backend.keyframe(at).stamp < s.restart_stamp) {
    // The odometry restarted after that keyframe, at the pose the graph corrected
    // (restart_frontend): it is in the floor's frame already, and that keyframe's correction would
    // be applied again (re-audit ROB-08: a run on a loaded map published 33 m off through a ride,
    // until a keyframe of the floor reached; ADR-0180).
    return g.T_odom_floor().inverse();
  }
  const gtsam::Pose3 X = g.pose(at);
  const auto yaw = [](const gtsam::Rot3& R) {
    const Eigen::Matrix3d m = R.matrix();
    return std::atan2(m(1, 0), m(0, 0));
  };
  const gtsam::Rot3 Rz = gtsam::Rot3::Yaw(yaw(X.rotation()) - yaw(O.rotation()));
  return gtsam::Pose3(Rz, X.translation() - Rz.rotate(O.translation()));
}

size_t SlamSystem::odometry_restarts() const { return impl_->restarts; }

std::vector<std::pair<Timestamp, gtsam::Pose3>> SlamSystem::floor_path(FloorId floor) const {
  const auto& s = *impl_;
  std::vector<std::pair<Timestamp, gtsam::Pose3>> out;
  const auto fl = s.backend.floors();
  if (std::find(fl.begin(), fl.end(), floor) == fl.end()) return out;
  const FloorGraph& g = s.backend.floor(floor);
  for (KeyframeId id : g.keyframe_ids()) out.push_back({g.node(id).stamp, g.pose(id)});
  return out;
}

size_t SlamSystem::Impl::thinning(const FloorGraph& g, size_t max_points) const {
  if (max_points == 0) return 1;
  size_t total = 0;
  for (KeyframeId id : g.keyframe_ids()) {
    if (const auto* cloud = backend.cloud(id)) total += cloud->size();
    const auto d = depth_clouds.find(id);
    if (d != depth_clouds.end()) total += d->second.points.size();
  }
  return std::max<size_t>(1, (total + max_points - 1) / max_points);
}

std::vector<Eigen::Vector3f> SlamSystem::floor_cloud(FloorId floor, double voxel,
                                                     size_t max_points) const {
  const auto& s = *impl_;
  const auto fl = s.backend.floors();
  if (std::find(fl.begin(), fl.end(), floor) == fl.end()) return {};
  const FloorGraph& g = s.backend.floor(floor);
  const size_t k = s.thinning(g, max_points);
  VoxelAccumulator acc(voxel);  // not every point held first (PERF-08)
  const auto add = [&](const std::vector<Eigen::Vector3f>& pts, const Eigen::Matrix4d& T) {
    if (k > 1)
      acc.add(every_kth(pts, k), T, {}, {0, 0, 0});
    else
      acc.add(pts, T, {}, {0, 0, 0});
  };
  for (KeyframeId id : g.keyframe_ids()) {
    const auto* cloud = s.backend.cloud(id);
    if (!cloud || cloud->empty()) continue;
    add(*cloud, (g.pose(id) * s.backend.keyframe(id).T_base_sensor).matrix());
    const auto d = s.depth_clouds.find(id);
    if (d != s.depth_clouds.end()) add(d->second.points, g.pose(id).matrix());
  }
  return acc.points();
}

PointCloud SlamSystem::floor_cloud_colored(FloorId floor, double voxel, size_t max_points) const {
  const auto& s = *impl_;
  PointCloud out;
  const auto fl = s.backend.floors();
  if (std::find(fl.begin(), fl.end(), floor) == fl.end()) return out;
  const FloorGraph& g = s.backend.floor(floor);
  const size_t k = s.thinning(g, max_points);
  VoxelAccumulator acc(voxel);  // not every point held first (PERF-08)
  bool any = false;
  const std::array<uint8_t, 3> grey{128, 128, 128};
  const std::vector<std::array<uint8_t, 3>> none;
  for (KeyframeId id : g.keyframe_ids()) {
    const auto* cloud = s.backend.cloud(id);
    if (cloud && !cloud->empty()) {
      const auto pts = k > 1 ? every_kth(*cloud, k) : *cloud;
      const auto kc = s.keyframe_colors.find(id);
      const bool own = kc != s.keyframe_colors.end() && kc->second.rgb.size() == cloud->size();
      any = any || own;
      acc.add(pts, (g.pose(id) * s.backend.keyframe(id).T_base_sensor).matrix(),
              own ? (k > 1 ? every_kth(kc->second.rgb, k) : kc->second.rgb) : none, grey);
    }
    const auto d = s.depth_clouds.find(id);
    if (d != s.depth_clouds.end() && !d->second.points.empty()) {
      const auto pts = k > 1 ? every_kth(d->second.points, k) : d->second.points;
      const bool own = d->second.colors.size() == d->second.points.size();
      any = any || own;
      acc.add(pts, g.pose(id).matrix(),
              own ? (k > 1 ? every_kth(d->second.colors, k) : d->second.colors) : none, grey);
    }
  }
  if (!any) {
    out.points = acc.points();
    return out;
  }
  return acc.colored();
}

void SlamSystem::new_session() {
  auto& s = *impl_;
  if (!s.odom_fe || !s.last_pose) return;
  s.restart_frontend();
  const FloorId f = s.mgr.last_floor();
  s.bridge_from =
      s.last_kf_on_floor.count(f) ? std::optional<KeyframeId>(s.last_kf_on_floor[f]) : std::nullopt;
  s.last_kf.reset();
  s.last_kf_pose.reset();
  ++s.session;
  s.log->log(LogLevel::Info, "new session requested");
}

Result<void> SlamSystem::mark_floor_change(TransitionType type, FloorId target, bool below) {
  auto& s = *impl_;
  if (target < 0 && s.frozen)
    return Error{"the map is frozen (localization only): no floor is added to it"};
  if (s.frozen && s.pending.active) {
    // Not localized: the operator says the floor the robot is on, which its relocalization then
    // keeps to (ADR-0192), as `output.start_floor` at the start.
    if (!s.mapped_floor(target))
      return Error{strprintf("floor %d is not a floor of the map", target)};
    s.mgr.place_on_level(target);
    s.level_known = true;
    s.pending.from_floor = target;
    s.pending.floor_given = true;
    s.pending.kf_before.reset();
    s.pending.alike.clear();
    s.log->log(
        LogLevel::Info,
        strprintf("frozen map: floor %d given; the robot is placed by a place of it", target));
    return {};
  }
  // The target was not passed on: every mark opened a new floor above, a floor reached again
  // included, which then shared no loop with its first visit (audit MULTI-07).
  if (target >= 0 && static_cast<size_t>(target) >= s.mgr.num_floors())
    return Error{strprintf("floor %d does not exist (%zu floors)", target, s.mgr.num_floors())};
  if (target >= 0 && target == s.mgr.floor())
    return Error{strprintf("the robot is already on floor %d", target)};
  const FloorEvent ev = s.mgr.mark_floor_change(type, target, below);
  if (ev.kind != FloorEvent::Kind::TransitionEnded) return Error{"no floor change recorded"};
  s.on_floor_event(ev);
  return {};
}

bool SlamSystem::frozen() const { return impl_->frozen; }
std::map<FloorId, gtsam::Pose3> SlamSystem::loaded_placement() const {
  return impl_->loaded_placement;
}
std::optional<Timestamp> SlamSystem::first_localized() const { return impl_->localized_at; }
const std::vector<KeyframeInfo>& SlamSystem::keyframes() const { return impl_->kfs; }
const std::vector<AcceptedLoop>& SlamSystem::loops() const { return impl_->backend.loops(); }
const std::vector<TransitionRecord>& SlamSystem::transitions() const { return impl_->transitions; }
FloorId SlamSystem::current_floor() const { return impl_->current_floor(); }
SessionId SlamSystem::current_session() const { return impl_->session; }
TrackingQuality SlamSystem::tracking_quality() const {
  return impl_->odom_fe ? impl_->odom_fe->quality() : TrackingQuality();
}
std::optional<gtsam::Pose3> SlamSystem::current_pose_odom() const { return impl_->last_pose; }
Eigen::Matrix<double, 6, 6> SlamSystem::odometry_covariance() const {
  const auto& s = *impl_;
  const double lost_s = s.lost_since ? (s.frame_stamp - s.last_pose_stamp) * 1e-9 : 0.0;
  Eigen::Matrix<double, 6, 6> P = s.uncertainty.covariance_lost_for(lost_s);
  if (s.unseen_ride_since) {  // the cabin carries the robot, the odometry sees it still
    const double z = s.tuning.backend.bridge_speed * (s.frame_stamp - s.unseen_ride_since) * 1e-9;
    P(2, 2) += z * z;
  }
  return P;
}
std::optional<SlamSystem::Velocity> SlamSystem::velocity() const {
  const auto& s = *impl_;
  if (s.lost_since || s.vel_recent.empty()) return std::nullopt;
  Velocity v;
  const size_t n = std::min<size_t>(3, s.vel_recent.size());
  for (auto it = s.vel_recent.end() - static_cast<std::ptrdiff_t>(n); it != s.vel_recent.end();
       ++it) {
    v.linear += it->v / static_cast<double>(n);
    v.angular += it->w / static_cast<double>(n);
  }
  return v;
}
std::optional<std::vector<KeypointUse>> SlamSystem::keypoint_use() const {
  const auto& s = *impl_;
  if (!s.visual_fe || s.modes.odometry != OdometrySource::Camera) return std::nullopt;
  return s.visual_fe->last_keypoint_use();
}
std::optional<double> SlamSystem::baro_height() const { return impl_->baro_h; }
const InputRejections& SlamSystem::input_rejections() const { return impl_->rejected; }
std::optional<double> SlamSystem::floor_altitude(FloorId floor) const {
  const auto& s = *impl_;
  if (floor < 0 || static_cast<size_t>(floor) >= s.mgr.num_floors()) return std::nullopt;
  return s.mgr.level_altitude(floor);
}
const Backend& SlamSystem::backend() const { return impl_->backend; }
size_t SlamSystem::cross_floor_candidates_seen() const { return impl_->cross_floor_seen; }
size_t SlamSystem::ambiguous_loops_refused() const { return impl_->ambiguous_loops; }
size_t SlamSystem::revisit_keyframes_skipped() const { return impl_->revisit_skipped; }
size_t SlamSystem::ambiguous_relocalizations() const { return impl_->ambiguous_relocalizations; }
size_t SlamSystem::unknown_floor_relocalizations() const {
  return impl_->unknown_floor_relocalizations;
}
size_t SlamSystem::height_lost_transitions() const { return impl_->height_lost_transitions; }
size_t SlamSystem::odometry_disagreements() const { return impl_->odometry_disagreements; }

MapData SlamSystem::finalize(const std::string& profile_yaml) {
  auto& s = *impl_;
  s.resolve_at_end();
  s.say_never_placed();
  s.judge_accel_bias(30);
  s.backend.optimize_all();
  return s.map_source(profile_yaml, /*batch=*/false)->build();
}

MapData SlamSystem::snapshot(const std::string& profile_yaml) const {
  return snapshot_task(profile_yaml)();
}

std::function<MapData()> SlamSystem::snapshot_task(const std::string& profile_yaml) const {
  return [src = impl_->map_source(profile_yaml, /*batch=*/true)] { return src->build(); };
}

SlamSystem::OnlinePlacement SlamSystem::online_placement() const {
  Impl& s = *impl_;
  const size_t loops = s.backend.loops().size(), floors = s.backend.floors().size();
  Impl::OnlinePlacementCache& c = s.online;
  // A frozen map's floors stay where it placed them (ADR-0192).
  if (s.frozen) return c.result;
  if (c.computed && c.transitions == s.transitions && c.turned == s.rides_turned &&
      c.loops == loops && c.floors == floors)
    return c.result;
  c.computed = true;
  c.transitions = s.transitions;
  c.turned = s.rides_turned;
  c.loops = loops;
  c.floors = floors;
  ++c.result.version;
  c.result.map_from_floor.clear();
  if (floors < 2 || s.transitions.empty()) return c.result;
  // The fusion `strataslam fuse` runs on a saved map, without what needs the clouds (the floors'
  // structure registered against each other, the search for one level split in two) or the user
  // (anchors): what the transitions, their measured heights and the floor height prior say.
  FusionOptions opt;
  opt.floor_height_prior = s.cfg.multifloor.floor_height_prior;
  opt.auto_stacking = false;
  opt.same_level_max_dz = 0.0;
  const Result<FusionResult> fused = fuse(s.placement_map(), opt);
  if (!fused || !fused.value().finite()) return c.result;
  // A floor the fusion placed by the height prior alone, its transitions rejected, keeps where the
  // odometry placed it: the prior is a guess, the transition was measured.
  const std::set<FloorId> guessed = fused.value().placed_by_prior_alone();
  // Nor does one reached across a turn nothing measured (ADR-0168): the fusion would place it where
  // the odometry left it.
  for (const auto& [f, X] : fused.value().floor_to_map)
    if (!guessed.count(f) && !s.unplaced.count(f))
      c.result.map_from_floor[f] = gtsam::Pose3(gtsam::Rot3::Yaw(X.theta()), X.translation());
  return c.result;
}

size_t SlamSystem::undecided_keyframes() const {
  // Not every keyframe on no floor: a cabin's, of a ride that ended, stay out of the map for good.
  return impl_->transit_kfs.size() + (impl_->pending.active ? impl_->pending.kfs.size() : 0);
}

FloorMetadata SlamSystem::Impl::floor_metadata(FloorId f, const Pose4& root_origin) const {
  FloorMetadata md;
  md.id = f;
  if (static_cast<size_t>(f) < mgr.num_floors()) md.altitude_m = mgr.level_altitude(f);
  const Pose4 X = root_origin.inverse() * placed_origin(f);
  md.placement =
      Eigen::Vector4d(X.theta(), X.translation().x(), X.translation().y(), X.translation().z());
  md.placed = !unplaced.count(f);  // ADR-0168: where the odometry left it, not a placement
  md.height_known = !height_unknown.count(f);  // ADR-0174: its height a guess
  for (const KeyframeId id : backend.floor(f).keyframe_ids())
    if (!places.count(id)) md.not_places.push_back(id);  // ADR-0179
  return md;
}

Result<void> SlamSystem::load_map(const MapData& map, std::optional<FloorId> start_floor,
                                  bool frozen) {
  auto& s = *impl_;
  if (s.last_pose || !s.kfs.empty() || !s.backend.keyframe_ids().empty())
    return Error{"a map is loaded before the run's first sample"};
  if (map.floors.empty()) return Error{"the map has no floor"};
  if (!s.lidar_fe || s.modes.odometry != OdometrySource::Lidar)
    return Error{"a map is loaded for a run of the LiDAR's odometry only"};
  // The floors in the order of their ids; the lowest is the map frame (ADR-0064).
  std::vector<const FloorData*> floors;
  floors.reserve(map.floors.size());
  for (const auto& f : map.floors) floors.push_back(&f);
  std::sort(floors.begin(), floors.end(),
            [](const FloorData* a, const FloorData* b) { return a->metadata.id < b->metadata.id; });
  if (floors.front()->metadata.id != 0) return Error{"the map has no floor 0"};
  const FloorId last = floors.back()->metadata.id;
  if (start_floor && (*start_floor < 0 || *start_floor > last))
    return Error{strprintf("start floor %d is not a floor of the map", *start_floor)};
  KeyframeId next = 0;
  SessionId session = 0;
  for (const FloorData* fd : floors) {
    const FloorMetadata& md = fd->metadata;
    if (md.cloud_frame != "base")
      return Error{
          strprintf("floor %d: its clouds are in the sensor's frame (a map written before "
                    "`cloud_frame`), not loadable",
                    md.id)};
    if (!md.sensors.empty() && md.sensors.front() != "lidar")
      return Error{strprintf("floor %d was mapped by the camera's odometry, not loadable", md.id)};
    if (!md.placement && floors.size() > 1)
      return Error{
          strprintf("floor %d has no placement (a map written before it), not loadable", md.id)};
    if (fd->keyframes.empty()) return Error{strprintf("floor %d has no keyframe", md.id)};
    for (const auto& k : fd->keyframes) {
      next = std::max(next, k.id + 1);
      session = std::max(session, k.session + 1);
    }
  }
  // The levels: each floor's height above floor 0, the level it was first reached from and that
  // transition's height variance (as the floor manager keeps them, ADR-0143).
  std::vector<double> heights(static_cast<size_t>(last) + 1, std::nan(""));
  std::vector<FloorId> parents(heights.size(), 0);
  std::vector<double> variances(heights.size(), 0.0);
  parents[0] = -1;
  for (const FloorData* fd : floors) {
    const FloorMetadata& md = fd->metadata;
    heights[static_cast<size_t>(md.id)] =
        md.altitude_m ? *md.altitude_m : (md.placement ? (*md.placement)[3] : 0.0);
  }
  heights[0] = 0.0;
  std::set<FloorId> guessed;
  for (size_t f = 1; f < heights.size(); ++f) {
    const auto md = std::find_if(floors.begin(), floors.end(), [&](const FloorData* fd) {
      return fd->metadata.id == static_cast<FloorId>(f);
    });
    for (const TransitionRecord& t : map.transitions) {
      if (t.to != static_cast<FloorId>(f) || t.from < 0 || static_cast<size_t>(t.from) >= f)
        continue;
      parents[f] = t.from;
      variances[f] = t.covariance(3, 3);
      // Nothing measured the way to it; or nothing ties it to the others at all (ADR-0283).
      if (t.type == TransitionType::Unknown && !t.continuous_tracking &&
          (md == floors.end() || !(*md)->metadata.height_known)) {
        guessed.insert(static_cast<FloorId>(f));
        if (md == floors.end() || !(*md)->metadata.placed) parents[f] = -1;
      }
      // A level no keyframe reached: placed by the transition that opened it.
      if (std::isnan(heights[f]) && t.delta_z && !std::isnan(heights[static_cast<size_t>(t.from)]))
        heights[f] = heights[static_cast<size_t>(t.from)] + *t.delta_z;
      break;
    }
    if (std::isnan(heights[f])) return Error{strprintf("level %zu has no height in the map", f)};
  }
  if (!s.mgr.restore_levels(heights, parents, variances, guessed))
    return Error{"the map's levels are not a tree from floor 0"};
  if (const std::string moved = s.mounting_changed(map.calibration_yaml); !moved.empty())
    s.log->log(LogLevel::Warn, moved);
  // Each floor's keyframes at their saved poses, their clouds in the LiDAR's frame as the run's
  // scans are (the profile's mounting: the map keeps them in the base frame).
  const gtsam::Pose3 T_lb = s.ext.T_base_lidar.inverse();
  const auto pose = [](const Eigen::Vector3d& t, const Eigen::Quaterniond& q) {
    return gtsam::Pose3(gtsam::Rot3(q.normalized().toRotationMatrix()), gtsam::Point3(t));
  };
  for (const FloorData* fd : floors) {
    const FloorMetadata& md = fd->metadata;
    const Eigen::Vector4d p = md.placement ? *md.placement : Eigen::Vector4d::Zero();
    const gtsam::Pose3 T_map_floor(gtsam::Rot3::Yaw(p[0]), gtsam::Point3(p[1], p[2], p[3]));
    std::vector<KeyframeInput> in;
    for (const auto& k : fd->keyframes) {
      KeyframeInput kf;
      kf.id = k.id;
      kf.stamp = k.stamp_ns;
      kf.session = k.session;
      kf.floor = md.id;
      kf.T_odom_base = T_map_floor * pose(k.t, k.q);
      kf.T_base_sensor = s.ext.T_base_lidar;
      if (const auto u = fd->unreliable.find(k.id); u != fd->unreliable.end())
        kf.tracking = u->second == "lost" ? TrackingState::Lost : TrackingState::Degraded;
      if (const auto c = fd->clouds.find(k.id); c != fd->clouds.end())
        kf.cloud = transform_points(c->second.points, T_lb.matrix());
      in.push_back(std::move(kf));
    }
    if (auto r = s.backend.load_floor(md.id, T_map_floor, in, fd->edges); !r) return r;
    if (md.placed) s.loaded_placement[md.id] = T_map_floor;
    const FloorGraph& g = s.backend.floor(md.id);
    for (KeyframeId id : g.keyframe_ids()) {
      const KeyframeInput& kf = s.backend.keyframe(id);
      s.kfs.push_back({kf.id, kf.stamp, kf.session, kf.floor, kf.T_odom_base});
      // A keyframe the saved run made no place (a cabin's, a climb's) stays none (re-audit
      // CIERRE-14: registered when the map was loaded, it undid ADR-0107; ADR-0179).
      const bool place =
          std::find(md.not_places.begin(), md.not_places.end(), id) == md.not_places.end();
      if (place) s.register_place(id);
      // The LiDAR's place, which the relocalization on a loaded map uses whatever closes the loops.
      if (place && s.modes.loop_closure == LoopSource::Camera && !kf.cloud.empty()) {
        ScanContext sc = s.place_of(kf);
        s.sc_for(kf.floor).add(kf.id, sc);
        s.sc_of[kf.id] = std::move(sc);
      }
      if (const auto c = fd->clouds.find(id); c != fd->clouds.end() &&
                                              c->second.colors.size() == c->second.points.size() &&
                                              !c->second.colors.empty())
        s.keyframe_colors[id] = {c->second.colors,
                                 std::vector<bool>(c->second.colors.size(), true)};
      if (const auto c = fd->clouds.find(id);
          c != fd->clouds.end() && c->second.intensity.size() == c->second.points.size() &&
          !c->second.intensity.empty())
        s.keyframe_intensity[id] = c->second.intensity;
      if (const auto d = fd->depth_clouds.find(id); d != fd->depth_clouds.end())
        s.depth_clouds[id] = d->second;
      if (const auto v = fd->visual.find(id); v != fd->visual.end())
        s.loaded_visual[id] = v->second;
    }
    s.level_kf[md.id] = g.keyframe_ids().front();
    s.last_kf_on_floor[md.id] = g.keyframe_ids().back();
    for (const auto& r : fd->revisits)
      if (g.has(r.anchor))
        s.revisits.push_back(
            {r.stamp_ns, md.id, r.anchor, g.pose(r.anchor).between(pose(r.t, r.q))});
  }
  s.transitions = map.transitions;
  s.loaded_mid_change = map.floor_change_open;
  // Its GNSS fixes, placed again with the run's at each save (ADR-0191).
  for (const FloorData* fd : floors) s.earlier_gnss.add(*fd);
  // A floor the saved run did not place stays so: its placement is where the odometry left it.
  for (const FloorData* fd : floors)
    if (!fd->metadata.placed) s.unplaced.insert(fd->metadata.id);
  // And one whose height it did not measure (ADR-0174).
  for (const FloorData* fd : floors)
    if (!fd->metadata.height_known) s.height_unknown.insert(fd->metadata.id);
  s.next_kf = next;
  s.session = session;
  s.frozen = frozen;
  s.loaded_kf_end = next;
  s.level_known = start_floor.has_value();
  // The run's first session waits for its relocalization on the map, as after a loss.
  s.pending = Impl::Pending{};
  s.pending.active = true;
  s.pending.on_loaded_map = true;
  s.pending.from_floor = start_floor.value_or(0);
  s.pending.floor_given = start_floor.has_value();
  if (start_floor) s.mgr.place_on_level(*start_floor);
  s.log->log(LogLevel::Info,
             strprintf("map loaded%s: %zu floor(s), %zu keyframes; the run is placed on it by "
                       "relocalization%s",
                       frozen ? " (frozen: localization only)" : "", floors.size(), s.kfs.size(),
                       start_floor ? strprintf(" on floor %d", *start_floor).c_str() : ""));
  if (map.floor_change_open && !start_floor)
    s.log->log(LogLevel::Warn,
               "the map was saved while the robot's floor was not known (on stairs, in an elevator "
               "or lost), and the floor it went to may not be in it: give the floor the run starts "
               "on (`output.start_floor`)");
  return {};
}

MapData SlamSystem::Impl::placement_map() const {
  MapData m;
  m.transitions = transitions;
  const auto floors = backend.floors();
  if (floors.empty()) return m;
  const Pose4 root_origin = placed_origin(*std::min_element(floors.begin(), floors.end()));
  for (FloorId f : floors) {
    const FloorGraph& g = backend.floor(f);
    FloorData fd;
    fd.metadata = floor_metadata(f, root_origin);
    for (KeyframeId id : g.keyframe_ids()) {
      const gtsam::Pose3 X = g.pose(id);
      KeyframeRecord kr;
      kr.id = id;
      kr.stamp_ns = g.node(id).stamp;
      kr.session = g.node(id).session;
      kr.t = X.translation();
      kr.q = Eigen::Quaterniond(X.rotation().matrix());
      fd.keyframes.push_back(kr);
    }
    m.floors.push_back(std::move(fd));
  }
  return m;
}

std::shared_ptr<const SlamSystem::Impl::MapSource> SlamSystem::Impl::map_source(
    const std::string& profile_yaml, bool batch) const {
  auto src = std::make_shared<MapSource>();
  MapSource& m = *src;
  m.cfg = cfg;
  m.ext = ext;
  m.modes = modes;
  m.sc_max_range = tuning.scan_context.max_range;
  m.profile_yaml = profile_yaml;
  m.calibration_yaml = calibration_yaml();
  m.transitions = transitions;
  m.revisits = revisits;
  m.gnss = gnss;
  m.earlier_gnss = earlier_gnss;
  m.images = keyframe_images;
  m.batch = batch;
  // The robot is between two floors, or on one not decided: a run that goes on with this map does
  // not know whether it has the floor it starts on.
  m.floor_change_open =
      !frozen && cfg.multifloor.enabled &&
      (mgr.state() == FloorState::InTransition || (open_tr.active && open_tr.new_floor) ||
       (pending.active && !floor_kept()));
  // A transition's keyframes on the way that a floor kept (one forgotten since is no place to
  // draw).
  for (TransitionRecord& t : m.transitions)
    t.transit.erase(std::remove_if(t.transit.begin(), t.transit.end(),
                                   [&](KeyframeId id) {
                                     return !backend.has_keyframe(id) ||
                                            backend.keyframe(id).floor < 0;
                                   }),
                    t.transit.end());
  // Every floor where the odometry left it, in the frame of the lowest one: the building as the
  // live view draws it (ADR-0064).
  const auto floors = backend.floors();
  Pose4 root_origin;  // read only inside the loop below, which has a floor
  if (!floors.empty()) root_origin = placed_origin(*std::min_element(floors.begin(), floors.end()));
  const auto in = [](const auto& map, KeyframeId id) {
    const auto it = map.find(id);
    return it == map.end() ? nullptr : &it->second;
  };
  for (FloorId f : floors) {
    m.floors.push_back({floor_metadata(f, root_origin), backend.floor(f).frozen()});
    for (KeyframeId id : backend.floor(f).keyframe_ids())
      m.keyframes[id] = {&backend.keyframe(id), in(keyframe_colors, id), in(keyframe_intensity, id),
                         in(visual_kf, id),     in(sc_of, id),           in(depth_clouds, id),
                         in(loaded_visual, id)};
  }
  return src;
}

MapData SlamSystem::Impl::MapSource::build() const {
  const MapSource& s = *this;
  MapData m;
  m.strataslam_version = kVersion;
  m.profile_yaml = profile_yaml;
  m.calibration_yaml = calibration_yaml;
  m.transitions = transitions;
  m.floor_change_open = floor_change_open;
  for (const Floor& floor : floors) {
    const FloorId f = floor.metadata.id;
    const FloorGraph& g = *floor.graph;
    const std::map<KeyframeId, gtsam::Pose3> batched =
        batch ? g.batch_poses() : std::map<KeyframeId, gtsam::Pose3>();
    const std::function<gtsam::Pose3(KeyframeId)> pose_of = [&](KeyframeId id) {
      return batch ? batched.at(id) : g.pose(id);
    };
    FloorData fd;
    fd.metadata = floor.metadata;
    // Every sensor the run used, the odometry's first (audit A6-05: only the odometry sensor was
    // listed).
    fd.metadata.sensors = {s.modes.odometry == OdometrySource::Lidar ? "lidar" : "camera"};
    const auto& sc = s.cfg.sensors;
    if (sc.camera.enabled && s.modes.odometry == OdometrySource::Lidar)
      fd.metadata.sensors.push_back("camera");
    if (sc.lidar.enabled && s.modes.odometry != OdometrySource::Lidar)
      fd.metadata.sensors.push_back("lidar");
    if (sc.imu.enabled) fd.metadata.sensors.push_back("imu");
    if (sc.barometer.enabled) fd.metadata.sensors.push_back("barometer");
    if (sc.external_odometry.enabled) fd.metadata.sensors.push_back("external_odometry");
    // The origins of the clouds' rays in the base frame, for the free space of a grid (ADR-0068).
    fd.metadata.cloud_origin =
        (s.modes.odometry == OdometrySource::Lidar ? s.ext.T_base_lidar : s.ext.T_base_camera)
            .translation();
    // The route driven again, placed by the keyframes it was anchored on (ADR-0135).
    for (const auto& rv : s.revisits) {
      if (rv.floor != f || !g.has(rv.anchor)) continue;
      const gtsam::Pose3 X = pose_of(rv.anchor) * rv.T_anchor_base;
      RevisitRecord rr;
      rr.stamp_ns = rv.stamp;
      rr.anchor = rv.anchor;
      rr.t = X.translation();
      rr.q = Eigen::Quaterniond(X.rotation().matrix());
      fd.revisits.push_back(rr);
    }
    // The floor cloud, voxel by voxel as the keyframes come: not every point of the floor held
    // first, which doubled the memory at the save (PERF-08).
    VoxelAccumulator floor_acc(s.cfg.output.voxel_size);
    bool colored = false;  // some keyframe has colours: the floor cloud is coloured, grey elsewhere
    bool colors_fit = true;  // and each one's colours are one per point (else none, as before)
    const std::array<uint8_t, 3> grey{128, 128, 128};
    for (KeyframeId id : g.keyframe_ids()) {
      const FloorGraph::Node& node = g.node(id);
      const Keyframe& k = s.kf(id);
      const gtsam::Pose3 X = pose_of(id);
      KeyframeRecord kr;
      kr.id = id;
      kr.stamp_ns = node.stamp;
      kr.session = node.session;
      kr.t = X.translation();
      kr.q = Eigen::Quaterniond(X.rotation().matrix());
      fd.keyframes.push_back(kr);
      // A keyframe the odometry did not track well: where the map is less sure (ADR-0193).
      if (const TrackingState st = k.in->tracking; st != TrackingState::Good)
        fd.unreliable[id] = st == TrackingState::Lost ? "lost" : "degraded";
      if (std::find(fd.metadata.sessions.begin(), fd.metadata.sessions.end(), node.session) ==
          fd.metadata.sessions.end()) {
        fd.metadata.sessions.push_back(node.session);
      }
      const auto* cloud = &k.in->cloud;
      if (!cloud->empty()) {
        // Saved in the keyframe's base frame (`cloud_frame: base`): placed by its pose alone.
        PointCloud pc;
        pc.points = transform_points(*cloud, k.in->T_base_sensor.matrix());
        // Its colours: a LiDAR's points from the camera image taken at the same time and from
        // the images around it, a camera's from their own pixels (ADR-0068, ADR-0069); kept with
        // the keyframe's cloud as well.
        std::vector<std::array<uint8_t, 3>> c = s.map_colors(g, pose_of, id, *cloud);
        // And the LiDAR's intensities, which the floor's voxels average (ADR-0193).
        if (k.intensity && k.intensity->size() == cloud->size()) pc.intensity = *k.intensity;
        floor_acc.add(*cloud, (X * k.in->T_base_sensor).matrix(), c, grey,
                      {static_cast<uint32_t>(id), Eigen::Vector3f::Zero(),
                       pc.intensity.empty() ? nullptr : &pc.intensity});
        if (!c.empty()) {
          colored = true;
          colors_fit = colors_fit && c.size() == cloud->size();
          pc.colors = std::move(c);
        }
        fd.clouds[id] = std::move(pc);
        if (k.visual) {
          VisualPayload vp;
          vp.descriptor_cols = static_cast<uint32_t>(kDescriptorBytes);
          for (size_t i = 0; i < k.visual->keypoints.size(); ++i) {
            const auto& p = k.visual->keypoints[i];
            const auto& p_cam = k.visual->p_cam[i];
            vp.keypoints.push_back(
                {p.u, p.v, p.response, p_cam ? static_cast<float>(p_cam->z()) : 0.f});
            vp.descriptors.insert(vp.descriptors.end(), p.descriptor.begin(), p.descriptor.end());
          }
          fd.visual[id] = std::move(vp);
        } else if (k.loaded_visual) {
          fd.visual[id] = *k.loaded_visual;
        }
        if (k.sc)
          fd.lidar[id] = ScanContextDatabase::to_payload(
              *k.sc, static_cast<uint32_t>(cloud->size()), static_cast<float>(s.sc_max_range));
      }
      // A planar scanner's keyframe: the camera's depth, the 3D of the floor cloud (ADR-0068).
      if (k.depth && !k.depth->points.empty()) {
        const bool own = k.depth->colors.size() == k.depth->points.size();
        floor_acc.add(k.depth->points, X.matrix(),
                      own ? k.depth->colors : std::vector<std::array<uint8_t, 3>>(), grey,
                      {static_cast<uint32_t>(id), s.ext.T_base_camera.translation().cast<float>()});
        colored = colored || own;
        fd.depth_clouds[id] = *k.depth;
        fd.metadata.depth_origin = s.ext.T_base_camera.translation();
      }
    }
    fd.edges = g.edge_records();
    // Where each transition leaves and reaches this floor, as keyframes.csv places its keyframes
    // (ADR-0193); and its keyframes on the way that are on this floor.
    for (TransitionRecord& t : m.transitions) {
      const auto at = [&](KeyframeId id) {
        const gtsam::Point3 p = pose_of(id).translation();
        return std::array<double, 3>{p.x(), p.y(), p.z()};
      };
      if (t.from == f && g.has(t.kf_before)) t.at_from = at(t.kf_before);
      if (t.to == f && g.has(t.kf_after)) t.at_to = at(t.kf_after);
    }
    // Each voxel with the keyframe that saw it nearest, how many saw it and how far (ADR-0193).
    if (floor_acc.size() > 0) fd.floor_cloud = floor_acc.cloud(colored && colors_fit);
    m.floors.push_back(std::move(fd));
  }
  // The map on the Earth, from the GNSS fixes on its trajectory (ADR-0191).
  georeference_map(m, s.gnss, {}, s.earlier_gnss);
  return m;
}

}  // namespace strataslam
