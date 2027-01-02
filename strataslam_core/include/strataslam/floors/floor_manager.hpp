#pragma once

#include <Eigen/Core>
#include <deque>
#include <memory>
#include <optional>
#include <set>
#include <tuple>
#include <utility>
#include <vector>

#include "strataslam/common/logging.hpp"
#include "strataslam/common/types.hpp"
#include "strataslam/config/config.hpp"
#include "strataslam/floors/transition.hpp"

namespace strataslam {

enum class FloorState { OnFloor, InTransition, Lost };

/// Thresholds of the floor manager. All have documented defaults and are overridable.
struct FloorManagerConfig {
  std::optional<double> floor_height_prior = 3.0;  ///< m
  /// m, used when there is no prior. A stair's landing is as high: a climb walked to that height
  /// is a level once the robot walks plateau_travel_m on it or leaves it the other way, not when it
  /// waits there (ADR-0136).
  double min_vertical_change = 1.5;
  double level_tolerance_factor = 0.4;  ///< a level matches within this x prior (or x min change)
  double depart_dz = 0.30;              ///< m of odometry height change that opens a transition
  double baro_depart = 0.50;            ///< m of barometric height change that opens a transition
  double settle_s =
      2.0;  ///< s of calm before a transition may close (x2.5 without prior, but for a ride)
  double calm_vz = 0.06;     ///< m/s
  double calm_slope = 0.04;  ///< climb per metre travelled (2.3 deg) above which the robot is not
                             ///< calm: a gentle ramp is slower than calm_vz
  double slope_long_window_s = 8.0;  ///< s of the longer slope window that keeps a transition open
                                     ///< through the flicker of a gentle ramp
  double calm_slope_long = 0.025;    ///< climb per metre over that window (>= 3 m travelled)
  /// A level is also recognized by its plateau, whatever its height: calm for plateau_s while the
  /// robot travels plateau_travel_m, after a change of at least plateau_min_change. A stair landing
  /// lasts a few seconds; a floor is lived on. It is what accepts a mezzanine that is not a
  /// multiple of the prior.
  double plateau_s = 20.0;
  double plateau_travel_m = 10.0;
  double plateau_min_change = 1.0;
  double calm_slope_window_s =
      2.0;  ///< s over which that slope is measured (only while moving >= 1 m)
  double elevator_baro_min = 1.0;  ///< m, barometric change that identifies an elevator
  double elevator_static_ratio =
      0.5;                           ///< odometry change must be below this x the barometric change
  double ramp_max_slope_deg = 15.0;  ///< stairs are steeper, ramps gentler
  double slope_window_m = 1.0;       ///< horizontal run over which slopes are measured
  double aerial_max_horizontal =
      0.5;  ///< horizontal run per metre climbed below which motion is "vertical"
  double imu_depart_accel =
      0.25;                   ///< m/s^2, 1 s mean of vertical acceleration that opens a transition
  double imu_depart_s = 0.5;  ///< s above the threshold before the transition opens
  double imu_calm_accel = 0.10;  ///< m/s^2
  double elevator_imu_min =
      1.0;  ///< m, vertical change measured by the IMU that identifies an elevator
  /// s of IMU calm, once the cabin's integrated speed is back near zero, that end a ride the IMU
  /// measures: its height is integrated up to there, without waiting for the odometry to calm down
  /// (a person walks out of the cabin at once).
  double ride_stop_s = 1.0;
  /// m/s, the fastest a walking body or a ground robot climbs (stairs: under 1 m/s). The odometry's
  /// height moving faster between two samples of a transition is not motion but a registration
  /// that lost the height: a 16-ring LiDAR's on a stair landing jumped 7-15 m/s, then took the
  /// floor above for the copy of it it had left (audit PIPE-04). Not for an aerial platform.
  double max_body_vz = 2.0;
  double max_transition_s = 120.0;     ///< forced close after this long unsettled and no climb
  double tracking_loss_timeout = 2.0;  ///< s
  bool aerial_platform = false;        ///< robot.platform == aerial
  /// robot.platform == ground: a cabin carries it standing still, so the IMU measures a ride only
  /// while the base does not travel (its vibration while driving averages to tenths of m/s^2).
  bool ground_platform = false;
  /// robot.platform == handheld: the sensor's height over its floor changes as it is picked up or
  /// put down (ADR-0076).
  bool handheld_platform = false;
};

struct FloorSample {
  Timestamp stamp = 0;
  bool tracking_ok = false;                            ///< odometry valid for this sample
  Eigen::Vector3d position = Eigen::Vector3d::Zero();  ///< odometry position (valid if tracking_ok)
  /// Base z axis in the odometry frame (unit): how the robot is tilted. A real ramp tilts it by the
  /// slope; a drift of the odometry in z does not.
  std::optional<Eigen::Vector3d> up_axis;
  std::optional<double> baro_height;         ///< m, filtered, relative to boot
  std::optional<double> imu_vertical_accel;  ///< m/s^2, gravity-free, world frame
  /// A hand-held rig: the height of the floor its LiDAR sees under it, in the odometry's frame.
  std::optional<double> ground_z;
  /// false: the odometry tracks but cannot see the body's vertical motion (a confined space, an
  /// elevator cabin: it tracks the cabin, which climbs with the body). Its altitude is then held.
  bool vertical_observed = true;
  /// m/m: a slope the odometry may show from its attitude alone, beyond what the frontend's tilt
  /// bound allows (the IMU's provisional vertical after a start that moved, ADR-0164; a lean of its
  /// frame the IMU does not see, ADR-0218). Added to the slopes that make a climb.
  double attitude_slope_error = 0.0;
  /// The horizontal part of up in the base frame by the IMU, not by the odometry: on a ramp it
  /// changes by the slope, and a floor the odometry sees climb leaves it as it was (ADR-0235). Only
  /// with its heading on the base known. `heading`: the base's yaw in the odometry, rad.
  std::optional<Eigen::Vector2d> imu_tilt;
  double heading = 0.0;
  /// A hand-held LiDAR: the floor's climb per metre along the way, against its walls (ADR-0248).
  std::optional<double> wall_slope;
  /// A step between two frames far apart, at the IMU's pace (frames dropped, re-audit C13): its
  /// odometry is the last frame's, held, not measured, and says nothing of whether the base stands.
  bool bridged = false;
};

struct FloorEvent {
  enum class Kind { None, TransitionStarted, TransitionEnded, TrackingLost } kind = Kind::None;
  TransitionType type = TransitionType::Unknown;  ///< for TransitionEnded
  FloorId from = 0, to = 0;
  double delta_z = 0;  ///< m (the barometer's or the IMU's for elevators, odometric otherwise)
  HeightSource height_source = HeightSource::Unknown;  ///< which of the two, for an elevator
  bool continuous_tracking = false;
  /// Elevator or manual change: the odometry saw no vertical motion. The manager's altitude already
  /// includes `reset_dz`; the frontend should only restart (empty map), without shifting its z.
  bool needs_frontend_reset = false;
  /// An elevator's ride found out once over (ride_found): its height is the IMU's, as above, and
  /// the frontend is already on the floor reached.
  bool found_late = false;
  double reset_dz = 0;
  /// A ride the IMU measured with gaps in its samples where the cabin pushes or brakes: how far its
  /// height may be off for the speed changes they hide (one sigma, m; ADR-0208).
  double gap_sigma = 0;
  /// Of it, for the noise of its vertical acceleration (a strong vibration), when that is more than
  /// any ride's height is taken as known to (one sigma, m; ADR-0270).
  double noise_sigma = 0;
  /// TransitionStarted: the height change was seen by the barometer/IMU but not by the odometry, so
  /// the frontend should restart now to avoid matching the old floor's (possibly identical) map.
  bool vertical_unobserved = false;
  /// TransitionEnded with `from == to`: the transition the odometry opened ends at the onset of a
  /// ride the IMU now measures, which stays open (its own TransitionEnded follows). What was mapped
  /// until then belongs to the floor it left.
  bool ride_follows = false;
  /// TransitionEnded on a new level: an existing level the arrival is nearer than a whole level's
  /// change to (`min_vertical_change`, or half the prior) but farther than the level tolerance. The
  /// height cannot tell (stairs measured by the odometry differ by a fifth of a storey); the
  /// pipeline asks the place, and `revise_arrival` puts it on that level (ADR-0073).
  FloorId near_level = -1;
  /// TransitionEnded on a new level because the arrival could as well be either of two existing
  /// levels: its height, known within what the transitions to it measured, reaches past half the
  /// way between them (audit MULTI-06). Floors a storey apart may be built alike, and the place
  /// tells nothing of them (`near_level` is -1). Nearer than that they are two places: `near_level`
  /// is the nearest, `rivals` the others, and the place decides if it is seen on that one alone
  /// (ADR-0236).
  bool level_ambiguous = false;
  std::vector<FloorId> rivals;
  /// TransitionEnded with `from == to`, back at the height it left by jumps of the odometry's
  /// height faster than a body climbs (`max_body_vz`), not by a way down it followed. Without a
  /// height sensor its floor is unknown (audit PIPE-04).
  bool height_lost = false;
  /// Its last jump: the samples from there on are on the floor it is unknown (0: none).
  Timestamp height_lost_at = 0;
  /// TransitionEnded at a plateau the climb left the other way (ADR-0136): the last sample on it.
  /// What was mapped until then is on the floor reached; the way back opens its own transition at
  /// the next sample, before a keyframe can be taken on that floor (0: an ordinary end).
  Timestamp arrival_until = 0;
};

/// State machine OnFloor / InTransition(type) / Lost. Pure logic over scalar signals, so it is
/// tested with synthetic profiles and independent of any sensor frontend.
class FloorManager {
 public:
  explicit FloorManager(const FloorManagerConfig& config);
  /// Destination of the developer traces (debug_channel "ALT" and "FLOORS").
  void set_logger(std::shared_ptr<Logger> logger) { log_ = std::move(logger); }

  FloorEvent update(const FloorSample& s);
  /// End of the run with a transition still open: decides it now, with the last sample, as when
  /// max_transition_s runs out (a whole number of floors closes on a level, otherwise it stays on
  /// its floor). Returns the TransitionEnded event, or nothing when no transition is open.
  FloorEvent finish();

  /// Operator request (`~/mark_floor_change`): the robot is now on `target`, an existing level, or
  /// on a new one a storey above the current one (below with `below`). An event of kind None for a
  /// target that is no level.
  FloorEvent mark_floor_change(TransitionType type, FloorId target = -1, bool below = false);

  FloorState state() const { return state_; }
  /// True while a transition opened by the barometer/IMU (not by the odometry) is in progress.
  bool in_unobserved_transition() const {
    return state_ == FloorState::InTransition && acc_.unobserved;
  }
  /// About when the body left the floor of the transition under way, never later; 0 with none.
  Timestamp left_at() const { return state_ == FloorState::InTransition ? acc_.imu_onset : 0; }
  /// True while a transition the odometry is measuring (stairs, ramp) is in progress.
  bool in_observed_transition() const {
    return state_ == FloorState::InTransition && !acc_.unobserved;
  }
  /// Vertical speed (m/s) over the last second of tracked odometry while a transition the odometry
  /// is measuring is in progress; 0 otherwise.
  double climb_rate() const;
  /// The odometry was lost in a transition it was measuring which has gone nowhere: neither up nor
  /// down now, and by a fraction of a storey since it started (the odometry's own error opens one).
  /// Ends it on the floor it started on, so that the loss is one on a floor. None otherwise.
  FloorEvent end_idle_transition();
  /// Floor id for keyframes created now; -1 while a transition is in progress.
  FloorId floor() const { return state_ == FloorState::OnFloor ? floor_ : kUnassignedFloor; }
  FloorId last_floor() const { return floor_; }
  double altitude() const { return altitude_; }
  size_t num_floors() const { return levels_.size(); }
  double level_altitude(FloorId f) const { return levels_.at(static_cast<size_t>(f)); }
  /// m, how near a height must be to a level to be that level.
  double level_tolerance() const { return tolerance(); }
  /// The odometry was restarted with its height shifted by `dz` (a correction, not motion): keeps
  /// the altitude unchanged and forgets the vertical-speed history.
  void odometry_rebased(double dz);
  /// The odometry's frame was levelled (ADR-0279): the height goes on from where the next sample
  /// has it, and the change is a correction, not motion.
  void odometry_levelled();
  /// A hand-held sensor picked up or put down (from a table, the floor): its height changed by `dz`
  /// over the same floor, which the LiDAR saw under it before and after. Not motion between
  /// floors: the altitude is held where it was (as for a rebased odometry), and a transition the
  /// lift itself opened (since `since`) ends on its floor; in one open before, the lift is taken
  /// out of its height. Returns that ending (from == to), if any.
  FloorEvent device_lifted(double dz, Timestamp since);
  /// `dz` of height that device_lifted took out was no device's but the way to another floor (a
  /// drone a storey over the ground, or low over another floor's): the altitude has it again, and
  /// a floor change with it.
  void altitude_given_back(double dz);
  /// The IMU's readings are `scale` times what they were from now on (its mounting was learned),
  /// the scale with which it reads gravity at rest: the rest measured before does not hold any
  /// more, and the seconds held are taken to the new scale. `scale` <= 0: those do not hold either
  /// (the accelerometer's sign was wrong).
  void imu_rescaled(double scale);
  /// Creates a new level a storey above the current floor (used after an unobservable change),
  /// its height known to a storey (ADR-0167). `measured`: how much higher an IMU says it is (m,
  /// down negative), known no better.
  FloorId open_new_floor(std::optional<double> measured = std::nullopt);
  /// The floor the body is on, or the one the transition under way left, is a level of its own, and
  /// nothing ties its height to the others' (a run on a loaded map that was not placed on it): no
  /// floor change from it ends on one of them, whatever it measures (ADR-0283).
  FloorId open_unlinked_floor();
  /// The transition ended where it began: the level opened for the floor it left is withdrawn, and
  /// the body is on `f` as before it.
  void forget_unlinked_floor(FloorId f);
  /// A ride found out once it was over: the body, on a floor to the odometry, was carried `dz` (m,
  /// known to `sigma`) by a cabin that opened no transition (ADR-0281). As the end of a ride the
  /// IMU measured, but that the frontend goes on as it is. None in a transition, or if `dz` ends on
  /// the floor it is on.
  FloorEvent ride_found(double dz, double sigma);
  /// The level the last transition reached was its `near_level` after all (ADR-0073): the new level
  /// it opened is withdrawn. Only that level, and only until the next transition starts.
  bool revise_arrival(FloorId level);
  /// The robot has come back to its floor over a place mapped before, `rise` m above the floor's
  /// level (below it when negative): a floor has parts at different heights (ADR-0267). What the
  /// next transition measures is told from there too.
  void arrived_above(double rise) { arrival_rise_ = rise; }
  /// A saved map's levels (ADR-0146), before the first sample: their heights above level 0 (the
  /// first is 0), the level each was first reached from (-1 for level 0) and the variance of that
  /// transition (m^2). A later level with parent -1 is one nothing ties to those before it
  /// (open_unlinked_floor). `guessed`: those whose transition nothing measured. False, and nothing
  /// changed, when they do not make a level tree.
  bool restore_levels(const std::vector<double>& heights, const std::vector<FloorId>& parents,
                      const std::vector<double>& variances, const std::set<FloorId>& guessed = {});
  /// The robot is on level `f`, which it did not reach by a transition this run measured (a
  /// session placed on a loaded map, ADR-0146): its altitude becomes the level's.
  void place_on_level(FloorId f);
  /// Re-assigns the current floor (after a relocalization).
  void set_floor(FloorId f) {
    floor_ = f;
    arrival_rise_ = 0.0;
    state_ = FloorState::OnFloor;
  }

 private:
  Timestamp last_ride_dbg_ = 0;  ///< FLOORS debug channel: last trace of a ride's speed
  Timestamp last_ride_end_ = 0;  ///< the end of the last ride the IMU measured (its brake)
  double last_ride_ref_ = 0;  ///< m/s^2, the vertical acceleration at rest that ride measured from
  struct Acc {
    Timestamp t0 = 0;
    double alt0 = 0, baro0 = 0;
    bool had_baro = false;
    double s_h = 0;
    double s_h_open = 0;  ///< m, the part of s_h out of confined spaces
    Eigen::Vector3d last_pos = Eigen::Vector3d::Zero();
    std::vector<std::pair<double, double>> profile;  ///< (horizontal run, altitude)
    Timestamp calm_since = 0;
    double calm_run = 0;  ///< hrun_ then
    /// The last time the height settled, and the last time it moved by depart_dz (from
    /// `progress_alt`): max_transition_s counts from the latest of them and t0.
    Timestamp settled_at = 0, progress_at = 0;
    Timestamp path_at = 0;     ///< last_walk_ at the sample before
    Timestamp stood_from = 0;  ///< last_walk_ when the ride opened
    bool gentle = false;       ///< opened by a gentle climb of a storey
    bool by_tilt = false;      ///< opened by one the odometry alone would have taken for drift
    double progress_alt = 0;
    /// m of height gained while the long window was known calm: the odometry's drift on a floor,
    /// which update_on_floor follows and a transition kept open adds up (ADR-0161).
    double creep = 0;
    bool drift_told = false;  ///< said that a plateau is no level for it (once a transition)
    /// Altitude where it last settled at a floor's height, waiting to be walked on (ADR-0239).
    std::optional<double> settled_alt;
    /// Altitude when the IMU took over a transition the odometry had opened (ADR-0241).
    std::optional<double> ride_alt;
    Timestamp plateau_since = 0;  ///< start of the current plateau (no climb, height kept)
    double plateau_h0 = 0;        ///< s_h at that moment
    double plateau_alt = 0;       ///< altitude at that moment
    /// The barometric height at that moment.
    std::optional<double> plateau_baro;
    Timestamp plateau_last = 0;  ///< the last sample on it
    Timestamp plateau_seen = 0;  ///< how long of it the odometry saw the height (ADR-0254)
    /// The floor seen under a hand-held rig when the plateau started (ADR-0150).
    std::optional<double> plateau_ground;
    /// A hand-held rig left the plateau's height over the floor it started on: since then the
    /// sensor moved, not the floor (put down or picked up), until the lift is measured (0: no).
    Timestamp plateau_held_since = 0;
    std::optional<double> ground0;  ///< the floor seen under a hand-held rig before it opened
    bool unobserved = false;        ///< opened by baro/IMU while the odometry stayed put
    double odom_drift = 0;          ///< m, the odometry's height taken out for the barometer's
    Timestamp imu_onset = 0;        ///< start of the vertical-acceleration window that triggered it
    Timestamp az_over_since = 0;    ///< opened by the odometry: since when the IMU accelerates
    int ride_sign = 0;              ///< an IMU-measured ride: +1 up, -1 down, 0 not known yet
    double ride_push = 0;           ///< m/s, its acceleration along that sign (the cabin starting)
    double ride_brake = 0;          ///< m/s, its acceleration against it (the cabin braking)
    double smooth_pulse = 0;  ///< m/s, signed: what the pulse under way gained, clear of steps
    double smooth_top = 0;    ///< m/s, the most that one gained
    Timestamp last_ride_stamp = 0;  ///< its last sample
    Timestamp last_pulse = 0;       ///< its last pulse (a cabin starting or braking)
    double ride_s_h0 = 0;           ///< m, the horizontal run when it started
    double ride_open0 = 0;          ///< m, s_h_open when it started
    Timestamp ride_calm_since = 0;  ///< since when it has looked stopped
    Timestamp imu_end = 0;          ///< where the IMU's integration ends (0: now)
    double ride_ref = 0;            ///< m/s^2, the vertical acceleration before its onset
    double ride_v = 0;              ///< m/s, its speed from the 1 s means (from `ride_ref`)
    double ride_v_peak = 0;         ///< m/s, the largest |ride_v|
    Timestamp pulse1_end = 0;       ///< where its first pulse ended
    double pulse1_v = 0;            ///< m/s, ride_v there
    Timestamp gait_since = 0;       ///< since when the IMU has jolted as steps do
    Timestamp prev_stamp = 0;       ///< the last sample whose odometry saw the vertical (0: none)
    double prev_alt = 0;            ///< m, its altitude
    double jumped = 0;              ///< m, the altitude changed faster than `max_body_vz`
    Timestamp last_jump = 0;        ///< the sample after the last of those changes
  };
  struct Motion {
    double vz = 0;            ///< m/s, vertical speed of the odometry altitude (0 without odometry)
    double dh = 0;            ///< m, horizontal displacement since the previous sample
    bool lost_event = false;  ///< the odometry has been lost for longer than tracking_loss_timeout
  };
  void ingest_height_sensors(const FloorSample& s);
  bool climbs_confined(const FloorSample& s);
  Motion update_odometry(const FloorSample& s);
  FloorEvent update_on_floor(const FloorSample& s, const Motion& m);
  FloorEvent update_in_transition(const FloorSample& s, const Motion& m);
  double tolerance() const;
  bool valid_level_change(double dz) const;
  /// Any height from the first level's band up (with a prior, (1 - level_tolerance_factor) x
  /// prior): what a ride needs, which has no landing half-way (ADR-0158). Without a prior, the
  /// same as valid_level_change.
  bool measured_level_change(double dz) const;
  /// The open transition is a ride, as close_transition tells one: the barometer or the IMU
  /// measured a height the odometry did not follow.
  bool ride_measured(const FloorSample& s, double dz_odom) const;
  /// What the odometry climbed during the ride, without what it had before the IMU took it.
  double ride_odometry(double dz_odom) const;
  /// The odometry tracks a storey the other way to the IMU's `dz_imu`: no ride (ADR-0249).
  bool climbed_against(const FloorSample& s, double dz_imu) const;
  FloorEvent close_transition(const FloorSample& s, bool plateau = false);
  void look_near(FloorEvent& ev, size_t n_levels, double target);
  /// The decision of a settled (or forced) transition; nothing when it must keep waiting.
  /// `left_plateau`: decided at the plateau the climb has just left the other way (ADR-0136).
  FloorEvent decide_transition(const FloorSample& s, bool forced, bool left_plateau = false);
  /// A climb walked (not a ride, nor an aerial platform's flight) whose height is a level's may
  /// still be a stair's landing: without a prior (ADR-0136), or with one when the height is nearer
  /// half a storey than a whole number of them (ADR-0162). `dz_odom`: the odometry's part of `dz`,
  /// at least elevator_static_ratio of it when walked.
  bool landing_possible(double dz, double dz_odom) const;
  /// The transition ends on the floor it left, the floor's reference at the current height.
  FloorEvent end_on_floor(const FloorSample& s, double dz);
  /// A ride the IMU measures has braked: the cabin lost the speed it gained (ADR-0152).
  bool ride_braked() const;
  /// An IMU ride that was none: the transition goes back to the odometry.
  void drop_ride();
  /// The transition sits on a plateau it has lived on: plateau_s long, plateau_travel_m walked.
  /// The height a transition's progress is measured by: the barometer's (its 1.5 s mean) when the
  /// transition had one, the odometry's otherwise; none when that one is missing now.
  std::optional<double> progress_height(const FloorSample& s) const;
  bool lived_on(const FloorSample& s) const;
  /// The altitude's offset moved by `dz` without the odometry's frame moving (a lift, a plateau).
  void shift_altitude(double dz);
  /// The floor seen under a hand-held rig over the last 2 s (median), when seen often enough.
  std::optional<double> ground_now() const;
  /// A ground robot's base has not travelled over the last 2 s (any other platform: always).
  bool base_still(const FloorSample& s) const;
  FloorSample last_sample_;
  double median_slope() const;
  FloorId assign_level(double altitude, double tol_override, FloorId from, double sigma,
                       double gap_sigma);
  /// m^2, the variance of the difference of two levels' heights: of the transitions between them.
  double level_var_between(FloorId a, FloorId b) const;
  /// Whether one of those transitions is a guess: nothing measured it.
  bool guess_between(FloorId a, FloorId b) const;
  /// Whether transitions tie the two levels at all.
  bool linked(FloorId a, FloorId b) const;

  FloorManagerConfig cfg_;
  FloorState state_ = FloorState::OnFloor;
  FloorId floor_ = 0;
  std::vector<double> levels_;
  std::vector<FloorId>
      level_parent_;  ///< the level each was first reached from (-1: level 0, or unlinked)
  std::vector<double> level_var_;  ///< m^2, the variance of the transition that first reached it
  std::set<FloorId> level_guess_;  ///< those reached by a change nothing measured
  double altitude_ = 0;
  double altitude_offset_ = 0;
  Timestamp last_tracked_ = 0;  ///< stamp of the last sample with valid odometry
  FloorId near_level_ = -1;     ///< the last transition's FloorEvent::near_level, until another
  bool started_ = false;
  bool vertical_hidden_ = false;  // the last tracked samples did not observe the vertical
  /// The confined space the odometry is in (climbs_confined).
  struct Confined {
    std::optional<Eigen::Vector3d> from;                ///< where it began
    bool ride = false;                                  ///< a ride was felt in it: a cabin
    bool climb = false;                                 ///< a stair: its height counts
    std::deque<std::pair<Timestamp, double>> alt_hist;  ///< alt_hist_, were it one
  };
  Confined confined_;
  bool assign_ambiguous_ = false;  ///< the last assign_level found two levels it could be
  bool gentle_ = false;            ///< climbing by the odometry and by the IMU's tilt alike
  bool standing_ = false;          ///< the base has not left 5 cm for a second
  bool climbing_long_ = false;
  /// Sustained climb per metre travelled (a gentle ramp is slower than calm_vz).
  bool climbing_ = false;
  bool have_last_pos_ = false;
  int alt_dbg_ = 0;  // debug print decimation
  /// The long window is known calm: walked at least 3 m over it, at under calm_slope_long. Height
  /// gained so is the odometry's drift, not a climb (ADR-0161).
  bool calm_long_ = false;
  bool level_by_walls_ = false;  ///< what the odometry climbs is its drift (ADR-0248)
  int tilt_n_ = 0;               ///< samples in tilt_sum_
  TransitionType pending_type_ = TransitionType::Unknown;
  bool assign_guess_ = false;           ///< or one that only a guessed height makes possible
  FloorId assign_best_ = -1;            ///< and then the nearest of them,
  std::vector<FloorId> assign_rivals_;  ///< and the others
  // OnFloor reference
  double ref_alt_ = 0;
  std::optional<double> baro_ref_;
  // vertical speed estimation
  std::deque<std::pair<Timestamp, double>> alt_hist_;
  std::deque<std::pair<Timestamp, double>> ground_win_;  ///< the floor under a hand-held rig, 2 s
  std::optional<double> ground_floor_;  ///< that floor while on a floor, the last time it was seen
  std::deque<std::pair<Timestamp, double>> run_win_;  ///< horizontal run in a transition, last 3 s
  std::deque<std::pair<Timestamp, double>> odom_vz_win_;  ///< tracked vertical speed, last 6 s
  /// (walked_ns_, cumulative horizontal run, altitude, the climb the IMU's tilt adds up to)
  /// and what the walls say the floor climbed, over how much of the run, and the drift taken out.
  std::deque<std::tuple<Timestamp, double, double, double, double, double, double>> slope_win_;
  double wall_climb_ = 0, wall_run_ = 0, wall_drift_ = 0;  ///< m, the last three of slope_win_
  double wall_seen_ = 0;                                   ///< hrun_ at the last sample
  Eigen::Vector2d path_pos_ = Eigen::Vector2d::Zero();     ///< the last point of slope_win_
  Eigen::Vector2d tilt_ref_ = Eigen::Vector2d::Zero();  ///< the IMU's tilt on a floor, base frame
  Eigen::Vector2d tilt_sum_ = Eigen::Vector2d::Zero();  ///< since path_pos_
  double tilt_run_ = 0;                                 ///< m walked that tilt_ref_ is the mean of
  double tilt_now_ = 0;                                 ///< how far from it the base is tilted, m/m
  double imu_climb_ = 0;
  double plain_ref_ = 0;     ///< ref_alt_ had it followed the climbs only the IMU's tilt tells
  double arrival_alt_ = 0;   ///< altitude on arriving at this floor (ADR-0240)
  double arrival_rise_ = 0;  ///< and how far over the floor's level that was (ADR-0267)
  Timestamp plain_stamp_ = 0;
  double gentle_from_ = 0;   ///< the altitude that climb started at
  double gentle_run_ = 0;    ///< hrun_ there
  double gentle_seen_ = -1;  ///< hrun_ the last time it was seen climbing; < 0: none
  Timestamp walked_ns_ = 0;  ///< time walked, stops left out: the clock of slope_win_
  Timestamp last_walk_ = 0;  ///< when the base was at path_pos_ first
  double hrun_ = 0;
  /// m, horizontal run out of confined spaces (a degenerate registration in a cabin slides), and
  /// its last seconds: whether a ground robot's base stands still.
  double open_run_ = 0;
  std::deque<std::pair<Timestamp, double>> open_win_;
  Timestamp settle_until_ = 0;  ///< after an elevator the restarted odometry keeps settling: the
                                ///< reference follows it until then
  Timestamp last_ref_stamp_ =
      0;  ///< previous OnFloor sample, for the time-based reference tracking
  Eigen::Vector3d last_pos_dbg_ = Eigen::Vector3d::Zero();
  std::shared_ptr<Logger> log_ = std::make_shared<NullLogger>();
  std::deque<std::pair<Timestamp, double>> baro_hist_;
  std::deque<std::pair<Timestamp, double>>
      az_hist_;  ///< recent vertical accelerations (bias removed)
  double az_bias_ = 0;
  Timestamp az_over_since_ = 0;
  /// A device picked up or put down: its push and brake are no cabin's, until then (2 s after it).
  Timestamp lift_quiet_until_ = 0;
  std::vector<std::pair<double, double>> filtered_az(Timestamp onset, Timestamp end) const;
  double imu_speed_gain(Timestamp onset, Timestamp end) const;
  std::optional<double> odom_max_vz_since(Timestamp t) const;
  double imu_delta_z(Timestamp onset, Timestamp end) const;
  double az_mean(Timestamp now, double window_s) const;
  double az_mean_between(Timestamp from, Timestamp to) const;
  double ride_gap_sigma(Timestamp onset, Timestamp end) const;
  double ride_noise_sigma(Timestamp onset, Timestamp end) const;
  Timestamp push_onset(Timestamp over_since) const;
  double az_spread(Timestamp from, Timestamp to) const;
  std::optional<Timestamp> push_before(Timestamp onset, double v_brake) const;
  bool walked_through(Timestamp from, Timestamp to) const;
  bool jolted(Timestamp t) const;
  double ride_dz(const FloorSample& s) const;
  Eigen::Vector3d last_pos_ = Eigen::Vector3d::Zero();
  Timestamp lost_since_ = 0;
  Acc acc_;
};

}  // namespace strataslam
