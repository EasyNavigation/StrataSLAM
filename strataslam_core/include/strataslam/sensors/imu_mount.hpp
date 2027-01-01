#pragma once

#include <gtsam/geometry/Rot3.h>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <cmath>
#include <complex>
#include <deque>
#include <map>
#include <optional>
#include <utility>
#include <vector>

#include "strataslam/common/types.hpp"
#include "strataslam/sensors/measurements.hpp"

namespace strataslam {

/// How an IMU is really mounted, learned from its own data, so that it is used the same whatever
/// the TF and the driver say. The gyroscope is compared with the rotation that the odometry
/// measures while the robot turns (Wahba's problem on the paired rotations): that gives the
/// rotation IMU -> base, the TF filling in only what the motion does not show (a ground robot only
/// turns about the vertical). With that rotation, gravity gives the sign convention of the
/// accelerometer (the specific force points up at rest in ROS; some drivers report it pointing
/// down) and its scale. A rotation about the vertical alone leaves the IMU's heading on the base
/// unobserved (a ground robot): that one comes from the robot's own accelerations, starting,
/// braking and the centripetal one in the turns, which the accelerometer must follow (ADR-0058).
class ImuMount {
 public:
  struct Estimate {
    gtsam::Rot3 R_base_imu;   ///< IMU frame -> base frame
    double accel_sign = 1.0;  ///< -1: the driver reports gravity pointing down
    double accel_scale =
        1.0;  ///< standard gravity over the measured one (1 if far off: not a scale error)
    double tf_error_deg = 0;  ///< angle between this rotation and the TF's
    double turned_deg = 0;    ///< rotation of the base that it was learned from
    /// The heading of the IMU about the base's vertical was measured by the accelerations; until
    /// then it is the TF's (or what the turns showed, on a robot that also tilts).
    bool yaw_observed = false;
    double motion_energy = 0;  ///< sum of the base's horizontal acceleration squared, (m/s^2)^2
    double explained = 0;      ///< part of it the accelerometer explains with that heading
    double yaw_deg = 0;        ///< the heading correction the accelerations ask for
    /// The gyroscope's bias (IMU frame, rad/s), estimated with the rotation: a bias integrated over
    /// turns mostly one way reads as a tilt of the mounting (audit FUS-02: 0.01 rad/s, 20 deg).
    Eigen::Vector3d gyro_bias = Eigen::Vector3d::Zero();
    /// The same over the intervals the base barely turned in, their median, once there are
    /// kMinQuiet of them: a bias is in all of them, an error of the turns' own (CARLA's gyroscope
    /// reads a turn up to a quarter off, some of it once the turn is over) in few or none.
    std::optional<Eigen::Vector3d> gyro_bias_quiet;
    /// rad/s: the gyroscope's bias left once `taken_off` (base frame) is subtracted, by the turns
    /// and, where there are any, by the quiet intervals: the smaller of the two (ADR-0205).
    double bias_left(const Eigen::Vector3d& taken_off) const;
    /// What the gyroscope leaves unexplained of the odometry's turns, as a part of them (0: all
    /// explained), with this mounting (before the heading) and with the TF's: the TF is wrong only
    /// if it leaves clearly more (`tf_fits()`).
    double residual = 0, residual_tf = 0;
    double turns_deg = 0;  ///< angle between the TF and the mounting the turns give (no heading)
    /// The TF explains the turns about as well as the learned mounting: a difference between them
    /// is what the turns cannot resolve, not an error of the TF.
    bool tf_fits() const;
    /// What the accelerometer leaves unexplained of the base's horizontal acceleration, as a part
    /// of it, at the heading the accelerations ask for and at the TF's: the heading is learned only
    /// if the TF's leaves clearly more (`heading_tf_fits()`). A gyroscope's bias that the
    /// odometry took in bends the accelerations by tens of degrees, but they then follow the
    /// accelerometer at no heading well (audit: 0.02 rad/s, 22 deg).
    double heading_residual = 0, heading_residual_tf = 0;
    /// The TF's heading explains the accelerations about as well as the one they ask for.
    bool heading_tf_fits() const;
    /// Its stamps are off the odometry's: the gyroscope leaves over a twentieth of the turns
    /// unexplained by any rotation, and the accelerometer over half of the acceleration at every
    /// heading. The second alone says nothing: a robot's vibration leaves more than that at the
    /// right one, and its gyroscope a hundredth of the turns.
    bool stamps_off() const { return heading_residual > 0.5 && residual > 0.05; }
  };

  /// A heading correction smaller than this is within what the accelerations resolve (about 10 deg
  /// from kMinMotionEnergy, above): it confirms the TF rather than contradicting it, and the TF's
  /// heading stays. Applied, it replaced an exact TF: a hand-held rig whose IMU is its base frame
  /// learned -11.7 deg, over the 10 deg that makes a mounting wrong, and the gravity tracker was
  /// restarted for the 20 s of an elevator ride (on a recorded one, the 4.5 m ride became a 1.5 m
  /// ramp).
  static constexpr double kHeadingResolutionDeg = 20.0;
  static constexpr double kQuietTurn = 0.05;  ///< rad/s: an interval turning slower is quiet
  static constexpr size_t kMinQuiet = 5;      ///< of them, for their median to say the bias

  /// `R_base_imu_tf`: the mounting the TF gives (the prior for what the motion does not show).
  explicit ImuMount(const gtsam::Rot3& R_base_imu_tf, double min_turn_deg = 180.0);

  void add_imu(const ImuSample& s);
  /// The base turned by `rotvec_base` (rotation vector, base frame) between `t0` and `t1`, by the
  /// odometry; `up_base` is up in the base frame then (for the accelerometer's sign). It waits for
  /// the IMU to cover the interval (an IMU may trail the odometry).
  void add_base_rotation(Timestamp t0, Timestamp t1, const Eigen::Vector3d& rotvec_base,
                         const Eigen::Vector3d& up_base);
  /// The base's own acceleration between `t0` and `t1` by the odometry (mean of dv/dt + w x v,
  /// base frame, gravity excluded) and up in the base frame then (from the odometry's attitude):
  /// paired with the mean specific force of the IMU over the same interval for the heading.
  /// `heading`: the base's in the odometry frame halfway through (rad), when known. With it, what a
  /// lean of that frame off gravity (up to kMaxLeanDeg) leaves in the force, the same way all
  /// along, is not counted against a heading (ADR-0207).
  void add_base_motion(Timestamp t0, Timestamp t1, const Eigen::Vector3d& accel_base,
                       const Eigen::Vector3d& up_base,
                       std::optional<double> heading = std::nullopt);
  /// The odometry starts again in a frame levelled anew: it leans another way (ADR-0207).
  void new_frame() { ++frame_; }
  /// The accelerometer's force is cut at its full scale (ADR-0187): the size of its mean is not the
  /// force's, with the samples at the full scale or without them, so its scale is not learned (1).
  void scale_unmeasurable() { scale_unmeasurable_ = true; }
  /// The gyroscope's rates are to be multiplied by `k` (its scale learned, ADR-0261), those already
  /// paired too; `recent()` keeps them as received.
  void rescale_gyro(double k);
  /// Once the base has turned `min_turn_deg` in all (and the gyroscope followed it).
  std::optional<Estimate> estimate() const;
  /// Mean specific force so far, IMU frame (gravity, once the robot's own accelerations average
  /// out).
  Eigen::Vector3d mean_accel() const {
    return n_accel_ ? Eigen::Vector3d(accel_sum_ / n_accel_) : Eigen::Vector3d::Zero();
  }
  /// The magnitude of gravity as the accelerometer measures it: the mean over one-second windows of
  /// the norm of the window's mean specific force, each sample turned into the frame of the
  /// window's start by the gyroscope. The mean of the raw vectors would shrink on a sensor that
  /// tilts (a hand-held camera: 8.9 instead of 9.97 m/s^2); within a window the robot's own
  /// accelerations and the vibration average out, and the gyroscope's drift over a second does not
  /// count.
  double gravity_magnitude() const {
    return n_windows_ ? norm_sum_ / static_cast<double>(n_windows_) : mean_accel().norm();
  }
  size_t num_samples() const { return n_accel_; }
  /// The last seconds of IMU, as received.
  const std::deque<ImuSample>& recent() const { return recent_; }

 private:
  gtsam::Rot3 R_tf_;
  double min_turn_rad_;
  struct Turn {
    Timestamp t0, t1;
    Eigen::Vector3d rotvec_base, up_base;
    bool motion = false;  // a motion interval (accel_base, up_base) rather than a turn
    Eigen::Vector3d accel_base = Eigen::Vector3d::Zero();
    std::optional<double> heading = std::nullopt;
    size_t frame = 0;
  };
  void pair(const Turn& t);
  void pair_motion(const Turn& t);
  void pair_ready();
  std::deque<ImuSample> recent_;  // for the gyro integral over each odometry interval
  double gyro_scale_ = 1.0;       // rescale_gyro
  std::deque<Turn> waiting_;      // odometry turns the IMU does not cover yet
  Eigen::Vector3d accel_sum_ = Eigen::Vector3d::Zero();
  size_t n_accel_ = 0;
  // The current window of gravity_magnitude(): its start, the rotation from the newest sample's
  // frame to its start's, and the sum of the samples turned into that frame.
  Timestamp win_start_ = 0;
  Eigen::Matrix3d win_R_ = Eigen::Matrix3d::Identity();
  Eigen::Vector3d win_sum_ = Eigen::Vector3d::Zero();
  size_t win_n_ = 0;
  double norm_sum_ = 0;
  size_t n_windows_ = 0;
  // Over the intervals of motion: the sizes of the accelerometer's mean force and of the base's
  // (gravity and its own acceleration by the odometry), for the accelerometer's scale.
  double force_sum_ = 0, expected_sum_ = 0;
  size_t n_scale_ = 0;
  bool scale_unmeasurable_ = false;
  Eigen::Matrix3d B_ = Eigen::Matrix3d::Zero();  // sum of rotvec_base * rotvec_imu^T
  double energy_ = 0;                            // sum of |rotvec_base|^2
  // For the gyroscope's bias, b * dt in every turn's gyro integral: sums of rotvec_base * dt,
  // rotvec_imu * dt, dt^2 and |rotvec_imu|^2.
  Eigen::Vector3d S_ = Eigen::Vector3d::Zero(), Q_ = Eigen::Vector3d::Zero();
  double D_ = 0, imu_energy_ = 0;
  // The last quiet intervals (kQuietTurn): the base's rate and the gyroscope's.
  std::deque<std::pair<Eigen::Vector3d, Eigen::Vector3d>> quiet_;
  double turned_ = 0;  // sum of |rotvec_base|
  Eigen::Vector3d up_sum_ = Eigen::Vector3d::Zero();
  // The heading: sums of (mean specific force, IMU) * accel_base^T and up_base * accel_base^T, and
  // of |accel_base|^2 in the horizontal.
  Eigen::Matrix3d A_ = Eigen::Matrix3d::Zero(), C_ = Eigen::Matrix3d::Zero();
  // Second moments of the specific force and of up over the motion windows, for what the
  // accelerometer's horizontal force (gravity removed) adds up to once the mounting is known.
  Eigen::Matrix3d FF_ = Eigen::Matrix3d::Zero(), FU_ = Eigen::Matrix3d::Zero(),
                  UU_ = Eigen::Matrix3d::Zero();
  double motion_energy_ = 0;
  // The windows with a heading, those of one odometry frame together (a restart levels it anew):
  // sums of the specific force and of the base's horizontal force, as they are and turned by the
  // heading into that frame's axes (the force's cosine and sine parts, for a mounting not known
  // yet), of the headings' cosine and sine, and of the base's acceleration alone.
  struct FrameSums {
    size_t n = 0;
    Eigen::Vector3d force = Eigen::Vector3d::Zero(), force_cos = Eigen::Vector3d::Zero(),
                    force_sin = Eigen::Vector3d::Zero();
    std::complex<double> base{0, 0}, base_world{0, 0}, headings{0, 0}, accel{0, 0},
        accel_world{0, 0};
  };
  std::map<size_t, FrameSums> frames_;
  size_t frame_ = 0;
};

/// Up in the base frame from a calibrated IMU (a Mahony filter on the gravity direction): the
/// gyroscope carries it and the accelerometer only corrects its drift, with a long time constant
/// `tau_s`, so that the robot's own accelerations (which barely change the magnitude of the
/// specific force when they are horizontal) do not tilt it; samples far from gravity are ignored.
/// The integral term estimates the gyroscope's bias, which a long time constant would otherwise
/// turn into a fixed tilt (bias times tau). During the first `settle_s` the time constant is short;
/// if the body was at rest then, the bias is the gyroscope's mean and `up` is ready at once, else
/// only once the integral term has had three time constants to converge. Given the base's own
/// acceleration by the odometry (set_turn_acceleration), a sustained turn is taken out of the
/// specific force, the accelerometer is held back while the base accelerates, and up follows it
/// faster while the base does not (ADR-0089, ADR-0166).
class GravityTracker {
 public:
  explicit GravityTracker(double tau_s = 10.0, double settle_s = 1.0)
      : tau_s_(tau_s), settle_s_(settle_s) {}
  /// A sample already in the base frame, with its accelerometer corrected (sign and scale).
  /// `accel_valid` false: the accelerometer is not to be read (saturated, ADR-0187); the gyroscope
  /// carries up, as while a turn holds the accelerometer back.
  void add(Timestamp stamp, const Eigen::Vector3d& specific_force, const Eigen::Vector3d& gyro_base,
           bool accel_valid = true);
  /// Up in the base frame, once it can be trusted (see the class).
  std::optional<Eigen::Vector3d> up() const;
  /// Up once settled, before the integral term has converged (a start that moved), for what
  /// needs only the vertical: its tilt is at most the gyroscope's bias over the time since, a few
  /// degrees, which a ride's vertical acceleration survives (it is off by the horizontal one times
  /// that tilt) (VERIFY-01, ADR-0157), and it bounds the attitude unless the settling was a turn
  /// (ADR-0164). The same as up() once ready.
  std::optional<Eigen::Vector3d> up_provisional() const;
  /// deg: how far the provisional up may be from the truth. After a start that moved, the loop
  /// starts with no gyroscope bias: up is off by about the bias times kConvergeTauS until its
  /// integral has learned it (a Summit XL: 2.6 deg in the first second, under 0.7 deg after 15 s).
  /// The floor manager adds the slope it allows to the slopes that make a climb (ADR-0164).
  static constexpr double kProvisionalTiltDeg = 1.5;
  /// s: the loop's time constant from the settling until up() is ready, after a start that moved
  /// (ADR-0164): fast enough for its integral to learn the gyroscope's bias in that time.
  static constexpr double kConvergeTauS = 3.0;
  /// After a start that moved, run the loop at kConvergeTauS until up() is ready (ADR-0164): for a
  /// body whose accelerations are a vehicle's. A hand-held rig's gait and sway, at that time
  /// constant, were learned as a gyroscope bias, so it keeps tau_s.
  void set_fast_convergence(bool on) { fast_convergence_ = on; }
  /// After a start that moved, up() waits also until the integral has learned the gyroscope's bias
  /// the turns show (set_turns_bias), within kBiasAgreement: for a body whose loop keeps tau_s (a
  /// hand-held rig), whose integral learns a bias over minutes. Ready at 31 s with half of 0.02
  /// rad/s learned, up was 6 deg off and, bounding the odometry, drew a false floor (re-audit C11,
  /// ADR-0173). Until the turns give one it waits too, for three more time constants: a body that
  /// has not turned by then (180 deg) may never, and its vertical is then as before.
  void set_wait_for_turns_bias(bool on) { wait_turns_bias_ = on; }
  /// The gyroscope's bias the turns show against the odometry (base frame, through the mounting
  /// they give; rad/s; ImuMount). Only compared with the integral's: taken into it, it worsened two
  /// recorded hand-held runs (ADR-0173).
  void set_turns_bias(const Eigen::Vector3d& b) { turns_bias_ = b; }
  static constexpr double kBiasAgreement = 0.005;  ///< rad/s: the turns resolve it to about 0.002
  /// up() is held back by set_wait_for_turns_bias.
  bool waiting_for_turns_bias() const {
    return wait_turns_bias_ && !static_start_ && !bias_agreed_ && !turns_not_seen_;
  }
  /// The body turned faster than kSettleTurnRadS on average while it settled: its provisional up
  /// leans by a centripetal acceleration the IMU alone cannot tell from gravity (w x v; a robot
  /// starting in a 0.9 rad/s turn at 1 m/s: 5 deg), so it does not bound the attitude (ADR-0164).
  bool settled_turning() const { return settle_turn_ > kSettleTurnRadS; }
  /// The odometry saw the body move before it settled: that was no rest, however still the IMU was.
  /// A smooth 1.5 m/s^2 adds 1 % to the specific force, and leans it by 9 deg (ADR-0243).
  void set_moved() { still_ = false; }
  static constexpr double kSettleTurnRadS = 0.2;  ///< rad/s: 1.2 deg of lean at 1 m/s
  void reset() {
    up_.reset();
    lp_.reset();
    turn_.reset();
    held_ = false;
    fast_.reset();
    quiet_since_ = 0;
    noise2_ = 0;
    dev_since_.reset();
    att_.setIdentity();
    past_.clear();
    bias_.setZero();
    first_ = last_ = 0;
    gyro_sum_.setZero();
    gyro_n_ = 0;
    settle_turn_ = 0;
    static_start_ = still_ = true;
    bias_agreed_ = turns_not_seen_ = false;  // the turns' bias stays: the gyroscope's, base frame
  }
  /// The samples' clock was set back and the next one is stamped `now`: what was learned stays.
  void clock_set_back(Timestamp now) {
    const Timestamp by = now - last_;
    first_ += by;
    last_ += by;
    turn_.reset();
    held_ = false;
    dev_since_.reset();
    quiet_since_ = now;
    past_.clear();
  }
  /// The base frame's samples turned by `dR` from now on (a mounting learned): its state is turned
  /// with them, so that it stays ready. A reset would leave a body that moves without `up` for
  /// three time constants (on a recorded ride, 20 m went unmeasured).
  void rotate(const Eigen::Matrix3d& dR) {
    if (up_) up_ = (dR * *up_).normalized();
    if (lp_) lp_ = dR * *lp_;
    if (fast_) fast_ = dR * *fast_;
    att_ = (att_ * Eigen::Quaterniond(Eigen::Matrix3d(dR.transpose()))).normalized();
    past_.clear();
    bias_ = dR * bias_;
    gyro_sum_ = dR * gyro_sum_;
    // The turn stays: the odometry gives it in the base frame, the samples' frame from now on.
  }
  /// The gyroscope's rates multiplied by `k` from now on (its scale learned, ADR-0261).
  void rescale_gyro(double k) {
    bias_ *= k;
    gyro_sum_ *= k;
  }
  /// The base's own acceleration by the odometry (base frame, m/s^2): its turn's w x v and its
  /// change of speed, at `stamp`, for the samples within kTurnHold of it; a ground robot's only (on
  /// hand-held rigs every way of using it moved the results both ways). A car on a spiral ramp,
  /// 25 deg/s at 5 m/s, feels 2 m/s^2 sideways for as long as the spiral lasts, longer than the
  /// time constant, and up leaned 11-13 deg into the turn: the LiDAR, bounded by it, climbed 21 m
  /// for 14 (ADR-0089). Once one above kTurnAccel has lasted kSustained it is taken out of the
  /// specific force; until then the accelerometer is held back, and up is carried by the
  /// gyroscope: a car's speeding up and braking, 2-3 m/s^2 for a few seconds, leaned it by up to
  /// 6 deg (ADR-0166). `aligned` false: the samples' frame may be turned from the base's (a ground
  /// robot's IMU heading not learned yet), so nothing is taken out, and the accelerometer is held
  /// back for as long as it is above kTurnAccel.
  void set_turn_acceleration(Timestamp stamp, const Eigen::Vector3d& a_base, bool aligned = true) {
    const bool large = a_base.norm() > kTurnAccel;
    const bool going_on = turn_ && stamp - turn_stamp_ <= kTurnHold && turn_->norm() > kTurnAccel;
    if (large && !going_on) turn_start_ = stamp;
    if (a_base.norm() >= kQuietAccel) quiet_since_ = stamp;
    turn_ = a_base;
    turn_stamp_ = stamp;
    turn_aligned_ = aligned;
  }
  static constexpr Timestamp kTurnHold = 500'000'000;     ///< ns
  static constexpr double kTurnAccel = 0.3;               ///< m/s^2: 1.7 deg of lean
  static constexpr Timestamp kSustained = 3'000'000'000;  ///< ns
  static constexpr double kQuietAccel = 0.1;              ///< m/s^2: 0.6 deg of lean
  static constexpr Timestamp kQuietFor = 1'000'000'000;   ///< ns: twice the odometry's lag
  static constexpr Timestamp kQuietLag = 500'000'000;     ///< ns: the odometry's lag
  static constexpr double kQuietTauS = 2.0;               ///< s: up's time constant then
  /// The accelerometer's offset changed by what moves up by `d` (base frame, small): up follows at
  /// once instead of over three time constants, its gyroscope bias undisturbed.
  void shift_up(const Eigen::Vector3d& d) {
    if (up_) up_ = (*up_ + d).normalized();
  }
  bool started() const { return up_.has_value(); }
  const Eigen::Vector3d& gyro_bias() const { return bias_; }

 private:
  double tau_s_, settle_s_;
  bool fast_convergence_ = false;
  double settle_turn_ = 0;  // rad/s, the mean turn while settling
  std::optional<Eigen::Vector3d> up_;
  std::optional<Eigen::Vector3d> lp_;  // the specific force, low-passed in the body frame
  Eigen::Vector3d bias_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d gyro_sum_ =
      Eigen::Vector3d::Zero();  // during the settling: the bias if the body was at rest
  size_t gyro_n_ = 0;
  bool still_ = true;                          // at rest so far during the settling
  bool static_start_ = true;                   // it was, once settled
  bool wait_turns_bias_ = false;               // set_wait_for_turns_bias
  std::optional<Eigen::Vector3d> turns_bias_;  // set_turns_bias
  bool bias_agreed_ = false;                   // the integral has reached it (once is enough)
  bool turns_not_seen_ = false;  // no turns' bias by settle_s + 6 tau_s: waits no longer
  Timestamp first_ = 0, last_ = 0;
  std::optional<Eigen::Vector3d> turn_;        // the turn's acceleration (set_turn_acceleration)
  Timestamp turn_stamp_ = 0, turn_start_ = 0;  // the turn's last value, and since when it is large
  bool turn_aligned_ = true;
  bool held_ = false;                    // the last sample was held back
  std::optional<Eigen::Vector3d> fast_;  // the specific force, low-passed over kFastLowPassS
  Timestamp quiet_since_ = 0;            // the odometry's acceleration under kQuietAccel since
  double noise2_ = 0;                    // (m/s^2)^2, the force's spread about fast_
  std::optional<Timestamp> dev_since_;   // the force away from its low-pass since
  Eigen::Quaterniond att_ = Eigen::Quaterniond::Identity();  // the body by the gyroscope alone
  struct Past {
    Timestamp stamp;
    Eigen::Vector3d lp_world;  // the low-pass then, in att_'s frame
    bool clean;                // not held back
  };
  std::deque<Past> past_;  // the last kQuietLag
};

/// The IMU's up against the floors the LiDAR sees, in the base frame, over a sliding window of
/// samples (horizontal components of their difference, with the base's heading): their median once
/// the headings go all round. A sloping floor reads at each heading the other way and cancels; an
/// offset of the IMU turns with the body and stays. Beyond `max_rad` it is a TF to fix (ADR-0074),
/// not learned.
class TiltOffset {
 public:
  explicit TiltOffset(size_t keep = 180, size_t min_samples = 60, double max_rad = 0.0524)
      : keep_(keep), min_(min_samples), max_(max_rad) {}
  /// One sample: up by the IMU minus up by the floor (base frame), at heading `yaw`. True when it
  /// changed the offset.
  bool add(const Eigen::Vector3d& d, double yaw);
  const Eigen::Vector3d& offset() const { return offset_; }
  void reset() {
    samples_.clear();
    offset_.setZero();
  }

 private:
  struct Sample {
    double dx, dy, yaw;
  };
  size_t keep_, min_;
  double max_;
  std::deque<Sample> samples_;
  Eigen::Vector3d offset_ = Eigen::Vector3d::Zero();
};

/// One look at the floor: up by the IMU minus up by the floor (horizontal components, base frame),
/// at heading `yaw`.
struct TiltLook {
  double dx, dy, yaw;
};

/// Looks at the floor split in two: `body`, what turns with the body (the IMU's own offset), and
/// `floor`, the slope of the ground, fixed in the world: d = body + R(yaw)^T floor. Two headings
/// tell them apart.
struct TiltFit {
  Eigen::Vector3d body = Eigen::Vector3d::Zero(), floor = Eigen::Vector3d::Zero();
  double residual = 0.0;  ///< rad, of the looks, their median
  double weight = 0.0;    ///< the looks times one minus the square of their mean heading vector
  double sigma = 0.0;     ///< rad, of `body`
};
std::optional<TiltFit> fit_tilt(const std::vector<TiltLook>& looks);

/// An IMU that stands tilted on the base by more than an accelerometer's offset (a mounting off its
/// TF), told from the ground it walks on (ADR-0233). Two measures have to say it: the IMU's up
/// against the floors, the same in the body at every heading, with floors that are level by
/// comparison; and the turns, where the gyroscope turns about an axis tilted from the odometry's
/// towards the same side. A ramp, straight or wound round a column, tilts both alike and an
/// accelerometer's offset does not tilt the gyroscope. One corner is enough.
class MountingTilt {
 public:
  static constexpr double kMinDeg = 3.0;     ///< less may be the accelerometer's (ADR-0074)
  static constexpr double kMinTurnDeg = 60;  ///< turned, for the turns to say anything
  /// One look at the floor: up by the IMU minus up by the floor (base frame), at heading `yaw`, and
  /// what the base turned since the last look by the gyroscope and by the odometry (rotation
  /// vectors in the base frame; both zero when not known).
  void add(const Eigen::Vector3d& d, double yaw, const Eigen::Vector3d& by_gyro,
           const Eigen::Vector3d& by_odometry);
  /// The horizontal components of the IMU's up on a level floor, when it is a mounting's tilt.
  std::optional<Eigen::Vector3d> tilt() const;
  /// Do the turns show a tilt of the gyroscope towards `d`, for its size?
  bool turns_show(const Eigen::Vector3d& d) const;
  void reset() { *this = MountingTilt(); }

 private:
  std::vector<TiltLook> looks_;
  Eigen::Vector2d lean_ = Eigen::Vector2d::Zero();  // rad^2: the axis' lean times the turn
  double turned_ = 0.0;                             // rad
};

/// How much of a ground robot's tilt in the odometry the IMU does not see: the lean the frame took
/// on since it was levelled (a start where the LiDAR sees little). A robot driving on in a leaned
/// frame climbs or descends at a constant slope, and a long corridor passed for a ramp. A real ramp
/// tilts the IMU as much. Only the tilts' sizes since the frame's start are compared, so the
/// IMU's heading on the base need not be known, nor its own fixed tilt (ADR-0218).
class FrameLean {
 public:
  static constexpr double kMaxDeg =
      2.0;  ///< more is no lean of the frame but a tilt the IMU missed
  static constexpr double kSmoothS = 2.0;  ///< s: a bump tilts the two at slightly different times
  /// The odometry's frame was levelled anew (a restart).
  void restart() { *this = FrameLean(); }
  /// Up in the base frame by the IMU and by the odometry's attitude, at `stamp`. The slope (m/m)
  /// the lean explains, 0 to tan(kMaxDeg).
  double add(Timestamp stamp, const Eigen::Vector3d& up_imu, const Eigen::Vector3d& up_odom);

 private:
  std::optional<Eigen::Vector3d> imu0_, odom0_;  // when the frame started
  Timestamp last_ = 0;
  double lean_ = 0;  // m/m, smoothed
};

/// The accelerometer's noise along up, measured on the data: the spread of the gravity-free
/// vertical specific force within each short run of samples (between two scans, where the body's
/// own acceleration barely changes) gives its noise density, vibration included. A ride measured
/// by the IMU alone integrates it twice: `ride_sigma(T)` is the height that noise leaves on a ride
/// of `T` seconds (one sigma). A white noise of 1 m/s^2 at 200 Hz left floors 0.6 m off and, at
/// 2 m/s^2, merged two floors, with nothing said (audit FUS-14).
class VerticalNoise {
 public:
  /// The vertical specific forces (m/s^2) of one run of samples `dt_s` apart.
  void add(const std::vector<double>& az, double dt_s);
  /// Noise density (m/s^2/sqrt(Hz)): the median over the runs, once there are `min_runs`.
  std::optional<double> density(size_t min_runs = 300) const;
  /// One sigma of height on a ride of `seconds` measured with that noise alone (m).
  static double ride_sigma(double density, double seconds) {
    return density * std::pow(seconds, 1.5) / std::sqrt(3.0);
  }

 private:
  std::deque<double> runs_;  ///< density^2 of each run, the last ones
};

}  // namespace strataslam
