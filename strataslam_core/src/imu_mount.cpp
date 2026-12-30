#include "strataslam/sensors/imu_mount.hpp"

#include <Eigen/SVD>
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <vector>

#include "strataslam/sensors/barometer.hpp"  // kStandardGravity

namespace strataslam {

namespace {
constexpr Timestamp kKeep = 10'000'000'000;  // ns of IMU kept for the gyro integrals
constexpr double kAccelTolerance =
    0.1;                           // relative: specific force this close to gravity is "at rest"
constexpr double kLowPassS = 1.0;  // s, the specific force's low-pass for the gravity tracker
constexpr double kFastLowPassS = 0.1;  // s, the one that tells a lean from up (ADR-0166)
constexpr double kNoiseS = 5.0;        // s, the time constant of the force's noise estimate
/// Sum over the intervals of the base's horizontal acceleration squared, (m/s^2)^2, before the
/// heading is decided: on a Summit XL recording (LiDAR odometry) the heading is within about
/// 10 deg of its final value from 4, and 20 deg at 2. Its error tilts the IMU's slope by only
/// tilt * sin(error): 10 deg on a 3 deg ramp is 0.5 deg of roll.
constexpr double kMinMotionEnergy = 4.0;
/// Intervals of motion (about a second each) before the accelerometer's scale is taken from them
/// rather than from gravity_magnitude() alone.
constexpr size_t kMinScaleIntervals = 10;
/// Part of that acceleration the accelerometer must explain once turned by the heading: below it
/// the two do not follow each other (a time offset, a noisy odometry) and the heading stays.
constexpr double kMinExplained = 0.5;
/// A heading correction smaller than this is within what the accelerations resolve (about 10 deg
/// from kMinMotionEnergy, above): it confirms the TF rather than contradicting it, and the TF's
/// heading stays. Applied, it replaced an exact TF: a hand-held rig whose IMU is its base frame
/// learned -11.7 deg, over the 10 deg that makes a mounting wrong, and the gravity tracker was
/// restarted for the 20 s of an elevator ride (on a recorded one, the 4.5 m ride became a 1.5 m
/// ramp).
constexpr double kHeadingResolutionDeg = 20.0;
/// How far the odometry's frame may lean off gravity, and the IMU in the base, and be told from a
/// slope (ADR-0207).
constexpr double kMaxLeanDeg = 3.0;
}  // namespace

ImuMount::ImuMount(const gtsam::Rot3& R_base_imu_tf, double min_turn_deg)
    : R_tf_(R_base_imu_tf), min_turn_rad_(min_turn_deg * M_PI / 180.0) {}

void ImuMount::add_imu(const ImuSample& s) {
  if (!recent_.empty() && s.stamp <= recent_.back().stamp) return;
  constexpr Timestamp kGravityWindow = 1'000'000'000;  // ns
  if (win_n_ == 0) {
    win_start_ = s.stamp;
    win_R_.setIdentity();
  } else {
    win_R_ =
        win_R_ * gtsam::Rot3::Expmap(s.gyro * (s.stamp - recent_.back().stamp) * 1e-9).matrix();
  }
  win_sum_ += win_R_ * s.accel;
  if (++win_n_ >= 10 && s.stamp - win_start_ >= kGravityWindow) {
    norm_sum_ += (win_sum_ / static_cast<double>(win_n_)).norm();
    ++n_windows_;
    win_sum_.setZero();
    win_n_ = 0;
  }
  recent_.push_back(s);
  while (recent_.front().stamp < s.stamp - kKeep) recent_.pop_front();
  accel_sum_ += s.accel;
  ++n_accel_;
  pair_ready();
}

void ImuMount::add_base_rotation(Timestamp t0, Timestamp t1, const Eigen::Vector3d& rotvec_base,
                                 const Eigen::Vector3d& up_base) {
  if (t1 <= t0) return;
  waiting_.push_back({t0, t1, rotvec_base, up_base});
  pair_ready();
}

void ImuMount::add_base_motion(Timestamp t0, Timestamp t1, const Eigen::Vector3d& accel_base,
                               const Eigen::Vector3d& up_base, std::optional<double> heading) {
  if (t1 <= t0) return;
  Turn m{t0, t1, Eigen::Vector3d::Zero(), up_base};
  m.motion = true;
  m.heading = heading;
  m.frame = frame_;
  m.accel_base = accel_base;
  waiting_.push_back(m);
  pair_ready();
}

void ImuMount::pair_ready() {
  while (!waiting_.empty() && !recent_.empty() && recent_.back().stamp >= waiting_.front().t1) {
    if (recent_.front().stamp <= waiting_.front().t0) {  // else the IMU started later: dropped
      if (waiting_.front().motion)
        pair_motion(waiting_.front());
      else
        pair(waiting_.front());
    }
    waiting_.pop_front();
  }
  while (waiting_.size() > 1000) waiting_.pop_front();  // an IMU that stopped
}

void ImuMount::pair(const Turn& turn) {
  // Gyro integral over [t0, t1], each sample held until the next.
  Eigen::Vector3d rotvec_imu = Eigen::Vector3d::Zero();
  for (size_t i = 0; i + 1 < recent_.size(); ++i) {
    const Timestamp a = std::max(recent_[i].stamp, turn.t0),
                    b = std::min(recent_[i + 1].stamp, turn.t1);
    if (b > a) rotvec_imu += gyro_scale_ * recent_[i].gyro * ((b - a) * 1e-9);
  }
  const double dt = (turn.t1 - turn.t0) * 1e-9;
  B_ += turn.rotvec_base * rotvec_imu.transpose();
  energy_ += turn.rotvec_base.squaredNorm();
  S_ += turn.rotvec_base * dt;
  Q_ += rotvec_imu * dt;
  D_ += dt * dt;
  imu_energy_ += rotvec_imu.squaredNorm();
  turned_ += turn.rotvec_base.norm();
  up_sum_ += turn.up_base;
  if (turn.rotvec_base.norm() < kQuietTurn * dt) {
    constexpr size_t kKeepQuiet = 600;
    quiet_.emplace_back(turn.rotvec_base / dt, rotvec_imu / dt);
    if (quiet_.size() > kKeepQuiet) quiet_.pop_front();
  }
}

void ImuMount::rescale_gyro(double k) {
  gyro_scale_ *= k;
  B_ *= k;
  Q_ *= k;
  imu_energy_ *= k * k;
  for (auto& [base, imu] : quiet_) imu *= k;
}

void ImuMount::pair_motion(const Turn& m) {
  // Mean specific force over [t0, t1], each sample held until the next.
  Eigen::Vector3d f = Eigen::Vector3d::Zero();
  double covered = 0;
  for (size_t i = 0; i + 1 < recent_.size(); ++i) {
    const Timestamp a = std::max(recent_[i].stamp, m.t0), b = std::min(recent_[i + 1].stamp, m.t1);
    if (b > a) {
      f += recent_[i].accel * ((b - a) * 1e-9);
      covered += (b - a) * 1e-9;
    }
  }
  if (covered < 0.5 * (m.t1 - m.t0) * 1e-9) return;
  f /= covered;
  // Its size against the base's, gravity and its own acceleration (sizes: no rotation needed).
  force_sum_ += f.norm();
  expected_sum_ += (kStandardGravity * m.up_base + m.accel_base).norm();
  ++n_scale_;
  A_ += f * m.accel_base.transpose();
  C_ += m.up_base * m.accel_base.transpose();
  FF_ += f * f.transpose();
  FU_ += f * m.up_base.transpose();
  UU_ += m.up_base * m.up_base.transpose();
  motion_energy_ += m.accel_base.head<2>().squaredNorm();
  if (m.heading) {
    const std::complex<double> turn = std::polar(1.0, *m.heading);
    const Eigen::Vector3d y = kStandardGravity * m.up_base + m.accel_base;
    const std::complex<double> a(m.accel_base.x(), m.accel_base.y());
    FrameSums& in = frames_[m.frame];
    ++in.n;
    in.force += f;
    in.force_cos += turn.real() * f;
    in.force_sin += turn.imag() * f;
    in.base += std::complex<double>(y.x(), y.y());
    in.base_world += turn * std::complex<double>(y.x(), y.y());
    in.headings += turn;
    in.accel += a;
    in.accel_world += turn * a;
  }
}

namespace {
/// A rotation explains the motion about as well as another: it leaves at most twice its remainder,
/// or a few percent (`floor`: the odometry's and the sensors' own noise).
bool explains_as_well(double left, double by_other, double floor) {
  return left <= 2.0 * by_other + floor;
}
}  // namespace

bool ImuMount::Estimate::tf_fits() const {
  return explains_as_well(residual_tf, residual, 0.03);  // noise over a second
}

bool ImuMount::Estimate::heading_tf_fits() const {
  // The odometry's velocity, differentiated, is noisier than its turns.
  return explains_as_well(heading_residual_tf, heading_residual, 0.05);
}

double ImuMount::Estimate::bias_left(const Eigen::Vector3d& taken_off) const {
  const auto left = [&](const Eigen::Vector3d& bias) {
    return (R_base_imu.matrix() * bias - taken_off).norm();
  };
  return gyro_bias_quiet ? std::min(left(gyro_bias), left(*gyro_bias_quiet)) : left(gyro_bias);
}

std::optional<ImuMount::Estimate> ImuMount::estimate() const {
  if (turned_ < min_turn_rad_ || n_accel_ == 0 || D_ <= 0) return std::nullopt;
  // Every turn's gyro integral is R^T rotvec_base + b dt, with b the gyroscope's bias: the
  // least-squares R and b together are Wahba's problem on the sums less their bias part,
  // B - S Q^T / D (as the rotation of Procrustes with a translation), and b = (Q - R^T S) / D.
  // Unmodelled, a bias integrated over turns mostly one way read as a tilt of the mounting.
  const Eigen::Matrix3d Bc = B_ - S_ * Q_.transpose() / D_;
  const double energy_c = energy_ - S_.squaredNorm() / D_;
  const double imu_energy_c = imu_energy_ - Q_.squaredNorm() / D_;
  // Wahba: the rotation that best maps the gyro's rotations onto the odometry's, with the TF as a
  // weak prior for the axes the motion leaves unobserved. Its weight is a part of all the turning:
  // turns at one rate only, where a bias and a tilt read the same, leave the TF's tilt.
  const Eigen::Matrix3d B = Bc + 0.02 * energy_ * R_tf_.matrix();
  Eigen::JacobiSVD<Eigen::Matrix3d> svd(B, Eigen::ComputeFullU | Eigen::ComputeFullV);
  const Eigen::Matrix3d& U = svd.matrixU();  // references: no copies (clang-tidy
                                             // performance-unnecessary-copy-initialization)
  const Eigen::Matrix3d& V = svd.matrixV();
  const double d = (U * V.transpose()).determinant() < 0 ? -1.0 : 1.0;
  const Eigen::Matrix3d R = U * Eigen::Vector3d(1, 1, d).asDiagonal() * V.transpose();
  // The gyroscope must follow the odometry: most of the base's rotation explained (else the data
  // are not usable).
  if ((R.transpose() * Bc).trace() < 0.75 * energy_c) return std::nullopt;
  Estimate e;
  e.R_base_imu = gtsam::Rot3(R);
  e.gyro_bias = (Q_ - R.transpose() * S_) / D_;
  if (quiet_.size() >= kMinQuiet) {
    Eigen::Vector3d median;
    std::vector<double> left(quiet_.size());
    for (int axis = 0; axis < 3; ++axis) {
      for (size_t i = 0; i < quiet_.size(); ++i)
        left[i] = quiet_[i].second(axis) - R.col(axis).dot(quiet_[i].first);
      const auto mid = left.begin() + static_cast<std::ptrdiff_t>(left.size() / 2);
      std::nth_element(left.begin(), mid, left.end());
      median(axis) = *mid;
    }
    e.gyro_bias_quiet = median;
  }
  // The residual sum of squares, sum |rotvec_imu - R^T rotvec_base - b dt|^2 with the best b, is
  // imu_energy_c + energy_c - 2 tr(R^T Bc): as a part of the turns, for this R and the TF's.
  const auto residual = [&](const Eigen::Matrix3d& Rm) {
    if (energy_c <= 1e-9 * energy_) return 0.0;  // nothing but one rate: nothing to explain
    return std::max(0.0, imu_energy_c + energy_c - 2.0 * (Rm.transpose() * Bc).trace()) / energy_c;
  };
  e.residual = residual(R);
  e.residual_tf = residual(R_tf_.matrix());
  e.turns_deg = gtsam::Rot3::Logmap(R_tf_.between(e.R_base_imu)).norm() * 180.0 / M_PI;
  const Eigen::Vector3d g = mean_accel();
  e.accel_sign = (R * g).dot(up_sum_) >= 0 ? 1.0 : -1.0;
  // The accelerometer's scale: the size of its force against the base's by the odometry, gravity
  // and the base's own acceleration, once there are enough intervals of motion. A car's own
  // accelerations last seconds, longer than gravity_magnitude()'s windows, and the force's size
  // with them is over gravity's: a perfect IMU in a car speeding up and braking in town read 4 %
  // high, and its scale was "learned" (ADR-0166).
  const double ratio = n_scale_ >= kMinScaleIntervals ? force_sum_ / expected_sum_
                                                      : gravity_magnitude() / kStandardGravity;
  e.accel_scale = !scale_unmeasurable_ && std::abs(ratio - 1.0) < 0.15 ? 1.0 / ratio : 1.0;
  // The heading about the base's vertical: the turn about the base's z that best brings the
  // accelerometer's horizontal force (gravity removed) onto the base's acceleration, H = sum of
  // (force in the base frame - g up) * accel_base^T.
  e.motion_energy = motion_energy_;
  if (motion_energy_ > 0) {
    const Eigen::Matrix3d H = e.accel_sign * e.accel_scale * R * A_ - kStandardGravity * C_;
    const double c = H(0, 0) + H(1, 1), s = H(0, 1) - H(1, 0);
    double yaw = std::atan2(s, c);
    e.explained = std::hypot(c, s) / motion_energy_;
    // What the accelerometer leaves unexplained at a heading psi: the residual of the whole
    // specific force, turned by psi, against the base's (g up + its acceleration), horizontal parts
    // (P keeps x and y). A heading turns the gravity a slope leaves in the horizontal with the
    // rest, and a slope taken with a heading half around leaves 2 g sin(slope) there: the motion
    // alone cannot say that. sum |P(Yaw(psi) x - y)|^2 = X + Y - 2 (c' cos psi + s' sin psi), with
    // x = k R f, y = g up + a, H' = sum x y^T = k R (A + g FU): as a part of the motion energy.
    const double k = e.accel_sign * e.accel_scale;
    const Eigen::Matrix3d Hf = k * R * (A_ + kStandardGravity * FU_);
    const Eigen::Matrix3d XX = k * k * R * FF_ * R.transpose();
    const double X = XX(0, 0) + XX(1, 1);
    const double Y = kStandardGravity * kStandardGravity * (UU_(0, 0) + UU_(1, 1)) +
                     2.0 * kStandardGravity * (C_(0, 0) + C_(1, 1)) + motion_energy_;
    const double cf = Hf(0, 0) + Hf(1, 1), sf = Hf(0, 1) - Hf(1, 0);
    // Two forces that say nothing of the heading: the one a lean of the odometry's frame leaves,
    // the same in that frame's axes in every window whichever way the base heads, and the one a
    // tilt of the IMU in the base (or its offset) leaves, the same in the base's. As complex
    // numbers, the error of a window is world e^(-i heading) + base + the rest, and what the two
    // explain together, each within its bound, is taken out. On a recorded run a lean of 1.7 deg
    // left five times the motion's energy, and an IMU turned half around passed for its TF
    // (ADR-0207).
    using C = std::complex<double>;
    struct Leans {
      std::vector<C> world;  // of each frame
      C base = 0;
      double explain = 0;
    };
    const auto leans = [&](double psi) {
      constexpr size_t kMinWindows = 20;  // a frame seen for less has no lean of its own
      const double most = kStandardGravity * std::sin(kMaxLeanDeg * M_PI / 180);
      const auto bounded = [&](C z) { return std::abs(z) > most ? z * (most / std::abs(z)) : z; };
      const C turn = std::polar(1.0, psi);
      Leans l;
      l.world.assign(frames_.size(), 0);
      std::vector<C> e_world;
      C e_base = 0;
      double n = 0;
      for (const auto& [id, in] : frames_) {
        const Eigen::Vector3d fb = k * R * in.force, fc = k * R * in.force_cos,
                              fs = k * R * in.force_sin;
        e_base += turn * C(fb.x(), fb.y()) - in.base;
        e_world.push_back(turn * C(fc.x() - fs.y(), fs.x() + fc.y()) - in.base_world);
        n += static_cast<double>(in.n);
      }
      if (n < 1) return l;
      C of_worlds = 0;                // what the frames' leans add up to in the base
      for (int i = 0; i < 50; ++i) {  // the least squares, one at a time
        of_worlds = 0;
        size_t j = 0;
        for (const auto& [id, in] : frames_) {
          if (in.n >= kMinWindows)
            l.world[j] = bounded((e_world[j] - in.headings * l.base) / static_cast<double>(in.n));
          of_worlds += std::conj(in.headings) * l.world[j++];
        }
        l.base = bounded((e_base - of_worlds) / n);
      }
      l.explain = 2.0 * (std::conj(l.base) * (e_base - of_worlds)).real() - n * std::norm(l.base);
      size_t j = 0;
      for (const auto& [id, in] : frames_) {
        l.explain += 2.0 * (std::conj(l.world[j]) * e_world[j]).real() -
                     static_cast<double>(in.n) * std::norm(l.world[j]);
        ++j;
      }
      return l;
    };
    const auto unexplained = [&](double psi) {
      return std::max(0.0, X + Y - 2.0 * (cf * std::cos(psi) + sf * std::sin(psi)) -
                               leans(psi).explain) /
             motion_energy_;
    };
    // The leans can bend the heading the accelerations ask for by tens of degrees (what they leave
    // adds up along a loop driven one way): where another leaves clearly less, the one the
    // accelerations ask for from there without the leans.
    if (!frames_.empty()) {
      constexpr double kDeg = M_PI / 180.0;
      const double asked = unexplained(yaw);
      double least = asked, best = yaw;
      for (int d = 5; d < 360; d += 5)
        if (const double u = unexplained(yaw + d * kDeg); u < least) {
          least = u;
          best = yaw + d * kDeg;
        }
      if (!explains_as_well(asked, least, 0.05)) {
        yaw = best;
        for (int i = 0; i < 10; ++i) {
          const Leans l = leans(yaw);
          C of_leans = 0;
          size_t j = 0;
          for (const auto& [id, in] : frames_)
            of_leans += std::conj(l.world[j++]) * in.accel_world + std::conj(l.base) * in.accel;
          const C without = C(c, s) - std::polar(1.0, yaw) * of_leans;
          yaw = std::arg(without);
          e.explained = std::abs(without) / motion_energy_;
        }
      }
    }
    e.yaw_deg = yaw * 180.0 / M_PI;
    e.heading_residual = unexplained(yaw);
    e.heading_residual_tf = unexplained(0.0);
    if (motion_energy_ >= kMinMotionEnergy && e.explained >= kMinExplained) {
      // A heading the TF's explains about as well is not one the accelerations resolve: the TF's
      // stays (it is then confirmed by them, within what they show).
      if (std::abs(e.yaw_deg) >= kHeadingResolutionDeg && !e.heading_tf_fits())
        e.R_base_imu = gtsam::Rot3::Yaw(yaw) * e.R_base_imu;
      e.yaw_observed = true;
    }
  }
  e.tf_error_deg = gtsam::Rot3::Logmap(R_tf_.between(e.R_base_imu)).norm() * 180.0 / M_PI;
  e.turned_deg = turned_ * 180.0 / M_PI;
  return e;
}

void GravityTracker::add(Timestamp stamp, const Eigen::Vector3d& specific_force,
                         const Eigen::Vector3d& gyro_base, bool accel_valid) {
  // A sustained turn is taken out of the specific force; a large acceleration that is not, holds
  // the accelerometer back (set_turn_acceleration).
  Eigen::Vector3d accel_base = specific_force;
  bool turning = !accel_valid;
  if (turn_ && std::abs(stamp - turn_stamp_) <= kTurnHold && turn_->norm() > kTurnAccel) {
    if (!turn_aligned_ || stamp - turn_start_ < kSustained)
      turning = true;
    else
      accel_base -= *turn_;
  }
  const double n = accel_base.norm();
  const bool at_rest =
      accel_valid && std::abs(n - kStandardGravity) < kAccelTolerance * kStandardGravity;
  if (!up_) {
    if (!at_rest) return;
    up_ = accel_base / n;
    first_ = last_ = stamp;
    return;
  }
  const double dt = std::clamp((stamp - last_) * 1e-9, 0.0, 0.5);
  last_ = stamp;
  // Mahony: the body rate corrected by the bias and pulled so that `up` turns toward the measured
  // gravity.
  const bool settling = (stamp - first_) * 1e-9 < settle_s_;
  if (settling) {
    gyro_sum_ += gyro_base;
    ++gyro_n_;
    still_ = still_ && at_rest && gyro_base.norm() < 0.05;
  } else if (gyro_n_) {  // settled: at rest all along, the mean rate is the bias
    static_start_ = still_ && gyro_n_ >= 10;
    settle_turn_ = (gyro_sum_ / static_cast<double>(gyro_n_)).norm();
    if (static_start_) bias_ = gyro_sum_ / static_cast<double>(gyro_n_);
    gyro_n_ = 0;
  }
  // After a start that moved the gyroscope's bias is unknown: until up() is ready the loop runs at
  // kConvergeTauS, so that its integral has learned the bias by then. At tau_s_ it had learned
  // about half, and up stayed 0.5-0.8 deg off for minutes (re-audit A18, D-3, ADR-0164).
  const bool converging = fast_convergence_ && !settling && !static_start_ &&
                          (stamp - first_) * 1e-9 < settle_s_ + 3.0 * tau_s_;
  const double kp = 1.0 / (settling ? 0.2 * settle_s_ : converging ? kConvergeTauS : tau_s_);
  const double ki = settling ? 0.0 : 0.25 * kp * kp;  // critically damped
  Eigen::Vector3d w = gyro_base - bias_;
  // The specific force low-passed in the turning body (a world-fixed vector seen from it, like
  // gravity): a person's gait, accelerations of a few m/s^2 at about 2 Hz, averages out there. The
  // samples one by one, gated by their magnitude, kept only some phases of the step, and their mean
  // was tilted by the gait's own fore-and-aft acceleration (ADR-0083).
  if (!lp_) lp_ = accel_base;
  *lp_ -= w.cross(*lp_) * dt;
  if (!fast_) fast_ = accel_base;
  *fast_ -= w.cross(*fast_) * dt;
  if (accel_valid) *fast_ += (accel_base - *fast_) * std::min(1.0, dt / kFastLowPassS);
  // The force's own noise (a vibrating IMU): what is left of it after that low-pass, from the
  // samples' spread about it (white noise through a first-order low-pass keeps dt / 2 tau of its
  // variance). The gate below is over three times it.
  if (accel_valid)
    noise2_ += ((accel_base - *fast_).squaredNorm() - noise2_) * std::min(1.0, dt / kNoiseS);
  const double gate = std::max(kQuietAccel, 3.0 * std::sqrt(noise2_ * dt / (2.0 * kFastLowPassS)));
  // While the odometry says the base accelerates, or did within kQuietFor, a specific force that
  // leaves its low-pass by more than kQuietAccel (or its noise) is that acceleration: held back. A
  // car's gentle ones, under kTurnAccel, leaned up by as much as they lasted. Against the low-pass
  // and not against up, so that up off by more than that is still corrected once the force is
  // steady (ADR-0166).
  const bool fed = turn_ && std::abs(stamp - turn_stamp_) <= kTurnHold;
  const bool quiet = fed && stamp - quiet_since_ >= kQuietFor;
  // For kQuietFor while the odometry catches up, then while it shows as much: a lean it does not
  // show is no acceleration of the base (the low-pass held off by a gyroscope's bias, a
  // vibration's spike), and holding on it held up back for good.
  const double dev = (*fast_ - *lp_).norm();
  if (!(fed && !quiet && dev > gate))
    dev_since_.reset();
  else if (!dev_since_)
    dev_since_ = stamp;
  if (dev_since_ && (stamp - *dev_since_ < kQuietFor || turn_->norm() + gate >= dev))
    turning = true;
  // Held back by a turn, it takes none of the turn's samples either: they would correct up as the
  // turn ended (a 1.5 s turn left 0.3 deg of lean, none without holding back). As a hold ends it
  // starts again from the last tenth of a second: what it took before the hold, while the
  // odometry had not seen the motion yet, would pull up (ADR-0166).
  if (held_ && !turning) *lp_ = *fast_;
  held_ = turning;
  if (!turning) *lp_ += (accel_base - *lp_) * std::min(1.0, dt / kLowPassS);
  // The odometry quiet for kQuietFor: up follows the specific force within kQuietTauS, so that what
  // a held turn left (a gyroscope's scale and axes: CARLA's leaned up 1 deg in a 3 s turn) is gone
  // at the next stop or straight instead of minutes later. It follows the low-pass of kQuietLag
  // ago, turned into the body as it is now: the odometry, that late, has seen by now whether the
  // base was accelerating then, and an acceleration it has not seen yet is not taken at that gain.
  // Its integral stays the loop's: faster, it would learn the noise as a bias (ADR-0166).
  if (dt > 0 && w.norm() * dt > 1e-12)
    att_ =
        (att_ * Eigen::Quaterniond(Eigen::AngleAxisd(w.norm() * dt, w.normalized()))).normalized();
  past_.push_back({stamp, att_ * *lp_, !turning});
  while (past_.size() > 1 && stamp - past_[1].stamp >= kQuietLag) past_.pop_front();
  Eigen::Vector3d ref = *lp_;
  double gain = kp;
  if (quiet && !settling && past_.front().clean && stamp - past_.front().stamp >= kQuietLag) {
    ref = att_.conjugate() * past_.front().lp_world;
    gain = std::max(kp, 1.0 / kQuietTauS);
  }
  const double nl = ref.norm();
  const bool lp_at_rest = std::abs(nl - kStandardGravity) < kAccelTolerance * kStandardGravity;
  if (at_rest && lp_at_rest && !turning) {
    const Eigen::Vector3d e = (ref / nl).cross(*up_);
    w += gain * e;
    bias_ -= ki * e * dt;
  }
  up_ = (*up_ - w.cross(*up_) * dt)
            .normalized();  // a world-fixed direction seen from the turning body
  if (turns_bias_ && (*turns_bias_ - bias_).norm() <= kBiasAgreement) bias_agreed_ = true;
  if (!turns_bias_ && (stamp - first_) * 1e-9 >= settle_s_ + 6.0 * tau_s_) turns_not_seen_ = true;
}

std::optional<Eigen::Vector3d> GravityTracker::up() const {
  const double since = (last_ - first_) * 1e-9;
  if (!up_ || since < settle_s_ || gyro_n_ || (!static_start_ && since < settle_s_ + 3.0 * tau_s_))
    return std::nullopt;
  if (waiting_for_turns_bias()) return std::nullopt;
  return up_;
}

std::optional<Eigen::Vector3d> GravityTracker::up_provisional() const {
  const double since = (last_ - first_) * 1e-9;
  if (!up_ || since < settle_s_ || gyro_n_) return std::nullopt;
  return up_;
}

double FrameLean::add(Timestamp stamp, const Eigen::Vector3d& up_imu,
                      const Eigen::Vector3d& up_odom) {
  if (!imu0_ || !odom0_) {
    imu0_ = up_imu;
    odom0_ = up_odom;
    last_ = stamp;
    return 0.0;
  }
  const auto tilt = [](const Eigen::Vector3d& a, const Eigen::Vector3d& b) {
    return std::atan2(a.cross(b).norm(), a.dot(b));
  };
  const double dt = std::max(0.0, (stamp - last_) * 1e-9);
  last_ = stamp;
  const double unseen = tilt(up_odom, *odom0_) - tilt(up_imu, *imu0_);
  lean_ += (unseen - lean_) * std::min(1.0, dt / kSmoothS);
  return std::tan(std::clamp(lean_, 0.0, kMaxDeg * M_PI / 180.0));
}

bool TiltOffset::add(const Eigen::Vector3d& d, double yaw) {
  samples_.push_back({d.x(), d.y(), yaw});
  while (samples_.size() > keep_) samples_.pop_front();
  if (samples_.size() < min_) return false;
  double c = 0, s = 0;
  for (const auto& t : samples_) {
    c += std::cos(t.yaw);
    s += std::sin(t.yaw);
  }
  if (std::hypot(c, s) / static_cast<double>(samples_.size()) > 0.5) return false;  // headings
  std::vector<double> xs, ys;
  xs.reserve(samples_.size());
  ys.reserve(samples_.size());
  for (const auto& t : samples_) {
    xs.push_back(t.dx);
    ys.push_back(t.dy);
  }
  const auto median = [](std::vector<double>& v) {
    const auto mid = v.begin() + static_cast<std::ptrdiff_t>(v.size() / 2);
    std::nth_element(v.begin(), mid, v.end());
    return *mid;
  };
  const Eigen::Vector3d off(median(xs), median(ys), 0.0);
  if (off.norm() > max_) return false;
  offset_ = off;
  return true;
}

void MountingTilt::add(const Eigen::Vector3d& d, double yaw, const Eigen::Vector3d& by_gyro,
                       const Eigen::Vector3d& by_odometry) {
  constexpr size_t kKeep = 180;
  if (looks_.size() >= kKeep) looks_.erase(looks_.begin());
  looks_.push_back({d.x(), d.y(), yaw});
  constexpr double kTurning = 0.1;  // rad between two looks: less is the walk's sway
  const double z = by_odometry.z();
  if (std::abs(z) < kTurning || by_gyro.isZero()) return;
  lean_ += (by_gyro - by_odometry).head<2>() * (z > 0 ? 1.0 : -1.0);
  turned_ += std::abs(z);
}

double MountingTilt::weight() const {
  double c = 0, s = 0;
  for (const auto& l : looks_) {
    c += std::cos(l.yaw);
    s += std::sin(l.yaw);
  }
  const auto n = static_cast<double>(looks_.size());
  return n > 0 ? n - (c * c + s * s) / n : 0.0;
}

bool MountingTilt::turns_show(const Eigen::Vector3d& d) const {
  if (turned_ < kMinTurnDeg * M_PI / 180.0 || d.head<2>().norm() < 1e-9) return false;
  // The odometry takes part of the tilt over from the IMU's gravity: 5 deg read 1.1 to 2.4 deg
  // here in simulation, and an IMU on its TF at most 0.3 deg.
  const double towards = lean_.dot(d.head<2>().normalized()) / turned_;
  return towards >= std::max(0.5 * M_PI / 180.0, 0.15 * d.head<2>().norm());
}

std::optional<Eigen::Vector3d> MountingTilt::tilt() const {
  // d = b + R(yaw)^T s: b turns with the body, s is the floor's own slope. Two headings tell them
  // apart; what they weigh is the looks times one minus the square of their mean heading vector.
  constexpr size_t kMinLooks = 15;
  constexpr double kMinWeight = 8.0;  // that tells the body's tilt from the floor's
  if (looks_.size() < kMinLooks || weight() < kMinWeight) return std::nullopt;
  std::vector<double> w(looks_.size(), 1.0);
  Eigen::Vector4d x = Eigen::Vector4d::Zero();
  double residual = 0.0;            // of the looks, their median
  for (int it = 0; it < 8; ++it) {  // reweighted: a look at a kerb or at a leg is no floor
    Eigen::Matrix4d H = Eigen::Matrix4d::Zero();
    Eigen::Vector4d g = Eigen::Vector4d::Zero();
    const auto rows = [](const Look& l) {
      Eigen::Matrix<double, 2, 4> A;
      A << 1, 0, std::cos(l.yaw), std::sin(l.yaw), 0, 1, -std::sin(l.yaw), std::cos(l.yaw);
      return A;
    };
    for (size_t i = 0; i < looks_.size(); ++i) {
      const auto A = rows(looks_[i]);
      H += w[i] * A.transpose() * A;
      g += w[i] * A.transpose() * Eigen::Vector2d(looks_[i].dx, looks_[i].dy);
    }
    x = H.ldlt().solve(g);
    std::vector<double> r(looks_.size());
    for (size_t i = 0; i < looks_.size(); ++i)
      r[i] = (Eigen::Vector2d(looks_[i].dx, looks_[i].dy) - rows(looks_[i]) * x).norm();
    std::vector<double> sorted = r;
    const auto mid = sorted.begin() + static_cast<std::ptrdiff_t>(sorted.size() / 2);
    std::nth_element(sorted.begin(), mid, sorted.end());
    residual = std::max(*mid, 2e-3);
    const double bound = 1.5 * residual;
    for (size_t i = 0; i < r.size(); ++i) w[i] = r[i] <= bound ? 1.0 : bound / r[i];
  }
  Eigen::Vector3d b(x[0], x[1], 0.0);
  // Looks at stairs or at clutter scatter: a hand-held rig on its TF read 3 deg over 27 of them, in
  // a stairwell, and 2 over a minute. Four looks in a row count as one, and two sigmas are left.
  const double sigma = 1.5 * residual * std::sqrt(4.0 / weight());
  if (!b.allFinite() || b.norm() - 2.0 * sigma < std::sin(kMinDeg * M_PI / 180.0) || b.norm() > 0.5)
    return std::nullopt;
  // A start on a ramp and then a level floor fits half of the ramp as each.
  if (x.tail<2>().norm() > 0.3 * b.norm() || !turns_show(b)) return std::nullopt;
  return b;
}

void VerticalNoise::add(const std::vector<double>& az, double dt_s) {
  if (az.size() < 5 || !(dt_s > 0)) return;
  double mean = 0;
  for (double a : az) mean += a;
  mean /= static_cast<double>(az.size());
  double var = 0;
  for (double a : az) var += (a - mean) * (a - mean);
  var /= static_cast<double>(az.size() - 1);
  runs_.push_back(var * dt_s);  // white noise: variance = density^2 * rate
  constexpr size_t kKeep = 3000;
  while (runs_.size() > kKeep) runs_.pop_front();
}

std::optional<double> VerticalNoise::density(size_t min_runs) const {
  if (runs_.size() < std::max<size_t>(min_runs, 1)) return std::nullopt;
  std::vector<double> v(runs_.begin(), runs_.end());
  const auto mid = v.begin() + static_cast<std::ptrdiff_t>(v.size() / 2);
  std::nth_element(v.begin(), mid, v.end());
  return std::sqrt(*mid);
}

}  // namespace strataslam
