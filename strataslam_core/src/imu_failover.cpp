#include "strataslam/sensors/imu_failover.hpp"

#include <Eigen/Geometry>
#include <Eigen/SVD>
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <utility>

#include "strataslam/sensors/barometer.hpp"  // kStandardGravity

namespace strataslam {

namespace {
// What a window's means are known to at best: a stationary offset's own changes (m/s^2, rad/s).
constexpr double kAccelFloor = 0.01, kGyroFloor = 0.001;
// m/s^2: how far an accelerometer's bias may take the gravity it reads.
constexpr double kBiasSigma = 0.3;
// The readings' rotation is used past this turn from the TF's, after this many windows (30 s), when
// the TF's leaves clearly more unexplained (Summit XL: 2.7 to 1.4 times over a run, its IMU's TF
// half a turn off).
constexpr double kMinTurnDeg = 10.0, kClearlyWorse = 1.25, kMinGain = 50.0;
constexpr size_t kMinWindows = 60;
}  // namespace

bool ImuHealth::add(const ImuSample& m) {
  if (last_stamp_ && m.stamp > *last_stamp_) {
    const double dt = 1e-9 * static_cast<double>(m.stamp - *last_stamp_);
    period_s_ = period_s_ > 0.0 ? period_s_ + 0.05 * (dt - period_s_) : dt;
  }
  if (!last_stamp_ || m.stamp > *last_stamp_) last_stamp_ = m.stamp;
  // A frozen driver (the pipeline's rule, ADR-0186): ten repeats, not of a source without noise.
  constexpr int kLearnSamples = 400, kNoiseFreeRun = 2, kFrozenRun = 10;
  const bool same = last_raw_ && m.accel == last_raw_->accel && m.gyro == last_raw_->gyro;
  repeats_ = same ? repeats_ + 1 : 0;
  last_raw_ = m;
  bool frozen = false;
  if (seen_ < kLearnSamples) {
    ++seen_;
    if (repeats_ >= kNoiseFreeRun) noise_free_ = true;
  } else {
    frozen = !noise_free_ && repeats_ >= kFrozenRun;
  }
  // The full scale (ADR-0187): an axis's largest value read ten times within a second, over 1.1 g.
  constexpr Timestamp kWindow = 1'000'000'000;
  constexpr size_t kHits = 10;
  bool saturated = false;
  for (int i = 0; i < 3; ++i) {
    const double v = std::abs(m.accel[i]);
    if (const auto& clip = sat_clip_[i]) {
      saturated = saturated || v >= *clip;
      continue;
    }
    if (noise_free_) continue;
    if (v > sat_max_[i]) {
      sat_max_[i] = v;
      sat_hits_[i].clear();
    }
    if (v != sat_max_[i]) continue;
    sat_hits_[i].push_back(m.stamp);
    while (m.stamp - sat_hits_[i].front() > kWindow) sat_hits_[i].pop_front();
    if (sat_hits_[i].size() >= kHits && v >= 1.1 * kStandardGravity) {
      sat_clip_[i] = v;
      saturated = true;
    }
  }
  const bool finite = m.accel.allFinite() && m.gyro.allFinite();
  problem_ = !finite ? "not finite" : frozen ? "frozen" : saturated ? "saturated" : "";
  const bool usable = finite && !frozen && !saturated;
  if (!usable)
    usable_since_.reset();
  else if (!usable_since_)
    usable_since_ = m.stamp;
  return usable;
}

void ImuHealth::clock_back() {
  last_stamp_.reset();
  usable_since_.reset();
  for (auto& hits : sat_hits_) hits.clear();
}

ImuFailover::ImuFailover(const Eigen::Matrix3d& R_primary_backup, const Eigen::Vector3d& lever)
    : R_tf_(R_primary_backup),
      lever_b_(R_primary_backup.transpose() * lever),
      R_pb_(R_primary_backup) {}

ImuSample ImuFailover::at_primary(const ImuSample& m) const {
  ImuSample out = m;
  // The primary is carried round the backup: its centripetal force is added. The tangential one
  // (the angular acceleration's) is left out: it averages out, and differentiating the rate would
  // add its noise.
  out.accel += m.gyro.cross(m.gyro.cross(lever_b_));
  return out;
}

void ImuFailover::Sum::add(const ImuSample& m) {
  gyro += m.gyro;
  accel += m.accel;
  gyro2 += m.gyro.squaredNorm();
  accel2 += m.accel.squaredNorm();
  ++n;
}

double ImuFailover::Sum::accel_var() const {
  return std::max(0.0, accel2 / n - (accel / n).squaredNorm()) / (3.0 * n);
}

double ImuFailover::Sum::gyro_var() const {
  return std::max(0.0, gyro2 / n - (gyro / n).squaredNorm()) / (3.0 * n);
}

void ImuFailover::Pairs::add(double weight, const Eigen::Vector3d& vp, const Eigen::Vector3d& vb) {
  w += weight;
  p += weight * vp;
  b += weight * vb;
  pb += weight * vp * vb.transpose();
  pp += weight * vp.squaredNorm();
  bb += weight * vb.squaredNorm();
}

void ImuFailover::Pairs::fade(double f) {
  w *= f;
  p *= f;
  b *= f;
  pb *= f;
  pp *= f;
  bb *= f;
}

void ImuFailover::solve() {
  // The rotation that best takes the backup's readings to the primary's: their changes (a push, a
  // turn), whatever the biases, and gravity, as far as an accelerometer's bias may tilt it.
  const double g = 1.0 / (kBiasSigma * kBiasSigma);
  const Eigen::Vector3d up_p = accel_all_.p / accel_all_.w, up_b = accel_all_.b / accel_all_.w;
  const Eigen::Matrix3d changes = accel_all_.cross() + gyro_all_.cross();
  const Eigen::Matrix3d M = changes + g * up_p * up_b.transpose();
  const Eigen::JacobiSVD<Eigen::Matrix3d> svd(M, Eigen::ComputeFullU | Eigen::ComputeFullV);
  const Eigen::Matrix3d& U = svd.matrixU();
  const Eigen::Matrix3d& V = svd.matrixV();
  const Eigen::Vector3d s(1.0, 1.0, (U * V.transpose()).determinant() < 0 ? -1.0 : 1.0);
  const Eigen::Matrix3d R = U * s.asDiagonal() * V.transpose();
  // What each leaves unexplained, in the windows' own variances. The TF's stays unless it is far
  // from the readings' and explains them clearly worse: with nothing to tell the heading between
  // them by (a robot standing), both explain the same.
  const auto left = [&](const Eigen::Matrix3d& q) {
    return accel_all_.spread() + gyro_all_.spread() - 2.0 * (q.transpose() * changes).trace() +
           g * (q * up_b - up_p).squaredNorm();
  };
  const double turned = Eigen::AngleAxisd(R * R_tf_.transpose()).angle() * 180.0 / M_PI;
  const double by_tf = left(R_tf_), by_readings = left(R);
  const bool readings = windows_ >= kMinWindows && turned > kMinTurnDeg &&
                        by_tf > kClearlyWorse * by_readings && by_tf - by_readings > kMinGain;
  R_pb_ = readings ? R : R_tf_;
  turned_deg_ = readings ? turned : 0.0;
  accel_offset_ = (R_pb_ * accel_recent_.b - accel_recent_.p) / accel_recent_.w;
  gyro_offset_ = (R_pb_ * gyro_recent_.b - gyro_recent_.p) / gyro_recent_.w;
}

void ImuFailover::learn(const ImuSample& m, bool primary_side, bool usable) {
  if (!t0_) t0_ = m.stamp;
  const int64_t k = (m.stamp - *t0_) / kWindow;
  if (k < 0) return;
  Window& w = windows_open_[k];
  w.clean = w.clean && usable && !on_backup_;
  if (usable) (primary_side ? w.p : w.b).add(m);
  (primary_side ? last_p_ : last_b_) = std::max(primary_side ? last_p_ : last_b_, k);
  // A window is closed once both streams have gone past it.
  const int64_t done = std::min(last_p_, last_b_);
  bool news = false;
  while (!windows_open_.empty() && windows_open_.begin()->first < done) {
    const Window& c = windows_open_.begin()->second;
    // Two samples at least: one alone says nothing of its variance.
    if (c.clean && c.p.n > 1 && c.b.n > 1) {
      const double f = std::exp(-1e-9 * static_cast<double>(kWindow) / kOffsetMemory);
      const auto pair = [f](Pairs& all, Pairs& recent, double var, const Eigen::Vector3d& vp,
                            const Eigen::Vector3d& vb) {
        all.add(1.0 / var, vp, vb);
        recent.fade(f);
        recent.add(1.0 / var, vp, vb);
      };
      pair(accel_all_, accel_recent_, c.p.accel_var() + c.b.accel_var() + kAccelFloor * kAccelFloor,
           c.p.accel / c.p.n, c.b.accel / c.b.n);
      pair(gyro_all_, gyro_recent_, c.p.gyro_var() + c.b.gyro_var() + kGyroFloor * kGyroFloor,
           c.p.gyro / c.p.n, c.b.gyro / c.b.n);
      ++windows_;
      news = true;
    }
    windows_open_.erase(windows_open_.begin());
  }
  // The rotation stays the same while the backup leads: no window is clean then.
  if (news) solve();
  // Bounded: windows a stream never reaches (it stopped) go.
  while (windows_open_.size() > 8) windows_open_.erase(windows_open_.begin());
}

std::vector<ImuSample> ImuFailover::emit(ImuSample m) {
  if (last_out_ && m.stamp <= *last_out_) return {};
  last_out_ = m.stamp;
  return {std::move(m)};
}

void ImuFailover::Quiet::other(Timestamp t) {
  if (!since) since = t;
  last = t;
}

void ImuFailover::Quiet::spoke() {
  // A driver or a transport that delivers in batches is no silence; a real one says little of
  // them: it counts as 0.1 s at most, and is forgotten within a few dozen samples.
  constexpr double kLongest = 0.1, kForget = 0.98;
  if (since && last) usual = std::max(std::min(by_other(*last), kLongest), kForget * usual);
  since.reset();
  last.reset();
}

std::optional<double> ImuFailover::clocks_apart_s() const {
  if (!ahead_ || std::abs(*ahead_) <= kClocksApart) return std::nullopt;
  return 1e-9 * static_cast<double>(*ahead_);
}

void ImuFailover::clock_back() {
  windows_open_.clear();
  t0_.reset();
  last_p_ = last_b_ = -1;
  last_out_.reset();
  healthy_since_.reset();
  primary_quiet_ = backup_quiet_ = Quiet{};
  ahead_.reset();
}

std::vector<ImuSample> ImuFailover::primary(const ImuSample& m) {
  const auto step = primary_stamps_.add(m.stamp);
  if (step == StampWatch::Step::Drop) return {};
  if (step == StampWatch::Step::Back) {
    primary_health_.clock_back();
    clock_back();
  }
  // How far ahead the backup's clock is, by its samples' coming between the primary's.
  if (!backup_quiet_.since && backup_health_.last_stamp())
    ahead_ = *backup_health_.last_stamp() - m.stamp;
  backup_quiet_.other(m.stamp);
  primary_quiet_.spoke();
  const bool usable = primary_health_.add(m);
  learn(m, true, usable);
  const bool ready = backup_ready(m.stamp);
  if (!usable) {
    healthy_since_.reset();
    if (ready) {
      if (!on_backup_) {
        on_backup_ = true;
        ++takeovers_;
      }
      reason_ = primary_health_.problem();
      return {};
    }
    // No backup to take over, or no better: the pipeline drops what it must.
  } else if (on_backup_ && ready) {
    if (!healthy_since_) healthy_since_ = m.stamp;
    if (m.stamp - *healthy_since_ < kBackAfter) return {};
  }
  on_backup_ = false;
  reason_.clear();
  healthy_since_.reset();
  return emit(m);
}

std::vector<ImuSample> ImuFailover::backup(const ImuSample& m) {
  const auto step = backup_stamps_.add(m.stamp);
  if (step == StampWatch::Step::Drop) return {};
  if (step == StampWatch::Step::Back) {
    backup_health_.clock_back();
    clock_back();
  }
  primary_quiet_.other(m.stamp);
  backup_quiet_.spoke();
  const bool usable = backup_health_.add(m);
  ImuSample out = at_primary(m);
  learn(out, false, usable);
  // A primary not heard yet is not replaced: the pipeline starts from it.
  if (primary_health_.last_stamp() && primary_silent(m.stamp)) {
    healthy_since_.reset();
    if (!on_backup_ && backup_health_.sound() && !clocks_apart_s()) {
      on_backup_ = true;
      ++takeovers_;
      reason_ = "silent";
    }
  }
  if (!on_backup_ || !usable) return {};
  out.gyro = R_pb_ * out.gyro - gyro_offset_;
  out.accel = R_pb_ * out.accel - accel_offset_;
  return emit(out);
}

}  // namespace strataslam
