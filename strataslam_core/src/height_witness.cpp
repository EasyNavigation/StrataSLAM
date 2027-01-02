#include "strataslam/sensors/height_witness.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

#include "strataslam/sensors/barometer.hpp"

namespace strataslam {

void HeightWitness::add(Timestamp stamp, double vertical_accel) {
  if (!std::isfinite(vertical_accel)) return;
  if (!bins_.empty() && stamp <= bins_.back().to) return;
  if (bins_.empty() || stamp - bins_.back().from >= kBin) {
    bins_.push_back({stamp, stamp, vertical_accel, 1});
  } else {
    bins_.back().to = stamp;
    bins_.back().sum += vertical_accel;
    ++bins_.back().n;
  }
  while (stamp - bins_.front().to > kKeep) bins_.pop_front();
}

void HeightWitness::rescaled(double scale) {
  if (scale <= 0) return clear();
  for (auto& b : bins_)
    b.sum = scale * (b.sum + b.n * kStandardGravity) - b.n * kStandardGravity;
}

void HeightWitness::clear() { bins_.clear(); }

void HeightWitness::learn(Timestamp from, Timestamp to, Timestamp now, double dz) {
  const auto c = change(from, to, now);
  if (!c) return;
  ++learned_;
  off2_ += (c->dz - dz) * (c->dz - dz);
  told2_ += c->noise * c->noise;
}

/// How much more the height is off than its noise says, in m per s^2.5: a bias that wanders is a
/// random walk, integrated twice. 0 until it shows clearly.
double HeightWitness::wander() const {
  constexpr int kEnough = 4;
  constexpr double kClearly = 2.0;
  if (learned_ < kEnough || off2_ < kClearly * told2_) return 0.0;
  return std::sqrt((off2_ - told2_) / learned_) / std::pow(kLearned * 1e-9, 2.5);
}

bool HeightWitness::covers(Timestamp from, Timestamp to) const {
  Timestamp at = from;
  for (const auto& b : bins_) {
    if (b.to < from) continue;
    if (b.from - at > kGap) return false;
    at = std::max(at, b.to);
    if (at >= to) return true;
  }
  return to - at <= kGap && at > from;
}

std::optional<HeightWitness::Change> HeightWitness::change(Timestamp lost, Timestamp seen,
                                                           Timestamp now) const {
  if (seen < lost || !settled(seen, now) || !covers(lost - kBefore, now)) return std::nullopt;
  const Timestamp start = lost - kBefore, end = std::min(now, seen + kBefore);
  // The speed and the height from `start` on, at the middle of each bin.
  struct State {
    double t, v, z;
  };
  std::vector<State> path;
  std::vector<double> accel;
  double a_before = 0.0;
  for (const auto& b : bins_) {
    const Timestamp at = b.from + (b.to - b.from) / 2;
    if (at < start) continue;
    if (at > end) break;
    const double t = static_cast<double>(at - start) * 1e-9, a = b.sum / b.n;
    if (path.empty()) {
      path.push_back({t, 0.0, 0.0});
    } else {
      const State& p = path.back();
      const double dt = t - p.t, v = p.v + 0.5 * (a + a_before) * dt;
      path.push_back({t, v, p.z + 0.5 * (p.v + v) * dt});
    }
    a_before = a;
    accel.push_back(a);
  }
  if (path.size() < 10) return std::nullopt;
  // On a floor before and after: its speed there, averaged over the steps, is none. What the
  // integral says it is, is the error of a constant acceleration and of where it started.
  const double t0 = static_cast<double>(lost - start) * 1e-9,
               t1 = static_cast<double>(seen - start) * 1e-9;
  const auto at = [&](double t) {  // the height, between two bins
    const auto i = std::lower_bound(path.begin(), path.end(), t,
                                    [](const State& s, double when) { return s.t < when; });
    if (i == path.begin()) return path.front().z;
    if (i == path.end()) return path.back().z;
    const State &p = *std::prev(i), &q = *i;
    return p.z + (q.z - p.z) * (t - p.t) / (q.t - p.t);
  };
  const double last = path.back().t;
  const double v0 = (at(t0) - path.front().z) / std::max(t0 - path.front().t, 1e-3);
  const double v1 = (path.back().z - at(t1)) / std::max(last - t1, 1e-3);
  const double m0 = 0.5 * (path.front().t + t0), m1 = 0.5 * (t1 + last);
  const double slope = (v1 - v0) / (m1 - m0);
  const auto drift = [&](double t) { return v0 * t + slope * (0.5 * t * t - m0 * t); };
  Change c;
  c.dz = at(t1) - at(t0) - (drift(t1) - drift(t0));
  // From one bin to the next: a cabin's push comes in over a second, a step over a tenth.
  double shaken = 0.0, shaken_ends = 0.0;
  int n = 0, n_ends = 0;
  for (size_t i = 1; i < accel.size(); ++i) {
    const double d = accel[i] - accel[i - 1];
    shaken += d * d;
    ++n;
    if (path[i].t > t0 && path[i].t < t1) continue;
    shaken_ends += d * d;
    ++n_ends;
  }
  c.jolt = std::sqrt(0.5 * shaken / std::max(n, 1));
  const double jolt_ends = std::sqrt(0.5 * shaken_ends / std::max(n_ends, 1));
  // Against the odometry's height on recorded runs, hand-held walks, elevators and ground robots
  // (ADR-0281). A body shaken by its steps turns under the vertical, and the error is a tenth of
  // that on one that stands or is carried. It grows with the time by what the speed at the ends is
  // off, and with its square by the acceleration.
  constexpr double kShaken = 0.06;  // m/s^2
  constexpr double kRough = 0.3;    // m/s^2
  const auto share = [&](double jolt) {
    return std::clamp(jolt / kShaken, 0.15, 1.0) *
           (rolling_ ? 1.0 + 4.0 * std::max(0.0, jolt - kRough) : 1.0);
  };
  const double blind = t1 - t0;
  c.sigma = std::hypot(0.08, share(jolt_ends) * 0.025 * blind,
                       share(c.jolt) * 0.00085 * blind * blind);
  c.noise = c.sigma;
  c.sigma = std::hypot(c.noise, wander() * std::pow(blind, 2.5));
  return c;
}

}  // namespace strataslam
