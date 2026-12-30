#include "strataslam/floors/ride_heading.hpp"

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>

namespace strataslam {

namespace {
constexpr double kDeg = M_PI / 180.0;
constexpr Timestamp kKeep = 300'000'000'000;  // ns
constexpr Timestamp kGap = 100'000'000;       // ns without a sample: the turn in it is not known
constexpr Timestamp kSlack = 20'000'000;      // ns past the last sample: one record step
constexpr double kRestNeededS = 5.0;
constexpr size_t kPairsNeeded = 5;
constexpr double kPairS = 20.0;  // s between the keyframes whose turns the scale is learned from

double wrap(double a) { return std::remainder(a, 2.0 * M_PI); }

double median(std::vector<double> v) {
  const auto mid = v.begin() + static_cast<std::ptrdiff_t>(v.size() / 2);
  std::nth_element(v.begin(), mid, v.end());
  return *mid;
}
}  // namespace

void RideHeading::gyro(Timestamp stamp, double rate) {
  if (!std::isfinite(rate) || (now_.stamp != 0 && stamp <= now_.stamp)) return;
  if (now_.stamp != 0) {
    const Timestamp dt = stamp - now_.stamp;
    if (dt > kGap) ++now_.gaps;
    now_.angle += rate * static_cast<double>(std::min(dt, kGap)) * 1e-9;
  }
  now_.stamp = stamp;
  constexpr Timestamp kStep = 20'000'000;  // ns
  if (record_.empty() || stamp - record_.back().stamp >= kStep) record_.push_back(now_);
  while (record_.front().stamp < stamp - kKeep) record_.pop_front();
}

std::optional<RideHeading::Turned> RideHeading::turned(Timestamp stamp) const {
  if (record_.empty() || stamp < record_.front().stamp || stamp > now_.stamp + kSlack)
    return std::nullopt;
  const auto next = std::upper_bound(record_.begin(), record_.end(), stamp,
                                     [](Timestamp t, const Turned& r) { return t < r.stamp; });
  const Turned a = *std::prev(next), b = next == record_.end() ? now_ : *next;
  Turned out = b;
  out.stamp = stamp;
  if (b.stamp > a.stamp && stamp < b.stamp)
    out.angle = a.angle + (b.angle - a.angle) * static_cast<double>(stamp - a.stamp) /
                              static_cast<double>(b.stamp - a.stamp);
  return out;
}

void RideHeading::rescale(double k) {
  now_.angle *= k;
  for (auto& r : record_) r.angle *= k;
  for (auto& [stamp, r] : at_) r.angle *= k;
}

void RideHeading::still(Timestamp from, Timestamp to) {
  if (to <= from) return;
  rested_ += static_cast<double>(to - from) * 1e-9;
  if (!rests_.empty() && rests_.back().second == from)
    rests_.back().second = to;
  else
    rests_.emplace_back(from, to);
  while (rests_.front().second < to - kKeep) rests_.pop_front();
}

void RideHeading::mark(Timestamp stamp) {
  const auto t = turned(stamp);
  if (!t) return;
  Turned& m = at_[stamp];
  m = *t;
  m.rested = rested_;
  while (at_.begin()->first < stamp - kMemory) at_.erase(at_.begin());
}

std::optional<double> RideHeading::rest_rate(Timestamp from, Timestamp to) const {
  constexpr Timestamp kSettle = 500'000'000;  // ns: the body still rocks as the wheels stop
  double angle = 0.0, seconds = 0.0;
  for (const auto& [a, b] : rests_) {
    const Timestamp t0 = std::max(a + kSettle, from), t1 = std::min(b - kSettle, to);
    if (t1 <= t0) continue;
    const auto r0 = turned(t0), r1 = turned(t1);
    if (!r0 || !r1 || r0->gaps != r1->gaps) continue;
    angle += r1->angle - r0->angle;
    seconds += static_cast<double>(t1 - t0) * 1e-9;
  }
  if (seconds < kRestNeededS) return std::nullopt;
  return angle / seconds;
}

std::optional<RideHeading::Error> RideHeading::error(const std::vector<std::vector<Heading>>& runs,
                                                     double rest) const {
  struct Pair {
    Timestamp stamp;
    double gyro, moving, missing;  // rad; s; rad: the graph's turn beyond the gyroscope's, whose
                                   // rate at rest is taken out where it rested
  };
  std::vector<Pair> pairs;
  for (const auto& run : runs) {
    size_t i = 0;
    while (i < run.size()) {
      size_t j = i + 1;
      while (j < run.size() && static_cast<double>(run[j].stamp - run[i].stamp) * 1e-9 < kPairS)
        ++j;
      if (j >= run.size()) break;
      const double dt = static_cast<double>(run[j].stamp - run[i].stamp) * 1e-9;
      const auto a = at_.find(run[i].stamp), b = at_.find(run[j].stamp);
      // After a gap in the record it may be another IMU's (a backup's): learned anew.
      if (dt < 1.15 * kPairS && a != at_.end() && b != at_.end() && a->second.gaps == now_.gaps &&
          b->second.gaps == now_.gaps) {
        const double g = b->second.angle - a->second.angle;
        const double rested = b->second.rested - a->second.rested;
        const double missing = wrap(run[j].yaw - run[i].yaw - g + rest * rested);
        pairs.push_back({run[j].stamp, g, std::max(1.0, dt - rested), missing});
      }
      i = j;
    }
  }
  if (pairs.size() < kPairsNeeded) return std::nullopt;
  // missing = scale * gyro - moving rate * seconds in motion, the older pairs weighing less (the
  // gyroscope warms up). A scale of more than 1 % is unlikely, and so is a rate in motion far from
  // the one at rest: a robot that turns the same way all along does not tell the two apart.
  constexpr double kPairSigma = 0.3 * kDeg, kScaleSigma = 0.01, kRateSigma = 0.03 * kDeg;
  constexpr double kFadeS = 600.0;
  Timestamp last = 0;
  for (const Pair& p : pairs) last = std::max(last, p.stamp);
  Eigen::Vector2d x(0.0, rest);
  for (int it = 0; it < 10; ++it) {
    Eigen::Matrix2d H =
        Eigen::Vector2d(1.0 / (kScaleSigma * kScaleSigma), 1.0 / (kRateSigma * kRateSigma))
            .asDiagonal();
    Eigen::Vector2d g(0.0, rest / (kRateSigma * kRateSigma));
    for (const Pair& p : pairs) {
      const Eigen::Vector2d a(p.gyro, -p.moving);
      const double r = std::abs(p.missing - a.dot(x));
      const double w = std::exp(-static_cast<double>(last - p.stamp) * 1e-9 / kFadeS) /
                       std::max(1.0, r / (1.5 * kPairSigma)) / (kPairSigma * kPairSigma);
      H += w * a * a.transpose();
      g += w * p.missing * a;
    }
    x = H.ldlt().solve(g);
  }
  return Error{x(0), x(1), rest};
}

std::optional<double> RideHeading::floors_turn(const std::vector<std::vector<Heading>>& runs,
                                               const std::vector<Heading>& before,
                                               const std::vector<Heading>& after) const {
  constexpr size_t kEnough = 10;                    // on either side
  constexpr Timestamp kRestNear = 120'000'000'000;  // ns before the ride
  if (before.size() < kEnough || after.size() < kEnough) return std::nullopt;
  const auto rate = rest_rate(before.front().stamp - kRestNear, after.back().stamp);
  if (!rate) return std::nullopt;
  const auto err = error(runs, *rate);
  if (!err) return std::nullopt;
  const auto ride = at_.find(before.back().stamp);
  if (ride == at_.end()) return std::nullopt;
  const double rested0 = ride->second.rested;
  std::optional<size_t> gaps;
  // What the scans' headings are off the gyroscope's: a constant on either floor.
  const auto off = [&](const std::vector<Heading>& kfs) -> std::optional<double> {
    std::vector<double> d;
    for (const Heading& k : kfs) {
      const auto it = at_.find(k.stamp);
      if (it == at_.end()) continue;
      if (gaps.value_or(it->second.gaps) != it->second.gaps) return std::nullopt;
      gaps = it->second.gaps;
      const double seconds = static_cast<double>(k.stamp - before.back().stamp) * 1e-9;
      const double rested = it->second.rested - rested0;
      d.push_back(k.yaw - ((1.0 + err->scale) * it->second.angle - err->rest * rested -
                           err->moving * (seconds - rested)));
    }
    if (d.size() < kEnough) return std::nullopt;
    const double d0 = d.front();
    for (double& v : d) v = wrap(v - d0);
    return d0 + median(d);
  };
  const auto a = off(before), b = off(after);
  if (!a || !b) return std::nullopt;
  return wrap(*a - *b);
}

}  // namespace strataslam
