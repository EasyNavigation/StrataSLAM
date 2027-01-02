#include "strataslam/floors/floor_manager.hpp"

#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <utility>

#include "strataslam/sensors/barometer.hpp"
#include "strataslam/sensors/imu_mount.hpp"

namespace strataslam {

namespace {

constexpr double kRideMinSpeed = 0.3;  // m/s pushed: slower is not a cabin moving
constexpr double kBrakeShare = 0.6;    // of the push, braked: the cabin has stopped
/// ns of vertical acceleration kept on a floor: a ride whose push stayed under the departure
/// threshold is found back from its brake (a gentle start: 17 s before it on a recorded ride).
constexpr Timestamp kAzHistory = 60'000'000'000;
/// m/s^2, spread of the vertical acceleration over 1 s that a cabin stays under (0.1-0.4 on
/// recorded rides; the steps of a walk or a stair jolt it by 0.5-4.4).
constexpr double kCabinSpread = 0.45;
/// A climb the odometry measures is as uncertain: stairs measured by the odometry differ by a
/// fifth of a storey (ADR-0073), the simulator's LiDAR odometry measures them 6-8 % short (audit
/// MULTI-06); a level reached by stairs after stairs is known to the sum of them.
constexpr double kOdomClimbRelError = 0.07;
/// m, a height the barometer measures is read within a few tenths of a metre, whatever its length:
/// the doors and the shaft's draught move the pressure as the cabin moves (13 recorded rides
/// 3.9-7.8 m long: 0.01-0.60 m off, RMS 0.24 m). Taken as exact, a ride back down read 0.68 m
/// short of the floor it had left opened a level of its own (ADR-0109).
constexpr double kBaroRideM = 0.3;
/// m/s, the weather's drift of the barometer's height over a transition: 1 m an hour, a pressure
/// change of 0.12 hPa an hour, beyond what a front moves it by.
constexpr double kBaroWeatherMPerS = 1.0 / 3600.0;
double rate(const std::deque<std::pair<Timestamp, double>>& h) {
  if (h.size() < 2) return 0.0;
  const double dt = (h.back().first - h.front().first) * 1e-9;
  return dt > 1e-6 ? (h.back().second - h.front().second) / dt : 0.0;
}
void push(std::deque<std::pair<Timestamp, double>>& h, Timestamp t, double v, double window_s) {
  h.push_back({t, v});
  while (h.size() > 2 && (t - h.front().first) * 1e-9 > window_s) h.pop_front();
}
}  // namespace

FloorManager::FloorManager(const FloorManagerConfig& config) : cfg_(config) {
  levels_.push_back(0.0);
  level_parent_.push_back(-1);
  level_var_.push_back(0.0);
}

/// Trimmed mean (without the 20 % highest and the 20 % lowest) of the vertical acceleration over
/// the last `window_s`: an accelerometer on a ground robot gives impulses (a wheel hitting an edge
/// reads tens of m/s^2 for one sample) that a plain mean would take for an elevator, while a
/// sustained acceleration, which is what an elevator is, and a symmetric oscillation (walking) are
/// not distorted.
double FloorManager::az_mean(Timestamp now, double window_s) const {
  std::vector<double> v;
  for (auto it = az_hist_.rbegin(); it != az_hist_.rend() && (now - it->first) * 1e-9 <= window_s;
       ++it)
    v.push_back(it->second);
  if (v.empty()) return 0.0;
  std::sort(v.begin(), v.end());
  const size_t cut = v.size() / 5;
  double sum = 0;
  for (size_t k = cut; k < v.size() - cut; ++k) sum += v[k];
  return sum / static_cast<double>(v.size() - 2 * cut);
}

/// The spread of the vertical acceleration between `from` and `to`: half its 10-90 % range, the
/// jolts of a gait against the smooth push of a cabin.
double FloorManager::az_spread(Timestamp from, Timestamp to) const {
  std::vector<double> v;
  for (const auto& [t, az] : az_hist_)
    if (t >= from && t <= to) v.push_back(az);
  if (v.size() < 5) return 0.0;
  std::sort(v.begin(), v.end());
  return 0.5 * (v[v.size() * 9 / 10] - v[v.size() / 10]);
}

/// The push of a ride whose brake, from `onset`, gained `v_brake`: back through the history, an
/// acceleration the other way that gained most of that speed, before a cabin's calm. Its start, or
/// nullopt when there is none (a walk jolts the calm, and its 1 s means do not add up to a push).
std::optional<Timestamp> FloorManager::push_before(Timestamp onset, double v_brake) const {
  constexpr double kMatch = 0.6;  // of the brake's speed, gained by the push
  constexpr double kEdge = 0.05;  // m/s^2 along the push: where it starts and ends
  constexpr Timestamp kSecond = 1'000'000'000;
  const double along = v_brake > 0 ? -1.0 : 1.0;  // the push accelerated the other way
  const double ref = acc_.ride_ref;
  double v = 0;
  Timestamp prev = onset, push_end = 0, matched = 0;
  for (auto it = az_hist_.rbegin(); it != az_hist_.rend(); ++it) {
    const Timestamp t = it->first;
    if (t > onset) continue;
    const double a = along * (az_mean_between(t - kSecond, t) - ref);
    v += a * (prev - t) * 1e-9;
    prev = t;
    if (push_end == 0 && a > kEdge) push_end = t;
    if (matched == 0 && v >= kMatch * std::abs(v_brake)) matched = t;
    if (matched != 0 && a < kEdge) {
      if (v > 2.0 * std::abs(v_brake)) return std::nullopt;  // not the same ride's speed
      // The cabin between the push and the brake: calm.
      if (push_end - kSecond > t && az_spread(t, push_end - kSecond) >= kCabinSpread)
        return std::nullopt;
      if (onset - kSecond > push_end && az_spread(push_end, onset - kSecond) >= kCabinSpread)
        return std::nullopt;
      return t - kSecond;
    }
  }
  return std::nullopt;
}

/// The steps of a walk jolted the rig over most of [from, to]: whoever rides a cabin stands in it
/// (ADR-0252). Second by second: over longer windows the push and the brake spread it themselves.
bool FloorManager::walked_through(Timestamp from, Timestamp to) const {
  constexpr Timestamp kSecond = 1'000'000'000;
  int walked = 0, seconds = 0;
  for (Timestamp t = from; t + kSecond <= to; t += kSecond, ++seconds)
    walked += az_spread(t, t + kSecond) >= kCabinSpread;
  return 2 * walked > seconds;
}

/// Where the push that kept the 1 s mean beyond the threshold from `over_since` began: back from
/// there while the 1 s mean still stands clear of the rest level before it, and 1 s before where it
/// stops. The rest level is a low quantile of the 1 s means over the last seconds (a push lasts a
/// second or two of them): zero, or what a ride leaves of the bias, often a tenth or two. A fixed
/// second before the crossing lost the start of a push when the crossing came late (a person still
/// settling in the cabin: half of a 0.6 m/s push, and the brake that followed never matched it);
/// measured from zero, a flat offset read as a push seconds long (ADR-0084).
Timestamp FloorManager::push_onset(Timestamp over_since) const {
  constexpr Timestamp kSecond = 1'000'000'000, kStep = 100'000'000, kMaxBack = 5'000'000'000;
  constexpr double kClear = 0.1;  // m/s^2 over the rest level: still pushing
  const double sign = az_mean_between(over_since - kSecond, over_since) >= 0 ? 1.0 : -1.0;
  const Timestamp first = az_hist_.empty() ? over_since : az_hist_.front().first + kSecond;
  const auto mean_at = [&](Timestamp t) { return sign * az_mean_between(t - kSecond, t); };
  std::vector<double> means;
  for (Timestamp t = over_since; t > over_since - kMaxBack && t >= first; t -= kStep)
    means.push_back(mean_at(t));
  if (means.size() < 10) return over_since - kSecond;
  const auto q = means.begin() + static_cast<std::ptrdiff_t>(means.size() / 4);
  std::nth_element(means.begin(), q, means.end());
  const double rest = std::max(*q, 0.0);
  Timestamp t = over_since;
  while (t - kStep > over_since - kMaxBack && t - kStep >= first &&
         mean_at(t - kStep) > rest + kClear)
    t -= kStep;
  return t - kSecond;
}

/// The trimmed mean of the vertical acceleration between `from` and `to` (0 without samples).
double FloorManager::az_mean_between(Timestamp from, Timestamp to) const {
  std::vector<double> v;
  for (const auto& [t, az] : az_hist_)
    if (t >= from && t <= to) v.push_back(az);
  if (v.empty()) return 0.0;
  std::sort(v.begin(), v.end());
  const size_t cut = v.size() / 5;
  double sum = 0;
  for (size_t k = cut; k < v.size() - cut; ++k) sum += v[k];
  return sum / static_cast<double>(v.size() - 2 * cut);
}

/// The vertical acceleration between `onset` and `end`, (t seconds, az), through a 5-point median:
/// the impulses of the sensor would otherwise be integrated.
std::vector<std::pair<double, double>> FloorManager::filtered_az(Timestamp onset,
                                                                 Timestamp end) const {
  std::vector<std::pair<double, double>> a;
  for (const auto& h : az_hist_) {
    if (h.first >= onset && h.first <= end) a.push_back({h.first * 1e-9, h.second});
  }
  std::vector<double> f(a.size());
  for (size_t i = 0; i < a.size(); ++i) {
    std::vector<double> w;
    for (size_t j = (i >= 2 ? i - 2 : 0); j < std::min(a.size(), i + 3); ++j)
      w.push_back(a[j].second);
    std::sort(w.begin(), w.end());
    f[i] = w[w.size() / 2];
  }
  for (size_t i = 0; i < a.size(); ++i) a[i].second = f[i];
  return a;
}

/// Double integration of the vertical acceleration between `onset` and `end`, with a zero-velocity
/// update at the end (the cabin is at rest again): the residual velocity is spread linearly, which
/// removes most of the effect of an accelerometer bias.
double FloorManager::imu_delta_z(Timestamp onset, Timestamp end) const {
  const auto a = filtered_az(onset, end);
  if (a.size() < 3) return 0.0;
  std::vector<double> v(a.size(), 0.0);
  for (size_t i = 1; i < a.size(); ++i)
    v[i] = v[i - 1] + 0.5 * (a[i].second + a[i - 1].second) * (a[i].first - a[i - 1].first);
  const double T = a.back().first - a.front().first;
  const double v_end = v.back();
  double dz = 0;
  for (size_t i = 1; i < a.size(); ++i) {
    const double vi = v[i] - v_end * (a[i].first - a.front().first) / T;
    const double vp = v[i - 1] - v_end * (a[i - 1].first - a.front().first) / T;
    dz += 0.5 * (vi + vp) * (a[i].first - a[i - 1].first);
  }
  return dz;
}

/// Steps, of a person or of a robot with legs, jolted the rig in the second up to `t`: they take
/// the acceleration up and down several times, and the push of a cabin once (ADR-0263).
bool FloorManager::jolted(Timestamp t) const {
  constexpr Timestamp kSecond = 1'000'000'000;
  constexpr double kUpAndDown = 2.5;  // of its range, what the acceleration covers in all
  double covered = 0, lo = 0, hi = 0, last = 0;
  int n = 0;
  for (auto it = az_hist_.rbegin(); it != az_hist_.rend() && it->first >= t - kSecond; ++it) {
    if (it->first > t) continue;
    covered += n ? std::abs(it->second - last) : 0.0;
    last = it->second;
    lo = n ? std::min(lo, last) : last;
    hi = n++ ? std::max(hi, last) : last;
  }
  return covered > kUpAndDown * (hi - lo) && az_spread(t - kSecond, t) >= kCabinSpread;
}

/// The height of the ride the IMU measures, up to its end or to now: none without a cabin's push or
/// brake in it, clear of steps (a few steps of a robot with legs and a stand of 70 s read -5.5 m;
/// ADR-0263).
double FloorManager::ride_dz(const FloorSample& s) const {
  const double dz = imu_delta_z(acc_.imu_onset, acc_.imu_end ? acc_.imu_end : s.stamp);
  if (acc_.smooth_top >= kRideMinSpeed) return dz;
  if (debug_channel("FLOORS") && std::abs(dz) >= cfg_.elevator_imu_min)
    log_->log(
        LogLevel::Debug,
        strprintf("no ride: %.2f m, push=%.2f brake=%.2f m/s, %.2f at once and clear of steps", dz,
                  acc_.ride_push, acc_.ride_brake, acc_.smooth_top));
  return 0.0;
}

/// How far imu_delta_z may be off for the gaps in the IMU's samples. A cabin accelerates at up to
/// about 1 m/s^2, so a gap in its push or its brake hides up to its length of that; the speed
/// missed is carried for the rest of the ride, half of it taken back by the zero-velocity update:
/// up to speed x time / 2, as three sigma. A gap in a cruise, at rest on both sides and too short
/// for a whole push, hides nothing.
double FloorManager::ride_gap_sigma(Timestamp onset, Timestamp end) const {
  constexpr Timestamp kGap = 300'000'000;          // ns: over the bridge's step (ADR-0169)
  constexpr Timestamp kWholePush = 1'000'000'000;  // ns
  constexpr Timestamp kSide = 500'000'000;         // ns, what is looked at on each side
  constexpr double kPulse = 0.2;                   // m/s^2, as a ride's pulses
  constexpr double kCabinAccel = 1.0;              // m/s^2
  double missed = 0;                               // m/s
  for (size_t i = 1; i < az_hist_.size(); ++i) {
    const Timestamp a = az_hist_[i - 1].first, b = az_hist_[i].first;
    if (b <= onset || a >= end || b - a <= kGap) continue;
    const auto pushes = [&](Timestamp from, Timestamp to) {
      return std::abs(az_mean_between(from, to) - acc_.ride_ref) > kPulse;
    };
    if (b - a >= kWholePush || pushes(a - kSide, a) || pushes(b, b + kSide))
      missed += kCabinAccel * (b - a) * 1e-9;
  }
  return missed * (end - onset) * 1e-9 / 2.0 / 3.0;
}

/// How far imu_delta_z may be off for the noise of the vertical acceleration, a vibration's
/// included: that of its samples one by one, from what each is off the line between its
/// neighbours, which a cabin's pushes hardly are (a motor's hum, whose mean over a frame is none,
/// makes none of it either). White, integrated twice, and half taken back by the zero-velocity
/// update.
double FloorManager::ride_noise_sigma(Timestamp onset, Timestamp end) const {
  std::vector<double> off2, step;
  for (size_t i = 1; i + 1 < az_hist_.size(); ++i) {
    const auto &a = az_hist_[i - 1], &b = az_hist_[i], &c = az_hist_[i + 1];
    if (a.first < onset || c.first > end || c.first <= a.first) continue;
    const double f =
        static_cast<double>(b.first - a.first) / static_cast<double>(c.first - a.first);
    const double off = b.second - (1.0 - f) * a.second - f * c.second;
    off2.push_back(off * off / (1.0 + f * f + (1.0 - f) * (1.0 - f)));
    step.push_back(static_cast<double>(c.first - a.first) * 0.5e-9);
  }
  if (off2.size() < 20) return 0.0;
  const auto median = [](std::vector<double>& v) {
    const auto mid = v.begin() + static_cast<std::ptrdiff_t>(v.size() / 2);
    std::nth_element(v.begin(), mid, v.end());
    return *mid;
  };
  constexpr double kMedianOfSquares = 0.455;  // of a normal of variance 1
  const double density = std::sqrt(median(off2) / kMedianOfSquares * median(step));
  return VerticalNoise::ride_sigma(density, (end - onset) * 1e-9) / 2.0;
}

/// Vertical speed gained from `onset` to `end`: the acceleration integrated once.
double FloorManager::imu_speed_gain(Timestamp onset, Timestamp end) const {
  const auto a = filtered_az(onset, end);
  double v = 0;
  for (size_t i = 1; i < a.size(); ++i)
    v += 0.5 * (a[i].second + a[i - 1].second) * (a[i].first - a[i - 1].first);
  return v;
}

/// The fastest vertical speed the odometry measured from `t` on (its 1 s rate while it tracked),
/// or nullopt when it never tracked then.
std::optional<double> FloorManager::odom_max_vz_since(Timestamp t) const {
  std::optional<double> m;
  for (const auto& h : odom_vz_win_)
    if (h.first >= t) m = std::max(m.value_or(0.0), std::abs(h.second));
  return m;
}

double FloorManager::tolerance() const {
  return cfg_.level_tolerance_factor *
         (cfg_.floor_height_prior ? *cfg_.floor_height_prior : cfg_.min_vertical_change);
}

/// With a prior, a change is a real floor change only if it is close to a whole number of floors:
/// the half-way landing of a U-shaped stair or ramp is not a level.
bool FloorManager::valid_level_change(double dz) const {
  const double a = std::abs(dz);
  if (cfg_.floor_height_prior) {
    const double n = a / *cfg_.floor_height_prior;
    // Several storeys walked at once add up what each is measured short (7 to 20 % by hand): two of
    // 3.92 m read 6.28 m, 1.60 of them (ADR-0239).
    constexpr double kWalkedShort = 0.22;
    const double up = std::ceil(n);
    if (up >= 2.0 && up - n <= kWalkedShort * up) return true;
    return std::round(n) >= 1.0 && std::abs(n - std::round(n)) <= cfg_.level_tolerance_factor;
  }
  return a >= cfg_.min_vertical_change;
}

bool FloorManager::measured_level_change(double dz) const {
  const double first = cfg_.floor_height_prior
                           ? (1.0 - cfg_.level_tolerance_factor) * *cfg_.floor_height_prior
                           : cfg_.min_vertical_change;
  return std::abs(dz) >= first;
}

bool FloorManager::ride_measured(const FloorSample& s, double dz_odom) const {
  // The same tests as close_transition's elevator_baro and elevator_imu.
  const bool have_baro = acc_.had_baro && s.baro_height.has_value() && baro_ref_.has_value();
  if (have_baro) {
    const double dz_baro = *s.baro_height - acc_.baro0;
    return std::abs(dz_baro) >= cfg_.elevator_baro_min &&
           ((acc_.unobserved && acc_.odom_drift != 0.0) ||
            std::abs(dz_odom) < cfg_.elevator_static_ratio * std::abs(dz_baro));
  }
  if (!acc_.unobserved) return false;
  const double dz_imu = ride_dz(s);
  if (climbed_against(s, dz_imu)) return false;
  return std::abs(dz_imu) >= cfg_.elevator_imu_min &&
         std::abs(ride_odometry(dz_odom)) < cfg_.elevator_static_ratio * std::abs(dz_imu);
}

double FloorManager::ride_odometry(double dz_odom) const {
  // What the odometry gained before the IMU took the transition was gained on the floor left, its
  // drift: a camera's 1.8 m of it hid a ride measured at 3.02 m (ADR-0241).
  if (!acc_.ride_alt) return dz_odom;
  const double since = altitude_ - *acc_.ride_alt;
  return std::abs(since) < std::abs(dz_odom) ? since : dz_odom;
}

bool FloorManager::climbed_against(const FloorSample& s, double dz_imu) const {
  // No ride down while the odometry, tracking, climbs a storey, nor up while it descends one: a
  // jolt taken for a push, integrated over the stairs walked after it (-13.7 m on a recorded walk
  // up 5.3 m, ADR-0249).
  const double dz = ride_odometry(altitude_ - acc_.alt0);
  return s.tracking_ok && s.vertical_observed && dz * dz_imu < 0 && measured_level_change(dz);
}

double FloorManager::level_var_between(FloorId a, FloorId b) const {
  // Each level was reached from another by one transition, with its own error: the levels are a
  // tree from level 0, and two levels differ by the transitions on the path between them. What
  // they share, the transitions to their common ancestor, is in both heights and not in their
  // difference.
  std::vector<std::pair<FloorId, double>>
      up;  // a's ancestors, a included, and the variance to each
  double v = 0.0;
  for (FloorId x = a; x >= 0; x = level_parent_[static_cast<size_t>(x)]) {
    up.emplace_back(x, v);
    v += level_var_[static_cast<size_t>(x)];
  }
  double w = 0.0;
  for (FloorId y = b; y >= 0; y = level_parent_[static_cast<size_t>(y)]) {
    for (const auto& [x, vx] : up)
      if (x == y) return vx + w;
    w += level_var_[static_cast<size_t>(y)];
  }
  return v + w;  // not reached: every level descends from level 0
}

bool FloorManager::guess_between(FloorId a, FloorId b) const {
  if (level_guess_.empty()) return false;
  // Parents come before their children: the later of the two goes up until they meet.
  while (a != b) {
    FloorId& late = a > b ? a : b;
    if (level_guess_.count(late)) return true;
    late = level_parent_[static_cast<size_t>(late)];
  }
  return false;
}

bool FloorManager::linked(FloorId a, FloorId b) const {
  const auto root = [&](FloorId f) {
    while (level_parent_[static_cast<size_t>(f)] >= 0) f = level_parent_[static_cast<size_t>(f)];
    return f;
  };
  return root(a) == root(b);
}

/// The level at `altitude`, reached from `from` by a transition known within `sigma` (m, one
/// standard deviation), or a new one. Two levels match within the tolerance, or within twice the
/// arrival's uncertainty against that level when that is larger: the transition's, and the
/// transitions between `from` and that level (level_var_between). A level reached by an
/// IMU-measured ride is only known to a few percent of the ride; a level reached from a level is
/// known against it to the transition alone, however uncertain both are against level 0 (a split
/// level 1 m above a car park's deck 12 m up was the deck again, its 7 % of 12 m counted twice).
/// The nearest level is the arrival's only while the arrival is known well enough to tell it from
/// the levels around it: twice its uncertainty under half the way to each. Otherwise wherever it
/// lands it could as well be the other one, and it is a level of its own (audit MULTI-06: stairs
/// measured 7 % short eight floors up, then a 19 m ride down to floor 1, known within 1 m, arrived
/// 0.5 m over floor 0 and was put on it). Where it lands does not decide: that arrival, half its
/// uncertainty from floor 0, looked surer of it than a shorter one, known better, that lands
/// farther from the floor it did reach.
/// Across a height that is a guess, a storey up where it may have been one down, a level is the
/// arrival's only where the guess puts it: stairs up from there were put on the floor two storeys
/// under them, the guess being wrong by as much (audit K2).
FloorId FloorManager::assign_level(double altitude, double tol_override, FloorId from, double sigma,
                                   double gap_sigma) {
  // Through gaps of the IMU a ride's height is bounded, not measured: any level within the bound,
  // three sigma, is looked at. Not the one it left, which a ride seen as one is not back on.
  const double other = std::hypot(sigma, 1.5 * gap_sigma);
  const auto known = [&](size_t i) {
    const auto f = static_cast<FloorId>(i);
    const double s = f == from ? sigma : other;
    return 2.0 * std::sqrt(s * s + level_var_between(from, f));
  };
  const double tol = tol_override > 0 ? tol_override : tolerance();
  assign_ambiguous_ = assign_guess_ = false;
  assign_rivals_.clear();
  FloorId best = -1;
  double best_d = 1e9;
  for (size_t i = 0; i < levels_.size(); ++i) {
    if (!linked(from, static_cast<FloorId>(i))) continue;
    const double d = std::abs(levels_[i] - altitude);
    if (d < std::max(tol, known(i)) && d < best_d) {
      best_d = d;
      best = static_cast<FloorId>(i);
    }
  }
  if (best >= 0) {
    const double l = levels_[static_cast<size_t>(best)];
    const double u = known(static_cast<size_t>(best));
    if (best != from && best_d >= std::max(tol, 2.0 * other) && guess_between(from, best)) {
      assign_ambiguous_ = assign_guess_ = true;
      assign_best_ = best;
      assign_rivals_ = {from};
    }
    for (size_t j = 0; j < levels_.size(); ++j) {
      if (static_cast<FloorId>(j) == best || assign_guess_ ||
          !linked(from, static_cast<FloorId>(j)))
        continue;
      // The change was measured from the level it left: farther than its uncertainty, not that one.
      if (static_cast<FloorId>(j) == from && std::abs(levels_[j] - altitude) > known(j)) continue;
      if (u >= 0.5 * std::abs(levels_[j] - l)) {
        assign_rivals_.push_back(static_cast<FloorId>(j));
        if (assign_ambiguous_) continue;
        assign_ambiguous_ = true;
        assign_best_ = best;
        log_->log(LogLevel::Warn,
                  strprintf("a floor change arrived at %.2f m, known within %.2f m: level %d or %d "
                            "(%.2f and %.2f m) alike",
                            altitude, 0.5 * u, best, static_cast<FloorId>(j), l, levels_[j]));
      }
    }
    if (!assign_ambiguous_) return best;
  }
  levels_.push_back(altitude);
  level_parent_.push_back(from);
  level_var_.push_back(other * other);
  return static_cast<FloorId>(levels_.size() - 1);
}

void FloorManager::odometry_rebased(double dz) {
  // The odometry's frame moved by dz: so did the floors seen in it.
  for (auto& g : ground_win_) g.second += dz;
  if (ground_floor_) *ground_floor_ += dz;
  if (acc_.ground0) *acc_.ground0 += dz;
  if (acc_.plateau_ground) *acc_.plateau_ground += dz;
  shift_altitude(dz);
}

void FloorManager::odometry_levelled() {
  ground_win_.clear();
  shift_altitude(0.0);
}

void FloorManager::shift_altitude(double dz) {
  altitude_offset_ -= dz;
  acc_.prev_stamp = 0;  // a correction of the height, not motion
  alt_hist_.clear();
  slope_win_.clear();
  climbing_long_ = false;
  climbing_ = false;
  have_last_pos_ = false;
}

void FloorManager::imu_rescaled(double scale) {
  if (scale > 0) {
    const auto rescaled = [&](double az) {
      return scale * (az + az_bias_ + kStandardGravity) - kStandardGravity;
    };
    for (auto& [t, az] : az_hist_) az = rescaled(az);
    acc_.ride_ref = rescaled(acc_.ride_ref);  // what a ride under way is measured from
    last_ride_ref_ = rescaled(last_ride_ref_);
  } else {
    az_hist_.clear();
    az_over_since_ = 0;
  }
  az_bias_ = 0;
}

FloorEvent FloorManager::device_lifted(double dz, Timestamp since) {
  // In a transition open before the lift (stairs, a ride on the way), the lift is taken out of its
  // height too: the device's height is not the floor's.
  // So is a ride of the IMU's that was never pushed as a cabin is: what it felt was this
  // (ADR-0239).
  const bool ride_of_lift = acc_.unobserved && !acc_.had_baro && acc_.ride_push < kRideMinSpeed;
  const bool opened_by_lift =
      state_ == FloorState::InTransition && started_ && (acc_.t0 >= since || ride_of_lift);
  shift_altitude(dz);
  // Its push and brake are the device's, no cabin's: the IMU opens no ride on them, nor on what of
  // them stays in its 1 s means (on a recorded ride, the brake of a rig picked up in a cabin opened
  // a ride, 17 s integrated to -9.2 m and a level).
  az_over_since_ = 0;
  lift_quiet_until_ = last_sample_.stamp + 2'000'000'000;
  altitude_ -= dz;  // now, not at the next sample: the reference is taken from it below
  if (opened_by_lift) return end_on_floor(last_sample_, 0.0);
  return {};
}

void FloorManager::altitude_given_back(double dz) { shift_altitude(-dz); }

double FloorManager::climb_rate() const {
  if (state_ != FloorState::InTransition || acc_.unobserved) return 0.0;
  return rate(alt_hist_);  // last second of tracked altitude
}

FloorEvent FloorManager::end_idle_transition() {
  constexpr double kIdleRate = 0.03;  // m/s: a ramp of 3 % walked at 1 m/s
  constexpr double kFraction = 0.25;  // of a storey
  if (!in_observed_transition() || acc_.had_baro || std::abs(climb_rate()) > kIdleRate) return {};
  const double dz = altitude_ - acc_.alt0;
  if (std::abs(dz) > kFraction * cfg_.floor_height_prior.value_or(2.0 * cfg_.min_vertical_change))
    return {};
  return end_on_floor(last_sample_, dz);
}

bool FloorManager::restore_levels(const std::vector<double>& heights,
                                  const std::vector<FloorId>& parents,
                                  const std::vector<double>& variances,
                                  const std::set<FloorId>& guessed) {
  const size_t n = heights.size();
  if (started_ || n == 0 || parents.size() != n || variances.size() != n || heights[0] != 0.0 ||
      parents[0] != -1)
    return false;
  for (size_t i = 0; i < n; ++i) {
    if (!std::isfinite(heights[i]) || !std::isfinite(variances[i]) || variances[i] < 0.0)
      return false;
    // Each level's parent is an earlier one: a tree from level 0, no cycle. None: unlinked.
    if (i > 0 && (parents[i] < -1 || parents[i] >= static_cast<FloorId>(i))) return false;
  }
  levels_ = heights;
  level_parent_ = parents;
  level_var_ = variances;
  level_guess_ = guessed;
  floor_ = 0;
  return true;
}

void FloorManager::place_on_level(FloorId f) {
  floor_ = f;
  state_ = FloorState::OnFloor;
  if (!started_) return;  // the first sample starts at the level
  const double level = levels_.at(static_cast<size_t>(f));
  altitude_offset_ += level - altitude_;
  altitude_ = level;
  ref_alt_ = plain_ref_ = arrival_alt_ = level;
  arrival_rise_ = 0.0;
  alt_hist_.clear();
  slope_win_.clear();
  climbing_long_ = false;
  climbing_ = false;
}

FloorEvent FloorManager::ride_found(double dz, double sigma) {
  FloorEvent ev;
  if (state_ != FloorState::OnFloor || !started_) return ev;
  const FloorId from = floor_;
  const double target = levels_.at(static_cast<size_t>(from)) + dz;
  const size_t n_levels = levels_.size();
  const FloorId to = assign_level(target, -1.0, from, sigma, 0.0);
  if (to == from) return ev;
  look_near(ev, n_levels, target);
  ev.kind = FloorEvent::Kind::TransitionEnded;
  ev.type = TransitionType::Elevator;
  ev.height_source = HeightSource::Imu;
  ev.from = from;
  ev.to = to;
  ev.delta_z = dz;
  ev.gap_sigma = ev.noise_sigma = sigma;
  ev.continuous_tracking = true;  // as in a ride's cabin
  ev.found_late = true;
  altitude_offset_ += target - altitude_;
  altitude_ = target;
  floor_ = to;
  ref_alt_ = plain_ref_ = arrival_alt_ = altitude_;
  arrival_rise_ = 0.0;
  baro_ref_ = last_sample_.baro_height;
  alt_hist_.clear();
  slope_win_.clear();
  climbing_long_ = false;
  climbing_ = false;
  return ev;
}

FloorId FloorManager::open_new_floor(std::optional<double> measured) {
  // An unobservable change: assume one floor up (the direction is unknowable; the operator or the
  // anchors can correct it), unless an IMU measured roughly how much. The altitude continues from
  // that level, which is known to a storey: an arrival from it that could as well be the level next
  // to it is a level of its own (assign_level). Taken as exact, stairs down
  // from it landed on the floor the session had really been on, and the floor below was drawn on it
  // (re-audit C9, ADR-0167).
  const double step = cfg_.floor_height_prior ? *cfg_.floor_height_prior : cfg_.min_vertical_change;
  const double new_alt = levels_.at(static_cast<size_t>(floor_)) + measured.value_or(step);
  altitude_offset_ += new_alt - altitude_;
  altitude_ = new_alt;
  levels_.push_back(altitude_);
  level_parent_.push_back(floor_);
  level_var_.push_back(step * step);
  if (!measured) level_guess_.insert(static_cast<FloorId>(levels_.size() - 1));
  baro_ref_ = last_sample_.baro_height;
  floor_ = static_cast<FloorId>(levels_.size() - 1);
  state_ = FloorState::OnFloor;
  ref_alt_ = plain_ref_ = arrival_alt_ = altitude_;
  arrival_rise_ = 0.0;
  slope_win_.clear();
  climbing_long_ = false;
  climbing_ = false;
  return floor_;
}

FloorId FloorManager::open_unlinked_floor() {
  if (state_ == FloorState::InTransition) {
    // At the height it left, which the transition measures from: no other level is compared with
    // it.
    levels_.push_back(levels_.at(static_cast<size_t>(floor_)));
    level_parent_.push_back(-1);
    level_var_.push_back(0.0);
    floor_ = static_cast<FloorId>(levels_.size() - 1);
    level_guess_.insert(floor_);
  } else {
    open_new_floor();
    level_parent_.back() = -1;
    level_var_.back() = 0.0;
  }
  return floor_;
}

void FloorManager::forget_unlinked_floor(FloorId f) {
  if (static_cast<size_t>(floor_) + 1 != levels_.size() || level_parent_.back() != -1 ||
      floor_ <= f)
    return;
  levels_.pop_back();
  level_parent_.pop_back();
  level_var_.pop_back();
  level_guess_.erase(floor_);
  floor_ = f;
}

double FloorManager::median_slope() const {
  // Slope over windows of `slope_window_m` of horizontal run; median of windows that change height.
  const auto& p = acc_.profile;
  std::vector<double> slopes;
  size_t j = 0;
  for (size_t i = 0; i < p.size(); ++i) {
    while (j < p.size() && p[j].first - p[i].first < cfg_.slope_window_m) ++j;
    if (j >= p.size()) break;
    const double dz = p[j].second - p[i].second, dh = p[j].first - p[i].first;
    if (std::abs(dz) > 0.05 && dh > 0.1) slopes.push_back(std::abs(dz) / dh);
  }
  if (slopes.empty()) return 0.0;
  std::sort(slopes.begin(), slopes.end());
  return slopes[slopes.size() / 2];
}

/// For a level just opened at `target` (there were `n_levels`): the existing ones it could be, for
/// the pipeline to ask the place.
void FloorManager::look_near(FloorEvent& ev, size_t n_levels, double target) {
  // A new level: is an existing one nearer than a whole level's change? Two identical floors
  // stacked are a storey apart and never this near; a level reached again by other stairs is
  // (ADR-0073).
  near_level_ = -1;
  ev.level_ambiguous = levels_.size() > n_levels && assign_ambiguous_;
  if (levels_.size() > n_levels && !ev.level_ambiguous) {
    const double band =
        cfg_.floor_height_prior ? 0.5 * *cfg_.floor_height_prior : cfg_.min_vertical_change;
    double best = band;
    for (size_t i = 0; i < n_levels; ++i)
      if (linked(floor_, static_cast<FloorId>(i)) && std::abs(levels_[i] - target) < best) {
        best = std::abs(levels_[i] - target);
        ev.near_level = static_cast<FloorId>(i);
      }
    near_level_ = ev.near_level;
  }
  if (ev.level_ambiguous) {
    // Two floors built alike are a storey apart at least: levels surely nearer than that are two
    // places, and the one it is on can be seen (ADR-0236).
    constexpr double kStorey = 2.2;  // m
    const double l = levels_[static_cast<size_t>(assign_best_)];
    if (assign_guess_ || std::all_of(assign_rivals_.begin(), assign_rivals_.end(), [&](FloorId r) {
          return std::abs(levels_[static_cast<size_t>(r)] - l) +
                     2.0 * std::sqrt(level_var_between(assign_best_, r)) <
                 kStorey;
        })) {
      near_level_ = ev.near_level = assign_best_;
      ev.rivals = assign_rivals_;
    }
  }
}

FloorEvent FloorManager::close_transition(const FloorSample& s, bool plateau) {
  FloorEvent ev;
  const double dz_odom = altitude_ - acc_.alt0;
  const bool have_baro = acc_.had_baro && s.baro_height.has_value() && baro_ref_.has_value();
  const double dz_baro = have_baro ? (*s.baro_height - acc_.baro0) : 0.0;
  // Opened by the barometer while the odometry stayed put, then the odometry's height disagreed
  // with it and was taken out as drift (decide_transition): the odometry measured nothing of this
  // change, a ride it did not move in. Taken out, its height equals the barometer's and no longer
  // tells a ride: a LiDAR without an IMU's gravity drifted 25-83 m over the 121 s its rides stayed
  // open, the rides closed as stairs with the odometry tracking on, and their floors were mapped at
  // the odometry's height.
  const bool odom_drifted = acc_.unobserved && acc_.odom_drift != 0.0;
  const bool elevator_baro =
      have_baro && std::abs(dz_baro) >= cfg_.elevator_baro_min &&
      (odom_drifted || std::abs(dz_odom) < cfg_.elevator_static_ratio * std::abs(dz_baro));
  // Without a barometer: the IMU's double-integrated vertical motion, with the odometry static.
  const double dz_imu = acc_.unobserved && !have_baro ? ride_dz(s) : 0.0;
  const bool elevator_imu = acc_.unobserved && !have_baro && ride_measured(s, dz_odom);
  const bool elevator = elevator_baro || elevator_imu;
  if (debug_channel("FLOORS"))
    log_->log(LogLevel::Debug, strprintf("close: dz_odom=%.3f dz_baro=%.3f dz_imu=%.3f "
                                         "unobserved=%d alt0=%.3f alt=%.3f onset_to_now=%.1fs",
                                         dz_odom, dz_baro, dz_imu, acc_.unobserved, acc_.alt0,
                                         altitude_, (s.stamp - acc_.imu_onset) * 1e-9));
  const FloorId from = floor_;
  double dz = dz_odom;
  TransitionType type = TransitionType::Unknown;
  if (elevator) {
    type = TransitionType::Elevator;
    dz = elevator_baro ? dz_baro : dz_imu;
    ev.height_source = elevator_baro ? HeightSource::Barometer : HeightSource::Imu;
    if (elevator_imu) {
      last_ride_end_ = acc_.imu_end ? acc_.imu_end : s.stamp;
      last_ride_ref_ = acc_.ride_ref;
      ev.gap_sigma = ride_gap_sigma(acc_.imu_onset, last_ride_end_);
      // Under what any ride's height is taken as known to, it says nothing new.
      constexpr double kRideKnownM = 0.2;
      if (const double noise = ride_noise_sigma(acc_.imu_onset, last_ride_end_);
          noise > kRideKnownM) {
        ev.noise_sigma = noise;
        ev.gap_sigma = std::hypot(ev.gap_sigma, noise);
      }
    }
    // Odometry did not follow: shift the altitude so that it continues from the measured height.
    altitude_offset_ += dz - dz_odom;
    altitude_ += dz - dz_odom;
    ev.needs_frontend_reset = true;
    // The frontend's z moved by the odometry's height, its drift included: it is raised (or
    // lowered) to the height measured.
    ev.reset_dz = dz - dz_odom - acc_.odom_drift;
    ev.continuous_tracking = true;  // x, y and yaw stay continuous inside the cabin
    settle_until_ = s.stamp + static_cast<Timestamp>(30.0e9);
  } else if (cfg_.aerial_platform ||
             acc_.s_h < cfg_.aerial_max_horizontal * std::max(std::abs(dz_odom), 0.1)) {
    type = TransitionType::Aerial;
    ev.continuous_tracking = true;
  } else {
    const double slope = median_slope();
    type = slope < std::tan(cfg_.ramp_max_slope_deg * M_PI / 180.0) ? TransitionType::Ramp
                                                                    : TransitionType::Stairs;
    ev.continuous_tracking = true;
  }
  // A forced close (the odometry never calmed down) whose height is not a whole number of floors is
  // terrain, not a floor: stay on this floor instead of opening a level at an arbitrary altitude.
  // A plateau is a level whatever its height; two levels closer than the plateau change are one.
  // The level is placed by what the transition measured, from the level it left: not at the
  // absolute altitude, which carries the odometry's vertical drift accumulated while walking on the
  // floor before (S03, seed 7014: 0.34 m of it made the second floor 3.33 m high for a 2.99 m
  // climb; audit AUD-007).
  const double target = levels_.at(static_cast<size_t>(from)) + dz;
  // A ride the IMU measured double-integrates the accelerometer: within about 5 % of its height on
  // recorded rides (0.5-8 %). A ride of 14.75 m up, then 15.43 m walked down the stairs to where it
  // had started: 0.68 m off, over the 0.6 m tolerance, it opened a third level instead of coming
  // back to the first.
  double sigma = 0.0;  // the transition's own: the level it left is known against the others apart
  if (elevator_imu) sigma = std::hypot(sigma, kImuRideRelError * dz);
  if (elevator_baro) sigma = std::hypot(sigma, kBaroRideM);
  if (!elevator) sigma = std::hypot(sigma, kOdomClimbRelError * dz);
  const size_t n_levels = levels_.size();
  // Out of a known level's tolerance, a climb walked may still have arrived at it (ADR-0239, 0240):
  double arrival = target;
  const auto near = [&](double at, double tol) {
    auto l = levels_.begin();
    while (l != levels_.end() &&
           (std::abs(*l - at) >= tol || !linked(from, static_cast<FloorId>(l - levels_.begin()))))
      ++l;
    return l;
  };
  if (!elevator && near(target, tolerance()) == levels_.end()) {
    // - What the odometry gained on the floor it left, taken for drift, was the foot of the climb:
    //   a ramp in two parts, the first of 0.7 m.
    const double band =
        cfg_.floor_height_prior ? 0.5 * *cfg_.floor_height_prior : cfg_.min_vertical_change;
    //   Or what it goes down from a part of the floor over its level, back to that level: no floor
    //   change (ADR-0267).
    const double whole_way =
        levels_.at(static_cast<size_t>(from)) + arrival_rise_ + altitude_ - arrival_alt_;
    if (const auto l = near(whole_way, tolerance());
        l != levels_.end() && std::abs(*l - target) < band &&
        (l - levels_.begin() != from || arrival_rise_ != 0.0))
      arrival = *l;
    // - A climb measures short (7 to 20 % by hand), and with the storey's height known the level it
    //   reached is that many storeys away.
    if (cfg_.floor_height_prior && !plateau && valid_level_change(dz)) {
      constexpr double kThere = 0.25;  // storeys
      const double h = *cfg_.floor_height_prior;
      const double whole = levels_.at(static_cast<size_t>(from)) + std::round(dz / h) * h;
      if (const auto l = near(whole, kThere * h); l != levels_.end()) arrival = *l;
    }
  }
  const FloorId to = (elevator || valid_level_change(dz) || plateau)
                         ? assign_level(arrival, plateau ? 0.5 * cfg_.plateau_min_change : -1.0,
                                        from, sigma, ev.gap_sigma)
                         : from;
  look_near(ev, n_levels, target);
  ev.kind = FloorEvent::Kind::TransitionEnded;
  ev.type = type;
  ev.from = from;
  ev.to = to;
  ev.delta_z = dz;
  floor_ = to;
  state_ = FloorState::OnFloor;
  ref_alt_ = plain_ref_ = altitude_;
  if (to != from || arrival_rise_ == 0.0) {
    arrival_alt_ = altitude_;
    arrival_rise_ = 0.0;
  }
  slope_win_.clear();
  climbing_long_ = false;  // the altitude may have been re-based: the old climb says nothing now
  climbing_ = false;
  baro_ref_ = s.baro_height;
  // On the floor it left, by a height the odometry lost on the way (decide_transition).
  if (to == from && !elevator && !have_baro && std::abs(acc_.jumped) >= cfg_.depart_dz) {
    ev.type = TransitionType::Unknown;
    ev.height_lost = true;
    ev.height_lost_at = acc_.last_jump;
  }
  return ev;
}

/// Whether the rig in a confined space is on a narrow stair and not in a cabin: with no
/// ride felt it has gone further than a cabin is deep, and its height with it as steep as a stair.
/// That height is the body's, from where the space began (ADR-0258, ADR-0264).
bool FloorManager::climbs_confined(const FloorSample& s) {
  constexpr double kCabinDepth = 2.0;  // m
  constexpr double kStair = 0.25;      // m/m, its landings included: over a ramp's or a drift's
  if (cfg_.aerial_platform || !s.tracking_ok) return false;
  if (s.vertical_observed) {
    confined_ = Confined();
    return false;
  }
  // What the odometry does unseen (the scans stop for a while) was not walked: from there anew, at
  // the height held.
  constexpr Timestamp kGap = 1'000'000'000;
  const bool gap = last_tracked_ != 0 && s.stamp - last_tracked_ > kGap;
  if (gap) altitude_offset_ = altitude_ - s.position.z();
  if (gap || !confined_.from) {
    confined_.from = s.position;
    confined_.climb = false;
    confined_.alt_hist.clear();
  }
  const double altitude = s.position.z() + altitude_offset_;
  push(confined_.alt_hist, s.stamp, altitude, 1.0);
  confined_.ride |= in_unobserved_transition();
  if (confined_.ride) return false;
  if (confined_.climb) return true;
  const double gone = (s.position - *confined_.from).head<2>().norm();
  confined_.climb = gone > kCabinDepth && std::abs(altitude - altitude_) > kStair * gone;
  if (confined_.climb) {
    vertical_hidden_ = false;
    alt_hist_ = confined_.alt_hist;  // climbed step by step, not at once
  }
  return confined_.climb;
}

FloorEvent FloorManager::update(const FloorSample& sample) {
  FloorSample s = sample;
  if (climbs_confined(s)) s.vertical_observed = true;
  last_sample_ = s;
  ingest_height_sensors(s);
  const Motion m = update_odometry(s);
  if (state_ == FloorState::OnFloor || state_ == FloorState::Lost) return update_on_floor(s, m);
  return update_in_transition(s, m);
}

/// First sample, IMU vertical acceleration and barometer histories (they work without odometry).
void FloorManager::ingest_height_sensors(const FloorSample& s) {
  if (!started_) {
    started_ = true;
    // Floor 0 is altitude 0; the run starts on its floor's level (level 0 but on a loaded map).
    const double start = levels_.at(static_cast<size_t>(floor_));
    altitude_offset_ = s.tracking_ok ? start - s.position.z() : start;
    ref_alt_ = plain_ref_ = arrival_alt_ = start;
    arrival_rise_ = 0.0;
    levels_[0] = 0.0;
  }
  if (s.ground_z) {
    ground_win_.push_back({s.stamp, *s.ground_z});
    while (s.stamp - ground_win_.front().first > 2'000'000'000) ground_win_.pop_front();
  }
  if (state_ == FloorState::OnFloor)
    if (const auto g = ground_now()) ground_floor_ = g;
  if (s.imu_vertical_accel) {
    az_hist_.push_back({s.stamp, *s.imu_vertical_accel - az_bias_});
    // 12 s, or from the onset of a ride the IMU is measuring: a ride is decided once the height has
    // been calm for a while after it, often more than 12 s after it started (13 s on a recorded
    // ride).
    const Timestamp keep_from = state_ == FloorState::InTransition && acc_.unobserved
                                    ? std::min(acc_.imu_onset, s.stamp - kAzHistory)
                                    : s.stamp - kAzHistory;
    while (az_hist_.size() > 2 && az_hist_.front().first < keep_from) az_hist_.pop_front();
  }
  if (s.baro_height) {
    // None after a floor change it did not measure: silent then, and back with the height of the
    // floor left for a reference, it measured the change again, another ride (audit FUS-04).
    if (!baro_ref_) baro_ref_ = s.baro_height;
    push(baro_hist_, s.stamp, *s.baro_height, 1.5);
  }
}

/// The gentlest climb told from drift by the IMU's tilt, m/m (ADR-0235).
constexpr double kGentleSlope = 0.012;

/// Odometry-dependent quantities: altitude, vertical speed, horizontal run and the climbing flags.
FloorManager::Motion FloorManager::update_odometry(const FloorSample& s) {
  // Only refreshed while the odometry is valid; the barometer and the IMU keep working when it is
  // not (an elevator door closing is where visual tracking breaks).
  Motion m;
  if (!s.tracking_ok) {
    if (lost_since_ == 0) lost_since_ = s.stamp;
    if (state_ != FloorState::Lost && (s.stamp - lost_since_) * 1e-9 > cfg_.tracking_loss_timeout)
      m.lost_event = true;
  } else {
    lost_since_ = 0;
    last_tracked_ = s.stamp;
    // In a confined space the odometry tracks the cabin, which climbs with the body: its altitude
    // is held there (no climb, no departure by height; the IMU measures the ride), and out of it
    // the odometry's z takes over from the held altitude, whatever it did in the cabin.
    if (!s.vertical_observed) {
      vertical_hidden_ = true;
    } else {
      if (vertical_hidden_) altitude_offset_ = altitude_ - s.position.z();
      vertical_hidden_ = false;
      altitude_ = s.position.z() + altitude_offset_;
    }
    push(alt_hist_, s.stamp, altitude_, 1.0);
    m.vz = rate(alt_hist_);
    push(odom_vz_win_, s.stamp, m.vz, 6.0);
    m.dh = have_last_pos_ ? (Eigen::Vector2d(s.position.x(), s.position.y()) -
                             Eigen::Vector2d(last_pos_.x(), last_pos_.y()))
                                .norm()
                          : 0.0;
    last_pos_ = s.position;
    have_last_pos_ = true;
    // A gentle ramp climbs slower than calm_vz: while moving, judge the climb per metre travelled
    // too.
    if (s.vertical_observed) open_run_ += m.dh;
    push(open_win_, s.stamp, open_run_, 3.0);
    // The slope is judged on the path, a point every 5 cm of it, and the windows count the time
    // walked between them. A stop adds no point, and what the last metres said holds through it: a
    // robot that stops now and then on a ramp emptied them, and the floor's reference followed it
    // up (ADR-0228). Nor does a slow walk look like a stop, as it did judged by the second (5 cm/s,
    // ADR-0235), and the odometry's jitter adds no run.
    constexpr double kPathStep = 0.05;
    constexpr Timestamp kStandingWindow = 1'000'000'000;
    const Eigen::Vector2d here = s.position.head<2>();
    if (slope_win_.empty()) {
      path_pos_ = here;
      slope_win_.emplace_back(walked_ns_, hrun_, altitude_, imu_climb_, wall_climb_, wall_run_,
                              wall_drift_);
    }
    if (s.imu_tilt) {
      tilt_sum_ += *s.imu_tilt;
      ++tilt_n_;
      tilt_now_ = (*s.imu_tilt - tilt_ref_).norm();
    }
    if (last_walk_ == 0) last_walk_ = s.stamp;
    if (const double step = (here - path_pos_).norm(); step >= kPathStep) {
      hrun_ += step;
      if (tilt_n_ > 0) {
        // The tilt on a floor is the mean of the last metres walked on one: the IMU's own, the
        // base's. What it changes by along the way is the slope.
        constexpr double kTiltMemory = 30.0;  // m
        const Eigen::Vector2d tilt = tilt_sum_ / tilt_n_;
        const Eigen::Vector2d way = Eigen::Rotation2Dd(-s.heading) * ((here - path_pos_) / step);
        if (state_ == FloorState::OnFloor && !climbing_ && !climbing_long_ && !gentle_) {
          tilt_run_ = std::min(tilt_run_ + step, kTiltMemory);
          tilt_ref_ += std::min(1.0, step / tilt_run_) * (tilt - tilt_ref_);
        }
        imu_climb_ += (tilt - tilt_ref_).dot(way) * step;
        tilt_sum_.setZero();
        tilt_n_ = 0;
      }
      if (s.wall_slope) {
        wall_climb_ += *s.wall_slope * step;
        wall_run_ += step;
      }
      path_pos_ = here;
      walked_ns_ += std::min(s.stamp - last_walk_, kStandingWindow);
      last_walk_ = s.stamp;
      slope_win_.emplace_back(walked_ns_, hrun_, altitude_, imu_climb_, wall_climb_, wall_run_,
                              wall_drift_);
    }
    standing_ = s.stamp - last_walk_ >= kStandingWindow;
    // A slow walk fills a window's run late: the history holds the run of the longest one whatever
    // the time it took, and a window with too little run reaches back for it (ADR-0162).
    constexpr double kDriftRun = 10.0;  // m, what a hand-held rig's walls are asked for below
    const double lookback = cfg_.handheld_platform ? kDriftRun + 1.0 : 6.0;
    while (slope_win_.size() > 2 &&
           (walked_ns_ - std::get<0>(slope_win_.front())) * 1e-9 > cfg_.slope_long_window_s &&
           hrun_ - std::get<1>(slope_win_[1]) >= lookback)
      slope_win_.pop_front();
    // Where a window of `window_s` starts: its oldest sample, or, without `min_run` in it, as far
    // back as that run takes. At 0.25-0.4 m/s up a ramp the windows of 2 s and 8 s never held their
    // 1 m and 3 m, so the climb was never one, and the floor reference, which follows drift with a
    // 5 s time constant, took the ramp in (re-audit C7, MULTI-02): one floor for two.
    const double run_now = std::get<1>(slope_win_.back()), alt_now = std::get<2>(slope_win_.back());
    auto window_start = [&](double window_s, double min_run) {
      auto it = slope_win_.begin();
      while (it + 1 != slope_win_.end() && (walked_ns_ - std::get<0>(*it)) * 1e-9 > window_s) ++it;
      while (it != slope_win_.begin() && run_now - std::get<1>(*it) < min_run) --it;
      return it;
    };
    // Short window: is it climbing now. Long window: is it still in the same climb (the odometry z
    // is noisy, a gentle ramp flickers the short one).
    // Fitted to every point of the window: its two ends alone carry their own noise, 1 cm of it
    // as much as a ramp of 1.5 % climbs in a metre (ADR-0235).
    auto fit = [&](double window_s, double min_run, auto height) {
      const auto it = window_start(window_s, min_run);
      if (run_now - std::get<1>(*it) < min_run) return 0.0;
      double n = 0, mx = 0, mz = 0, xx = 0, xz = 0;
      for (auto k = it; k != slope_win_.end(); ++k, ++n) mx += std::get<1>(*k), mz += height(*k);
      mx /= n, mz /= n;
      for (auto k = it; k != slope_win_.end(); ++k) {
        const double dx = std::get<1>(*k) - mx;
        xx += dx * dx, xz += dx * (height(*k) - mz);
      }
      return xx > 0 ? xz / xx : 0.0;
    };
    const auto odom = [](const auto& p) { return std::get<2>(p); };
    const auto imu = [](const auto& p) { return std::get<3>(p); };
    auto slope_over = [&](double window_s, double min_run, double slope) {
      return std::abs(fit(window_s, min_run, odom)) > slope;
    };
    const double e = s.attitude_slope_error;
    climbing_ = slope_over(cfg_.calm_slope_window_s, 1.0, cfg_.calm_slope + e);
    climbing_long_ = slope_over(cfg_.slope_long_window_s, 3.0, cfg_.calm_slope_long + e) &&
                     slope_over(cfg_.calm_slope_window_s, 1.0, cfg_.calm_slope_long * 0.5 + e);
    // Gentler than that, the odometry's drift climbs as a ramp does, its attitude with it (a level
    // corridor at 3.3 %, on a Summit XL). The IMU's tilt does not: on the flat it stays within 0.4
    // % over 5 m. Where the two say the same, it is a ramp (ADR-0235). Begun, it goes on through
    // the noise of the two until the last metres are level.
    constexpr double kGentleRun = 5.0, kGentleEndRun = 2.0;  // m
    constexpr double kTiltKnown = 10.0;                      // m walked on the floor
    if (s.imu_tilt && tilt_run_ >= kTiltKnown) {
      const double z = fit(0.0, kGentleRun, odom), tilt = fit(0.0, kGentleRun, imu);
      const double end = std::copysign(1.0, z) * fit(0.0, kGentleEndRun, imu);
      const double ends = std::copysign(1.0, z) * fit(0.0, kGentleEndRun, odom);
      const double k = gentle_ ? 0.5 : 1.0;
      gentle_ = std::abs(z) > k * kGentleSlope && tilt * z > 0 &&
                std::abs(tilt - z) < 0.5 / k * std::abs(z) && end + ends > k * kGentleSlope;
    } else {
      gentle_ = false;
    }
    // A hand-held rig's odometry climbs 2 to 6 cm a metre on a level floor, as a gentle ramp does,
    // and its tilt is the hand's. The floor against its walls tells the two apart (ADR-0248). Not
    // on stairs, whose treads are level: they are steeper. What the odometry climbs there and the
    // walls do not is its drift, and is taken out of the height as it is walked: over a corridor
    // walked with a transition open (the bearer's push, taken for a cabin's) it closed as a ramp.
    // The veto asks for 4 m of the way, and undoes itself; the drift is taken out over 10: off by 2
    // to 5 cm a metre over a few of them (a cabin's doors, a ramp's end), the walls took 0.2 to 0.6
    // m out of a real ramp of 4.6 m.
    constexpr double kWallsRun = 4.0, kLevelByWalls = 0.012, kNoStairs = 0.12;  // m, m/m
    level_by_walls_ = false;
    if (s.wall_slope) {
      const auto raw = [](const auto& p) { return std::get<2>(p) + std::get<6>(p); };
      // How much more a metre the odometry climbs than the floor, if the walls say it is level.
      const auto drift_over = [&](double min_run) -> std::optional<double> {
        const auto it = window_start(0.0, min_run);
        const double way = run_now - std::get<1>(*it);
        const double z = fit(0.0, min_run, raw);
        if (way < min_run || wall_run_ - std::get<5>(*it) <= 0.8 * way || std::abs(z) >= kNoStairs)
          return std::nullopt;
        const double w = (wall_climb_ - std::get<4>(*it)) / way;
        if (std::abs(w) >= std::max(kLevelByWalls, 0.35 * std::abs(z))) return std::nullopt;
        return z - w;
      };
      if (std::abs(fit(cfg_.calm_slope_window_s, 1.0, raw)) < kNoStairs && drift_over(kWallsRun)) {
        level_by_walls_ = true;
        if (const auto d = drift_over(kDriftRun)) {
          const double drift = *d * (hrun_ - wall_seen_);
          wall_drift_ += drift;
          altitude_offset_ -= drift;
          altitude_ -= drift;
        }
      }
    }
    wall_seen_ = hrun_;
    if (level_by_walls_) climbing_ = climbing_long_ = false;
    // Under kSureSlope it is the ground outdoors as often as a ramp (a pavement up 1 m in 80 m,
    // before a building's ramp): the floor's reference follows it as it follows drift, and it is a
    // floor change once it has climbed a storey in one go, or while such a one is open.
    constexpr double kSureSlope = 0.02;
    constexpr double kGentleGap = 3.0;  // m not seen climbing, of a climb that goes on
    if (gentle_) {
      if (gentle_seen_ < 0) {
        const auto it = window_start(0.0, kGentleRun);
        gentle_from_ = std::get<2>(*it);
        gentle_run_ = std::get<1>(*it);
      }
      gentle_seen_ = hrun_;
    } else if (hrun_ - gentle_seen_ > kGentleGap) {
      gentle_seen_ = -1;
    }
    const bool sure = gentle_ && std::abs(fit(0.0, kGentleRun, odom)) >= kSureSlope;
    // The reference as it would be had the IMU said nothing: where a steep ramp after a gentle
    // slope counts from.
    if (!climbing_ && !climbing_long_) {
      const double dt = plain_stamp_ ? std::clamp((s.stamp - plain_stamp_) * 1e-9, 0.0, 5.0) : 0.1;
      plain_ref_ += (1.0 - std::exp(-dt / 5.0)) * (altitude_ - plain_ref_);
    }
    plain_stamp_ = s.stamp;
    // From where the odometry alone would have opened it, if it is by then half as steep again as
    // the way to it: not that same slope, seen late.
    constexpr double kSteepRun = 3.0, kSteeper = 1.5;  // m, ratio
    if (state_ == FloorState::InTransition && acc_.by_tilt &&
        std::abs(altitude_ - plain_ref_) > cfg_.depart_dz) {
      const auto it = window_start(0.0, kSteepRun);
      const double before = std::get<1>(*it) - gentle_run_;
      if (before >= kGentleRun &&
          std::abs(fit(0.0, kSteepRun, odom)) >
              kSteeper * std::abs(std::get<2>(*it) - gentle_from_) / before) {
        acc_.by_tilt = false;
        acc_.alt0 = plain_ref_;
      }
    }
    climbing_long_ =
        climbing_long_ || sure || (gentle_ && state_ == FloorState::InTransition && acc_.gentle);
    {
      const auto it = window_start(cfg_.slope_long_window_s, 3.0);
      const double run = run_now - std::get<1>(*it);
      calm_long_ = run >= 3.0 &&
                   std::abs(alt_now - std::get<2>(*it)) <= cfg_.calm_slope_long * run &&
                   !climbing_long_;
    }
    const double run = hrun_ - std::get<1>(slope_win_.front());
    if (debug_channel("ALT") && ++alt_dbg_ % debug_channel("ALT") == 0) {
      // slope measured over the window against the one the tilt of the robot implies along its
      // heading
      double meas = 0, expect = 0;
      if (run > 1.0 && s.up_axis && !slope_win_.empty()) {
        meas = (altitude_ - std::get<2>(slope_win_.front())) / run;
        const Eigen::Vector2d d = (s.position - last_pos_dbg_).head<2>();
        if (d.norm() > 1e-6 && std::abs((*s.up_axis).z()) > 0.5)
          expect = -((*s.up_axis).head<2>().dot(d / d.norm())) / (*s.up_axis).z();
      }
      log_->log(
          LogLevel::Debug,
          strprintf("alt t=%.1f z=%.2f vz=%.3f run=%.2f climbing=%d state=%d meas=%.3f tilt=%.3f "
                    "ref=%.2f plain=%.2f gentle=%d by_tilt=%d alt0=%.2f walls=%.2f/%.1f level=%d "
                    "drift=%.2f raw=%.2f seen=%d",
                    (s.stamp - 1000000000000LL) * 1e-9, altitude_, m.vz, run,
                    climbing_ | (climbing_long_ << 1), int(state_), meas, expect, ref_alt_,
                    plain_ref_, int(gentle_), int(acc_.by_tilt), acc_.alt0, wall_climb_, wall_run_,
                    int(level_by_walls_), wall_drift_, s.position.z(), int(s.vertical_observed)));
    }
    last_pos_dbg_ = s.position;
  }
  return m;
}

/// On a floor: detects a departure (odometry, barometer or IMU) and tracks the slow drift of the
/// floor reference otherwise.
FloorEvent FloorManager::update_on_floor(const FloorSample& s, const Motion& m) {
  FloorEvent ev;
  state_ = FloorState::OnFloor;
  bool odom_departure = s.tracking_ok && std::abs(altitude_ - ref_alt_) > cfg_.depart_dz;
  constexpr double kGentleStorey = 2.2;  // m: what a climb under kSureSlope has to make
  const bool gentle_departure = !odom_departure && s.tracking_ok && gentle_ &&
                                std::abs(altitude_ - gentle_from_) > kGentleStorey;
  if (gentle_departure) {
    odom_departure = true;
    ref_alt_ = gentle_from_;
  }
  const bool baro_departure =
      baro_ref_ && s.baro_height && std::abs(*s.baro_height - *baro_ref_) > cfg_.baro_depart;
  // A sustained 1 s mean of vertical acceleration (walking bobs average out) while the odometry
  // sees no vertical motion: an elevator accelerating. Also while the odometry is lost, however
  // long: the cabin door closing is where tracking breaks, and the ride often starts after
  // tracking_loss_timeout (an earlier `!lost_event` here switched the IMU off from then on: S11
  // lost its third floor that way). The odometry's altitude only counts while it tracks: lost, it
  // stays where it was, and closing doors often make it jump first (on a recorded ride, 0.2 m,
  // under depart_dz, kept the IMU from opening the 3.3 m ride that followed).
  // Nor does it standing still: what the last steps gained is no climb under way, and the reference
  // waits for the walk to go on (0.17 m at a cabin's doors hid a 12.7 m ride, ADR-0240).
  bool imu_departure = false;
  Timestamp imu_onset = 0;
  if (s.imu_vertical_accel && s.stamp >= lift_quiet_until_ && (!s.tracking_ok || base_still(s)) &&
      (!s.tracking_ok || (std::abs(m.vz) < 0.1 &&
                          (standing_ || std::abs(altitude_ - ref_alt_) < 0.5 * cfg_.depart_dz)))) {
    if (std::abs(az_mean(s.stamp, 1.0)) > cfg_.imu_depart_accel) {
      if (az_over_since_ == 0) az_over_since_ = s.stamp;
      if ((s.stamp - az_over_since_) * 1e-9 >= cfg_.imu_depart_s) {
        imu_departure = true;
        imu_onset = push_onset(az_over_since_);
      }
    } else {
      az_over_since_ = 0;
    }
  } else {
    az_over_since_ = 0;
  }
  if (odom_departure || baro_departure || imu_departure) {
    if (debug_channel("FLOORS"))
      log_->log(LogLevel::Debug,
                strprintf("depart: t=%.1f odom=%d baro=%d imu=%d alt=%.2f ref=%.2f vz=%.3f "
                          "climbing=%d az1s=%.3f since_settle_start=%.1fs",
                          (s.stamp - 1000000000000LL) * 1e-9, odom_departure, baro_departure,
                          imu_departure, altitude_, ref_alt_, m.vz, climbing_,
                          s.imu_vertical_accel ? az_mean(s.stamp, 1.0) : 0.0,
                          settle_until_ ? (s.stamp - settle_until_) * 1e-9 + 30.0 : -1.0));
    az_over_since_ = 0;
    state_ = FloorState::InTransition;
    near_level_ = -1;
    acc_ = Acc();
    run_win_.clear();
    acc_.t0 = s.stamp;
    acc_.alt0 = ref_alt_;
    acc_.ground0 = ground_floor_;
    acc_.had_baro = baro_ref_.has_value() && s.baro_height.has_value();
    acc_.baro0 = baro_ref_.value_or(0.0);
    acc_.progress_alt = progress_height(s).value_or(altitude_);
    acc_.last_pos = s.position;
    acc_.profile.push_back({0.0, altitude_});
    // A jump may be what opened the transition: those of the last second of height, which the
    // departure follows by a sample or more.
    if (s.tracking_ok && s.vertical_observed && !cfg_.aerial_platform) {
      for (size_t i = 1; i < alt_hist_.size(); ++i) {
        const double dt = (alt_hist_[i].first - alt_hist_[i - 1].first) * 1e-9;
        const double dalt = alt_hist_[i].second - alt_hist_[i - 1].second;
        if (dt > 0 && std::abs(dalt) > cfg_.max_body_vz * dt) {
          acc_.jumped += dalt;
          acc_.last_jump = alt_hist_[i].first;
        }
      }
      acc_.prev_stamp = s.stamp;
      acc_.prev_alt = altitude_;
    }
    acc_.unobserved = !odom_departure;
    acc_.gentle = gentle_departure;
    acc_.by_tilt = odom_departure && !gentle_departure && s.imu_tilt &&
                   std::abs(altitude_ - plain_ref_) <= cfg_.depart_dz;
    acc_.imu_onset = imu_onset ? imu_onset : s.stamp - static_cast<Timestamp>(1.0e9);
    ev.kind = FloorEvent::Kind::TransitionStarted;
    ev.vertical_unobserved = acc_.unobserved;
    return ev;
  }
  // Slow tracking of the floor reference (drift) while standing on a floor.
  // Time constant of 5 s (0.02 per sample at 10 Hz), so a slow odometry drift is followed at any
  // sample rate.
  const double ref_dt =
      last_ref_stamp_ ? std::clamp((s.stamp - last_ref_stamp_) * 1e-9, 0.0, 5.0) : 0.1;
  const double follow = 1.0 - std::exp(-ref_dt / 5.0);
  if (s.tracking_ok && ((!climbing_ && !climbing_long_) || s.stamp < settle_until_))
    ref_alt_ += follow * (altitude_ - ref_alt_);
  last_ref_stamp_ = s.stamp;
  // The barometer's too: 2 % a sample, at a camera's 30 Hz it followed a cabin at 0.25 m/s and the
  // ride was never seen (re-audit MULTI-07, ADR-0270).
  if (s.baro_height && baro_ref_) *baro_ref_ += follow * (*s.baro_height - *baro_ref_);
  // Accelerometer bias along the vertical: slow mean while nothing is accelerating.
  if (s.imu_vertical_accel && std::abs(az_mean(s.stamp, 1.0)) < 0.1)
    az_bias_ += 0.002 * (*s.imu_vertical_accel - az_bias_);
  if (ev.kind == FloorEvent::Kind::None && m.lost_event) ev.kind = FloorEvent::Kind::TrackingLost;
  return ev;
}

/// In a transition: waits until the height settles, then decides whether it was a floor change.
FloorEvent FloorManager::update_in_transition(const FloorSample& s, const Motion& m) {
  FloorEvent ev;
  const double vb = s.baro_height ? rate(baro_hist_) : 0.0;
  if (s.tracking_ok) {
    acc_.s_h += m.dh;
    if (s.vertical_observed) acc_.s_h_open += m.dh;
    acc_.profile.push_back({acc_.s_h, altitude_});
    // Walked at a floor's slope: the height gained is drift, as on a floor (ADR-0161).
    if (calm_long_ && s.vertical_observed && acc_.profile.size() >= 2)
      acc_.creep += acc_.profile.back().second - acc_.profile[acc_.profile.size() - 2].second;
  }
  // A height that moves faster than a body climbs was not climbed: the registration lost it (a
  // 16-ring LiDAR on a stair landing, audit PIPE-04).
  if (s.tracking_ok && s.vertical_observed && !cfg_.aerial_platform) {
    const double dt = (s.stamp - acc_.prev_stamp) * 1e-9;
    if (acc_.prev_stamp != 0 && dt > 0 &&
        std::abs(altitude_ - acc_.prev_alt) > cfg_.max_body_vz * dt) {
      if (debug_channel("FLOORS"))
        log_->log(LogLevel::Debug, strprintf("the odometry's height jumped %.2f m in %.2f s",
                                             altitude_ - acc_.prev_alt, dt));
      acc_.jumped += altitude_ - acc_.prev_alt;
      acc_.last_jump = s.stamp;
    }
    acc_.prev_stamp = s.stamp;
    acc_.prev_alt = altitude_;
  } else {
    acc_.prev_stamp = 0;
  }
  push(run_win_, s.stamp, acc_.s_h, 3.0);
  // A ground robot's base vibrates as it drives (the Summit XL's 1 s mean: tenths of m/s^2): its
  // IMU's calm says nothing of a ramp the odometry measures, which never settled with it (two
  // ramps in a row read as one of 5.1 m). Only a ride the IMU measures waits for it.
  const bool imu_calm_counts =
      s.imu_vertical_accel.has_value() && (!cfg_.ground_platform || acc_.unobserved);
  // A hand-held IMU never calms while its bearer walks: the steps jolt it (kCabinSpread over 1 s),
  // which a cabin's smooth push does not, and a person stands in a cabin. Walking on with no climb,
  // no ride's push begun, the odometry's calm is the transition's end: a carried rig otherwise kept
  // its stairs open until max_transition_s, and the climb up and the one down of a recorded walk
  // made one transition, floor 1 lost.
  const bool walking = imu_calm_counts && !acc_.unobserved && acc_.ride_push < 0.3 &&
                       az_spread(s.stamp - 1'000'000'000, s.stamp) >= kCabinSpread;
  bool calm =
      std::abs(m.vz) < cfg_.calm_vz && std::abs(vb) < 0.1 &&
      (!imu_calm_counts || walking || std::abs(az_mean(s.stamp, 1.0)) < cfg_.imu_calm_accel);
  // Standing where a climb ended is an arrival. Standing in the middle of a ramp is not: a ground
  // robot's base is then tilted by it (ADR-0228).
  const bool on_slope =
      cfg_.ground_platform && ((s.up_axis && std::hypot(s.up_axis->x(), s.up_axis->y()) >
                                                 (cfg_.calm_slope_long + s.attitude_slope_error) *
                                                     std::abs(s.up_axis->z())) ||
                               (gentle_ && tilt_now_ > 0.5 * kGentleSlope));
  if ((climbing_ || climbing_long_) && (!standing_ || on_slope)) calm = false;
  // Opened by the odometry, but the IMU accelerates vertically as it does to open a ride while the
  // odometry does not follow: an elevator whose closing doors made the odometry jump before it was
  // lost in the cabin (a recorded ride: 0.33 m at the doors, then the 4.5 m ride unseen and the
  // floor closed as a 1.5 m ramp), or one it tracks, seeing the cabin still (another: 14.3 m left
  // out). The IMU measures it from then on. While the odometry tracks, it must have stayed still
  // while the IMU gained the speed of a cabin: a hand-held rig lowered and raised again, a stair or
  // the bob of the gait move both, with 1 s means of up to 1.5 m/s^2 for up to 2.5 s on recorded
  // rides, as long as a cabin's push (1.1 s on one).
  if (!acc_.unobserved && !acc_.had_baro && s.imu_vertical_accel) {
    if (std::abs(az_mean(s.stamp, 1.0)) > cfg_.imu_depart_accel) {
      if (acc_.az_over_since == 0) acc_.az_over_since = s.stamp;
      if ((s.stamp - acc_.az_over_since) * 1e-9 >= cfg_.imu_depart_s) {
        constexpr double kCabinSpeed = 0.3;  // m/s gained: a cabin starting
        // The odometry followed less than half of it (or 0.1 m/s): a vertical move it tracks is
        // followed in full, while a cabin is still to it, or barely followed when degenerate inside
        // (on a recorded ride: 0.22 m/s of the cabin's 0.7).
        constexpr double kStillVz = 0.1;
        constexpr double kSeenShare = 0.5;
        // And it accelerates smoothly, as a cabin does (kCabinSpread): the steps of a stair the
        // odometry tracks half-way jolt it, and its 1 s mean then looks like a cabin's push
        // (a recorded flight of stairs down read as a 2.4 m ride to a level of its own). Checked
        // again each sample: a ride that starts as the last steps into the cabin are taken is
        // taken once they stop.
        const Timestamp onset = push_onset(acc_.az_over_since);
        // Lost, for the whole half second: a short loss while the rig swings is not a cabin.
        const bool lost_through =
            !s.tracking_ok && lost_since_ != 0 &&
            (s.stamp - std::max(acc_.az_over_since, lost_since_)) * 1e-9 >= cfg_.imu_depart_s;
        const double gain = imu_speed_gain(onset, s.stamp);
        const double odom_vz = s.tracking_ok ? odom_max_vz_since(onset).value_or(0.0) : 0.0;
        const bool unseen =
            std::abs(gain) >= kCabinSpeed &&
            (lost_through ||
             (s.tracking_ok && odom_vz < std::max(kStillVz, kSeenShare * std::abs(gain)) &&
              az_spread(s.stamp - 1'000'000'000, s.stamp) < kCabinSpread && base_still(s)));
        // A climb of a floor's height that had settled is no drift: a floor change of its own,
        // closed before the ride, which opens from the floor it reached. It waited to be walked on,
        // as a landing may be that high; the rig may be being put down since (ADR-0239).
        // Nor were the jumps of a noisy odometry what climbed it.
        if (unseen && s.tracking_ok && acc_.settled_alt &&
            measured_level_change(*acc_.settled_alt - acc_.alt0 - acc_.jumped) &&
            std::abs(altitude_ - *acc_.settled_alt) < cfg_.plateau_min_change) {
          acc_.alt0 += altitude_ - *acc_.settled_alt;  // the climb, to where it settled
          return close_transition(s);
        }
        if (unseen) {
          acc_.unobserved = true;
          acc_.imu_onset = onset;
          // The ride starts now: the odometry may have opened the transition long before (its
          // drift while walking), and max_transition_s from then closed rides half-way
          // (a recorded one: 15 s into a 27 s ride).
          acc_.t0 = onset;
          acc_.ride_alt = altitude_;
          if (debug_channel("FLOORS"))
            log_->log(LogLevel::Debug,
                      strprintf("the IMU takes the transition at t=%.1f (onset %.1f): az1s=%.3f, "
                                "odometry %s (imu %.2f "
                                "m/s gained, odometry at most %.2f m/s), az spread %.2f m/s^2, "
                                "run %.2f m in 3 s",
                                s.stamp * 1e-9, onset * 1e-9, az_mean(s.stamp, 1.0),
                                s.tracking_ok ? "tracking" : "lost", gain, odom_vz,
                                az_spread(s.stamp - 1'000'000'000, s.stamp),
                                run_win_.empty() ? 0.0 : acc_.s_h - run_win_.front().second));
          // What the odometry's transition held until the onset happened on the floor it left:
          // it ends there, no floor change, and the ride goes on (a recorded one: opened 50 s
          // before the ride, the walk on floor 0 was mapped on the floor the ride reached).
          ev.kind = FloorEvent::Kind::TransitionEnded;
          ev.type = TransitionType::Unknown;
          ev.from = ev.to = floor_;
          ev.ride_follows = true;
          return ev;
        }
      }
    } else {
      acc_.az_over_since = 0;
    }
  } else {
    acc_.az_over_since = 0;
  }
  // A ride the IMU measures: a push (the cabin starting) and a brake of the opposite sign, each the
  // integral of the 1 s mean of the vertical acceleration where it stands clear of the noise. While
  // the cabin moves the transition is not calm, even when it cruises without accelerating: a cruise
  // longer than the settling time closed the ride half-way (a 14 m ride read 2.7 m). The speed
  // integrated from the onset cannot say it: a bias and the tilt of the gravity estimate make it
  // drift (a recorded 33 m ride: 0.03 m/s^2, 0.94 m/s left when it stopped), the pulses can.
  const bool imu_ride = acc_.unobserved && !acc_.had_baro && s.imu_vertical_accel.has_value();
  // m/s^2: the 1 s mean of a cabin starting or braking (0.39-0.9 on recorded rides), over the
  // vibration of a cruising cabin (+-0.16 on one, which counted as push and brake alike kept its
  // 50 m ride from ever stopping).
  constexpr double kPulseAccel = 0.2;
  // Its accelerations are measured from the one before the onset, what the bias estimate left: it
  // drifts while the person walks (a recorded ride: to -0.13 m/s^2 in 70 s, the cabin then read
  // +0.12 at rest, never calm, and a -18 m ride was integrated through the walk out, -4.1 m).
  // Bounded by the pulses: more than one is no bias.
  constexpr Timestamp kRideRefWindow = 5'000'000'000;
  bool braked = false;
  if (imu_ride) {
    const auto pulse = [&](Timestamp t, double a1) {
      const double dt = acc_.last_ride_stamp ? (t - acc_.last_ride_stamp) * 1e-9 : 0.0;
      acc_.last_ride_stamp = t;
      if (std::abs(a1) > kPulseAccel) acc_.last_pulse = t;
      acc_.ride_v += a1 * dt;
      acc_.ride_v_peak = std::max(acc_.ride_v_peak, std::abs(acc_.ride_v));
      if (acc_.pulse1_end == 0 && acc_.last_pulse != 0 && std::abs(a1) <= kPulseAccel) {
        acc_.pulse1_end = t;
        acc_.pulse1_v = acc_.ride_v;
      }
      if (acc_.ride_sign == 0 && std::abs(a1) > cfg_.imu_depart_accel)
        acc_.ride_sign = a1 > 0 ? 1 : -1;
      if (acc_.ride_sign != 0) {
        const double along = acc_.ride_sign * a1;
        if (along > kPulseAccel) acc_.ride_push += along * dt;
        if (along < -kPulseAccel) acc_.ride_brake -= along * dt;
        const bool smooth = std::abs(along) > kPulseAccel && !jolted(t);
        acc_.smooth_pulse =
            !smooth ? 0.0 : (along * acc_.smooth_pulse < 0 ? 0.0 : acc_.smooth_pulse) + along * dt;
        acc_.smooth_top = std::max(acc_.smooth_top, std::abs(acc_.smooth_pulse));
      }
    };
    if (acc_.last_ride_stamp == 0) {
      acc_.ride_s_h0 = acc_.s_h;
      acc_.ride_open0 = acc_.s_h_open;
      acc_.stood_from = last_walk_;
      // A ride that follows another within the window would measure from its brake (a stop of
      // 1.5-4 s between two: the second push read 0.2 m/s^2 strong, its brake as weak, which never
      // came back to rest and the ride was dropped; audit MULTI-03): it measures from that ride's.
      const bool follows = last_ride_end_ != 0 && acc_.imu_onset - last_ride_end_ < kRideRefWindow;
      acc_.ride_ref =
          follows ? last_ride_ref_
                  : std::clamp(az_mean_between(acc_.imu_onset - kRideRefWindow, acc_.imu_onset),
                               -kPulseAccel, kPulseAccel);
      // Counted from the onset: a ride taken over from the odometry is 1.5 s into its push, which
      // then fell short of a cabin's and the brake that followed never counted (a recorded ride:
      // 0.20 m/s of a 0.9 m/s push, the ride ended by chance as the person walked on).
      for (const auto& [t, az] : az_hist_)
        if (t >= acc_.imu_onset && t < s.stamp)
          pulse(t, az_mean_between(t - 1'000'000'000, t) - acc_.ride_ref);
    }
    const double a1 = az_mean(s.stamp, 1.0) - acc_.ride_ref;
    pulse(s.stamp, a1);
    braked = ride_braked();
    if (debug_channel("FLOORS") && s.stamp - last_ride_dbg_ >= 1'000'000'000) {
      last_ride_dbg_ = s.stamp;
      log_->log(LogLevel::Debug,
                strprintf("ride: %.1fs from the onset, push=%.2f brake=%.2f m/s az1s=%.3f "
                          "(ref %.3f) tracking=%d run=%.1f m",
                          (s.stamp - acc_.imu_onset) * 1e-9, acc_.ride_push, acc_.ride_brake, a1,
                          acc_.ride_ref, s.tracking_ok, acc_.s_h - acc_.ride_s_h0));
    }
    if (acc_.ride_push >= kRideMinSpeed && !braked) calm = false;
  }
  if (!calm) {
    acc_.calm_since = 0;
  } else if (acc_.calm_since == 0) {
    acc_.calm_since = s.stamp;
    acc_.calm_run = hrun_;
  }
  // A plateau is the height kept, not every sample calm: a carried rig's odometry bobs a few
  // centimetres with each step, over calm_vz and the slope windows' bounds in single samples, and
  // its calm restarted every few seconds of a 25 s walk on one floor (ADR-0082). It ends when the
  // height leaves it by depart_dz (a stair in a second, a gentle ramp within a few metres), or with
  // a ride the IMU measures, whose cabin holds the altitude still.
  const bool off_plateau =
      acc_.unobserved ||
      (acc_.plateau_since != 0 && std::abs(altitude_ - acc_.plateau_alt) > cfg_.depart_dz);
  // A hand-held rig put down or picked up on the plateau moves the sensor and not the floor under
  // it, which going back down the stairs takes along (ADR-0150): the plateau is not left. A
  // put-down of 1.15 m after a walked climb of 4.6 m closed the level there, at the last keyframe
  // before it, and the floor reached was placed 0.6 m low (Elevator-VIGS Station2). Held, without a
  // decision, until the lift detection measures it (device_lifted takes it out of the altitude) or
  // for as long as that detection waits for the sensor to settle.
  constexpr double kGroundKept = 0.2;            // m: a stair's riser is 0.15-0.20 m
  constexpr Timestamp kHoldMax = 5'000'000'000;  // the lift detection's give-up
  bool held = false;
  // Once held, a scan that misses the ground or reads it a little off as the rig comes down does
  // not end it: one did, 1.1 m down, and closed the level there (Station2 again, ADR-0240).
  constexpr double kGroundSwing = 0.4;  // m, as a lift's
  const bool holding = acc_.plateau_held_since != 0;
  const bool ground_kept =
      s.ground_z && acc_.plateau_ground
          ? std::abs(*s.ground_z - *acc_.plateau_ground) <= (holding ? kGroundSwing : kGroundKept)
          : holding;
  if (off_plateau && cfg_.handheld_platform && !acc_.unobserved && ground_kept) {
    if (acc_.plateau_held_since == 0) acc_.plateau_held_since = s.stamp;
    held = s.stamp - acc_.plateau_held_since <= kHoldMax;
    if (held && debug_channel("FLOORS"))
      log_->log(LogLevel::Debug,
                strprintf("plateau held: the sensor moved %.2f m over the floor it stands on",
                          altitude_ - acc_.plateau_alt));
  }
  if (!off_plateau) acc_.plateau_held_since = 0;
  // Neither left nor kept, and nothing decided at a height that is the sensor's and not the floor's
  // (a level closed meanwhile was placed by the put-down's height): its last sample stays the one
  // before the sensor moved.
  if (held) return ev;
  if (off_plateau) {
    // Without a prior, a plateau a level's height up is a level or a stair's landing, and a landing
    // lies between two flights the same way (ADR-0136): left the other way, back down after a
    // short corridor or up from a basement's, it was a level. Closed there, at its height and
    // barometer; the way back opens its own transition from it at the next sample. It had to have
    // been kept settle_s: the plateau starts some 2 s after the last step (the slope windows), and
    // a turn on a landing is over by then. Not the 2.5 x of a close without a prior: a corridor of
    // 6 m walked at 1 m/s and its level were lost, the whole excursion no floor change. Up to a
    // landing, a wait there and back down is a level, as it was before. The time counts while the
    // height is seen: in a confined stairwell it is held, and a slip of the odometry out of it
    // closed a level at half a flight (ADR-0254).
    if (acc_.plateau_since != 0 && !acc_.unobserved && s.tracking_ok) {
      const double climb = acc_.plateau_alt - acc_.alt0;
      const double away = altitude_ - acc_.plateau_alt;
      if (away * climb < 0 && valid_level_change(climb) && landing_possible(climb, climb) &&
          acc_.plateau_seen * 1e-9 >= cfg_.settle_s) {
        if (debug_channel("FLOORS"))
          log_->log(LogLevel::Debug,
                    strprintf("plateau left the other way: %.2f m up from the start, %.2f m away",
                              climb, away));
        FloorSample at = s;
        if (acc_.had_baro) at.baro_height = acc_.plateau_baro;
        altitude_ = acc_.plateau_alt;
        ev = decide_transition(at, false, /*left_plateau=*/true);
        altitude_ += away;
        if (ev.kind != FloorEvent::Kind::None) {
          if (ev.from != ev.to) ev.arrival_until = acc_.plateau_last;
          return ev;
        }
      }
    }
    acc_.plateau_since = 0;
    acc_.plateau_held_since = 0;
  } else if (acc_.plateau_since == 0 && calm) {
    acc_.plateau_since = s.stamp;
    acc_.plateau_seen = 0;
    acc_.plateau_h0 = acc_.s_h;
    acc_.plateau_alt = altitude_;
    acc_.plateau_baro = s.baro_height;
    acc_.plateau_ground = s.ground_z ? s.ground_z : ground_now();
  }
  if (acc_.plateau_since != 0 && !held) {
    if (s.vertical_observed && acc_.plateau_last >= acc_.plateau_since)
      acc_.plateau_seen += s.stamp - acc_.plateau_last;
    acc_.plateau_last = s.stamp;
  }
  // A ride the IMU measures ends when the cabin stops: braked and the acceleration calm. Closed
  // there, with the height integrated up to there (the zero-velocity update at that end removes a
  // constant bias exactly): the odometry's calm comes much later on a person who walks out of the
  // cabin (a recorded ride: never in the 22 s left, so the 4.5 m ride was integrated over the walk
  // too and read 7.1 m).
  // A ride has also ended when the odometry has walked out of the cabin, which no cabin is deep
  // enough to hold: the brake can be lost in what the cabin's bumps added to the push (a recorded
  // 50 m ride) or a ride opened late keeps adding the walk's pulses (another: -116 m). The cabin
  // had stopped by the time the walk began (the vertical speed is zero there) and by the end of its
  // last pulse (a gentle brake may stay under kPulseAccel).
  if (imu_ride) {
    constexpr double kWalkedOutM = 3.0;
    const bool stopped =
        braked && std::abs(az_mean(s.stamp, 1.0) - acc_.ride_ref) < cfg_.imu_calm_accel;
    if (!stopped)
      acc_.ride_calm_since = 0;
    else if (acc_.ride_calm_since == 0)
      acc_.ride_calm_since = s.stamp;
    // Walking: 3 m, at a walking pace over the last 3 s (half a metre a second). An odometry
    // degenerate in a closed cabin drifts too, slowly (a recorded ride: 3 m in 38 s of its 65 s).
    constexpr double kWalkingRunM = 1.5;
    const bool walking = !run_win_.empty() && (s.stamp - run_win_.front().first) * 1e-9 >= 2.5 &&
                         acc_.s_h - run_win_.front().second >= kWalkingRunM;
    // Not out of a cabin that still moves: its speed has come down to half its top, as it does
    // with a brake too gentle to count (on a recorded ride, walked in and the cabin left at once:
    // the boarding walk ended a 7 m ride 3.5 s into its push). Unless it is no cabin: a pulse
    // taken for a push, a jolt or the brake of a ride unseen, never comes back to rest (a walk on
    // of 80 s read -40 m). The IMU tells: steps jolt it (kCabinSpread) for 3 s while the odometry
    // walks, which a cabin does not even when the odometry drifts in it (10 m in 14 s on a real
    // ride); or, failing that, a walk longer than any cabin (30 m). Not sooner: a jolt held as a
    // ride for 30 m hid a real ride that came 43 s after it.
    constexpr double kSlowedShare = 0.5;
    constexpr double kNoCabinM = 30.0;
    constexpr Timestamp kGaitS = 3'000'000'000;
    if (az_spread(s.stamp - 1'000'000'000, s.stamp) >= kCabinSpread) {
      if (acc_.gait_since == 0) acc_.gait_since = s.stamp;
    } else {
      acc_.gait_since = 0;
    }
    const bool gait = acc_.gait_since != 0 && s.stamp - acc_.gait_since >= kGaitS;
    const bool slowed = std::abs(acc_.ride_v) < kSlowedShare * acc_.ride_v_peak;
    const double walked = acc_.s_h - acc_.ride_s_h0;
    // Nor out of one still braking: its last pulse is over (the odometry moving in the cabin as it
    // braked ended a recorded 23.4 m ride at 17.9).
    constexpr Timestamp kPulseOver = 1'000'000'000;
    const bool stopped_moving = slowed && s.stamp - acc_.last_pulse >= kPulseOver;
    // Longer than any cabin, whatever its push: one that never came to a cabin's speed kept the
    // ride open over 118 m, closed as -277 m by the first calm (ADR-0249).
    const bool pushed = acc_.ride_push >= kRideMinSpeed && acc_.last_pulse != 0;
    const bool walked_out =
        walking &&
        (walked >= kNoCabinM || (pushed && walked >= kWalkedOutM && (stopped_moving || gait)));
    const bool calm_long_enough =
        acc_.ride_calm_since != 0 && (s.stamp - acc_.ride_calm_since) * 1e-9 >= cfg_.ride_stop_s;
    // A ground robot is carried standing still: driving further than a cabin is deep before the
    // ride has braked, it was never in one. Its base's vibration, a bump or a ramp's foot read as
    // a push (or a brake) that never comes back to rest (a Summit XL: -0.1 to -0.35 m/s^2 for
    // 27 s while it drove 24 m, a -3.4 m ride).
    // Out of the cabin: a degenerate registration slides in it while the robot stands (the Summit
    // XL's: 1 m during a 3.7 m ride).
    const double drove = acc_.s_h_open - acc_.ride_open0;
    // Its push or its brake may have fallen in a gap of the IMU since the body stood, before the
    // pulse that opened the ride or after it. The one felt never comes back to rest: integrated
    // along the walk out of the cabin it read -17.7 m, or it was no ride 30 m on, all of it mapped
    // on the floor left. Once out of the cabin the ride is over and its height was not measured.
    constexpr Timestamp kPushS = 1'000'000'000;  // ns, the shortest that one lasts
    if (!acc_.had_baro && !braked && pushed && walking && walked >= kWalkedOutM &&
        std::abs(az_mean(s.stamp, 1.0) - acc_.ride_ref) < kPulseAccel &&
        ride_gap_sigma(acc_.stood_from + kPushS, s.stamp) > 0.0) {
      if (debug_channel("FLOORS"))
        log_->log(LogLevel::Debug,
                  strprintf("ride ended: walked %.1f m, its push or its brake in a gap of the IMU",
                            walked));
      drop_ride();
      return end_on_floor(s, 0.0);
    }
    if (cfg_.ground_platform && !braked && drove >= kWalkedOutM) {
      if (debug_channel("FLOORS"))
        log_->log(LogLevel::Debug,
                  strprintf("no ride: the ground robot drove %.1f m before it braked", drove));
      drop_ride();
    } else if (calm_long_enough || walked_out) {
      acc_.imu_end =
          calm_long_enough
              ? acc_.ride_calm_since
              : std::min(s.stamp, std::max(acc_.last_pulse + static_cast<Timestamp>(1.0e9),
                                           run_win_.front().first));
      // Walked out with the speed it gained: one pulse alone, no ride (its height would be the
      // integral of a speed that never came back to rest).
      const bool at_rest = calm_long_enough || (pushed && stopped_moving);
      if (debug_channel("FLOORS"))
        log_->log(LogLevel::Debug,
                  strprintf("ride ended: %s, %.1fs after the onset",
                            calm_long_enough ? "braked"
                            : at_rest        ? "walked out of the cabin"
                                             : "walked on without coming back to rest: no ride",
                            (acc_.imu_end - acc_.imu_onset) * 1e-9));
      if (at_rest) {
        ev = decide_transition(s, false);
        if (ev.kind != FloorEvent::Kind::None) return ev;
      } else if (acc_.pulse1_end != 0) {
        // The pulse was the brake of a ride whose push stayed under the departure threshold
        // (0.23 m/s^2 at most on recorded rides): found back in the history, the ride is measured
        // from it to the end of the brake.
        const auto start = push_before(acc_.imu_onset, acc_.pulse1_v);
        if (start && !walked_through(*start, acc_.pulse1_end)) {
          acc_.imu_onset = *start;
          acc_.imu_end = acc_.pulse1_end + static_cast<Timestamp>(1.0e9);
          if (debug_channel("FLOORS"))
            log_->log(LogLevel::Debug,
                      strprintf("ride ended: a brake whose push was found %.1fs before it",
                                (acc_.pulse1_end - acc_.imu_onset) * 1e-9));
          ev = decide_transition(s, false);
          if (ev.kind != FloorEvent::Kind::None) return ev;
        }
      }
      // Not a floor's height: no ride after all. The transition goes back to the odometry, so that
      // a ride that follows is taken from its own onset (a real case: a jolt while boarding, then
      // the 50 m ride integrated from it, read -27 m).
      drop_ride();
    }
  }
  // Without a prior a stair's landing is as high as a level, and waits longer. A ride's cabin stops
  // at no landing: waiting on, the robot drove out of it and the odometry was calm again 18 m down
  // the corridor, which its floor's map lost (ADR-0221). Not while the odometry still sees the
  // cabin only: restarted there, it had the closed cabin for a map and was lost at the doors.
  const bool out_of_ride = s.vertical_observed && ride_measured(s, altitude_ - acc_.alt0);
  const bool landing_wait = !cfg_.floor_height_prior && !out_of_ride;
  const double settle = cfg_.settle_s * (landing_wait ? 2.5 : 1.0);
  // Walking on, calm over a metre too: at 5 cm/s the 2 s are 10 cm of a ramp (ADR-0235).
  constexpr double kSettleRun = 1.0;
  const bool settled = acc_.calm_since != 0 && (s.stamp - acc_.calm_since) * 1e-9 >= settle &&
                       (standing_ || hrun_ - acc_.calm_run >= kSettleRun);
  // The forced close is for a height that never settles. It counted from the start: a wait of two
  // minutes on a landing, or a ramp climbed slowly, closed half a storey up as the floor left, its
  // level moved there, and the rest of the climb, half a storey again, was no floor change either
  // (audit MULTI-02). It counts from the last time the height settled or moved by depart_dz: the
  // barometer's, when there is one (the odometry's drift is no climb, ADR-0090), or the odometry's.
  if (const auto h = progress_height(s); h && std::abs(*h - acc_.progress_alt) >= cfg_.depart_dz) {
    acc_.progress_alt = *h;
    acc_.progress_at = s.stamp;
  }
  // On its way up a ramp, however slowly (0.3 m take 200 s at 5 cm/s up 3 %), or stopped on it. Not
  // with a barometer, whose height tells a climb from the odometry's drift.
  const bool on_the_way = (climbing_ || climbing_long_) && (acc_.path_at != last_walk_ || on_slope);
  if (on_the_way && !s.baro_height && !acc_.unobserved) acc_.progress_at = s.stamp;
  acc_.path_at = last_walk_;
  // Each settle restarts the count, for a wait on a landing; not past three times the limit from
  // the opening, or a height that settles off any level (a barometer's in a band the prior rules
  // out) kept the transition open for good: 70 % of a run without keyframes (re-audit MULTI-12,
  // ADR-0158). 0.6.0 closed it at the limit.
  constexpr double kOverdueFactor = 3.0;
  const bool overdue = (s.stamp - acc_.t0) * 1e-9 > kOverdueFactor * cfg_.max_transition_s;
  if (settled && !overdue) acc_.settled_at = s.stamp;
  const double elapsed = (s.stamp - std::max({acc_.t0, acc_.settled_at, acc_.progress_at})) * 1e-9;
  if (settled || lived_on(s) || elapsed > cfg_.max_transition_s) {
    ev = decide_transition(s, elapsed > cfg_.max_transition_s);
    if (ev.kind == FloorEvent::Kind::None)
      acc_.calm_since = 0;  // a landing in the middle of a stair or ramp: keep waiting
  }
  return ev;
}

std::optional<double> FloorManager::ground_now() const {
  if (ground_win_.size() < 5) return std::nullopt;
  std::vector<double> v;
  v.reserve(ground_win_.size());
  for (const auto& g : ground_win_) v.push_back(g.second);
  const auto mid = v.begin() + static_cast<std::ptrdiff_t>(v.size() / 2);
  std::nth_element(v.begin(), mid, v.end());
  return *mid;
}

std::optional<double> FloorManager::progress_height(const FloorSample& s) const {
  if (acc_.had_baro) {
    if (!s.baro_height || baro_hist_.empty()) return std::nullopt;
    double sum = 0;  // the 1.5 s mean: a sample's noise is no climb
    for (const auto& b : baro_hist_) sum += b.second;
    return sum / static_cast<double>(baro_hist_.size());
  }
  if (!s.tracking_ok) return std::nullopt;
  return altitude_;
}

bool FloorManager::lived_on(const FloorSample& s) const {
  return acc_.plateau_since != 0 && (s.stamp - acc_.plateau_since) * 1e-9 >= cfg_.plateau_s &&
         acc_.s_h - acc_.plateau_h0 >= cfg_.plateau_travel_m;
}

void FloorManager::drop_ride() {
  acc_.unobserved = false;
  acc_.az_over_since = 0;
  acc_.imu_end = 0;
  acc_.ride_push = acc_.ride_brake = acc_.smooth_pulse = acc_.smooth_top = 0;
  acc_.ride_sign = 0;
  acc_.ride_calm_since = 0;
  acc_.last_ride_stamp = acc_.last_pulse = 0;
  acc_.ride_ref = 0;
  acc_.ride_v = acc_.ride_v_peak = 0;
  acc_.pulse1_end = 0;
  acc_.pulse1_v = 0;
  acc_.gait_since = 0;
  confined_.ride = false;  // what was felt was no cabin: it may be a narrow stair (ADR-0264)
}

bool FloorManager::base_still(const FloorSample& s) const {
  if (!cfg_.ground_platform || s.bridged) return true;
  // m over the last 2 s: a robot creeping at 0.15 m/s, or the registration's jitter at rest. Out
  // of confined spaces only: in a cabin a degenerate registration slides while the robot stands.
  constexpr double kStillRunM = 0.3;
  constexpr Timestamp kStillWindow = 2'000'000'000;
  if (open_win_.empty() || s.stamp - open_win_.front().first < kStillWindow)
    return true;  // too little history to say it travels
  auto it = open_win_.end();
  while (it != open_win_.begin() && s.stamp - std::prev(it)->first <= kStillWindow) --it;
  if (it != open_win_.begin()) --it;  // the sample at or just before the window's start
  return open_run_ - it->second < kStillRunM;
}

bool FloorManager::landing_possible(double dz, double dz_odom) const {
  // A ride the barometer measured in a transition the odometry opened (its drift, a ramp's foot)
  // is no climb walked: the odometry followed under half of it, as close_transition tells an
  // elevator.
  // With a prior, a height within a quarter of a storey of a whole number of them is a level when
  // it settles. One nearer half a storey is what a landing measures, the odometry reading the
  // flight up to 30 % over: a ramp's landing crossed at 0.4 m/s settled 1.94 m up for 1.5 m, 0.65
  // storey of 3.0 m, inside the level's tolerance, and closed there (re-audit C7, ADR-0162). It is
  // a level once walked on, as a climb without a prior is.
  constexpr double kWholeStoreys = 0.25;
  if (cfg_.floor_height_prior) {
    const double n = std::abs(dz) / *cfg_.floor_height_prior;
    if (std::abs(n - std::round(n)) <= kWholeStoreys) return false;
  }
  return !cfg_.aerial_platform && !acc_.unobserved &&
         std::abs(dz_odom) >= cfg_.elevator_static_ratio * std::abs(dz) &&
         acc_.s_h >= cfg_.aerial_max_horizontal * std::max(std::abs(dz), 0.1);
}

FloorEvent FloorManager::decide_transition(const FloorSample& s, bool forced, bool left_plateau) {
  FloorEvent ev;
  const double dz_odom = altitude_ - acc_.alt0;
  const double dz_baro = (acc_.had_baro && s.baro_height) ? (*s.baro_height - acc_.baro0) : 0.0;
  const double dz_imu = acc_.unobserved && !acc_.had_baro ? ride_dz(s) : 0.0;
  double dz = std::abs(dz_baro) > std::abs(dz_odom) ? dz_baro : dz_odom;
  if (std::abs(dz_imu) > std::abs(dz) ||
      (acc_.unobserved && !acc_.had_baro && ride_measured(s, dz_odom)))
    dz = dz_imu;
  // With a barometer, a height the odometry measured and the barometer did not is the odometry's
  // drift: a Summit XL's 3D LiDAR without its IMU "climbed" 15-27 m in two minutes of driving on
  // one floor, the barometer under 1 m, and opened stairs to floors that are not there. Beyond what
  // the barometer's noise and the odometry's own drift explain, the barometer's height is taken and
  // the altitude follows it. Not the other way round: in an elevator the odometry sees no climb
  // and the barometer measures it. They disagree beyond three standard deviations of the two
  // heights' difference: the barometer's (its reading, the weather over the transition) and the
  // odometry's (a share of the climb). A fixed 1.5 m plus a quarter of the climb let a camera and
  // wheel odometry drifting 1.83 m down over 70 m of corridor, the barometer 0.08 m, open a ramp to
  // a floor that is not there (ADR-0142).
  const double baro_odom_sigma =
      std::hypot(std::hypot(kBaroRideM, kBaroWeatherMPerS * (s.stamp - acc_.t0) * 1e-9),
                 kOdomClimbRelError * dz_odom);
  if (acc_.had_baro && s.baro_height && std::abs(dz_odom) > std::abs(dz_baro) &&
      std::abs(dz_odom - dz_baro) > 3.0 * baro_odom_sigma) {
    const double drift = dz_odom - dz_baro;
    if (debug_channel("FLOORS"))
      log_->log(LogLevel::Debug,
                strprintf("decide: the odometry's %.2f m against the barometer's %.2f m: drift",
                          dz_odom, dz_baro));
    shift_altitude(drift);
    altitude_ -= drift;
    acc_.odom_drift += drift;
    dz = dz_baro;
  }
  if (debug_channel("FLOORS"))
    log_->log(LogLevel::Debug,
              strprintf("decide: dz_odom=%.3f dz_baro=%.3f dz_imu=%.3f unobserved=%d forced=%d "
                        "onset_to_now=%.1fs az_samples=%zu",
                        dz_odom, dz_baro, dz_imu, acc_.unobserved, forced,
                        (s.stamp - acc_.imu_onset) * 1e-9, az_hist_.size()));
  // Went back to where it started: no floor change, unless it came back by jumps of the height (a
  // registration that lost it), not by a way down the odometry followed.
  if (std::abs(dz) < cfg_.depart_dz) {
    FloorEvent back = end_on_floor(s, dz);
    back.height_lost = std::abs(acc_.jumped) >= cfg_.depart_dz;
    if (back.height_lost) back.height_lost_at = acc_.last_jump;
    return back;
  }
  // Without a prior, any height from min_vertical_change up is a level, and the landing half-way up
  // the stairs of a storey of 3.0-4.0 m is that high: a wait of 10 s on it opened a level there
  // (audit MULTI-13). A climb walked is a level once it is walked on at its height, as a floor is
  // and a landing is not, or left the other way (update_in_transition); a ride, where the robot
  // stands in the cabin, is one when it settles (ADR-0136).
  const bool walked_on =
      acc_.plateau_since != 0 && acc_.s_h - acc_.plateau_h0 >= cfg_.plateau_travel_m;
  // A ride (a cabin: the barometer or the IMU measured what the odometry did not follow) stops at
  // no landing half-way: its height is a level whatever the prior, which informs and does not veto.
  // An IMU ride of 4.4 m with a 3.0 m prior was dropped as no floor change, one floor for two and
  // 38 false loops (re-audit MULTI-01); with a barometer the transition never closed (MULTI-12).
  // It is said, since the prior is then likely wrong (ADR-0158).
  const bool ride = ride_measured(s, altitude_ - acc_.alt0);
  const bool level_change = valid_level_change(dz) || (ride && measured_level_change(dz));
  if (forced || (level_change &&
                 (!landing_possible(dz, altitude_ - acc_.alt0) || walked_on || left_plateau))) {
    if (!forced && !valid_level_change(dz))
      log_->log(LogLevel::Warn,
                strprintf("floors: a ride of %.2f m, not a whole number of floors of "
                          "floor_height_prior (%.2f m): taken as measured. Set "
                          "multifloor.floor_height_prior to the building's storey height",
                          dz, cfg_.floor_height_prior.value_or(0.0)));
    return close_transition(s);
  }
  if (level_change) acc_.settled_alt = altitude_;
  // A plateau lived on (a stair landing lasts a few seconds, a floor is walked on) is a level from
  // plateau_min_change up; below it, the floor left. A hand-held rig picked up slowly while its
  // bearer walked off, which no lift detection saw, kept its transition open for the walk and the
  // stairs that followed, which then closed as one ramp. Its height is the device's: taken out, as
  // a lift's (ADR-0076), or a lift detected later is counted against it (ADR-0082).
  if (lived_on(s)) {
    // A hand-held rig: the floor its LiDAR sees under it tells the device's height from the floor's
    // (ADR-0076). Still the floor it left, the device was picked up or put down, which a lift
    // detection may miss (slow, or put on the floor): the floor left, whatever the height. Moved
    // with it, the floor changed.
    bool floor_kept = false, floor_moved = false;
    const auto g = ground_now();
    if (cfg_.handheld_platform && acc_.ground0 && g) {
      constexpr double kFloorKept = 0.4;  // m, as a lift's
      floor_kept = std::abs(*g - *acc_.ground0) <= kFloorKept;
      floor_moved = !floor_kept;
    }
    if (debug_channel("FLOORS"))
      log_->log(
          LogLevel::Debug,
          strprintf("plateau: dz=%.3f ground0=%s ground=%s kept=%d moved=%d", dz,
                    acc_.ground0 ? strprintf("%.2f", *acc_.ground0).c_str() : "none",
                    g ? strprintf("%.2f", *g).c_str() : "none", int(floor_kept), int(floor_moved)));
    if (!floor_kept) {
      // What the transition gained while walked at a floor's slope is the odometry's drift, not a
      // climb: a hand-held rig went 0.46 m up a few steps, then the LiDAR odometry crept 0.73 m up
      // over 45 m of flat corridor, and the plateau closed as a level 1.19 m up (GEODE Stairs_Beta,
      // ADR-0161). The level's height, if it is one, is still the transition's.
      // Only drift along the climb is taken out, and never more than the climb: drift the other way
      // made a 0.90 m plateau 1.07 m climbed and a false level (S17, seed 1012).
      const double creep = acc_.creep * dz > 0
                               ? std::copysign(std::min(std::abs(acc_.creep), std::abs(dz)), dz)
                               : 0.0;
      const double climbed = dz - creep;
      // A lower one is a level too where one is known: within a quarter of the way there, back on a
      // mezzanine 1.1 m up by a ramp measured 0.95 m (ADR-0236).
      const double left = levels_.at(static_cast<size_t>(floor_));
      const bool known = std::any_of(levels_.begin(), levels_.end(), [&](const double& l) {
        return l != left && std::abs(climbed - (l - left)) <= 0.25 * std::abs(l - left) &&
               linked(floor_, static_cast<FloorId>(&l - levels_.data()));
      });
      if (known || std::abs(climbed) >= cfg_.plateau_min_change) return close_transition(s, true);
      if (std::abs(dz) >= cfg_.plateau_min_change && !std::exchange(acc_.drift_told, true))
        log_->log(
            LogLevel::Info,
            strprintf("a plateau %.2f m from the floor left, %.2f m of it gained walking at a "
                      "floor's slope (the odometry's drift): not a level",
                      dz, creep));
      // Below plateau_min_change, reached at a ramp's slope, the plateau is a landing on the way (a
      // gentle ramp's, 0.9 m up over 15 m), and the transition goes on to the floor it reaches:
      // closed there, the climb that followed was measured from the landing and fell short of a
      // level. So is it for a robot, whose sensor keeps its height. A device picked up rises
      // steeper than any ramp (0.5 m over a metre or two walked).
      constexpr double kRampMaxSlope = 0.27;  // tan(15 deg): building ramps stay under 10 deg
      constexpr double kNear = 0.1;           // m under the peak: the rise reached it
      // The rise to the plateau: its highest point (drift may since have lowered the plateau) and
      // the run from the departure to where it first came within kNear of it.
      double peak = 0;
      for (const auto& pr : acc_.profile) peak = std::max(peak, std::abs(pr.second - acc_.alt0));
      double rise_run = acc_.s_h;
      for (const auto& [run, alt] : acc_.profile)
        if (std::abs(alt - acc_.alt0) >= peak - kNear) {
          rise_run = run;
          break;
        }
      const double rise = std::max(0.0, peak - cfg_.depart_dz);
      const bool lifted = rise > kRampMaxSlope * std::max(rise_run, 0.1);
      if (!cfg_.handheld_platform || (!floor_moved && !lifted)) return ev;
      if (floor_moved) return end_on_floor(s, dz);
    }
    shift_altitude(dz);
    altitude_ -= dz;
    return end_on_floor(s, 0.0);
  }
  return ev;
}

bool FloorManager::revise_arrival(FloorId level) {
  if (state_ != FloorState::OnFloor || level < 0 || level != near_level_ ||
      static_cast<size_t>(floor_) + 1 != levels_.size())
    return false;
  levels_.pop_back();
  level_parent_.pop_back();
  level_var_.pop_back();
  level_guess_.erase(floor_);
  floor_ = level;
  near_level_ = -1;
  return true;
}

FloorEvent FloorManager::end_on_floor(const FloorSample& s, double dz) {
  // Said as a transition that ended on its own floor, so that the keyframes taken meanwhile join
  // that floor (before 2026-11-04 nothing was said and they were left out).
  FloorEvent ev;
  state_ = FloorState::OnFloor;
  ref_alt_ = plain_ref_ = altitude_;
  baro_ref_ = s.baro_height;
  ev.kind = FloorEvent::Kind::TransitionEnded;
  ev.type = TransitionType::Unknown;
  ev.from = ev.to = floor_;
  ev.delta_z = dz;
  ev.continuous_tracking = true;
  return ev;
}

bool FloorManager::ride_braked() const {
  // Braked: the cabin lost the speed it gained, no less and no more. A brake far stronger than the
  // push is no cabin stopping (a rig handled in a cabin standing: 0.66 m/s pushed, 1.36 braked, a
  // 2.1 m ride and a level; the rides measured brake within 0.9-1.3 times their push).
  return acc_.ride_push >= kRideMinSpeed && acc_.ride_brake >= kBrakeShare * acc_.ride_push &&
         acc_.ride_brake <= acc_.ride_push / kBrakeShare;
}

FloorEvent FloorManager::finish() {
  if (state_ != FloorState::InTransition || !started_) return {};
  // A ride the IMU measures, the odometry seeing none, still unbraked when the run ends (ADR-0152):
  // its height is the accelerometer's double integral without the zero-velocity update of its
  // brake, which takes out its bias. Not a floor change: a hand-held recording that ended with the
  // rig carried took 19.8 m down from it, and a level.
  // Nor one whose height the IMU's gaps leave unknown by more than a storey: nothing of the floor
  // it would reach is mapped (ADR-0239).
  constexpr double kStorey = 2.2;  // m
  // Whether the last sample has the IMU's or falls in one of its gaps (ADR-0249).
  if (acc_.unobserved && !acc_.had_baro && acc_.last_ride_stamp != 0 &&
      (!ride_braked() || ride_gap_sigma(acc_.imu_onset, last_sample_.stamp) > kStorey)) {
    if (debug_channel("FLOORS"))
      log_->log(LogLevel::Debug,
                "the run ends during a ride the IMU has not seen brake, or not measured: no ride");
    // The storey the odometry climbed in the same transition stands: 6.9 m of stairs, then a jolt
    // on the floor they reach.
    if (!last_sample_.tracking_ok || std::abs(altitude_ - acc_.alt0) < kStorey)
      return end_on_floor(last_sample_, 0.0);
    drop_ride();
  }
  return decide_transition(last_sample_, /*forced=*/true);
}

FloorEvent FloorManager::mark_floor_change(TransitionType type, FloorId target, bool below) {
  FloorEvent ev;
  const FloorId from = floor_;
  FloorId to = target;
  // A target that is no level opened a new one above (audit MULTI-07): the caller is told instead.
  if (to >= 0 && static_cast<size_t>(to) >= levels_.size()) return ev;
  const double step = cfg_.floor_height_prior ? *cfg_.floor_height_prior : cfg_.min_vertical_change;
  if (to < 0) {
    levels_.push_back(levels_.at(static_cast<size_t>(from)) + (below ? -step : step));
    level_parent_.push_back(from);
    level_var_.push_back(0.0);
    to = static_cast<FloorId>(levels_.size() - 1);
  }
  // The operator says the robot is now on `to`: continue the altitude from that level.
  const double new_alt = levels_.at(static_cast<size_t>(to));
  ev.kind = FloorEvent::Kind::TransitionEnded;
  ev.type = type;
  ev.from = from;
  ev.to = to;
  ev.delta_z = new_alt - levels_.at(static_cast<size_t>(from));
  ev.continuous_tracking = false;
  ev.needs_frontend_reset = true;
  ev.reset_dz = new_alt - altitude_;
  altitude_offset_ += new_alt - altitude_;
  altitude_ = new_alt;
  floor_ = to;
  state_ = FloorState::OnFloor;
  ref_alt_ = plain_ref_ = arrival_alt_ = altitude_;
  arrival_rise_ = 0.0;
  alt_hist_.clear();
  slope_win_.clear();
  climbing_long_ = false;
  climbing_ = false;
  return ev;
}

}  // namespace strataslam
