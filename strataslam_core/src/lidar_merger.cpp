#include "strataslam/sensors/lidar_merger.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace strataslam {

Timestamp sweep_end(const LidarScan& scan) {
  if (scan.time_offsets_s.empty()) return scan.stamp;
  const float last = *std::max_element(scan.time_offsets_s.begin(), scan.time_offsets_s.end());
  return scan.stamp + static_cast<Timestamp>(std::llround(1e9 * std::max(0.0f, last)));
}

LidarMerger::LidarMerger(size_t n_extras) : extras_(n_extras) {}

void LidarMerger::clock_back() {
  for (auto& e : extras_) e = Extra{};
  held_.clear();
  last_end_.reset();
  last_stamp_.reset();
  primary_end_.reset();
  primary_start_.reset();
}

std::optional<Timestamp> LidarMerger::clock_apart(size_t i) const {
  const Extra& e = extras_.at(i);
  if (!e.before || !e.after) return std::nullopt;
  const Timestamp ahead = (*e.before + *e.after) / 2;
  if (std::abs(ahead) <= kClocksApart) return std::nullopt;
  return ahead;
}

std::vector<LidarScan> LidarMerger::primary(const LidarScan& scan) {
  const auto step = primary_stamps_.add(scan.stamp);
  if (step == StampWatch::Step::Drop) return {};
  if (step == StampWatch::Step::Back) clock_back();
  if (last_stamp_ && scan.stamp <= *last_stamp_) {
    ++overtaken_;  // the extras led past it: a scan never goes back in time
    return {};
  }
  if (primary_start_ && scan.stamp > *primary_start_ && scan.stamp - *primary_start_ <= kMaxSpan)
    primary_period_ = scan.stamp - *primary_start_;  // not across a silence
  primary_start_ = scan.stamp;
  primary_end_ = sweep_end(scan);
  silent_ = false;
  primary_heard_ = true;
  for (auto& e : extras_) {
    if (e.since_primary) e.before = *e.end - *primary_end_;
    e.since_primary.reset();
  }
  // The sweep before goes now, with what came: an extra that lags a sweep is not waited for more.
  std::vector<LidarScan> out = release(true);
  held_.push_back(scan);
  for (auto& s : release(false)) out.push_back(std::move(s));
  return out;
}

std::vector<LidarScan> LidarMerger::extra(size_t i, const LidarScan& scan) {
  if (i >= extras_.size()) return {};
  Extra& e = extras_[i];
  const auto step = e.stamps.add(scan.stamp);
  if (step == StampWatch::Step::Drop) return {};
  if (step == StampWatch::Step::Back) {
    // The primary silent, no sweep of its own will say so.
    if (silent_) clock_back();
    const StampWatch stamps = e.stamps;
    e = Extra{};
    e.stamps = stamps;
  }
  if (scan.points.empty()) return {};  // covered, or nothing in range: as if it had not spoken
  const bool timed = scan.time_offsets_s.size() == scan.points.size();
  const bool lit = scan.intensities.size() == scan.points.size();
  e.intensities = e.intensities && lit;
  for (size_t k = 0; k < scan.points.size(); ++k) {
    const Timestamp t =
        scan.stamp +
        (timed ? static_cast<Timestamp>(std::llround(1e9 * scan.time_offsets_s[k])) : 0);
    if (last_end_ && t <= *last_end_) {
      ++late_;
      continue;
    }
    e.pending.push_back({scan.points[k], t, lit ? scan.intensities[k] : 0.0f});
  }
  const Timestamp end = sweep_end(scan);
  if (!e.end || end > *e.end) e.end = end;
  if (!e.since_primary) {
    e.since_primary = e.end;
    if (primary_end_) e.after = *e.end - *primary_end_;
  }
  // Bounded: what no scan could take any more goes.
  const auto old = std::remove_if(e.pending.begin(), e.pending.end(),
                                  [&](const Point& p) { return p.t + kKeep < *e.end; });
  late_ += static_cast<size_t>(e.pending.end() - old);
  e.pending.erase(old, e.pending.end());

  std::vector<LidarScan> out = release(false);
  if (!held_.empty()) return out;
  // The primary silent: the first extra speaking leads.
  const Timestamp silence = std::max(kSilentMin, kSilentPeriods * primary_period_);
  silent_ = primary_heard_ && *e.since_primary + silence < end;
  if (!silent_) return out;
  for (size_t k = 0; k < extras_.size(); ++k) {
    if (clock_apart(k) || !waited_for(k, end)) continue;
    if (k == i) {
      LidarScan led = merge(nullptr, end);
      if (!led.points.empty()) out.push_back(std::move(led));
    }
    break;
  }
  return out;
}

std::vector<LidarScan> LidarMerger::flush() {
  std::vector<LidarScan> out = release(true);
  // What the extras have left after the last scan, while they lead.
  if (silent_) {
    Timestamp until = std::numeric_limits<Timestamp>::min();
    for (const auto& e : extras_)
      if (e.end) until = std::max(until, *e.end);
    LidarScan led = merge(nullptr, until);
    if (!led.points.empty()) out.push_back(std::move(led));
  }
  return out;
}

bool LidarMerger::waited_for(size_t i, Timestamp until) const {
  const Extra& e = extras_[i];
  return !clock_apart(i) && e.end && *e.end + kLive >= until;
}

std::vector<LidarScan> LidarMerger::release(bool all) {
  std::vector<LidarScan> out;
  while (!held_.empty()) {
    const Timestamp until = sweep_end(held_.front());
    bool ready = all;
    if (!ready) {
      ready = true;
      for (size_t i = 0; i < extras_.size(); ++i)
        if (const auto& end = extras_[i].end; end && waited_for(i, until) && *end < until)
          ready = false;
    }
    if (!ready) break;
    out.push_back(merge(&held_.front(), until));
    held_.erase(held_.begin());
  }
  return out;
}

LidarScan LidarMerger::merge(const LidarScan* lead, Timestamp until) {
  std::vector<Point> taken;
  bool lit = lead ? lead->intensities.size() == lead->points.size() : true;
  bool any_extra = false;
  for (size_t i = 0; i < extras_.size(); ++i) {
    Extra& e = extras_[i];
    if (clock_apart(i)) {  // its times say nothing of when its points were measured
      late_ += e.pending.size();
      e.pending.clear();
      continue;
    }
    auto cut = std::stable_partition(e.pending.begin(), e.pending.end(),
                                     [until](const Point& p) { return p.t <= until; });
    if (cut != e.pending.begin()) {
      any_extra = true;
      lit = lit && e.intensities;
    }
    for (auto it = e.pending.begin(); it != cut; ++it) {
      if (it->t + kMaxSpan < until)
        ++late_;  // before the first scan, or older than a sweep could be
      else
        taken.push_back(*it);
    }
    e.pending.erase(e.pending.begin(), cut);
  }
  LidarScan out;
  if (!lead && taken.empty()) return out;  // no scan: nothing goes past
  if (lead && !any_extra) {
    out = *lead;
  } else {
    // Timed when the lead is (or, leading themselves, always): the deskew follows each point.
    const bool timed = lead ? lead->time_offsets_s.size() == lead->points.size() : true;
    // Untimed, the scan is at the lead's stamp: the extras' times are not kept.
    Timestamp start = lead ? lead->stamp : std::numeric_limits<Timestamp>::max();
    if (timed)
      for (const auto& p : taken) start = std::min(start, p.t);
    out.stamp = start;
    const size_t n = (lead ? lead->points.size() : 0) + taken.size();
    out.points.reserve(n);
    if (timed) out.time_offsets_s.reserve(n);
    if (lit) out.intensities.reserve(n);
    const auto offset = [start](Timestamp t) { return static_cast<float>(1e-9 * (t - start)); };
    if (lead) {
      const bool lead_timed = lead->time_offsets_s.size() == lead->points.size();
      for (size_t k = 0; k < lead->points.size(); ++k) {
        out.points.push_back(lead->points[k]);
        if (timed)
          out.time_offsets_s.push_back(offset(lead->stamp) +
                                       (lead_timed ? lead->time_offsets_s[k] : 0.0f));
        if (lit) out.intensities.push_back(lead->intensities[k]);
      }
    }
    for (const auto& p : taken) {
      out.points.push_back(p.p);
      if (timed) out.time_offsets_s.push_back(offset(p.t));
      if (lit) out.intensities.push_back(p.intensity);
    }
  }
  last_stamp_ = out.stamp;
  last_end_ = std::max(last_end_.value_or(std::numeric_limits<Timestamp>::min()),
                       std::max(until, sweep_end(out)));
  return out;
}

}  // namespace strataslam
