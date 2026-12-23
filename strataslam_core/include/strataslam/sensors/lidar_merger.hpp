#pragma once

#include <cstddef>
#include <optional>
#include <vector>

#include "strataslam/sensors/measurements.hpp"
#include "strataslam/sensors/stamp_watch.hpp"

namespace strataslam {

/// Merges the sweeps of more 3D LiDARs into the primary's (`sensors.lidar.extra_topics`,
/// ADR-0195). Every sweep comes with its points already in the primary's frame. Each point keeps
/// its own time: an extra sweep is cut at the end of the primary's, and what comes after waits for
/// the next one, so no point is in two scans and none is older than the scan before. A primary's
/// sweep waits until every extra that is speaking has reached its end, or until the next primary
/// sweep; while the primary is silent (`kSilentPeriods` of its period, at least `kSilentMin`, of an
/// extra's sweeps with none of the primary's between them), the extras lead: each sweep of the
/// first one speaking is a scan. An extra whose clock is not the primary's never leads.
class LidarMerger {
 public:
  explicit LidarMerger(size_t n_extras);

  /// The primary's sweep. Returns the scans ready, in order.
  std::vector<LidarScan> primary(const LidarScan& scan);
  /// Extra `i`'s sweep. Returns the scans ready, in order.
  std::vector<LidarScan> extra(size_t i, const LidarScan& scan);
  /// Every sweep held (the end of a bag).
  std::vector<LidarScan> flush();

  /// The extras lead: the primary has been silent.
  bool primary_silent() const { return silent_; }
  /// Extra points dropped: they came after the scan they belong to had gone, or more than
  /// `kMaxSpan` before the end of the scan they would join.
  size_t late_points() const { return late_; }
  /// Primary sweeps dropped: they came after the extras had led past them.
  size_t overtaken() const { return overtaken_; }
  /// Extra `i`'s clock against the primary's (ns, ahead positive) when it is not the same one: more
  /// than `kClocksApart` between their sweeps as they come, on average. Its points join no scan.
  std::optional<Timestamp> clock_apart(size_t i) const;

  static constexpr Timestamp kSilentMin = 300'000'000;  // ns
  static constexpr int kSilentPeriods = 3;
  static constexpr Timestamp kLive =
      1'000'000'000;  // ns: an extra quiet this long is not waited for
  /// ns: the most a scan spans; extra points older than this before its end are dropped.
  static constexpr Timestamp kMaxSpan = 500'000'000;
  /// ns an extra's points wait at most for a scan to take them.
  static constexpr Timestamp kKeep = 2'000'000'000;
  /// ns: more than the way here takes.
  static constexpr Timestamp kClocksApart = 300'000'000;

 private:
  struct Point {
    Eigen::Vector3f p;
    Timestamp t;
    float intensity;
  };
  struct Extra {
    std::vector<Point> pending;
    std::optional<Timestamp> end;  ///< the last point's time so far
    StampWatch stamps;
    /// Its end at its first sweep since the primary's last one: its own clock measures the
    /// primary's silence, whatever lies between the two clocks and their ways here.
    std::optional<Timestamp> since_primary;
    /// Its last end over the primary's, as the primary's sweep comes and as its own next one does:
    /// on one clock they lie on either side of 0, a period apart, whatever the phase between them.
    std::optional<Timestamp> before, after;
    bool intensities = true;  ///< every sweep so far had them
  };

  /// The scan of `lead` (the primary's, or none in failover) with the pending extra points up to
  /// `until`.
  LidarScan merge(const LidarScan* lead, Timestamp until);
  std::vector<LidarScan> release(bool all);
  bool waited_for(size_t i, Timestamp until) const;
  /// The primary's clock went back: nothing kept by the old one holds.
  void clock_back();

  std::vector<Extra> extras_;
  StampWatch primary_stamps_;
  std::vector<LidarScan> held_;          ///< primary sweeps waiting for the extras
  std::optional<Timestamp> last_end_;    ///< the end of the last scan given
  std::optional<Timestamp> last_stamp_;  ///< the stamp of the last scan given
  std::optional<Timestamp> primary_end_;
  std::optional<Timestamp> primary_start_;
  Timestamp primary_period_ = 100'000'000;  // ns
  bool primary_heard_ = false;
  bool silent_ = false;
  size_t late_ = 0;
  size_t overtaken_ = 0;
};

/// The time of the last point of a sweep: its stamp plus its largest offset.
Timestamp sweep_end(const LidarScan& scan);

}  // namespace strataslam
