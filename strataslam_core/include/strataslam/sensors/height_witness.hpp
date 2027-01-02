#pragma once

#include <cmath>
#include <deque>
#include <optional>

#include "strataslam/common/types.hpp"

namespace strataslam {

/// What an IMU says of the height a body gained while the odometry was lost (ADR-0281). An IMU that
/// sends is no proof that the floor did not change: stairs climbed on foot, a slow or gentle cabin,
/// or a gap of it at the cabin's push open no ride, and the loss was taken for none. Its vertical
/// acceleration integrated twice between the two moments the odometry saw the body, at which it
/// moved neither up nor down, is a measure, and says how far off it may be.
class HeightWitness {
 public:
  /// One sample of the vertical acceleration, up, gravity taken out (m/s^2).
  void add(Timestamp stamp, double vertical_accel);
  /// The accelerometer reads `scale` times what it did from now on (its mounting was learned): the
  /// samples before are taken to it. <= 0: they do not hold.
  void rescaled(double scale);
  /// The body rolls on wheels: a jolt is the floor's, and the accelerometer does not average it out
  /// as it does a walk's steps.
  void set_rolling(bool rolling) { rolling_ = rolling; }
  /// The clock was set back, or the vertical is measured anew.
  void clear();
  /// The odometry saw the body gain `dz` from `from` to `to`, kLearned apart. What change() is off
  /// it says how much this accelerometer's bias wanders, which its noise does not show: one that
  /// wanders ten times as much as another is 1 m off after 25 s and not 0.1.
  void learn(Timestamp from, Timestamp to, Timestamp now, double dz);

  struct Change {
    double dz = 0.0;     ///< m, up
    double sigma = 0.0;  ///< m
    double noise = 0.0;  ///< m, sigma without what learn() found
    double jolt = 0.0;   ///< m/s^2, how much the body was shaken: steps, not a cabin's push
    /// Over `height` up or down, and not by an error of the measure.
    bool surely_over(double height) const { return std::abs(dz) - 2.0 * sigma > height; }
  };
  /// The height gained from `lost` to `seen`. The odometry saw the body on a floor for a while up
  /// to `lost` and from `seen` to `now`. None with a gap in the samples, or too short a while after
  /// `seen` to know that the body does not go on moving (`settled`).
  std::optional<Change> change(Timestamp lost, Timestamp seen, Timestamp now) const;
  /// Whether `now` is late enough after `seen` for change() to say.
  static bool settled(Timestamp seen, Timestamp now) { return now - seen >= kAfter; }
  /// Whether samples cover [from, to] without a gap that hides a cabin's push.
  bool covers(Timestamp from, Timestamp to) const;

  static constexpr Timestamp kAfter = 1'500'000'000;     ///< ns, looked at after `seen`
  static constexpr Timestamp kBefore = 2'000'000'000;    ///< ns, looked at before `lost`
  static constexpr Timestamp kLearned = 15'000'000'000;  ///< ns, how long learn() looks at

 private:
  static constexpr Timestamp kBin = 50'000'000;        ///< ns
  static constexpr Timestamp kGap = 300'000'000;       ///< ns without samples that hide a push
  static constexpr Timestamp kKeep = 180'000'000'000;  ///< ns
  struct Bin {
    Timestamp from, to;  ///< its first and last samples'
    double sum;
    int n;
  };
  std::deque<Bin> bins_;
  bool rolling_ = false;
  double off2_ = 0.0, told2_ = 0.0;  ///< m^2, by learn(): what it was off, and what change() said
  int learned_ = 0;
  double wander() const;
};

}  // namespace strataslam
