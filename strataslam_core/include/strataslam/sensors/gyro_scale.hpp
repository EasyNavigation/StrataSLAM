#pragma once

#include <Eigen/Core>
#include <cstddef>
#include <optional>
#include <vector>

namespace strataslam {

/// A gyroscope that reads every turn a few percent short or long, told from the turns the LiDAR's
/// own registration measures (ADR-0261).
///
/// Each stretch in which the body turned kTurnDeg net gives what the gyroscope read of its turn, in
/// two ways, the one's turn along the other's axis and back: whatever the registration does of its
/// own, a hand's sway that it smooths or a slip, pulls the two apart, and only what both leave off
/// right counts. One stretch says little still. In a cabin, or with the bearer standing against the
/// LiDAR, the registration turns wrong by any amount and for a minute on end: a stretch beyond
/// kApart is one of those and does not count, and while they are the most nothing is said. Of the
/// rest the median is taken, with its error by their spread, and the gyroscope is called wrong only
/// if it is off by more than kOff even three of those errors nearer to right. Once it is, that
/// first estimate, good to a percent or three, follows the median as the stretches add up.
class GyroScale {
 public:
  static constexpr double kOff = 0.03;      ///< a sound one is within 1 %
  static constexpr double kStep = 0.005;    ///< and once wrong, what is worth correcting
  static constexpr double kApart = 0.75;    ///< or its inverse: the registration's error
  static constexpr double kTurnDeg = 20.0;  ///< net, of a stretch
  static constexpr double kStretchS = 5.0;  ///< a stretch without that turn is dropped
  static constexpr size_t kStretches = 8;   ///< the fewest that say anything
  static constexpr double kGapS = 0.5;      ///< between scans: the stretch starts again

  /// A scan's turn since the one before, `dt` seconds, as rotation vectors in the base frame: the
  /// gyroscope's, its bias off, and the registration's own. What the gyroscope reads of a turn
  /// (0.9: 10 % short), when this scan makes it surely wrong, or once it was, when it is still off
  /// by kStep; `rescale` is expected then.
  std::optional<double> add(double dt, const Eigen::Vector3d& gyro, const Eigen::Vector3d& lidar);
  /// The gyroscope's turns come multiplied by `k` from now on.
  void rescale(double k);

 private:
  Eigen::Vector3d gyro_ = Eigen::Vector3d::Zero(), lidar_ = Eigen::Vector3d::Zero();
  double seconds_ = 0;
  struct Stretch {
    double low = 1, high = 1;  // gyroscope over LiDAR, along the LiDAR's turn and along its own
  };
  double read_of(const Stretch& s) const;
  std::vector<Stretch> stretches_;
  size_t apart_ = 0;    // those beyond kApart
  bool wrong_ = false;  // called wrong already
};

}  // namespace strataslam
