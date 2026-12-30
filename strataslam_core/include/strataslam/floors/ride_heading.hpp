#pragma once

#include <deque>
#include <map>
#include <optional>
#include <utility>
#include <vector>

#include "strataslam/common/types.hpp"

namespace strataslam {

/// The turn between two floors across an elevator's ride, by the gyroscope (ADR-0224).
///
/// The scans lose a degree or two of heading while a robot manoeuvres by the cabin's door, and the
/// floor reached hangs from the keyframe at the door. The gyroscope does not lose it, once what it
/// errs by is known:
/// - its rate at rest, measured while the wheels stand still (in the cabin, at the least);
/// - its rate in motion, which is another (0.02 deg/s apart on a Summit XL: 0.8 deg in 40 s);
/// - its scale (the same one reads 0.4 to 0.9 % short: 0.7 deg in a quarter turn).
/// The last two are learned from the turns inside the floors, whose headings the loops hold. The
/// turn is then taken between the headings of the stretch before the ride and of the one after it,
/// not between its two keyframes.
class RideHeading {
 public:
  /// s in motion on either side of the ride whose headings are taken: a robot that waits by the
  /// door has one heading there, however long it waits. With both rates known the error no longer
  /// depends on it from some 30 s on.
  static constexpr double kWindowS = 40.0;
  /// ns, how long a mark is kept to learn from.
  static constexpr Timestamp kMemory = 900'000'000'000;

  /// The body's heading in its floor's graph (rad), at a stamp given to `mark`.
  struct Heading {
    Timestamp stamp = 0;
    double yaw = 0.0;
  };
  /// What the gyroscope errs by.
  struct Error {
    double scale = 0.0;   ///< 0.008 reads 0.8 % short
    double moving = 0.0;  ///< rad/s, its rate in motion
    double rest = 0.0;    ///< rad/s, and with the wheels still
  };

  /// The gyroscope's rate about the base's vertical (rad/s), bias and all, in order of stamp.
  void gyro(Timestamp stamp, double rate);
  /// The rates come multiplied by `k` from now on: what they had turned is, too (ADR-0261).
  void rescale(double k);
  /// The wheels stood still from `from` to `to`, the scans' stamps, in order; before `mark(to)`.
  void still(Timestamp from, Timestamp to);
  /// Keeps what the gyroscope had turned, and the wheels rested, by a scan's stamp.
  void mark(Timestamp stamp);

  /// The heading of the floor reached minus that of the floor left (rad): the turn that takes a
  /// heading in the first's frame to the second's. `runs`: the scans in motion of every stretch
  /// inside one floor up to the ride, each in order, to learn the gyroscope's error from. `before`,
  /// `after`: those within `kWindowS` of the ride. None without the gyroscope across all of it, 5 s
  /// of rest near it, scans enough on either side or stretches enough to learn from.
  std::optional<double> floors_turn(const std::vector<std::vector<Heading>>& runs,
                                    const std::vector<Heading>& before,
                                    const std::vector<Heading>& after) const;

  /// The gyroscope's error, its rate at rest given; none with fewer than 5 stretches of 20 s.
  std::optional<Error> error(const std::vector<std::vector<Heading>>& runs, double rest) const;
  /// rad/s, the gyroscope's rate while the wheels stood still between the two stamps; none with
  /// less than 5 s of it.
  std::optional<double> rest_rate(Timestamp from, Timestamp to) const;

 private:
  struct Turned {
    Timestamp stamp = 0;
    double angle = 0.0;   ///< rad, since the start
    size_t gaps = 0;      ///< in the gyroscope's record until then
    double rested = 0.0;  ///< s the wheels stood still until then (at the marks)
  };
  std::optional<Turned> turned(Timestamp stamp) const;

  std::deque<Turned> record_;  ///< the last minutes, every 20 ms
  Turned now_;
  std::map<Timestamp, Turned> at_;                     ///< at the stamps marked
  std::deque<std::pair<Timestamp, Timestamp>> rests_;  ///< the last minutes
  double rested_ = 0.0;                                ///< s, all of them
};

}  // namespace strataslam
