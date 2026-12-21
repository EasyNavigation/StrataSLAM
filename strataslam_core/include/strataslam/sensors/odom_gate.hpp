#pragma once

#include <deque>
#include <optional>
#include <vector>

#include "strataslam/sensors/measurements.hpp"

namespace strataslam {

/// How far an external odometry's pose may leave its own constant-velocity prediction (ADR-0185).
struct OdomJumpGateConfig {
  double max_accel = 20.0;         ///< m/s^2: two g, above any robot's own
  double margin_m = 0.5;           ///< m on top of max_accel dt^2 / 2: the odometry's noise
  double max_ang_accel = 20.0;     ///< rad/s^2
  double margin_rad = 0.35;        ///< rad (20 deg) on top of max_ang_accel dt^2 / 2
  double step_confirm_s = 0.5;     ///< s a jump must hold to be a reset of the odometry
  double velocity_window_s = 0.2;  ///< s the velocity of the prediction is measured over
};

/// Gates an external odometry's poses on their own motion: a pose further from the
/// constant-velocity prediction of the poses before it than any acceleration makes (`max_accel`,
/// `margin_m`, and the same for the rotation) is a jump. Its poses are held. If the odometry comes
/// back to its track, the jump was a spike and the held poses are dropped; if it goes on from where
/// it jumped for `step_confirm_s`, it was a reset (a driver restarted, a relocalization in the
/// odometry's own frame) and the poses from then on are re-anchored to continue the track: the jump
/// itself is replaced by the predicted motion. A single pose of a wheel odometry 10 m off moved the
/// map by 0.055 times the jump, in silence (re-audit CIERRE-03).
class OdomJumpGate {
 public:
  enum class Outcome { Taken, Held, StepTaken };

  explicit OdomJumpGate(const OdomJumpGateConfig& cfg = {}) : cfg_(cfg) {}
  /// Feeds one pose (stamps increasing); returns the poses to keep, in order, in the gate's frame
  /// (the odometry's own until a reset is taken, re-anchored after one).
  std::vector<OdomMeasurement> update(const OdomMeasurement& m);
  Outcome last_outcome() const { return outcome_; }
  /// Poses held and then dropped as a spike, over the session.
  size_t spikes_dropped() const { return dropped_; }
  /// The last reset taken: how far the odometry jumped from its prediction (m, deg).
  double last_step_m() const { return step_m_; }
  double last_step_deg() const { return step_deg_; }

 private:
  /// Where the kept track predicts the pose at `t` (none: fewer than two poses kept).
  std::optional<gtsam::Pose3> predict(Timestamp t) const;
  /// `q` leaves the prediction `p` (made `dt_s` ahead) further than any motion.
  bool jumped(const gtsam::Pose3& p, const gtsam::Pose3& q, double dt_s) const;
  void keep(const OdomMeasurement& m);

  OdomJumpGateConfig cfg_;
  std::deque<OdomMeasurement> kept_;   // the last poses kept, the gate's frame
  std::vector<OdomMeasurement> held_;  // the odometry's own poses since a jump
  gtsam::Pose3 fix_;                   // the gate's frame from the odometry's
  Outcome outcome_ = Outcome::Taken;
  size_t dropped_ = 0;
  double step_m_ = 0.0, step_deg_ = 0.0;
};

}  // namespace strataslam
