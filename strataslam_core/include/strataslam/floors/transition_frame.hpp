#pragma once

#include <gtsam/geometry/Pose3.h>

#include <array>
#include <optional>

namespace strataslam {

/// The odometry's frame during a floor transition, from its start (ADR-0086). A frontend restart
/// in it (an elevator's, at the depart and at the arrival) starts from the pose the graph
/// corrected, not from the odometry's own, so poses recorded before it lie in another frame.
struct TransitionFrame {
  /// Takes a pose recorded before the transition started to the frame the odometry tracks in now.
  gtsam::Pose3 change;
  /// The body when the transition started, in the frame of now.
  gtsam::Pose3 start;

  /// The frontend restarted: the body, at `before` in the old frame, is at `after` in the new one.
  void restarted(const gtsam::Pose3& before, const gtsam::Pose3& after);
  /// The odometry's frame moved by `M`, and the poses recorded since its last restart with it.
  void moved(const gtsam::Pose3& M);
};

/// Pose4 (yaw, x, y, z) of the body at `after` relative to `before`, in gravity-aligned (yaw only)
/// frames as Pose4 and the fusion assume: expressed in the tilted body frame of a keyframe that
/// stands on the foot of a ramp, the climb would leak into x. `before` was recorded in the frame
/// the transition started in and `frame` takes it to the one `after` is in (none: the same frame).
/// `dz`, when a sensor measured the height change, replaces the odometry's.
std::array<double, 4> transition_relative(const gtsam::Pose3& before,
                                          const std::optional<TransitionFrame>& frame,
                                          const gtsam::Pose3& after, std::optional<double> dz);

}  // namespace strataslam
