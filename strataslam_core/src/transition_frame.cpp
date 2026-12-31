#include "strataslam/floors/transition_frame.hpp"

#include <cmath>

#include "strataslam/geometry/pose4.hpp"

namespace strataslam {

void TransitionFrame::restarted(const gtsam::Pose3& before, const gtsam::Pose3& after) {
  const gtsam::Pose3 moved = after * before.inverse();
  change = moved * change;
  start = moved * start;
}

void TransitionFrame::moved(const gtsam::Pose3& M) {
  // Not restarted since: the poses from before the transition are the odometry's too.
  if (!change.equals(gtsam::Pose3(), 1e-12)) change = M * change;
  start = M * start;
}

std::array<double, 4> transition_relative(const gtsam::Pose3& before,
                                          const std::optional<TransitionFrame>& frame,
                                          const gtsam::Pose3& after, std::optional<double> dz) {
  const auto yaw_frame = [](const gtsam::Pose3& T) {
    const auto R = T.rotation().matrix();
    return gtsam::Pose3(gtsam::Rot3::Yaw(heading_of(R)), T.translation());
  };
  const gtsam::Pose3 b = frame ? frame->change * before : before;
  const gtsam::Pose3 rel = yaw_frame(b).between(yaw_frame(after));
  const auto R = rel.rotation().matrix();
  return {heading_of(R), rel.x(), rel.y(), dz ? *dz : rel.z()};
}

}  // namespace strataslam
