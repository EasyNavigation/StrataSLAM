#include "strataslam/floors/transition_frame.hpp"

#include <cmath>

namespace strataslam {

void TransitionFrame::restarted(const gtsam::Pose3& before, const gtsam::Pose3& after) {
  const gtsam::Pose3 moved = after * before.inverse();
  change = moved * change;
  start = moved * start;
}

std::array<double, 4> transition_relative(const gtsam::Pose3& before,
                                          const std::optional<TransitionFrame>& frame,
                                          const gtsam::Pose3& after, std::optional<double> dz) {
  const auto yaw_frame = [](const gtsam::Pose3& T) {
    const auto R = T.rotation().matrix();
    return gtsam::Pose3(gtsam::Rot3::Yaw(std::atan2(R(1, 0), R(0, 0))), T.translation());
  };
  const gtsam::Pose3 b = frame ? frame->change * before : before;
  const gtsam::Pose3 rel = yaw_frame(b).between(yaw_frame(after));
  const auto R = rel.rotation().matrix();
  return {std::atan2(R(1, 0), R(0, 0)), rel.x(), rel.y(), dz ? *dz : rel.z()};
}

}  // namespace strataslam
