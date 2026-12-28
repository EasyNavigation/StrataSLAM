#pragma once

#include <gtsam/geometry/Pose3.h>

#include <Eigen/Core>
#include <deque>
#include <optional>
#include <vector>

namespace strataslam {

/// The slope of the floor under a LiDAR against the vertical its walls stand by (ADR-0248). A wall
/// is plumb whether the floor it stands on is level or a ramp, so what the floor is off square to
/// the walls is its slope, whatever the odometry climbs and however its attitude or the IMU's is
/// off: on level floors it adds up to 1 to 10 mm per metre walked, where a hand-held LiDAR's
/// odometry drifts by 20 to 60. A stair's treads are level: it says nothing of stairs.
class FloorSlope {
 public:
  /// A keyframe: its cloud, already thinned, in the LiDAR's frame.
  void add(const gtsam::Pose3& T_odom_lidar, const std::vector<Eigen::Vector3f>& cloud);
  void restart() { *this = FloorSlope(); }
  /// The floor's climb per metre along `way` (unit, plan, odometry frame) at the last keyframe.
  /// Empty when the floor was not seen or the walls in sight do not tell the vertical along it: a
  /// bare corridor's say nothing of its own direction.
  std::optional<double> along(const Eigen::Vector2d& way) const;

 private:
  struct Walls {
    Eigen::Vector2d at;
    Eigen::Matrix2d A;  // what the walls' normals tell of the vertical's lean, and
    Eigen::Vector2d b;  // the lean they ask for, by it
  };
  std::deque<std::vector<Eigen::Vector3d>> views_;  // the last keyframes, odometry frame
  std::deque<Walls> walls_;
  std::optional<Eigen::Vector2d> floor_;  // its gradient in the odometry frame, m/m
};

}  // namespace strataslam
