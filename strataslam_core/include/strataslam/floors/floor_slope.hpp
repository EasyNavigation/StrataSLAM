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
  /// Up in the odometry frame, by the walls of the last metres; empty unless they tell it both ways
  /// and agree, with the floor in sight (on a stair the scans slip on the treads).
  std::optional<Eigen::Vector3d> up() const;
  /// The odometry's frame moved: what stood at `p` stands at `M * p`.
  void moved(const gtsam::Pose3& M);

 private:
  struct Walls {
    Eigen::Vector2d at;
    Eigen::Matrix2d A;            // what the walls' normals tell of the vertical's lean, and
    Eigen::Vector2d b;            // the lean they ask for, by it
    Eigen::Matrix2d agree, seen;  // the normals that agree on it, and all, by their direction
  };
  struct Patch {
    Eigen::Vector3d at, normal;
  };
  struct View {
    std::vector<Eigen::Vector3d> points;
    std::vector<Patch> patches;  // the flat ones around them
  };
  void take_patches(const Eigen::Vector3d& o);

  std::deque<View> views_;  // the last keyframes, odometry frame
  std::deque<Walls> walls_;
  std::optional<Eigen::Vector2d> floor_;  // its gradient in the odometry frame, m/m
};

}  // namespace strataslam
