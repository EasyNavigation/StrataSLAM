#pragma once

#include <gtsam/geometry/Pose3.h>

#include <Eigen/Core>
#include <deque>
#include <optional>
#include <vector>

#include "strataslam/sensors/camera_rig.hpp"
#include "strataslam/sensors/measurements.hpp"

namespace strataslam {

enum class TrackingState { Good, Degraded, Lost };

/// Quality report used by the floor manager and the backend.
struct TrackingQuality {
  TrackingState state = TrackingState::Good;
  int inliers = 0;       ///< visual: PnP inliers; LiDAR: correspondences
  double fitness = 1.0;  ///< LiDAR: inlier fraction of the source points
  double hessian_condition =
      1.0;  ///< LiDAR: max/min eigenvalue of the normalized translation Hessian
  double min_eigenvalue =
      1.0;  ///< LiDAR: smallest normalized translation eigenvalue (0 = degenerate)
  /// LiDAR: how many points of the scan observe its least observed translation and rotation
  /// (ADR-0103): those on a surface facing it within 60 deg (a translation d: |n . d| > 0.5; a
  /// rotation a: the motion a x p it gives the point, the same). A featureless corridor's axis has
  /// a few (the normals' noise), a round room's turn none; a wall or a pillar in view, tens or
  /// more.
  double translation_facing = 1e9, rotation_facing = 1e9;
  /// LiDAR: how many points of the scan face the base's z axis within 60 deg (|n . z| > 0.5): the
  /// floor and the ceiling a ground robot's height is registered on (ADR-0131).
  double up_facing = 1e9;
  /// LiDAR: the scan did not observe the vertical and its height is the IMU's (ADR-0132).
  bool height_from_imu = false;
};

/// One synchronized input for a frontend. Pointers are valid during `process` only.
struct SensorFrame {
  Timestamp stamp = 0;
  const RgbdFrame* rgbd = nullptr;
  /// With several cameras: what each saw, `rgbd` the first one's (ADR-0242).
  const RigFrame* rig = nullptr;
  const LidarScan* lidar = nullptr;
  const OdomMeasurement* odom =
      nullptr;  ///< the robot's own odometry (wheels) at this stamp: a motion prior
  std::optional<Eigen::Vector3d>
      up_base;  ///< up in the base frame from the IMU's gravity: the pose's roll and pitch
  /// `up_base` is known in its angle to the base's z axis but not in its direction about it (a
  /// ground robot's IMU before its heading is learned, ADR-0058): only the size of the tilt bounds.
  bool up_tilt_only = false;
  /// What the base turned since the frontend's last pose, by the gyroscope (in the base frame at
  /// that pose, its heading drift taken out), when the IMU is trusted and covers both stamps.
  std::optional<gtsam::Rot3> gyro_delta;
  /// LiDAR: what the base turned from the scan's stamp to `k * sweep_turn_step` s after it, by
  /// the gyroscope (in the base frame at the stamp), over the whole sweep, when the IMU is trusted
  /// and covers it: each point is turned back to the stamp by it (ADR-0188). Empty: at the scans'
  /// constant velocity.
  std::vector<gtsam::Rot3> sweep_turn;
  double sweep_turn_step = 0.0;  ///< s
  /// m/s^2. The base's acceleration along up, gravity taken out, averaged over the IMU samples
  /// since the frontend's last pose, when the IMU is trusted. Not given for a ground robot: its
  /// base does not leave its floor, and in a cabin the IMU feels the ride.
  std::optional<double> vertical_accel;
};

struct FrontendResult {
  bool valid = false;        ///< a pose was produced
  gtsam::Pose3 T_odom_base;  ///< base pose in the (continuous) odometry frame
  bool is_keyframe = false;
  TrackingQuality quality;
  /// The scan saw a confined space (an elevator cabin): its rotation is the gyroscope's.
  bool confined = false;
  /// Pose increment since the previous result, expressed in the base frame.
  gtsam::Pose3 delta;
  /// LiDAR: the directions of this scan's motion it did not observe (taken from the prediction) or
  /// observed weakly (the registration's weakest translation, when `Degraded`), base frame,
  /// [rot, trans], as a sum of unit projectors (ADR-0103). Empty from a scan the wheels carried.
  std::optional<Eigen::Matrix<double, 6, 6>> unobserved;
  /// LiDAR: how much this scan turned since the one before by the registration alone, whichever of
  /// it and the gyroscope the pose took, and by the gyroscope: rotation vectors, base frame.
  struct Turns {
    double dt = 0;  ///< s
    Eigen::Vector3d gyro, lidar;
  };
  std::optional<Turns> turns;
};

/// Common interface of the odometry frontends (visual, LiDAR, external).
class OdometryFrontend {
 public:
  virtual ~OdometryFrontend() = default;
  virtual FrontendResult process(const SensorFrame& frame) = 0;
  virtual TrackingQuality quality() const = 0;
  /// Clears all local state and restarts at `T_init` (used after tracking loss or floor changes).
  virtual void reset(const gtsam::Pose3& T_init) = 0;
  /// Moves the odometry's frame, the local map and the last pose with it: `T` becomes `M * T`.
  virtual void moved(const gtsam::Pose3&) {}
  /// Makes the next valid frame a keyframe (e.g. right after a floor change, so that the new floor
  /// has a keyframe even when the robot is hovering).
  virtual void request_keyframe() = 0;
};

}  // namespace strataslam
