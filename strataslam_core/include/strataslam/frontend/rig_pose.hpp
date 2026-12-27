#pragma once

#include <gtsam/geometry/Pose3.h>

#include <Eigen/Core>
#include <optional>
#include <vector>

#include "strataslam/sensors/measurements.hpp"

namespace strataslam {

/// One camera of the rig: its intrinsics and where it was in the base frame at the rig's stamp.
struct RigCamera {
  CameraIntrinsics K;
  gtsam::Pose3 T_base_cam;
  double pixel_scale = 1.0;  ///< the pixel thresholds' factor for its focal length
  size_t id = 0;             ///< which one it is: the order changes from frame to frame
};

/// A landmark seen by one of the cameras.
struct RigMatch {
  size_t camera = 0;                     ///< into the rig's cameras
  Eigen::Vector3d point;                 ///< the landmark, in the object (odometry) frame
  Eigen::Vector2d pixel;                 ///< where that camera saw it
  std::optional<Eigen::Vector3d> p_cam;  ///< and measured it, in the camera's frame
};

struct RigPoseConfig {
  double reprojection_px = 3.0;
  int iterations = 200;
  double pixel_sigma = 0.7;
  double depth_sigma_coeff = 0.003, depth_sigma_floor = 0.01;  ///< as VisualTrackerConfig
  double reach_m = 0.0, reach_rad = 0.0;  ///< how far from the guess the pose may be; 0: anywhere
};

struct RigPose {
  bool ok = false;
  gtsam::Pose3 T_obj_base;
  std::vector<int> inliers;  ///< indices into the matches
};

/// The base's pose from what every camera sees, together (ADR-0242): a consensus over the matches
/// of all of them, so a few in each camera, too few for any alone, are enough. The guess is tried
/// first; then three measured points at a time, of any cameras. Each better hypothesis is refined
/// on its inliers by their pixels and depths.
RigPose solve_rig_pose(const std::vector<RigMatch>& matches, const std::vector<RigCamera>& cameras,
                       const gtsam::Pose3& T_obj_base_guess, const RigPoseConfig& cfg);

}  // namespace strataslam
