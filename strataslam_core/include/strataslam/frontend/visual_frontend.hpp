#pragma once

#include <memory>
#include <optional>
#include <vector>

#include "strataslam/frontend/frontend.hpp"
#include "strataslam/frontend/visual_tracker.hpp"

namespace strataslam {

/// Data of the last keyframe that the backend and place recognition need.
struct VisualKeyframeData {
  std::vector<RgbKeypoint> keypoints;
  std::vector<std::optional<Eigen::Vector3d>> p_cam;  ///< camera-frame 3D point per keypoint
  std::vector<Eigen::Vector3f> cloud;                 ///< subsampled depth cloud, optical frame
  CameraIntrinsics K;
  size_t camera = 0;  ///< which one (CameraView)
  /// Where the camera was at the keyframe's stamp, base frame.
  gtsam::Pose3 T_base_cam;
  /// The other cameras' at the same keyframe, each with its cloud in its own optical frame.
  std::vector<VisualKeyframeData> others;
};

struct VisualFrontendConfig {
  VisualTrackerConfig tracker;
  int cloud_stride = 8;  ///< pixels between depth samples in the keyframe cloud
  /// With an IMU: largest roll/pitch difference from its gravity that the tracking may keep (about
  /// the gravity error of an IMU on a moving body).
  double max_tilt_error_deg = 2.0;
  /// With an external odometry: a frame whose motion differs from the odometry's by more than
  /// `veto_m` plus `veto_ratio` of the step, or by more than `veto_deg` of rotation, is a wrong
  /// solution (about what wheel odometry can err in one frame, plus the PnP noise): the odometry
  /// carries it.
  double veto_m = 0.02, veto_ratio = 0.1, veto_deg = 1.0;
  /// The body runs on the ground: with several cameras it does not climb out of its floor plane.
  bool on_ground = false;
};

/// RGB-D odometry frontend: depth back-projection, local-map tracking, keyframe selection. With
/// more than one camera (`T_base_extra_cameras`) every frame is a RigFrame: one local map and one
/// pose, to which each camera brings what it sees (ADR-0242).
class VisualFrontend final : public OdometryFrontend {
 public:
  VisualFrontend(const VisualFrontendConfig& config, const gtsam::Pose3& T_base_camera,
                 const std::vector<gtsam::Pose3>& T_base_extra_cameras = {});
  ~VisualFrontend() override;

  FrontendResult process(const SensorFrame& frame) override;
  TrackingQuality quality() const override;
  void reset(const gtsam::Pose3& T_init) override;
  void moved(const gtsam::Pose3& M) override;
  void request_keyframe() override;

  void place_extra_camera(size_t i, const gtsam::Pose3& T_base_camera);

  const VisualKeyframeData& last_keyframe() const;
  /// What the tracker did with each keypoint of the last frame (empty before the map starts); with
  /// several cameras, of the one that leads.
  const std::vector<KeypointUse>& last_keypoint_use() const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace strataslam
