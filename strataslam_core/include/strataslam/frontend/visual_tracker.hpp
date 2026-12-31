#pragma once

#include <gtsam/geometry/Pose3.h>

#include <Eigen/Core>
#include <cstdint>
#include <memory>
#include <optional>
#include <vector>

#include "strataslam/frontend/depth_utils.hpp"
#include "strataslam/frontend/rig_pose.hpp"
#include "strataslam/sensors/measurements.hpp"

namespace strataslam {

/// Focal length (px) at which the pixel thresholds of VisualTrackerConfig hold: a VGA camera
/// (TUM RGB-D, RealSense at 640x480). The same motion and the same calibration errors cover more
/// pixels with a longer focal length (a 720p OAK-D Lite: 1000 px), so the thresholds grow with it
/// (pixel_scale); below it they stay, since the keypoints' own noise does not shrink.
constexpr double kReferenceFocalPx = 525.0;
/// Factor applied to the pixel thresholds of the visual tracking for a camera of intrinsics K.
inline double pixel_scale(const CameraIntrinsics& K) {
  return K.fx > kReferenceFocalPx ? K.fx / kReferenceFocalPx : 1.0;
}

/// Pixel thresholds are for a focal length of kReferenceFocalPx (see pixel_scale).
struct VisualTrackerConfig {
  BackprojectionConfig depth;
  int min_inliers = 30;    ///< below: tracking is Lost, unless
  int few_inliers = 15;    ///< these many are kept and are
  double few_share = 0.7;  ///< this share of the matches (ADR-0247)
  int good_inliers = 80;   ///< at or above: Good (between: Degraded)
  double ransac_reprojection_px = 3.0;
  int ransac_iterations = 200;
  double match_radius_px = 25.0;  ///< guided matching search window
  double wide_radius_px = 90.0;   ///< window after a loss or poor prediction
  int max_hamming = 48;           ///< of 256 bits
  double ratio = 0.8;             ///< best/second-best Hamming ratio inside the window
  int local_map_keyframes = 10;
  int max_new_landmarks = 400;
  double keyframe_translation = 0.25;  ///< m
  double keyframe_rotation_deg = 10.0;
  double keyframe_tracked_ratio =
      0.6;                            ///< new keyframe when tracked points fall below this fraction
  bool refine_landmarks = true;       ///< average landmark positions over successive measurements,
  int landmark_max_obs = 30;          ///< these many, each by its precision (ADR-0246)
  double landmark_pose_sigma = 0.05;  ///< m, of the camera's own place when it measures one
  bool use_depth_in_refinement = true;  ///< joint reprojection + depth residual refinement
  double pixel_sigma = 0.7;             ///< px, reprojection residual weight
  double depth_sigma_coeff =
      0.003;  ///< sigma_z = coeff * z^2 + floor (landmark and measurement noise combined)
  double depth_sigma_floor = 0.01;  ///< m
  int threads = 1;                  ///< several cameras: each one's search in a thread of its own
};

/// Keypoints of one frame with their camera-frame 3D point where the depth is valid.
struct VisualObservation {
  std::vector<RgbKeypoint> keypoints;
  std::vector<std::optional<Eigen::Vector3d>> p_cam;
};

/// Builds the observation by back-projecting keypoints with the depth image.
VisualObservation make_observation(const RgbdFrame& frame, const BackprojectionConfig& cfg);

/// What several cameras saw at one time: a camera and its observation at each place (ADR-0242).
struct RigObservation {
  std::vector<RigCamera> cameras;
  std::vector<VisualObservation> obs;
};

struct PnPCorrespondence {
  Eigen::Vector3d point;  ///< 3D point in the object frame
  Eigen::Vector2d pixel;
};
struct PnPResult {
  bool ok = false;
  gtsam::Pose3 T_cam_obj;    ///< maps object-frame points to the camera frame
  std::vector<int> inliers;  ///< indices into the correspondence list
};
/// PnP with RANSAC followed by Levenberg-Marquardt refinement on the inliers.
PnPResult solve_pnp(const std::vector<PnPCorrespondence>& corr, const CameraIntrinsics& K,
                    const gtsam::Pose3* init_T_cam_obj, double reprojection_px, int iterations);
/// Geometric verification of a visual loop candidate: PnP-RANSAC on the descriptor matches,
/// accepted only with at least `min_inliers` matches and inliers (spec 9.7: 30). Returns T_cam_obj,
/// or nullopt.
std::optional<gtsam::Pose3> verify_loop_pnp(const std::vector<PnPCorrespondence>& corr,
                                            const CameraIntrinsics& K, int min_inliers,
                                            double reprojection_px, int iterations);

/// One matched landmark for the RGB-D refinement: map point, observed pixel and (optionally) the
/// depth measured at that pixel.
struct RgbdMatch {
  Eigen::Vector3d point;  ///< landmark in the object (odometry) frame
  Eigen::Vector2d pixel;
  std::optional<double> depth;  ///< measured z-depth at the keypoint
};
/// Gauss-Newton refinement of T_cam_obj minimizing reprojection error plus, where available, the
/// difference between predicted and measured depth. PnP alone constrains the optical axis poorly;
/// the depth term fixes that axis, which is the direction of travel in a corridor.
gtsam::Pose3 refine_rgbd(const std::vector<RgbdMatch>& matches, const CameraIntrinsics& K,
                         const gtsam::Pose3& init, double pixel_sigma, double depth_sigma_coeff,
                         double depth_sigma_floor, int iterations);

/// Hamming distance between two 256-bit descriptors.
int hamming_distance(const Descriptor& a, const Descriptor& b);

/// What the last tracked frame did with each of its keypoints.
enum class KeypointUse : uint8_t {
  Unmatched,  ///< no landmark matched it (new keyframes turn the strongest ones into landmarks)
  Rejected,   ///< matched, but an outlier of PnP RANSAC, or the frame was lost
  Inlier,     ///< matched and used to estimate the pose
};

/// Local-map visual tracker: guided matching by projection, PnP RANSAC, keyframe landmark map.
class VisualTracker {
 public:
  explicit VisualTracker(const VisualTrackerConfig& config);
  ~VisualTracker();

  void reset();
  /// Moves the map, its frame's: a landmark at `p` is at `M * p`.
  void moved(const gtsam::Pose3& M);
  bool initialized() const;
  size_t map_size() const;

  struct TrackResult {
    bool ok = false;
    gtsam::Pose3 T_odom_cam;
    int matches = 0;
    int inliers = 0;
    bool want_keyframe = false;
  };
  /// Starts the map from this frame at pose `T_odom_cam` (first frame, or after a reset).
  void initialize(const CameraIntrinsics& K, const VisualObservation& obs,
                  const gtsam::Pose3& T_odom_cam);
  /// Tracks a frame against the local map starting from the predicted pose. The body cannot be
  /// farther from it than `reach_m` and `reach_rad` (0: not known): a pose that few matches hold
  /// has to be within.
  TrackResult track(const CameraIntrinsics& K, const VisualObservation& obs,
                    const gtsam::Pose3& predicted_T_odom_cam, bool widen_search,
                    double reach_m = 0.0, double reach_rad = 0.0);
  /// Adds landmarks for the keypoints not matched in the last `track` call and prunes old ones.
  void insert_keyframe(const VisualObservation& obs, const gtsam::Pose3& T_odom_cam);

  // The same with several cameras: one map and one pose, the base's, to which each camera brings
  // what it sees (ADR-0242). A tracker is used one way or the other.
  struct RigTrackResult {
    bool ok = false;
    gtsam::Pose3 T_odom_base;
    int matches = 0;  ///< of all the cameras together, as the inliers
    int inliers = 0;
    bool want_keyframe = false;
  };
  void initialize(const RigObservation& rig, const gtsam::Pose3& T_odom_base);
  RigTrackResult track(const RigObservation& rig, const gtsam::Pose3& predicted_T_odom_base,
                       bool widen_search, double reach_m = 0.0, double reach_rad = 0.0);
  void insert_keyframe(const RigObservation& rig, const gtsam::Pose3& T_odom_base);
  /// Per camera and keypoint of the last rig observation.
  const std::vector<std::vector<KeypointUse>>& last_rig_use() const;

  /// Per keypoint of the last frame given to `initialize` or `track` (empty after `reset`).
  const std::vector<KeypointUse>& last_keypoint_use() const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace strataslam
