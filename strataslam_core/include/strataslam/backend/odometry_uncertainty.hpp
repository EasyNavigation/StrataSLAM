#pragma once

#include <gtsam/geometry/Pose3.h>

#include <Eigen/Core>
#include <optional>

#include "strataslam/backend/floor_graph.hpp"
#include "strataslam/frontend/frontend.hpp"

namespace strataslam {

/// How a step's covariance grows for what its scans did not observe (ADR-0103), as a multiple of
/// the nominal one: 1 along what they observed, up to `scale`^2 along the rest. `unobserved` is
/// `FrontendResult::unobserved`'s sum over the step's scans divided by their number. None when they
/// observed every direction.
std::optional<Eigen::Matrix<double, 6, 6>> unobserved_inflation(
    const Eigen::Matrix<double, 6, 6>& unobserved, double scale);

/// The covariance of the odometry's pose in its own frame, since it started: what a consumer of
/// `/strataslam/odometry` weighs it with (ADR-0197). It grows with the motion by the noise the
/// floor's graph gives the same steps (`BackendConfig::odom_sigma_*` per keyframe step), more
/// along what the scans do not observe, and with the time the odometry is lost. A loop closure
/// does not shrink it: it corrects `floor_<k> -> odom`, not the odometry.
///
/// Order [x y z, rotation about x y z], both in the odometry's frame, as nav_msgs/Odometry has it.
class OdometryUncertainty {
 public:
  using Matrix6 = Eigen::Matrix<double, 6, 6>;

  /// `step_trans` (m) and `step_rot` (rad): the motion one keyframe step's noise stands for.
  OdometryUncertainty(const BackendConfig& noise, double step_trans, double step_rot);

  /// The base went from `from` to `to`, tracked. `unobserved` as the frontend gives it (base frame,
  /// [rot, trans]). Standing still adds nothing, however long it jitters; but along a direction
  /// carried by the prediction for `carried_s`, not seen at all, standing is only what the
  /// prediction says, and that time adds as much as it would at walking pace.
  void moved(const gtsam::Pose3& from, const gtsam::Pose3& to, TrackingState state,
             const std::optional<Matrix6>& unobserved, double carried_s);
  /// The odometry restarted at `to`, `seconds` after `from`, its last pose: the motion in between
  /// was not seen, `turn_known` when the gyroscope measured its turn. `raised` (m): the part of the
  /// height between them that the floor manager gave it, known to a tenth.
  void restarted(const gtsam::Pose3& from, const gtsam::Pose3& to, double seconds, bool turn_known,
                 double raised);
  /// Its height is not known better than this (m): a ride through the IMU's gaps (ADR-0208).
  void loosen_height(double sigma) { P_(2, 2) += sigma * sigma; }
  /// Something absolute holds these: the IMU's gravity, roll and pitch; a plane, the height too.
  void hold_attitude(double sigma);
  void hold_height(double sigma);

  const Matrix6& covariance() const { return P_; }
  /// The same `seconds` after the last pose, with the odometry lost since.
  Matrix6 covariance_lost_for(double seconds) const;

 private:
  void transport(const Eigen::Vector3d& dp);
  void hold(int index, double sigma);

  BackendConfig noise_;
  double step_trans_, step_rot_;
  Matrix6 P_;
  std::optional<gtsam::Pose3> step_start_;  ///< where the step under way began
  double step_done_ = 0.0;                  ///< the part of it whose noise is in P_
};

}  // namespace strataslam
