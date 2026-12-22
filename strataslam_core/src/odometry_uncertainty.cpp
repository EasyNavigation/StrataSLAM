#include "strataslam/backend/odometry_uncertainty.hpp"

#include <Eigen/Eigenvalues>
#include <algorithm>
#include <cmath>

namespace strataslam {

namespace {
using Matrix6 = OdometryUncertainty::Matrix6;

/// What a lost odometry may have missed after `seconds`: BackendConfig's bridge between sessions.
Eigen::Matrix<double, 6, 1> blind_variance(const BackendConfig& c, double seconds,
                                           bool turn_known) {
  const double t = std::max(0.0, seconds);
  const double trans = c.bridge_speed * t;
  // Past half a turn the heading is unknown whatever the time.
  const double rot = turn_known ? 0.0 : std::min(M_PI, c.bridge_turn_rate * t);
  Eigen::Matrix<double, 6, 1> v;
  v << trans * trans, trans * trans, trans * trans, rot * rot, rot * rot, rot * rot;
  return v;
}
}  // namespace

std::optional<Matrix6> unobserved_inflation(const Matrix6& unobserved, double scale) {
  const Eigen::SelfAdjointEigenSolver<Matrix6> es(0.5 * (unobserved + unobserved.transpose()));
  const Eigen::Matrix<double, 6, 1> w = es.eigenvalues().cwiseMax(0.0).cwiseMin(1.0);
  if (!(w.maxCoeff() > 1e-6)) return std::nullopt;
  const Eigen::Matrix<double, 6, 1> d =
      Eigen::Matrix<double, 6, 1>::Ones() + (scale * scale - 1.0) * w;
  return es.eigenvectors() * d.asDiagonal() * es.eigenvectors().transpose();
}

OdometryUncertainty::OdometryUncertainty(const BackendConfig& noise, double step_trans,
                                         double step_rot)
    : noise_(noise), step_trans_(step_trans), step_rot_(step_rot) {
  // The start is the frame's origin by definition: only what keeps the matrix invertible.
  P_ = 1e-6 * Matrix6::Identity();
}

void OdometryUncertainty::transport(const Eigen::Vector3d& dp) {
  // The heading's error at the last pose moves the new one sideways.
  Matrix6 F = Matrix6::Identity();
  F.topRightCorner<3, 3>() << 0, dp.z(), -dp.y(), -dp.z(), 0, dp.x(), dp.y(), -dp.x(), 0;
  P_ = F * P_ * F.transpose();
  P_ = (0.5 * (P_ + P_.transpose())).eval();
}

void OdometryUncertainty::moved(const gtsam::Pose3& from, const gtsam::Pose3& to,
                                TrackingState state, const std::optional<Matrix6>& unobserved,
                                double carried_s) {
  if (!from.matrix().allFinite() || !to.matrix().allFinite()) return;
  transport(to.translation() - from.translation());
  // The step's noise by the furthest it got from where it began: its scans' jitter is no motion.
  if (!step_start_) step_start_ = from;
  const gtsam::Pose3 d = step_start_->between(to);
  const double done = std::max(d.translation().norm() / step_trans_,
                               gtsam::Rot3::Logmap(d.rotation()).norm() / step_rot_);
  const double part = std::max(0.0, done - step_done_);
  step_done_ = std::max(step_done_, done);
  if (step_done_ >= 1.0) {
    step_start_ = to;
    step_done_ = 0.0;
  }
  const double st = noise_.odom_sigma_trans, sr = noise_.odom_sigma_rot;
  Eigen::Matrix<double, 6, 1> s;
  s << st, st, st, sr, sr, sr;
  const auto shape =
      unobserved ? unobserved_inflation(*unobserved, noise_.degraded_scale) : std::nullopt;
  if (!shape) {
    const double k = state == TrackingState::Good ? 1.0 : noise_.degraded_scale;
    P_.diagonal() += part * k * k * s.cwiseAbs2();
    return;
  }
  // From [rot, trans] in the base's axes to [trans, rot] in the odometry's.
  Matrix6 A = Matrix6::Zero();
  A.topRightCorner<3, 3>() = A.bottomLeftCorner<3, 3>() = to.rotation().matrix();
  const Matrix6 W = A * *shape * A.transpose();
  const double unseen = std::max(0.0, carried_s) * noise_.bridge_speed / step_trans_;
  P_ += s.asDiagonal() * (part * W + std::max(0.0, unseen - part) * (W - Matrix6::Identity())) *
        s.asDiagonal();
  P_ = (0.5 * (P_ + P_.transpose())).eval();
}

void OdometryUncertainty::restarted(const gtsam::Pose3& from, const gtsam::Pose3& to,
                                    double seconds, bool turn_known, double raised) {
  if (!from.matrix().allFinite() || !to.matrix().allFinite()) return;
  P_.diagonal() += blind_variance(noise_, seconds, turn_known);
  P_(2, 2) += 0.01 * raised * raised;
  step_start_.reset();
  step_done_ = 0.0;
}

void OdometryUncertainty::hold(int i, double sigma) {
  const double v = P_(i, i), most = sigma * sigma;
  if (!(sigma > 0.0) || v <= most) return;
  // The measurement that brings the variance to `most`, and no lower however often it comes: the
  // bound's error does not average out.
  const double r = 1.0 / (1.0 / most - 1.0 / v);
  const Eigen::Matrix<double, 6, 1> c = P_.col(i);
  P_ -= c * c.transpose() / (v + r);
  P_ = (0.5 * (P_ + P_.transpose())).eval();
}

void OdometryUncertainty::hold_attitude(double sigma) {
  hold(3, sigma);
  hold(4, sigma);
}
void OdometryUncertainty::hold_height(double sigma) { hold(2, sigma); }

Matrix6 OdometryUncertainty::covariance_lost_for(double seconds) const {
  Matrix6 P = P_;
  P.diagonal() += blind_variance(noise_, seconds, false);
  return P;
}

}  // namespace strataslam
