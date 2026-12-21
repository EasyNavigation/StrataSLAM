#include "strataslam/sensors/odom_gate.hpp"

#include <cmath>

namespace strataslam {

std::optional<gtsam::Pose3> OdomJumpGate::predict(Timestamp t) const {
  if (kept_.size() < 2) return std::nullopt;
  const OdomMeasurement& ref = kept_.front();
  const OdomMeasurement& last = kept_.back();
  const double span = static_cast<double>(last.stamp - ref.stamp) * 1e-9;
  if (span <= 0.0) return std::nullopt;
  const double dt = static_cast<double>(t - last.stamp) * 1e-9;
  const Eigen::Vector3d v = (last.pose.translation() - ref.pose.translation()) / span;
  const Eigen::Vector3d w =
      gtsam::Rot3::Logmap(ref.pose.rotation().between(last.pose.rotation())) / span;
  return gtsam::Pose3(last.pose.rotation() * gtsam::Rot3::Expmap(w * dt),
                      gtsam::Point3(last.pose.translation() + v * dt));
}

bool OdomJumpGate::jumped(const gtsam::Pose3& p, const gtsam::Pose3& q, double dt_s) const {
  const double d = (q.translation() - p.translation()).norm();
  const double a = gtsam::Rot3::Logmap(p.rotation().between(q.rotation())).norm();
  return d > cfg_.margin_m + 0.5 * cfg_.max_accel * dt_s * dt_s ||
         a > cfg_.margin_rad + 0.5 * cfg_.max_ang_accel * dt_s * dt_s;
}

void OdomJumpGate::keep(const OdomMeasurement& m) {
  kept_.push_back(m);
  const auto window = static_cast<Timestamp>(cfg_.velocity_window_s * 1e9);
  while (kept_.size() > 2 && m.stamp - kept_[1].stamp >= window) kept_.pop_front();
}

std::vector<OdomMeasurement> OdomJumpGate::update(const OdomMeasurement& m) {
  outcome_ = Outcome::Taken;
  const OdomMeasurement q{m.stamp, fix_ * m.pose};
  const auto pred = predict(m.stamp);
  if (!pred || !jumped(*pred, q.pose, static_cast<double>(m.stamp - kept_.back().stamp) * 1e-9)) {
    dropped_ += held_.size();  // back on its track: what was held was a spike
    held_.clear();
    keep(q);
    return {q};
  }
  if (!held_.empty()) {
    // Off the track, but going on from the held poses (by the track's own motion)? Else a new jump.
    const OdomMeasurement& h = held_.back();
    // The track predicts where the held pose was as it does now (it holds two poses or more).
    const gtsam::Pose3 expect = (fix_ * h.pose) * predict(h.stamp).value_or(*pred).between(*pred);
    if (jumped(expect, q.pose, static_cast<double>(m.stamp - h.stamp) * 1e-9)) {
      dropped_ += held_.size();
      held_.clear();
    }
  }
  held_.push_back(m);
  if (static_cast<double>(m.stamp - held_.front().stamp) * 1e-9 < cfg_.step_confirm_s) {
    outcome_ = Outcome::Held;
    return {};
  }
  // A reset: the first pose after it goes where the track predicted it, and the rest follow.
  const OdomMeasurement& first = held_.front();
  const gtsam::Pose3 at = predict(first.stamp).value_or(fix_ * first.pose);
  const gtsam::Pose3 was = fix_ * first.pose;
  step_m_ = (was.translation() - at.translation()).norm();
  step_deg_ = gtsam::Rot3::Logmap(at.rotation().between(was.rotation())).norm() * 180.0 / M_PI;
  fix_ = at * first.pose.inverse();
  std::vector<OdomMeasurement> out;
  for (const auto& h : held_) {
    out.push_back({h.stamp, fix_ * h.pose});
    keep(out.back());
  }
  held_.clear();
  outcome_ = Outcome::StepTaken;
  return out;
}

}  // namespace strataslam
