#pragma once

#include <gtsam/geometry/Pose3.h>
#include <gtsam/nonlinear/NonlinearFactor.h>

#include "strataslam/common/gtsam_compat.hpp"

namespace strataslam {

/// Binary barometric factor between keyframes i and j (in the same gravity-aligned floor frame):
/// error = (z_j - z_i) - dh_ij. Binary and used over short windows so that slow atmospheric
/// drift does not leak into the map.
class BaroDeltaZFactor : public gtsam::NoiseModelFactor2<gtsam::Pose3, gtsam::Pose3> {
 public:
  BaroDeltaZFactor(gtsam::Key i, gtsam::Key j, double delta_h, const gtsam::SharedNoiseModel& model)
      : gtsam::NoiseModelFactor2<gtsam::Pose3, gtsam::Pose3>(model, i, j), delta_h_(delta_h) {}

  gtsam::Vector evaluateError(const gtsam::Pose3& Xi, const gtsam::Pose3& Xj, MaybeJacobian Hi = {},
                              MaybeJacobian Hj = {}) const override {
    // t' = t + R * rho under X.retract(xi): d z / d rho = R.row(2); rotations do not move t.
    if (Hi) {
      *Hi = gtsam::Matrix::Zero(1, 6);
      Hi->block<1, 3>(0, 3) = -Xi.rotation().matrix().row(2);
    }
    if (Hj) {
      *Hj = gtsam::Matrix::Zero(1, 6);
      Hj->block<1, 3>(0, 3) = Xj.rotation().matrix().row(2);
    }
    return (gtsam::Vector(1) << (Xj.z() - Xi.z()) - delta_h_).finished();
  }

  double delta_h() const { return delta_h_; }
  gtsam::NonlinearFactor::shared_ptr clone() const override {
    return gtsam::NonlinearFactor::shared_ptr(new BaroDeltaZFactor(*this));
  }

 private:
  double delta_h_;
};

/// Where a keyframe's antenna was on the Earth (ADR-0230): error = G * X * antenna - measured, G
/// the floor's frame in east, north and up, an unknown of the graph like the keyframes.
class GnssFactor : public gtsam::NoiseModelFactor2<gtsam::Pose3, gtsam::Pose3> {
 public:
  GnssFactor(gtsam::Key earth, gtsam::Key keyframe, const gtsam::Point3& antenna,
             const gtsam::Point3& enu, const gtsam::SharedNoiseModel& model)
      : gtsam::NoiseModelFactor2<gtsam::Pose3, gtsam::Pose3>(model, earth, keyframe),
        antenna_(antenna),
        enu_(enu) {}

  gtsam::Vector evaluateError(const gtsam::Pose3& G, const gtsam::Pose3& X, MaybeJacobian Hg = {},
                              MaybeJacobian Hx = {}) const override {
    // X.retract(xi) moves X * a by R_X (rho - a x omega), and G likewise.
    const gtsam::Point3 in_floor = X.transformFrom(antenna_);
    const gtsam::Matrix3 Rg = G.rotation().matrix(), Rx = X.rotation().matrix();
    if (Hg) {
      *Hg = gtsam::Matrix::Zero(3, 6);
      Hg->block<3, 3>(0, 0) = -Rg * gtsam::skewSymmetric(in_floor);
      Hg->block<3, 3>(0, 3) = Rg;
    }
    if (Hx) {
      *Hx = gtsam::Matrix::Zero(3, 6);
      Hx->block<3, 3>(0, 0) = -Rg * Rx * gtsam::skewSymmetric(antenna_);
      Hx->block<3, 3>(0, 3) = Rg * Rx;
    }
    return G.transformFrom(in_floor) - enu_;
  }

  gtsam::NonlinearFactor::shared_ptr clone() const override {
    return gtsam::NonlinearFactor::shared_ptr(new GnssFactor(*this));
  }

 private:
  gtsam::Point3 antenna_, enu_;
};

}  // namespace strataslam
