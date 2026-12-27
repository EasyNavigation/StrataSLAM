#include "strataslam/frontend/rig_pose.hpp"

#include <Eigen/Cholesky>
#include <Eigen/Geometry>
#include <array>
#include <cmath>
#include <random>

namespace strataslam {

namespace {
class Rig {
 public:
  Rig(const std::vector<RigMatch>& matches, const std::vector<RigCamera>& cameras,
      const RigPoseConfig& cfg)
      : m_(matches), cams_(cameras), cfg_(cfg) {
    for (const auto& c : cameras) {
      const gtsam::Pose3 T = c.T_base_cam.inverse();
      R_cb_.push_back(T.rotation().matrix());
      t_cb_.push_back(T.translation());
    }
  }

  /// The matches within `factor` thresholds of where `T_base_obj` puts their landmarks.
  std::vector<int> inliers(const gtsam::Pose3& T_base_obj, double factor) const {
    std::vector<Eigen::Matrix3d> R(cams_.size());
    std::vector<Eigen::Vector3d> t(cams_.size());
    const Eigen::Matrix3d Rb = T_base_obj.rotation().matrix();
    for (size_t c = 0; c < cams_.size(); ++c) {
      R[c] = R_cb_[c] * Rb;
      t[c] = R_cb_[c] * T_base_obj.translation() + t_cb_[c];
    }
    std::vector<int> in;
    for (size_t i = 0; i < m_.size(); ++i) {
      const RigMatch& m = m_[i];
      const Eigen::Vector3d pc = R[m.camera] * m.point + t[m.camera];
      if (pc.z() <= 0.05) continue;
      const CameraIntrinsics& K = cams_[m.camera].K;
      const double du = K.fx * pc.x() / pc.z() + K.cx - m.pixel.x(),
                   dv = K.fy * pc.y() / pc.z() + K.cy - m.pixel.y();
      if (std::hypot(du, dv) < factor * cfg_.reprojection_px * cams_[m.camera].pixel_scale)
        in.push_back(static_cast<int>(i));
    }
    return in;
  }

  /// Gauss-Newton on the pixels and the depths of the matches `in`.
  gtsam::Pose3 refine(gtsam::Pose3 T_base_obj, const std::vector<int>& in, int iterations) const {
    for (int it = 0; it < iterations; ++it) {
      Eigen::Matrix<double, 6, 6> H = Eigen::Matrix<double, 6, 6>::Zero();
      Eigen::Matrix<double, 6, 1> b = Eigen::Matrix<double, 6, 1>::Zero();
      for (const int i : in) {
        const RigMatch& m = m_[i];
        const CameraIntrinsics& K = cams_[m.camera].K;
        Eigen::Matrix<double, 3, 6> Hb;
        const Eigen::Vector3d pb = T_base_obj.transformFrom(m.point, Hb);
        const Eigen::Vector3d pc = R_cb_[m.camera] * pb + t_cb_[m.camera];
        if (pc.z() < 0.05) continue;
        const Eigen::Matrix<double, 3, 6> Hc = R_cb_[m.camera] * Hb;
        const double iz = 1.0 / pc.z(), sp = cfg_.pixel_sigma * cams_[m.camera].pixel_scale;
        Eigen::Matrix<double, 2, 3> Jp;
        Jp << K.fx * iz, 0, -K.fx * pc.x() * iz * iz, 0, K.fy * iz, -K.fy * pc.y() * iz * iz;
        const Eigen::Vector2d r(K.fx * pc.x() * iz + K.cx - m.pixel.x(),
                                K.fy * pc.y() * iz + K.cy - m.pixel.y());
        const Eigen::Matrix<double, 2, 6> J = Jp * Hc / sp;
        H += J.transpose() * J;
        b -= J.transpose() * (r / sp);
        if (m.p_cam) {
          const double z = m.p_cam->z();
          const double sz = cfg_.depth_sigma_coeff * z * z + cfg_.depth_sigma_floor;
          const Eigen::Matrix<double, 1, 6> Jd = Hc.row(2) / sz;
          H += Jd.transpose() * Jd;
          b -= Jd.transpose() * ((pc.z() - z) / sz);
        }
      }
      const Eigen::Matrix<double, 6, 1> dx = H.ldlt().solve(b);
      if (!dx.allFinite()) break;
      T_base_obj = T_base_obj.retract(dx);
      if (dx.norm() < 1e-7) break;
    }
    return T_base_obj;
  }

  /// The pose that puts three landmarks where the cameras measured them.
  std::optional<gtsam::Pose3> from_three(const std::array<int, 3>& pick) const {
    Eigen::Matrix3d obj, base;
    for (int k = 0; k < 3; ++k) {
      const RigMatch& m = m_[pick[k]];
      if (!m.p_cam) return std::nullopt;
      obj.col(k) = m.point;
      base.col(k) = cams_[m.camera].T_base_cam.transformFrom(*m.p_cam);
    }
    // Three points nearly in a line leave the turn about it free.
    const Eigen::Vector3d a = obj.col(1) - obj.col(0), c = obj.col(2) - obj.col(0);
    if (a.cross(c).norm() < 0.05) return std::nullopt;  // m^2
    const Eigen::Matrix4d T = Eigen::umeyama(obj, base, false);
    if (!T.allFinite()) return std::nullopt;
    return gtsam::Pose3(gtsam::Rot3::ClosestTo(T.block<3, 3>(0, 0)), T.block<3, 1>(0, 3));
  }

 private:
  const std::vector<RigMatch>& m_;
  const std::vector<RigCamera>& cams_;
  const RigPoseConfig& cfg_;
  std::vector<Eigen::Matrix3d> R_cb_;
  std::vector<Eigen::Vector3d> t_cb_;
};
}  // namespace

RigPose solve_rig_pose(const std::vector<RigMatch>& matches, const std::vector<RigCamera>& cameras,
                       const gtsam::Pose3& T_obj_base_guess, const RigPoseConfig& cfg) {
  constexpr size_t kLeast = 6;
  constexpr double kLoose = 3.0;  // thresholds: a hypothesis has the depths' noise in it
  RigPose best;
  if (matches.size() < kLeast) return best;
  const Rig rig(matches, cameras, cfg);
  gtsam::Pose3 T = T_obj_base_guess.inverse();
  const auto within_reach = [&](const gtsam::Pose3& X) {
    if (cfg.reach_m <= 0.0) return true;
    const gtsam::Pose3 off = X * T_obj_base_guess;
    return off.translation().norm() <= cfg.reach_m &&
           gtsam::Rot3::Logmap(off.rotation()).norm() <= cfg.reach_rad;
  };
  // Drawn in with its inliers, from the loose threshold to the exact one.
  const auto consider = [&](gtsam::Pose3 X, std::vector<int> in) {
    for (const double factor : {2.0, 1.0, 1.0}) {
      if (in.size() < kLeast) return;
      X = rig.refine(X, in, 4);
      in = rig.inliers(X, factor);
    }
    if (in.size() < kLeast || in.size() <= best.inliers.size()) return;
    if (!within_reach(X)) return;
    best.inliers = std::move(in);
    T = X;
    best.ok = true;
  };
  consider(T, rig.inliers(T, kLoose));
  std::vector<int> measured;
  for (size_t i = 0; i < matches.size(); ++i)
    if (matches[i].p_cam) measured.push_back(static_cast<int>(i));
  // The guess explains most of the matches: nothing else is tried.
  if (2 * best.inliers.size() < matches.size() && measured.size() >= 3) {
    std::mt19937 rng(42);  // the same matches, the same pose
    const auto n = static_cast<uint32_t>(measured.size());
    size_t loose = 0;
    int needed = cfg.iterations;
    for (int it = 0; it < needed; ++it) {
      const std::array<int, 3> pick{measured[rng() % n], measured[rng() % n], measured[rng() % n]};
      if (pick[0] == pick[1] || pick[0] == pick[2] || pick[1] == pick[2]) continue;
      const auto X = rig.from_three(pick);
      if (!X) continue;
      auto in = rig.inliers(*X, kLoose);
      if (in.size() <= loose) continue;
      loose = in.size();
      consider(*X, std::move(in));
      // As many draws as leave 1 in 1000 of never having drawn three good ones.
      const double w = static_cast<double>(best.inliers.size()) / matches.size();
      const double miss = 1.0 - w * w * w;
      if (miss < 1e-9) break;
      if (miss < 1.0)
        needed = static_cast<int>(
            std::min<double>(cfg.iterations, it + 1 + std::log(1e-3) / std::log(miss)));
    }
  }
  if (!best.ok) return best;
  const gtsam::Pose3 X = rig.refine(T, best.inliers, 8);
  best.T_obj_base = (within_reach(X) ? X : T).inverse();
  return best;
}

}  // namespace strataslam
