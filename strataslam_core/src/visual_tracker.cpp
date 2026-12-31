#include "strataslam/frontend/visual_tracker.hpp"

#include <Eigen/LU>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <deque>
#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>
#include <unordered_map>

namespace strataslam {

int hamming_distance(const Descriptor& a, const Descriptor& b) {
  uint64_t x[4], y[4];
  std::memcpy(x, a.data(), 32);
  std::memcpy(y, b.data(), 32);
  int d = 0;
  for (int i = 0; i < 4; ++i) d += __builtin_popcountll(x[i] ^ y[i]);
  return d;
}

VisualObservation make_observation(const RgbdFrame& frame, const BackprojectionConfig& cfg) {
  VisualObservation obs;
  obs.keypoints = frame.keypoints;
  obs.p_cam.resize(frame.keypoints.size());
  for (size_t i = 0; i < frame.keypoints.size(); ++i) {
    obs.p_cam[i] =
        backproject(frame.depth, frame.K, frame.keypoints[i].u, frame.keypoints[i].v, cfg);
  }
  return obs;
}

namespace {
cv::Mat camera_matrix(const CameraIntrinsics& K) {
  return (cv::Mat_<double>(3, 3) << K.fx, 0, K.cx, 0, K.fy, K.cy, 0, 0, 1);
}

void pose_to_cv(const gtsam::Pose3& T, cv::Mat* rvec, cv::Mat* tvec) {
  const Eigen::Vector3d w = gtsam::Rot3::Logmap(T.rotation());
  *rvec = (cv::Mat_<double>(3, 1) << w.x(), w.y(), w.z());
  *tvec = (cv::Mat_<double>(3, 1) << T.x(), T.y(), T.z());
}

gtsam::Pose3 pose_from_cv(const cv::Mat& rvec, const cv::Mat& tvec) {
  const Eigen::Vector3d w(rvec.at<double>(0), rvec.at<double>(1), rvec.at<double>(2));
  return gtsam::Pose3(gtsam::Rot3::Expmap(w),
                      Eigen::Vector3d(tvec.at<double>(0), tvec.at<double>(1), tvec.at<double>(2)));
}
}  // namespace

namespace {
/// One RANSAC + LM attempt. Solutions that put the inliers behind the camera (mirror solutions
/// that OpenCV's reprojection test cannot tell apart) are rejected by the final re-evaluation.
PnPResult pnp_attempt(const std::vector<PnPCorrespondence>& corr,
                      const std::vector<cv::Point3d>& obj, const std::vector<cv::Point2d>& img,
                      const CameraIntrinsics& K, const gtsam::Pose3* init, int flags,
                      double reproj_px, int iterations) {
  PnPResult res;
  const cv::Mat Km = camera_matrix(K);
  cv::Mat rvec, tvec;
  const bool guess = init != nullptr;
  if (guess) pose_to_cv(*init, &rvec, &tvec);
  std::vector<int> inl;
  bool ok = false;
  try {
    ok = cv::solvePnPRansac(obj, img, Km, cv::noArray(), rvec, tvec, guess, iterations,
                            static_cast<float>(reproj_px), 0.999, inl, flags);
  } catch (const cv::Exception&) {
    ok = false;
  }
  if (!ok || inl.size() < 6) return res;
  std::vector<cv::Point3d> o2;
  std::vector<cv::Point2d> i2;
  for (int i : inl) {
    o2.push_back(obj[i]);
    i2.push_back(img[i]);
  }
  const cv::Mat rvec_ransac = rvec.clone(), tvec_ransac = tvec.clone();
  try {
    cv::solvePnPRefineLM(o2, i2, Km, cv::noArray(), rvec, tvec);
  } catch (const cv::Exception&) {
    // The refinement failed (degenerate inlier set): keep the RANSAC pose, which it may have
    // modified.
    rvec = rvec_ransac;
    tvec = tvec_ransac;
  }
  res.T_cam_obj = pose_from_cv(rvec, tvec);
  for (size_t i = 0; i < corr.size(); ++i) {
    const Eigen::Vector3d pc = res.T_cam_obj.transformFrom(corr[i].point);
    if (pc.z() <= 0.05) continue;
    const double u = K.fx * pc.x() / pc.z() + K.cx, v = K.fy * pc.y() / pc.z() + K.cy;
    if (std::hypot(u - corr[i].pixel.x(), v - corr[i].pixel.y()) < reproj_px)
      res.inliers.push_back(static_cast<int>(i));
  }
  res.ok = res.inliers.size() >= 6;
  return res;
}
}  // namespace

std::optional<gtsam::Pose3> verify_loop_pnp(const std::vector<PnPCorrespondence>& corr,
                                            const CameraIntrinsics& K, int min_inliers,
                                            double reprojection_px, int iterations) {
  if (static_cast<int>(corr.size()) < min_inliers) return std::nullopt;
  const PnPResult pnp = solve_pnp(corr, K, nullptr, reprojection_px, iterations);
  if (!pnp.ok || static_cast<int>(pnp.inliers.size()) < min_inliers) return std::nullopt;
  return pnp.T_cam_obj;
}

PnPResult solve_pnp(const std::vector<PnPCorrespondence>& corr, const CameraIntrinsics& K,
                    const gtsam::Pose3* init, double reproj_px, int iterations) {
  if (corr.size() < 6) return PnPResult();
  std::vector<cv::Point3d> obj(corr.size());
  std::vector<cv::Point2d> img(corr.size());
  for (size_t i = 0; i < corr.size(); ++i) {
    obj[i] = {corr[i].point.x(), corr[i].point.y(), corr[i].point.z()};
    img[i] = {corr[i].pixel.x(), corr[i].pixel.y()};
  }
  PnPResult best;
  const auto consider = [&](const PnPResult& r) {
    if (r.ok && r.inliers.size() > best.inliers.size()) best = r;
  };
  if (init)
    consider(pnp_attempt(corr, obj, img, K, init, cv::SOLVEPNP_ITERATIVE, reproj_px, iterations));
  // Accept the guided result when it explains most of the data; otherwise try other strategies.
  if (best.ok && best.inliers.size() >= corr.size() / 2) return best;
  consider(pnp_attempt(corr, obj, img, K, nullptr, cv::SOLVEPNP_ITERATIVE, reproj_px, iterations));
  if (!best.ok)
    consider(pnp_attempt(corr, obj, img, K, nullptr, cv::SOLVEPNP_SQPNP, reproj_px, iterations));
  return best;
}

gtsam::Pose3 refine_rgbd(const std::vector<RgbdMatch>& matches, const CameraIntrinsics& K,
                         const gtsam::Pose3& init, double pixel_sigma, double depth_sigma_coeff,
                         double depth_sigma_floor, int iterations) {
  gtsam::Pose3 T = init;
  for (int it = 0; it < iterations; ++it) {
    Eigen::Matrix<double, 6, 6> H = Eigen::Matrix<double, 6, 6>::Zero();
    Eigen::Matrix<double, 6, 1> b = Eigen::Matrix<double, 6, 1>::Zero();
    for (const auto& m : matches) {
      Eigen::Matrix<double, 3, 6> Hp;
      const Eigen::Vector3d pc = T.transformFrom(m.point, Hp);
      if (pc.z() < 0.05) continue;
      // Reprojection residual.
      const double iz = 1.0 / pc.z();
      Eigen::Matrix<double, 2, 3> Jp;
      Jp << K.fx * iz, 0, -K.fx * pc.x() * iz * iz, 0, K.fy * iz, -K.fy * pc.y() * iz * iz;
      const Eigen::Vector2d r(K.fx * pc.x() * iz + K.cx - m.pixel.x(),
                              K.fy * pc.y() * iz + K.cy - m.pixel.y());
      const Eigen::Matrix<double, 2, 6> J = Jp * Hp / pixel_sigma;
      H += J.transpose() * J;
      b -= J.transpose() * (r / pixel_sigma);
      if (m.depth) {
        const double sz = depth_sigma_coeff * (*m.depth) * (*m.depth) + depth_sigma_floor;
        const Eigen::Matrix<double, 1, 6> Jd = Hp.row(2) / sz;
        H += Jd.transpose() * Jd;
        b -= Jd.transpose() * ((pc.z() - *m.depth) / sz);
      }
    }
    const Eigen::Matrix<double, 6, 1> dx = H.ldlt().solve(b);
    if (!dx.allFinite()) break;
    T = T.retract(dx);
    if (dx.norm() < 1e-7) break;
  }
  return T;
}

struct VisualTracker::Impl {
  struct Landmark {
    Eigen::Vector3d p;  // odom frame
    Descriptor desc;
    int last_kf;
    int n_obs = 1;                                  // measurements averaged into `p`
    Eigen::Matrix3d cov = Eigen::Matrix3d::Zero();  // of `p` (m^2)
    // Of a rig (ADR-0245): who measured it, from where, along what ray and how far.
    int camera = -1;
    Eigen::Vector3d from = Eigen::Vector3d::Zero(), ray = Eigen::Vector3d::Zero();
    double range = 0.0;
    double ratio = 0.0;  // of that range to the one its parallax gives; 0: not known yet
  };
  /// The ratios of the landmarks each camera measured lately, with their keyframe.
  struct DepthRecord {
    std::deque<std::pair<int, double>> ratios;
  };
  std::vector<DepthRecord> depths;
  VisualTrackerConfig cfg;
  std::vector<Landmark> map;
  bool init = false;
  CameraIntrinsics K;  // of the last image (one camera)
  int kf_index = 0;
  gtsam::Pose3 last_kf_pose;
  int last_kf_inliers = 0;
  std::vector<KeypointUse> use;                   // per keypoint of the last tracked observation
  std::vector<std::vector<KeypointUse>> rig_use;  // the same of each camera of a rig

  /// The keypoints of an image by cells of `cell` px, for the search in a window.
  struct KeypointGrid {
    double cell;
    std::unordered_map<int64_t, std::vector<int>> cells;
    // Packed through uint64_t: shifting a negative int64_t left is undefined (UBSan aborted the
    // scenarios on keypoints left of or above the image, cx or cy = -1; audit AUD-047). The bits
    // are the same.
    static int64_t key(int cx, int cy) {
      return static_cast<int64_t>((static_cast<uint64_t>(static_cast<uint32_t>(cx)) << 32) |
                                  static_cast<uint64_t>(static_cast<uint32_t>(cy)));
    }
    KeypointGrid(const VisualObservation& obs, double c) : cell(c) {
      for (size_t i = 0; i < obs.keypoints.size(); ++i)
        cells[key(static_cast<int>(obs.keypoints[i].u / cell),
                  static_cast<int>(obs.keypoints[i].v / cell))]
            .push_back(static_cast<int>(i));
    }
  };

  /// The landmarks looked for within `radius` px of where a camera at `T_odom_cam` would see them:
  /// (keypoint, landmark) pairs, each keypoint with its best one.
  std::vector<std::pair<int, int>> guided(const CameraIntrinsics& K, const VisualObservation& obs,
                                          const KeypointGrid& grid, const gtsam::Pose3& T_odom_cam,
                                          double radius) const {
    const double cell = grid.cell;
    const double r2 = radius * radius;
    const size_t nk = obs.keypoints.size();
    const gtsam::Pose3 T_cam_odom = T_odom_cam.inverse();
    std::vector<int> best_dist_for_kp(nk, 1 << 20);
    std::vector<int> best_lm_for_kp(nk, -1);
    for (size_t li = 0; li < map.size(); ++li) {
      const Eigen::Vector3d pc = T_cam_odom.transformFrom(map[li].p);
      if (pc.z() < 0.2 || pc.z() > cfg.depth.depth_max * 1.5) continue;
      const double u = K.fx * pc.x() / pc.z() + K.cx, v = K.fy * pc.y() / pc.z() + K.cy;
      if (u < -radius || v < -radius || u > K.width + radius || v > K.height + radius) continue;
      int best = -1, best_d = 1 << 20, second_d = 1 << 20;
      const int cx0 = static_cast<int>((u - radius) / cell),
                cx1 = static_cast<int>((u + radius) / cell);
      const int cy0 = static_cast<int>((v - radius) / cell),
                cy1 = static_cast<int>((v + radius) / cell);
      for (int cy = cy0; cy <= cy1; ++cy) {
        for (int cx = cx0; cx <= cx1; ++cx) {
          const auto it = grid.cells.find(KeypointGrid::key(cx, cy));
          if (it == grid.cells.end()) continue;
          for (int ki : it->second) {
            // The root only where rounding could tell it from its square: it is slow.
            const double du = obs.keypoints[ki].u - u, dv = obs.keypoints[ki].v - v;
            const double d2 = du * du + dv * dv;
            if (d2 > r2 * (1.0 + 1e-9)) continue;
            if (d2 > r2 * (1.0 - 1e-9) && std::hypot(du, dv) > radius) continue;
            const int d = hamming_distance(map[li].desc, obs.keypoints[ki].descriptor);
            if (d < best_d) {
              second_d = best_d;
              best_d = d;
              best = ki;
            } else if (d < second_d)
              second_d = d;
          }
        }
      }
      if (best < 0 || best_d > cfg.max_hamming) continue;
      if (second_d < (1 << 20) && best_d > cfg.ratio * second_d) continue;
      // Each keypoint keeps its best landmark.
      if (best_d < best_dist_for_kp[best]) {
        best_dist_for_kp[best] = best_d;
        best_lm_for_kp[best] = static_cast<int>(li);
      }
    }
    std::vector<std::pair<int, int>> pairs;
    for (size_t ki = 0; ki < nk; ++ki)
      if (best_lm_for_kp[ki] >= 0) pairs.push_back({static_cast<int>(ki), best_lm_for_kp[ki]});
    return pairs;
  }

  /// The same against the whole local map, wherever the camera is.
  std::vector<std::pair<int, int>> unguided(const VisualObservation& obs) const {
    const size_t nk = obs.keypoints.size();
    std::vector<int> best_lm(nk, -1), best_d(nk, 1 << 20), second_d(nk, 1 << 20);
    for (size_t li = 0; li < map.size(); ++li) {
      for (size_t ki = 0; ki < nk; ++ki) {
        const int d = hamming_distance(map[li].desc, obs.keypoints[ki].descriptor);
        if (d < best_d[ki]) {
          second_d[ki] = best_d[ki];
          best_d[ki] = d;
          best_lm[ki] = static_cast<int>(li);
        } else if (d < second_d[ki])
          second_d[ki] = d;
      }
    }
    std::vector<std::pair<int, int>> pairs;
    for (size_t ki = 0; ki < nk; ++ki)
      if (best_lm[ki] >= 0 && best_d[ki] <= cfg.max_hamming &&
          best_d[ki] <= cfg.ratio * second_d[ki])
        pairs.push_back({static_cast<int>(ki), best_lm[ki]});
    return pairs;
  }

  /// The covariance in the odometry frame of what a camera at `T_odom_cam` measures at `p`, in its
  /// own: across the ray by the pixel's noise, along it by the depth's, and everywhere by the
  /// camera's own place, which no measurement from close is free of (m^2).
  Eigen::Matrix3d measured(const gtsam::Pose3& T_odom_cam, const Eigen::Vector3d& p,
                           const CameraIntrinsics& K) const {
    Eigen::Matrix3d J;  // of the point, by the pixel and the depth
    J << p.z() / K.fx, 0, p.x() / p.z(), 0, p.z() / K.fy, p.y() / p.z(), 0, 0, 1;
    const double px = cfg.pixel_sigma * pixel_scale(K),
                 z = cfg.depth_sigma_coeff * p.z() * p.z() + cfg.depth_sigma_floor;
    J = T_odom_cam.rotation().matrix() * J;
    return J * Eigen::Vector3d(px * px, px * px, z * z).asDiagonal() * J.transpose() +
           cfg.landmark_pose_sigma * cfg.landmark_pose_sigma * Eigen::Matrix3d::Identity();
  }

  /// A landmark seen again: its place is averaged with where this measurement puts it, each by its
  /// precision (bounded memory). The first ones, from the farthest, are worth the least (ADR-0246).
  void seen(Landmark& lm, const gtsam::Pose3& T_odom_cam,
            const std::optional<Eigen::Vector3d>& p_cam, const CameraIntrinsics& K) const {
    lm.last_kf = kf_index;  // keeps recently seen landmarks alive
    if (!cfg.refine_landmarks || !p_cam || lm.n_obs >= cfg.landmark_max_obs) return;
    const Eigen::Matrix3d gain = lm.cov * (lm.cov + measured(T_odom_cam, *p_cam, K)).inverse();
    lm.p += gain * (T_odom_cam.transformFrom(*p_cam) - lm.p);
    const Eigen::Matrix3d left = lm.cov - gain * lm.cov;
    lm.cov = 0.5 * (left + left.transpose());
    ++lm.n_obs;
  }

  /// Whether so many inliers hold a pose: `min_inliers`, or fewer when nearly all the matches agree
  /// and the motion is one the body can have made (`plausible`): close to a bare wall there is
  /// little else to see (ADR-0247).
  bool enough(int inliers, int matches, bool plausible) const {
    return inliers >= cfg.min_inliers ||
           (plausible && inliers >= cfg.few_inliers && inliers >= cfg.few_share * matches);
  }

  bool wants_keyframe(const gtsam::Pose3& T, int inliers) const {
    const gtsam::Pose3 rel = last_kf_pose.between(T);
    const double rot = gtsam::Rot3::Logmap(rel.rotation()).norm() * 180.0 / M_PI;
    return rel.translation().norm() > cfg.keyframe_translation || rot > cfg.keyframe_rotation_deg ||
           inliers < cfg.keyframe_tracked_ratio * last_kf_inliers;
  }

  /// The strongest keypoints of an image that no landmark explains, measured, become landmarks.
  /// Returns how many it tracked.
  int add_landmarks(const VisualObservation& obs, const std::vector<KeypointUse>& used,
                    const gtsam::Pose3& T_odom_cam, const CameraIntrinsics& K, int camera = -1) {
    int added = 0;
    std::vector<size_t> order(obs.keypoints.size());
    for (size_t i = 0; i < order.size(); ++i) order[i] = i;
    std::sort(order.begin(), order.end(), [&](size_t a, size_t b) {
      return obs.keypoints[a].response > obs.keypoints[b].response;
    });
    int tracked = 0;
    for (size_t i : order) {
      if (i < used.size() && used[i] == KeypointUse::Inlier) {
        ++tracked;
        continue;
      }
      const auto& p_cam = obs.p_cam[i];
      if (!p_cam || added >= cfg.max_new_landmarks) continue;
      map.push_back({T_odom_cam.transformFrom(*p_cam), obs.keypoints[i].descriptor, kf_index});
      Landmark& lm = map.back();
      lm.cov = measured(T_odom_cam, *p_cam, K);
      lm.camera = camera;
      lm.from = T_odom_cam.translation();
      lm.range = p_cam->norm();
      lm.ray = (lm.p - lm.from) / lm.range;
      ++added;
    }
    return tracked;
  }

  /// Checks the range a landmark was measured at against where the ray it is seen along now crosses
  /// the first one, once they part enough to tell (ADR-0245).
  void judge(Landmark& lm, const Eigen::Vector3d& from, const Eigen::Vector3d& ray,
             double pixel_angle) {
    if (lm.camera < 0) return;
    const double c = lm.ray.dot(ray), sin2 = 1.0 - c * c;
    const double least = 10.0 * pixel_angle;
    if (sin2 < least * least) return;
    const Eigen::Vector3d w = from - lm.from;
    const double a = (w.dot(lm.ray) - c * w.dot(ray)) / sin2,
                 b = (c * w.dot(lm.ray) - w.dot(ray)) / sin2;
    if (a <= 0.0 || b <= 0.0) return;
    // The rays have to meet: a wrong match says nothing.
    if ((lm.from + a * lm.ray - from - b * ray).norm() > 3.0 * pixel_angle * b) return;
    const double ratio = lm.range / a;
    if (lm.ratio == 0.0) {
      auto& q = depths[lm.camera].ratios;
      q.emplace_back(kf_index, ratio);
      if (q.size() > 60) q.pop_front();
    }
    lm.ratio = ratio;
  }

  /// The median of the ratios of each camera's landmarks lately; 0 with too few.
  std::vector<double> depth_ratios() {
    std::vector<double> out;
    for (auto& d : depths) {
      while (!d.ratios.empty() && d.ratios.front().first < kf_index - cfg.local_map_keyframes)
        d.ratios.pop_front();
      std::vector<double> v;
      v.reserve(d.ratios.size());
      for (const auto& r : d.ratios) v.push_back(r.second);
      if (v.size() < 10) {
        out.push_back(0.0);
        continue;
      }
      std::nth_element(v.begin(), v.begin() + static_cast<std::ptrdiff_t>(v.size() / 2), v.end());
      out.push_back(v[v.size() / 2]);
    }
    return out;
  }

  /// What the other cameras' ratios are around, for each; 0: nothing to compare with.
  static std::vector<double> others(const std::vector<double>& ratios) {
    std::vector<double> out;
    for (size_t c = 0; c < ratios.size(); ++c) {
      std::vector<double> v;
      for (size_t o = 0; o < ratios.size(); ++o)
        if (o != c && ratios[o] > 0.0) v.push_back(ratios[o]);
      std::sort(v.begin(), v.end());
      out.push_back(v.empty() ? 0.0 : v[v.size() / 2]);
    }
    return out;
  }

  /// Landmarks not seen in the last N keyframes go.
  void prune() {
    const int oldest = kf_index - cfg.local_map_keyframes;
    map.erase(std::remove_if(map.begin(), map.end(),
                             [&](const Landmark& l) { return l.last_kf < oldest; }),
              map.end());
  }
};

VisualTracker::VisualTracker(const VisualTrackerConfig& c) : impl_(std::make_unique<Impl>()) {
  impl_->cfg = c;
}
VisualTracker::~VisualTracker() = default;

void VisualTracker::reset() {
  auto& s = *impl_;
  s.map.clear();
  s.init = false;
  s.kf_index = 0;
  s.last_kf_inliers = 0;
  s.use.clear();
  s.rig_use.clear();
  s.depths.clear();
}
void VisualTracker::moved(const gtsam::Pose3& M) {
  auto& s = *impl_;
  const Eigen::Matrix3d R = M.rotation().matrix();
  for (auto& l : s.map) {
    l.p = R * l.p + M.translation();
    l.cov = R * l.cov * R.transpose();
    l.from = R * l.from + M.translation();
    l.ray = R * l.ray;
  }
  s.last_kf_pose = M * s.last_kf_pose;
}
bool VisualTracker::initialized() const { return impl_->init; }
const std::vector<KeypointUse>& VisualTracker::last_keypoint_use() const { return impl_->use; }
size_t VisualTracker::map_size() const { return impl_->map.size(); }

void VisualTracker::initialize(const CameraIntrinsics& K, const VisualObservation& obs,
                               const gtsam::Pose3& T) {
  auto& s = *impl_;
  reset();
  s.init = true;
  s.last_kf_pose = T;
  s.use.assign(obs.keypoints.size(), KeypointUse::Unmatched);
  s.K = K;
  insert_keyframe(obs, T);
  s.last_kf_inliers = static_cast<int>(s.map.size());
}

VisualTracker::TrackResult VisualTracker::track(const CameraIntrinsics& K,
                                                const VisualObservation& obs,
                                                const gtsam::Pose3& pred, bool widen,
                                                double reach_m, double reach_rad) {
  auto& s = *impl_;
  s.K = K;
  TrackResult out;
  out.T_odom_cam = pred;
  const size_t nk = obs.keypoints.size();
  s.use.assign(nk, KeypointUse::Unmatched);
  if (!s.init || nk < 10 || s.map.empty()) return out;

  const double px = pixel_scale(K);
  const double match_radius = s.cfg.match_radius_px * px, wide_radius = s.cfg.wide_radius_px * px,
               reprojection = s.cfg.ransac_reprojection_px * px;
  const Impl::KeypointGrid grid(obs, std::max(8.0, widen ? wide_radius : match_radius));
  const auto guided = [&](double radius) { return s.guided(K, obs, grid, pred, radius); };
  std::vector<std::pair<int, int>> pairs = guided(widen ? wide_radius : match_radius);
  if (static_cast<int>(pairs.size()) < 2 * s.cfg.min_inliers && !widen) pairs = guided(wide_radius);
  // Against the whole local map, without windows, as a last resort.
  if (static_cast<int>(pairs.size()) < s.cfg.min_inliers) pairs = s.unguided(obs);
  std::vector<PnPCorrespondence> corr;
  corr.reserve(pairs.size());
  for (const auto& [ki, li] : pairs)
    corr.push_back({s.map[li].p, Eigen::Vector2d(obs.keypoints[ki].u, obs.keypoints[ki].v)});
  out.matches = static_cast<int>(corr.size());
  for (const auto& p : pairs) s.use[p.first] = KeypointUse::Rejected;  // until PnP keeps it
  if (!s.enough(out.matches, out.matches, reach_m > 0.0)) return out;

  const gtsam::Pose3 init_cam_odom = pred.inverse();
  PnPResult pnp = solve_pnp(corr, K, &init_cam_odom, reprojection, s.cfg.ransac_iterations);
  if (!pnp.ok) pnp = solve_pnp(corr, K, nullptr, reprojection, s.cfg.ransac_iterations);
  if (!pnp.ok) return out;
  out.inliers = static_cast<int>(pnp.inliers.size());
  gtsam::Pose3 T_cam_obj = pnp.T_cam_obj;
  if (s.cfg.use_depth_in_refinement && pnp.inliers.size() >= 12) {
    std::vector<RgbdMatch> rm;
    for (int i : pnp.inliers) {
      const auto& c = corr[i];
      RgbdMatch m;
      m.point = c.point;
      m.pixel = c.pixel;
      const auto& p_cam = obs.p_cam[pairs[i].first];
      m.depth = p_cam ? std::optional<double>(p_cam->z()) : std::nullopt;
      rm.push_back(m);
    }
    T_cam_obj = refine_rgbd(rm, K, T_cam_obj, s.cfg.pixel_sigma * px, s.cfg.depth_sigma_coeff,
                            s.cfg.depth_sigma_floor, 8);
  }
  out.T_odom_cam = T_cam_obj.inverse();
  const gtsam::Pose3 off = pred.between(out.T_odom_cam);
  const bool plausible = off.translation().norm() <= reach_m &&
                         gtsam::Rot3::Logmap(off.rotation()).norm() <= reach_rad;
  out.ok = s.enough(out.inliers, out.matches, reach_m > 0.0 && plausible);
  if (!out.ok) return out;
  for (int i : pnp.inliers) {
    s.use[pairs[i].first] = KeypointUse::Inlier;
    s.seen(s.map[pairs[i].second], out.T_odom_cam, obs.p_cam[pairs[i].first], K);
  }
  out.want_keyframe = s.wants_keyframe(out.T_odom_cam, out.inliers);
  return out;
}

void VisualTracker::insert_keyframe(const VisualObservation& obs, const gtsam::Pose3& T_odom_cam) {
  auto& s = *impl_;
  ++s.kf_index;
  const int tracked = s.add_landmarks(obs, s.use, T_odom_cam, s.K);
  s.last_kf_pose = T_odom_cam;
  s.last_kf_inliers = std::max(tracked, 1);
  s.prune();
}

// ---------------- several cameras (ADR-0242) ----------------

const std::vector<std::vector<KeypointUse>>& VisualTracker::last_rig_use() const {
  return impl_->rig_use;
}

void VisualTracker::initialize(const RigObservation& rig, const gtsam::Pose3& T_odom_base) {
  auto& s = *impl_;
  reset();
  s.init = true;
  for (const auto& o : rig.obs) s.rig_use.emplace_back(o.keypoints.size(), KeypointUse::Unmatched);
  insert_keyframe(rig, T_odom_base);
  s.last_kf_inliers = static_cast<int>(s.map.size());
}

VisualTracker::RigTrackResult VisualTracker::track(const RigObservation& rig,
                                                   const gtsam::Pose3& pred, bool widen,
                                                   double reach_m, double reach_rad) {
  auto& s = *impl_;
  RigTrackResult out;
  out.T_odom_base = pred;
  s.rig_use.clear();
  size_t keypoints = 0;
  for (const auto& o : rig.obs) {
    s.rig_use.emplace_back(o.keypoints.size(), KeypointUse::Unmatched);
    keypoints += o.keypoints.size();
  }
  if (!s.init || keypoints < 10 || s.map.empty()) return out;

  // Each camera looks for the landmarks where it should see them, whichever camera found them: what
  // the front one saw, a side one sees after a turn.
  struct Pair {
    size_t camera;
    int keypoint, landmark;
  };
  std::vector<Pair> pairs;
  std::vector<Impl::KeypointGrid> grids;
  for (size_t c = 0; c < rig.obs.size(); ++c)
    grids.emplace_back(rig.obs[c],
                       std::max(8.0, (widen ? s.cfg.wide_radius_px : s.cfg.match_radius_px) *
                                         rig.cameras[c].pixel_scale));
  const auto search = [&](double radius_px) {  // 0: without windows
    pairs.clear();
    std::vector<std::vector<std::pair<int, int>>> found(rig.obs.size());
#pragma omp parallel for num_threads(std::max(1, s.cfg.threads)) schedule(static, 1)
    for (size_t c = 0; c < rig.obs.size(); ++c) {
      const RigCamera& cam = rig.cameras[c];
      found[c] = radius_px > 0.0 ? s.guided(cam.K, rig.obs[c], grids[c], pred * cam.T_base_cam,
                                            radius_px * cam.pixel_scale)
                                 : s.unguided(rig.obs[c]);
    }
    for (size_t c = 0; c < rig.obs.size(); ++c)
      for (const auto& [ki, li] : found[c]) pairs.push_back({c, ki, li});
    return static_cast<int>(pairs.size());
  };
  int found = search(widen ? s.cfg.wide_radius_px : s.cfg.match_radius_px);
  if (found < 2 * s.cfg.min_inliers && !widen) found = search(s.cfg.wide_radius_px);
  if (found < s.cfg.min_inliers) found = search(0.0);
  out.matches = found;
  std::vector<RigMatch> matches;
  matches.reserve(pairs.size());
  for (const auto& p : pairs) {
    s.rig_use[p.camera][p.keypoint] = KeypointUse::Rejected;  // until the pose keeps it
    const auto& o = rig.obs[p.camera];
    matches.push_back({p.camera, s.map[p.landmark].p,
                       Eigen::Vector2d(o.keypoints[p.keypoint].u, o.keypoints[p.keypoint].v),
                       o.p_cam[p.keypoint]});
  }
  if (!s.enough(out.matches, out.matches, reach_m > 0.0)) return out;
  RigPoseConfig rc;
  rc.reach_m = reach_m;
  rc.reach_rad = reach_rad;
  rc.reprojection_px = s.cfg.ransac_reprojection_px;
  rc.iterations = s.cfg.ransac_iterations;
  rc.pixel_sigma = s.cfg.pixel_sigma;
  rc.depth_sigma_coeff = s.cfg.depth_sigma_coeff;
  rc.depth_sigma_floor = s.cfg.depth_sigma_floor;
  // Behind a glass, a depth camera measures the glass, or something between it and what it shows:
  // the way made comes out short. While that is most of what a camera measures, it gives only the
  // landmarks whose parallax has agreed, if there are enough without the others.
  const std::vector<double> ratios = s.depth_ratios(), others = Impl::others(ratios);
  constexpr double kShort = 0.8;
  const auto measured_short = [&](const Impl::Landmark& lm) {
    const double usual = kShort * others[lm.camera];
    return ratios[lm.camera] > 0.0 && ratios[lm.camera] < usual && lm.ratio < usual;
  };
  const std::vector<RigMatch> all = matches;
  const std::vector<Pair> all_pairs = pairs;
  std::vector<RigMatch> sound;
  std::vector<Pair> sound_pairs;
  for (size_t i = 0; i < pairs.size(); ++i) {
    if (measured_short(s.map[pairs[i].landmark])) continue;
    sound.push_back(matches[i]);
    sound_pairs.push_back(pairs[i]);
  }
  if (static_cast<int>(sound.size()) >= 2 * s.cfg.min_inliers) {
    matches = std::move(sound);
    pairs = std::move(sound_pairs);
  }
  const RigPose pose = solve_rig_pose(matches, rig.cameras, pred, rc);
  if (!pose.ok) return out;
  out.inliers = static_cast<int>(pose.inliers.size());
  out.T_odom_base = pose.T_obj_base;
  out.ok = s.enough(out.inliers, out.matches, reach_m > 0.0);
  if (!out.ok) return out;
  // A landmark two cameras see at once is averaged with both.
  for (const int i : pose.inliers) {
    const Pair& p = pairs[i];
    s.rig_use[p.camera][p.keypoint] = KeypointUse::Inlier;
    s.seen(s.map[p.landmark], out.T_odom_base * rig.cameras[p.camera].T_base_cam,
           rig.obs[p.camera].p_cam[p.keypoint], rig.cameras[p.camera].K);
  }
  for (size_t i = 0; i < all.size(); ++i) {
    const RigCamera& cam = rig.cameras[all[i].camera];
    const gtsam::Pose3 T = out.T_odom_base * cam.T_base_cam;
    const Eigen::Vector3d ray((all[i].pixel.x() - cam.K.cx) / cam.K.fx,
                              (all[i].pixel.y() - cam.K.cy) / cam.K.fy, 1.0);
    s.judge(s.map[all_pairs[i].landmark], T.translation(), T.rotation() * ray.normalized(),
            1.0 / cam.K.fx * cam.pixel_scale);
  }
  out.want_keyframe = s.wants_keyframe(out.T_odom_base, out.inliers);
  // From the most it has followed since the keyframe: the new landmarks are only seen after it, so
  // what it followed at it says little (one with little to follow would ask for no other).
  s.last_kf_inliers = std::max(s.last_kf_inliers, out.inliers);
  return out;
}

void VisualTracker::insert_keyframe(const RigObservation& rig, const gtsam::Pose3& T_odom_base) {
  auto& s = *impl_;
  ++s.kf_index;
  int tracked = 0;
  // As many as there are cameras: a landmark's may be silent in a later frame.
  for (const auto& c : rig.cameras) s.depths.resize(std::max(s.depths.size(), c.id + 1));
  for (size_t c = 0; c < rig.obs.size(); ++c)
    tracked += s.add_landmarks(rig.obs[c],
                               c < s.rig_use.size() ? s.rig_use[c] : std::vector<KeypointUse>(),
                               T_odom_base * rig.cameras[c].T_base_cam, rig.cameras[c].K,
                               static_cast<int>(rig.cameras[c].id));
  s.last_kf_pose = T_odom_base;
  s.last_kf_inliers = std::max(tracked, 1);
  s.prune();
}

}  // namespace strataslam
