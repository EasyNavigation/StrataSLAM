#include "strataslam/frontend/visual_tracker.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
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
    int n_obs = 1;  // measurements averaged into `p`
  };
  VisualTrackerConfig cfg;
  std::vector<Landmark> map;
  bool init = false;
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

  /// A landmark seen again, where this measurement puts it: a running average over successive depth
  /// measurements (bounded memory), which averages out the depth noise frozen into a single-shot
  /// triangulation.
  void seen(Landmark& lm, const gtsam::Pose3& T_odom_cam,
            const std::optional<Eigen::Vector3d>& p_cam) const {
    lm.last_kf = kf_index;  // keeps recently seen landmarks alive
    if (cfg.refine_landmarks && p_cam && lm.n_obs < cfg.landmark_max_obs) {
      lm.p = (lm.p * lm.n_obs + T_odom_cam.transformFrom(*p_cam)) / (lm.n_obs + 1);
      ++lm.n_obs;
    }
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
                    const gtsam::Pose3& T_odom_cam) {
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
      ++added;
    }
    return tracked;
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
}
bool VisualTracker::initialized() const { return impl_->init; }
const std::vector<KeypointUse>& VisualTracker::last_keypoint_use() const { return impl_->use; }
size_t VisualTracker::map_size() const { return impl_->map.size(); }

void VisualTracker::initialize(const CameraIntrinsics&, const VisualObservation& obs,
                               const gtsam::Pose3& T) {
  auto& s = *impl_;
  reset();
  s.init = true;
  s.last_kf_pose = T;
  s.use.assign(obs.keypoints.size(), KeypointUse::Unmatched);
  insert_keyframe(obs, T);
  s.last_kf_inliers = static_cast<int>(s.map.size());
}

VisualTracker::TrackResult VisualTracker::track(const CameraIntrinsics& K,
                                                const VisualObservation& obs,
                                                const gtsam::Pose3& pred, bool widen) {
  auto& s = *impl_;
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
  if (out.matches < s.cfg.min_inliers) return out;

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
  out.ok = out.inliers >= s.cfg.min_inliers;
  if (!out.ok) return out;
  for (int i : pnp.inliers) {
    s.use[pairs[i].first] = KeypointUse::Inlier;
    s.seen(s.map[pairs[i].second], out.T_odom_cam, obs.p_cam[pairs[i].first]);
  }
  out.want_keyframe = s.wants_keyframe(out.T_odom_cam, out.inliers);
  return out;
}

void VisualTracker::insert_keyframe(const VisualObservation& obs, const gtsam::Pose3& T_odom_cam) {
  auto& s = *impl_;
  ++s.kf_index;
  const int tracked = s.add_landmarks(obs, s.use, T_odom_cam);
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
                                                   const gtsam::Pose3& pred, bool widen) {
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
  if (out.matches < s.cfg.min_inliers) return out;
  RigPoseConfig rc;
  rc.reprojection_px = s.cfg.ransac_reprojection_px;
  rc.iterations = s.cfg.ransac_iterations;
  rc.pixel_sigma = s.cfg.pixel_sigma;
  rc.depth_sigma_coeff = s.cfg.depth_sigma_coeff;
  rc.depth_sigma_floor = s.cfg.depth_sigma_floor;
  const RigPose pose = solve_rig_pose(matches, rig.cameras, pred, rc);
  if (!pose.ok) return out;
  out.inliers = static_cast<int>(pose.inliers.size());
  out.T_odom_base = pose.T_obj_base;
  out.ok = out.inliers >= s.cfg.min_inliers;
  if (!out.ok) return out;
  // A landmark two cameras see at once is averaged with both.
  for (const int i : pose.inliers) {
    const Pair& p = pairs[i];
    s.rig_use[p.camera][p.keypoint] = KeypointUse::Inlier;
    s.seen(s.map[p.landmark], out.T_odom_base * rig.cameras[p.camera].T_base_cam,
           rig.obs[p.camera].p_cam[p.keypoint]);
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
  for (size_t c = 0; c < rig.obs.size(); ++c)
    tracked += s.add_landmarks(rig.obs[c],
                               c < s.rig_use.size() ? s.rig_use[c] : std::vector<KeypointUse>(),
                               T_odom_base * rig.cameras[c].T_base_cam);
  s.last_kf_pose = T_odom_base;
  s.last_kf_inliers = std::max(tracked, 1);
  s.prune();
}

}  // namespace strataslam
