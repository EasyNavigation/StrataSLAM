#include "strataslam/frontend/visual_frontend.hpp"

#include <cmath>
#include <deque>
#include <optional>

#include "strataslam/geometry/gravity.hpp"

namespace strataslam {

struct VisualFrontend::Impl {
  VisualFrontendConfig cfg;
  std::vector<gtsam::Pose3> T_base_cams;  // the primary's first
  VisualTracker tracker;
  gtsam::Pose3 T_odom_base;
  gtsam::Pose3 velocity;  // per-frame body delta
  std::deque<gtsam::Pose3> recent;
  Timestamp last_stamp = 0;
  bool lost_previous = false;
  double run = 0.0, climb = 0.0;  // m, of a rig on the ground over its last metre
  double coasted = 0.0;           // s a rig has gone on at its last velocity (ADR-0245)
  bool force_kf = false;
  TrackingQuality last_quality;
  VisualKeyframeData kf_data;
  std::optional<gtsam::Pose3>
      last_ext;  // external odometry at the previous frame (its increments are the prior)
  gtsam::Pose3 last_kf_base;  // base pose of the last keyframe

  Impl(const VisualFrontendConfig& c, const gtsam::Pose3& T, const std::vector<gtsam::Pose3>& extra)
      : cfg(c), T_base_cams{T}, tracker(c.tracker) {
    T_base_cams.insert(T_base_cams.end(), extra.begin(), extra.end());
  }

  /// One frame as the tracker takes it: the camera's, or the rig's with the first view leading.
  struct Seen {
    const RgbdFrame& f;       ///< the leading camera's
    gtsam::Pose3 T_base_cam;  ///< and where it is
    size_t camera = 0;
    VisualObservation obs;          ///< without a rig
    const RigFrame* rig = nullptr;  ///< with one
    RigObservation rig_obs;

    int measured() const {  ///< keypoints with a 3D point
      int n = 0;
      const auto count = [&n](const VisualObservation& o) {
        for (const auto& p : o.p_cam) n += p.has_value();
      };
      if (!rig) count(obs);
      for (const auto& o : rig_obs.obs) count(o);
      return n;
    }
  };
  Seen see(const SensorFrame& frame) const {
    const RigFrame* rig = T_base_cams.size() > 1 ? frame.rig : nullptr;
    const size_t lead = rig ? rig->views.front().camera : 0;
    Seen seen{
        rig ? *rig->views.front().frame : *frame.rgbd, T_base_cams.at(lead), lead, {}, rig, {}};
    if (!rig) seen.obs = make_observation(seen.f, cfg.tracker.depth);
    if (rig)
      for (const CameraView& v : rig->views) {
        seen.rig_obs.obs.push_back(make_observation(*v.frame, cfg.tracker.depth));
        seen.rig_obs.cameras.push_back(
            {v.frame->K, T_base_cams.at(v.camera), pixel_scale(v.frame->K), v.camera});
      }
    return seen;
  }
  /// The cameras do not open at once: each is put where the base's motion (`delta` in `dt` s) had
  /// it when its own image was taken.
  void place_in_time(Seen& seen, const gtsam::Pose3& delta, double dt) const {
    if (!seen.rig || dt <= 0.0) return;
    const gtsam::Vector6 v = gtsam::Pose3::Logmap(delta) / dt;
    for (size_t i = 1; i < seen.rig->views.size(); ++i) {
      const CameraView& view = seen.rig->views[i];
      const double late = (view.frame->stamp - seen.f.stamp) * 1e-9;
      if (late != 0.0)
        seen.rig_obs.cameras[i].T_base_cam =
            gtsam::Pose3::Expmap(v * late) * T_base_cams.at(view.camera);
    }
  }

  void start_map(const Seen& seen, const gtsam::Pose3& T_base) {
    if (seen.rig)
      tracker.initialize(seen.rig_obs, T_base);
    else
      tracker.initialize(seen.f.K, seen.obs, T_base * seen.T_base_cam);
  }
  /// The pose is the leading camera's, with several cameras too.
  VisualTracker::TrackResult track(const Seen& seen, const gtsam::Pose3& pred_base, bool widen,
                                   double reach_m, double reach_rad) {
    if (!seen.rig)
      return tracker.track(seen.f.K, seen.obs, pred_base * seen.T_base_cam, widen, reach_m,
                           reach_rad);
    const auto r = tracker.track(seen.rig_obs, pred_base, widen, reach_m, reach_rad);
    return {r.ok, r.T_odom_base * seen.T_base_cam, r.matches, r.inliers, r.want_keyframe};
  }
  void add_to_map(const Seen& seen, const gtsam::Pose3& T_odom_cam) {
    if (seen.rig)
      tracker.insert_keyframe(seen.rig_obs, T_odom_cam * seen.T_base_cam.inverse());
    else
      tracker.insert_keyframe(seen.obs, T_odom_cam);
  }

  /// The camera pose with the base's roll and pitch bounded by gravity (`up_base`, from the IMU):
  /// within `max_tilt_error_deg` of it they are the tracking's own (more precise than an IMU on a
  /// moving body), beyond it they are brought back to that bound; heading and camera centre (what
  /// PnP measures) kept. The tracking alone can let them drift by tens of degrees (a corridor),
  /// which turns forward motion into a climb.
  gtsam::Pose3 level_camera(const gtsam::Pose3& T_odom_cam, const gtsam::Pose3& T_base_cam,
                            const Eigen::Vector3d& up_base) const {
    const gtsam::Rot3 R_base = T_odom_cam.rotation() * T_base_cam.rotation().inverse();
    const Eigen::Vector3d up_now =
        R_base.matrix().transpose() * Eigen::Vector3d::UnitZ();  // the tracking's up
    const Eigen::Vector3d up_imu = up_base.normalized();
    const double angle = std::acos(std::clamp(up_now.dot(up_imu), -1.0, 1.0));
    const double bound = cfg.max_tilt_error_deg * M_PI / 180.0;
    if (angle <= bound) return T_odom_cam;
    // The direction at `bound` from gravity on the way to the tracking's: the smallest correction.
    const Eigen::Vector3d axis = up_imu.cross(up_now).normalized();
    const Eigen::Vector3d up_target = Eigen::AngleAxisd(bound, axis) * up_imu;
    return gtsam::Pose3(level_to(R_base, up_target) * T_base_cam.rotation(),
                        T_odom_cam.translation());
  }

  /// The camera lost the frame, or its motion was vetoed, but the external odometry has the motion:
  /// the pose follows it (degraded, so the backend weighs it less) and no tracking loss reaches the
  /// pipeline. After a loss
  /// (`restart_map`) the local map, which no longer matches, starts again from this frame when it
  /// has enough 3D points; after a veto it stays (only that solution was wrong). A keyframe is made
  /// once the robot has moved.
  FrontendResult& bridge(const Seen& seen, const gtsam::Pose3& new_base, const gtsam::Pose3& delta,
                         FrontendResult& res, bool restart_map) {
    res.delta = delta;
    res.T_odom_base = new_base;
    res.valid = true;
    res.quality.state = TrackingState::Degraded;
    last_quality = res.quality;
    T_odom_base = new_base;
    velocity = delta;
    recent.clear();
    recent.push_back(new_base);
    // No new map: the old one, with a wider search.
    lost_previous = restart_map && seen.measured() < cfg.tracker.min_inliers;
    if (lost_previous) return res;
    if (restart_map) start_map(seen, new_base);
    const gtsam::Pose3 moved = last_kf_base.between(new_base);
    if (moved.translation().norm() > cfg.tracker.keyframe_translation ||
        gtsam::Rot3::Logmap(moved.rotation()).norm() * 180.0 / M_PI >
            cfg.tracker.keyframe_rotation_deg) {
      if (!restart_map) add_to_map(seen, new_base * seen.T_base_cam);
      store_keyframe(seen);
      last_kf_base = new_base;
      res.is_keyframe = true;
    }
    return res;
  }

  void store_keyframe(const Seen& seen) {
    const auto data = [&](const RgbdFrame& f, const VisualObservation& obs, size_t camera,
                          const gtsam::Pose3& T_base_cam) {
      VisualKeyframeData d;
      d.keypoints = obs.keypoints;
      d.p_cam = obs.p_cam;
      d.K = f.K;
      d.cloud = depth_to_cloud(f.depth, f.K, cfg.cloud_stride, cfg.tracker.depth);
      d.camera = camera;
      d.T_base_cam = T_base_cam;
      return d;
    };
    if (!seen.rig) {
      kf_data = data(seen.f, seen.obs, 0, seen.T_base_cam);
      return;
    }
    const auto view = [&](size_t i) {
      const CameraView& v = seen.rig->views[i];
      return data(*v.frame, seen.rig_obs.obs[i], v.camera, seen.rig_obs.cameras[i].T_base_cam);
    };
    kf_data = view(0);
    for (size_t i = 1; i < seen.rig->views.size(); ++i) kf_data.others.push_back(view(i));
  }
};

VisualFrontend::VisualFrontend(const VisualFrontendConfig& c, const gtsam::Pose3& T_base_camera,
                               const std::vector<gtsam::Pose3>& T_base_extra_cameras)
    : impl_(std::make_unique<Impl>(c, T_base_camera, T_base_extra_cameras)) {}
VisualFrontend::~VisualFrontend() = default;

TrackingQuality VisualFrontend::quality() const { return impl_->last_quality; }
const VisualKeyframeData& VisualFrontend::last_keyframe() const { return impl_->kf_data; }
const std::vector<KeypointUse>& VisualFrontend::last_keypoint_use() const {
  const auto& rig = impl_->tracker.last_rig_use();
  return rig.empty() ? impl_->tracker.last_keypoint_use() : rig.front();
}

void VisualFrontend::place_extra_camera(size_t i, const gtsam::Pose3& T_base_camera) {
  impl_->T_base_cams.at(i + 1) = T_base_camera;
}

void VisualFrontend::request_keyframe() { impl_->force_kf = true; }

void VisualFrontend::reset(const gtsam::Pose3& T_init) {
  auto& s = *impl_;
  s.tracker.reset();
  s.T_odom_base = T_init;
  s.velocity = gtsam::Pose3();
  s.recent.clear();
  s.recent.push_back(T_init);
  s.last_stamp = 0;
  s.lost_previous = false;
  s.coasted = s.run = s.climb = 0.0;
  s.last_quality = TrackingQuality();
  s.last_ext.reset();
}

void VisualFrontend::moved(const gtsam::Pose3& M) {
  auto& s = *impl_;
  s.tracker.moved(M);
  s.T_odom_base = M * s.T_odom_base;
  for (auto& T : s.recent) T = M * T;
  s.last_kf_base = M * s.last_kf_base;
}

FrontendResult VisualFrontend::process(const SensorFrame& frame) {
  auto& s = *impl_;
  FrontendResult res;
  if (!frame.rgbd) return res;
  Impl::Seen seen = s.see(frame);
  const RgbdFrame& f = seen.f;
  const gtsam::Pose3 T_cam_base = seen.T_base_cam.inverse();
  // Motion of the base since the previous frame by the robot's own odometry (wheels), when it has
  // both.
  std::optional<gtsam::Pose3> ext_delta;
  if (frame.odom && s.last_ext) ext_delta = s.last_ext->between(frame.odom->pose);
  s.last_ext = frame.odom ? std::optional<gtsam::Pose3>(frame.odom->pose) : std::nullopt;

  if (!s.tracker.initialized()) {
    // Needs enough 3D points to start a map.
    const int valid = seen.measured();
    if (valid < s.cfg.tracker.min_inliers) {
      s.last_quality.state = TrackingState::Lost;
      res.quality = s.last_quality;
      return res;
    }
    s.start_map(seen, s.T_odom_base);
    s.store_keyframe(seen);
    s.last_kf_base = s.T_odom_base;
    s.last_stamp = f.stamp;
    s.last_quality = TrackingQuality();
    s.last_quality.inliers = valid;
    res.valid = true;
    res.is_keyframe = true;
    res.T_odom_base = s.T_odom_base;
    res.quality = s.last_quality;
    return res;
  }

  // Prediction: the external odometry's motion when there is one; otherwise constant velocity (no
  // extrapolation across data gaps or after a loss).
  const double dt = s.last_stamp ? (f.stamp - s.last_stamp) * 1e-9 : 0.0;
  const bool gap = dt > 0.5;
  const gtsam::Pose3 pred_base = ext_delta ? s.T_odom_base * *ext_delta
                                 : (gap || (s.lost_previous && s.coasted == 0.0))
                                     ? s.T_odom_base
                                     : s.T_odom_base * s.velocity;
  if (!gap) s.place_in_time(seen, s.T_odom_base.between(pred_base), dt);
  // A body does not change its velocity by more than so much from one frame to the next: a
  // consensus that says so is of points that are not where they were measured, or not still.
  double reach_m = 0.0, reach_rad = 0.0;
  if (!gap && !ext_delta && (seen.rig || !s.lost_previous) &&
      (s.recent.size() == 4 || s.coasted > 0.0)) {
    reach_m = 0.075 + 3.0 * dt + s.coasted;
    reach_rad = 0.075 + 2.25 * dt + s.coasted;
  }
  const auto tr = s.track(seen, pred_base, gap || s.lost_previous, reach_m, reach_rad);

  TrackingQuality q;
  q.inliers = tr.inliers;
  q.fitness = tr.matches > 0 ? static_cast<double>(tr.inliers) / tr.matches : 0.0;
  q.state = !tr.ok                                     ? TrackingState::Lost
            : tr.inliers >= s.cfg.tracker.good_inliers ? TrackingState::Good
                                                       : TrackingState::Degraded;
  s.last_quality = q;
  res.quality = q;
  s.last_stamp = f.stamp;
  // The robot's own odometry vetoes a motion it could not have made (a wrong PnP solution): such a
  // frame is carried by the odometry, like a lost one.
  bool implausible = false;
  if (tr.ok && ext_delta) {
    const gtsam::Pose3 cam_delta = s.T_odom_base.between(tr.T_odom_cam * T_cam_base);
    const double trans_err = (cam_delta.translation() - ext_delta->translation()).norm();
    const double rot_err_deg =
        gtsam::Rot3::Logmap(cam_delta.rotation().between(ext_delta->rotation())).norm() * 180.0 /
        M_PI;
    implausible = trans_err > s.cfg.veto_m + s.cfg.veto_ratio * ext_delta->translation().norm() ||
                  rot_err_deg > s.cfg.veto_deg;
  }
  if ((!tr.ok || implausible) && ext_delta) {
    // The camera measured nothing usable: the attitude is the IMU's, when there is one.
    const gtsam::Pose3 bridged =
        frame.up_base
            ? gtsam::Pose3(level_to(pred_base.rotation(), *frame.up_base), pred_base.translation())
            : pred_base;
    return s.bridge(seen, bridged, s.T_odom_base.between(bridged), res, !tr.ok);
  }
  // Several cameras that match nothing for a moment (the dark, a blur) still see: the body goes on
  // as it was going and the local map starts again there. Not for long: that is no measurement.
  constexpr double kCoast = 1.0;  // s
  if (!tr.ok && seen.rig && !gap && !s.recent.empty() && s.coasted + dt <= kCoast) {
    s.coasted += dt;
    const gtsam::Pose3 on =
        frame.up_base
            ? gtsam::Pose3(level_to(pred_base.rotation(), *frame.up_base), pred_base.translation())
            : pred_base;
    return s.bridge(seen, on, s.T_odom_base.between(on), res, true);
  }
  if (!tr.ok) {
    s.lost_previous = true;
    s.coasted = 0.0;
    if (seen.rig) s.recent.clear();
    return res;
  }
  s.lost_previous = false;
  s.coasted = std::max(0.0, s.coasted - 0.2 * dt);
  const gtsam::Pose3 T_odom_cam =
      frame.up_base ? s.level_camera(tr.T_odom_cam, seen.T_base_cam, *frame.up_base)
                    : tr.T_odom_cam;
  gtsam::Pose3 new_base = T_odom_cam * T_cam_base;
  if (seen.rig && s.cfg.on_ground) {
    // What runs on the ground goes along its own floor plane, ramps included: a climb out of
    // it that lasts is of points mirrored in the floor.
    const Eigen::Vector3d step = s.T_odom_base.between(new_base).translation();
    const double run = std::hypot(step.x(), step.y());
    s.run = s.run * std::exp(-run) + run;  // over the last metre
    s.climb = s.climb * std::exp(-run) + step.z();
    const double most = 0.01 + 0.03 * s.run;
    const double cut = s.climb - std::clamp(s.climb, -most, most);
    s.climb -= cut;
    new_base = new_base * gtsam::Pose3(gtsam::Rot3(), Eigen::Vector3d(0, 0, -cut));
  }
  res.delta = s.T_odom_base.between(new_base);
  s.recent.push_back(new_base);
  if (s.recent.size() > 4) s.recent.pop_front();
  const size_t n = s.recent.size() - 1;
  s.velocity =
      n == 0
          ? res.delta
          : gtsam::Pose3::Expmap(gtsam::Pose3::Logmap(s.recent.front().between(s.recent.back())) /
                                 static_cast<double>(n));
  s.T_odom_base = new_base;
  res.T_odom_base = new_base;
  res.valid = true;
  if (tr.want_keyframe || s.force_kf) {
    s.force_kf = false;
    s.add_to_map(seen, new_base * seen.T_base_cam);
    s.store_keyframe(seen);
    s.last_kf_base = new_base;
    res.is_keyframe = true;
  }
  return res;
}

}  // namespace strataslam
