#include "strataslam/backend/floor_graph.hpp"

#include <gtsam/inference/Symbol.h>
#include <gtsam/linear/NoiseModel.h>
#include <gtsam/navigation/AttitudeFactor.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/nonlinear/Marginals.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/slam/PoseTranslationPrior.h>
#include <gtsam/slam/PriorFactor.h>

#include <algorithm>
#include <cmath>
#include <string>
#include <tuple>
#include <unordered_set>
#include <vector>

#include "strataslam/backend/factors.hpp"
#include "strataslam/common/gtsam_compat.hpp"
#include "strataslam/common/logging.hpp"
#include "strataslam/sensors/input_checks.hpp"

namespace strataslam {

using gtsam::Symbol;

namespace {
gtsam::Key key(KeyframeId id) { return gtsam::Symbol('k', id); }
/// The floor's frame in east, north and up (ADR-0230).
gtsam::Key earth_key() { return gtsam::Symbol('g', 0); }

/// Finite, and nearer than kMaxPosition: a step of 1e300 m left the graph unsolvable for good
/// (audit 2026-12-08, ROB-05).
bool finite(const gtsam::Pose3& p) {
  return p.matrix().allFinite() && p.translation().norm() < kMaxPosition;
}

/// Every pose of an estimate (the graphs hold poses only) is finite.
bool finite(const gtsam::Values& values) {
  for (const gtsam::Key k : values.keys())
    if (!finite(values.at<gtsam::Pose3>(k))) return false;
  return true;
}

gtsam::SharedNoiseModel diag_model(double sr, double st) {
  return gtsam::noiseModel::Diagonal::Sigmas(
      (gtsam::Vector(6) << sr, sr, sr, st, st, st).finished());
}

EdgeRecord make_edge(const std::string& type, KeyframeId a, KeyframeId b, const gtsam::Pose3& m,
                     const gtsam::Vector6& sigmas) {
  EdgeRecord e;
  e.type = type;
  e.from = a;
  e.to = b;
  const Eigen::Quaterniond q(m.rotation().matrix());
  e.measurement = {m.x(), m.y(), m.z(), q.x(), q.y(), q.z(), q.w()};
  e.info_dim = 6;
  // Upper triangle of the diagonal information matrix (rot, rot, rot, trans, trans, trans).
  for (int i = 0; i < 6; ++i)
    for (int j = i; j < 6; ++j)
      e.information.push_back(i == j ? 1.0 / (sigmas(i) * sigmas(i)) : 0.0);
  return e;
}

EdgeRecord make_edge(const std::string& type, KeyframeId a, KeyframeId b, const gtsam::Pose3& m,
                     const Eigen::Matrix<double, 6, 6>& information) {
  EdgeRecord e = make_edge(type, a, b, m, gtsam::Vector6(gtsam::Vector6::Ones()));
  e.information.clear();
  for (int i = 0; i < 6; ++i)
    for (int j = i; j < 6; ++j) e.information.push_back(information(i, j));
  return e;
}

EdgeRecord make_edge(const std::string& type, KeyframeId a, KeyframeId b, const gtsam::Pose3& m,
                     double sr, double st) {
  return make_edge(type, a, b, m, (gtsam::Vector6() << sr, sr, sr, st, st, st).finished());
}
}  // namespace

FloorGraph::FloorGraph(FloorId id, const gtsam::Pose3& T_odom_floor, const BackendConfig& config)
    : id_(id), T_odom_floor_(T_odom_floor), cfg_(config) {
  isam_ = std::make_unique<gtsam::ISAM2>(isam_params());
}

Pose4 FloorGraph::origin() const {
  const auto R = T_odom_floor_.rotation().matrix();
  return Pose4(heading_of(R), T_odom_floor_.translation());
}

Result<void> FloorGraph::add_keyframe(
    KeyframeId id, Timestamp stamp, SessionId session, const gtsam::Pose3& T_floor_base,
    std::optional<KeyframeId> odom_from, const gtsam::Pose3& odom_rel, double noise_scale,
    std::optional<KeyframeId> bridge_from, std::optional<double> baro_dz,
    std::optional<double> bridge_blind_s, std::optional<double> bridge_travel_m,
    const std::optional<Eigen::Matrix<double, 6, 6>>& odom_shape) {
  // Checked before anything changes (ADR-0100): a NaN odometry step made ISAM2 throw at this
  // keyframe and at every one after it, the floor's graph lost for the rest of the session.
  if (has(id)) return Error{"keyframe " + std::to_string(id) + " is already in the floor graph"};
  if (!finite(T_floor_base)) return Error{"keyframe pose not finite"};
  if (!std::isfinite(noise_scale) || noise_scale <= 0)
    return Error{"odometry noise scale not finite and positive"};
  const bool odometry = odom_from && has(*odom_from);
  if (odometry && !finite(odom_rel)) return Error{"odometry step not finite"};
  if (odom_shape && (!odom_shape->allFinite() ||
                     Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, 6, 6>>(*odom_shape)
                             .eigenvalues()
                             .minCoeff() <= 0))
    return Error{"odometry covariance shape not finite and positive definite"};
  gtsam::NonlinearFactorGraph fg;
  gtsam::Values vals;
  std::vector<EdgeRecord> edges;
  vals.insert(key(id), T_floor_base);
  if (order_.empty()) {
    fg.add(gtsam::PriorFactor<gtsam::Pose3>(key(id), T_floor_base, diag_model(1e-4, 1e-4)));
  }
  if (odometry && odom_shape) {
    const gtsam::Vector6 s =
        (gtsam::Vector6() << cfg_.odom_sigma_rot, cfg_.odom_sigma_rot, cfg_.odom_sigma_rot,
         cfg_.odom_sigma_trans, cfg_.odom_sigma_trans, cfg_.odom_sigma_trans)
            .finished();
    Eigen::Matrix<double, 6, 6> C = s.asDiagonal() * *odom_shape * s.asDiagonal();
    C = 0.5 * (C + C.transpose());
    fg.add(gtsam::BetweenFactor<gtsam::Pose3>(key(*odom_from), key(id), odom_rel,
                                              gtsam::noiseModel::Gaussian::Covariance(C)));
    edges.push_back(
        make_edge("odometry", *odom_from, id, odom_rel, Eigen::Matrix<double, 6, 6>(C.inverse())));
  } else if (odometry) {
    fg.add(gtsam::BetweenFactor<gtsam::Pose3>(
        key(*odom_from), key(id), odom_rel,
        diag_model(cfg_.odom_sigma_rot * noise_scale, cfg_.odom_sigma_trans * noise_scale)));
    edges.push_back(make_edge("odometry", *odom_from, id, odom_rel,
                              cfg_.odom_sigma_rot * noise_scale,
                              cfg_.odom_sigma_trans * noise_scale));
  } else if (bridge_from && has(*bridge_from)) {
    const gtsam::Pose3 rel =
        estimate_.exists(key(*bridge_from))
            ? estimate_.at<gtsam::Pose3>(key(*bridge_from)).between(T_floor_base)
            : nodes_.at(*bridge_from).initial.between(T_floor_base);
    const auto [sigma_rot, sigma_trans] =
        bridge_sigmas(*bridge_from, stamp, session, bridge_blind_s);
    // Across the floor the odometry drifted with the distance it went (ADR-0093): a robot back on
    // its first floor after 450 m of 100 m corridors on two others arrived 27 m from the elevator
    // it rode, held there by a 1 m bridge that the loop closures at the arrival could not pass.
    const double sigma_xy =
        std::max(sigma_trans, cfg_.bridge_drift * bridge_travel_m.value_or(0.0));
    const gtsam::Vector6 sigmas =
        (gtsam::Vector6() << sigma_rot, sigma_rot, sigma_rot, sigma_xy, sigma_xy, sigma_trans)
            .finished();
    if (!sigmas.allFinite()) return Error{"bridge sigmas not finite"};
    fg.add(gtsam::BetweenFactor<gtsam::Pose3>(key(*bridge_from), key(id), rel,
                                              gtsam::noiseModel::Diagonal::Sigmas(sigmas)));
    edges.push_back(make_edge("bridge", *bridge_from, id, rel, sigmas));
  }
  if (!order_.empty() && fg.size() == 0) {
    // Nothing links this keyframe to the graph (its predecessor is on another floor or was never
    // added): a weak prior keeps the linear system determined instead of aborting inside ISAM2.
    fg.add(gtsam::PriorFactor<gtsam::Pose3>(key(id), T_floor_base, diag_model(10.0, 100.0)));
  }
  // A height difference that is not a number (a barometer that read 0 Pa) drops its factor only.
  if (odometry && baro_dz && std::isfinite(*baro_dz)) {
    fg.add(BaroDeltaZFactor(key(*odom_from), key(id), *baro_dz,
                            gtsam::noiseModel::Isotropic::Sigma(1, cfg_.baro_sigma)));
  }
  if (auto r = commit(fg, vals); !r) return r;
  nodes_[id] = {id, stamp, session, T_floor_base};
  order_.push_back(id);
  edges_.insert(edges_.end(), edges.begin(), edges.end());
  return {};
}

Result<void> FloorGraph::load(const std::vector<Node>& nodes,
                              const std::vector<EdgeRecord>& edges) {
  if (!nodes_.empty()) return Error{"a map is loaded into an empty floor graph only"};
  if (nodes.empty()) return Error{"no keyframe to load"};
  gtsam::NonlinearFactorGraph fg;
  gtsam::Values vals;
  std::map<KeyframeId, Node> loaded;
  for (const Node& n : nodes) {
    if (!finite(n.initial))
      return Error{strprintf("keyframe %lu: pose not finite", (unsigned long)n.id)};
    if (!loaded.emplace(n.id, n).second)
      return Error{strprintf("keyframe %lu given twice", (unsigned long)n.id)};
    vals.insert(key(n.id), n.initial);
    fg.add(gtsam::PriorFactor<gtsam::Pose3>(key(n.id), n.initial,
                                            diag_model(cfg_.map_sigma_rot, cfg_.map_sigma_trans)));
  }
  std::vector<EdgeRecord> kept;
  for (const EdgeRecord& e : edges) {
    if (!loaded.count(e.from) || !loaded.count(e.to)) continue;
    if (e.measurement.size() != 7 || e.info_dim != 6 || e.information.size() != 21)
      return Error{strprintf("edge %lu -> %lu: not a pose measurement", (unsigned long)e.from,
                             (unsigned long)e.to)};
    const Eigen::Quaterniond q(e.measurement[6], e.measurement[3], e.measurement[4],
                               e.measurement[5]);
    if (!std::isfinite(q.norm()) || q.norm() < 1e-9)
      return Error{strprintf("edge %lu -> %lu: rotation not usable", (unsigned long)e.from,
                             (unsigned long)e.to)};
    const gtsam::Pose3 m(gtsam::Rot3(q.normalized().toRotationMatrix()),
                         gtsam::Point3(e.measurement[0], e.measurement[1], e.measurement[2]));
    Eigen::Matrix<double, 6, 6> info;
    for (int i = 0, k = 0; i < 6; ++i)
      for (int j = i; j < 6; ++j, ++k) info(i, j) = info(j, i) = e.information[k];
    if (!info.allFinite() ||
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, 6, 6>>(info).eigenvalues().minCoeff() <=
            0)
      return Error{strprintf("edge %lu -> %lu: information not positive definite",
                             (unsigned long)e.from, (unsigned long)e.to)};
    fg.add(gtsam::BetweenFactor<gtsam::Pose3>(key(e.from), key(e.to), m,
                                              gtsam::noiseModel::Gaussian::Information(info)));
    kept.push_back(e);
  }
  if (auto r = commit(fg, vals); !r) return r;
  nodes_ = std::move(loaded);
  for (const Node& n : nodes) order_.push_back(n.id);
  sort_by_stamp();
  edges_ = std::move(kept);
  return {};
}

// The odometry of a new session starts where the last one ended, but the body went on moving while
// the frontend was blind (a lost tracking's timeout, a relocalization that failed): a fixed 1 m
// left a 10 s blackout's 12 m and 47 deg so unlikely that the Mahalanobis gate refused every right
// loop back to the earlier session (222 on a simulated run), and the map stayed in two pieces. A
// link within one session (a floor revisited) is measured by the odometry all along and keeps the
// base sigmas, and so does one across sessions that the odometry followed all along (a ride it
// restarted for, ADR-0086): only the time it was blind counts.
std::pair<double, double> FloorGraph::bridge_sigmas(KeyframeId from, Timestamp stamp,
                                                    SessionId session,
                                                    std::optional<double> blind_s) const {
  const Node& a = nodes_.at(from);
  if (a.session == session) return {cfg_.bridge_sigma_rot, cfg_.bridge_sigma_trans};
  const double blind = std::max(0.0, blind_s ? *blind_s : (stamp - a.stamp) * 1e-9);
  // The speed before the loss: from the keyframe before `from` in its session.
  double speed = cfg_.bridge_speed;
  const auto at = std::find(order_.rbegin(), order_.rend(), from);
  for (auto it = at == order_.rend() ? at : std::next(at); it != order_.rend(); ++it) {
    const Node& b = nodes_.at(*it);
    if (b.session != a.session) continue;
    const double dt = (a.stamp - b.stamp) * 1e-9;
    if (dt > 0)
      speed = std::max(speed, (a.initial.translation() - b.initial.translation()).norm() / dt);
    break;
  }
  return {std::min(M_PI, std::max(cfg_.bridge_sigma_rot, cfg_.bridge_turn_rate * blind)),
          std::max(cfg_.bridge_sigma_trans, speed * blind)};
}

Result<void> FloorGraph::add_gravity(KeyframeId id, const Eigen::Vector3d& up_body, double sigma) {
  if (!has(id)) return {};
  if (!up_body.allFinite() || up_body.norm() < 1e-9 || !std::isfinite(sigma) || sigma <= 0)
    return Error{"gravity direction not usable (zero or not finite)"};
  gtsam::NonlinearFactorGraph fg;
  fg.add(gtsam::Pose3AttitudeFactor(key(id), gtsam::Unit3(0, 0, 1),
                                    gtsam::noiseModel::Isotropic::Sigma(2, sigma),
                                    gtsam::Unit3(up_body)));
  return commit(fg, gtsam::Values());
}

Result<void> FloorGraph::relevel(KeyframeId from, const gtsam::Rot3& turn,
                                 const std::vector<Up>& ups) {
  constexpr double kFree = 0.1;  // rad: more than any offset corrected
  if (order_.empty() || !isam_) return {};
  gtsam::NonlinearFactorGraph levelled;
  size_t told = 0;
  const auto own = [&](gtsam::Key k) {
    const gtsam::Symbol s(k);
    return s.chr() == 'k' && s.index() >= from;
  };
  const auto attitude = [&](gtsam::Key k, const Eigen::Vector3d& up,
                            const gtsam::SharedNoiseModel& noise) {
    levelled.add(gtsam::Pose3AttitudeFactor(k, gtsam::Unit3(0, 0, 1), noise, gtsam::Unit3(up)));
    ++told;
  };
  std::optional<size_t> first;  // the prior that holds the floor's first keyframe
  for (const auto& f : graph_) {
    const auto* up = dynamic_cast<const gtsam::Pose3AttitudeFactor*>(f.get());
    if (up && own(up->keys().front())) {
      attitude(up->keys().front(), turn.rotate(measured_direction(*up).unitVector()),
               up->noiseModel());
      continue;
    }
    if (!first && own(key(order_.front())) && f->keys().size() == 1 &&
        f->keys().front() == key(order_.front()) &&
        dynamic_cast<const gtsam::PriorFactor<gtsam::Pose3>*>(f.get()))
      first = levelled.size();
    levelled.push_back(f);
  }
  for (const Up& u : ups) {
    if (!has(u.id) || u.id < from || !u.up.allFinite() || u.up.norm() < 1e-9 || !(u.sigma_rad > 0))
      continue;
    attitude(key(u.id), u.up, gtsam::noiseModel::Isotropic::Sigma(2, u.sigma_rad));
  }
  if (told == 0) return {};
  if (first) {
    const gtsam::Pose3 held =
        dynamic_cast<const gtsam::PriorFactor<gtsam::Pose3>&>(*levelled.at(*first)).prior();
    // Its place and its heading, about the floor's vertical; its tilt is the IMU's to tell.
    const Eigen::Matrix3d R = held.rotation().matrix();
    Eigen::Matrix<double, 6, 6> C = Eigen::Matrix<double, 6, 6>::Identity() * 1e-8;
    C.block<3, 3>(0, 0) =
        R.transpose() * Eigen::Vector3d(kFree * kFree, kFree * kFree, 1e-8).asDiagonal() * R;
    levelled.replace(*first,
                     gtsam::PriorFactor<gtsam::Pose3>(key(order_.front()), held,
                                                      gtsam::noiseModel::Gaussian::Covariance(C))
                         .clone());
  }
  std::swap(graph_, levelled);
  auto solved = optimize_batch();
  if (solved) return {};
  std::swap(graph_, levelled);
  rebuild_isam(/*refresh_estimate=*/false);
  return solved;
}

std::optional<gtsam::Pose3> FloorGraph::T_enu_floor() const {
  if (!estimate_.exists(earth_key())) return std::nullopt;
  return estimate_.at<gtsam::Pose3>(earth_key());
}

Result<void> FloorGraph::add_gnss(KeyframeId id, const Eigen::Vector3d& antenna,
                                  const Eigen::Vector3d& enu, double sigma_h, double sigma_v) {
  if (!has(id)) return {};
  if (!antenna.allFinite() || !enu.allFinite() || !std::isfinite(sigma_h) || sigma_h <= 0 ||
      !std::isfinite(sigma_v) || sigma_v <= 0)
    return Error{"GNSS fix not usable (not finite, or without an uncertainty)"};
  // Errors that last tau, seen every dt: each counts as 2 tau / dt times its variance.
  const double lasts = std::sqrt(std::max(1.0, 2.0 * cfg_.gnss_error_lasts_s / cfg_.gnss_every_s));
  const auto factor = [&](const Fix& f) {
    // One reflected on a wall is metres off whatever the receiver says.
    return GnssFactor(earth_key(), key(f.keyframe), f.antenna, f.enu,
                      gtsam::noiseModel::Robust::Create(
                          gtsam::noiseModel::mEstimator::Cauchy::Create(cfg_.gnss_cauchy_k),
                          gtsam::noiseModel::Diagonal::Sigmas(
                              lasts * gtsam::Vector3(f.sigma_h, f.sigma_h, f.sigma_v))));
  };
  gtsam::NonlinearFactorGraph fg;
  const Fix fix{id, antenna, enu, sigma_h, sigma_v};
  if (estimate_.exists(earth_key())) {
    fg.add(factor(fix));
    return commit(fg, gtsam::Values());
  }
  waiting_fixes_.push_back(fix);
  if (waiting_fixes_.size() < cfg_.gnss_min_fixes) return {};
  // Where the floor is by its fixes so far: heading, east and north by weighted least squares.
  double W = 0.0, sigma = 0.0;
  Eigen::Vector3d ma = Eigen::Vector3d::Zero(), mb = Eigen::Vector3d::Zero();
  const auto at = [&](const Fix& f) -> Eigen::Vector3d {
    return pose(f.keyframe).transformFrom(gtsam::Point3(f.antenna));
  };
  for (const Fix& f : waiting_fixes_) {
    const double w = 1.0 / (f.sigma_h * f.sigma_h);
    W += w;
    sigma += w * f.sigma_h;
    ma += w * at(f);
    mb += w * f.enu;
  }
  ma /= W;
  mb /= W;
  sigma /= W;
  double c = 0.0, s = 0.0, reach = 0.0;
  for (const Fix& f : waiting_fixes_) {
    const double w = 1.0 / (f.sigma_h * f.sigma_h);
    const Eigen::Vector3d a = at(f) - ma, b = f.enu - mb;
    c += w * (a.x() * b.x() + a.y() * b.y());
    s += w * (a.x() * b.y() - a.y() * b.x());
    reach = std::max(reach, a.head<2>().norm());
  }
  if (2.0 * reach < std::max(cfg_.gnss_min_span_m, cfg_.gnss_min_span * sigma)) return {};
  const gtsam::Rot3 R = gtsam::Rot3::Yaw(std::atan2(s, c));
  const gtsam::Pose3 G(R, gtsam::Point3(mb - R.matrix() * ma));
  fg.add(gtsam::Pose3AttitudeFactor(earth_key(), gtsam::Unit3(0, 0, 1),
                                    gtsam::noiseModel::Isotropic::Sigma(2, cfg_.gnss_tilt_sigma),
                                    gtsam::Unit3(0, 0, 1)));
  for (const Fix& f : waiting_fixes_) fg.add(factor(f));
  gtsam::Values vals;
  vals.insert(earth_key(), G);
  waiting_fixes_.clear();
  return commit(fg, vals, 3);
}

Result<void> FloorGraph::add_plane(KeyframeId id, const Eigen::Vector3d& up_body) {
  if (!has(id)) return {};
  if (!up_body.allFinite() || up_body.norm() < 1e-9)
    return Error{"plane normal not usable (zero or not finite)"};
  gtsam::NonlinearFactorGraph fg;
  // Height only: x and y stay free (a huge sigma), as the heading does in the attitude factor.
  fg.add(gtsam::PoseTranslationPrior<gtsam::Pose3>(
      key(id), gtsam::Point3(0, 0, 0),
      gtsam::noiseModel::Diagonal::Sigmas(gtsam::Vector3(1e4, 1e4, cfg_.plane_sigma))));
  fg.add(gtsam::Pose3AttitudeFactor(
      key(id), gtsam::Unit3(0, 0, 1),
      gtsam::noiseModel::Isotropic::Sigma(2, cfg_.plane_attitude_sigma), gtsam::Unit3(up_body)));
  return commit(fg, gtsam::Values());
}

gtsam::Pose3 FloorGraph::pose(KeyframeId id) const {
  if (estimate_.exists(key(id))) return estimate_.at<gtsam::Pose3>(key(id));
  return nodes_.at(id).initial;
}

std::vector<KeyframeId> FloorGraph::keyframe_ids() const { return order_; }

void FloorGraph::sort_by_stamp() {
  std::stable_sort(order_.begin(), order_.end(), [&](KeyframeId a, KeyframeId b) {
    return nodes_.at(a).stamp < nodes_.at(b).stamp;
  });
}

gtsam::Matrix FloorGraph::joint_covariance(KeyframeId a, KeyframeId b, bool exact) const {
  const gtsam::Key ka = key(a), kb = key(b);
  // From iSAM2's Bayes tree, by its shortcuts: the whole graph eliminated again for every loop
  // candidate took 41 ms at 8000 keyframes and grew faster than the graph (audit PERF-01).
  if (!exact && isam_->getLinearizationPoint().exists(ka) &&
      isam_->getLinearizationPoint().exists(kb)) {
    std::optional<gtsam::Matrix> shortcut;
    try {
      const auto joint = isam_->joint(ka, kb);
      const gtsam::Matrix info = joint->hessian(gtsam::Ordering{ka, kb}).first;
      if (info.rows() == 12 && info.allFinite()) {
        const Eigen::LDLT<gtsam::Matrix> ldlt(info);
        if (ldlt.info() == Eigen::Success && ldlt.isPositive())
          shortcut = ldlt.solve(gtsam::Matrix::Identity(12, 12));
      }
    } catch (const std::exception&) {
      shortcut.reset();  // a clique layout the shortcut does not handle: the whole graph below
    }
    if (shortcut) return *shortcut;
  }
  // JointMarginal::fullMatrix is in the keys' sorted order, whatever the order asked: by blocks.
  const gtsam::JointMarginal j =
      gtsam::Marginals(graph_, estimate_).jointMarginalCovariance(gtsam::KeyVector{ka, kb});
  gtsam::Matrix J(12, 12);
  J << j(ka, ka), j(ka, kb), j(kb, ka), j(kb, kb);
  return J;
}

double FloorGraph::loop_mahalanobis2(KeyframeId from, KeyframeId to, const gtsam::Pose3& T_from_to,
                                     bool exact) const {
  const gtsam::Pose3 Xa = pose(from), Xb = pose(to);
  gtsam::Matrix H1, H2;
  gtsam::BetweenFactor<gtsam::Pose3> f(key(from), key(to), T_from_to,
                                       diag_model(cfg_.loop_sigma_rot, cfg_.loop_sigma_trans));
  const gtsam::Vector e = f.evaluateError(Xa, Xb, H1, H2);
  gtsam::Matrix Sigma_pred;
  try {
    const gtsam::Matrix J = joint_covariance(from, to, exact);
    gtsam::Matrix H(6, 12);
    H << H1, H2;
    Sigma_pred = H * J * H.transpose();
  } catch (const std::exception&) {
    Sigma_pred = gtsam::Matrix::Zero(6, 6);
  }
  gtsam::Vector sig(6);
  sig << cfg_.loop_sigma_rot, cfg_.loop_sigma_rot, cfg_.loop_sigma_rot, cfg_.loop_sigma_trans,
      cfg_.loop_sigma_trans, cfg_.loop_sigma_trans;
  const gtsam::Matrix Sigma =
      Sigma_pred + gtsam::Matrix(sig.array().square().matrix().asDiagonal());
  return e.transpose() * Sigma.ldlt().solve(e);
}

double FloorGraph::loop_turn_deg(KeyframeId from, KeyframeId to,
                                 const gtsam::Pose3& T_from_to) const {
  const gtsam::Rot3 c = pose(from).between(pose(to)).rotation().between(T_from_to.rotation());
  return gtsam::Rot3::Logmap(c).norm() * 180.0 / M_PI;
}

Result<void> FloorGraph::add_loop(KeyframeId from, KeyframeId to, const gtsam::Pose3& T_from_to,
                                  bool check_consistency) {
  // Layer 3 of the floor gate: a factor may only join two nodes of this graph. It checks graph
  // membership, not the floor labels that layer 2 compares, so it holds even if those are wrong.
  if (!has(from) || !has(to))
    return Error{
        "backend assertion: cross-floor loop closure factors are not allowed (keyframe not in this "
        "floor graph)"};
  if (!finite(T_from_to)) return Error{"loop closure measurement not finite"};
  if (check_consistency) {
    // Written so that a distance that is not a number fails it too (`m2 > chi2` let NaN through).
    if (!(loop_turn_deg(from, to, T_from_to) <= cfg_.loop_max_turn_deg))
      return Error{"loop closure rejected: it turns the graph by more than loop_max_turn_deg"};
    const double m2 = loop_mahalanobis2(from, to, T_from_to);
    if (!(m2 <= cfg_.mahalanobis_chi2))
      return Error{"loop closure rejected by the Mahalanobis consistency check"};
  }
  const auto base = diag_model(cfg_.loop_sigma_rot, cfg_.loop_sigma_trans);
  const auto robust = gtsam::noiseModel::Robust::Create(
      gtsam::noiseModel::mEstimator::Cauchy::Create(cfg_.loop_cauchy_k), base);
  gtsam::NonlinearFactorGraph fg;
  fg.add(gtsam::BetweenFactor<gtsam::Pose3>(key(from), key(to), T_from_to, robust));
  if (auto r = commit(fg, gtsam::Values(), 3); !r) return r;
  edges_.push_back(
      make_edge("loop", from, to, T_from_to, cfg_.loop_sigma_rot, cfg_.loop_sigma_trans));
  return {};
}

gtsam::ISAM2Params FloorGraph::isam_params() {
  gtsam::ISAM2Params p;
  p.enableDetailedResults = true;  // which poses it linearized again (commit)
  p.relinearizeThreshold = 0.05;
  p.relinearizeSkip = 1;
  return p;
}

void FloorGraph::rebuild_isam(bool refresh_estimate) {
  isam_ = std::make_unique<gtsam::ISAM2>(isam_params());
  isam_->update(graph_, estimate_);
  delta_.clear();
  if (refresh_estimate) estimate_ = isam_->calculateEstimate();
}

Result<void> FloorGraph::commit(const gtsam::NonlinearFactorGraph& factors,
                                const gtsam::Values& values, int relinearize) {
  std::string what;
  try {
    std::unordered_set<gtsam::Key> relinearized;
    const auto note = [&](const gtsam::ISAM2Result& r) {
      if (!r.detail) return;
      for (const auto& [k, status] : r.detail->variableStatus)
        if (status.isRelinearized) relinearized.insert(k);
    };
    note(isam_->update(factors, values));
    for (int i = 0; i < relinearize; ++i) note(isam_->update());
    // The poses this update changed, not all of them (calculateEstimate): a keyframe's cost grew
    // with the floor, 6 ms at 20000 keyframes (re-audit PERF-03, ADR-0200). The same estimate.
    const gtsam::Values& theta = isam_->getLinearizationPoint();
    std::vector<std::tuple<gtsam::Key, gtsam::Vector6, gtsam::Pose3>> changed;
    bool all_finite = true;
    for (const auto& [k, d] : isam_->getDelta()) {
      const auto had = delta_.find(k);
      if (had != delta_.end() && had->second == d && !relinearized.count(k)) continue;
      changed.emplace_back(k, d, theta.at<gtsam::Pose3>(k).retract(d));
      if (!finite(std::get<2>(changed.back()))) {
        all_finite = false;
        break;
      }
    }
    if (all_finite) {
      graph_.push_back(factors);
      for (const auto& [k, d, pose] : changed) {
        delta_.insert_or_assign(k, d);
        if (estimate_.exists(k))
          estimate_.update(k, pose);
        else
          estimate_.insert(k, pose);
      }
      return {};
    }
    what = "the solver returned a pose that is not finite";
  } catch (const std::exception& e) {
    what = e.what();
  }
  // ISAM2 holds the refused factors, or is half way through them: it is rebuilt from the graph and
  // the estimate as they were, which it solved before.
  try {
    rebuild_isam(/*refresh_estimate=*/false);
  } catch (const std::exception& e) {
    what += std::string("; rebuilding the solver failed too: ") + e.what();
  }
  return Error{strprintf("floor %d: graph update refused and undone (%s)", id_, what.c_str())};
}

Result<gtsam::Values> FloorGraph::solve_batch() const {
  gtsam::LevenbergMarquardtParams lm;
  lm.maxIterations = 50;
  try {
    gtsam::Values estimate = gtsam::LevenbergMarquardtOptimizer(graph_, estimate_, lm).optimize();
    if (finite(estimate)) return estimate;
    return Error{"the solver returned a pose that is not finite"};
  } catch (const std::exception& e) {
    return Error{e.what()};
  }
}

Result<void> FloorGraph::optimize_batch() {
  if (nodes_.empty()) return {};
  std::string what;
  auto solved = solve_batch();
  if (solved) {
    const gtsam::Values before = estimate_;
    estimate_.swap(solved.value());
    try {
      rebuild_isam();
      return {};
    } catch (const std::exception& e) {
      estimate_ = before;
      rebuild_isam(/*refresh_estimate=*/false);
      what = e.what();
    }
  } else {
    what = solved.error().message;
  }
  return Error{strprintf("floor %d: batch optimization failed, incremental estimate kept (%s)", id_,
                         what.c_str())};
}

std::shared_ptr<const FloorGraph> FloorGraph::frozen() const {
  auto f = std::make_shared<FloorGraph>(id_, T_odom_floor_, cfg_);
  f->isam_.reset();
  f->graph_ = graph_;  // the factors are shared, and never change
  f->estimate_ = estimate_;
  f->nodes_ = nodes_;
  f->order_ = order_;
  f->edges_ = edges_;
  return f;
}

std::map<KeyframeId, gtsam::Pose3> FloorGraph::solver_poses() const {
  std::map<KeyframeId, gtsam::Pose3> out;
  const gtsam::Values estimate = isam_->calculateEstimate();
  for (KeyframeId id : order_) out[id] = estimate.at<gtsam::Pose3>(key(id));
  return out;
}

std::map<KeyframeId, gtsam::Pose3> FloorGraph::batch_poses() const {
  // As optimize_batch leaves the floor: the batch solution, then the estimate of a solver rebuilt
  // from it (on a solver of its own here).
  std::optional<gtsam::Values> estimate;
  if (!nodes_.empty()) {
    if (auto solved = solve_batch()) {
      try {
        gtsam::ISAM2 isam(isam_params());
        isam.update(graph_, solved.value());
        gtsam::Values rebuilt = isam.calculateEstimate();
        if (finite(rebuilt)) estimate = std::move(rebuilt);
      } catch (const std::exception&) {
        estimate.reset();  // optimize_batch keeps the incremental estimate when the rebuild fails
      }
    }
  }
  std::map<KeyframeId, gtsam::Pose3> out;
  for (KeyframeId id : order_) {
    const bool from_batch = estimate && estimate->exists(key(id));
    out[id] = from_batch ? estimate->at<gtsam::Pose3>(key(id)) : pose(id);
  }
  return out;
}

}  // namespace strataslam
