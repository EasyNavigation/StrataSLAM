#include "strataslam/backend/backend.hpp"

#include <algorithm>
#include <cstdio>
#include <cstdlib>

#include "strataslam/backend/odometry_uncertainty.hpp"

namespace strataslam {

Backend::Backend(const BackendConfig& config, std::shared_ptr<Logger> logger)
    : cfg_(config), log_(std::move(logger)) {}

FloorId Backend::floor_of(KeyframeId id) const {
  const auto it = registry_.find(id);
  return it == registry_.end() ? kUnassignedFloor : it->second.floor;
}

bool Backend::forget_unassigned(KeyframeId id) {
  const auto it = registry_.find(id);
  if (it == registry_.end() || it->second.floor != kUnassignedFloor) return false;
  registry_.erase(it);
  order_.erase(std::remove(order_.begin(), order_.end(), id), order_.end());
  return true;
}

std::vector<FloorId> Backend::floors() const {
  std::vector<FloorId> out;
  out.reserve(graphs_.size());
  for (const auto& kv : graphs_) out.push_back(kv.first);
  return out;
}

Result<void> Backend::add_keyframe(const KeyframeInput& kf, std::optional<KeyframeId> odom_from,
                                   const gtsam::Pose3& odom_rel,
                                   std::optional<KeyframeId> bridge_from) {
  if (registry_.count(kf.id)) return Error{"duplicate keyframe id"};
  if (!kf.T_odom_base.matrix().allFinite())
    return Error{strprintf("keyframe %lu: pose not finite, dropped", (unsigned long)kf.id)};
  registry_[kf.id] = kf;
  order_.push_back(kf.id);
  // Transition keyframes are recorded but join no graph.
  if (kf.floor < 0) return {};
  if (auto r = insert_into_graph(kf, odom_from, odom_rel, bridge_from); !r) {
    registry_.erase(kf.id);
    order_.pop_back();
    return Error{
        strprintf("keyframe %lu dropped: %s", (unsigned long)kf.id, r.error().message.c_str())};
  }
  return {};
}

Result<void> Backend::load_floor(FloorId floor, const gtsam::Pose3& T_odom_floor,
                                 const std::vector<KeyframeInput>& kfs,
                                 const std::vector<EdgeRecord>& edges) {
  if (floor < 0) return Error{"a loaded floor has an id of 0 or more"};
  if (graphs_.count(floor)) return Error{strprintf("floor %d is already in the map", floor)};
  std::vector<FloorGraph::Node> nodes;
  for (const KeyframeInput& kf : kfs) {
    if (registry_.count(kf.id))
      return Error{strprintf("keyframe %lu is already in the map", (unsigned long)kf.id)};
    if (kf.floor != floor)
      return Error{strprintf("keyframe %lu is not of floor %d", (unsigned long)kf.id, floor)};
    nodes.push_back({kf.id, kf.stamp, kf.session, T_odom_floor.between(kf.T_odom_base)});
  }
  auto g = std::make_unique<FloorGraph>(floor, T_odom_floor, cfg_);
  if (auto r = g->load(nodes, edges); !r)
    return Error{strprintf("floor %d not loaded: %s", floor, r.error().message.c_str())};
  graphs_.emplace(floor, std::move(g));
  for (const KeyframeInput& kf : kfs) {
    registry_[kf.id] = kf;
    order_.push_back(kf.id);
  }
  return {};
}

Result<void> Backend::insert_into_graph(const KeyframeInput& kf,
                                        std::optional<KeyframeId> odom_from,
                                        const gtsam::Pose3& odom_rel,
                                        std::optional<KeyframeId> bridge_from) {
  const FloorId g = kf.floor;
  const gtsam::Pose3 T_odom_base = corrected(kf.session, kf.T_odom_base);
  auto it = graphs_.find(g);
  const bool created = it == graphs_.end();
  if (created) {
    // Floor frame origin: yaw and translation of this keyframe, gravity-aligned (no roll/pitch).
    const auto R = T_odom_base.rotation().matrix();
    const gtsam::Pose3 T_odom_floor(gtsam::Rot3::Yaw(heading_of(R)), T_odom_base.translation());
    it = graphs_.emplace(g, std::make_unique<FloorGraph>(g, T_odom_floor, cfg_)).first;
  }
  FloorGraph& fg = *it->second;
  gtsam::Pose3 T_floor_base = fg.T_odom_floor().between(T_odom_base);
  if (const auto shift = level_shift_.find({g, kf.session}); shift != level_shift_.end())
    T_floor_base = gtsam::Pose3(T_floor_base.rotation(),
                                T_floor_base.translation() + gtsam::Point3(0, 0, shift->second));
  double scale = kf.tracking == TrackingState::Degraded ? cfg_.degraded_scale : 1.0;
  std::optional<Eigen::Matrix<double, 6, 6>> shape;
  if (kf.unobserved) {
    // Inflated along what the scans did not observe, nominal along the rest (audit MAT-02: the
    // isotropic x10 loosened the five directions a corridor measures well as much as its axis).
    // A step whose scans faced every direction keeps the rule of its keyframe's state: a Hessian
    // weak only by its regularization says too little to shape the covariance (ADR-0103).
    shape = unobserved_inflation(*kf.unobserved, cfg_.degraded_scale);
    if (shape) scale = 1.0;
  }
  if (cfg_.gnss_holds && !shape && kf.tracking == TrackingState::Degraded) {
    const double trans =
        std::max(cfg_.degraded_scale,
                 cfg_.gnss_degraded_slip * odom_rel.translation().norm() / cfg_.odom_sigma_trans);
    const double rot = std::min(cfg_.degraded_scale, cfg_.gnss_degraded_rot_scale);
    Eigen::Matrix<double, 6, 1> s;
    s << rot, rot, rot, trans, trans, trans;
    shape = s.cwiseAbs2().asDiagonal();
    scale = 1.0;
  }
  // Only link with a keyframe that lives in this graph.
  std::optional<KeyframeId> from = (odom_from && fg.has(*odom_from)) ? odom_from : std::nullopt;
  std::optional<KeyframeId> bridge =
      (bridge_from && fg.has(*bridge_from)) ? bridge_from : std::nullopt;
  std::optional<double> baro_dz;
  if (from && kf.baro_height) {
    const auto it_prev = registry_.find(*from);
    if (it_prev != registry_.end()) {
      const std::optional<double>& prev_height = it_prev->second.baro_height;
      if (prev_height) baro_dz = *kf.baro_height - *prev_height;
    }
  }
  if (debug_channel("BACKEND"))
    log_->log(LogLevel::Debug,
              strprintf("insert kf=%lu floor=%d graph=%d session=%u odom_from=%s(%ld) in_graph=%d "
                        "bridge=%d graph_size=%zu",
                        (unsigned long)kf.id, kf.floor, g, kf.session, odom_from ? "yes" : "no",
                        odom_from ? (long)*odom_from : -1L, from.has_value(), bridge.has_value(),
                        fg.size()));
  std::optional<double> blind, travel;
  if (bridge && registry_.count(*bridge)) {
    blind = blind_between(registry_.at(*bridge).session, kf.session);
    travel = travel_between(*bridge, kf.id);
  }
  if (auto r = fg.add_keyframe(kf.id, kf.stamp, kf.session, T_floor_base, from, odom_rel, scale,
                               bridge, baro_dz, blind, travel, shape);
      !r) {
    if (created) graphs_.erase(it);
    return r;
  }
  Result<void> prior;
  if (kf.plane_up)
    prior = fg.add_plane(kf.id, *kf.plane_up);
  else if (kf.up_body)
    prior = fg.add_gravity(kf.id, *kf.up_body, kf.up_sigma.value_or(cfg_.gravity_sigma));
  if (!prior)
    log_->log(LogLevel::Warn, strprintf("keyframe %lu: attitude prior dropped: %s",
                                        (unsigned long)kf.id, prior.error().message.c_str()));
  return {};
}

void Backend::start_session(SessionId session, double blind_s) {
  session_blind_s_[session] = std::max(0.0, blind_s);
}

void Backend::odometry_moved(SessionId session, const gtsam::Pose3& M) {
  for (auto& [id, kf] : registry_)
    if (kf.session == session) kf.T_odom_base = M * kf.T_odom_base;
}

double Backend::travel_between(KeyframeId a, KeyframeId b) const {
  auto ia = std::find(order_.begin(), order_.end(), a);
  auto ib = std::find(order_.begin(), order_.end(), b);
  if (ia == order_.end() || ib == order_.end()) return 0.0;
  if (ib < ia) std::swap(ia, ib);
  double travel = 0.0;
  for (auto it = ia; it != ib; ++it) {
    const KeyframeInput &p = registry_.at(*it), &q = registry_.at(*std::next(it));
    if (p.session != q.session) continue;
    travel += (q.T_odom_base.translation() - p.T_odom_base.translation()).head<2>().norm();
  }
  return travel;
}

std::optional<double> Backend::blind_between(SessionId from, SessionId to) const {
  double blind = 0;
  for (SessionId s = from + 1; s <= to; ++s) {
    const auto it = session_blind_s_.find(s);
    if (it == session_blind_s_.end()) return std::nullopt;
    blind += it->second;
  }
  return blind;
}

Result<void> Backend::promote_to_floor(const std::vector<KeyframeId>& ids, FloorId floor,
                                       std::optional<KeyframeId> bridge_from,
                                       bool bridge_is_odometry) {
  if (floor < 0) return Error{"cannot promote keyframes to an unassigned floor"};
  std::optional<KeyframeId> prev;
  std::optional<KeyframeId> bridge = bridge_from;
  for (KeyframeId id : ids) {
    const auto it = registry_.find(id);
    if (it == registry_.end()) return Error{"promote_to_floor: unknown keyframe"};
    if (it->second.floor >= 0) return Error{"promote_to_floor: keyframe already has a floor"};
    it->second.floor = floor;
    gtsam::Pose3 rel;
    std::optional<KeyframeId> odom_from, link = prev ? std::nullopt : bridge;
    if (!prev && bridge && bridge_is_odometry && registry_.count(*bridge) &&
        registry_.at(*bridge).session == it->second.session) {
      odom_from = bridge;
      link.reset();
      rel = registry_.at(*bridge).T_odom_base.between(it->second.T_odom_base);
    }
    if (prev) {
      if (registry_.at(*prev).session == it->second.session) {
        odom_from = prev;
        rel = registry_.at(*prev).T_odom_base.between(it->second.T_odom_base);
      } else {
        // A frontend restart in between: the motion across it is unknown, so only a weak link.
        link = prev;
        rel = registry_.at(*prev).T_odom_base.between(it->second.T_odom_base);
      }
    }
    if (auto r = insert_into_graph(it->second, odom_from, rel, link); !r) {
      // It stays a transit keyframe; the next one links to the last that joined.
      it->second.floor = kUnassignedFloor;
      log_->log(LogLevel::Error, strprintf("keyframe %lu not placed on floor %d: %s",
                                           (unsigned long)id, floor, r.error().message.c_str()));
      continue;
    }
    prev = id;
  }
  return {};
}

Result<void> Backend::promote_transit_before(const std::vector<KeyframeId>& ids, FloorId floor,
                                             KeyframeId next) {
  if (floor < 0) return Error{"cannot promote keyframes to an unassigned floor"};
  if (!registry_.count(next) || registry_.at(next).floor != floor)
    return Error{"promote_transit_before: the next keyframe is not on the floor"};
  KeyframeId nxt = next;
  for (auto it_id = ids.rbegin(); it_id != ids.rend(); ++it_id) {
    const auto it = registry_.find(*it_id);
    if (it == registry_.end()) return Error{"promote_transit_before: unknown keyframe"};
    if (it->second.floor >= 0) return Error{"promote_transit_before: keyframe already has a floor"};
    it->second.floor = floor;
    const KeyframeInput& n = registry_.at(nxt);
    const gtsam::Pose3 rel = n.T_odom_base.between(it->second.T_odom_base);
    const auto r = n.session == it->second.session
                       ? insert_into_graph(it->second, nxt, rel, std::nullopt)
                       : insert_into_graph(it->second, std::nullopt, rel,
                                           nxt);  // a frontend restart in between: weak link only
    if (!r) {
      it->second.floor = kUnassignedFloor;
      log_->log(LogLevel::Error,
                strprintf("keyframe %lu not placed on floor %d: %s", (unsigned long)*it_id, floor,
                          r.error().message.c_str()));
      continue;
    }
    nxt = *it_id;
  }
  graphs_.at(floor)->sort_by_stamp();
  return {};
}

void Backend::add_gravity(KeyframeId id, const Eigen::Vector3d& up_body, double sigma_rad) {
  const FloorId f = floor_of(id);
  if (f < 0) return;
  if (auto r = graphs_.at(f)->add_gravity(id, up_body, sigma_rad); !r)
    log_->log(LogLevel::Warn, strprintf("keyframe %lu: gravity prior dropped: %s",
                                        (unsigned long)id, r.error().message.c_str()));
}

void Backend::relevel(KeyframeId from, const gtsam::Rot3& turn,
                      const std::vector<FloorGraph::Up>& ups) {
  for (auto& [id, kf] : registry_)
    if (id >= from && kf.up_body) kf.up_body = turn.rotate(*kf.up_body);
  for (auto& [floor, graph] : graphs_)
    if (auto r = graph->relevel(from, turn, ups); !r)
      log_->log(LogLevel::Warn,
                strprintf("floor %d: not levelled again: %s", floor, r.error().message.c_str()));
}

bool Backend::add_gnss(KeyframeId id, const Eigen::Vector3d& antenna, const Eigen::Vector3d& enu,
                       double sigma_h, double sigma_v) {
  const FloorId f = floor_of(id);
  if (f < 0) return false;
  FloorGraph& g = *graphs_.at(f);
  if (auto r = g.add_gnss(id, antenna, enu, sigma_h, sigma_v); !r)
    log_->log(LogLevel::Warn, strprintf("keyframe %lu: GNSS fix dropped: %s", (unsigned long)id,
                                        r.error().message.c_str()));
  return g.T_enu_floor().has_value();
}

void Backend::correct_session(SessionId session, const gtsam::Pose3& T_odom_session) {
  session_correction_[session] = T_odom_session;
}

gtsam::Pose3 Backend::corrected(SessionId session, const gtsam::Pose3& T_odom_base) const {
  const auto it = session_correction_.find(session);
  return it == session_correction_.end() ? T_odom_base : it->second * T_odom_base;
}

void Backend::level_floor_session(FloorId floor, SessionId session, double dz) {
  level_shift_[{floor, session}] = dz;
}

std::optional<gtsam::Pose3> Backend::floor_pose(FloorId floor, SessionId session,
                                                const gtsam::Pose3& T_odom_base) const {
  const auto it = graphs_.find(floor);
  if (it == graphs_.end()) return std::nullopt;
  return it->second->T_odom_floor().between(corrected(session, T_odom_base));
}

Result<void> Backend::verify_loop_allowed(KeyframeId a, KeyframeId b) const {
  const FloorId fa = floor_of(a), fb = floor_of(b);
  if (fa < 0 || fb < 0) return Error{"loop closure rejected: keyframe without an assigned floor"};
  if (fa != fb) return Error{"loop closure rejected: keyframes belong to different floors"};
  return {};
}

Result<void> Backend::loop_consistent(KeyframeId from, KeyframeId to,
                                      const gtsam::Pose3& T_from_to) const {
  if (!has_keyframe(from) || !has_keyframe(to))
    return Error{"loop closure references an unknown keyframe"};
  if (auto allowed = verify_loop_allowed(from, to); !allowed) return allowed;
  const FloorGraph& g = *graphs_.at(floor_of(from));
  if (!g.has(from) || !g.has(to))
    return Error{
        "backend assertion: cross-floor loop closure factors are not allowed (keyframe not in this "
        "floor graph)"};
  // A turn the gate's linearization cannot judge (re-audit C2, ADR-0176).
  if (const double turn = g.loop_turn_deg(from, to, T_from_to); !(turn <= cfg_.loop_max_turn_deg))
    return Error{strprintf("loop closure rejected: it turns the graph by %.0f deg", turn)};
  const double m2 = g.loop_mahalanobis2(from, to, T_from_to);
  if (debug_channel("GATE")) {
    // The same gate on the whole graph's marginals: the decisions iSAM2's shortcut changes
    // (re-audit CIERRE-04, up to 55 % lower on a synthetic graph with noisy odometry), marked FLIP.
    const double exact = g.loop_mahalanobis2(from, to, T_from_to, /*exact=*/true);
    const bool tree_ok = m2 <= cfg_.mahalanobis_chi2, exact_ok = exact <= cfg_.mahalanobis_chi2;
    log_->log(LogLevel::Debug,
              strprintf("gate %lu->%lu d2 tree %.3f marginals %.3f chi2 %.2f%s",
                        static_cast<unsigned long>(from), static_cast<unsigned long>(to), m2, exact,
                        cfg_.mahalanobis_chi2, tree_ok != exact_ok ? " FLIP" : ""));
  }
  if (!(m2 <= cfg_.mahalanobis_chi2))
    return Error{"loop closure rejected by the Mahalanobis consistency check"};
  return {};
}

Result<void> Backend::add_loop(KeyframeId from, KeyframeId to, const gtsam::Pose3& T_from_to,
                               bool consistency_checked) {
  if (!has_keyframe(from) || !has_keyframe(to))
    return Error{"loop closure references an unknown keyframe"};
  if (auto allowed = verify_loop_allowed(from, to); !allowed) return allowed;
  const FloorId fa = floor_of(from), fb = floor_of(to);
  // Layer 3 lives in FloorGraph::add_loop: the graph of `from` refuses a node it does not hold.
  FloorGraph& g = *graphs_.at(fa);
  auto r = g.add_loop(from, to, T_from_to, /*check_consistency=*/!consistency_checked);
  if (!r) return r;
  loops_.push_back({from, to, fa, fb, T_from_to});
  return {};
}

gtsam::Pose3 Backend::pose_odom(KeyframeId id) const {
  const KeyframeInput& kf = registry_.at(id);
  if (kf.floor < 0) return kf.T_odom_base;
  const FloorGraph& g = *graphs_.at(kf.floor);
  return g.T_odom_floor() * g.pose(id);
}

const std::vector<Eigen::Vector3f>* Backend::cloud(KeyframeId id) const {
  const auto it = registry_.find(id);
  return it == registry_.end() ? nullptr : &it->second.cloud;
}

void Backend::optimize_all() {
  for (auto& kv : graphs_)
    if (auto r = kv.second->optimize_batch(); !r) log_->log(LogLevel::Error, r.error().message);
}

}  // namespace strataslam
