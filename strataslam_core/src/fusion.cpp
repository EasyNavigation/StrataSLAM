#include "strataslam/fusion/fusion.hpp"

#include <gtsam/inference/Symbol.h>
#include <gtsam/linear/NoiseModel.h>
#include <gtsam/nonlinear/GncOptimizer.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/nonlinear/Marginals.h>
#include <gtsam/slam/PriorFactor.h>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <exception>
#include <filesystem>
#include <fstream>
#include <limits>
#include <mutex>
#include <opencv2/core/utility.hpp>
#include <queue>
#include <set>
#include <sstream>

#include "strataslam/common/logging.hpp"
#include "strataslam/floors/transition.hpp"
#include "strataslam/fusion/factors4.hpp"
#include "strataslam/fusion/registration4.hpp"
#include "strataslam/geo/georeference.hpp"

namespace strataslam {

Pose4 keyframe_pose4(const KeyframeRecord& k) {
  const Eigen::Matrix3d R = k.q.toRotationMatrix();
  return Pose4(heading_of(R), k.t);
}

namespace {

gtsam::Key key_of(FloorId f) { return gtsam::Symbol('f', static_cast<uint64_t>(f)); }

/// A relative constraint between two floor frames, in the Pose4 tangent space.
struct Constraint {
  enum class Kind {
    Transition,
    ElevatorHeight,
    FloorHeightPrior,
    Match,
    Anchor,
    OdometryPlacement
  } kind;
  std::string label;
  FloorId a = 0, b = 0;
  Pose4 z;  // relative pose X_a^-1 X_b (Transition, Match, Anchor closed form)
  Eigen::Matrix4d cov = Eigen::Matrix4d::Identity();
  double dz = 0, sigma = 1;             // height constraints
  std::vector<Eigen::Vector3d> pa, pb;  // anchors
  bool use_z = false;
  double anchor_sigma = 0.03;
  bool has_relative = false;                    // z is meaningful (propagates initial values)
  HeightSource source = HeightSource::Unknown;  // what measured an ElevatorHeight
  bool declared = false;  // a height constraint the user stated (same level), not the prior
  // A Transition's: where the body arrived, in b's frame, and how far it had moved (m).
  Eigen::Vector3d body_in_b = Eigen::Vector3d::Zero();
  double travelled = 0;
};

const char* kind_name(Constraint::Kind k) {
  switch (k) {
    case Constraint::Kind::Transition:
      return "transition";
    case Constraint::Kind::ElevatorHeight:
      return "elevator_height";
    case Constraint::Kind::FloorHeightPrior:
      return "floor_height_prior";
    case Constraint::Kind::Match:
      return "cross_floor_match";
    case Constraint::Kind::Anchor:
      return "anchor";
    case Constraint::Kind::OdometryPlacement:
      return "odometry_placement";
  }
  return "?";
}

const KeyframeRecord* find_keyframe(const MapData& m, FloorId floor, KeyframeId id) {
  for (const auto& f : m.floors) {
    if (f.metadata.id != floor) continue;
    for (const auto& k : f.keyframes)
      if (k.id == id) return &k;
  }
  return nullptr;
}

/// Where the base stands on a floor, in the floor's frame: the median height of its keyframes on
/// the level, or 0 without keyframes. Those a transition took between its kf_before and kf_after
/// (a cabin's, a stair's, a ramp's) are not on the level, whether the floor is where it ended or
/// where it began: a floor just reached by elevator had two at the height it left and one on the
/// level, a landing left by a ramp had its 8 on the level and the 31 of the ramp down, and the
/// median of all of them put the floor up to a storey off and rejected the barometer's right height
/// (audit C-13). All of them count when none is left.
double base_height(const MapData& m, FloorId floor) {
  std::vector<std::pair<Timestamp, Timestamp>> rides;  // (from, to) of every transition it is in
  for (const auto& t : m.transitions) {
    if (t.to != floor && t.from != floor) continue;
    const KeyframeRecord* before = find_keyframe(m, t.from, t.kf_before);
    const KeyframeRecord* after = find_keyframe(m, t.to, t.kf_after);
    rides.emplace_back(before ? before->stamp_ns : std::numeric_limits<Timestamp>::min(),
                       after ? after->stamp_ns : std::numeric_limits<Timestamp>::max());
  }
  std::vector<double> z, all;
  for (const auto& f : m.floors) {
    if (f.metadata.id != floor) continue;
    for (const auto& k : f.keyframes) {
      all.push_back(k.t.z());
      const bool riding = std::any_of(rides.begin(), rides.end(), [&](const auto& r) {
        return k.stamp_ns > r.first && k.stamp_ns < r.second;
      });
      if (!riding) z.push_back(k.t.z());
    }
  }
  if (z.empty()) z = all;
  if (z.empty()) return 0.0;
  const auto mid = z.begin() + static_cast<std::ptrdiff_t>(z.size() / 2);
  std::nth_element(z.begin(), mid, z.end());
  return *mid;
}

gtsam::SharedNoiseModel model_from_cov(const Eigen::Matrix4d& cov) {
  return gtsam::noiseModel::Gaussian::Covariance(cov);
}

}  // namespace

std::set<FloorId> FusionResult::placed_by_prior_alone() const {
  std::set<FloorId> rejected, measured;
  for (const auto& c : constraints) {
    if (c.kind == "floor_height_prior" || c.kind == "odometry_placement") continue;
    for (FloorId f : {c.a, c.b}) {
      if (c.accepted)
        measured.insert(f);
      else if (c.kind == "transition")
        rejected.insert(f);
    }
  }
  // The root (the lowest id) is where the others are placed from, not placed itself.
  const std::optional<FloorId> root =
      floor_to_map.empty() ? std::nullopt : std::optional<FloorId>(floor_to_map.begin()->first);
  std::set<FloorId> out;
  for (FloorId f : rejected)
    if (!measured.count(f) && f != root) out.insert(f);
  return out;
}

bool FusionResult::finite() const {
  for (const auto& kv : floor_to_map) {
    if (!std::isfinite(kv.second.theta()) || !kv.second.translation().allFinite()) return false;
  }
  return true;
}

namespace {

/// State shared by the phases of `fuse`.
struct FusionContext {
  const MapData& map;
  const FusionOptions& opt;
  FusionResult& res;
  std::vector<FloorId> floors;         ///< sorted
  std::map<FloorId, double> altitude;  ///< metadata altitude of each floor, when known
  FloorId root = 0;
  std::vector<Constraint> cons;
  std::set<std::pair<FloorId, FloorId>> height_constrained;
  std::set<std::pair<FloorId, FloorId>> declared_same_level;
  std::map<FloorId, Pose4> init;  ///< initial values propagated from the root
  /// Variances (yaw rad^2, horizontal m^2) of the initial values, through the relative constraints
  /// that chained them; none for a floor placed by its height only (ADR-0088).
  std::map<FloorId, Eigen::Vector2d> init_var;
  /// Transitions across a turn nothing measured, by (from, to): the point where the body was in
  /// both floors' frames, up to how far apart (ADR-0170).
  std::map<std::pair<FloorId, FloorId>, StackingOptions::Pivot> pivots;
};

/// The factor graph over the floors' Pose4 nodes.
struct FusionGraph {
  gtsam::NonlinearFactorGraph graph;
  gtsam::Values values;
  std::vector<size_t> known_inliers;
  std::vector<int> factor_of_constraint;  ///< graph index of each constraint (-1: none)
};

/// 1a. Transitions with a relative pose (and the barometric height of elevators).
void add_transition_constraints(FusionContext& c) {
  const MapData& map = c.map;
  const FusionOptions& opt = c.opt;
  FusionResult& res = c.res;
  const std::vector<FloorId>& floors = c.floors;
  std::vector<Constraint>& cons = c.cons;
  std::set<std::pair<FloorId, FloorId>>& height_constrained = c.height_constrained;
  const auto has_floor = [&](FloorId f) {
    return std::find(floors.begin(), floors.end(), f) != floors.end();
  };
  for (const auto& t : map.transitions) {
    if (t.from == t.to) continue;
    const std::string label =
        std::string(to_string(t.type)) + " " + std::to_string(t.from) + "->" + std::to_string(t.to);
    if (!has_floor(t.from) || !has_floor(t.to)) {
      res.warnings.push_back("transition " + label + ": floor " +
                             std::to_string(has_floor(t.from) ? t.to : t.from) +
                             " is not in the map (it has no keyframes), skipped");
      continue;
    }
    if (t.relative && t.continuous_tracking) {
      const KeyframeRecord *ka = find_keyframe(map, t.from, t.kf_before),
                           *kb = find_keyframe(map, t.to, t.kf_after);
      if (!ka || !kb) {
        res.warnings.push_back("transition " + label + ": keyframes not found, skipped");
      } else {
        // T_fa_fb = T_fa_kfa * Z_rel * T_fb_kfb^-1 (all gravity-aligned Pose4).
        const Pose4 rel((*t.relative)[0],
                        Eigen::Vector3d((*t.relative)[1], (*t.relative)[2], (*t.relative)[3]));
        Constraint c;
        c.kind = Constraint::Kind::Transition;
        c.label = label;
        c.a = t.from;
        c.b = t.to;
        c.z = keyframe_pose4(*ka) * rel * keyframe_pose4(*kb).inverse();
        c.cov = t.covariance + Eigen::Vector4d(0.005 * 0.005, 0.02 * 0.02, 0.02 * 0.02, 0.02 * 0.02)
                                   .asDiagonal()
                                   .toDenseMatrix();
        {
          const double travelled =
              rel.translation().norm();  // a lower bound of the path the odometry integrated
          const double sd = opt.transition_drift_per_m * travelled,
                       sy = opt.transition_yaw_drift_per_m * travelled;
          c.cov(0, 0) += sy * sy;
          c.cov(1, 1) += sd * sd;
          c.cov(2, 2) += sd * sd;
        }
        // That is the uncertainty of the relative pose between the keyframes; the constraint is
        // between the floors' frames, Z = T_fa_kfa * rel * T_fb_kfb^-1, and rel * Exp(d) gives
        // Z * Exp(Ad(T_fb_kfb) d). A keyframe far from its floor's origin turns the yaw's
        // uncertainty into a horizontal one there: left out, 27 % of right transitions 20 m away
        // and 67 % 50 m away were rejected (audit MAT-03).
        {
          const Eigen::Matrix4d Ad = keyframe_pose4(*kb).AdjointMap();
          c.cov = Ad * c.cov * Ad.transpose();
        }
        c.has_relative = true;
        c.body_in_b = kb->t;
        c.travelled = rel.translation().norm();
        if (t.type == TransitionType::Elevator && t.delta_z) {
          // The height of an elevator comes from the barometer/IMU: its own factor, and the
          // relative pose only constrains x, y and yaw.
          c.cov(3, 3) = 1e4;
          Constraint h;
          h.kind = Constraint::Kind::ElevatorHeight;
          h.label = label;
          h.source = t.height_source;
          h.a = t.from;
          h.b = t.to;
          // delta_z is the base at kf_after above the base at kf_before, so between the frame
          // origins fb.z - fa.z = delta_z + ka.z - kb.z, as in the relative pose above.
          h.dz = *t.delta_z + ka->t.z() - kb->t.z();
          h.sigma = std::sqrt(std::max(t.covariance(3, 3), 0.05 * 0.05));
          cons.push_back(h);
          height_constrained.insert({t.from, t.to});
        } else {
          height_constrained.insert({t.from, t.to});
        }
        cons.push_back(c);
      }
    } else if (t.delta_z) {
      res.warnings.push_back("transition " + label +
                             ": no relative pose (unobservable change); needs anchors");
      // The tracking lost in the cabin took the place, not the height the barometer or the IMU
      // measured: left out, any other constraint moved the floor off it (audit MULTI-12).
      const KeyframeRecord *ka = find_keyframe(map, t.from, t.kf_before),
                           *kb = find_keyframe(map, t.to, t.kf_after);
      if (t.type == TransitionType::Elevator && t.height_source != HeightSource::Unknown && ka &&
          kb) {
        Constraint h;
        h.kind = Constraint::Kind::ElevatorHeight;
        h.label = label;
        h.source = t.height_source;
        h.a = t.from;
        h.b = t.to;
        h.dz = *t.delta_z + ka->t.z() - kb->t.z();
        h.sigma = std::sqrt(std::max(t.covariance(3, 3), 0.05 * 0.05));
        cons.push_back(h);
        height_constrained.insert({t.from, t.to});
      }
    }
    // Lost across a turn nothing measured: the odometry is right on either side of it, the floor
    // reached turned by an unknown angle about where the body was. That point, in both frames,
    // is what the structural stacking keeps (ADR-0170).
    if (t.blind_point && t.relative && !t.heading_known()) {
      const KeyframeRecord *ka = find_keyframe(map, t.from, t.kf_before),
                           *kb = find_keyframe(map, t.to, t.kf_after);
      if (ka && kb) {
        const Pose4 rel((*t.relative)[0],
                        Eigen::Vector3d((*t.relative)[1], (*t.relative)[2], (*t.relative)[3]));
        const Eigen::Vector3d in_b = keyframe_pose4(*kb).act(
            Eigen::Vector3d((*t.blind_point)[0], (*t.blind_point)[1], (*t.blind_point)[2]));
        const Eigen::Vector3d in_a =
            (keyframe_pose4(*ka) * rel * keyframe_pose4(*kb).inverse()).act(in_b);
        if (t.from < t.to)
          c.pivots[{t.from, t.to}] = {in_a.head<2>(), in_b.head<2>(), t.blind_reach_m};
        else
          c.pivots[{t.to, t.from}] = {in_b.head<2>(), in_a.head<2>(), t.blind_reach_m};
      }
    }
  }
}

/// 1a. Two floors joined by several transitions, a staircase at either end: each says right where
/// the floors meet there, and they disagree by what either floor's own map drifted from one to the
/// other. Not told that, the fusion took one of them for wrong with 1 m of drift in 60 m, and left
/// its whole error at that end (audit MAT-03, ADR-0276).
void loosen_by_floor_drift(FusionContext& c) {
  struct Ends {
    Constraint* k;
    Eigen::Vector2d in_a, in_b;  ///< where it stands on the lower and the higher floor of the pair
  };
  std::map<std::pair<FloorId, FloorId>, std::vector<Ends>> pairs;
  for (Constraint& k : c.cons) {
    if (k.kind != Constraint::Kind::Transition) continue;
    const Eigen::Vector2d b = k.body_in_b.head<2>(), a = k.z.act(k.body_in_b).head<2>();
    const bool up = k.a < k.b;
    pairs[{std::min(k.a, k.b), std::max(k.a, k.b)}].push_back({&k, up ? a : b, up ? b : a});
  }
  for (auto& [floors, ends] : pairs) {
    if (ends.size() < 2) continue;
    Eigen::Vector2d mid_a = Eigen::Vector2d::Zero(), mid_b = Eigen::Vector2d::Zero();
    for (const Ends& e : ends) {
      mid_a += e.in_a / static_cast<double>(ends.size());
      mid_b += e.in_b / static_cast<double>(ends.size());
    }
    // The best measured of them half as much: two loosened alike, one of them wrong by metres, are
    // as wrong as each other to the robust optimization, and it dropped both.
    const auto best = std::min_element(ends.begin(), ends.end(), [](const Ends& x, const Ends& y) {
      return x.k->cov(1, 1) + x.k->cov(2, 2) < y.k->cov(1, 1) + y.k->cov(2, 2);
    });
    const double r2 = c.opt.floor_drift_per_m * c.opt.floor_drift_per_m;
    for (Ends& e : ends) {
      const double v = (&e == &*best ? 0.25 : 1.0) * r2 *
                       ((e.in_a - mid_a).squaredNorm() + (e.in_b - mid_b).squaredNorm());
      e.k->cov(1, 1) += v;
      e.k->cov(2, 2) += v;
    }
  }
}

/// 1a'. The scans lose heading by a cabin's door or in a stairwell, up to 20 deg carried by hand,
/// and every transition through there agrees on it. The walls of a building laid out on two axes
/// tell (ADR-0225): a transition whose heading is off them takes theirs, about where the body
/// arrived, when the floors' structures lie on each other clearly better so. A floor that is really
/// turned, or whose walls have no common direction, keeps its transition's.
void turn_transitions_to_walls(FusionContext& c) {
  std::map<FloorId, const PointCloud*> clouds;
  for (const auto& f : c.map.floors)
    if (f.floor_cloud) clouds[f.metadata.id] = &*f.floor_cloud;
  std::map<FloorId, std::optional<WallDirection>> walls;
  const auto walls_of = [&](FloorId f) -> const std::optional<WallDirection>& {
    const auto [it, added] = walls.try_emplace(f);
    if (added) it->second = wall_direction(*clouds.at(f), c.opt.stacking);
    return it->second;
  };
  for (Constraint& k : c.cons) {
    if (k.kind != Constraint::Kind::Transition || !clouds.count(k.a) || !clouds.count(k.b))
      continue;
    const auto w = turn_to_walls(*clouds[k.a], walls_of(k.a), *clouds[k.b], walls_of(k.b), k.z,
                                 k.body_in_b, c.opt.stacking);
    if (!w) continue;
    c.res.warnings.push_back(
        strprintf("transition %s: its heading is %.1f deg off the walls of floors %d and %d, whose "
                  "structures "
                  "fit better along them (score %.2f against %.2f): the walls' heading taken",
                  k.label.c_str(), std::abs(w->turn) * 180.0 / M_PI, static_cast<int>(k.a),
                  static_cast<int>(k.b), w->after, w->before));
    const Eigen::Matrix4d to_body = Pose4(0.0, k.body_in_b).inverse().AdjointMap(),
                          back = Pose4(0.0, k.body_in_b).AdjointMap();
    Eigen::Matrix4d cov = to_body * k.cov * to_body.transpose();
    w->widen(cov, k.travelled);
    k.z = turned_about(k.z, w->turn, k.body_in_b);
    k.cov = back * cov * back.transpose();
  }
}

/// 1b. Cross-floor matches and anchor sets (robustly pre-aligned).
void add_match_and_anchor_constraints(FusionContext& c) {
  const MapData& map = c.map;
  const FusionOptions& opt = c.opt;
  FusionResult& res = c.res;
  const std::vector<FloorId>& floors = c.floors;
  std::vector<Constraint>& cons = c.cons;
  std::set<std::pair<FloorId, FloorId>>& height_constrained = c.height_constrained;
  const auto has_floor = [&](FloorId f) {
    return std::find(floors.begin(), floors.end(), f) != floors.end();
  };
  for (const auto& m : opt.matches) {
    if (!has_floor(m.floor_a) || !has_floor(m.floor_b)) continue;
    const KeyframeRecord *ka = find_keyframe(map, m.floor_a, m.kf_a),
                         *kb = find_keyframe(map, m.floor_b, m.kf_b);
    if (!ka || !kb) {
      res.warnings.push_back("cross-floor match: keyframes not found, skipped");
      continue;
    }
    Constraint c;
    c.kind = Constraint::Kind::Match;
    c.label = "match " + std::to_string(m.floor_a) + "<->" + std::to_string(m.floor_b);
    c.a = m.floor_a;
    c.b = m.floor_b;
    c.z = keyframe_pose4(*ka) * m.relative * keyframe_pose4(*kb).inverse();
    c.cov = m.covariance;
    c.has_relative = true;
    cons.push_back(c);
  }
  for (const auto& set : opt.anchors) {
    // Consecutive floors of the set; correspondences are pre-filtered by robust alignment.
    std::vector<FloorId> fs;
    for (const auto& kv : set.points)
      if (has_floor(kv.first)) fs.push_back(kv.first);
    for (size_t i = 0; i + 1 < fs.size(); ++i) {
      const FloorId a = fs[i], b = fs[i + 1];
      const auto& pa = set.points.at(a);
      const auto& pb = set.points.at(b);
      if (pa.size() != pb.size() || pa.size() < 2) {
        res.warnings.push_back("anchor set '" + set.name + "': floors " + std::to_string(a) +
                               " and " + std::to_string(b) + " need >= 2 matching points");
        continue;
      }
      // X_a p_a = X_b p_b: align b's points onto a's gives T_fa_fb.
      std::vector<PointPair> pairs;
      for (size_t k = 0; k < pa.size(); ++k) pairs.push_back({pb[k], pa[k]});
      const RobustAlignment ra = align_pose4_gnc(pairs, opt.anchor_outlier_bound, set.use_z);
      if (!ra.converged) {
        res.warnings.push_back("anchor set '" + set.name + "': robust alignment failed");
        continue;
      }
      Constraint c;
      c.kind = Constraint::Kind::Anchor;
      c.label = set.name + " " + std::to_string(a) + "<->" + std::to_string(b);
      c.a = a;
      c.b = b;
      c.use_z = set.use_z;
      c.anchor_sigma = set.sigma;
      for (size_t k = 0; k < pa.size(); ++k)
        if (ra.inlier[k]) {
          c.pa.push_back(pa[k]);
          c.pb.push_back(pb[k]);
        }
      c.z = ra.transform;
      const double n = std::max<double>(2.0, ra.n_inliers);
      const double s2 =
          2.0 * set.sigma * set.sigma / n;  // two independent marks per correspondence
      // The marks place their middle; how far they are from it, the turn (re-audit MAT-16).
      Eigen::Vector3d mid = Eigen::Vector3d::Zero();
      for (const auto& p : c.pb) mid += p / double(c.pb.size());
      double spread2 = 0.0;
      for (const auto& p : c.pb) spread2 += (p - mid).head<2>().squaredNorm();
      const double yaw2 = 2.0 * set.sigma * set.sigma / std::max(spread2, 1e-4);
      const Eigen::Matrix4d Ad = Pose4(0.0, mid).AdjointMap();
      c.cov =
          Ad * Eigen::Vector4d(yaw2, s2, s2, set.use_z ? s2 : 1e4).asDiagonal() * Ad.transpose();
      c.has_relative = true;
      if (set.use_z) height_constrained.insert({a, b});
      if (ra.n_inliers < pa.size())
        res.warnings.push_back("anchor set '" + set.name +
                               "': " + std::to_string(pa.size() - ra.n_inliers) +
                               " outlier correspondence(s) rejected");
      cons.push_back(c);
    }
  }
}

/// 1c. Declared same levels (which release the transition height) and the floor height prior.
void add_height_constraints(FusionContext& c) {
  const FusionOptions& opt = c.opt;
  FusionResult& res = c.res;
  const std::vector<FloorId>& floors = c.floors;
  std::vector<Constraint>& cons = c.cons;
  std::set<std::pair<FloorId, FloorId>>& height_constrained = c.height_constrained;
  std::set<std::pair<FloorId, FloorId>>& declared_same_level = c.declared_same_level;
  const auto has_floor = [&](FloorId f) {
    return std::find(floors.begin(), floors.end(), f) != floors.end();
  };
  std::map<FloorId, double>& altitude = c.altitude;
  for (const auto& s : opt.same_level) {
    if (!has_floor(s.a) || !has_floor(s.b) || s.a == s.b) {
      res.warnings.push_back("same level " + std::to_string(s.a) + "," + std::to_string(s.b) +
                             ": unknown floors, skipped");
      continue;
    }
    Constraint h;
    h.kind = Constraint::Kind::FloorHeightPrior;
    h.label = "same level " + std::to_string(s.a) + "," + std::to_string(s.b);
    h.a = s.a;
    h.b = s.b;
    h.dz = 0.0;
    h.sigma = s.sigma;
    h.declared = true;
    cons.push_back(h);
    height_constrained.insert({s.a, s.b});
    height_constrained.insert({s.b, s.a});
    declared_same_level.insert({std::min(s.a, s.b), std::max(s.a, s.b)});
  }
  // Declaring two floors the same level says that the height read through the transition between
  // them is the error (a drift): x, y and yaw stay, the height of that transition is released.
  for (auto& c : cons) {
    if (c.kind != Constraint::Kind::Transition) continue;
    if (declared_same_level.count({std::min(c.a, c.b), std::max(c.a, c.b)}))
      c.cov(3, 3) += 2.0 * 2.0;
  }
  if (opt.floor_height_prior) {
    // Weak height prior between floors adjacent in altitude (negligible next to a barometer or
    // continuous odometry, decisive when the height change was unobservable).
    std::vector<std::pair<double, FloorId>> by_alt;
    by_alt.reserve(floors.size());
    for (FloorId f : floors)
      by_alt.push_back({altitude.count(f) ? altitude[f] : f * *opt.floor_height_prior, f});
    std::sort(by_alt.begin(), by_alt.end());
    const double P = *opt.floor_height_prior;
    for (size_t i = 0; i + 1 < by_alt.size(); ++i) {
      const FloorId a = by_alt[i].second, b = by_alt[i + 1].second;
      const double gap = by_alt[i + 1].first - by_alt[i].first;
      const double n = std::round(gap / P);
      if (n < 1.0) {
        // Less than half a storey apart: a mezzanine, or one level mapped twice. Held a storey
        // apart, the prior separated them by P (audit MULTI-08); it says nothing about them.
        res.warnings.push_back(strprintf(
            "floors %d and %d are %.2f m apart, less than half of floor_height_prior (%.2f m): no "
            "height prior between them",
            a, b, gap, P));
        continue;
      }
      // A tenth of the height apart from what the prior says (or its sigma, if more): the prior
      // does not describe this building, or a measured height is wrong (audit MULTI-08). With its
      // 0.10 m the prior outvoted the measurement, 1.4 m off at 4.4 m (re-audit MULTI-01): it
      // informs a height and does not veto one, so the measured height is kept (ADR-0158).
      if (std::abs(gap - n * P) > std::max(opt.floor_height_sigma, 0.1 * n * P)) {
        res.warnings.push_back(strprintf(
            "floors %d and %d are %.2f m apart, not %g x floor_height_prior (%.2f m): the floors "
            "are not that high, or a height was measured wrong; no height prior between them, the "
            "measured height kept",
            a, b, gap, n, n * P));
        continue;
      }
      Constraint h;
      h.kind = Constraint::Kind::FloorHeightPrior;
      h.label = "floors " + std::to_string(a) + "," + std::to_string(b);
      h.a = a;
      h.b = b;
      // The prior is between the levels, where the robot stands, not between the frame origins: a
      // floor's frame is where its first keyframe was, in a cabin that had not reached the level
      // yet, and the prior between the origins put the floor 2.9 m off and outvoted the
      // barometer's right height (audit MULTI-04).
      h.dz = n * P + base_height(c.map, a) - base_height(c.map, b);
      h.sigma = opt.floor_height_sigma;
      cons.push_back(h);
      height_constrained.insert({a, b});
    }
  }
}

/// 2. Initial values: relative constraints, then heights, propagated from the root.
/// A floor that no measured relative pose links to the root (an elevator with neither IMU nor
/// barometer, a floor opened after a tracking loss) would be left at the origin, on top of the
/// root. The map records where the odometry left it (`placement`, ADR-0064): that becomes its
/// constraint, the weakest of all, so that any measurement (heights, anchors, a declared level)
/// overrides it.
void add_placement_constraints(FusionContext& c) {
  std::map<FloorId, Eigen::Vector4d> placement;
  std::set<FloorId> not_placed;
  for (const auto& f : c.map.floors) {
    if (f.metadata.placement) placement[f.metadata.id] = *f.metadata.placement;
    if (!f.metadata.placed) not_placed.insert(f.metadata.id);
  }
  if (!placement.count(c.root)) return;
  std::set<FloorId> linked{c.root};
  for (bool grew = true; grew;) {
    grew = false;
    for (const auto& k : c.cons) {
      if (!k.has_relative) continue;
      if (linked.count(k.a) != linked.count(k.b)) {
        linked.insert(k.a);
        linked.insert(k.b);
        grew = true;
      }
    }
  }
  const auto pose = [&](FloorId f) {
    const Eigen::Vector4d& v = placement.at(f);
    return Pose4(v(0), v.tail<3>());
  };
  for (FloorId f : c.floors) {
    if (linked.count(f) || !placement.count(f)) continue;
    Constraint k;
    k.kind = Constraint::Kind::OdometryPlacement;
    k.label = "floor " + std::to_string(f);
    k.a = c.root;
    k.b = f;
    k.z = pose(c.root).inverse() * pose(f);
    // (yaw, x, y, z): the odometry across an unmeasured change, weaker than any measurement. Its
    // heading and place unknown when the run did not place the floor: across a turn nothing
    // measured, the odometry is 90 deg off as easily as not (ADR-0168, ADR-0170). Reached across
    // a walk the odometry did not see, its place is known no better than that transition says
    // (re-audit C4, ADR-0171).
    double place_var = 1.0;
    for (const auto& t : c.map.transitions)
      if ((t.to == f || t.from == f) && !t.continuous_tracking && t.heading_known())
        place_var = std::max(place_var, std::max(t.covariance(1, 1), t.covariance(2, 2)));
    k.cov =
        not_placed.count(f)
            ? Eigen::Vector4d(M_PI * M_PI, 50.0 * 50.0, 50.0 * 50.0, 1.0)
                  .asDiagonal()
                  .toDenseMatrix()
            : Eigen::Vector4d(0.1 * 0.1, place_var, place_var, 1.0).asDiagonal().toDenseMatrix();
    k.has_relative = true;
    c.cons.push_back(k);
    if (!not_placed.count(f))
      c.res.warnings.push_back("floor " + std::to_string(f) + " is not linked to floor " +
                               std::to_string(c.root) +
                               " by any measured relative pose; placed where the odometry left "
                               "it (weak: give anchors)");
  }
}

/// `placement_last`: a floor's odometry placement is its initial value only when nothing measured
/// reaches it (after the stacking found a pose for a floor the run did not place, ADR-0170).
void propagate_initial_values(FusionContext& c, bool placement_last = false) {
  std::vector<Constraint>& cons = c.cons;
  std::map<FloorId, Pose4>& init = c.init;
  std::map<FloorId, Eigen::Vector2d>& var = c.init_var;
  const FloorId root = c.root;
  init.clear();
  var.clear();
  init[root] = Pose4();
  var[root] = Eigen::Vector2d::Zero();
  // The variance of a floor reached through a relative pose: its own plus the constraint's, and the
  // yaw's uncertainty swinging the step (first order).
  const auto chained_var = [&](FloorId from,
                               const Constraint& k) -> std::optional<Eigen::Vector2d> {
    if (!var.count(from)) return std::nullopt;
    const Eigen::Vector2d& v = var.at(from);
    const double lever = k.z.translation().head<2>().squaredNorm();
    return Eigen::Vector2d(v(0) + k.cov(0, 0),
                           v(1) + std::max(k.cov(1, 1), k.cov(2, 2)) + v(0) * lever);
  };
  bool grew = true;
  bool with_placement = !placement_last;
  while (grew) {
    grew = false;
    for (const auto& c : cons) {
      if (!c.has_relative) continue;
      if (!with_placement && c.kind == Constraint::Kind::OdometryPlacement) continue;
      if (init.count(c.a) && !init.count(c.b)) {
        init[c.b] = init[c.a] * c.z;
        if (const auto v = chained_var(c.a, c)) var[c.b] = *v;
        grew = true;
      } else if (init.count(c.b) && !init.count(c.a)) {
        init[c.a] = init[c.b] * c.z.inverse();
        if (const auto v = chained_var(c.b, c)) var[c.a] = *v;
        grew = true;
      }
    }
    // Heights propagate through height constraints for floors without a relative pose.
    for (const auto& c : cons) {
      if (c.kind != Constraint::Kind::ElevatorHeight &&
          c.kind != Constraint::Kind::FloorHeightPrior)
        continue;
      if (init.count(c.a) && !init.count(c.b)) {
        init[c.b] = Pose4(0, init[c.a].translation() + Eigen::Vector3d(0, 0, c.dz));
        grew = true;
      } else if (init.count(c.b) && !init.count(c.a)) {
        init[c.a] = Pose4(0, init[c.b].translation() - Eigen::Vector3d(0, 0, c.dz));
        grew = true;
      }
    }
    if (!grew && !with_placement) grew = with_placement = true;
  }
}

/// The test that makes a matched pair of floors a same-level candidate (ADR-0031).
bool is_level_candidate(double dz, double score, const FusionOptions& opt) {
  return opt.same_level_max_dz > 0 && std::abs(dz) <= opt.same_level_max_dz &&
         score >= opt.same_level_min_score;
}

/// 2b. Structural stacking of every pair of floors (unambiguous matches become constraints).
/// Returns whether a pair across a blind turn was matched (its initial values are to be propagated
/// again, ADR-0170).
bool add_stacking_constraints(FusionContext& c) {
  bool pivot_matched = false;
  const MapData& map = c.map;
  const FusionOptions& opt = c.opt;
  FusionResult& res = c.res;
  const std::vector<FloorId>& floors = c.floors;
  std::vector<Constraint>& cons = c.cons;
  std::set<std::pair<FloorId, FloorId>>& declared_same_level = c.declared_same_level;
  std::map<FloorId, Pose4>& init = c.init;
  std::map<FloorId, const FloorData*> data;
  for (const auto& f : map.floors) data[f.metadata.id] = &f;
  // Every pair is matched on its own (45 of them with ten floors, audit PERF-06): in OpenCV's
  // threads, and taken in order after, so that the result is the same with any number of them.
  struct Pair {
    FloorId a = 0, b = 0;
    StackingOptions so;
    Pose4 chained;
    bool across_blind_turn = false;
    std::optional<StackingMatch> match;
    std::string why;
  };
  std::vector<Pair> pairs;
  for (size_t i = 0; i < floors.size(); ++i)
    for (size_t j = i + 1; j < floors.size(); ++j) {
      const FloorId a = floors[i], b = floors[j];
      const std::optional<PointCloud>& cloud_a = data[a]->floor_cloud;
      const std::optional<PointCloud>& cloud_b = data[b]->floor_cloud;
      if (!init.count(a) || !init.count(b) || !cloud_a || !cloud_b) continue;
      const PointCloud& points_b = *cloud_b;
      StackingOptions so = opt.stacking;
      so.allow_ambiguous =
          true;  // an ambiguous pose is no constraint, but it can still be a candidate
      Pose4 chained = init[a].inverse() * init[b];
      const auto pivot = c.pivots.find({a, b});
      if (pivot != c.pivots.end()) {
        // Across a turn nothing measured (ADR-0170): every heading, about the blind point. The
        // search starts from the pose at the odometry's heading that keeps the point, and spans
        // what any heading can move b's structure from there.
        const StackingOptions::Pivot& pv = pivot->second;
        const double yaw0 = chained.theta();
        const Eigen::Vector2d t0 = pv.in_a - Eigen::Rotation2Dd(yaw0) * pv.in_b;
        chained = Pose4(yaw0, Eigen::Vector3d(t0.x(), t0.y(), chained.translation().z()));
        Eigen::Vector2d centre = Eigen::Vector2d::Zero();
        for (const auto& q : points_b.points) centre += q.head<2>().cast<double>();
        centre /= static_cast<double>(std::max<size_t>(1, points_b.points.size()));
        so.pivot = pv;
        so.yaw_window_deg = 180.0;
        so.search_radius = 2.0 * (centre - pv.in_b).norm() + pv.reach + so.cell;
      } else if (c.init_var.count(a) && c.init_var.count(b)) {
        const Eigen::Vector2d &va = c.init_var.at(a), &vb = c.init_var.at(b);
        const double lever = chained.translation().head<2>().squaredNorm();
        so.prior_yaw_sigma = std::sqrt(va(0) + vb(0));
        so.prior_xy_sigma = std::sqrt(va(1) + vb(1) + va(0) * lever);
      }
      Pair p;
      p.a = a;
      p.b = b;
      p.so = so;
      p.chained = chained;
      p.across_blind_turn = pivot != c.pivots.end();
      pairs.push_back(std::move(p));
    }
  std::exception_ptr failed;
  std::mutex failed_mutex;
  cv::parallel_for_(cv::Range(0, static_cast<int>(pairs.size())), [&](const cv::Range& range) {
    for (int k = range.start; k < range.end; ++k) {
      Pair& p = pairs[static_cast<size_t>(k)];
      try {
        p.match = match_floor_structure(*data.at(p.a)->floor_cloud, *data.at(p.b)->floor_cloud,
                                        p.chained, p.so, &p.why);
      } catch (...) {
        const std::lock_guard<std::mutex> lock(failed_mutex);
        if (!failed) failed = std::current_exception();
      }
    }
  });
  if (failed) std::rethrow_exception(failed);
  for (const Pair& p : pairs) {
    const FloorId a = p.a, b = p.b;
    const StackingOptions& so = p.so;
    const Pose4& chained = p.chained;
    const std::string& why = p.why;
    const auto& m = p.match;
    const std::string label = std::to_string(a) + "<->" + std::to_string(b);
    if (!m) {
      res.warnings.push_back("stacking " + label + " not used: ");
      res.warnings.back() += why;
      continue;
    }
    // The levels' heights, where the robot stands, not the frame origins': a floor reached by
    // elevator has its origin in the cabin, at the height of the floor it left, and two real
    // floors 3 m apart were said to be maybe one (audit MULTI-11).
    const double dz = chained.translation().z() + base_height(map, b) - base_height(map, a);
    if (is_level_candidate(dz, m->score, opt) &&
        !declared_same_level.count({std::min(a, b), std::max(a, b)})) {
      res.same_level_candidates.push_back({a, b, dz, m->score, m->ambiguous});
      res.warnings.push_back("floors " + std::to_string(a) + " and " + std::to_string(b) +
                             " could be the same level: compatible structure (score " +
                             std::to_string(m->score) + "), heights " +
                             std::to_string(std::abs(dz)) +
                             " m apart; confirm with `same_level` if they are");
    }
    if (m->ambiguous) {
      if (m->score < so.peak_ratio * m->runner_up)
        res.warnings.push_back("stacking " + label + " not used: ambiguous: best score " +
                               std::to_string(m->score) + " against " +
                               std::to_string(m->runner_up) + " at another pose");
      else
        res.warnings.push_back("stacking " + label +
                               " not used: ambiguous: the structure fits as well slid along "
                               "itself (a corridor or a straight facade)");
      continue;
    }
    const bool across_blind_turn = p.across_blind_turn;
    pivot_matched = pivot_matched || across_blind_turn;
    Constraint c;
    c.kind = Constraint::Kind::Match;
    c.label = "stacking " + label;
    // Said in the report: the structure alone would have been ambiguous.
    if (m->ruled_out >= m->score / so.peak_ratio)
      c.label += std::string(across_blind_turn ? " (a pose the blind point rules out scored "
                                               : " (a pose the transitions rule out scored ") +
                 std::to_string(m->ruled_out) + ")";
    c.a = a;
    c.b = b;
    c.z = m->a_to_b;
    c.cov = m->covariance;
    c.has_relative = true;
    cons.push_back(c);
  }
  return pivot_matched;
}

/// 3. The factor graph over the constraints.
FusionGraph build_graph(FusionContext& c) {
  const std::vector<FloorId>& floors = c.floors;
  std::vector<Constraint>& cons = c.cons;
  std::map<FloorId, Pose4>& init = c.init;
  const FloorId root = c.root;
  FusionGraph g;
  gtsam::NonlinearFactorGraph& graph = g.graph;
  gtsam::Values& values = g.values;
  std::vector<size_t>& known_inliers = g.known_inliers;
  std::vector<int>& factor_of_constraint = g.factor_of_constraint;

  for (FloorId f : floors) values.insert(key_of(f), init[f]);
  known_inliers.push_back(graph.size());
  graph.add(gtsam::PriorFactor<Pose4>(key_of(root), Pose4(),
                                      gtsam::noiseModel::Isotropic::Sigma(4, 1e-6)));

  for (const auto& c : cons) {
    factor_of_constraint.push_back(static_cast<int>(graph.size()));
    if (c.kind == Constraint::Kind::ElevatorHeight ||
        c.kind == Constraint::Kind::FloorHeightPrior) {
      const auto m = gtsam::noiseModel::Isotropic::Sigma(1, c.sigma);
      if (c.kind == Constraint::Kind::ElevatorHeight)
        graph.add(BaroHeightFactor(key_of(c.a), key_of(c.b), c.dz, m));
      else
        graph.add(FloorHeightPrior(key_of(c.a), key_of(c.b), c.dz, m));
      continue;
    }
    if (c.kind == Constraint::Kind::Anchor) {
      // Point correspondences enter directly; the height of a replicated structure is not
      // compared.
      graph.add(AnchorFactor(key_of(c.a), key_of(c.b), c.pa, c.pb, c.use_z, c.anchor_sigma));
    } else if (c.kind == Constraint::Kind::Match) {
      graph.add(CrossFloorMatchFactor(key_of(c.a), key_of(c.b), c.z, model_from_cov(c.cov)));
    } else {
      graph.add(TransitionFactor(key_of(c.a), key_of(c.b), c.z, model_from_cov(c.cov)));
    }
  }

  return g;
}

/// 4. Levenberg-Marquardt, with GNC (truncated least squares) to reject wrong constraints when the
///    graph is redundant enough. Returns the solution and the weight of every factor.
Result<std::pair<gtsam::Values, gtsam::Vector>> optimize_graph(FusionContext& c,
                                                               const FusionGraph& g) {
  const FusionOptions& opt = c.opt;
  FusionResult& res = c.res;
  const gtsam::NonlinearFactorGraph& graph = g.graph;
  const gtsam::Values& values = g.values;
  const std::vector<size_t>& known_inliers = g.known_inliers;
  gtsam::LevenbergMarquardtParams lm;
  lm.maxIterations = opt.max_iterations;
  gtsam::Values result;
  gtsam::Vector weights = gtsam::Vector::Ones(static_cast<Eigen::Index>(graph.size()));
  try {
    const size_t redundant = graph.size() - known_inliers.size();
    if (opt.use_gnc && redundant >= 2) {
      gtsam::GncParams<gtsam::LevenbergMarquardtParams> gp(lm);
      gp.setLossType(gtsam::GncLossType::TLS);
      gtsam::GncParams<gtsam::LevenbergMarquardtParams>::IndexVector known(known_inliers.begin(),
                                                                           known_inliers.end());
      gp.setKnownInliers(known);
      gtsam::GncOptimizer<gtsam::GncParams<gtsam::LevenbergMarquardtParams>> gnc(graph, values, gp);
      result = gnc.optimize();
      weights = gnc.getWeights();
      // GNC with a truncated loss has converged when every weight is 0 or 1 (inlier or outlier
      // decided).
      res.converged = gnc.checkWeightsConvergence(weights);
      // GNC runs one LM per step of its continuation; the iterations of those inner runs are not
      // exposed.
      res.iterations = -1;
    } else {
      gtsam::LevenbergMarquardtOptimizer optimizer(graph, values, lm);
      result = optimizer.optimize();
      res.iterations = static_cast<int>(optimizer.iterations());
      // Levenberg-Marquardt stops on its error tolerances or on the iteration limit; only the
      // former is converged.
      res.converged = optimizer.iterations() < lm.maxIterations;
    }
  } catch (const std::exception& e) {
    return Error{std::string("fusion optimization failed: ") + e.what()};
  }
  res.final_error = graph.error(result);
  return std::make_pair(result, weights);
}

/// 5. Poses, constraint report and marginal covariances into `c.res`.
void collect_results(FusionContext& c, const FusionGraph& g, const gtsam::Values& result,
                     const gtsam::Vector& weights) {
  FusionResult& res = c.res;
  const std::vector<FloorId>& floors = c.floors;
  std::vector<Constraint>& cons = c.cons;
  const FloorId root = c.root;
  const gtsam::NonlinearFactorGraph& graph = g.graph;
  const std::vector<int>& factor_of_constraint = g.factor_of_constraint;
  for (FloorId f : floors) res.floor_to_map[f] = result.at<Pose4>(key_of(f));
  for (size_t i = 0; i < cons.size(); ++i) {
    ConstraintReport r;
    r.kind = kind_name(cons[i].kind);
    if (cons[i].source != HeightSource::Unknown) r.source = to_string(cons[i].source);
    r.label = cons[i].label;
    r.a = cons[i].a;
    r.b = cons[i].b;
    const size_t gi = static_cast<size_t>(factor_of_constraint[i]);
    r.weight = weights(static_cast<Eigen::Index>(gi));
    r.accepted = r.weight > 0.5;
    const auto* nm = dynamic_cast<const gtsam::NoiseModelFactor*>(graph.at(gi).get());
    r.residual = nm ? std::sqrt(2.0 * nm->error(result)) : 0.0;
    if (!r.accepted)
      res.warnings.push_back("constraint rejected as an outlier: " + r.kind + " " + r.label +
                             (r.source.empty() ? "" : " (measured by the " + r.source + ")"));
    res.constraints.push_back(r);
  }
  try {
    // The uncertainty of what was kept: a constraint GNC rejected is no information, and counted
    // it made the floors look better known than they are (audit MAT-07).
    gtsam::NonlinearFactorGraph kept;
    for (size_t i = 0; i < graph.size(); ++i)
      if (weights(static_cast<Eigen::Index>(i)) > 0.5) kept.add(graph.at(i));
    gtsam::Marginals marg(kept, result);
    for (FloorId f : floors) {
      const Eigen::Matrix4d c4 = marg.marginalCovariance(key_of(f));
      res.covariance[f] = c4;
      if (f != root && std::sqrt(std::max(0.0, c4(0, 0))) > 0.2) {
        res.warnings.push_back("floor " + std::to_string(f) +
                               " has no usable rotation constraint (yaw sigma " +
                               std::to_string(std::sqrt(c4(0, 0)) * 180 / M_PI) +
                               " deg): add anchors or a cross-floor match");
      }
    }
    // Where the live map placed each floor against where the fusion puts it: farther apart than
    // the fusion's uncertainty, one of the two is wrong, and the fused map said nothing (audit
    // ARQ-02: two floors fused 0.19 and 0.23 m low, no warning). Below kQuiet the two agree for
    // any use of the map, however small the uncertainty.
    constexpr double kQuietZ = 0.2, kQuietXY = 0.5, kSigmas = 3.0;
    std::map<FloorId, Pose4> live;
    for (const auto& f : c.map.floors)
      if (f.metadata.placement && f.metadata.placed)
        live[f.metadata.id] = Pose4((*f.metadata.placement)(0), f.metadata.placement->tail<3>());
    if (live.count(root))
      for (FloorId f : floors) {
        if (f == root || !live.count(f) || !res.covariance.count(f)) continue;
        const Pose4 was = live.at(root).inverse() * live.at(f);
        const Eigen::Vector3d d = res.floor_to_map.at(f).translation() - was.translation();
        const Eigen::Matrix4d& c4 = res.covariance.at(f);
        const double sz = std::sqrt(std::max(0.0, c4(3, 3))),
                     sxy = std::sqrt(std::max(0.0, c4(1, 1) + c4(2, 2)));
        const double dxy = d.head<2>().norm();
        if ((std::abs(d.z()) > kQuietZ && std::abs(d.z()) > kSigmas * sz) ||
            (dxy > kQuietXY && dxy > kSigmas * sxy))
          res.warnings.push_back(strprintf(
              "floor %d fused %.2f m across and %.2f m up from where the live map placed it, "
              "beyond 3 sigma of the fused pose (%.2f m across, %.2f m up): one of the two is "
              "wrong; check the transitions that reach it",
              static_cast<int>(f), dxy, d.z(), sxy, sz));
      }
  } catch (const std::exception&) {
    res.warnings.push_back("marginal covariances unavailable (under-constrained graph)");
  }
}

}  // namespace

std::optional<LevelCandidate> same_level_candidate(FloorId a, const PointCloud& cloud_a, FloorId b,
                                                   const PointCloud& cloud_b, const Pose4& a_to_b,
                                                   const FusionOptions& opt, std::string* why) {
  const double dz = a_to_b.translation().z();
  if (opt.same_level_max_dz <= 0 || std::abs(dz) > opt.same_level_max_dz) {
    if (why) *why = "heights too far apart";
    return std::nullopt;
  }
  StackingOptions so = opt.stacking;
  so.allow_ambiguous = true;
  const auto m = match_floor_structure(cloud_a, cloud_b, a_to_b, so, why);
  if (!m || !is_level_candidate(dz, m->score, opt)) {
    if (m && why)
      *why = "structure score " + std::to_string(m->score) + " below " +
             std::to_string(opt.same_level_min_score);
    return std::nullopt;
  }
  return LevelCandidate{a, b, dz, m->score, m->ambiguous};
}

Result<FusionResult> fuse(const MapData& map, const FusionOptions& opt) {
  const auto t0 = std::chrono::steady_clock::now();
  FusionResult res;
  if (map.floors.empty()) return Error{"the map has no floors"};
  FusionContext c{map, opt, res, {}, {}, 0, {}, {}, {}, {}, {}, {}};
  for (const auto& f : map.floors) {
    c.floors.push_back(f.metadata.id);
    if (f.metadata.altitude_m) c.altitude[f.metadata.id] = *f.metadata.altitude_m;
  }
  std::sort(c.floors.begin(), c.floors.end());
  c.root = c.floors.front();

  // 1. constraints, common to every formulation
  add_transition_constraints(c);
  loosen_by_floor_drift(c);
  if (opt.auto_stacking) turn_transitions_to_walls(c);
  add_match_and_anchor_constraints(c);
  add_height_constraints(c);
  add_placement_constraints(c);
  // 2. initial values propagated from the root, then the structural stacking of every pair of
  // floors
  propagate_initial_values(c);
  // A floor across a blind turn the structure placed starts there, not 90 deg off where the
  // odometry left it: the optimization would not turn it so far (ADR-0170).
  if (opt.auto_stacking && add_stacking_constraints(c)) propagate_initial_values(c, true);
  for (FloorId f : c.floors) {
    if (!c.init.count(f)) {
      c.init[f] = Pose4();
      res.warnings.push_back("floor " + std::to_string(f) + " is not connected to floor " +
                             std::to_string(c.root) + " by any constraint; left at the origin");
    }
  }
  // 3-5. graph, optimization, results
  const auto t_graph = std::chrono::steady_clock::now();
  const FusionGraph g = build_graph(c);
  const auto solved = optimize_graph(c, g);
  if (!solved) return solved.error();
  res.optimize_seconds =
      std::chrono::duration<double>(std::chrono::steady_clock::now() - t_graph).count();
  collect_results(c, g, solved.value().first, solved.value().second);
  // The floors the run did not place that nothing measured reaches from the root here either.
  std::set<FloorId> measured{c.root};
  for (bool grew = true; grew;) {
    grew = false;
    for (size_t i = 0; i < c.cons.size(); ++i) {
      const Constraint& k = c.cons[i];
      // A transition across a turn nothing measured keeps its heading unknown (TransitionRecord::
      // heading_known): it links the floors' heights, not their place.
      const bool places =
          k.kind == Constraint::Kind::Match || k.kind == Constraint::Kind::Anchor ||
          (k.kind == Constraint::Kind::Transition && k.cov(0, 0) < 0.25 * M_PI * M_PI);
      if (!places || !res.constraints[i].accepted) continue;
      if (measured.count(k.a) != measured.count(k.b)) {
        measured.insert(k.a);
        measured.insert(k.b);
        grew = true;
      }
    }
  }
  for (const auto& f : map.floors)
    if (!f.metadata.placed && !measured.count(f.metadata.id)) {
      res.unplaced.insert(f.metadata.id);
      res.warnings.push_back(
          "floor " + std::to_string(f.metadata.id) +
          " is not placed: the run reached it across a turn nothing measured, and neither "
          "anchors nor its structure (about where the body was blind) place it here; left where "
          "the odometry left it, out of the global cloud (give anchors)");
    }
  // The floors the run did not measure the height of that nothing measured links to the root's
  // height here either (ADR-0174): the height prior and the odometry's placement are guesses, and
  // a structure match compares no heights.
  const auto measures_height = [](const Constraint& k) {
    switch (k.kind) {
      case Constraint::Kind::Transition:
      case Constraint::Kind::Match:
        return k.cov(3, 3) < 1e3;  // an elevator's height is its ElevatorHeight
      case Constraint::Kind::ElevatorHeight:
        return k.sigma <= kKnownHeightSigmaM;  // not a ride with the IMU's gaps (ADR-0208)
      case Constraint::Kind::Anchor:
        return k.use_z;
      case Constraint::Kind::FloorHeightPrior:
        return k.declared;
      case Constraint::Kind::OdometryPlacement:
        break;
    }
    return false;
  };
  std::set<FloorId> height_measured{c.root};
  for (bool grew = true; grew;) {
    grew = false;
    for (size_t i = 0; i < c.cons.size(); ++i) {
      const Constraint& k = c.cons[i];
      if (!measures_height(k) || !res.constraints[i].accepted) continue;
      if (height_measured.count(k.a) != height_measured.count(k.b)) {
        height_measured.insert(k.a);
        height_measured.insert(k.b);
        grew = true;
      }
    }
  }
  for (const auto& f : map.floors)
    if (!f.metadata.height_known && !height_measured.count(f.metadata.id)) {
      res.height_unknown.insert(f.metadata.id);
      res.warnings.push_back(
          "floor " + std::to_string(f.metadata.id) +
          ": its height above the others is not known: the run opened it after a change nothing "
          "measured (or reached it from such a floor), and no transition, barometer or anchor "
          "that compares heights measures it here; its height is a guess (give anchors with "
          "use_z)");
    }
  res.seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  return res;
}

std::string FusionResult::transforms_yaml() const {
  YAML::Emitter out;
  out.SetDoublePrecision(12);
  out << YAML::BeginMap << YAML::Key << "floors" << YAML::Value << YAML::BeginSeq;
  for (const auto& [f, X] : floor_to_map) {
    out << YAML::BeginMap << YAML::Key << "floor" << YAML::Value << f << YAML::Key << "theta"
        << YAML::Value << X.theta() << YAML::Key << "t" << YAML::Value << YAML::Flow
        << YAML::BeginSeq << X.translation().x() << X.translation().y() << X.translation().z()
        << YAML::EndSeq;
    if (unplaced.count(f)) out << YAML::Key << "placed" << YAML::Value << false;
    if (height_unknown.count(f)) out << YAML::Key << "height_known" << YAML::Value << false;
    out << YAML::EndMap;
  }
  out << YAML::EndSeq << YAML::EndMap;
  return out.c_str();
}

std::string FusionResult::report_yaml() const {
  YAML::Emitter out;
  out.SetDoublePrecision(9);
  out << YAML::BeginMap << YAML::Key << "converged" << YAML::Value << converged << YAML::Key
      << "final_error" << YAML::Value << final_error << YAML::Key << "seconds" << YAML::Value
      << seconds;
  out << YAML::Key << "constraints" << YAML::Value << YAML::BeginSeq;
  for (const auto& c : constraints) {
    out << YAML::BeginMap << YAML::Key << "kind" << YAML::Value << c.kind;
    if (!c.source.empty()) out << YAML::Key << "source" << YAML::Value << c.source;
    out << YAML::Key << "label" << YAML::Value << c.label << YAML::Key << "floors" << YAML::Value
        << YAML::Flow << YAML::BeginSeq << c.a << c.b << YAML::EndSeq << YAML::Key << "accepted"
        << YAML::Value << c.accepted << YAML::Key << "weight" << YAML::Value << c.weight
        << YAML::Key << "residual" << YAML::Value << c.residual << YAML::EndMap;
  }
  out << YAML::EndSeq << YAML::Key << "floors" << YAML::Value << YAML::BeginSeq;
  for (const auto& [f, C] : covariance) {
    out << YAML::BeginMap << YAML::Key << "floor" << YAML::Value << f << YAML::Key << "sigma"
        << YAML::Value << YAML::Flow << YAML::BeginSeq;
    for (int i = 0; i < 4; ++i) out << std::sqrt(std::max(0.0, C(i, i)));
    out << YAML::EndSeq << YAML::EndMap;  // (yaw rad, x m, y m, z m)
  }
  out << YAML::EndSeq << YAML::Key << "same_level_candidates" << YAML::Value << YAML::BeginSeq;
  for (const auto& c : same_level_candidates) {
    out << YAML::BeginMap << YAML::Key << "floors" << YAML::Value << YAML::Flow << YAML::BeginSeq
        << c.a << c.b << YAML::EndSeq << YAML::Key << "dz" << YAML::Value << c.dz << YAML::Key
        << "score" << YAML::Value << c.score << YAML::Key << "structure_ambiguous" << YAML::Value
        << c.structure_ambiguous << YAML::EndMap;
  }
  out << YAML::EndSeq << YAML::Key << "warnings" << YAML::Value << YAML::BeginSeq;
  for (const auto& w : warnings) out << w;
  out << YAML::EndSeq << YAML::EndMap;
  return out.c_str();
}

Result<void> write_fusion_outputs(const std::string& dir, const MapData& map,
                                  const FusionResult& r) {
  try {
    std::filesystem::create_directories(dir);
    // Each file whole under another name first, and all of them renamed once every one is written:
    // a fusion cut short (a full disk, the process killed) left the files of two (audit ROB-10).
    const std::vector<std::string> names = {"global_cloud.pcd", "georef.yaml", "fusion_report.yaml",
                                            "floor_transforms.yaml"};
    const auto part = [&dir](const std::string& name) { return dir + "/." + name + ".part"; };
    for (const auto& name : names) std::filesystem::remove(part(name));
    const auto write_file = [&](const char* name, const std::string& text) {
      std::ofstream out(part(name));
      out << text;
      out.close();
      if (!out) throw std::runtime_error(dir + "/" + name + ": write failed");
    };
    // Of which map it is: the fusion of another one left in the folder is told by it.
    size_t keyframes = 0;
    Timestamp newest = 0;
    for (const auto& f : map.floors) {
      keyframes += f.keyframes.size();
      for (const auto& k : f.keyframes) newest = std::max(newest, k.stamp_ns);
    }
    write_file("floor_transforms.yaml", r.transforms_yaml());
    write_file("fusion_report.yaml", r.report_yaml() +
                                         "\nmap:\n  floors: " + std::to_string(map.floors.size()) +
                                         "\n  keyframes: " + std::to_string(keyframes) +
                                         "\n  last_stamp_ns: " + std::to_string(newest) + "\n");
    PointCloud global;
    for (const auto& f : map.floors) {
      if (!f.floor_cloud || !r.floor_to_map.count(f.metadata.id) || r.unplaced.count(f.metadata.id))
        continue;
      // With what the floor cloud says of each point and its floor (ADR-0193).
      PointCloud placed = *f.floor_cloud;
      const Pose4& X = r.floor_to_map.at(f.metadata.id);
      for (auto& q : placed.points) q = X.act(q.cast<double>()).cast<float>();
      placed.floor.assign(placed.points.size(), static_cast<int32_t>(f.metadata.id));
      global.append(placed);
    }
    // The map on the Earth with the floors as fused: the fixes of every floor again, each floor
    // placed by its fused transform (ADR-0191).
    EarlierRuns fixes;
    for (const auto& f : map.floors) fixes.add(f);
    if (!fixes.fixes.empty()) {
      MapData placed;  // the trajectories alone: not a copy of every cloud
      for (const auto& f : map.floors) {
        FloorData light;
        light.metadata = f.metadata;
        light.keyframes = f.keyframes;
        placed.floors.push_back(std::move(light));
      }
      for (auto& f : placed.floors) {
        const auto X = r.floor_to_map.find(f.metadata.id);
        f.metadata.placed = X != r.floor_to_map.end() && !r.unplaced.count(f.metadata.id);
        if (X != r.floor_to_map.end())
          f.metadata.placement =
              Eigen::Vector4d(X->second.theta(), X->second.translation().x(),
                              X->second.translation().y(), X->second.translation().z());
      }
      georeference_map(placed, {}, {}, fixes);
      write_file("georef.yaml", georef_to_yaml(*placed.georef));
    }
    if (const auto w = write_pcd(part("global_cloud.pcd"), global); !w) return w;
    for (const auto& name : names) {
      const std::filesystem::path to = std::filesystem::path(dir) / name;
      if (std::filesystem::exists(part(name)))
        std::filesystem::rename(part(name), to);
      else
        std::filesystem::remove(to);  // of the fusion before: this one has none
    }
    return {};
  } catch (const std::exception& e) {
    return Error{e.what()};
  }
}

std::optional<double> floor_height_of_profile(const std::string& profile_yaml) {
  try {
    const YAML::Node root = YAML::Load(profile_yaml);
    if (!root.IsMap() || !root["multifloor"].IsMap()) return std::nullopt;
    const YAML::Node height = root["multifloor"]["floor_height_prior"];
    double m = 0.0;
    if (!height.IsScalar() || !YAML::convert<double>::decode(height, m)) return std::nullopt;
    return std::isfinite(m) && m > 0.0 ? std::optional<double>(m) : std::nullopt;
  } catch (const std::exception&) {
    return std::nullopt;  // a map saved without its profile, or with one that is no YAML
  }
}

Result<std::vector<AnchorSet>> load_anchors(const std::string& path) {
  try {
    const YAML::Node root = YAML::LoadFile(path);
    std::vector<AnchorSet> out;
    for (const auto& n : root["anchors"]) {
      AnchorSet s;
      s.name = n["name"].as<std::string>("anchor");
      s.use_z = n["use_z"].as<bool>(false);
      s.sigma = n["sigma"].as<double>(0.03);
      for (const auto& kv : n["points"]) {
        std::vector<Eigen::Vector3d> pts;
        for (const auto& p : kv.second)
          pts.emplace_back(p[0].as<double>(), p[1].as<double>(), p[2].as<double>());
        s.points[kv.first.as<FloorId>()] = std::move(pts);
      }
      out.push_back(std::move(s));
    }
    return out;
  } catch (const std::exception& e) {
    return Error{path + ": " + e.what()};
  }
}

Result<FusionResult> fuse_and_write(const std::string& map_dir, const MapData& map,
                                    const FusionOptions& options) {
  auto result = fuse(map, options);
  if (!result) return result;
  const auto written = write_fusion_outputs(map_dir + "/fused", map, result.value());
  if (!written) return Error{written.error().message};
  return result;
}

}  // namespace strataslam
