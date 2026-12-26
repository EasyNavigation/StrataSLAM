#include "strataslam/geo/georeference.hpp"

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <numeric>
#include <random>

#include "strataslam/common/logging.hpp"

namespace strataslam {

namespace {

constexpr double kDeg = 3.14159265358979323846 / 180.0;
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

Geodetic geodetic_of(const GnssFix& f) { return {f.latitude_deg, f.longitude_deg, f.altitude_m}; }

double variance(const GnssFix& f, bool horizontal, const GeoreferenceTuning& tu) {
  if (f.covariance_known && f.covariance.allFinite()) {
    const double v =
        horizontal ? 0.5 * (f.covariance(0, 0) + f.covariance(1, 1)) : f.covariance(2, 2);
    if (v > 0.0) return std::max(v, 1e-6);
  }
  const double s = horizontal ? tu.unknown_sigma_horizontal_m : tu.unknown_sigma_vertical_m;
  return s * s;
}

Eigen::Matrix2d rot(double theta) {
  Eigen::Matrix2d R;
  R << std::cos(theta), -std::sin(theta), std::sin(theta), std::cos(theta);
  return R;
}

struct Fit2 {
  double theta = 0.0;
  Eigen::Vector2d t = Eigen::Vector2d::Zero();
  Eigen::Vector2d apply(const Eigen::Vector2d& a) const { return rot(theta) * a + t; }
};

/// b = R(theta) a + t, weighted least squares over `idx` (closed form in 2D).
Fit2 fit2(const std::vector<Eigen::Vector2d>& a, const std::vector<Eigen::Vector2d>& b,
          const std::vector<double>& w, const std::vector<size_t>& idx) {
  double W = 0.0;
  Eigen::Vector2d ma = Eigen::Vector2d::Zero(), mb = Eigen::Vector2d::Zero();
  for (size_t i : idx) {
    W += w[i];
    ma += w[i] * a[i];
    mb += w[i] * b[i];
  }
  ma /= W;
  mb /= W;
  double dot = 0.0, cross = 0.0;
  for (size_t i : idx) {
    const Eigen::Vector2d da = a[i] - ma, db = b[i] - mb;
    dot += w[i] * da.dot(db);
    cross += w[i] * (da.x() * db.y() - da.y() * db.x());
  }
  Fit2 f;
  f.theta = std::atan2(cross, dot);
  f.t = mb - rot(f.theta) * ma;
  return f;
}

/// The largest distance between two of `pts` (over their convex hull: a run of hours at 10 Hz has
/// tens of thousands of fixes).
double diameter(std::vector<Eigen::Vector2d> pts) {
  if (pts.size() < 2) return 0.0;
  std::sort(pts.begin(), pts.end(), [](const Eigen::Vector2d& p, const Eigen::Vector2d& q) {
    return p.x() < q.x() || (p.x() == q.x() && p.y() < q.y());
  });
  const auto cross = [](const Eigen::Vector2d& o, const Eigen::Vector2d& p,
                        const Eigen::Vector2d& q) {
    return (p.x() - o.x()) * (q.y() - o.y()) - (p.y() - o.y()) * (q.x() - o.x());
  };
  std::vector<Eigen::Vector2d> hull(2 * pts.size());
  size_t k = 0;
  for (size_t i = 0; i < pts.size(); ++i) {
    while (k >= 2 && cross(hull[k - 2], hull[k - 1], pts[i]) <= 0) --k;
    hull[k++] = pts[i];
  }
  for (size_t i = pts.size() - 1, lo = k + 1; i > 0; --i) {
    while (k >= lo && cross(hull[k - 2], hull[k - 1], pts[i - 1]) <= 0) --k;
    hull[k++] = pts[i - 1];
  }
  hull.resize(std::max<size_t>(k, 1));
  double d = 0.0;
  for (size_t i = 0; i < hull.size(); ++i)
    for (size_t j = i + 1; j < hull.size(); ++j) d = std::max(d, (hull[i] - hull[j]).norm());
  return d;
}

double median(std::vector<double> v) {
  if (v.empty()) return 0.0;
  const auto mid = v.begin() + static_cast<std::ptrdiff_t>(v.size() / 2);
  std::nth_element(v.begin(), mid, v.end());
  return *mid;
}

}  // namespace

bool usable(const GnssFix& f) {
  return f.status != GnssFix::Status::NoFix && std::isfinite(f.latitude_deg) &&
         std::isfinite(f.longitude_deg) && std::isfinite(f.altitude_m) &&
         std::abs(f.latitude_deg) <= 90.0 && std::abs(f.longitude_deg) <= 180.0;
}

double sigma_of(const GnssFix& f, bool horizontal, const GeoreferenceTuning& tu) {
  return std::sqrt(variance(f, horizontal, tu));
}

bool FixStep::agrees(const Eigen::Vector3d& by_odometry, const Eigen::Vector3d& enu, double sigma,
                     const std::optional<Eigen::Matrix3d>& R_enu_odom) {
  const std::optional<Fix> before = last_;
  last_ = Fix{by_odometry, enu, sigma};
  if (!before) return false;
  const Eigen::Vector3d moved = by_odometry - before->by_odometry;
  const Eigen::Vector2d seen = (enu - before->enu).head<2>();
  const double went = moved.head<2>().norm();
  const double off =
      R_enu_odom ? (seen - (*R_enu_odom * moved).head<2>()).norm() : std::abs(seen.norm() - went);
  // What the odometry may be short by where it is in doubt, or the heading off.
  constexpr double kOdometry = 0.1;
  return off <= 3.0 * std::hypot(sigma, before->sigma) + kOdometry * went;
}

Georeference fit_georeference(const std::vector<PlacedFix>& placed, size_t received,
                              std::vector<Eigen::Vector2d>* residuals, std::vector<bool>* used,
                              const GeoreferenceTuning& tu) {
  const size_t n = placed.size();
  Georeference g;
  g.fixes_received = received;
  g.fixes_on_trajectory = n;
  residuals->assign(n, Eigen::Vector2d(kNaN, kNaN));
  used->assign(n, false);
  std::vector<size_t> cand;
  for (size_t i = 0; i < n; ++i)
    if (usable(placed[i].fix) && placed[i].antenna_in_map.allFinite()) cand.push_back(i);
  if (cand.size() < tu.min_fixes) {
    g.reason = strprintf("%zu fixes with a position on the trajectory, under the %zu needed",
                         cand.size(), tu.min_fixes);
    return g;
  }
  std::vector<Eigen::Vector2d> a(n, Eigen::Vector2d::Zero()), b(n, Eigen::Vector2d::Zero());
  std::vector<double> wh(n, 0.0), wv(n, 0.0), up(n, 0.0);  // up: the fix's height minus the map's
  for (size_t i : cand) {
    a[i] = placed[i].antenna_in_map.head<2>();
    wh[i] = 1.0 / variance(placed[i].fix, true, tu);
    wv[i] = 1.0 / variance(placed[i].fix, false, tu);
  }
  const auto to_enu = [&](const Geodetic& ref) {
    for (size_t i : cand) {
      const Eigen::Vector3d e = geodetic_to_enu(ref, geodetic_of(placed[i].fix));
      b[i] = e.head<2>();
      up[i] = e.z() - placed[i].antenna_in_map.z();
    }
  };
  // How far apart the fixes are on the map: under `min_pair_m`, a turn of the map about them is
  // not seen.
  std::vector<Eigen::Vector2d> spread;
  spread.reserve(cand.size());
  for (size_t i : cand) spread.push_back(a[i]);
  const double span = diameter(spread);
  if (span < tu.min_pair_m) {
    g.reason = strprintf(
        "the fixes on the trajectory span %.1f m, under %.0f m: they do not fix the heading", span,
        tu.min_pair_m);
    return g;
  }
  Geodetic ref = geodetic_of(placed[cand.front()].fix);
  to_enu(ref);
  double gate = tu.inlier_horizontal_m;
  const auto horizontal_inliers = [&](const Fit2& f) {
    std::vector<size_t> in;
    for (size_t i : cand)
      if ((f.apply(a[i]) - b[i]).norm() < gate) in.push_back(i);
    return in;
  };
  // RANSAC on pairs far enough apart, deterministic (one seed): the most fixes agreeing, counted
  // over at most 2000 of them spread over the run.
  std::vector<size_t> scored;
  const size_t stride = (cand.size() + 1999) / 2000;
  for (size_t x = 0; x < cand.size(); x += stride) scored.push_back(cand[x]);
  std::mt19937 rng(1);
  std::uniform_int_distribution<size_t> pick(0, cand.size() - 1);
  Fit2 fit;
  std::vector<size_t> agree;
  const auto consensus = [&]() {
    Fit2 best;
    size_t best_count = 0;
    double best_sum = std::numeric_limits<double>::infinity();
    int tried = 0;
    const std::vector<double> ones(n, 1.0);
    for (int k = 0; k < 20 * tu.ransac_iterations && tried < tu.ransac_iterations; ++k) {
      const size_t i = cand[pick(rng)], j = cand[pick(rng)];
      if (i == j || (a[i] - a[j]).norm() < tu.min_pair_m) continue;
      ++tried;
      const Fit2 f = fit2(a, b, ones, {i, j});
      size_t count = 0;
      double sum = 0.0;
      for (size_t c : scored) {
        const double r = (f.apply(a[c]) - b[c]).norm();
        if (r < gate) {
          ++count;
          sum += r;
        }
      }
      if (count > best_count || (count == best_count && sum < best_sum)) {
        best = f;
        best_count = count;
        best_sum = sum;
      }
    }
    // Least squares on the agreeing ones, then the height: those within the vertical bound of the
    // median of the horizontally agreeing ones.
    fit = best;
    std::vector<size_t> in = horizontal_inliers(fit);
    for (int k = 0; k < 3 && in.size() >= 2; ++k) {
      fit = fit2(a, b, wh, in);
      in = horizontal_inliers(fit);
    }
    agree.clear();
    const double gate_v = tu.inlier_vertical_m * gate / tu.inlier_horizontal_m;
    for (int k = 0; k < 2 && in.size() >= 2; ++k) {
      std::vector<double> ups;
      ups.reserve(in.size());
      for (size_t i : in) ups.push_back(up[i]);
      const double med = median(ups);
      agree.clear();
      for (size_t i : in)
        if (std::abs(up[i] - med) < gate_v) agree.push_back(i);
      if (agree.size() < 2) break;
      fit = fit2(a, b, wh, agree);
      in = horizontal_inliers(fit);
    }
  };
  // Whether the errors of the agreeing fixes reach past the bound. Of an error of sigma s an axis,
  // the mean squared residual within a bound of 2.5 s is 0.275 of the bound's square, and goes to
  // a half as the bound cuts deeper; and just past a bound that cuts there are as many fixes
  // again. With fixes off for another reason (canyons, walls), spread far beyond, neither holds.
  const auto cut_short = [&]() {
    if (agree.size() < tu.min_fixes) return true;
    double sum = 0.0;
    for (size_t i : agree) sum += (fit.apply(a[i]) - b[i]).squaredNorm();
    size_t within = 0, wider = 0;
    for (size_t i : cand) {
      const double r = (fit.apply(a[i]) - b[i]).norm();
      within += r < gate;
      wider += r < 1.4 * gate;
    }
    return sum > 0.275 * gate * gate * static_cast<double>(agree.size()) || 2 * wider > 3 * within;
  };
  consensus();
  while (cut_short() && gate * 1.4 <= tu.max_inlier_m) {
    gate *= 1.4;
    consensus();
  }
  if (agree.size() < tu.min_fixes) {
    g.reason = strprintf(
        "only %zu of the %zu fixes on the trajectory agree on one placement (within %.1f m)",
        agree.size(), cand.size(), gate);
    return g;
  }
  const auto height = [&]() {
    double s = 0.0, W = 0.0;
    for (size_t i : agree) {
      s += wv[i] * up[i];
      W += wv[i];
    }
    return s / W;
  };
  // Again in the plane tangent at the origin found, which the heading refers to (1.6e-4 rad and
  // 8 cm of the plane's curve a kilometre from the first fix).
  double u0 = height();
  const Geodetic origin1 = enu_to_geodetic(ref, Eigen::Vector3d(fit.t.x(), fit.t.y(), u0));
  ref = origin1;
  to_enu(ref);
  fit = fit2(a, b, wh, agree);
  u0 = height();
  g.origin = enu_to_geodetic(ref, Eigen::Vector3d(fit.t.x(), fit.t.y(), u0));
  g.heading_deg = fit.theta / kDeg;
  // Covariance of (heading, east, north, up) from the residuals: the receiver's covariances
  // weigh the fixes against each other, the residuals scale them (the Summit XL's receiver claimed
  // 22 m for fixes 1-2 m off).
  Eigen::Matrix3d N = Eigen::Matrix3d::Zero();
  double chi_h = 0.0, chi_v = 0.0, Wv = 0.0;
  const Eigen::Matrix2d R = rot(fit.theta);
  Eigen::Matrix2d dR;
  dR << -std::sin(fit.theta), -std::cos(fit.theta), std::cos(fit.theta), -std::sin(fit.theta);
  for (size_t i : agree) {
    Eigen::Matrix<double, 2, 3> J;
    J.col(0) = dR * a[i];
    J.rightCols<2>() = Eigen::Matrix2d::Identity();
    N += wh[i] * J.transpose() * J;
    chi_h += wh[i] * (R * a[i] + fit.t - b[i]).squaredNorm();
    chi_v += wv[i] * (up[i] - u0) * (up[i] - u0);
    Wv += wv[i];
  }
  const double m = static_cast<double>(agree.size());
  // A receiver's errors last minutes (the Summit's: 0.95-1 from one fix to the next a second
  // later), so the fixes are worth fewer than their count: the covariance is widened by m over
  // the effective count of an AR(1) error, m (1 - rho) / (1 + rho), at least 3 (ADR-0191).
  std::vector<size_t> in_time = agree;
  std::sort(in_time.begin(), in_time.end(),
            [&](size_t x, size_t y) { return placed[x].fix.stamp < placed[y].fix.stamp; });
  double lag_h = 0.0, lag_v = 0.0, sq_h = 0.0, sq_v = 0.0;
  for (size_t x = 0; x < in_time.size(); ++x) {
    const size_t i = in_time[x];
    const Eigen::Vector2d ei = R * a[i] + fit.t - b[i];
    sq_h += ei.squaredNorm();
    sq_v += (up[i] - u0) * (up[i] - u0);
    if (x == 0) continue;
    const size_t j = in_time[x - 1];
    if (placed[i].fix.stamp - placed[j].fix.stamp > static_cast<Timestamp>(tu.max_gap_s * 1e9))
      continue;
    lag_h += ei.dot(R * a[j] + fit.t - b[j]);
    lag_v += (up[i] - u0) * (up[j] - u0);
  }
  const auto correlation = [](double lag, double sq) {
    return sq > 0.0 ? std::clamp(lag / sq, 0.0, 1.0) : 0.0;
  };
  g.residual_correlation_horizontal = correlation(lag_h, sq_h);
  g.residual_correlation_vertical = correlation(lag_v, sq_v);
  const auto widening = [m](double rho) {
    const double effective = rho < 1.0 ? m * (1.0 - rho) / (1.0 + rho) : 0.0;
    return m / std::clamp(effective, std::min(3.0, m), m);
  };
  const Eigen::Matrix3d Ch =
      widening(g.residual_correlation_horizontal) * chi_h / (2.0 * m - 3.0) * N.inverse();
  g.covariance.topLeftCorner<3, 3>() = Ch;
  g.covariance(3, 3) = widening(g.residual_correlation_vertical) * chi_v / (m - 1.0) / Wv;
  const double heading_sigma = std::sqrt(std::max(Ch(0, 0), 0.0)) / kDeg;
  // Residuals of every placed fix, and the summary of the agreeing ones.
  std::vector<double> rh;
  double sum_h2 = 0.0, sum_v2 = 0.0, max_h = 0.0;
  for (size_t i : cand) {
    const double h = (R * a[i] + fit.t - b[i]).norm(), v = up[i] - u0;
    (*residuals)[i] = Eigen::Vector2d(h, v);
  }
  spread.clear();
  for (size_t x = 0; x < agree.size(); ++x) {
    const size_t i = agree[x];
    spread.push_back(a[i]);
    (*used)[i] = true;
    const Eigen::Vector2d& r = (*residuals)[i];
    rh.push_back(r.x());
    sum_h2 += r.x() * r.x();
    sum_v2 += r.y() * r.y();
    max_h = std::max(max_h, r.x());
    const auto st = static_cast<size_t>(placed[i].fix.status);
    if (st < g.used_by_status.size()) ++g.used_by_status[st];
  }
  g.span_m = diameter(spread);
  g.fixes_used = agree.size();
  g.residual_horizontal_median_m = median(rh);
  g.residual_horizontal_rms_m = std::sqrt(sum_h2 / m);
  g.residual_horizontal_max_m = max_h;
  g.residual_vertical_rms_m = std::sqrt(sum_v2 / m);
  // The origin in its UTM zone, and the heading on the grid: the x axis's direction, 100 m along
  // it.
  g.utm = to_utm(g.origin);
  Utm along = to_utm(enu_to_geodetic(g.origin, Eigen::Vector3d(100.0 * std::cos(fit.theta),
                                                               100.0 * std::sin(fit.theta), 0.0)),
                     g.utm.zone);
  if (along.north != g.utm.north) along.northing += g.utm.north ? -1e7 : 1e7;  // the false northing
  g.utm_heading_deg =
      std::atan2(along.northing - g.utm.northing, along.easting - g.utm.easting) / kDeg;
  if (heading_sigma > tu.max_heading_sigma_deg) {
    Georeference no;
    no.fixes_received = g.fixes_received;
    no.fixes_on_trajectory = g.fixes_on_trajectory;
    no.reason = strprintf("the fixes fix the heading to %.1f deg only, over the %.1f deg allowed",
                          heading_sigma, tu.max_heading_sigma_deg);
    used->assign(n, false);
    return no;
  }
  g.georeferenced = true;
  return g;
}

void EarlierRuns::add(const FloorData& floor) {
  std::map<KeyframeId, const KeyframeRecord*> by_id;
  for (const KeyframeRecord& k : floor.keyframes) {
    by_id[k.id] = &k;
    sessions.insert(k.session);
  }
  for (const RevisitRecord& r : floor.revisits) revisits.emplace(r.stamp_ns, r.anchor);
  for (const GnssRecord& g : floor.gnss)
    if (const auto k = by_id.find(g.keyframe); k != by_id.end())
      fixes.push_back(
          {g.fix, g.keyframe,
           k->second->q.normalized().conjugate() * (g.antenna_in_floor - k->second->t)});
}

void georeference_map(MapData& map, const std::vector<GnssFix>& fixes, const GeoreferenceTuning& tu,
                      const EarlierRuns& earlier) {
  for (FloorData& f : map.floors) f.gnss.clear();
  map.georef.reset();
  if (fixes.empty() && earlier.fixes.empty()) return;
  // The trajectory of this run: every keyframe and revisit, in time, with its floor and session.
  struct Sample {
    Timestamp t;
    size_t floor;
    SessionId session;
    KeyframeId keyframe;
    Eigen::Vector3d p;
    Eigen::Quaterniond q;
  };
  std::vector<Sample> traj;
  std::map<KeyframeId, std::pair<size_t, const KeyframeRecord*>> keyframes;
  for (size_t fi = 0; fi < map.floors.size(); ++fi) {
    const FloorData& fd = map.floors[fi];
    std::map<KeyframeId, SessionId> session_of;
    for (const KeyframeRecord& k : fd.keyframes) {
      session_of[k.id] = k.session;
      keyframes[k.id] = {fi, &k};
      if (earlier.sessions.count(k.session)) continue;
      traj.push_back({k.stamp_ns, fi, k.session, k.id, k.t, k.q.normalized()});
    }
    for (const RevisitRecord& r : fd.revisits) {
      const auto s = session_of.find(r.anchor);
      if (s != session_of.end() && !earlier.revisits.count({r.stamp_ns, r.anchor}))
        traj.push_back({r.stamp_ns, fi, s->second, r.anchor, r.t, r.q.normalized()});
    }
  }
  std::sort(traj.begin(), traj.end(), [](const Sample& x, const Sample& y) { return x.t < y.t; });
  const auto ns = [](double s) { return static_cast<Timestamp>(s * 1e9); };
  std::vector<PlacedFix> placed;
  std::vector<std::pair<size_t, size_t>> where;  // (floor, index in its gnss) of each placed fix
  const auto place = [&](const GnssRecord& rec, size_t floor) {
    FloorData& fd = map.floors[floor];
    fd.gnss.push_back(rec);
    const auto& pl = fd.metadata.placement;
    if (!fd.metadata.placed || !pl) return;  // a floor not placed in the map frame
    const Eigen::Vector3d p_map =
        Eigen::AngleAxisd((*pl)(0), Eigen::Vector3d::UnitZ()) * rec.antenna_in_floor +
        pl->tail<3>();
    placed.push_back({rec.fix, p_map});
    where.emplace_back(floor, fd.gnss.size() - 1);
  };
  for (const EarlierRuns::Fix& e : earlier.fixes) {
    const auto k = keyframes.find(e.keyframe);
    if (k == keyframes.end()) continue;  // forgotten since
    GnssRecord rec;
    rec.fix = e.fix;
    rec.keyframe = e.keyframe;
    rec.antenna_in_floor =
        k->second.second->t + k->second.second->q.normalized() * e.antenna_in_keyframe;
    place(rec, k->second.first);
  }
  for (const GnssFix& fix : fixes) {
    const auto hi = std::upper_bound(traj.begin(), traj.end(), fix.stamp,
                                     [](Timestamp t, const Sample& s) { return t < s.t; });
    const Sample* s0 = hi != traj.begin() ? &*(hi - 1) : nullptr;
    const Sample* s1 = hi != traj.end() ? &*hi : nullptr;
    GnssRecord rec;
    rec.fix = fix;
    size_t floor = 0;
    if (s0 && s1 && s0->floor == s1->floor && s0->session == s1->session &&
        s1->t - s0->t <= ns(tu.max_gap_s)) {
      const double al = s1->t > s0->t ? static_cast<double>(fix.stamp - s0->t) /
                                            static_cast<double>(s1->t - s0->t)
                                      : 0.0;
      const Eigen::Vector3d p = (1.0 - al) * s0->p + al * s1->p;
      rec.antenna_in_floor = p + s0->q.slerp(al, s1->q) * fix.antenna;
      rec.keyframe = al < 0.5 ? s0->keyframe : s1->keyframe;
      floor = s0->floor;
    } else {
      const Sample* near = nullptr;
      if (s0 && fix.stamp - s0->t <= ns(tu.edge_s)) near = s0;
      if (s1 && s1->t - fix.stamp <= ns(tu.edge_s) &&
          (!near || s1->t - fix.stamp < fix.stamp - s0->t))
        near = s1;
      if (!near) continue;  // off the trajectory
      rec.antenna_in_floor = near->p + near->q * fix.antenna;
      rec.keyframe = near->keyframe;
      floor = near->floor;
    }
    place(rec, floor);
  }
  std::vector<Eigen::Vector2d> res;
  std::vector<bool> used;
  map.georef = fit_georeference(placed, fixes.size() + earlier.fixes.size(), &res, &used, tu);
  for (size_t i = 0; i < placed.size(); ++i) {
    GnssRecord& r = map.floors[where[i].first].gnss[where[i].second];
    r.residual_horizontal_m = map.georef->georeferenced ? res[i].x() : kNaN;
    r.residual_vertical_m = map.georef->georeferenced ? res[i].y() : kNaN;
    r.used = map.georef->georeferenced && used[i];
  }
  for (FloorData& f : map.floors)
    std::stable_sort(f.gnss.begin(), f.gnss.end(), [](const GnssRecord& x, const GnssRecord& y) {
      return x.fix.stamp < y.fix.stamp;
    });
}

}  // namespace strataslam
