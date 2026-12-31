#include "strataslam/fusion/floor_stacking.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <unordered_map>
#include <vector>

namespace strataslam {

namespace {

using Pts = std::vector<Eigen::Vector2d>;

/// The points of the band, less those far from all the rest: one point at 10 km made an image of
/// 6 GB, one at 1000 km an exception (re-audit ROB-02). Far is as much again as the span of all but
/// one in a thousand of them on either side, and never less than 10 m.
Pts structure_points(const PointCloud& c, const StackingOptions& o) {
  Pts out;
  for (const auto& p : c.points)
    if (p.allFinite() && p.z() >= o.z_min && p.z() <= o.z_max) out.emplace_back(p.x(), p.y());
  if (out.empty()) return out;
  Eigen::Vector2d lo, hi;
  std::vector<double> v(out.size());
  for (int a = 0; a < 2; ++a) {
    std::transform(out.begin(), out.end(), v.begin(), [a](const auto& p) { return p[a]; });
    const size_t cut = (v.size() + 999) / 1000;  // at least one
    const auto at = [&](size_t i) {
      std::nth_element(v.begin(), v.begin() + static_cast<std::ptrdiff_t>(i), v.end());
      return v[i];
    };
    lo[a] = at(std::min(cut, v.size() - 1));
    hi[a] = at(v.size() - 1 - std::min(cut, v.size() - 1));
    const double beyond = std::max(hi[a] - lo[a], 10.0);
    lo[a] -= beyond;
    hi[a] += beyond;
  }
  out.erase(std::remove_if(out.begin(), out.end(),
                           [&](const auto& p) {
                             return (p.array() < lo.array()).any() ||
                                    (p.array() > hi.array()).any();
                           }),
            out.end());
  return out;
}

int count_cells(const Pts& p, double cell) {
  std::vector<std::pair<int, int>> k;
  k.reserve(p.size());
  for (const auto& q : p)
    k.emplace_back(static_cast<int>(std::floor(q.x() / cell)),
                   static_cast<int>(std::floor(q.y() / cell)));
  std::sort(k.begin(), k.end());
  return static_cast<int>(std::unique(k.begin(), k.end()) - k.begin());
}

struct Raster {
  cv::Mat img;             ///< CV_32F, 1 where occupied
  Eigen::Vector2d origin;  ///< metric position of pixel (0, 0)
  int cells = 0;
};

Raster rasterize(const Pts& pts, double cell, bool dilate) {
  Eigen::Vector2d lo(1e18, 1e18), hi(-1e18, -1e18);
  for (const auto& p : pts) {
    lo = lo.cwiseMin(p);
    hi = hi.cwiseMax(p);
  }
  Raster r;
  r.origin = lo - Eigen::Vector2d(cell, cell);
  const int w = static_cast<int>(std::ceil((hi.x() - lo.x()) / cell)) + 3,
            h = static_cast<int>(std::ceil((hi.y() - lo.y()) / cell)) + 3;
  r.img = cv::Mat::zeros(h, w, CV_32F);
  for (const auto& p : pts) {
    const int u = static_cast<int>((p.x() - r.origin.x()) / cell),
              v = static_cast<int>((p.y() - r.origin.y()) / cell);
    if (u >= 0 && u < w && v >= 0 && v < h) r.img.at<float>(v, u) = 1.f;
  }
  r.cells = cv::countNonZero(r.img);
  if (dilate) cv::dilate(r.img, r.img, cv::Mat::ones(3, 3, CV_8U));
  return r;
}

Eigen::Vector2d rotated(double yaw, const Eigen::Vector2d& q) {
  return Eigen::Vector2d(std::cos(yaw) * q.x() - std::sin(yaw) * q.y(),
                         std::sin(yaw) * q.x() + std::cos(yaw) * q.y());
}

struct Peak {
  double score = -1;
  double yaw = 0;
  Eigen::Vector2d t = Eigen::Vector2d::Zero();
  int slice = -1;  ///< the yaw's response in Search::slices, and the cell of it
  int u = 0, v = 0;
};

/// The response of one yaw: the score of every translation of the search window.
struct Slice {
  double yaw = 0;
  cv::Mat resp;
  int x0 = 0, y0 = 0;  ///< A's cell of the response's (0, 0)
  Eigen::Vector2d b_origin = Eigen::Vector2d::Zero();
};

/// Scores of every candidate (yaw, translation): the fraction of b's (rotated) cells that fall on
/// a's dilated structure. `a_dilated` is the larger structure, `b` the smaller one.
struct Search {
  std::vector<Peak>
      candidates;  ///< best translation of every yaw, plus every local maximum above `floor_score`
  Peak best;
  std::vector<Slice> slices;  ///< in order of yaw
  Eigen::Vector2d a_origin = Eigen::Vector2d::Zero();
  Eigen::Vector2d b_centre = Eigen::Vector2d::Zero();  ///< of b's points, in b's frame
  double cell = 0;
};

Search search(const Pts& a_pts, const Pts& b_pts, double cell, double yaw0, double yaw_window,
              double yaw_step, const Eigen::Vector2d& t0, double radius, double floor_score,
              const std::optional<StackingOptions::Pivot>& pivot = std::nullopt) {
  Search s;
  const Raster A = rasterize(a_pts, cell, true);
  s.a_origin = A.origin;
  s.cell = cell;
  for (const auto& p : b_pts) s.b_centre += p;
  s.b_centre /= static_cast<double>(std::max<size_t>(1, b_pts.size()));
  const int R = static_cast<int>(std::ceil(radius / cell));
  const int n_yaw = static_cast<int>(std::floor(2.0 * yaw_window / yaw_step + 1e-9));
  for (int iy = 0; iy <= n_yaw; ++iy) {
    const double yaw = yaw0 - yaw_window + iy * yaw_step;
    const double c = std::cos(yaw), sn = std::sin(yaw);
    Pts rb;
    rb.reserve(b_pts.size());
    for (const auto& p : b_pts) rb.emplace_back(c * p.x() - sn * p.y(), sn * p.x() + c * p.y());
    const Raster B = rasterize(rb, cell, false);
    // b placed at translation t has its pixel (0,0) at metric B.origin + t; in A's raster that is
    // ((B.origin + t - A.origin) / cell). Search t in a window of +-R cells around t0, turned with
    // b's structure about its centre: b's origin can lie far from it, and a turn about the origin
    // would swing the structure out of the window.
    const Eigen::Vector2d ty = t0 + rotated(yaw0, s.b_centre) - rotated(yaw, s.b_centre);
    const Eigen::Vector2d tl0 = (B.origin + ty - A.origin) / cell;
    const int x0 = static_cast<int>(std::lround(tl0.x())) - R,
              y0 = static_cast<int>(std::lround(tl0.y())) - R;
    const int cw = 2 * R + B.img.cols, ch = 2 * R + B.img.rows;
    cv::Mat crop = cv::Mat::zeros(ch, cw, CV_32F);
    const cv::Rect want(x0, y0, cw, ch), have(0, 0, A.img.cols, A.img.rows);
    const cv::Rect inter = want & have;
    if (inter.area() <= 0) continue;
    const int slice = static_cast<int>(s.slices.size());
    A.img(inter).copyTo(crop(cv::Rect(inter.x - x0, inter.y - y0, inter.width, inter.height)));
    cv::Mat resp;
    cv::matchTemplate(crop, B.img, resp, cv::TM_CCORR);
    // Over the cells of b turned to this yaw: a turned raster occupies a few more cells than b's
    // own, and over those the score of a turned pose would grow with the turn.
    resp /= static_cast<float>(std::max(1, B.cells));
    double mx;
    cv::Point loc;
    cv::minMaxLoc(resp, nullptr, &mx, nullptr, &loc);
    auto to_peak = [&](double score, cv::Point l) {
      Peak p;
      p.score = score;
      p.yaw = yaw;
      p.t = A.origin + Eigen::Vector2d((x0 + l.x) * cell, (y0 + l.y) * cell) - B.origin;
      p.slice = slice;
      p.u = l.x;
      p.v = l.y;
      return p;
    };
    if (mx > s.best.score) s.best = to_peak(mx, loc);
    s.candidates.push_back(to_peak(mx, loc));
    // With a pivot, the best translation of this yaw that keeps it: on the side of a hill whose top
    // it rules out, it is no maximum of its own.
    if (pivot) {
      const Eigen::Vector2d need = pivot->in_a - rotated(yaw, pivot->in_b);
      const Eigen::Vector2d l = (need + B.origin - A.origin) / cell - Eigen::Vector2d(x0, y0);
      const int r = static_cast<int>(std::ceil(pivot->reach / cell));
      float best = -1.f;
      cv::Point at;
      for (int v = std::max(0, static_cast<int>(l.y()) - r);
           v <= std::min(resp.rows - 1, static_cast<int>(l.y()) + r); ++v)
        for (int u = std::max(0, static_cast<int>(l.x()) - r);
             u <= std::min(resp.cols - 1, static_cast<int>(l.x()) + r); ++u)
          if (Eigen::Vector2d(u - l.x(), v - l.y()).norm() * cell <= pivot->reach &&
              resp.at<float>(v, u) > best) {
            best = resp.at<float>(v, u);
            at = cv::Point(u, v);
          }
      if (best >= 0.f) s.candidates.push_back(to_peak(best, at));
    }
    // Other maxima of this yaw: cells that beat all their neighbours within the exclusion radius.
    cv::Mat dil;
    const int k = 2 * static_cast<int>(std::ceil(3.0 / cell)) + 1;
    cv::dilate(resp, dil, cv::Mat::ones(k, k, CV_8U));
    for (int v = 0; v < resp.rows; ++v)
      for (int u = 0; u < resp.cols; ++u)
        if (resp.at<float>(v, u) >= dil.at<float>(v, u) && resp.at<float>(v, u) > floor_score)
          s.candidates.push_back(to_peak(resp.at<float>(v, u), cv::Point(u, v)));
    s.slices.push_back({yaw, resp, x0, y0, B.origin});
  }
  return s;
}

/// Whether two poses stand on one hill: a path joins them over yaw and translation together on
/// which the score never falls below the lower of the two (no valley between them). A step of yaw
/// is taken about the centre of b's structure, which keeps the structure in place: about b's
/// origin, far from it, a step of yaw would swing it metres sideways, a valley that is not there.
bool same_hill(const Search& s, const Peak& x, const Peak& y) {
  if (x.slice < 0 || y.slice < 0) return false;
  const Peak& from = x.score <= y.score ? x : y;
  const Peak& to = x.score <= y.score ? y : x;
  const float level = static_cast<float>(from.score);
  std::vector<cv::Mat> seen;
  seen.reserve(s.slices.size());
  for (const auto& sl : s.slices) seen.push_back(cv::Mat::zeros(sl.resp.size(), CV_8U));
  std::vector<std::array<int, 3>> todo{{from.slice, from.u, from.v}};
  seen[from.slice].at<uchar>(from.v, from.u) = 1;
  while (!todo.empty()) {
    const auto [i, u, v] = todo.back();
    todo.pop_back();
    if (i == to.slice && u == to.u && v == to.v) return true;
    const Slice& here = s.slices[i];
    const Eigen::Vector2d t = s.a_origin +
                              Eigen::Vector2d((here.x0 + u) * s.cell, (here.y0 + v) * s.cell) -
                              here.b_origin;
    for (int j = std::max(0, i - 1); j <= std::min(static_cast<int>(s.slices.size()) - 1, i + 1);
         ++j) {
      const Slice& sl = s.slices[j];
      const Eigen::Vector2d tj = t + rotated(here.yaw, s.b_centre) - rotated(sl.yaw, s.b_centre);
      const Eigen::Vector2d l = (tj + sl.b_origin - s.a_origin) / s.cell;
      const int cu = static_cast<int>(std::lround(l.x())) - sl.x0,
                cv_ = static_cast<int>(std::lround(l.y())) - sl.y0;
      for (int dv = -1; dv <= 1; ++dv)
        for (int du = -1; du <= 1; ++du) {
          const int nu = cu + du, nv = cv_ + dv;
          if (nu < 0 || nv < 0 || nu >= sl.resp.cols || nv >= sl.resp.rows) continue;
          if (seen[j].at<uchar>(nv, nu) || sl.resp.at<float>(nv, nu) < level) continue;
          seen[j].at<uchar>(nv, nu) = 1;
          todo.push_back({j, nu, nv});
        }
    }
  }
  return false;
}

/// How far the translations of `p`'s heading that score as well as it, and join it, spread: the
/// standard deviation (m) along their longest axis. A peak's are the cells around it; two straight
/// walls slide along each other, and their translations score alike for as long as the shorter
/// stretch fits in the longer (audit MAT-04: a corridor's 40 m of them, one taken as the answer).
/// Only the translations `keep` allows count (those a prior allows).
template <class Keep>
double ridge_sd(const Search& s, const Peak& p, Keep keep) {
  if (p.slice < 0) return 0.0;
  constexpr double kAsWell = 0.95;  // of the peak's score
  const Slice& sl = s.slices[static_cast<size_t>(p.slice)];
  const cv::Mat& r = sl.resp;
  const float level = static_cast<float>(kAsWell * p.score);
  cv::Mat seen = cv::Mat::zeros(r.size(), CV_8U);
  std::vector<cv::Point> todo{{p.u, p.v}};
  seen.at<uchar>(p.v, p.u) = 1;
  double n = 0;
  Eigen::Vector2d sum = Eigen::Vector2d::Zero();
  Eigen::Matrix2d sq = Eigen::Matrix2d::Zero();
  while (!todo.empty()) {
    const cv::Point q = todo.back();
    todo.pop_back();
    const Eigen::Vector2d x =
        s.a_origin + Eigen::Vector2d((sl.x0 + q.x) * s.cell, (sl.y0 + q.y) * s.cell) - sl.b_origin;
    if (keep(x)) {
      n += 1;
      sum += x;
      sq += x * x.transpose();
    }
    for (int dv = -1; dv <= 1; ++dv)
      for (int du = -1; du <= 1; ++du) {
        const int u = q.x + du, v = q.y + dv;
        if (u < 0 || v < 0 || u >= r.cols || v >= r.rows) continue;
        if (seen.at<uchar>(v, u) || r.at<float>(v, u) < level) continue;
        seen.at<uchar>(v, u) = 1;
        todo.push_back({u, v});
      }
  }
  if (n < 2) return 0.0;
  const Eigen::Vector2d mean = sum / n;
  const Eigen::Matrix2d cov = sq / n - mean * mean.transpose();
  return std::sqrt(
      std::max(0.0, Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d>(cov).eigenvalues()(1)));
}

}  // namespace

std::optional<StackingMatch> match_floor_structure(const PointCloud& a_cloud,
                                                   const PointCloud& b_cloud, const Pose4& initial,
                                                   const StackingOptions& o, std::string* why) {
  const auto fail = [&](const std::string& m) -> std::optional<StackingMatch> {
    if (why) *why = m;
    return std::nullopt;
  };
  Pts a = structure_points(a_cloud, o), b = structure_points(b_cloud, o);
  const int ca = count_cells(a, o.cell), cb = count_cells(b, o.cell);
  if (ca < o.min_cells || cb < o.min_cells)
    return fail("too little structure (" + std::to_string(ca) + " and " + std::to_string(cb) +
                " cells)");
  // The smaller structure is the template: its fraction on the larger one is the score.
  if (cb > ca) {
    std::string w;
    StackingOptions swapped = o;
    if (o.pivot) std::swap(swapped.pivot->in_a, swapped.pivot->in_b);
    auto r = match_floor_structure(b_cloud, a_cloud, initial.inverse(), swapped, &w);
    if (!r) return fail(w);
    StackingMatch m = *r;
    m.a_to_b = r->a_to_b.inverse();
    std::swap(m.cells_a, m.cells_b);
    // Seen from the other floor, the yaw's error is one of position too, by as much as the two are
    // apart (re-audit MAT-16).
    const Eigen::Matrix4d Ad = r->a_to_b.AdjointMap();
    m.covariance = Ad * r->covariance * Ad.transpose();
    return m;
  }
  const double yaw0 = initial.theta();
  const Eigen::Vector2d t0(initial.translation().x(), initial.translation().y());
  const double window = o.yaw_window_deg * M_PI / 180.0, step = o.yaw_step_deg * M_PI / 180.0;
  Search coarse = search(a, b, o.cell, yaw0, window, step, t0, o.search_radius, 0.0, o.pivot);
  if (coarse.best.score < o.min_score)
    return fail("the structures do not overlap enough (best score " +
                std::to_string(coarse.best.score) + ")");
  // A pose that does not keep the pivot would have the body jump: it never competes.
  const auto keeps_pivot = [&](const Peak& c) {
    return (rotated(c.yaw, o.pivot->in_b) + c.t - o.pivot->in_a).norm() <= o.pivot->reach + o.cell;
  };
  // Best score at a distinct pose (another place or another heading). With a prior on the initial
  // pose, the pose chosen is the best the prior allows when it scores nearly as well as any (a long
  // straight corridor matches itself slid along it, by as much at every column), and only the poses
  // the prior allows compete with it (ADR-0088). A pose outside that scores clearly better is the
  // structure's answer, judged against every other as without a prior.
  const bool has_prior = (o.prior_xy_sigma && o.prior_yaw_sigma) || o.pivot;
  const auto within_prior = [&](const Peak& c) {
    if (!has_prior) return true;
    if (o.pivot) return keeps_pivot(c);
    const double r = std::max(o.prior_min_xy, o.prior_sigmas * *o.prior_xy_sigma);
    const double y =
        std::max(o.prior_min_yaw_deg * M_PI / 180.0, o.prior_sigmas * *o.prior_yaw_sigma);
    return (c.t - t0).norm() <= r && std::abs(Pose4::WrapAngle(c.yaw - yaw0)) <= y;
  };
  Peak best = coarse.best;
  bool prior_decides = false;
  if (has_prior) {
    Peak inside;
    for (const auto& c : coarse.candidates)
      if (within_prior(c) && c.score > inside.score) inside = c;
    if (o.pivot) {
      if (inside.score < o.min_score)
        return fail("no pose that keeps the blind point fits the structures (best score " +
                    std::to_string(std::max(0.0, inside.score)) + ")");
      best = inside;
      prior_decides = true;
    } else if (inside.score >= o.min_score && o.peak_ratio * inside.score >= coarse.best.score) {
      best = inside;
      prior_decides = true;
    }
  }
  // A pose competes only from a hill of its own: one joined to the best pose without a valley is
  // the side of its peak, however far a yaw step moved it (a pose too low to make the answer
  // ambiguous is not followed).
  const auto near = [&](const Peak& x, const Peak& y) {
    const double dyaw = std::abs(Pose4::WrapAngle(x.yaw - y.yaw)) * 180.0 / M_PI;
    return (x.t - y.t).norm() <= o.exclusion_m && dyaw <= o.exclusion_deg;
  };
  std::vector<const Peak*> order;
  order.reserve(coarse.candidates.size());
  for (const auto& c : coarse.candidates) order.push_back(&c);
  std::sort(order.begin(), order.end(),
            [](const Peak* x, const Peak* y) { return x->score > y->score; });
  double runner = 0, ruled_out = 0;
  for (const Peak* c : order) {
    const bool allowed = !prior_decides || within_prior(*c);
    if ((allowed ? runner : ruled_out) >= c->score) continue;  // a higher one is already found
    if (near(*c, best)) continue;
    if (o.peak_ratio * c->score > best.score && same_hill(coarse, *c, best)) continue;
    (allowed ? runner : ruled_out) = c->score;
    if (runner > 0 && (!prior_decides || ruled_out > 0)) break;
  }
  bool ambiguous = runner > 0 && best.score < o.peak_ratio * runner;
  if (ambiguous && !o.allow_ambiguous)
    return fail("ambiguous: best score " + std::to_string(best.score) + " against " +
                std::to_string(runner) + " at another pose");
  // A ridge rather than a peak: the structure scores as well slid farther than exclusion_m (a
  // uniform ridge of length L spreads L / sqrt(12)), along a direction it does not observe.
  const double ridge = std::sqrt(12.0) * ridge_sd(coarse, best, [&](const Eigen::Vector2d& t) {
                         Peak c = best;
                         c.t = t;
                         return !prior_decides || within_prior(c);
                       });
  if (ridge > o.exclusion_m) {
    ambiguous = true;
    if (!o.allow_ambiguous)
      return fail("ambiguous: the structure fits as well slid " + std::to_string(ridge) +
                  " m along itself");
  }
  // Refinement on a finer raster around the coarse optimum.
  const double fine = o.cell * 0.5;
  Search refined =
      search(a, b, fine, best.yaw, 1.5 * step, 0.25 * step, best.t, 1.5 * o.cell + 0.5, 0.0);
  const Peak& p = refined.best.score >= 0 ? refined.best : best;
  StackingMatch m;
  m.a_to_b = Pose4(p.yaw, Eigen::Vector3d(p.t.x(), p.t.y(), initial.translation().z()));
  m.score = best.score;
  m.runner_up = runner;
  m.ruled_out = ruled_out;
  m.ambiguous = ambiguous;
  m.cells_a = ca;
  m.cells_b = cb;
  const double sxy = std::max(0.25, o.cell), syaw = 0.75 * M_PI / 180.0;
  m.covariance = Eigen::Vector4d(syaw * syaw, sxy * sxy, sxy * sxy, 1e4).asDiagonal();
  return m;
}

std::optional<WallDirection> wall_direction(const PointCloud& cloud, const StackingOptions& o) {
  constexpr double kCell = 0.1, kReach = 0.5;     // m
  constexpr double kLong = 0.03, kThin = 0.06;    // m^2 along it; of that, across
  constexpr size_t kNear = 6, kEnough = 100;      // cells of a stretch; stretches
  constexpr size_t kMost = 30000;                 // cells whose stretch is looked at
  constexpr int kBins = 900;                      // of 0.1 deg
  constexpr double kPerBin = 0.5 * M_PI / kBins;  // rad
  constexpr double kWithin = 3.0 * M_PI / 180.0;  // rad
  constexpr double kQuarter = 0.5 * M_PI;
  // One point a cell, their mean: a wall's direction, not how many times it was seen.
  struct Cell {
    Eigen::Vector2d sum = Eigen::Vector2d::Zero();
    double n = 0;
  };
  const auto key = [](int64_t u, int64_t v) {  // unsigned: shifting a negative number is undefined
    return (static_cast<uint64_t>(u) << 32) ^ (static_cast<uint64_t>(v) & 0xffffffffULL);
  };
  std::unordered_map<uint64_t, size_t> index;
  std::vector<Cell> cells;
  for (const auto& p : structure_points(cloud, o)) {
    const auto u = static_cast<int64_t>(std::floor(p.x() / kCell)),
               v = static_cast<int64_t>(std::floor(p.y() / kCell));
    const auto [it, added] = index.try_emplace(key(u, v), cells.size());
    if (added) cells.emplace_back();
    cells[it->second].sum += p;
    cells[it->second].n += 1;
  }
  std::vector<double> angles;  // of the straight stretches about the cells, modulo a quarter turn
  const size_t step = cells.size() / kMost + 1;
  const int reach = static_cast<int>(std::lround(kReach / kCell));
  for (size_t i = 0; i < cells.size(); i += step) {
    const Eigen::Vector2d at = cells[i].sum / cells[i].n;
    const auto u = static_cast<int64_t>(std::floor(at.x() / kCell)),
               v = static_cast<int64_t>(std::floor(at.y() / kCell));
    size_t n = 0;
    Eigen::Vector2d sum = Eigen::Vector2d::Zero();
    Eigen::Matrix2d sq = Eigen::Matrix2d::Zero();
    for (int dv = -reach; dv <= reach; ++dv)
      for (int du = -reach; du <= reach; ++du) {
        const auto it = index.find(key(u + du, v + dv));
        if (it == index.end()) continue;
        const Eigen::Vector2d d = cells[it->second].sum / cells[it->second].n - at;
        if (d.norm() > kReach) continue;
        ++n;
        sum += d;
        sq += d * d.transpose();
      }
    if (n < kNear) continue;
    const Eigen::Vector2d mean = sum / static_cast<double>(n);
    const Eigen::Matrix2d cov = sq / static_cast<double>(n) - mean * mean.transpose();
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> es(cov);
    if (es.eigenvalues()(1) < kLong || es.eigenvalues()(0) > kThin * es.eigenvalues()(1)) continue;
    const Eigen::Vector2d along = es.eigenvectors().col(1);
    const double a = std::fmod(std::atan2(along.y(), along.x()) + 2.0 * kQuarter, kQuarter);
    angles.push_back(a);
  }
  if (angles.size() < kEnough) return std::nullopt;
  const auto off = [&](double a, double from) { return std::remainder(a - from, kQuarter); };
  std::array<double, kBins> hist{};
  for (const double a : angles) hist[std::min(kBins - 1, static_cast<int>(a / kPerBin))] += 1;
  int top = 0;
  double most = -1;
  for (int i = 0; i < kBins; ++i) {
    double w = 0;
    for (int d = -30; d <= 30; ++d)  // a degree of blur
      w += hist[(i + d + kBins) % kBins] * std::exp(-0.005 * d * d);
    if (w > most) {
      most = w;
      top = i;
    }
  }
  WallDirection w;
  w.yaw = (top + 0.5) * kPerBin;
  std::vector<double> close;
  for (const double a : angles)
    if (std::abs(off(a, w.yaw)) < kWithin) close.push_back(off(a, w.yaw));
  const auto mid = close.begin() + static_cast<std::ptrdiff_t>(close.size() / 2);
  std::nth_element(close.begin(), mid, close.end());
  if (!close.empty()) w.yaw = std::fmod(w.yaw + *mid + kQuarter, kQuarter);
  const auto share = [&](double about) {
    return static_cast<double>(
               std::count_if(angles.begin(), angles.end(),
                             [&](double a) { return std::abs(off(a, about)) < kWithin; })) /
           static_cast<double>(angles.size());
  };
  w.share = share(w.yaw);
  for (int d = 8; d <= 82; d += 2)
    w.elsewhere = std::max(w.elsewhere, share(w.yaw + d * M_PI / 180));
  return w;
}

double heading_score(const PointCloud& a_cloud, const PointCloud& b_cloud, const Pose4& a_to_b,
                     const StackingOptions& o) {
  const Pts a = structure_points(a_cloud, o), b = structure_points(b_cloud, o);
  const int ca = count_cells(a, o.cell), cb = count_cells(b, o.cell);
  if (ca < o.min_cells || cb < o.min_cells) return 0.0;
  const Pose4 pose = cb > ca ? a_to_b.inverse() : a_to_b;
  const double step = o.yaw_step_deg * M_PI / 180.0;
  const Search s = search(cb > ca ? b : a, cb > ca ? a : b, o.cell, pose.theta(), step, step,
                          pose.translation().head<2>(), o.search_radius, 1.0);
  return std::max(0.0, s.best.score);
}

void WallTurn::widen(Eigen::Matrix4d& covariance, double travelled) const {
  constexpr double kSigma = 1.5 * M_PI / 180.0;  // of the direction between two floors' walls
  covariance.row(0).setZero();
  covariance.col(0).setZero();
  covariance(0, 0) = kSigma * kSigma;
  const double moved = std::abs(turn) * travelled;
  covariance(1, 1) += moved * moved;
  covariance(2, 2) += moved * moved;
}

Pose4 turned_about(const Pose4& a_to_b, double turn, const Eigen::Vector3d& body_in_b) {
  const Pose4 turned(a_to_b.theta() + turn, Eigen::Vector3d::Zero());
  return Pose4(turned.theta(), a_to_b.act(body_in_b) - turned.act(body_in_b));
}

std::optional<WallTurn> turn_to_walls(const PointCloud& a, const std::optional<WallDirection>& wa,
                                      const PointCloud& b, const std::optional<WallDirection>& wb,
                                      const Pose4& a_to_b, const Eigen::Vector3d& body_in_b,
                                      const StackingOptions& o) {
  constexpr double kDeg = M_PI / 180.0;
  constexpr double kOff = 3.0 * kDeg;  // floors well placed are within some 2 deg
  constexpr double kBetter = 1.1;      // the score at the walls' heading over the transition's
  if (!wa || !wb || !wa->clear() || !wb->clear()) return std::nullopt;
  WallTurn w;
  w.turn = std::remainder(wa->yaw - wb->yaw - a_to_b.theta(), 0.5 * M_PI);
  if (std::abs(w.turn) <= kOff || std::abs(w.turn) > o.yaw_window_deg * kDeg) return std::nullopt;
  w.before = heading_score(a, b, a_to_b, o);
  w.after = heading_score(a, b, turned_about(a_to_b, w.turn, body_in_b), o);
  if (w.after < o.min_score || w.after < kBetter * w.before) return std::nullopt;
  return w;
}

}  // namespace strataslam
