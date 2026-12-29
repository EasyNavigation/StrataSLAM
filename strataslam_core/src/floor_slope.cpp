#include "strataslam/floors/floor_slope.hpp"

#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>
#include <algorithm>
#include <array>
#include <cmath>
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-parameter"
#pragma GCC diagnostic ignored "-Wsign-compare"
#include <small_gicp/ann/kdtree.hpp>
#include <small_gicp/points/point_cloud.hpp>
#pragma GCC diagnostic pop

namespace strataslam {
namespace {
constexpr size_t kViews = 5;         // keyframes seen together: one alone is too sparse for normals
constexpr double kRange = 15.0;      // m around the sensor
constexpr double kFloorRange = 8.0;  // m, in plan
constexpr double kWallsRun = 4.0;    // m of the way whose walls tell the vertical
constexpr int kNeighbors = 14;
constexpr double kWallScale = 0.02;  // rad, a wall's normal off its own
// Of the upright normals in sight, those that agree on the vertical when they are a building's
// walls: 45 to 64 % on a recorded walk, 26 to 41 % on a street (hedges, cars, trees).
constexpr double kPlumbShare = 0.45;
constexpr double kOtherWay = 0.05;    // of the walls one way, those that must stand the other
constexpr double kFloorScale = 0.03;  // m

/// Tukey-like weight of a residual, in units of its scale.
double weight(double r) { return 1.0 / ((1.0 + r * r) * (1.0 + r * r)); }
}  // namespace

/// The flat patches around the last view's points, by their neighbours in all the views: a patch is
/// taken once, and stays while its view does. Of the first views, too sparse on their own, they are
/// taken again until there are enough.
void FloorSlope::take_patches(const Eigen::Vector3d& o) {
  const bool again = views_.size() < kViews;
  std::vector<Eigen::Vector4d> pts;
  std::vector<View*> of;  // the view of each point whose patch is taken, the last ones
  for (auto& v : views_) {
    const bool take = again || &v == &views_.back();
    if (take) v.patches.clear();
    for (const auto& p : v.points)
      if ((p - o).norm() < kRange) {
        pts.emplace_back(p.x() - o.x(), p.y() - o.y(), p.z() - o.z(), 1);
        if (take) of.push_back(&v);
      }
  }
  if (pts.size() < 300) return;
  const small_gicp::PointCloud pc(pts);
  const small_gicp::UnsafeKdTree<small_gicp::PointCloud> tree(pc);
  std::array<size_t, kNeighbors> id;
  std::array<double, kNeighbors> d2;
  Eigen::Matrix<double, 3, kNeighbors> q;
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es;
  for (size_t k = 0, i = pts.size() - of.size(); i < pts.size(); ++i, ++k) {
    if (tree.knn_search<kNeighbors>(pts[i], id.data(), d2.data()) < kNeighbors ||
        d2.back() > 1.2 * 1.2)
      continue;
    for (int j = 0; j < kNeighbors; ++j) q.col(j) = pts[id[static_cast<size_t>(j)]].head<3>();
    q.colwise() -= q.rowwise().mean().eval();
    es.computeDirect(q.lazyProduct(q.transpose()) / static_cast<double>(kNeighbors));
    const Eigen::Vector3d& l = es.eigenvalues();
    // A flat patch: thin, and spread both ways (a ring's points alone lie on a line).
    if (l(0) > 0.02 * l(1) || l(1) < 0.05 * l(2) || l(0) > 0.03 * 0.03) continue;
    of[k]->patches.push_back({pts[i].head<3>() + o, es.eigenvectors().col(0)});
  }
}

void FloorSlope::add(const gtsam::Pose3& T, const std::vector<Eigen::Vector3f>& cloud) {
  floor_.reset();
  views_.emplace_back();
  for (const auto& p : cloud)
    views_.back().points.push_back(T.transformFrom(p.cast<double>().eval()));
  if (views_.size() > kViews) views_.pop_front();
  const Eigen::Vector3d& o = T.translation();
  take_patches(o);
  std::vector<Eigen::Vector3d> walls, floor;
  for (const auto& v : views_)
    for (const auto& [at, normal] : v.patches) {
      const Eigen::Vector3d p = at - o;
      if (p.norm() >= kRange) continue;
      if (std::abs(normal.z()) < 0.15)
        walls.push_back(normal);
      else if (std::abs(normal.z()) > 0.975 && p.z() < -0.3 && p.z() > -2.6 &&
               p.head<2>().norm() < kFloorRange)
        floor.push_back(p);
    }

  // The vertical (lean.x, lean.y, 1) square to the walls' normals, outliers let go.
  if (walls.size() >= 60) {
    Walls w{o.head<2>(), Eigen::Matrix2d::Zero(), Eigen::Vector2d::Zero(), Eigen::Matrix2d::Zero(),
            Eigen::Matrix2d::Zero()};
    Eigen::Vector2d lean = Eigen::Vector2d::Zero();
    for (int it = 0; it < 12; ++it) {
      w.A.setZero();
      w.b.setZero();
      for (const auto& n : walls) {
        const double g = weight((n.z() + n.head<2>().dot(lean)) / kWallScale);
        w.A += g * n.head<2>() * n.head<2>().transpose();
        w.b -= g * n.z() * n.head<2>();
      }
      lean = (w.A + 1e-3 * Eigen::Matrix2d::Identity()).ldlt().solve(w.b);
    }
    for (const auto& n : walls) {
      const Eigen::Matrix2d N = n.head<2>() * n.head<2>().transpose();
      w.seen += N;
      if (std::abs(n.z() + n.head<2>().dot(lean)) < kWallScale) w.agree += N;
    }
    walls_.push_back(w);
  }
  while (!walls_.empty() && (walls_.front().at - o.head<2>()).norm() > kWallsRun)
    walls_.pop_front();

  // The floor's plane: the layer the most points under the sensor lie on.
  if (floor.size() < 40) return;
  std::vector<double> z;
  z.reserve(floor.size());
  for (const auto& p : floor) z.push_back(p.z());
  std::nth_element(z.begin(), z.begin() + static_cast<std::ptrdiff_t>(z.size() / 2), z.end());
  const double mid = z[z.size() / 2];
  Eigen::Vector3d s(0, 0, mid);
  for (int it = 0; it < 10; ++it) {
    Eigen::Matrix3d A = 1e-6 * Eigen::Matrix3d::Identity();
    Eigen::Vector3d b = Eigen::Vector3d::Zero();
    int n = 0;
    for (const auto& p : floor) {
      if (std::abs(p.z() - mid) > 0.35) continue;
      const Eigen::Vector3d x(p.x(), p.y(), 1);
      const double g = it == 0 ? 1.0 : weight((p.z() - x.dot(s)) / kFloorScale);
      A += g * x * x.transpose();
      b += g * p.z() * x;
      ++n;
    }
    if (n < 40) return;
    s = A.ldlt().solve(b);
  }
  floor_ = s.head<2>();
}

std::optional<double> FloorSlope::along(const Eigen::Vector2d& way) const {
  if (!floor_ || walls_.empty()) return std::nullopt;
  Eigen::Matrix2d A = 1e-3 * Eigen::Matrix2d::Identity();
  Eigen::Vector2d b = Eigen::Vector2d::Zero();
  for (const auto& w : walls_) A += w.A, b += w.b;
  // Neighbouring normals share their points: some 20 of them tell as much as one.
  const Eigen::LDLT<Eigen::Matrix2d> ldlt(A);
  const double sigma = kWallScale * std::sqrt(20.0 * way.dot(ldlt.solve(way)));
  if (sigma > 0.02) return std::nullopt;
  return (*floor_ + ldlt.solve(b)).dot(way);
}

std::optional<Eigen::Vector3d> FloorSlope::up() const {
  Eigen::Matrix2d A = 1e-3 * Eigen::Matrix2d::Identity();
  Eigen::Vector2d b = Eigen::Vector2d::Zero();
  Eigen::Matrix2d agree = Eigen::Matrix2d::Zero(), seen = Eigen::Matrix2d::Zero();
  for (const auto& w : walls_) A += w.A, b += w.b, agree += w.agree, seen += w.seen;
  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> es(A);
  if (!floor_ || kWallScale * std::sqrt(20.0 / es.eigenvalues()(0)) > 0.02) return std::nullopt;
  // Each way: a corridor's side walls agree, and a few odd corners spoke for the way along it.
  if (es.eigenvalues()(0) < kOtherWay * es.eigenvalues()(1)) return std::nullopt;
  for (int k = 0; k < 2; ++k) {
    const Eigen::Vector2d v = es.eigenvectors().col(k);
    if (v.dot(agree * v) < kPlumbShare * v.dot(seen * v)) return std::nullopt;
  }
  const Eigen::Vector2d lean = A.ldlt().solve(b);
  return Eigen::Vector3d(lean.x(), lean.y(), 1.0).normalized();
}

void FloorSlope::moved(const gtsam::Pose3& M) {
  for (auto& v : views_) {
    for (auto& p : v.points) p = M.transformFrom(p);
    for (auto& f : v.patches) f = {M.transformFrom(f.at), M.rotation().rotate(f.normal)};
  }
  // A wall's normal n turned a little: n.z + n.xy . lean is zero for the lean turned as well.
  const Eigen::Vector3d z = M.rotation().matrix() * Eigen::Vector3d::UnitZ();
  const Eigen::Vector2d turned = z.head<2>() / z.z();
  for (auto& w : walls_) w.b += w.A * turned;
  if (floor_) *floor_ -= turned;
}

}  // namespace strataslam
