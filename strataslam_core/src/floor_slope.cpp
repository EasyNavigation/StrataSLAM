#include "strataslam/floors/floor_slope.hpp"

#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>
#include <algorithm>
#include <cmath>
#include <memory>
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
constexpr double kWallScale = 0.02;   // rad, a wall's normal off its own
constexpr double kFloorScale = 0.03;  // m

/// Tukey-like weight of a residual, in units of its scale.
double weight(double r) { return 1.0 / ((1.0 + r * r) * (1.0 + r * r)); }
}  // namespace

void FloorSlope::add(const gtsam::Pose3& T, const std::vector<Eigen::Vector3f>& cloud) {
  floor_.reset();
  views_.emplace_back();
  for (const auto& p : cloud) views_.back().emplace_back(T.transformFrom(p.cast<double>().eval()));
  if (views_.size() > kViews) views_.pop_front();
  const Eigen::Vector3d& o = T.translation();
  std::vector<Eigen::Vector4d> pts;
  for (const auto& w : views_)
    for (const auto& p : w)
      if ((p - o).norm() < kRange) pts.emplace_back(p.x() - o.x(), p.y() - o.y(), p.z() - o.z(), 1);
  if (pts.size() < 300) return;
  const auto pc = std::make_shared<small_gicp::PointCloud>(pts);
  const small_gicp::KdTree<small_gicp::PointCloud> tree(pc);

  std::vector<Eigen::Vector3d> walls, floor;
  std::vector<size_t> id(kNeighbors);
  std::vector<double> d2(kNeighbors);
  for (const auto& p : pts) {
    const size_t n = tree.knn_search(p, kNeighbors, id.data(), d2.data());
    if (n < kNeighbors || d2[n - 1] > 1.2 * 1.2) continue;
    Eigen::Vector3d m = Eigen::Vector3d::Zero();
    for (size_t k = 0; k < n; ++k) m += pts[id[k]].head<3>();
    m /= static_cast<double>(n);
    Eigen::Matrix3d C = Eigen::Matrix3d::Zero();
    for (size_t k = 0; k < n; ++k) {
      const Eigen::Vector3d q = pts[id[k]].head<3>() - m;
      C += q * q.transpose() / static_cast<double>(n);
    }
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(C);
    const Eigen::Vector3d& l = es.eigenvalues();
    // A flat patch: thin, and spread both ways (a ring's points alone lie on a line).
    if (l(0) > 0.02 * l(1) || l(1) < 0.05 * l(2) || l(0) > 0.03 * 0.03) continue;
    const Eigen::Vector3d nrm = es.eigenvectors().col(0);
    if (std::abs(nrm.z()) < 0.15)
      walls.push_back(nrm);
    else if (std::abs(nrm.z()) > 0.975 && p.z() < -0.3 && p.z() > -2.6 &&
             p.head<2>().norm() < kFloorRange)
      floor.push_back(p.head<3>());
  }

  // The vertical (lean.x, lean.y, 1) square to the walls' normals, outliers let go.
  if (walls.size() >= 60) {
    Walls w{o.head<2>(), Eigen::Matrix2d::Zero(), Eigen::Vector2d::Zero()};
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

}  // namespace strataslam
