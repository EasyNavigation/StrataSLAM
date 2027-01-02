#include "strataslam/place_recognition/wall_match.hpp"

#include <Eigen/Eigenvalues>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <utility>

#include "strataslam/mapping/voxel_grid.hpp"

namespace strataslam {
namespace {

/// Points by cubes of side `cell`: those within `cell` of one are in its cube or the 26 around.
class Cubes {
 public:
  Cubes(const std::vector<Eigen::Vector3f>& points, double cell) : inv_(1.0 / cell) {
    entries_.reserve(points.size());
    for (const auto& p : points)
      if (p.allFinite()) entries_.push_back({key(at(p)), p});
    std::stable_sort(entries_.begin(), entries_.end(),
                     [](const Entry& a, const Entry& b) { return a.key < b.key; });
  }
  /// `visit(q)` for the points of those cubes until it returns false.
  template <typename Visit>
  void around(const Eigen::Vector3f& p, const Visit& visit) const {
    const auto c = at(p);
    for (int64_t dx = -1; dx <= 1; ++dx)
      for (int64_t dy = -1; dy <= 1; ++dy) {
        // Cubes one over the other have consecutive keys.
        const int64_t low = key({c[0] + dx, c[1] + dy, c[2] - 1});
        for (auto it = std::lower_bound(entries_.begin(), entries_.end(), low,
                                        [](const Entry& e, int64_t k) { return e.key < k; });
             it != entries_.end() && it->key <= low + 2; ++it)
          if (!visit(it->p)) return;
      }
  }

 private:
  struct Entry {
    int64_t key;
    Eigen::Vector3f p;
  };
  std::array<int64_t, 3> at(const Eigen::Vector3f& p) const {
    return {static_cast<int64_t>(std::floor(p.x() * inv_)),
            static_cast<int64_t>(std::floor(p.y() * inv_)),
            static_cast<int64_t>(std::floor(p.z() * inv_))};
  }
  static int64_t key(const std::array<int64_t, 3>& c) {
    constexpr int64_t kHalf = 1 << 20;  // 2^21 cubes along each axis
    return ((c[0] + kHalf) << 42) + ((c[1] + kHalf) << 21) + (c[2] + kHalf);
  }
  double inv_;
  std::vector<Entry> entries_;
};

}  // namespace

std::vector<Eigen::Vector3f> wall_points(const std::vector<Eigen::Vector3f>& scan,
                                         const Eigen::Vector3d& up, const WallMatchConfig& config) {
  std::vector<Eigen::Vector3f> near;
  for (const auto& p : scan)
    if (p.allFinite() && p.norm() <= config.max_range) near.push_back(p);
  near = voxel_downsample(near, config.voxel);
  const Cubes cubes(near, config.neighborhood);
  const float reach2 = static_cast<float>(config.neighborhood * config.neighborhood);
  std::vector<Eigen::Vector3f> walls;
  for (const auto& p : near) {
    int n = 0;
    Eigen::Vector3d sum = Eigen::Vector3d::Zero();
    Eigen::Matrix3d squares = Eigen::Matrix3d::Zero();
    cubes.around(p, [&](const Eigen::Vector3f& q) {
      const Eigen::Vector3d d = (q - p).cast<double>();
      if (d.squaredNorm() < reach2) {
        ++n;
        sum += d;
        squares += d * d.transpose();
      }
      return true;
    });
    constexpr int kPlane = 6;
    if (n < kPlane) continue;
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(squares - sum * sum.transpose() / n);
    constexpr double kUpright = 0.5;  // its normal at most 30 deg off the level
    if (std::abs(es.eigenvectors().col(0).dot(up)) < kUpright) walls.push_back(p);
  }
  return walls;
}

namespace {

/// How far a scan saw in each direction from where it stood: the nearest return in the direction's
/// bin and those around it, infinity where there is none.
class View {
 public:
  View(const std::vector<Eigen::Vector3f>& points, double bin_deg)
      : res_(bin_deg * M_PI / 180.0),
        az_(static_cast<int>(std::ceil(2.0 * M_PI / res_))),
        el_(static_cast<int>(std::ceil(M_PI / res_))) {
    nearest_.assign(static_cast<size_t>(az_) * static_cast<size_t>(el_), kNone);
    for (const auto& p : points) {
      const float r = p.norm();
      if (!p.allFinite() || r < 1e-3f) continue;
      const auto [a, e] = bin(p, r);
      float& n = nearest_[index(a, e)];
      n = std::min(n, r);
    }
  }
  /// It saw farther than `p` by `beyond` m or more, in `p`'s direction and all around it.
  bool through(const Eigen::Vector3f& p, double beyond) const {
    const float r = p.norm();
    if (r < 1e-3f) return false;
    const auto [a, e] = bin(p, r);
    if (nearest_[index(a, e)] == kNone) return false;
    for (int da = -1; da <= 1; ++da)
      for (int de = -1; de <= 1; ++de) {
        const int ee = e + de;
        if (ee < 0 || ee >= el_) continue;
        if (nearest_[index((a + da + az_) % az_, ee)] < r + static_cast<float>(beyond))
          return false;
      }
    return true;
  }

 private:
  static constexpr float kNone = std::numeric_limits<float>::infinity();
  std::pair<int, int> bin(const Eigen::Vector3f& p, float r) const {
    const double az = std::atan2(p.y(), p.x()) + M_PI;
    const double el = std::asin(std::clamp(static_cast<double>(p.z() / r), -1.0, 1.0)) + M_PI / 2;
    return {std::min(static_cast<int>(az / res_), az_ - 1),
            std::min(static_cast<int>(el / res_), el_ - 1)};
  }
  size_t index(int a, int e) const {
    return static_cast<size_t>(e) * static_cast<size_t>(az_) + static_cast<size_t>(a);
  }
  double res_;
  int az_, el_;
  std::vector<float> nearest_;
};

}  // namespace

WallMatch match_walls(const std::vector<Eigen::Vector3f>& walls,
                      const Eigen::Isometry3d& T_map_scan, const std::vector<PlacedScan>& map,
                      const WallMatchConfig& config) {
  if (walls.empty() || map.empty()) return {};
  std::vector<Eigen::Vector3f> points;
  for (const auto& m : map) {
    const Eigen::Isometry3f T = m.T.cast<float>();
    for (const auto& p : *m.points) points.push_back(T * p);
  }
  const Cubes cubes(points, config.reach);
  const Eigen::Isometry3f T = T_map_scan.cast<float>();
  const float reach2 = static_cast<float>(config.reach * config.reach);
  std::vector<Eigen::Vector3f> missing;
  for (const auto& w : walls) {
    const Eigen::Vector3f p = T * w;
    bool there = false;
    cubes.around(p, [&](const Eigen::Vector3f& q) {
      there = (q - p).squaredNorm() <= reach2;
      return !there;
    });
    if (!there) missing.push_back(p);
  }
  std::vector<bool> denied(missing.size(), false);
  for (const auto& m : map) {
    if (missing.empty()) break;
    const View view(*m.points, config.bin_deg);
    const Eigen::Isometry3f back = m.T.inverse().cast<float>();
    for (size_t i = 0; i < missing.size(); ++i)
      if (!denied[i]) denied[i] = view.through(back * missing[i], config.beyond);
  }
  const double n = static_cast<double>(walls.size());
  return {static_cast<double>(missing.size()) / n,
          static_cast<double>(std::count(denied.begin(), denied.end(), true)) / n};
}

}  // namespace strataslam
