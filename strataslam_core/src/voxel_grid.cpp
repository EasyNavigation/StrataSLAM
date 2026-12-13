#include "strataslam/mapping/voxel_grid.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace strataslam {

namespace {

uint64_t voxel_key(const Eigen::Vector3f& p, double inv) {
  const int64_t ix = static_cast<int64_t>(std::floor(p.x() * inv)) + (1 << 20);
  const int64_t iy = static_cast<int64_t>(std::floor(p.y() * inv)) + (1 << 20);
  const int64_t iz = static_cast<int64_t>(std::floor(p.z() * inv)) + (1 << 20);
  return (static_cast<uint64_t>(ix) & 0x1fffff) | ((static_cast<uint64_t>(iy) & 0x1fffff) << 21) |
         ((static_cast<uint64_t>(iz) & 0x1fffff) << 42);
}

}  // namespace

namespace {
uint64_t mix(uint64_t k) {  // splitmix64's finalizer: the keys' bits spread over the table
  k ^= k >> 30;
  k *= 0xbf58476d1ce4e5b9ULL;
  k ^= k >> 27;
  k *= 0x94d049bb133111ebULL;
  return k ^ (k >> 31);
}
}  // namespace

void VoxelAccumulator::reserve(size_t n) {
  size_t want = 16;
  while (want < 2 * n) want *= 2;
  if (want <= slots_.size()) return;
  slots_.assign(want, 0);
  const size_t mask = want - 1;
  for (size_t i = 0; i < cells_.size(); ++i) {
    size_t h = mix(cells_[i].key) & mask;
    while (slots_[h] != 0) h = (h + 1) & mask;
    slots_[h] = static_cast<uint32_t>(i + 1);
  }
}

void VoxelAccumulator::grow() { reserve(std::max<size_t>(8, slots_.size())); }

void VoxelAccumulator::add(const Eigen::Vector3f& p, const std::array<uint8_t, 3>& color) {
  if (2 * (cells_.size() + 1) > slots_.size()) grow();  // at most half full
  const uint64_t key = voxel_key(p, inv_);
  const size_t mask = slots_.size() - 1;
  size_t h = mix(key) & mask;
  while (slots_[h] != 0 && cells_[slots_[h] - 1].key != key) h = (h + 1) & mask;
  if (slots_[h] == 0) {
    cells_.push_back({key, Eigen::Vector3d::Zero(), {0, 0, 0}, 0});
    slots_[h] = static_cast<uint32_t>(cells_.size());
  }
  Cell& c = cells_[slots_[h] - 1];
  c.sum += p.cast<double>();
  for (int k = 0; k < 3; ++k) c.col[k] += color[k];
  ++c.n;
}

void VoxelAccumulator::add(const std::vector<Eigen::Vector3f>& points, const Eigen::Matrix4d& T,
                           const std::vector<std::array<uint8_t, 3>>& colors,
                           const std::array<uint8_t, 3>& fill) {
  const Eigen::Matrix3d R = T.block<3, 3>(0, 0);
  const Eigen::Vector3d t = T.block<3, 1>(0, 3);
  const bool own = colors.size() == points.size();
  for (size_t i = 0; i < points.size(); ++i)
    add((R * points[i].cast<double>() + t).cast<float>(), own ? colors[i] : fill);
}

std::vector<Eigen::Vector3f> VoxelAccumulator::points() const {
  std::vector<Eigen::Vector3f> out(cells_.size());
  for (size_t i = 0; i < cells_.size(); ++i)
    out[i] = (cells_[i].sum / static_cast<double>(cells_[i].n)).cast<float>();
  return out;
}

PointCloud VoxelAccumulator::colored() const {
  PointCloud out;
  out.points = points();
  out.colors.resize(cells_.size());
  for (size_t i = 0; i < cells_.size(); ++i) {
    const Cell& c = cells_[i];
    const double n = static_cast<double>(c.n);
    out.colors[i] = {static_cast<uint8_t>(std::lround(static_cast<double>(c.col[0]) / n)),
                     static_cast<uint8_t>(std::lround(static_cast<double>(c.col[1]) / n)),
                     static_cast<uint8_t>(std::lround(static_cast<double>(c.col[2]) / n))};
  }
  return out;
}

std::vector<Eigen::Vector3f> voxel_downsample(const std::vector<Eigen::Vector3f>& points,
                                              double voxel_size) {
  VoxelAccumulator acc(voxel_size);
  acc.reserve(points.size());
  for (const auto& p : points) acc.add(p, {0, 0, 0});
  return acc.points();
}

PointCloud voxel_downsample_colored(const std::vector<Eigen::Vector3f>& points,
                                    const std::vector<std::array<uint8_t, 3>>& colors,
                                    double voxel_size) {
  VoxelAccumulator acc(voxel_size);
  acc.reserve(points.size());
  for (size_t i = 0; i < points.size(); ++i) acc.add(points[i], colors[i]);
  return acc.colored();
}

std::vector<Eigen::Vector3f> transform_points(const std::vector<Eigen::Vector3f>& points,
                                              const Eigen::Matrix4d& T) {
  std::vector<Eigen::Vector3f> out(points.size());
  const Eigen::Matrix3d R = T.block<3, 3>(0, 0);
  const Eigen::Vector3d t = T.block<3, 1>(0, 3);
  for (size_t i = 0; i < points.size(); ++i)
    out[i] = (R * points[i].cast<double>() + t).cast<float>();
  return out;
}

}  // namespace strataslam
