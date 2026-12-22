#include "strataslam/mapping/voxel_grid.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>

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

size_t VoxelAccumulator::cell(const Eigen::Vector3f& p) {
  if (2 * (cells_.size() + 1) > slots_.size()) grow();  // at most half full
  const uint64_t key = voxel_key(p, inv_);
  const size_t mask = slots_.size() - 1;
  size_t h = mix(key) & mask;
  while (slots_[h] != 0 && cells_[slots_[h] - 1].key != key) h = (h + 1) & mask;
  if (slots_[h] == 0) {
    cells_.push_back({key,
                      Eigen::Vector3d::Zero(),
                      {0, 0, 0},
                      0,
                      0,
                      std::numeric_limits<float>::infinity(),
                      0.0f,
                      0,
                      0});
    slots_[h] = static_cast<uint32_t>(cells_.size());
  }
  return slots_[h] - 1;
}

void VoxelAccumulator::add(const Eigen::Vector3f& p, const std::array<uint8_t, 3>& color) {
  Cell& c = cells_[cell(p)];
  c.sum += p.cast<double>();
  for (int k = 0; k < 3; ++k) c.col[k] += color[k];
  ++c.n;
}

void VoxelAccumulator::add(const Eigen::Vector3f& p, const std::array<uint8_t, 3>& color,
                           float intensity) {
  intensity_ = true;
  Cell& c = cells_[cell(p)];
  c.sum += p.cast<double>();
  for (int k = 0; k < 3; ++k) c.col[k] += color[k];
  ++c.n;
  if (c.intensity_n < std::numeric_limits<uint16_t>::max()) {
    c.intensity_sum += intensity;
    ++c.intensity_n;
  }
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

void VoxelAccumulator::add(const std::vector<Eigen::Vector3f>& points, const Eigen::Matrix4d& T,
                           const std::vector<std::array<uint8_t, 3>>& colors,
                           const std::array<uint8_t, 3>& fill, const Source& from) {
  sourced_ = true;
  const Eigen::Matrix3d R = T.block<3, 3>(0, 0);
  const Eigen::Vector3d t = T.block<3, 1>(0, 3);
  const bool own = colors.size() == points.size();
  const bool lit = from.intensity && from.intensity->size() == points.size();
  intensity_ = intensity_ || lit;
  touched_.clear();
  touched_.reserve(points.size());
  for (size_t i = 0; i < points.size(); ++i) {
    const Eigen::Vector3f p = (R * points[i].cast<double>() + t).cast<float>();
    const size_t at = cell(p);
    touched_.push_back(static_cast<uint32_t>(at));
    Cell& c = cells_[at];
    c.sum += p.cast<double>();
    const auto& color = own ? colors[i] : fill;
    for (int k = 0; k < 3; ++k) c.col[k] += color[k];
    ++c.n;
    if (lit && c.intensity_n < std::numeric_limits<uint16_t>::max()) {
      c.intensity_sum += (*from.intensity)[i];
      ++c.intensity_n;
    }
    const float r = (points[i] - from.origin).norm();
    if (r < c.range) {
      c.range = r;
      c.keyframe = from.keyframe;
    }
  }
  // Each voxel this source reached, once (a cell of 64 bytes: no room for the last source's id).
  std::sort(touched_.begin(), touched_.end());
  touched_.erase(std::unique(touched_.begin(), touched_.end()), touched_.end());
  for (const uint32_t at : touched_)
    if (cells_[at].seen < std::numeric_limits<uint16_t>::max()) ++cells_[at].seen;
  touched_.clear();
  touched_.shrink_to_fit();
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

std::vector<float> VoxelAccumulator::intensity() const {
  if (!intensity_) return {};
  std::vector<float> out(cells_.size());
  for (size_t i = 0; i < cells_.size(); ++i)
    out[i] = cells_[i].intensity_n > 0
                 ? cells_[i].intensity_sum / static_cast<float>(cells_[i].intensity_n)
                 : std::numeric_limits<float>::quiet_NaN();
  return out;
}

PointCloud VoxelAccumulator::cloud(bool colors) const {
  PointCloud out = colors ? colored() : PointCloud{points(), {}, {}, {}, {}, {}, {}};
  out.intensity = intensity();
  if (!sourced_) return out;
  // Voxels only points without a source reached (none, when every add gave one) say nothing.
  out.keyframe.resize(cells_.size());
  out.seen.resize(cells_.size());
  out.range.resize(cells_.size());
  for (size_t i = 0; i < cells_.size(); ++i) {
    const Cell& c = cells_[i];
    out.keyframe[i] = c.keyframe;
    out.seen[i] = c.seen;
    out.range[i] = std::isfinite(c.range) ? c.range : 0.0f;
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

std::vector<Eigen::Vector3f> voxel_downsample(const std::vector<Eigen::Vector3f>& points,
                                              double voxel_size,
                                              const std::vector<float>& intensity,
                                              std::vector<float>& mean_intensity) {
  if (intensity.size() != points.size()) {
    mean_intensity.clear();
    return voxel_downsample(points, voxel_size);
  }
  VoxelAccumulator acc(voxel_size);
  acc.reserve(points.size());
  for (size_t i = 0; i < points.size(); ++i) acc.add(points[i], {0, 0, 0}, intensity[i]);
  mean_intensity = acc.intensity();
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
