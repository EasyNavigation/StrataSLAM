#pragma once

#include <Eigen/Core>
#include <array>
#include <cstdint>
#include <deque>
#include <vector>

#include "strataslam/io/point_cloud.hpp"

namespace strataslam {

/// Centroid voxel-grid downsampling of points added as they come: each voxel keeps the sum of its
/// points and of their colours, not the points. A map's floor cloud is built keyframe by keyframe
/// without holding every point of the floor first (PERF-08: the save doubled the peak memory).
/// The result is that of `voxel_downsample_colored` on all the points in the order added.
class VoxelAccumulator {
 public:
  explicit VoxelAccumulator(double voxel_size) : inv_(1.0 / voxel_size) {}
  void add(const Eigen::Vector3f& p, const std::array<uint8_t, 3>& color);
  /// Each of `points` moved by `T` (4x4 homogeneous, as `transform_points`), with `colors` (one
  /// per point) or, when empty, `fill`.
  void add(const std::vector<Eigen::Vector3f>& points, const Eigen::Matrix4d& T,
           const std::vector<std::array<uint8_t, 3>>& colors, const std::array<uint8_t, 3>& fill);
  void reserve(size_t n);
  size_t size() const { return cells_.size(); }
  /// The centroids, in the order their voxels were first reached.
  std::vector<Eigen::Vector3f> points() const;
  /// The centroids and their mean colours.
  PointCloud colored() const;

 private:
  /// About 52 bytes a voxel, not a node of a hash map each: a floor's 0.5 M voxels took more than
  /// its 1.2 M points did.
  struct Cell {
    uint64_t key;
    Eigen::Vector3d sum;
    std::array<uint32_t, 3> col;
    uint32_t n;
  };
  void grow();
  double inv_;
  std::deque<Cell> cells_;       // by first appearance; a deque never moves them as it grows
  std::vector<uint32_t> slots_;  // open addressing: a cell's index + 1, 0 empty
};

/// Centroid voxel-grid downsampling (deterministic: output ordered by first appearance).
std::vector<Eigen::Vector3f> voxel_downsample(const std::vector<Eigen::Vector3f>& points,
                                              double voxel_size);

/// Same, averaging the colors of the points in each voxel. `colors` has one entry per point.
PointCloud voxel_downsample_colored(const std::vector<Eigen::Vector3f>& points,
                                    const std::vector<std::array<uint8_t, 3>>& colors,
                                    double voxel_size);

/// Transforms points by `T` (4x4 homogeneous, double).
std::vector<Eigen::Vector3f> transform_points(const std::vector<Eigen::Vector3f>& points,
                                              const Eigen::Matrix4d& T);

}  // namespace strataslam
