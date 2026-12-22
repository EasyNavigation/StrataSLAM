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
  /// As above, with the point's intensity, which its voxel averages (ADR-0193).
  void add(const Eigen::Vector3f& p, const std::array<uint8_t, 3>& color, float intensity);
  /// Each of `points` moved by `T` (4x4 homogeneous, as `transform_points`), with `colors` (one
  /// per point) or, when empty, `fill`.
  void add(const std::vector<Eigen::Vector3f>& points, const Eigen::Matrix4d& T,
           const std::vector<std::array<uint8_t, 3>>& colors, const std::array<uint8_t, 3>& fill);
  /// Where points come from (ADR-0193): the keyframe, and its sensor in the points' frame (before
  /// `T`), from which a point's range is measured.
  struct Source {
    uint32_t keyframe = 0;
    Eigen::Vector3f origin = Eigen::Vector3f::Zero();
    /// The points' intensities, one per point, or none (null or another size).
    const std::vector<float>* intensity = nullptr;
  };
  /// As above, and each voxel counts the keyframes that reached it and keeps the one nearest it.
  /// A keyframe's points come in one call.
  void add(const std::vector<Eigen::Vector3f>& points, const Eigen::Matrix4d& T,
           const std::vector<std::array<uint8_t, 3>>& colors, const std::array<uint8_t, 3>& fill,
           const Source& from);
  void reserve(size_t n);
  size_t size() const { return cells_.size(); }
  /// The centroids, in the order their voxels were first reached.
  std::vector<Eigen::Vector3f> points() const;
  /// The centroids and their mean colours.
  PointCloud colored() const;
  /// Each voxel's mean intensity, NaN where no point of it had one; empty when none had.
  std::vector<float> intensity() const;
  /// The centroids, their mean colours if `colors`, and, when points came with a `Source`, each
  /// voxel's nearest keyframe, how many keyframes reached it and that keyframe's range, and its
  /// mean intensity when points came with one (ADR-0193).
  PointCloud cloud(bool colors) const;

 private:
  /// 64 bytes a voxel and its slot, not a node of a hash map each: a floor's 0.5 M voxels took more
  /// than its 1.2 M points did. ADR-0193's fields filled it up to 64.
  struct Cell {
    uint64_t key;
    Eigen::Vector3d sum;
    std::array<uint32_t, 3> col;
    uint32_t n;
    uint32_t keyframe;  // the nearest source's
    float range;
    float intensity_sum;
    uint16_t intensity_n;  // saturating: then the mean of the first 65535
    uint16_t seen;         // saturating
  };
  static_assert(sizeof(Cell) == 64, "a voxel's cell is 64 bytes: SaveMemory counts on it");
  /// The index in `cells_` of `p`'s voxel, made if new.
  size_t cell(const Eigen::Vector3f& p);
  std::vector<uint32_t> touched_;  // the voxels one source reached, to count it once in each
  void grow();
  bool sourced_ = false;
  bool intensity_ = false;
  double inv_;
  std::deque<Cell> cells_;       // by first appearance; a deque never moves them as it grows
  std::vector<uint32_t> slots_;  // open addressing: a cell's index + 1, 0 empty
};

/// Centroid voxel-grid downsampling (deterministic: output ordered by first appearance).
std::vector<Eigen::Vector3f> voxel_downsample(const std::vector<Eigen::Vector3f>& points,
                                              double voxel_size);
/// Same, and `mean_intensity` the voxels' mean of `intensity` (one per point; ADR-0193), empty
/// when `intensity` is not one per point.
std::vector<Eigen::Vector3f> voxel_downsample(const std::vector<Eigen::Vector3f>& points,
                                              double voxel_size,
                                              const std::vector<float>& intensity,
                                              std::vector<float>& mean_intensity);

/// Same, averaging the colors of the points in each voxel. `colors` has one entry per point.
PointCloud voxel_downsample_colored(const std::vector<Eigen::Vector3f>& points,
                                    const std::vector<std::array<uint8_t, 3>>& colors,
                                    double voxel_size);

/// Transforms points by `T` (4x4 homogeneous, double).
std::vector<Eigen::Vector3f> transform_points(const std::vector<Eigen::Vector3f>& points,
                                              const Eigen::Matrix4d& T);

}  // namespace strataslam
