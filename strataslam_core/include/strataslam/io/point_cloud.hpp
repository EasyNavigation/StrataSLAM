#pragma once

#include <Eigen/Core>
#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include "strataslam/common/result.hpp"

namespace strataslam {

/// Minimal point cloud for I/O (no PCL dependency in the core).
struct PointCloud {
  std::vector<Eigen::Vector3f> points;
  std::vector<std::array<uint8_t, 3>> colors;  ///< empty, or one RGB triple per point
  /// Empty, or one per point: the sensor's intensity (a voxel's mean, NaN where no point of it had
  /// one; ADR-0193).
  std::vector<float> intensity;
  /// What a map says of each point (ADR-0193), each empty or one per point: the floor it is of
  /// (the map's global cloud), the keyframe that saw it nearest, how many keyframes saw it (its
  /// voxel), and how far that nearest sensor was (m).
  std::vector<int32_t> floor;
  std::vector<uint32_t> keyframe;
  std::vector<uint16_t> seen;
  std::vector<float> range;

  bool operator==(const PointCloud& o) const {
    return points == o.points && colors == o.colors && same(intensity, o.intensity) &&
           floor == o.floor && keyframe == o.keyframe && seen == o.seen && range == o.range;
  }
  /// Whether every channel is empty or one per point.
  bool consistent() const;
  /// Appends `o`'s points; a channel either lacks is dropped (both must have it).
  void append(const PointCloud& o);

 private:
  /// Equal, a NaN to a NaN as well.
  static bool same(const std::vector<float>& a, const std::vector<float>& b);
};

/// Binary PCD v0.7: x y z, and those of rgb intensity floor keyframe seen range the cloud has.
/// Read: x y z (4-byte floats) and any of those, in any order (rgb also as PCL's float); a field
/// of another name or type (a PCL cloud's normals) is skipped.
Result<void> write_pcd(const std::string& path, const PointCloud& cloud);
Result<PointCloud> read_pcd(const std::string& path);

/// Binary little-endian PLY (vertex x y z [red green blue]).
Result<void> write_ply(const std::string& path, const PointCloud& cloud);
Result<PointCloud> read_ply(const std::string& path);

}  // namespace strataslam
