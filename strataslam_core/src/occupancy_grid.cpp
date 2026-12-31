#include "strataslam/mapping/occupancy_grid.hpp"

#include <Eigen/Core>
#include <algorithm>
#include <charconv>
#include <cmath>
#include <fstream>
#include <limits>
#include <optional>

namespace strataslam {

namespace {

constexpr double kSlab = 0.10;  // m: the layers of the height band
constexpr uint8_t kUnknown = 205;
constexpr double kFree = 0.25;  // a cell hit less often than this is free
// As written for the reader, which takes the unknown pixel as (255 - 205) / 255 = 0.19608
// occupied: a threshold under that, as ROS 1's map_server (audit MAPA-02: with 0.25, nav2 planned
// through what was never seen).
constexpr double kOccupiedThresh = 0.65, kFreeThresh = 0.196;

/// One keyframe's rays in the floor frame, heights above that keyframe's base.
struct Rays {
  std::vector<Eigen::Vector2d> origin_xy, xy;
  std::vector<double> origin_h, h;
};

/// As `strataslam_tools.grid.quat_to_rot`: the quaternion as written, not normalized again.
Eigen::Matrix3d rotation(const Eigen::Quaterniond& q) {
  const double x = q.x(), y = q.y(), z = q.z(), w = q.w();
  Eigen::Matrix3d R;
  R << 1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y),  //
      2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x),   //
      2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y);
  return R;
}

std::vector<Rays> floor_rays(const FloorData& f) {
  const std::pair<const std::map<KeyframeId, PointCloud>*, std::optional<Eigen::Vector3d>>
      sources[] = {{&f.clouds, f.metadata.cloud_origin},
                   {&f.depth_clouds, f.metadata.depth_origin}};
  std::vector<Rays> out;
  for (const KeyframeRecord& k : f.keyframes) {
    const Eigen::Matrix3d R = rotation(k.q);
    const Eigen::Vector3d& t = k.t;
    Rays r;
    for (const auto& [clouds, sensor] : sources) {
      const auto c = clouds->find(k.id);
      if (c == clouds->end() || c->second.points.empty()) continue;
      const bool from_sensor = sensor.has_value();
      const Eigen::Vector3d s = from_sensor ? Eigen::Vector3d(R * *sensor + t) : t;
      for (const Eigen::Vector3f& p : c->second.points) {
        const Eigen::Vector3d w = R * p.cast<double>() + t;
        const double hh = w.z() - t.z();
        if (from_sensor) {  // from the sensor
          r.origin_xy.push_back(s.head<2>());
          r.origin_h.push_back(s.z() - t.z());
        } else {  // an older map: from the base, horizontal
          r.origin_xy.push_back(t.head<2>());
          r.origin_h.push_back(hh);
        }
        r.xy.push_back(w.head<2>());
        r.h.push_back(hh);
      }
    }
    if (!r.xy.empty()) out.push_back(std::move(r));
  }
  return out;
}

/// `strataslam_tools.grid.ground_under_base`: the lowest height with a sixth of the points within
/// 8 m of the base at it, from 3 m under it, if it is 0.3 m under it or more. Not nearly all of
/// them: a scanner's plane, mounted under the base.
double ground_of(const std::vector<Rays>& rays) {
  constexpr double kBin = 0.05, kNear = 8.0;
  constexpr int kBelow = 60, kBins = kBelow + 6;
  std::vector<uint64_t> n(kBins, 0);
  uint64_t all = 0;
  for (const Rays& r : rays)
    for (size_t i = 0; i < r.xy.size(); ++i) {
      const int b = static_cast<int>(std::floor(std::clamp(r.h[i], -9.0, 9.0) / kBin)) + kBelow;
      if (b < 0 || b >= kBins) continue;
      if ((r.xy[i] - r.origin_xy[i]).squaredNorm() > kNear * kNear) continue;
      ++n[static_cast<size_t>(b)];
      ++all;
    }
  for (size_t b = 1; b + 1 < n.size(); ++b) {
    const uint64_t here = n[b - 1] + n[b] + n[b + 1];
    if (here == 0 || 6 * here < all) continue;
    if (10 * here > 9 * all) return 0.0;
    size_t best = b - 1;
    for (size_t k = b; k <= b + 1; ++k)
      if (n[k] > n[best]) best = k;
    const double h = (static_cast<double>(best) - kBelow + 0.5) * kBin;
    return h <= -0.3 ? h : 0.0;
  }
  return 0.0;
}

/// The cells one keyframe reached, each once: open addressing over a table reused from keyframe
/// to keyframe (a generation, not a clear, empties it).
class CellSet {
 public:
  void start(size_t expected) {
    size_t n = 16;
    while (n < 2 * expected) n *= 2;
    if (n > keys_.size()) {
      keys_.assign(n, 0);
      gen_.assign(n, 0);
      generation_ = 0;
    }
    if (++generation_ == 0) {  // wrapped: empty it for real
      std::fill(gen_.begin(), gen_.end(), 0);
      generation_ = 1;
    }
    members_.clear();
  }
  bool insert(uint64_t key) {
    const size_t mask = keys_.size() - 1;
    size_t i = static_cast<size_t>((key * 0x9E3779B97F4A7C15ull) >> 20) & mask;
    while (gen_[i] == generation_) {
      if (keys_[i] == key) return false;
      i = (i + 1) & mask;
    }
    gen_[i] = generation_;
    keys_[i] = key;
    members_.push_back(key);
    return true;
  }
  bool contains(uint64_t key) const {
    const size_t mask = keys_.size() - 1;
    size_t i = static_cast<size_t>((key * 0x9E3779B97F4A7C15ull) >> 20) & mask;
    while (gen_[i] == generation_) {
      if (keys_[i] == key) return true;
      i = (i + 1) & mask;
    }
    return false;
  }
  const std::vector<uint64_t>& members() const { return members_; }

 private:
  std::vector<uint64_t> keys_;
  std::vector<uint32_t> gen_;
  uint32_t generation_ = 0;
  std::vector<uint64_t> members_;
};

void bump(std::vector<uint16_t>& a, uint64_t i) {
  if (a[i] < std::numeric_limits<uint16_t>::max()) ++a[i];
}

std::string shortest(double v) {
  char buf[64];
  const auto r = std::to_chars(buf, buf + sizeof(buf), v);
  std::string s(buf, r.ptr);
  if (s.find_first_of(".en") == std::string::npos) s += ".0";  // a float to a YAML reader
  return s;
}

}  // namespace

std::vector<double> OccupancyGrid::occupancy() const {
  const size_t n = static_cast<size_t>(rows) * static_cast<size_t>(cols);
  std::vector<double> out(n, std::numeric_limits<double>::quiet_NaN());
  for (int l = 0; l < layers; ++l) {
    const size_t base = static_cast<size_t>(l) * n;
    for (size_t i = 0; i < n; ++i) {
      const double h = hits[base + i], seen = h + passes[base + i];
      if (seen > 0) out[i] = std::fmax(out[i], h / std::max(seen, 1.0));
    }
  }
  return out;
}

std::vector<uint8_t> OccupancyGrid::image() const {
  const std::vector<double> p = occupancy();
  std::vector<uint8_t> img(p.size());
  for (int r = 0; r < rows; ++r)
    for (int c = 0; c < cols; ++c) {
      const double v = p[static_cast<size_t>(r) * cols + c];
      uint8_t& pixel = img[static_cast<size_t>(rows - 1 - r) * cols + c];
      pixel = kUnknown;
      if (std::isnan(v)) continue;
      // Rounded half to even, as numpy's round; a free cell's never at or below the unknown one's.
      pixel = static_cast<uint8_t>(std::nearbyint((1.0 - v) * 254.0));
      if (v < kFree) pixel = std::max<uint8_t>(pixel, kUnknown + 1);
    }
  return img;
}

namespace {

int layers_of(const GridOptions& o) {
  return std::max(1, static_cast<int>(std::ceil((o.max_height - o.min_height) / kSlab)));
}
/// The memory of the counts of a grid of `extent` m.
double counts_bytes(const Eigen::Vector2d& extent, const GridOptions& o) {
  return (std::ceil(extent.x() / o.resolution) + 1.0) *
         (std::ceil(extent.y() / o.resolution) + 1.0) * layers_of(o) * 2.0 * sizeof(uint16_t);
}

}  // namespace

double ground_under_base(const FloorData& floor) { return ground_of(floor_rays(floor)); }

Result<OccupancyGrid> floor_grid(const FloorData& floor, const GridOptions& options) {
  GridOptions o = options;
  if (floor.metadata.cloud_frame != "base")
    return Error{"floor " + std::to_string(floor.metadata.id) +
                 ": its keyframe clouds are in the sensor's frame (a map written before "
                 "cloud_frame, ADR-0062), whose pose the map does not keep: no grid can be made "
                 "from it"};
  if (!(o.resolution > 0.0) || !(o.max_height > o.min_height))
    return Error{"grid: a resolution above 0 and a height band are needed"};
  const std::vector<Rays> rays = floor_rays(floor);
  if (const double ground = o.from_ground ? ground_of(rays) : 0.0; ground < 0.0) {
    o.min_height = ground + kGroundClear;
    o.max_height = ground + std::max(options.max_height, 2.0 * kGroundClear);
  }
  const auto in_band = [&](double h) { return h >= o.min_height && h <= o.max_height; };
  Eigen::Vector2d lo = Eigen::Vector2d::Constant(std::numeric_limits<double>::infinity());
  Eigen::Vector2d hi = -lo;
  bool any = false;
  for (const Rays& r : rays) {
    bool mine = false;
    for (size_t i = 0; i < r.xy.size(); ++i)
      if (in_band(r.h[i])) {
        lo = lo.cwiseMin(r.xy[i]);
        hi = hi.cwiseMax(r.xy[i]);
        mine = true;
      }
    if (!mine) continue;
    any = true;
    for (const auto& q : r.origin_xy) {
      lo = lo.cwiseMin(q);
      hi = hi.cwiseMax(q);
    }
  }
  if (!any) return Error{"no points within the height band: nothing to map"};
  lo.array() -= o.margin;
  hi.array() += o.margin;
  OccupancyGrid g;
  while (o.coarsen && counts_bytes(hi - lo, o) > o.max_bytes) o.resolution *= 2.0;
  g.resolution = o.resolution;
  g.origin_x = lo.x();
  g.origin_y = lo.y();
  g.cols = static_cast<int>(std::ceil((hi.x() - lo.x()) / o.resolution)) + 1;
  g.rows = static_cast<int>(std::ceil((hi.y() - lo.y()) / o.resolution)) + 1;
  g.layers = layers_of(o);
  g.min_height = o.min_height;
  g.max_height = o.max_height;
  const uint64_t n = static_cast<uint64_t>(g.rows) * static_cast<uint64_t>(g.cols);
  const uint64_t total = n * static_cast<uint64_t>(g.layers);
  if (counts_bytes(hi - lo, o) > static_cast<double>(o.max_bytes))
    return Error{"grid: " + std::to_string(g.cols) + " x " + std::to_string(g.rows) + " cells in " +
                 std::to_string(g.layers) + " layers take more than " +
                 std::to_string(o.max_bytes >> 20) + " MB: a coarser resolution is needed"};
  g.hits.assign(total, 0);
  g.passes.assign(total, 0);

  // Flat index (layer, row, col), or none outside the grid or the band.
  const auto cell = [&](const Eigen::Vector2d& xy, double h) -> std::optional<uint64_t> {
    if (!in_band(h)) return std::nullopt;
    const double fx = std::floor((xy.x() - lo.x()) / o.resolution);
    const double fy = std::floor((xy.y() - lo.y()) / o.resolution);
    if (fx < 0 || fy < 0 || fx >= g.cols || fy >= g.rows) return std::nullopt;
    const int layer =
        std::min(static_cast<int>(std::floor((h - o.min_height) / kSlab)), g.layers - 1);
    return static_cast<uint64_t>(layer) * n + static_cast<uint64_t>(fy) * g.cols +
           static_cast<uint64_t>(fx);
  };
  const double step = 0.5 * o.resolution;
  CellSet hit, crossed;
  for (const Rays& r : rays) {
    // A cell counts once per keyframe, not once per ray; one this keyframe saw as an obstacle is
    // not also free for it (rays grazing a wall cross the cells of its other points).
    hit.start(r.xy.size());
    for (size_t i = 0; i < r.xy.size(); ++i)
      if (const auto c = cell(r.xy[i], r.h[i])) hit.insert(*c);
    size_t samples = 0;
    for (size_t i = 0; i < r.xy.size(); ++i)
      samples += static_cast<size_t>(
          std::max(0.0, std::floor((r.xy[i] - r.origin_xy[i]).norm() / step) - 1.0));
    crossed.start(std::min<size_t>(samples, total));
    // Every ray sampled every half cell (in plan), up to (not into) the cell of its point, at the
    // height it has there: the free cells it crosses, each in its layer.
    for (size_t i = 0; i < r.xy.size(); ++i) {
      const Eigen::Vector2d d = r.xy[i] - r.origin_xy[i];
      const double length = std::sqrt(d.x() * d.x() + d.y() * d.y());
      const auto ns = static_cast<int64_t>(std::max(0.0, std::floor(length / step) - 1.0));
      std::optional<uint64_t> previous;  // two samples a cell: most repeat the one before
      for (int64_t k = 0; k < ns; ++k) {
        const double frac = static_cast<double>(k + 1) * step / std::max(length, 1e-9);
        const Eigen::Vector2d q = r.origin_xy[i] + d * frac;
        const double hq = r.origin_h[i] + (r.h[i] - r.origin_h[i]) * frac;
        const auto c = cell(q, hq);
        if (c && c != previous) crossed.insert(*c);
        previous = c;
      }
    }
    for (uint64_t c : crossed.members())
      if (!hit.contains(c)) bump(g.passes, c);
    for (uint64_t c : hit.members()) bump(g.hits, c);
  }
  return g;
}

Result<void> write_grid(const OccupancyGrid& grid, const std::string& pgm) {
  const std::vector<uint8_t> img = grid.image();
  std::ofstream out(pgm, std::ios::binary);
  if (!out) return Error{pgm + ": cannot open for writing"};
  out << "P5\n# StrataSLAM occupancy grid\n" << grid.cols << " " << grid.rows << "\n255\n";
  out.write(reinterpret_cast<const char*>(img.data()), static_cast<std::streamsize>(img.size()));
  out.close();
  if (!out) return Error{pgm + ": write failed"};
  const size_t slash = pgm.find_last_of('/');
  const std::string name = slash == std::string::npos ? pgm : pgm.substr(slash + 1);
  const size_t dot = pgm.find_last_of('.');
  const std::string yaml = (dot == std::string::npos || (slash != std::string::npos && dot < slash)
                                ? pgm
                                : pgm.substr(0, dot)) +
                           ".yaml";
  std::ofstream y(yaml);
  if (!y) return Error{yaml + ": cannot open for writing"};
  y << "image: " << name << "\nmode: trinary\nresolution: " << shortest(grid.resolution)
    << "\norigin:\n- " << shortest(grid.origin_x) << "\n- " << shortest(grid.origin_y)
    << "\n- 0.0\nnegate: 0\noccupied_thresh: " << shortest(kOccupiedThresh)
    << "\nfree_thresh: " << shortest(kFreeThresh) << "\nheights:\n- " << shortest(grid.min_height)
    << "\n- " << shortest(grid.max_height) << "\n";
  y.close();
  if (!y) return Error{yaml + ": write failed"};
  return {};
}

std::string write_floor_grid(const std::string& map_dir, const FloorData& f,
                             const GridOptions& options) {
  const std::string pgm = map_dir + "/" + floor_directory(f.metadata.id) + "/occupancy.pgm";
  const auto none = [&](const std::string& why) {
    return "floor " + std::to_string(f.metadata.id) + ": no grid: " + why;
  };
  const auto g = floor_grid(f, options);
  if (!g) return none(g.error().message);
  if (const auto w = write_grid(g.value(), pgm); !w) return none(w.error().message);
  return pgm + ": " + std::to_string(g.value().cols) + " x " + std::to_string(g.value().rows) +
         " cells of " + shortest(g.value().resolution) + " m";
}

}  // namespace strataslam
