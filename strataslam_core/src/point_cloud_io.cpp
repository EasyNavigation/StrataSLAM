#include <algorithm>
#include <cmath>
#include <cstring>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "strataslam/io/point_cloud.hpp"

namespace strataslam {
namespace {

static_assert(__BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__, "little-endian host required");

uint32_t pack_rgb(const std::array<uint8_t, 3>& c) {
  return (uint32_t(c[0]) << 16) | (uint32_t(c[1]) << 8) | uint32_t(c[2]);
}

Error bad(const std::string& path, const std::string& what) { return Error{path + ": " + what}; }

}  // namespace

bool PointCloud::consistent() const {
  const size_t n = points.size();
  const auto fits = [n](size_t k) { return k == 0 || k == n; };
  return fits(colors.size()) && fits(intensity.size()) && fits(floor.size()) &&
         fits(keyframe.size()) && fits(seen.size()) && fits(range.size());
}

bool PointCloud::same(const std::vector<float>& a, const std::vector<float>& b) {
  return a.size() == b.size() && std::equal(a.begin(), a.end(), b.begin(), [](float x, float y) {
           return x == y || (std::isnan(x) && std::isnan(y));
         });
}

void PointCloud::append(const PointCloud& o) {
  const bool first = points.empty();
  const auto join = [&](auto& mine, const auto& theirs) {
    if (first || (!mine.empty() && !theirs.empty()))
      mine.insert(mine.end(), theirs.begin(), theirs.end());
    else
      mine.clear();
  };
  join(colors, o.colors);
  join(intensity, o.intensity);
  join(floor, o.floor);
  join(keyframe, o.keyframe);
  join(seen, o.seen);
  join(range, o.range);
  points.insert(points.end(), o.points.begin(), o.points.end());
  if (!consistent()) {  // a cloud with no point but a channel, or one without points: drop them
    const size_t n = points.size();
    if (colors.size() != n) colors.clear();
    if (intensity.size() != n) intensity.clear();
    if (floor.size() != n) floor.clear();
    if (keyframe.size() != n) keyframe.clear();
    if (seen.size() != n) seen.clear();
    if (range.size() != n) range.clear();
  }
}

namespace {

/// A field of the PCD: its name, PCD size and type, and where it goes in the cloud.
struct Field {
  std::string name;
  int size;
  char type;
};

const std::vector<Field>& known_fields() {
  static const std::vector<Field> f = {{"rgb", 4, 'U'},   {"intensity", 4, 'F'},
                                       {"floor", 4, 'I'}, {"keyframe", 4, 'U'},
                                       {"seen", 2, 'U'},  {"range", 4, 'F'}};
  return f;
}

}  // namespace

Result<void> write_pcd(const std::string& path, const PointCloud& cloud) {
  if (!cloud.consistent()) return bad(path, "a channel and the points differ in size");
  const size_t n = cloud.points.size();
  const std::vector<bool> has = {!cloud.colors.empty(), !cloud.intensity.empty(),
                                 !cloud.floor.empty(),  !cloud.keyframe.empty(),
                                 !cloud.seen.empty(),   !cloud.range.empty()};
  std::string fields = "x y z", sizes = "4 4 4", types = "F F F", counts = "1 1 1";
  for (size_t k = 0; k < has.size(); ++k) {
    if (!has[k]) continue;
    const Field& f = known_fields()[k];
    fields += " " + f.name;
    sizes += " " + std::to_string(f.size);
    types += std::string(" ") + f.type;
    counts += " 1";
  }
  std::ofstream out(path, std::ios::binary);
  if (!out) return bad(path, "cannot open for writing");
  out << "# .PCD v0.7 - Point Cloud Data file format\nVERSION 0.7\nFIELDS " << fields << "\nSIZE "
      << sizes << "\nTYPE " << types << "\nCOUNT " << counts << "\nWIDTH " << n
      << "\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS " << n << "\nDATA binary\n";
  const auto put = [&out](const auto& v) {
    out.write(reinterpret_cast<const char*>(&v), sizeof(v));
  };
  for (size_t i = 0; i < n; ++i) {
    out.write(reinterpret_cast<const char*>(cloud.points[i].data()), 12);
    if (has[0]) put(pack_rgb(cloud.colors[i]));
    if (has[1]) put(cloud.intensity[i]);
    if (has[2]) put(cloud.floor[i]);
    if (has[3]) put(cloud.keyframe[i]);
    if (has[4]) put(cloud.seen[i]);
    if (has[5]) put(cloud.range[i]);
  }
  out.close();
  if (!out) return bad(path, "write failed");
  return {};
}

namespace {
/// A cloud edited by another program may keep points of no place (NaN): one crashed the node that
/// continued the map (re-audit ROB-03). They leave, with their fields.
void drop_nonfinite(PointCloud& c) {
  const size_t n = c.points.size();
  size_t kept = 0;
  const auto move = [&](auto& v, size_t from, size_t to) {
    if (v.size() == n) v[to] = v[from];
  };
  for (size_t i = 0; i < n; ++i) {
    if (!c.points[i].allFinite()) continue;
    if (kept != i) {
      move(c.colors, i, kept);
      move(c.intensity, i, kept);
      move(c.floor, i, kept);
      move(c.keyframe, i, kept);
      move(c.seen, i, kept);
      move(c.range, i, kept);
      c.points[kept] = c.points[i];
    }
    ++kept;
  }
  const auto cut = [&](auto& v) {
    if (v.size() == n) v.resize(kept);
  };
  cut(c.colors);
  cut(c.intensity);
  cut(c.floor);
  cut(c.keyframe);
  cut(c.seen);
  cut(c.range);
  c.points.resize(kept);
}
}  // namespace

Result<PointCloud> read_pcd(const std::string& path) {
  // Binary PCD, one value a field. x y z must be 4-byte floats; the fields write_pcd knows are read
  // where their size and type are its own, any other is skipped. The declared point count is
  // checked against the bytes in the file before anything is allocated.
  std::ifstream in(path, std::ios::binary);
  if (!in) return bad(path, "cannot open");
  std::string line;
  bool binary = false, have_points = false;
  uint64_t n = 0;
  std::vector<std::string> names, sizes, types, counts;
  const auto words = [](std::istringstream& ls) {
    std::vector<std::string> w;
    std::string x;
    while (ls >> x) w.push_back(x);
    return w;
  };
  while (std::getline(in, line)) {
    std::istringstream ls(line);
    std::string key;
    ls >> key;
    if (key == "FIELDS") {
      names = words(ls);
    } else if (key == "SIZE") {
      sizes = words(ls);
    } else if (key == "TYPE") {
      types = words(ls);
    } else if (key == "COUNT") {
      counts = words(ls);
    } else if (key == "POINTS") {
      if (!(ls >> n)) return bad(path, "invalid POINTS");
      have_points = true;
    } else if (key == "DATA") {
      std::string kind;
      ls >> kind;
      if (kind != "binary") return bad(path, "only binary PCD is supported");
      binary = true;
      break;
    }
  }
  if (!binary || names.empty() || !have_points) return bad(path, "invalid PCD header");
  if (sizes.size() != names.size() || types.size() != names.size() ||
      (!counts.empty() && counts.size() != names.size()))
    return bad(path, "unsupported PCD field layout (SIZE/TYPE/COUNT)");
  // Each field: its offset in a point, its byte size, and which of the cloud's it is (-1 none).
  struct Slot {
    size_t offset;
    size_t bytes;
    int what;  // 0-2 x y z, 3 + the index in known_fields()
  };
  std::vector<Slot> slots;
  size_t stride = 0;
  for (size_t k = 0; k < names.size(); ++k) {
    int sz = 0, cnt = 1;
    try {
      sz = std::stoi(sizes[k]);
      if (!counts.empty()) cnt = std::stoi(counts[k]);
    } catch (const std::exception&) {
      return bad(path, "unsupported PCD field layout (SIZE/TYPE/COUNT)");
    }
    if (sz <= 0 || sz > 8 || cnt <= 0 || cnt > 1024 || types[k].size() != 1)
      return bad(path, "unsupported PCD field layout (SIZE/TYPE/COUNT)");
    int what = -1;
    if (names[k] == "x" || names[k] == "y" || names[k] == "z") {
      if (sz != 4 || types[k] != "F" || cnt != 1)
        return bad(path, "unsupported PCD field layout (SIZE/TYPE/COUNT)");
      what = names[k][0] - 'x';
    } else {
      for (size_t f = 0; f < known_fields().size(); ++f) {
        const Field& kf = known_fields()[f];
        // PCL writes rgb as a float of the same bits.
        const bool type_ok = types[k][0] == kf.type || (f == 0 && types[k][0] == 'F');
        if (names[k] == kf.name && sz == kf.size && type_ok && cnt == 1)
          what = 3 + static_cast<int>(f);
      }
    }
    slots.push_back({stride, static_cast<size_t>(sz) * static_cast<size_t>(cnt), what});
    stride += static_cast<size_t>(sz) * static_cast<size_t>(cnt);
  }
  int xyz = 0;
  for (const Slot& s : slots) xyz |= s.what >= 0 && s.what < 3 ? (1 << s.what) : 0;
  if (xyz != 7) return bad(path, "unsupported PCD fields: no x y z");
  const std::streamoff start = in.tellg();
  in.seekg(0, std::ios::end);
  const uint64_t available = static_cast<uint64_t>(in.tellg() - start);
  in.seekg(start);
  if (n > available / stride)
    return bad(path, "truncated PCD data (" + std::to_string(n) + " points declared)");
  PointCloud cloud;
  cloud.points.resize(n);
  for (const Slot& s : slots) {
    if (s.what == 3) cloud.colors.resize(n);
    if (s.what == 4) cloud.intensity.resize(n);
    if (s.what == 5) cloud.floor.resize(n);
    if (s.what == 6) cloud.keyframe.resize(n);
    if (s.what == 7) cloud.seen.resize(n);
    if (s.what == 8) cloud.range.resize(n);
  }
  std::vector<char> buf(stride);
  for (size_t i = 0; i < n; ++i) {
    in.read(buf.data(), static_cast<std::streamsize>(stride));
    for (const Slot& s : slots) {
      const char* at = buf.data() + s.offset;
      switch (s.what) {
        case 0:
        case 1:
        case 2:
          std::memcpy(&cloud.points[i][s.what], at, 4);
          break;
        case 3: {
          uint32_t v = 0;
          std::memcpy(&v, at, 4);
          cloud.colors[i] = {uint8_t(v >> 16), uint8_t(v >> 8), uint8_t(v)};
          break;
        }
        case 4:
          std::memcpy(&cloud.intensity[i], at, 4);
          break;
        case 5:
          std::memcpy(&cloud.floor[i], at, 4);
          break;
        case 6:
          std::memcpy(&cloud.keyframe[i], at, 4);
          break;
        case 7:
          std::memcpy(&cloud.seen[i], at, 2);
          break;
        case 8:
          std::memcpy(&cloud.range[i], at, 4);
          break;
        default:
          break;
      }
    }
  }
  if (!in) return bad(path, "truncated PCD data");
  drop_nonfinite(cloud);
  return cloud;
}

Result<void> write_ply(const std::string& path, const PointCloud& cloud) {
  // x y z [rgb] only: PLY readers know no floor or keyframe (ADR-0193 keeps them in the PCD).
  if (!cloud.colors.empty() && cloud.colors.size() != cloud.points.size()) {
    return bad(path, "colors and points differ in size");
  }
  const bool rgb = !cloud.colors.empty();
  std::ofstream out(path, std::ios::binary);
  if (!out) return bad(path, "cannot open for writing");
  out << "ply\nformat binary_little_endian 1.0\nelement vertex " << cloud.points.size()
      << "\nproperty float x\nproperty float y\nproperty float z\n";
  if (rgb) out << "property uchar red\nproperty uchar green\nproperty uchar blue\n";
  out << "end_header\n";
  for (size_t i = 0; i < cloud.points.size(); ++i) {
    out.write(reinterpret_cast<const char*>(cloud.points[i].data()), 12);
    if (rgb) out.write(reinterpret_cast<const char*>(cloud.colors[i].data()), 3);
  }
  out.close();
  if (!out) return bad(path, "write failed");
  return {};
}

Result<PointCloud> read_ply(const std::string& path) {
  // Reads the binary little-endian layout write_ply produces: float x y z, optionally uchar red
  // green blue. Anything else is rejected rather than misread.
  std::ifstream in(path, std::ios::binary);
  if (!in) return bad(path, "cannot open");
  std::string line;
  uint64_t n = 0;
  bool binary = false, have_vertex = false;
  std::vector<std::string> props;
  std::getline(in, line);
  if (line != "ply") return bad(path, "not a PLY file");
  while (std::getline(in, line)) {
    if (line == "end_header") {
      binary = true;
      break;
    }
    std::istringstream ls(line);
    std::string a, b, c;
    ls >> a >> b >> c;
    if (a == "format" && b != "binary_little_endian") return bad(path, "unsupported PLY format");
    if (a == "element") {
      if (b != "vertex" || have_vertex) return bad(path, "unsupported PLY element \"" + b + "\"");
      std::istringstream ns(c);
      if (!(ns >> n) || !ns.eof()) return bad(path, "invalid vertex count");
      have_vertex = true;
    }
    if (a == "property") props.push_back(b.append(" ").append(c));
  }
  if (!binary || !have_vertex) return bad(path, "invalid PLY header");
  const std::vector<std::string> xyz = {"float x", "float y", "float z"};
  std::vector<std::string> xyz_rgb = xyz;
  xyz_rgb.insert(xyz_rgb.end(), {"uchar red", "uchar green", "uchar blue"});
  if (props != xyz && props != xyz_rgb) return bad(path, "unsupported PLY vertex properties");
  const bool rgb = props == xyz_rgb;
  const uint64_t stride = rgb ? 15 : 12;
  const std::streamoff start = in.tellg();
  in.seekg(0, std::ios::end);
  const uint64_t available = static_cast<uint64_t>(in.tellg() - start);
  in.seekg(start);
  if (n > available / stride)
    return bad(path, "truncated PLY data (" + std::to_string(n) + " vertices declared)");
  PointCloud cloud;
  cloud.points.resize(n);
  if (rgb) cloud.colors.resize(n);
  for (size_t i = 0; i < n; ++i) {
    in.read(reinterpret_cast<char*>(cloud.points[i].data()), 12);
    if (rgb) in.read(reinterpret_cast<char*>(cloud.colors[i].data()), 3);
  }
  if (!in) return bad(path, "truncated PLY data");
  return cloud;
}

}  // namespace strataslam
