#include <gtest/gtest.h>
#include <sys/resource.h>

#include <cmath>
#include <csignal>
#include <filesystem>
#include <fstream>
#include <functional>
#include <random>
#include <stdexcept>

#include "strataslam/common/version.hpp"
#include "strataslam/io/map_io.hpp"
#include "strataslam/io/point_cloud.hpp"

using namespace strataslam;
namespace fs = std::filesystem;

namespace {

class TempDir {
 public:
  TempDir() {
    path_ = fs::temp_directory_path() / ("strataslam_io_" + std::to_string(std::random_device{}()));
    fs::create_directories(path_);
  }
  ~TempDir() { fs::remove_all(path_); }
  std::string str() const { return path_.string(); }
  fs::path path() const { return path_; }

 private:
  fs::path path_;
};

PointCloud random_cloud(std::mt19937& rng, size_t n, bool colored) {
  std::uniform_real_distribution<float> d(-50.f, 50.f);
  PointCloud c;
  for (size_t i = 0; i < n; ++i) {
    c.points.emplace_back(d(rng), d(rng), d(rng));
    if (colored) c.colors.push_back({uint8_t(rng()), uint8_t(rng()), uint8_t(rng())});
  }
  return c;
}

FloorData make_floor(std::mt19937& rng, FloorId id) {
  std::uniform_real_distribution<double> d(-1e3, 1e3);
  FloorData f;
  f.metadata.id = id;
  f.metadata.gravity = Eigen::Vector3d(d(rng) * 1e-6, d(rng) * 1e-6, -1.0);
  f.metadata.reference_pressure_pa = 101325.123456789 - id * 35.5;
  f.metadata.sensors = {"camera", "imu"};
  f.metadata.sessions = {0, 1};
  f.metadata.alignment_residual_rad = 1.2345678901234567e-4;
  f.metadata.altitude_m = 3.0 * id + 0.0123456789;
  f.metadata.cloud_origin = Eigen::Vector3d(0.202, -0.0123456789, 0.0945 + id);
  for (KeyframeId k = 0; k < 5; ++k) {
    KeyframeRecord kf;
    kf.id = k + 100 * id;
    kf.stamp_ns = 1700000000123456789LL + int64_t(k) * 33333333;
    kf.session = k % 2;
    kf.t = Eigen::Vector3d(d(rng), d(rng), d(rng));
    kf.q = Eigen::Quaterniond(d(rng), d(rng), d(rng), d(rng)).normalized();
    f.keyframes.push_back(kf);
    f.clouds[kf.id] = random_cloud(rng, 50, k % 2 == 0);
  }
  EdgeRecord e;
  e.type = "odometry";
  e.from = 100 * id;
  e.to = 100 * id + 1;
  e.measurement = {d(rng), d(rng), d(rng), 0.0, 0.0, 0.0, 1.0};
  e.info_dim = 6;
  for (int i = 0; i < 21; ++i) e.information.push_back(d(rng));
  f.edges.push_back(e);
  EdgeRecord b;
  b.type = "loop";
  b.from = 100 * id + 1;
  b.to = 100 * id + 2;
  b.measurement = {3.0000000000000004};
  b.info_dim = 1;
  b.information = {4.0};
  f.edges.push_back(b);

  VisualPayload v;
  v.descriptor_cols = 32;
  for (int i = 0; i < 4; ++i) v.keypoints.push_back({float(i), float(2 * i), 0.5f, 1.5f * i});
  v.descriptors.resize(4 * 32);
  for (auto& x : v.descriptors) x = uint8_t(rng());
  f.visual[100 * id] = v;

  LidarPayload l;
  l.rings = 3;
  l.sectors = 4;
  l.num_points = 12345;
  l.max_range = 80.f;
  l.scan_context.assign(12, 0.25f);
  l.ring_key = {1.f, 2.f, 3.f};
  f.lidar[100 * id + 1] = l;
  f.floor_cloud = random_cloud(rng, 200, false);
  for (size_t i = 0; i < f.floor_cloud->points.size(); ++i) {  // ADR-0193
    f.floor_cloud->keyframe.push_back(static_cast<uint32_t>(i));
    f.floor_cloud->seen.push_back(static_cast<uint16_t>(1 + i % 5));
    f.floor_cloud->range.push_back(0.1f * static_cast<float>(i));
  }
  return f;
}

MapData make_map(unsigned seed) {
  std::mt19937 rng(seed);
  MapData m;
  m.strataslam_version = kVersion;
  m.profile_yaml = "strataslam:\n  version: 1\n";
  m.floors.push_back(make_floor(rng, 0));
  m.floors.push_back(make_floor(rng, 1));
  TransitionRecord t;
  t.type = TransitionType::Elevator;
  t.from = 0;
  t.to = 1;
  t.kf_before = 4;
  t.kf_after = 100;
  t.delta_z = 3.0000000000000004;
  t.covariance = Eigen::Matrix4d::Identity() * 0.01;
  t.covariance(0, 3) = 1.0 / 3.0;
  t.continuous_tracking = false;
  t.relative = std::array<double, 4>{0.1234567890123, 1.0 / 3.0, -2.5, 3.0000000000000004};
  m.transitions.push_back(t);
  TransitionRecord u;
  u.type = TransitionType::Stairs;
  u.continuous_tracking = true;
  m.transitions.push_back(u);  // no delta_z
  return m;
}

}  // namespace

TEST(MapIo, FullRoundTripIsExact) {
  TempDir dir;
  const MapData original = make_map(7);
  const auto w = write_map(dir.str() + "/map", original);
  ASSERT_TRUE(w.ok()) << w.error().message;
  const auto r = read_map(dir.str() + "/map");
  ASSERT_TRUE(r.ok()) << r.error().message;
  EXPECT_TRUE(r.value() == original);
}

namespace {
/// Hidden directories a write left beside `dir`.
int leftovers(const fs::path& parent) {
  int n = 0;
  for (const auto& e : fs::directory_iterator(parent))
    n += e.path().filename().string().rfind('.', 0) == 0;
  return n;
}
}  // namespace

// A map saved where another was replaces it whole: none of the other's floors, clouds or fusion
// stays to be read as part of it (audit ARQ-01), nor what the tools made of it (its traversability,
// ADR-0194), and a file of the user's there is kept.
TEST(MapIo, ASavedMapReplacesTheOneInItsDirectoryWhole) {
  TempDir dir;
  const fs::path map_dir = dir.path() / "map";
  ASSERT_TRUE(write_map(map_dir.string(), make_map(7)).ok());
  fs::create_directories(map_dir / "fused");
  std::ofstream(map_dir / "fused" / "floor_transforms.yaml") << "stale\n";
  fs::create_directories(map_dir / "traversability" / "floor_000");
  std::ofstream(map_dir / "traversability" / "floor_000" / "layers.yaml") << "stale\n";
  std::ofstream(map_dir / "anchors.yaml") << "anchors: []\n";
  MapData smaller = make_map(8);
  smaller.floors.pop_back();
  smaller.transitions.clear();
  const auto w = write_map(map_dir.string(), smaller);
  ASSERT_TRUE(w.ok()) << w.error().message;
  const auto r = read_map(map_dir.string());
  ASSERT_TRUE(r.ok()) << r.error().message;
  EXPECT_TRUE(r.value() == smaller);
  EXPECT_FALSE(fs::exists(map_dir / "floor_001"));
  EXPECT_FALSE(fs::exists(map_dir / "fused"));
  EXPECT_FALSE(fs::exists(map_dir / "traversability"));
  EXPECT_TRUE(fs::exists(map_dir / "anchors.yaml"));
  EXPECT_EQ(leftovers(dir.path()), 0);
}

// A write that fails before the new map is in place (a run killed while it writes) leaves the map
// saved before as it was.
TEST(MapIo, AMapWhoseWritingFailsLeavesTheOneBefore) {
  TempDir dir;
  const fs::path map_dir = dir.path() / "map";
  const MapData before = make_map(7);
  ASSERT_TRUE(write_map(map_dir.string(), before).ok());
  detail::write_map_before_swap = [] { throw std::runtime_error("killed"); };
  const auto w = write_map(map_dir.string(), make_map(8));
  detail::write_map_before_swap = nullptr;
  EXPECT_FALSE(w.ok());
  const auto r = read_map(map_dir.string());
  ASSERT_TRUE(r.ok()) << r.error().message;
  EXPECT_TRUE(r.value() == before);
  EXPECT_EQ(leftovers(dir.path()), 0);
  // What a killed run leaves behind is cleared by the next write.
  fs::create_directories(dir.path() / ".map.writing-1-0" / "floor_000");
  ASSERT_TRUE(write_map(map_dir.string(), make_map(8)).ok());
  EXPECT_EQ(leftovers(dir.path()), 0);
}

// A disk that fills up as the last bytes of a file are written, which come when it is closed: the
// error is said and the map saved before stays (audit MAPA-01: it said ok, put the unreadable map
// in its place and deleted the good one). Here the limit is the size of a file.
TEST(MapIo, AFileCutShortAtItsEndIsAnErrorAndTheMapBeforeStays) {
  TempDir dir;
  const fs::path map_dir = dir.path() / "map";
  const MapData before = make_map(7);
  ASSERT_TRUE(write_map(map_dir.string(), before).ok());
  MapData after = make_map(8);
  after.profile_yaml += "# " + std::string(3000, 'x') + "\n";
  rlimit old{};
  ASSERT_EQ(::getrlimit(RLIMIT_FSIZE, &old), 0);
  const auto handler = std::signal(SIGXFSZ, SIG_IGN);
  rlimit small = old;
  small.rlim_cur = 2000;  // under a stream's buffer: nothing is written before the close
  ASSERT_EQ(::setrlimit(RLIMIT_FSIZE, &small), 0);
  const auto w = write_map(map_dir.string(), after);
  PointCloud cloud;
  cloud.points.assign(200, Eigen::Vector3f::Zero());
  const bool pcd = write_pcd((dir.path() / "c.pcd").string(), cloud).ok();
  const bool ply = write_ply((dir.path() / "c.ply").string(), cloud).ok();
  VisualPayload v;
  v.descriptor_cols = 32;
  v.keypoints.resize(100);
  v.descriptors.resize(100 * 32);
  const bool bin = write_visual_payload((dir.path() / "v.bin").string(), v).ok();
  ::setrlimit(RLIMIT_FSIZE, &old);
  std::signal(SIGXFSZ, handler);
  EXPECT_FALSE(w.ok());
  EXPECT_FALSE(pcd);
  EXPECT_FALSE(ply);
  EXPECT_FALSE(bin);
  const auto r = read_map(map_dir.string());
  ASSERT_TRUE(r.ok()) << r.error().message;
  EXPECT_TRUE(r.value() == before);
}

// A map's folder that is a link is written through it: the folder it names has the new map, not
// the old one with the link replaced (audit MAPA-12).
TEST(MapIo, AMapIsSavedThroughALink) {
  TempDir dir;
  ASSERT_TRUE(write_map((dir.path() / "big" / "map").string(), make_map(7)).ok());
  fs::create_directory_symlink(dir.path() / "big" / "map", dir.path() / "link");
  const MapData after = make_map(8);
  const auto w = write_map((dir.path() / "link").string(), after);
  ASSERT_TRUE(w.ok()) << w.error().message;
  EXPECT_TRUE(fs::is_symlink(dir.path() / "link"));
  const auto r = read_map((dir.path() / "big" / "map").string());
  ASSERT_TRUE(r.ok()) << r.error().message;
  EXPECT_TRUE(r.value() == after);
}

// A folder that is a file system of its own (a container's volume) cannot be renamed: the map is
// written inside it and moved in entry by entry (audit MAPA-08: the save failed and the map
// written was deleted). A fresh file system's lost+found is no other content; a run killed
// halfway leaves the map before, which the next write puts back first.
TEST(MapIo, AMapIsSavedWhereAFileSystemIsMounted) {
  struct Mounted {
    Mounted() { detail::write_map_mounted = true; }
    ~Mounted() { detail::write_map_mounted = false; }
  } mounted;
  TempDir dir;
  const fs::path map_dir = dir.path() / "map";
  fs::create_directories(map_dir / "lost+found");
  const auto saved_is = [&](const MapData& m) {
    const auto r = read_map(map_dir.string());
    ASSERT_TRUE(r.ok()) << r.error().message;
    EXPECT_TRUE(r.value() == m);
    EXPECT_EQ(leftovers(map_dir), 0);
  };
  const MapData first = make_map(7);
  auto w = write_map(map_dir.string(), first);
  ASSERT_TRUE(w.ok()) << w.error().message;
  saved_is(first);
  EXPECT_TRUE(fs::exists(map_dir / "lost+found"));
  std::ofstream(map_dir / "anchors.yaml") << "anchors: []\n";
  MapData second = make_map(8);
  second.floors.pop_back();
  second.transitions.clear();
  w = write_map(map_dir.string(), second);
  ASSERT_TRUE(w.ok()) << w.error().message;
  saved_is(second);
  EXPECT_FALSE(fs::exists(map_dir / "floor_001"));
  EXPECT_TRUE(fs::exists(map_dir / "anchors.yaml"));
  // A failure before the swap, and a run killed in the middle of it.
  detail::write_map_before_swap = [] { throw std::runtime_error("killed"); };
  EXPECT_FALSE(write_map(map_dir.string(), first).ok());
  saved_is(second);
  const fs::path old = map_dir / ".map.old-1-0";
  fs::create_directories(old);
  fs::rename(map_dir / "manifest.yaml", old / "manifest.yaml");
  fs::rename(map_dir / "floor_000", old / "floor_000");
  fs::create_directories(map_dir / "floor_000" / "clouds");  // the new map's, half in
  EXPECT_FALSE(read_map(map_dir.string()).ok());
  EXPECT_FALSE(write_map(map_dir.string(), first).ok());
  detail::write_map_before_swap = nullptr;
  saved_is(second);
}

// A directory that holds something else is not a map to replace.
TEST(MapIo, ADirectoryThatHoldsNoMapIsNotOverwritten) {
  TempDir dir;
  std::ofstream(dir.path() / "notes.txt") << "mine\n";
  const auto w = write_map(dir.str(), make_map(7));
  ASSERT_FALSE(w.ok());
  EXPECT_NE(w.error().message.find("not a map"), std::string::npos) << w.error().message;
  EXPECT_TRUE(fs::exists(dir.path() / "notes.txt"));
  EXPECT_FALSE(fs::exists(dir.path() / "manifest.yaml"));
}

namespace {
std::vector<std::string> lines_of(const fs::path& p) {
  std::ifstream in(p);
  std::vector<std::string> out;
  for (std::string l; std::getline(in, l);) out.push_back(l);
  return out;
}
void write_lines(const fs::path& p, const std::vector<std::string>& lines) {
  std::ofstream out(p);
  for (const auto& l : lines) out << l << "\n";
}
}  // namespace

// A map damaged after it was written (a copy cut short, two saves mixed, an edit) is refused with
// the file named, not read as a valid map the tools then use (audit ROB-07).
TEST(MapIo, AMapWhoseFilesDisagreeIsRefused) {
  const MapData original = make_map(7);
  const auto damaged = [&](const std::function<void(const fs::path&)>& damage) {
    TempDir dir;
    const fs::path m = dir.path() / "map";
    EXPECT_TRUE(write_map(m.string(), original).ok());
    damage(m);
    const auto r = read_map(m.string());
    return r.ok() ? std::string() : r.error().message;
  };
  const fs::path kfs = fs::path("floor_001") / "keyframes.csv";
  // A row lost: the manifest counts the floor's keyframes.
  std::string why = damaged([&](const fs::path& m) {
    auto l = lines_of(m / kfs);
    l.pop_back();
    write_lines(m / kfs, l);
  });
  EXPECT_NE(why.find("keyframes.csv has 4"), std::string::npos) << why;
  // A cloud of a keyframe that is not there (left by another map).
  why = damaged([](const fs::path& m) {
    fs::copy_file(m / "floor_001" / "clouds" / "100.pcd", m / "floor_001" / "clouds" / "999.pcd");
  });
  EXPECT_NE(why.find("999.pcd: keyframe 999 is not in keyframes.csv"), std::string::npos) << why;
  // A keyframe twice.
  why = damaged([&](const fs::path& m) {
    auto l = lines_of(m / kfs);
    l[2] = l[1];
    write_lines(m / kfs, l);
  });
  EXPECT_NE(why.find("listed twice"), std::string::npos) << why;
  // A pose that is not a number: x of the first keyframe.
  why = damaged([&](const fs::path& m) {
    auto l = lines_of(m / kfs);
    size_t at = 0;
    for (int c = 0; c < 3; ++c) at = l[1].find(',', at) + 1;  // id, stamp, session
    l[1].replace(at, l[1].find(',', at) - at, "nan");
    write_lines(m / kfs, l);
  });
  EXPECT_NE(why.find("not a finite number"), std::string::npos) << why;
  // A quaternion that is no rotation.
  why = damaged([&](const fs::path& m) {
    auto l = lines_of(m / kfs);
    l[1] = l[1].substr(0, l[1].rfind(',')) + ",3";
    write_lines(m / kfs, l);
  });
  EXPECT_NE(why.find("no unit quaternion"), std::string::npos) << why;
  // An edge to a keyframe the floor does not have.
  why = damaged([](const fs::path& m) {
    const fs::path e = m / "floor_001" / "edges.csv";
    auto l = lines_of(e);
    l[1].replace(l[1].find(",100,"), 5, ",777,");
    write_lines(e, l);
  });
  EXPECT_NE(why.find("keyframe 777"), std::string::npos) << why;
  // A transition's height that is not a number.
  why = damaged([](const fs::path& m) {
    std::ifstream in(m / "transitions.yaml");
    std::string t((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    const size_t at = t.find("delta_z: ");
    t.replace(at + 9, t.find('\n', at) - at - 9, ".nan");
    std::ofstream(m / "transitions.yaml") << t;
  });
  EXPECT_NE(why.find("finite"), std::string::npos) << why;
  const auto edited = [](const fs::path& file, const std::string& key, const std::string& value) {
    std::ifstream in(file);
    std::string t((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    in.close();
    const size_t at = t.find(key);
    ASSERT_NE(at, std::string::npos) << key;
    t.replace(at + key.size(), t.find('\n', at) - at - key.size(), value);
    std::ofstream(file) << t;
  };
  // A floor's gravity or height that is not a number.
  for (const char* key : {"gravity: ", "altitude_m: "}) {
    why = damaged([&](const fs::path& m) {
      edited(m / "floor_001" / "metadata.yaml", key, key[0] == 'g' ? "[0, .nan, -1]" : ".inf");
    });
    EXPECT_NE(why.find("not finite"), std::string::npos) << key << why;
  }
  // An edge of a type there is none of.
  why = damaged([](const fs::path& m) {
    const fs::path e = m / "floor_001" / "edges.csv";
    auto l = lines_of(e);
    l[1] = "bogus" + l[1].substr(l[1].find(','));
    write_lines(e, l);
  });
  EXPECT_NE(why.find("\"bogus\" is no type of edge"), std::string::npos) << why;
  // A transition from a keyframe that is not there; one to a floor that is not is right: a floor
  // left without keyframes is not saved.
  why = damaged([&](const fs::path& m) { edited(m / "transitions.yaml", "kf_after: ", "999999"); });
  EXPECT_NE(why.find("keyframe 999999 is not in the map"), std::string::npos) << why;
  why = damaged([&](const fs::path& m) {
    edited(m / "transitions.yaml", "kf_after: ", "999999");
    edited(m / "transitions.yaml", "to: ", "77");
  });
  EXPECT_EQ(why, "");
}

// ADR-0284: a file or a row gone leaves a map whose other files still agree, and the run that went
// on with it, or the fusion, had half a floor without a word (audit M3). The manifest counts what
// it was written with; a map written before counts only its keyframes.
TEST(MapIo, AMapThatLacksWhatItWasWrittenWithIsRefused) {
  MapData original = make_map(7);
  FloorData& f = original.floors[1];
  f.depth_clouds[101] = f.clouds.at(101);
  f.revisits.push_back({5, 101, Eigen::Vector3d(1, 2, 3), Eigen::Quaterniond::Identity()});
  f.unreliable[102] = "lost";
  const auto reading = [&](const std::function<void(const fs::path&)>& damage, bool old = false) {
    TempDir dir;
    const fs::path m = dir.path() / "map";
    EXPECT_TRUE(write_map(m.string(), original).ok());
    if (old) {
      auto l = lines_of(m / "manifest.yaml");
      const auto counted = [](const std::string& s) {
        for (const char* k : {"edges:", "clouds:", "visual:", "lidar:", "revisits:", "gps:",
                              "unreliable:", "floor_cloud:", "_count:"})
          if (s.find(k) != std::string::npos) return true;
        return false;
      };
      l.erase(std::remove_if(l.begin(), l.end(), counted), l.end());
      write_lines(m / "manifest.yaml", l);
    }
    damage(m);
    const auto r = read_map(m.string());
    return r.ok() ? std::string() : r.error().message;
  };
  EXPECT_EQ(reading([](const fs::path&) {}), "");
  const fs::path floor = "floor_001";
  const auto last_line = [](const fs::path& file) {
    auto l = lines_of(file);
    l.pop_back();
    write_lines(file, l);
  };
  const auto gone = [&](const char* file) {
    return
        [&, file](const fs::path& m) { EXPECT_GT(fs::remove_all(m / floor / file), 0u) << file; };
  };
  const std::vector<std::pair<std::string, std::function<void(const fs::path&)>>> cases = {
      {"5 clouds, the map has 4", gone("clouds/103.pcd")},
      {"5 clouds, the map has 0", gone("clouds")},
      {"1 depth_clouds, the map has 0", gone("depth_clouds")},
      {"1 visual, the map has 0", gone("visual/100.bin")},
      {"1 lidar, the map has 0", gone("lidar/101.bin")},
      {"1 floor_cloud, the map has 0", gone("floor_cloud.pcd")},
      {"1 revisits, the map has 0", gone("revisits.csv")},
      {"1 unreliable, the map has 0", gone("unreliable.csv")},
      {"2 edges, the map has 1", [&](const fs::path& m) { last_line(m / floor / "edges.csv"); }},
      {"2 transitions, transitions.yaml has 0",
       [](const fs::path& m) { std::ofstream(m / "transitions.yaml") << "transitions: []\n"; }},
  };
  for (const auto& [said, damage] : cases) {
    EXPECT_NE(reading(damage).find(said), std::string::npos) << said << ": " << reading(damage);
    EXPECT_EQ(reading(damage, /*old=*/true), "") << said;
  }
  // The manifest itself, without its last floor.
  const std::string why = reading([](const fs::path& m) {
    auto l = lines_of(m / "manifest.yaml");
    while (l.back().find("id: 1") == std::string::npos) l.pop_back();
    l.pop_back();
    write_lines(m / "manifest.yaml", l);
  });
  EXPECT_NE(why.find("1 floors of 2"), std::string::npos) << why;
}

// ADR-0283: a map saved while the robot was between floors says so; one that was not, nothing.
TEST(MapIo, AMapSavedDuringAFloorChangeSaysSo) {
  for (const bool open : {false, true}) {
    TempDir dir;
    MapData m = make_map(3);
    m.floor_change_open = open;
    ASSERT_TRUE(write_map(dir.str(), m).ok());
    const auto l = lines_of(dir.path() / "manifest.yaml");
    EXPECT_EQ(std::any_of(l.begin(), l.end(),
                          [](const std::string& s) {
                            return s.find("floor_change_open: true") != std::string::npos;
                          }),
              open);
    const auto r = read_map(dir.str());
    ASSERT_TRUE(r.ok()) << r.error().message;
    EXPECT_EQ(r.value().floor_change_open, open);
  }
}

TEST(MapIo, LayoutMatchesSpec) {
  TempDir dir;
  ASSERT_TRUE(write_map(dir.str(), make_map(1)).ok());
  for (const char* p : {"manifest.yaml", "profile.yaml", "transitions.yaml",
                        "floor_000/metadata.yaml", "floor_000/keyframes.csv", "floor_000/edges.csv",
                        "floor_000/clouds/0.pcd", "floor_000/visual/0.bin", "floor_000/lidar/1.bin",
                        "floor_000/floor_cloud.pcd", "floor_001/metadata.yaml"}) {
    EXPECT_TRUE(fs::exists(dir.path() / p)) << p;
  }
}

TEST(MapIo, MapsSavedBeforeTheRenameStillLoad) {
  // 0.2.x wrote `easyslam_version` in the manifest; nothing else in the format changed.
  TempDir dir;
  const MapData original = make_map(3);
  ASSERT_TRUE(write_map(dir.str(), original).ok());
  std::string manifest;
  {
    std::ifstream in(dir.path() / "manifest.yaml");
    manifest.assign(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
  }
  const auto at = manifest.find("strataslam_version");
  ASSERT_NE(at, std::string::npos);
  manifest.replace(at, std::string("strataslam_version").size(), "easyslam_version");
  std::ofstream(dir.path() / "manifest.yaml") << manifest;
  const auto r = read_map(dir.str());
  ASSERT_TRUE(r.ok()) << r.error().message;
  EXPECT_TRUE(r.value() == original);
}

// The calibration the run used goes with the map (ADR-0102, audit FUS-12), and comes back; a map
// without it, from before, reads with none; saved again without one, the old file goes.
TEST(MapIo, TheCalibrationTheRunUsedIsSavedWithTheMap) {
  TempDir dir;
  MapData original = make_map(2);
  original.calibration_yaml = "extrinsics:\n  base_imu: {xyz: [0, 0, 0.2], rpy_deg: [0, 0, 90]}\n";
  ASSERT_TRUE(write_map(dir.str(), original).ok());
  EXPECT_TRUE(fs::exists(dir.path() / "calibration.yaml"));
  const auto r = read_map(dir.str());
  ASSERT_TRUE(r.ok()) << r.error().message;
  EXPECT_EQ(r.value().calibration_yaml, original.calibration_yaml);
  EXPECT_TRUE(r.value() == original);
  original.calibration_yaml.clear();
  ASSERT_TRUE(write_map(dir.str(), original).ok());
  EXPECT_FALSE(fs::exists(dir.path() / "calibration.yaml"));
  const auto old = read_map(dir.str());
  ASSERT_TRUE(old.ok()) << old.error().message;
  EXPECT_TRUE(old.value().calibration_yaml.empty());
}

TEST(MapIo, KeyframeCloudsWithoutAFrameAreThoseOfOlderMapsInTheSensorFrame) {
  TempDir dir;
  const MapData original = make_map(1);
  ASSERT_TRUE(write_map(dir.str(), original).ok());
  const fs::path meta = dir.path() / "floor_000" / "metadata.yaml";
  std::string text;
  {
    std::ifstream in(meta);
    text.assign(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
  }
  const auto at = text.find("cloud_frame: base");
  ASSERT_NE(at, std::string::npos);
  // Written before the field: the clouds are in the sensor frame.
  std::ofstream(meta) << text.substr(0, at) +
                             text.substr(at + std::string("cloud_frame: base").size());
  auto r = read_map(dir.str());
  ASSERT_TRUE(r.ok()) << r.error().message;
  EXPECT_EQ(r.value().floors[0].metadata.cloud_frame, "sensor");
  // Any other frame is an error, not a guess.
  std::ofstream(meta) << text.substr(0, at) + "cloud_frame: lidar" +
                             text.substr(at + std::string("cloud_frame: base").size());
  r = read_map(dir.str());
  ASSERT_FALSE(r.ok());
  EXPECT_NE(r.error().message.find("cloud_frame"), std::string::npos) << r.error().message;
}

TEST(MapIo, TheBuildingAsTheOdometryLeftItIsSavedWithTheFloors) {
  TempDir dir;
  MapData m = make_map(5);
  m.floors[0].metadata.placement = Eigen::Vector4d(0, 0, 0, 0);
  m.floors[1].metadata.placement = Eigen::Vector4d(M_PI / 2, 1, 2, 3);
  ASSERT_TRUE(write_map(dir.str(), m).ok());
  const auto r = read_map(dir.str());
  ASSERT_TRUE(r.ok()) << r.error().message;
  EXPECT_TRUE(r.value() == m);
  // global_cloud.pcd: every floor cloud placed by its placement (floor 1 turned 90 deg, moved).
  const auto global = read_pcd((dir.path() / "global_cloud.pcd").string());
  ASSERT_TRUE(global.ok());
  const auto& c0 = *m.floors[0].floor_cloud;
  const auto& c1 = *m.floors[1].floor_cloud;
  ASSERT_EQ(global.value().points.size(), c0.points.size() + c1.points.size());
  EXPECT_TRUE(global.value().points[0].isApprox(c0.points[0]));
  const Eigen::Vector3f p = c1.points[0];
  EXPECT_TRUE(global.value().points[c0.points.size()].isApprox(
      Eigen::Vector3f(-p.y() + 1, p.x() + 2, p.z() + 3), 1e-5f));
  // Each point says its floor (ADR-0193).
  ASSERT_EQ(global.value().floor.size(), global.value().points.size());
  EXPECT_EQ(global.value().floor.front(), 0);
  EXPECT_EQ(global.value().floor.back(), 1);
  // Saved again with a floor that has no placement: no building to place, and none left behind.
  m.floors[1].metadata.placement.reset();
  ASSERT_TRUE(write_map(dir.str(), m).ok());
  EXPECT_FALSE(fs::exists(dir.path() / "global_cloud.pcd"));
}

TEST(MapIo, FloorsWithoutAPlacementAreThoseOfOlderMaps) {
  TempDir dir;
  MapData original = make_map(1);
  original.floors[0].metadata.placement = Eigen::Vector4d(0.5, 1, 2, 3);
  ASSERT_TRUE(write_map(dir.str(), original).ok());
  const fs::path meta = dir.path() / "floor_000" / "metadata.yaml";
  std::string text;
  {
    std::ifstream in(meta);
    text.assign(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
  }
  const auto at = text.find("placement:");
  ASSERT_NE(at, std::string::npos);
  std::ofstream(meta) << text.substr(0, at);  // the last field: written before it existed
  auto r = read_map(dir.str());
  ASSERT_TRUE(r.ok()) << r.error().message;
  EXPECT_FALSE(r.value().floors[0].metadata.placement);
  std::ofstream(meta) << text.substr(0, at) + "placement: [1, 2]\n";
  r = read_map(dir.str());
  ASSERT_FALSE(r.ok());
  EXPECT_NE(r.error().message.find("placement"), std::string::npos) << r.error().message;
}

// Where a transition is on the plan and its keyframes on the way (ADR-0193) are saved exactly; a
// map written before them has none, and a position that is not finite is refused.
TEST(MapIo, ATransitionsPlacesOnThePlanAreSavedAndOlderMapsHaveNone) {
  TempDir dir;
  MapData m = make_map(2);
  m.transitions[0].at_from = std::array<double, 3>{1.0 / 3.0, -2.25, 0.125};
  m.transitions[0].at_to = std::array<double, 3>{4.5, 0.0, 3.0625};
  m.transitions[0].transit = {7, 8, 9};
  ASSERT_TRUE(write_map(dir.str(), m).ok());
  auto r = read_map(dir.str());
  ASSERT_TRUE(r.ok()) << r.error().message;
  EXPECT_TRUE(r.value() == m);
  EXPECT_EQ((*r.value().transitions[0].at_from)[0], 1.0 / 3.0);
  EXPECT_EQ(r.value().transitions[0].transit, (std::vector<KeyframeId>{7, 8, 9}));
  EXPECT_FALSE(r.value().transitions[1].at_to);
  EXPECT_TRUE(r.value().transitions[1].transit.empty());
  m.transitions[0].at_to = std::array<double, 3>{std::nan(""), 0.0, 0.0};
  ASSERT_TRUE(write_map(dir.str(), m).ok());
  EXPECT_FALSE(read_map(dir.str()).ok());
}

// The keyframes the odometry did not track well (ADR-0193) are saved; a state of another name or a
// keyframe the floor does not have is refused, and a map written before has none.
TEST(MapIo, TheKeyframesTrackedBadlyAreSaved) {
  TempDir dir;
  MapData m = make_map(2);
  ASSERT_GE(m.floors[0].keyframes.size(), 2u);
  const KeyframeId a = m.floors[0].keyframes[0].id, b = m.floors[0].keyframes[1].id;
  m.floors[0].unreliable = {{a, "degraded"}, {b, "lost"}};
  ASSERT_TRUE(write_map(dir.str(), m).ok());
  auto r = read_map(dir.str());
  ASSERT_TRUE(r.ok()) << r.error().message;
  EXPECT_TRUE(r.value() == m);
  EXPECT_TRUE(r.value().floors[1].unreliable.empty());
  EXPECT_FALSE(fs::exists(dir.path() / "floor_001" / "unreliable.csv"));
  const fs::path csv = dir.path() / "floor_000" / "unreliable.csv";
  std::ofstream(csv) << "keyframe,state\n" << a << ",shaky\n";
  EXPECT_FALSE(read_map(dir.str()).ok());
  std::ofstream(csv) << "keyframe,state\n999999,lost\n";
  r = read_map(dir.str());
  ASSERT_FALSE(r.ok());
  EXPECT_NE(r.error().message.find("unreliable.csv: keyframe 999999"), std::string::npos)
      << r.error().message;
}

// A floor the run did not place and the point where the body was blind across the turn that
// reached it (ADR-0170) are saved exactly; a map written before them has every floor placed and
// no blind point.
TEST(MapIo, AFloorNotPlacedAndTheBlindPointAreSavedAndOlderMapsHaveNeither) {
  TempDir dir;
  MapData m = make_map(2);
  m.floors[1].metadata.placed = false;
  m.transitions[0].blind_point = std::array<double, 3>{1.0 / 3.0, -2.25, 0.125};
  m.transitions[0].blind_reach_m = 6.875;
  ASSERT_TRUE(write_map(dir.str(), m).ok());
  auto r = read_map(dir.str());
  ASSERT_TRUE(r.ok()) << r.error().message;
  EXPECT_TRUE(r.value() == m);
  EXPECT_FALSE(r.value().floors[1].metadata.placed);
  ASSERT_TRUE(r.value().transitions[0].blind_point);
  EXPECT_EQ((*r.value().transitions[0].blind_point)[0], 1.0 / 3.0);
  EXPECT_EQ(r.value().transitions[0].blind_reach_m, 6.875);
  EXPECT_FALSE(r.value().transitions[1].blind_point);

  const auto strip = [](const fs::path& p, const std::string& key) {
    std::ifstream in(p);
    std::string text, line, out;
    while (std::getline(in, line))
      if (line.find(key) == std::string::npos) out += line + "\n";
    in.close();
    std::ofstream(p) << out;
  };
  strip(dir.path() / "floor_001" / "metadata.yaml", "placed:");
  strip(dir.path() / "transitions.yaml", "blind_");
  r = read_map(dir.str());
  ASSERT_TRUE(r.ok()) << r.error().message;
  EXPECT_TRUE(r.value().floors[1].metadata.placed);
  EXPECT_FALSE(r.value().transitions[0].blind_point);
  EXPECT_EQ(r.value().transitions[0].blind_reach_m, 0.0);

  // A blind point is three coordinates; anything else is an error, not a guess.
  m.transitions[0].blind_point.reset();
  ASSERT_TRUE(write_map(dir.str(), m).ok());
  {
    std::ifstream in(dir.path() / "transitions.yaml");
    std::string text((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    in.close();
    const auto at = text.find("relative:");
    ASSERT_NE(at, std::string::npos);
    std::ofstream(dir.path() / "transitions.yaml")
        << text.substr(0, at) + "blind_point: [1, 2]\n    " + text.substr(at);
  }
  r = read_map(dir.str());
  ASSERT_FALSE(r.ok());
  EXPECT_NE(r.error().message.find("blind_point"), std::string::npos) << r.error().message;
}

// What measured an elevator's height is saved with it; a map without it, or with a source this
// version does not know, says nothing.
TEST(MapIo, WhatMeasuredAnElevatorsHeightIsSavedAndIsOptional) {
  TempDir dir;
  MapData m = make_map(2);
  const fs::path file = dir.path() / "transitions.yaml";
  const auto text = [&] {
    std::ifstream in(file);
    return std::string((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
  };
  ASSERT_TRUE(write_map(dir.str(), m).ok());
  EXPECT_EQ(text().find("height_source"), std::string::npos);
  for (HeightSource s : {HeightSource::Imu, HeightSource::Barometer}) {
    m.transitions[0].height_source = s;
    ASSERT_TRUE(write_map(dir.str(), m).ok());
    const auto r = read_map(dir.str());
    ASSERT_TRUE(r.ok()) << r.error().message;
    EXPECT_TRUE(r.value() == m);
    EXPECT_EQ(r.value().transitions[0].height_source, s);
  }
  std::string later = text();
  const std::string known = "height_source: barometer";
  ASSERT_NE(later.find(known), std::string::npos);
  later.replace(later.find(known), known.size(), "height_source: sonar");
  std::ofstream(file) << later;
  const auto r = read_map(dir.str());
  ASSERT_TRUE(r.ok()) << r.error().message;
  EXPECT_EQ(r.value().transitions[0].height_source, HeightSource::Unknown);
}

// A floor whose height nothing measured (ADR-0174) is saved so; a map written before the field has
// every floor's height measured.
// Keyframes that are no place (a cabin's, a climb's) are saved so, and a map without the field has
// none (re-audit CIERRE-14, ADR-0179).
TEST(MapIo, KeyframesThatAreNoPlaceAreSavedSo) {
  TempDir dir;
  MapData m = make_map(2);
  m.floors[1].metadata.not_places = {m.floors[1].keyframes.front().id};
  ASSERT_TRUE(write_map(dir.str(), m).ok());
  auto r = read_map(dir.str());
  ASSERT_TRUE(r.ok()) << r.error().message;
  EXPECT_TRUE(r.value() == m);
  EXPECT_TRUE(r.value().floors[0].metadata.not_places.empty());
  EXPECT_EQ(r.value().floors[1].metadata.not_places, m.floors[1].metadata.not_places);
  std::ifstream in(dir.path() / "floor_000" / "metadata.yaml");
  const std::string text((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
  EXPECT_EQ(text.find("not_places"), std::string::npos);  // written only when some are
}

TEST(MapIo, AFloorOfUnknownHeightIsSavedAndOlderMapsHaveNone) {
  TempDir dir;
  MapData m = make_map(2);
  m.floors[1].metadata.height_known = false;
  ASSERT_TRUE(write_map(dir.str(), m).ok());
  auto r = read_map(dir.str());
  ASSERT_TRUE(r.ok()) << r.error().message;
  EXPECT_TRUE(r.value() == m);
  EXPECT_TRUE(r.value().floors[0].metadata.height_known);
  EXPECT_FALSE(r.value().floors[1].metadata.height_known);
  {
    std::ifstream in(dir.path() / "floor_000" / "metadata.yaml");
    const std::string text((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    EXPECT_EQ(text.find("height_known"), std::string::npos);  // written only when false
  }
  const fs::path p = dir.path() / "floor_001" / "metadata.yaml";
  std::string out;
  {
    std::ifstream in(p);
    std::string line;
    while (std::getline(in, line))
      if (line.find("height_known:") == std::string::npos) out += line + "\n";
  }
  std::ofstream(p) << out;
  r = read_map(dir.str());
  ASSERT_TRUE(r.ok()) << r.error().message;
  EXPECT_TRUE(r.value().floors[1].metadata.height_known);
}

TEST(MapIo, UnknownFormatVersionIsRejected) {
  TempDir dir;
  ASSERT_TRUE(write_map(dir.str(), make_map(1)).ok());
  std::ofstream(dir.path() / "manifest.yaml")
      << "strataslam_version: x\nformat_version: 99\nfloors: []\n";
  const auto r = read_map(dir.str());
  ASSERT_FALSE(r.ok());
  EXPECT_EQ(r.error().message, "unsupported map format version 99 (supported: 1)");
}

TEST(MapIo, BinaryHeaderVersionAndMagicChecked) {
  TempDir dir;
  VisualPayload v;
  v.descriptor_cols = 1;
  v.keypoints = {{1, 2, 3, 4}};
  v.descriptors = {7};
  const std::string p = dir.str() + "/v.bin";
  ASSERT_TRUE(write_visual_payload(p, v).ok());
  {
    std::fstream f(p, std::ios::in | std::ios::out | std::ios::binary);
    f.seekp(4);
    const uint32_t bad = 42;
    f.write(reinterpret_cast<const char*>(&bad), 4);
  }
  auto r = read_visual_payload(p);
  ASSERT_FALSE(r.ok());
  EXPECT_NE(r.error().message.find("unsupported format version 42"), std::string::npos);
  {
    std::fstream f(p, std::ios::in | std::ios::out | std::ios::binary);
    f.write("XXXX", 4);
  }
  r = read_visual_payload(p);
  ASSERT_FALSE(r.ok());
  EXPECT_NE(r.error().message.find("bad magic"), std::string::npos);
}

TEST(MapIo, TruncatedPayloadIsAnError) {
  TempDir dir;
  LidarPayload l;
  l.rings = 2;
  l.sectors = 2;
  l.scan_context.assign(4, 1.f);
  l.ring_key = {1.f, 2.f};
  const std::string p = dir.str() + "/l.bin";
  ASSERT_TRUE(write_lidar_payload(p, l).ok());
  fs::resize_file(p, fs::file_size(p) - 3);
  EXPECT_FALSE(read_lidar_payload(p).ok());
}

TEST(MapIo, HostileFilesAreErrorsNotCrashes) {
  // Audit AUD-008: a keyframes.csv cut inside its last field used to abort in Eigen's comma
  // initializer; a cloud declaring 4e9 points with 3 bytes of data reserved 48 GB.
  TempDir dir;
  ASSERT_TRUE(write_map(dir.str(), make_map(1)).ok());
  const std::string kf = dir.str() + "/floor_000/keyframes.csv";
  std::ifstream in(kf);
  std::string header, row;
  std::getline(in, header);
  std::getline(in, row);
  in.close();
  for (const std::string& bad :
       {row.substr(0, row.rfind(',') + 1), row.substr(0, row.rfind(',')) + ",x", row + ",1"}) {
    std::ofstream(kf) << header << "\n" << bad << "\n";
    const auto r = read_map(dir.str());
    EXPECT_FALSE(r.ok()) << bad;
  }
  const std::string pcd = dir.str() + "/huge.pcd";
  std::ofstream(pcd) << "# .PCD v0.7\nVERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 "
                        "1\nWIDTH 4000000000\n"
                        "HEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS 4000000000\nDATA binary\nabc";
  auto c = read_pcd(pcd);
  ASSERT_FALSE(c.ok());
  EXPECT_NE(c.error().message.find("truncated"), std::string::npos);
  std::ofstream(pcd) << "# .PCD v0.7\nVERSION 0.7\nFIELDS x y z\nSIZE 8 8 8\nTYPE F F F\nCOUNT 1 1 "
                        "1\nPOINTS 1\nDATA binary\n";
  EXPECT_FALSE(read_pcd(pcd).ok());  // doubles: not the layout this reader understands
  const std::string ply = dir.str() + "/huge.ply";
  std::ofstream(ply)
      << "ply\nformat binary_little_endian 1.0\nelement vertex 4000000000\nproperty float x\n"
         "property float y\nproperty float z\nend_header\nabc";
  EXPECT_FALSE(read_ply(ply).ok());
  std::ofstream(ply) << "ply\nformat binary_little_endian 1.0\nelement vertex lots\nproperty float "
                        "x\nend_header\n";
  EXPECT_FALSE(read_ply(ply).ok());  // a non-numeric count is an error, not an exception
  std::ofstream(ply) << "ply\nformat binary_little_endian 1.0\nelement vertex 1\nproperty double "
                        "x\nproperty double y\n"
                        "property double z\nend_header\n";
  EXPECT_FALSE(read_ply(ply).ok());
}

TEST(MapIo, RejectsInvalidInputs) {
  TempDir dir;
  MapData m = make_map(1);
  m.floors[1].metadata.id = 0;
  EXPECT_FALSE(write_map(dir.str(), m).ok());
  m = make_map(1);
  m.floors[0].metadata.id = -1;
  EXPECT_FALSE(write_map(dir.str(), m).ok());
  EXPECT_FALSE(read_map(dir.str() + "/missing").ok());
}

TEST(Clouds, PcdAndPlyRoundTrip) {
  TempDir dir;
  std::mt19937 rng(3);
  for (bool colored : {false, true}) {
    const PointCloud c = random_cloud(rng, 1000, colored);
    ASSERT_TRUE(write_pcd(dir.str() + "/a.pcd", c).ok());
    ASSERT_TRUE(write_ply(dir.str() + "/a.ply", c).ok());
    const auto p = read_pcd(dir.str() + "/a.pcd");
    const auto y = read_ply(dir.str() + "/a.ply");
    ASSERT_TRUE(p.ok());
    ASSERT_TRUE(y.ok());
    EXPECT_TRUE(p.value() == c);
    EXPECT_TRUE(y.value() == c);
  }
}

// A cloud edited by another program, with points of no place: they leave with their fields, where
// one crashed the node that continued the map (re-audit ROB-03).
TEST(Clouds, PointsOfNoPlaceAreNotRead) {
  TempDir dir;
  std::mt19937 rng(4);
  PointCloud c = random_cloud(rng, 100, true);
  for (size_t i = 0; i < c.points.size(); ++i) c.seen.push_back(static_cast<uint16_t>(i));
  PointCloud whole;
  for (size_t i = 0; i < c.points.size(); ++i) {
    if (i % 10 == 3) {
      c.points[i][static_cast<int>(i / 10) % 3] = i % 20 == 3
                                                      ? std::numeric_limits<float>::quiet_NaN()
                                                      : std::numeric_limits<float>::infinity();
      continue;
    }
    whole.points.push_back(c.points[i]);
    whole.colors.push_back(c.colors[i]);
    whole.seen.push_back(c.seen[i]);
  }
  ASSERT_TRUE(write_pcd(dir.str() + "/a.pcd", c).ok());
  const auto r = read_pcd(dir.str() + "/a.pcd");
  ASSERT_TRUE(r.ok());
  EXPECT_EQ(r.value().points.size(), 90u);
  EXPECT_TRUE(r.value() == whole);
}

// ADR-0193: a map's clouds say of each point its intensity, its floor, the keyframe that saw it
// nearest, how many keyframes saw it and how far; a reader takes the fields it knows in any order
// and skips others.
TEST(Clouds, PcdKeepsWhatTheMapSaysOfEachPoint) {
  TempDir dir;
  std::mt19937 rng(4);
  PointCloud c = random_cloud(rng, 500, true);
  for (size_t i = 0; i < c.points.size(); ++i) {
    c.intensity.push_back(i % 50 == 0 ? std::nanf("") : 0.25f * static_cast<float>(i));
    c.floor.push_back(static_cast<int32_t>(i % 3) - 1);
    c.keyframe.push_back(static_cast<uint32_t>(7 * i));
    c.seen.push_back(static_cast<uint16_t>(1 + i % 40));
    c.range.push_back(0.5f + 0.01f * static_cast<float>(i));
  }
  ASSERT_TRUE(write_pcd(dir.str() + "/m.pcd", c).ok());
  const auto back = read_pcd(dir.str() + "/m.pcd");
  ASSERT_TRUE(back.ok());
  EXPECT_TRUE(back.value() == c);
  PointCloud no_floor = c;
  no_floor.floor.clear();
  no_floor.colors.clear();
  ASSERT_TRUE(write_pcd(dir.str() + "/n.pcd", no_floor).ok());
  EXPECT_TRUE(read_pcd(dir.str() + "/n.pcd").value() == no_floor);
  // Another tool's cloud: intensity between y and z, a normal (skipped), rgb last as PCL's float.
  const std::string other = dir.str() + "/pcl.pcd";
  {
    std::ofstream out(other, std::ios::binary);
    out << "# .PCD v0.7\nVERSION 0.7\nFIELDS x y intensity z normal_x rgb\nSIZE 4 4 4 4 4 4\n"
           "TYPE F F F F F F\nCOUNT 1 1 1 1 1 1\nWIDTH 2\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n"
           "POINTS 2\nDATA binary\n";
    const float a[] = {1, 2, 99, 3, 0.5f}, b[] = {4, 5, 98, 6, 0.5f};
    const uint32_t ca = 0x102030, cb = 0x405060;
    out.write(reinterpret_cast<const char*>(a), 20);
    out.write(reinterpret_cast<const char*>(&ca), 4);
    out.write(reinterpret_cast<const char*>(b), 20);
    out.write(reinterpret_cast<const char*>(&cb), 4);
  }
  const auto o = read_pcd(other);
  ASSERT_TRUE(o.ok()) << o.error().message;
  ASSERT_EQ(o.value().points.size(), 2u);
  EXPECT_EQ(o.value().points[1], Eigen::Vector3f(4, 5, 6));
  EXPECT_EQ(o.value().colors[0], (std::array<uint8_t, 3>{0x10, 0x20, 0x30}));
  EXPECT_EQ(o.value().intensity, (std::vector<float>{99, 98}));
  EXPECT_TRUE(o.value().keyframe.empty());
  PointCloud bad = c;
  bad.seen.pop_back();
  EXPECT_FALSE(write_pcd(dir.str() + "/b.pcd", bad).ok());
  // Appending: a channel both have is kept, one only one has is dropped.
  PointCloud joined = c;
  joined.append(no_floor);
  EXPECT_EQ(joined.points.size(), 1000u);
  EXPECT_EQ(joined.keyframe.size(), 1000u);
  EXPECT_TRUE(joined.floor.empty());
  EXPECT_TRUE(joined.colors.empty());
}

TEST(Clouds, EmptyCloudAndMismatchedColors) {
  TempDir dir;
  PointCloud empty;
  ASSERT_TRUE(write_pcd(dir.str() + "/e.pcd", empty).ok());
  EXPECT_TRUE(read_pcd(dir.str() + "/e.pcd").value() == empty);
  PointCloud bad;
  bad.points.emplace_back(0, 0, 0);
  bad.colors = {{1, 2, 3}, {4, 5, 6}};
  EXPECT_FALSE(write_pcd(dir.str() + "/b.pcd", bad).ok());
  EXPECT_FALSE(write_ply(dir.str() + "/b.ply", bad).ok());
}

// A manifest is checked before any floor is read (audit AUD-035: 100 000 copies of one floor took
// the reader to 11.9 GB and bad_alloc), and its version must be a number (A6-07: missing, -1 or
// "abc" read as "version 0").
TEST(MapIo, HostileManifestsAreRejectedBeforeReadingFloors) {
  TempDir dir;
  ASSERT_TRUE(write_map(dir.str(), make_map(2)).ok());
  const auto with_manifest = [&](const std::string& text) {
    std::ofstream(dir.path() / "manifest.yaml") << text;
    return read_map(dir.str());
  };
  const std::string head = "strataslam_version: x\nformat_version: 1\n";
  std::string many = head + "floors:\n";
  for (int i = 0; i < 100000; ++i) many += "  - {id: 0, dir: floor_000}\n";
  auto r = with_manifest(many);
  ASSERT_FALSE(r.ok());
  EXPECT_NE(r.error().message.find("at most 1000"), std::string::npos) << r.error().message;
  r = with_manifest(head + "floors:\n  - {id: 0, dir: floor_000}\n  - {id: 1, dir: floor_000}\n");
  ASSERT_FALSE(r.ok());
  EXPECT_NE(r.error().message.find("listed twice"), std::string::npos) << r.error().message;
  r = with_manifest(head + "floors: {a: 1}\n");
  EXPECT_FALSE(r.ok());
  for (const char* version : {"", "-1", "abc", "1.5"}) {
    r = with_manifest(std::string("strataslam_version: x\n") +
                      (*version ? std::string("format_version: ") + version + "\n" : "") +
                      "floors: []\n");
    ASSERT_FALSE(r.ok()) << version;
    EXPECT_EQ(r.error().message.find("unsupported map format version 0"), std::string::npos)
        << r.error().message;
  }
  // A floor whose metadata says id -1 (the writer never writes one; A6-02).
  ASSERT_TRUE(write_map(dir.str(), make_map(2)).ok());
  std::string meta;
  {
    std::ifstream in(dir.path() / "floor_001" / "metadata.yaml");
    meta.assign(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
  }
  const auto at = meta.find("id: 1");
  ASSERT_NE(at, std::string::npos) << meta;
  meta.replace(at, 5, "id: -1");
  std::ofstream(dir.path() / "floor_001" / "metadata.yaml") << meta;
  r = read_map(dir.str());
  ASSERT_FALSE(r.ok());
  EXPECT_NE(r.error().message.find("negative floor id"), std::string::npos) << r.error().message;
}

// A planar scanner with a camera keeps each keyframe's depth cloud, coloured, next to its scan
// (ADR-0068): written to depth_clouds/ and read back; a map without them has no such folder.
TEST(MapIo, DepthCloudsAreKeptBesideTheKeyframeClouds) {
  TempDir dir;
  std::mt19937 rng(11);
  MapData m = make_map(5);
  ASSERT_TRUE(write_map(dir.str() + "/without", m).ok());
  EXPECT_FALSE(fs::exists(dir.path() / "without" / "floor_000" / "depth_clouds"));
  m.floors[0].depth_clouds[0] = random_cloud(rng, 300, true);
  m.floors[0].depth_clouds[1] = random_cloud(rng, 200, false);
  m.floors[0].metadata.depth_origin = Eigen::Vector3d(0.05, 0.0, 1.12345678901);
  ASSERT_TRUE(write_map(dir.str() + "/with", m).ok());
  EXPECT_TRUE(fs::exists(dir.path() / "with" / "floor_000" / "depth_clouds" / "0.pcd"));
  const auto r = read_map(dir.str() + "/with");
  ASSERT_TRUE(r.ok()) << r.error().message;
  EXPECT_TRUE(r.value() == m);
  EXPECT_EQ(r.value().floors[0].depth_clouds.at(0).colors.size(), 300u);
}

// ADR-0135: the scans anchored on a keyframe instead of added keep the trajectory whole. Written
// only when there are any; one anchored on a keyframe the floor does not have is an error.
TEST(MapIo, TheRouteDrivenAgainIsSavedBesideTheKeyframes) {
  TempDir dir;
  MapData m = make_map(5);
  ASSERT_TRUE(write_map(dir.str() + "/without", m).ok());
  EXPECT_FALSE(fs::exists(dir.path() / "without" / "floor_000" / "revisits.csv"));
  const KeyframeId anchor = m.floors[0].keyframes.front().id;
  RevisitRecord r;
  r.stamp_ns = 1'234'567'890'123LL;
  r.anchor = anchor;
  r.t = Eigen::Vector3d(1.25, -0.5, 0.123456789012);
  r.q = Eigen::Quaterniond(Eigen::AngleAxisd(0.3, Eigen::Vector3d::UnitZ()));
  m.floors[0].revisits = {r, r};
  m.floors[0].revisits[1].stamp_ns += 100'000'000;
  ASSERT_TRUE(write_map(dir.str() + "/with", m).ok());
  EXPECT_TRUE(fs::exists(dir.path() / "with" / "floor_000" / "revisits.csv"));
  const auto back = read_map(dir.str() + "/with");
  ASSERT_TRUE(back.ok()) << back.error().message;
  EXPECT_TRUE(back.value() == m);
  m.floors[0].revisits[1].anchor = 999'999;
  ASSERT_TRUE(write_map(dir.str() + "/unknown", m).ok());
  const auto bad = read_map(dir.str() + "/unknown");
  ASSERT_FALSE(bad.ok());
  EXPECT_NE(bad.error().message.find("revisits.csv: keyframe 999999 is not in keyframes.csv"),
            std::string::npos)
      << bad.error().message;
}

// What a saved transition says of the turn across it (ADR-0168): an Unknown one nothing measured,
// and one whose heading is known to 90 deg or worse (a camera blind in a turn without a gyroscope)
// is no measure of it either.
TEST(TransitionRecord, ItsHeadingIsKnownOnlyWhenASensorMeasuredTheTurn) {
  TransitionRecord t;
  t.type = TransitionType::Ramp;
  t.covariance = Eigen::Vector4d(0.15 * 0.15, 0.25, 0.25, 0.0225).asDiagonal();
  EXPECT_TRUE(t.heading_known());
  t.covariance(0, 0) = M_PI * M_PI;
  EXPECT_FALSE(t.heading_known());
  t.covariance(0, 0) = 0.03 * 0.03;
  t.type = TransitionType::Unknown;
  EXPECT_FALSE(t.heading_known());
}
