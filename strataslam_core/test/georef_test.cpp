#include <gtest/gtest.h>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <random>
#include <string>
#include <vector>

#include "ray_world.hpp"
#include "strataslam/common/version.hpp"
#include "strataslam/config/config.hpp"
#include "strataslam/fusion/fusion.hpp"
#include "strataslam/geo/geodesy.hpp"
#include "strataslam/geo/georeference.hpp"
#include "strataslam/io/map_io.hpp"
#include "strataslam/pipeline/slam_system.hpp"

using namespace strataslam;
namespace fs = std::filesystem;

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg = kPi / 180.0;

struct Reference {
  double lat, lon, alt;
  int epsg;
  double easting, northing, x, y, z;
};
// From pyproj 3.6 (EPSG:4979 -> 4978 and 4326 -> the UTM zone).
const Reference kReferences[] = {
    {40.2840102, -3.8215029, 712.021, 32630, 430167.7437, 4459604.0528, 4862085.3748, -324772.1732,
     4102553.3903},
    {1.3483, 103.6831, 30.0, 32648, 353489.3291, 149067.5608, -1508350.4602, 6195443.5018,
     149074.5187},
    {-33.8688, 151.2093, 50.0, 32756, 334368.6336, 6250948.3454, -4646087.6559, 2553226.3367,
     -3534400.2526},
    {78.2232, 15.6267, 10.0, 32633, 514278.7151, 8683355.4695, 1257701.1973, 351788.3476,
     6222079.8351},
    {40.0, -3.0001, 0.0, 32630, 499991.4640, 4427757.2187, 4886001.8674, -256073.0585,
     4077985.5722},
};

}  // namespace

TEST(Geodesy, EarthCentredAndUtmCoordinatesAreProjs) {
  for (const Reference& r : kReferences) {
    const Geodetic g{r.lat, r.lon, r.alt};
    const Eigen::Vector3d e = geodetic_to_ecef(g);
    EXPECT_NEAR((e - Eigen::Vector3d(r.x, r.y, r.z)).norm(), 0.0, 1e-3) << r.lat;
    const Geodetic back = ecef_to_geodetic(e);
    EXPECT_NEAR(back.latitude_deg, r.lat, 1e-9);
    EXPECT_NEAR(back.longitude_deg, r.lon, 1e-9);
    EXPECT_NEAR(back.altitude_m, r.alt, 1e-4);
    const Utm u = to_utm(g);
    EXPECT_EQ(u.epsg, r.epsg);
    EXPECT_NEAR(u.easting, r.easting, 2e-3) << r.lat;
    EXPECT_NEAR(u.northing, r.northing, 2e-3) << r.lat;
  }
}

TEST(Geodesy, EastNorthUpIsTheTangentPlane) {
  const Geodetic ref{40.2840102, -3.8215029, 712.0};
  // 1 km east and north, 10 m up, and back.
  const Eigen::Vector3d enu(1000.0, 1000.0, 10.0);
  const Geodetic p = enu_to_geodetic(ref, enu);
  EXPECT_NEAR((geodetic_to_enu(ref, p) - enu).norm(), 0.0, 1e-6);
  EXPECT_GT(p.latitude_deg, ref.latitude_deg);
  EXPECT_GT(p.longitude_deg, ref.longitude_deg);
  // A point straight above is up only.
  const Eigen::Vector3d up = geodetic_to_enu(ref, {ref.latitude_deg, ref.longitude_deg, 812.0});
  EXPECT_NEAR(up.head<2>().norm(), 0.0, 1e-6);
  EXPECT_NEAR(up.z(), 100.0, 1e-6);
}

namespace {

const Geodetic kOrigin{40.2840102, -3.8215029, 712.0};
constexpr double kHeadingDeg = 30.0;

/// A floor's run around a circle (20 m radius about (10, 5)) at 1 m/s from `t0` s, a keyframe a
/// second, the robot facing along it; `skip` leaves out the keyframes in [skip.first, skip.second)
/// s.
std::vector<KeyframeRecord> circle(double t0, double seconds, KeyframeId first_id,
                                   std::pair<double, double> skip = {-1, -1}) {
  std::vector<KeyframeRecord> out;
  for (int k = 0; k <= static_cast<int>(seconds); ++k) {
    if (k >= skip.first && k < skip.second) continue;
    const double a = 0.05 * k;
    KeyframeRecord r;
    r.id = first_id + static_cast<KeyframeId>(k);
    r.stamp_ns = static_cast<Timestamp>((t0 + k) * 1e9);
    r.t = Eigen::Vector3d(10.0 + 20.0 * std::cos(a), 5.0 + 20.0 * std::sin(a), 0.0);
    r.q = Eigen::Quaterniond(Eigen::AngleAxisd(a + kPi / 2, Eigen::Vector3d::UnitZ()));
    out.push_back(r);
  }
  return out;
}

/// Where the antenna was on the floor at `t` s of a circle run started at `t0`.
Eigen::Vector3d antenna_at(double t, double t0, const Eigen::Vector3d& antenna) {
  const double a = 0.05 * (t - t0);
  return Eigen::Vector3d(10.0 + 20.0 * std::cos(a), 5.0 + 20.0 * std::sin(a), 0.0) +
         Eigen::AngleAxisd(a + kPi / 2, Eigen::Vector3d::UnitZ()) * antenna;
}

/// The fix a receiver would give at `p_map`, the map at kOrigin with heading kHeadingDeg.
GnssFix fix_at(double t, const Eigen::Vector3d& p_map, const Eigen::Vector3d& antenna,
               const Eigen::Vector3d& error) {
  const Eigen::Vector3d enu =
      Eigen::AngleAxisd(kHeadingDeg * kDeg, Eigen::Vector3d::UnitZ()) * p_map + error;
  const Geodetic g = enu_to_geodetic(kOrigin, enu);
  GnssFix f;
  f.stamp = static_cast<Timestamp>(t * 1e9);
  f.latitude_deg = g.latitude_deg;
  f.longitude_deg = g.longitude_deg;
  f.altitude_m = g.altitude_m;
  f.status = GnssFix::Status::Fix;
  // What the Summit XL's receiver claimed: 22 m for fixes within 1-2 m.
  f.covariance = Eigen::Vector3d(515.0, 515.0, 350.0).asDiagonal();
  f.covariance_known = true;
  f.antenna = antenna;
  return f;
}

FloorData floor_with(FloorId id, std::vector<KeyframeRecord> kfs,
                     std::optional<Eigen::Vector4d> placement, bool placed = true) {
  FloorData f;
  f.metadata.id = id;
  f.metadata.placement = placement;
  f.metadata.placed = placed;
  f.keyframes = std::move(kfs);
  return f;
}

Eigen::Vector3d placed_by(const Eigen::Vector4d& pl, const Eigen::Vector3d& p) {
  return Eigen::AngleAxisd(pl(0), Eigen::Vector3d::UnitZ()) * p + pl.tail<3>();
}

}  // namespace

// A map driven around a circle twice on floor 0 and once on floor 1 (placed turned 90 deg and
// 4 m up), fixes once a second with 0.5 m of noise and one in six 5-20 m off (multipath), the
// receiver claiming 22 m, its antenna 0.5 m ahead of the base: the map is placed on the Earth
// within decimetres and a fraction of a degree, the fixes off are not used (ADR-0191).
TEST(Georeference, AMapIsPlacedOnTheEarthByItsFixes) {
  const Eigen::Vector3d antenna(0.5, 0.2, 0.8);
  const Eigen::Vector4d pl1(kPi / 2, 5.0, -3.0, 4.0);
  MapData map;
  map.strataslam_version = kVersion;
  map.floors.push_back(floor_with(0, circle(0, 250, 0, {100, 120}), Eigen::Vector4d::Zero()));
  map.floors.push_back(floor_with(1, circle(300, 120, 1000), pl1));
  map.floors.push_back(floor_with(2, circle(500, 30, 2000), std::nullopt, false));
  std::mt19937 rng(3);
  std::normal_distribution<double> noise(0.0, 0.5);
  std::uniform_real_distribution<double> far(5.0, 20.0), turn(0.0, 2 * kPi);
  std::vector<GnssFix> fixes;
  int off = 0;
  for (int k = 0; k < 560; ++k) {
    const double t = k + 0.5;
    Eigen::Vector3d p_map = Eigen::Vector3d::Zero();  // between floors: off every trajectory
    if (t < 275)
      p_map = antenna_at(t, 0, antenna);
    else if (t < 460)
      p_map = placed_by(pl1, antenna_at(t, 300, antenna));
    else if (t < 540)
      p_map = antenna_at(t, 500, antenna);  // on floor 2, which is not placed
    Eigen::Vector3d e(noise(rng), noise(rng), 2.0 * noise(rng));
    if (k % 6 == 3) {
      const double a = turn(rng), d = far(rng);
      e += Eigen::Vector3d(d * std::cos(a), d * std::sin(a), 0.0);
      ++off;
    }
    fixes.push_back(fix_at(t, p_map, antenna, e));
  }
  georeference_map(map, fixes);
  ASSERT_TRUE(map.georef);
  const Georeference& g = *map.georef;
  ASSERT_TRUE(g.georeferenced) << g.reason;
  const Eigen::Vector3d err = geodetic_to_enu(kOrigin, g.origin);
  EXPECT_LT(err.head<2>().norm(), 0.2);
  EXPECT_LT(std::abs(err.z()), 0.3);
  EXPECT_LT(std::abs(g.heading_deg - kHeadingDeg), 0.3);
  // The covariance is the residuals', not the receiver's 22 m.
  const double sigma_east = std::sqrt(g.covariance(1, 1));
  EXPECT_LT(sigma_east, 0.2);
  EXPECT_LT(std::abs(err.x()), 5 * sigma_east + 0.02);
  EXPECT_LT(std::sqrt(g.covariance(0, 0)) / kDeg, 0.3);
  EXPECT_EQ(g.fixes_received, fixes.size());
  // Each floor has the fixes over its keyframes and half a second beyond its ends; floor 0 loses
  // the 19 of its 21 s gap (over 10 s) that are farther from a keyframe, floor 2 is not placed,
  // and the ones between floors are off every trajectory.
  EXPECT_EQ(map.floors[0].gnss.size(), 251u - 19u);
  EXPECT_EQ(map.floors[1].gnss.size(), 122u);
  EXPECT_EQ(map.floors[2].gnss.size(), 32u);
  EXPECT_EQ(g.fixes_on_trajectory, 354u);
  size_t used = 0, off_used = 0;
  for (const auto& f : map.floors)
    for (const GnssRecord& r : f.gnss) {
      used += r.used;
      const size_t k = static_cast<size_t>(r.fix.stamp / 1000000000);
      if (k % 6 == 3) off_used += r.used;
      if (f.metadata.id == 2) {
        EXPECT_FALSE(r.used);
        EXPECT_TRUE(std::isnan(r.residual_horizontal_m));
      } else if (r.used) {
        EXPECT_LT(r.residual_horizontal_m, 2.0);
      }
    }
  EXPECT_EQ(used, g.fixes_used);
  EXPECT_EQ(off_used, 0u);
  EXPECT_GT(g.fixes_used, 280u);  // 354 less one in six, and the tail of the noise
  EXPECT_EQ(g.used_by_status[0], g.fixes_used);
  EXPECT_GT(g.span_m, 40.0);
  EXPECT_NEAR(g.residual_horizontal_rms_m, 0.5 * std::sqrt(2.0), 0.15);
  // The antenna's place on the floor is the trajectory's at the fix: the circle's, a chord off.
  const GnssRecord& r = map.floors[1].gnss[11];
  ASSERT_EQ(r.fix.stamp, 310'500'000'000LL);
  EXPECT_LT((r.antenna_in_floor - antenna_at(310.5, 300, antenna)).norm(), 0.02);
  EXPECT_EQ(r.keyframe, 1011u);  // halfway: the later one
  EXPECT_EQ(g.utm.epsg, 32630);
  // West of its zone's central meridian (3 deg W) the grid's north leans east of the true one, by
  // the convergence (lon - lon0) sin(lat): a heading on the grid is that much less.
  EXPECT_NEAR(g.utm_heading_deg - g.heading_deg, (-3.8215 + 3.0) * std::sin(40.284 * kDeg), 0.01);
}

namespace {

/// Over 60 runs of 250 fixes around the circle, each axis's error AR(1) with `rho` from one fix to
/// the next and 0.6 m of spread: the heading errors' RMS over the mean sigma said, and the mean
/// correlation said.
std::pair<double, double> heading_spread_against_said(double rho) {
  double err2 = 0.0, said = 0.0, corr = 0.0;
  const int runs = 60;
  for (int seed = 0; seed < runs; ++seed) {
    std::mt19937 rng(100 + seed);
    std::normal_distribution<double> unit(0.0, 1.0);
    const double sd = 0.6, step = sd * std::sqrt(1.0 - rho * rho);
    Eigen::Vector3d e(sd * unit(rng), sd * unit(rng), sd * unit(rng));
    std::vector<PlacedFix> placed;
    for (int k = 0; k < 250; ++k) {
      if (k > 0) e = rho * e + step * Eigen::Vector3d(unit(rng), unit(rng), unit(rng));
      const Eigen::Vector3d p = antenna_at(k, 0, Eigen::Vector3d::Zero());
      placed.push_back({fix_at(k, p, Eigen::Vector3d::Zero(), e), p});
    }
    std::vector<Eigen::Vector2d> res;
    std::vector<bool> used;
    const Georeference g = fit_georeference(placed, placed.size(), &res, &used);
    EXPECT_TRUE(g.georeferenced) << g.reason;
    err2 += std::pow(g.heading_deg - kHeadingDeg, 2);
    said += std::sqrt(g.covariance(0, 0)) / kDeg;
    corr += g.residual_correlation_horizontal;
  }
  return {std::sqrt(err2 / runs) / (said / runs), corr / runs};
}

}  // namespace

// A receiver's errors last: one fix much like the one a second before. The heading's sigma said
// allows for it, where counting each fix as new would say a sixth of the errors seen; with
// errors that do not last, it is what it was (ADR-0191).
TEST(Georeference, TheSigmaSaidAllowsForErrorsThatLast) {
  const auto [lasting, rho_lasting] = heading_spread_against_said(0.97);
  EXPECT_GT(rho_lasting, 0.8);
  EXPECT_GT(lasting, 0.5);
  EXPECT_LT(lasting, 2.0);
  const auto [fresh, rho_fresh] = heading_spread_against_said(0.0);
  EXPECT_LT(rho_fresh, 0.1);
  EXPECT_GT(fresh, 0.6);
  EXPECT_LT(fresh, 1.6);
}

// A receiver some metres off, as most are: its fixes are used, not the few that happen to agree
// within 2 m, and the sigma said is that of the error (audit MAPA-06: a quarter of the fixes at 3 m
// and a twentieth at 8 m, with sigmas several times under the error in 95 of 100 runs).
TEST(Georeference, APoorReceiverIsNotTakenForAGoodOne) {
  for (const double sd : {3.0, 5.0, 8.0}) {
    int placed_runs = 0, over = 0;
    for (int seed = 0; seed < 40; ++seed) {
      std::mt19937 rng(seed);
      std::normal_distribution<double> n(0.0, 1.0);
      const double rho = std::exp(-1.0 / 20.0);
      const auto draw = [&] { return Eigen::Vector3d(n(rng), n(rng), 1.5 * n(rng)); };
      Eigen::Vector3d e = sd * draw();
      std::vector<PlacedFix> placed;
      for (int k = 0; k < 600; ++k) {
        e = rho * e + std::sqrt(1.0 - rho * rho) * sd * draw();
        const double a = 2.0 * kPi * k / 300.0;  // an 80 x 40 m loop, twice
        const Eigen::Vector3d p(40.0 * std::sin(a), 20.0 * (1.0 - std::cos(a)), 0.0);
        placed.push_back({fix_at(k, p, Eigen::Vector3d::Zero(), e), p});
      }
      std::vector<Eigen::Vector2d> res;
      std::vector<bool> used;
      const Georeference g = fit_georeference(placed, placed.size(), &res, &used);
      if (!g.georeferenced) continue;
      ++placed_runs;
      EXPECT_GT(g.fixes_used, 300u) << sd << " m, run " << seed;
      const Eigen::Vector2d off = geodetic_to_enu(kOrigin, g.origin).head<2>();
      over += std::abs(g.heading_deg - kHeadingDeg) * kDeg > 3.0 * std::sqrt(g.covariance(0, 0)) ||
              off.norm() > 3.0 * std::sqrt(g.covariance(1, 1) + g.covariance(2, 2));
    }
    EXPECT_GT(placed_runs, 30) << sd;
    EXPECT_LT(over, 6) << sd;
  }
}

// The heading on the UTM grid beside the equator, where a point 100 m on may be in the other
// hemisphere, whose northing counts from 10 000 km (audit MAPA-13: turned by 180 deg).
TEST(Georeference, TheGridHeadingHoldsAcrossTheEquator) {
  for (const double lat : {0.0003, -0.0003}) {
    const Geodetic origin{lat, -3.0, 0.0};
    std::vector<PlacedFix> placed;
    const double turn = (lat > 0 ? -90.0 : 90.0) * kDeg;  // the x axis towards the equator
    for (int k = 0; k < 60; ++k) {
      const Eigen::Vector3d p(0.3 * k, 5.0 * std::sin(0.2 * k), 0.0);
      const Geodetic g =
          enu_to_geodetic(origin, Eigen::AngleAxisd(turn, Eigen::Vector3d::UnitZ()) * p);
      GnssFix f;
      f.stamp = k * 1'000'000'000LL;
      f.latitude_deg = g.latitude_deg;
      f.longitude_deg = g.longitude_deg;
      f.altitude_m = g.altitude_m;
      f.status = GnssFix::Status::Fix;
      placed.push_back({f, p});
    }
    std::vector<Eigen::Vector2d> res;
    std::vector<bool> used;
    const Georeference g = fit_georeference(placed, placed.size(), &res, &used);
    ASSERT_TRUE(g.georeferenced) << g.reason;
    EXPECT_NEAR(g.utm_heading_deg, turn / kDeg, 0.1);
  }
}

// A map continued by a run whose clock overlaps the first one's (a simulated time from 0): each
// run's fixes stay on its own poses (audit MAPA-07: placed by their stamps alone, on the other's;
// the heading was 90 deg off with a sigma of 0). An earlier fix follows its keyframe when the
// optimization has moved it since.
TEST(Georeference, FixesStayWithTheRunThatGotThem) {
  const Eigen::Vector3d antenna(0.5, 0.2, 0.8);
  const auto straight = [](double t0, KeyframeId first, SessionId session,
                           const Eigen::Vector2d& d) {
    std::vector<KeyframeRecord> out;
    for (int k = 0; k <= 100; ++k) {
      KeyframeRecord r;
      r.id = first + static_cast<KeyframeId>(k);
      r.stamp_ns = static_cast<Timestamp>((t0 + k) * 1e9);
      r.session = session;
      r.t = Eigen::Vector3d(k * d.x(), k * d.y(), 0.0);
      out.push_back(r);
    }
    return out;
  };
  MapData map;
  map.floors.push_back(floor_with(0, straight(0.0, 0, 0, {1.0, 0.0}), Eigen::Vector4d::Zero()));
  std::vector<GnssFix> first, second;
  for (int k = 0; k < 100; ++k) {
    const double t = k + 0.7;
    first.push_back(
        fix_at(t, Eigen::Vector3d(t, 0, 0) + antenna, antenna, Eigen::Vector3d::Zero()));
    second.push_back(
        fix_at(t, Eigen::Vector3d(0, t - 0.4, 0) + antenna, antenna, Eigen::Vector3d::Zero()));
  }
  georeference_map(map, first);
  EarlierRuns earlier;
  earlier.add(map.floors[0]);
  ASSERT_EQ(earlier.fixes.size(), 100u);
  // The second run, across the first, 0.4 s apart in the stamps; the first moved 2 m up since.
  for (auto& k : map.floors[0].keyframes) k.t.z() += 2.0;
  for (const auto& k : straight(0.4, 1000, 1, {0.0, 1.0})) map.floors[0].keyframes.push_back(k);
  georeference_map(map, second, {}, earlier);
  ASSERT_TRUE(map.georef && map.georef->georeferenced) << map.georef->reason;
  EXPECT_NEAR(map.georef->heading_deg, kHeadingDeg, 0.01);
  EXPECT_LT(geodetic_to_enu(kOrigin, map.georef->origin).head<2>().norm(), 0.02);
  EXPECT_EQ(map.georef->fixes_used, 200u);
  EXPECT_EQ(map.georef->fixes_received, 200u);
  for (const GnssRecord& r : map.floors[0].gnss) {
    const bool of_first = r.keyframe < 1000;
    EXPECT_NEAR(r.antenna_in_floor.z(), antenna.z() + (of_first ? 2.0 : 0.0), 1e-9);
    EXPECT_NEAR(of_first ? r.antenna_in_floor.y() : r.antenna_in_floor.x(),
                of_first ? antenna.y() : antenna.x(), 1e-9);
  }
}

// Fixes that cannot place the map say why, and no fix is used.
TEST(Georeference, FixesThatCannotPlaceTheMapSayWhy) {
  const Eigen::Vector3d antenna = Eigen::Vector3d::Zero();
  const auto run = [&](double seconds, double radius_scale) {
    MapData map;
    std::vector<KeyframeRecord> kfs = circle(0, seconds, 0);
    for (auto& k : kfs)
      k.t = Eigen::Vector3d(10, 5, 0) + radius_scale * (k.t - Eigen::Vector3d(10, 5, 0));
    map.floors.push_back(floor_with(0, kfs, Eigen::Vector4d::Zero()));
    std::vector<GnssFix> fixes;
    for (const auto& k : kfs)
      fixes.push_back(fix_at(k.stamp_ns * 1e-9, k.t, antenna, Eigen::Vector3d::Zero()));
    georeference_map(map, fixes);
    return map;
  };
  const MapData few = run(5, 1.0);
  ASSERT_TRUE(few.georef);
  EXPECT_FALSE(few.georef->georeferenced);
  EXPECT_NE(few.georef->reason.find("under the 10 needed"), std::string::npos)
      << few.georef->reason;
  // The robot turning on a 2 m circle: the fixes do not fix the heading.
  const MapData spot = run(120, 0.1);
  EXPECT_FALSE(spot.georef->georeferenced);
  EXPECT_NE(spot.georef->reason.find("heading"), std::string::npos) << spot.georef->reason;
  for (const auto& r : spot.floors[0].gnss) EXPECT_FALSE(r.used);
  // No fix: no georeference at all.
  MapData none;
  none.floors.push_back(floor_with(0, circle(0, 10, 0), Eigen::Vector4d::Zero()));
  georeference_map(none, {});
  EXPECT_FALSE(none.georef);
  EXPECT_TRUE(none.floors[0].gnss.empty());
}

namespace {

class TempDir {
 public:
  TempDir() {
    path_ =
        fs::temp_directory_path() / ("strataslam_geo_" + std::to_string(std::random_device{}()));
    fs::create_directories(path_);
  }
  ~TempDir() { fs::remove_all(path_); }
  std::string str() const { return path_.string(); }

 private:
  fs::path path_;
};

MapData georeferenced_map(bool enough) {
  MapData map;
  map.strataslam_version = kVersion;
  map.profile_yaml = "strataslam:\n  version: 1\n";
  map.floors.push_back(floor_with(0, circle(0, 130, 0), Eigen::Vector4d::Zero()));
  std::vector<GnssFix> fixes;
  std::mt19937 rng(5);
  std::normal_distribution<double> noise(0.0, 0.3);
  const Eigen::Vector3d antenna(0.1, 0.0, 0.5);
  for (int k = 0; k < (enough ? 130 : 6); ++k) {
    GnssFix f = fix_at(k + 0.25, antenna_at(k + 0.25, 0, antenna), antenna,
                       Eigen::Vector3d(noise(rng), noise(rng), noise(rng)));
    if (k % 2) {
      f.covariance_known = false;
      f.covariance.setZero();
      f.status = GnssFix::Status::Gbas;
    }
    fixes.push_back(f);
  }
  georeference_map(map, fixes);
  return map;
}

}  // namespace

// georef.yaml and gps.csv read back as written, georeferenced or not; a fix of a keyframe the
// floor does not have is refused.
TEST(Georeference, GeorefAndGpsFilesReadBackAsWritten) {
  for (bool enough : {true, false}) {
    TempDir dir;
    const MapData map = georeferenced_map(enough);
    ASSERT_TRUE(map.georef);
    EXPECT_EQ(map.georef->georeferenced, enough) << map.georef->reason;
    ASSERT_TRUE(write_map(dir.str() + "/map", map).ok());
    EXPECT_TRUE(fs::exists(dir.str() + "/map/georef.yaml"));
    EXPECT_TRUE(fs::exists(dir.str() + "/map/floor_000/gps.csv"));
    const auto r = read_map(dir.str() + "/map");
    ASSERT_TRUE(r.ok()) << r.error().message;
    EXPECT_TRUE(r.value().georef == map.georef);
    EXPECT_TRUE(r.value().floors[0].gnss == map.floors[0].gnss);
    EXPECT_TRUE(r.value() == map);
  }
  TempDir dir;
  MapData map = georeferenced_map(true);
  map.floors[0].gnss[3].keyframe = 9999;
  ASSERT_TRUE(write_map(dir.str() + "/map", map).ok());
  const auto r = read_map(dir.str() + "/map");
  ASSERT_FALSE(r.ok());
  EXPECT_NE(r.error().message.find("gps.csv"), std::string::npos) << r.error().message;
  // A map without fixes has neither file.
  TempDir plain;
  MapData none = georeferenced_map(true);
  none.georef.reset();
  none.floors[0].gnss.clear();
  ASSERT_TRUE(write_map(plain.str() + "/map", none).ok());
  EXPECT_FALSE(fs::exists(plain.str() + "/map/georef.yaml"));
  EXPECT_FALSE(fs::exists(plain.str() + "/map/floor_000/gps.csv"));
  EXPECT_FALSE(read_map(plain.str() + "/map").value().georef);
}

// The pipeline: a run along a corridor of pillars with a fix a second is saved placed on the Earth,
// and a run that continues the map keeps its fixes; a fix that is not finite is dropped, the
// receiver disabled takes none (ADR-0191).
TEST(Georeference, ARunWithAReceiverIsSavedOnTheEarth) {
  Config cfg;
  cfg.sensors.lidar.enabled = true;
  cfg.sensors.lidar.max_range = 15;
  cfg.sensors.gnss.enabled = true;
  SlamSystem slam(cfg, Extrinsics());
  test::RayWorld w;
  for (double px = 0; px < 40; px += 6) w.boxes.push_back({{px, 0.6, -1}, {px + 0.4, 1.0, 1.5}});
  const Eigen::Vector3d antenna(-0.2, 0.1, 0.3);
  for (int k = 0; k <= 300; ++k) {
    const double t = 0.1 * k;
    const gtsam::Pose3 T(gtsam::Rot3(), gtsam::Point3(t, 0, 0));
    const Timestamp stamp = 1'000'000'000LL + k * 100'000'000LL;
    slam.add_lidar(w.scan(T, stamp));
    if (k % 10 == 5) {
      GnssFix f = fix_at(1.0 + t, T.translation() + antenna, antenna, Eigen::Vector3d::Zero());
      f.covariance_known = false;
      slam.add_gnss(f);
    }
  }
  GnssFix bad = fix_at(31.0, Eigen::Vector3d::Zero(), antenna, Eigen::Vector3d::Zero());
  bad.latitude_deg = std::nan("");
  slam.add_gnss(bad);
  EXPECT_EQ(slam.input_rejections().gnss_invalid, 1u);
  const MapData map = slam.finalize();
  ASSERT_TRUE(map.georef);
  ASSERT_TRUE(map.georef->georeferenced) << map.georef->reason;
  // The map's origin is where the run started, the corridor along its x.
  EXPECT_LT(geodetic_to_enu(kOrigin, map.georef->origin).norm(), 0.15);
  EXPECT_NEAR(map.georef->heading_deg, kHeadingDeg, 0.5);
  EXPECT_EQ(map.georef->fixes_used, 30u);
  TempDir dir;
  ASSERT_TRUE(write_map(dir.str() + "/map", map).ok());
  const auto read = read_map(dir.str() + "/map");
  ASSERT_TRUE(read.ok()) << read.error().message;
  SlamSystem next(cfg, Extrinsics());
  ASSERT_TRUE(next.load_map(read.value()).ok());
  const MapData again = next.snapshot();
  ASSERT_TRUE(again.georef && again.georef->georeferenced);
  EXPECT_LT(geodetic_to_enu(map.georef->origin, again.georef->origin).norm(), 1e-6);
  EXPECT_EQ(again.floors[0].gnss.size(), map.floors[0].gnss.size());
  // Without the receiver in the profile, add_gnss keeps nothing.
  cfg.sensors.gnss.enabled = false;
  SlamSystem off(cfg, Extrinsics());
  for (int k = 0; k <= 30; ++k) {
    const double t = 0.1 * k;
    off.add_lidar(w.scan(gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(t, 0, 0)),
                         1'000'000'000LL + k * 100'000'000LL));
    off.add_gnss(fix_at(1.0 + t, Eigen::Vector3d(t, 0, 0), antenna, Eigen::Vector3d::Zero()));
  }
  EXPECT_FALSE(off.finalize().georef);
}

// A receiver good to half a metre holds the map as it is made, and one that agrees with it does not
// bend it; with `correct_map: false` it only places it when it is saved (ADR-0230).
TEST(Georeference, ARunIsHeldToTheFixesOfAGoodReceiver) {
  for (const bool correct : {true, false}) {
    Config cfg;
    cfg.sensors.lidar.enabled = true;
    cfg.sensors.lidar.max_range = 15;
    cfg.sensors.gnss.enabled = true;
    cfg.sensors.gnss.correct_map = correct;
    SlamSystem slam(cfg, Extrinsics());
    test::RayWorld w;
    for (double px = 0; px < 80; px += 6) w.boxes.push_back({{px, 0.6, -1}, {px + 0.4, 1.0, 1.5}});
    const Eigen::Vector3d antenna(-0.2, 0.1, 0.3);
    for (int k = 0; k <= 650; ++k) {
      const double t = 0.1 * k;
      const gtsam::Pose3 T(gtsam::Rot3(), gtsam::Point3(t, 0, 0));
      if (k % 10 == 5) {
        GnssFix f = fix_at(1.0 + t, T.translation() + antenna, antenna, Eigen::Vector3d::Zero());
        f.covariance = 0.25 * Eigen::Matrix3d::Identity();
        f.covariance_known = true;
        slam.add_gnss(f);
      }
      slam.add_lidar(w.scan(T, 1'000'000'000LL + k * 100'000'000LL));
    }
    const FloorGraph& g = slam.backend().floor(0);
    ASSERT_EQ(g.T_enu_floor().has_value(), correct);
    if (correct) {
      EXPECT_NEAR(g.T_enu_floor()->rotation().yaw() * 180 / kPi, kHeadingDeg, 1.0);
    }
    const MapData map = slam.finalize();
    ASSERT_TRUE(map.georef && map.georef->georeferenced);
    EXPECT_NEAR(map.georef->heading_deg, kHeadingDeg, 0.5);
    EXPECT_NEAR(map.floors[0].keyframes.back().t.x(), 65.0, 0.5);
  }
}

// Fixes 1 s apart at 10 m/s: one 25 m ahead, or 20 m to the side when the heading is known, does
// not agree, nor the first after it. A receiver that stays off agrees again (ADR-0234).
TEST(FixStep, OnlyAFixItsNeighbourAgreesWithIsTaken) {
  const Eigen::Matrix3d R = gtsam::Rot3::Yaw(kPi / 2).matrix();
  for (const bool heading : {true, false}) {
    FixStep step;
    std::vector<bool> taken;
    for (int k = 0; k < 12; ++k) {
      Eigen::Vector3d enu(0.3 * (k % 2), 10.0 * k, 0);
      if (k == 4) enu.y() += 25.0;
      if (heading && k == 7) enu.x() += 20.0;
      if (k >= 9) enu.y() -= 15.0;
      taken.push_back(step.agrees(Eigen::Vector3d(10.0 * k, 0, 0), enu, 0.5,
                                  heading ? std::make_optional(R) : std::nullopt));
    }
    const std::vector<bool> want = heading ? std::vector<bool>{0, 1, 1, 1, 0, 0, 1, 0, 0, 0, 1, 1}
                                           : std::vector<bool>{0, 1, 1, 1, 0, 0, 1, 1, 1, 0, 1, 1};
    EXPECT_EQ(taken, want) << "heading " << heading;
  }
}

// One fix in five reflected, 25 m to the side, just when one is due to hold the map: the next one
// that agrees with its neighbour holds it instead (ADR-0234).
TEST(Georeference, ALoneFixOffDoesNotHoldTheMap) {
  Config cfg;
  cfg.sensors.lidar.enabled = true;
  cfg.sensors.lidar.max_range = 15;
  cfg.sensors.gnss.enabled = true;
  SlamSystem slam(cfg, Extrinsics());
  test::RayWorld w;
  for (double px = 0; px < 80; px += 6) w.boxes.push_back({{px, 0.6, -1}, {px + 0.4, 1.0, 1.5}});
  const Eigen::Vector3d antenna(-0.2, 0.1, 0.3);
  for (int k = 0; k <= 750; ++k) {
    const double t = 0.1 * k;
    const gtsam::Pose3 T(gtsam::Rot3(), gtsam::Point3(t, 0, 0));
    if (k % 10 == 5) {
      const Eigen::Vector3d off(0, k > 5 && k % 50 == 5 ? 25.0 : 0.0, 0);
      GnssFix f = fix_at(1.0 + t, T.translation() + antenna, antenna, off);
      f.covariance = 0.25 * Eigen::Matrix3d::Identity();
      f.covariance_known = true;
      slam.add_gnss(f);
    }
    slam.add_lidar(w.scan(T, 1'000'000'000LL + k * 100'000'000LL));
  }
  const auto E = slam.backend().floor(0).T_enu_floor();
  ASSERT_TRUE(E);
  // Where the run started, on the Earth: 25 m off when the reflected ones held it.
  EXPECT_LT(E->translation().head<2>().norm(), 1.0);
}

// `strataslam fuse` places the map on the Earth again with the floors as it fused them: a floor
// it moved 5 m off where its fixes put it no longer agrees with the others (ADR-0191).
TEST(Georeference, TheFusionPlacesTheMapOnTheEarthWithItsFloors) {
  const Eigen::Vector3d antenna = Eigen::Vector3d::Zero();
  const Eigen::Vector4d pl1(kPi / 2, 5.0, -3.0, 4.0);
  MapData map;
  map.floors.push_back(floor_with(0, circle(0, 130, 0), Eigen::Vector4d::Zero()));
  map.floors.push_back(floor_with(1, circle(200, 130, 1000), pl1));
  std::vector<GnssFix> fixes;
  for (int k = 0; k < 130; ++k) {  // 130 fixes on floor 0, 60 on floor 1
    fixes.push_back(
        fix_at(k + 0.5, antenna_at(k + 0.5, 0, antenna), antenna, Eigen::Vector3d::Zero()));
    if (k < 60)
      fixes.push_back(fix_at(200.5 + k, placed_by(pl1, antenna_at(200.5 + k, 200, antenna)),
                             antenna, Eigen::Vector3d::Zero()));
  }
  georeference_map(map, fixes);
  ASSERT_TRUE(map.georef && map.georef->georeferenced);
  const auto used_in = [](const std::string& yaml) {
    const auto at = yaml.find("  used: ");
    return at == std::string::npos ? -1 : std::stoi(yaml.substr(at + 8));
  };
  for (double shift : {0.0, 5.0}) {
    TempDir dir;
    FusionResult r;
    r.floor_to_map[0] = Pose4();
    r.floor_to_map[1] = Pose4(pl1(0), pl1.tail<3>() + Eigen::Vector3d(shift, 0, 0));
    ASSERT_TRUE(write_fusion_outputs(dir.str() + "/fused", map, r).ok());
    std::ifstream in(dir.str() + "/fused/georef.yaml");
    const std::string yaml((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    EXPECT_NE(yaml.find("georeferenced: true"), std::string::npos) << yaml;
    EXPECT_EQ(used_in(yaml), shift == 0.0 ? 190 : 130) << yaml;
  }
}
