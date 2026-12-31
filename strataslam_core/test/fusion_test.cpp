#include "strataslam/fusion/fusion.hpp"

#include <gtest/gtest.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/linear/NoiseModel.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/nonlinear/factorTesting.h>

#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <functional>
#include <random>
#include <set>

#include "strataslam/fusion/factors4.hpp"
#include "strataslam/fusion/registration4.hpp"
#include "strataslam/io/map_io.hpp"

using namespace strataslam;
using Eigen::Vector3d;
using gtsam::Symbol;

namespace {
double pose4_err(const Pose4& a, const Pose4& b) {
  return std::max(std::abs(Pose4::WrapAngle(a.theta() - b.theta())),
                  (a.translation() - b.translation()).norm());
}
}  // namespace

// ---------------- factors ----------------

TEST(FusionFactors, ZeroErrorAtExactMeasurementAndCorrectJacobians) {
  const Pose4 Xa(0.4, Vector3d(1, 2, 3)), Xb(-1.9, Vector3d(-2, 0.5, 6.1));
  gtsam::Values v;
  v.insert(Symbol('f', 1), Xa);
  v.insert(Symbol('f', 2), Xb);
  const auto n4 = gtsam::noiseModel::Isotropic::Sigma(4, 0.05);
  const auto n1 = gtsam::noiseModel::Isotropic::Sigma(1, 0.05);

  TransitionFactor tf_exact(Symbol('f', 1), Symbol('f', 2), Xa.between(Xb), n4);
  EXPECT_LT(tf_exact.unwhitenedError(v).norm(), 1e-12);
  TransitionFactor tf(Symbol('f', 1), Symbol('f', 2), Pose4(0.9, Vector3d(0.3, -1, 2.5)), n4);
  EXPECT_TRUE(gtsam::internal::testFactorJacobians("TransitionFactor", tf, v, 1e-5,
                                                   1e-6));  // exact even at non-zero error
  CrossFloorMatchFactor cf(Symbol('f', 1), Symbol('f', 2), Pose4(-0.3, Vector3d(1, 1, 1)), n4);
  EXPECT_TRUE(gtsam::internal::testFactorJacobians("CrossFloorMatchFactor", cf, v, 1e-5, 1e-6));

  const double dz = Xb.translation().z() - Xa.translation().z();
  BaroHeightFactor bf_exact(Symbol('f', 1), Symbol('f', 2), dz, n1);
  FloorHeightPrior hp_exact(Symbol('f', 1), Symbol('f', 2), dz, n1);
  EXPECT_NEAR(bf_exact.unwhitenedError(v)(0), 0.0, 1e-12);
  EXPECT_NEAR(hp_exact.unwhitenedError(v)(0), 0.0, 1e-12);
  BaroHeightFactor bf(Symbol('f', 1), Symbol('f', 2), dz - 0.7, n1);
  FloorHeightPrior hp(Symbol('f', 1), Symbol('f', 2), 2.2, n1);
  EXPECT_TRUE(gtsam::internal::testFactorJacobians("BaroHeightFactor", bf, v, 1e-5, 1e-6));
  EXPECT_TRUE(gtsam::internal::testFactorJacobians("FloorHeightPrior", hp, v, 1e-5, 1e-6));

  // Anchors: the same physical points expressed in each floor frame, with and without z.
  const std::vector<Vector3d> world{{1, 2, 0.5}, {4, -1, 2.2}, {-2, 3, 1.1}, {0.3, 0.7, 1.9}};
  std::vector<Vector3d> pa, pb;
  for (const auto& w : world) {
    pa.push_back(Xa.inverse().act(w));
    pb.push_back(Xb.inverse().act(w));
  }
  for (bool use_z : {true, false}) {
    AnchorFactor exact(Symbol('f', 1), Symbol('f', 2), pa, pb, use_z, 0.03);
    EXPECT_LT(exact.unwhitenedError(v).norm(), 1e-12);
    auto pb_off = pb;
    for (auto& p : pb_off) p += Vector3d(0.2, -0.1, 0.4);
    AnchorFactor off(Symbol('f', 1), Symbol('f', 2), pa, pb_off, use_z, 0.03);
    EXPECT_TRUE(gtsam::internal::testFactorJacobians("AnchorFactor", off, v, 1e-5, 1e-6));
    EXPECT_EQ(off.unwhitenedError(v).size(), (use_z ? 3 : 2) * 4);
  }
}

// ---------------- registration ----------------

TEST(Registration4, ClosedFormRecoversAPose4FromFourNoiseFreePoints) {
  std::mt19937 rng(2);
  std::uniform_real_distribution<double> u(-5, 5);
  const Pose4 X(-2.1, Vector3d(3, -4, 1.5));
  std::vector<PointPair> pairs;
  for (int i = 0; i < 4; ++i) {
    const Vector3d p(u(rng), u(rng), u(rng));
    pairs.push_back({p, X.act(p)});
  }
  EXPECT_LT(pose4_err(align_pose4_closed_form(pairs), X), 1e-9);
  // Planar variant: z is not compared (the translation along z is the mean height difference).
  const Pose4 R = align_pose4_closed_form(pairs, nullptr, false);
  EXPECT_LT(std::abs(Pose4::WrapAngle(R.theta() - X.theta())), 1e-9);
  EXPECT_LT((R.translation() - X.translation()).norm(), 1e-9);
}

TEST(Registration4, GncRecoversTheTransformWithFiftyPercentOutliers) {
  for (unsigned seed = 1; seed <= 20; ++seed) {
    std::mt19937 rng(seed);
    std::uniform_real_distribution<double> u(-5, 5);
    std::normal_distribution<double> n(0, 0.01);
    const Pose4 X(std::uniform_real_distribution<double>(-3, 3)(rng),
                  Vector3d(u(rng), u(rng), u(rng)));
    std::vector<PointPair> pairs;
    for (int i = 0; i < 40; ++i) {
      const Vector3d p(u(rng), u(rng), u(rng));
      Vector3d q = X.act(p) + Vector3d(n(rng), n(rng), n(rng));
      if (i % 2 == 0) q = Vector3d(u(rng), u(rng), u(rng)) * 2;  // 50 % gross outliers
      pairs.push_back({p, q});
    }
    const auto r = align_pose4_gnc(pairs, 0.05);
    ASSERT_TRUE(r.converged) << seed;
    EXPECT_LT(std::abs(Pose4::WrapAngle(r.transform.theta() - X.theta())), 0.01) << seed;
    EXPECT_LT((r.transform.translation() - X.translation()).norm(), 0.03) << seed;
    EXPECT_GE(r.n_inliers, 18u);
    for (size_t i = 0; i < pairs.size(); i += 2) {
      EXPECT_FALSE(r.inlier[i]) << seed << " " << i;
    }
  }
}

// ---------------- the fusion itself ----------------

namespace {

/// Three floors with known frame placements and transition records generated from them.
struct Synthetic {
  MapData map;
  std::map<FloorId, Pose4> truth;
  Pose4 base_in_floor[3][2];  // keyframe base poses in each floor frame (kf index 0, 1)

  /// `kf_dz` raises keyframe k of floor f by kf_dz * (2k - f): the departure and arrival keyframes
  /// of a transition then lie at different heights in their floor frames.
  explicit Synthetic(double yaw1 = 0.5, double yaw2 = -0.4, double kf_dz = 0.0) {
    truth[0] = Pose4();
    truth[1] = Pose4(yaw1, Vector3d(1, 2, 3));
    truth[2] = truth[1] * Pose4(yaw2, Vector3d(0.5, -1, 3));
    for (int f = 0; f < 3; ++f) {
      FloorData fd;
      fd.metadata.id = f;
      fd.metadata.altitude_m = 3.0 * f;
      for (int k = 0; k < 2; ++k) {
        base_in_floor[f][k] = Pose4(0.3 * k, Vector3d(2.0 * k, 0.5 * k, 1.2 + kf_dz * (2 * k - f)));
        KeyframeRecord kr;
        kr.id = static_cast<KeyframeId>(10 * f + k);
        kr.t = base_in_floor[f][k].translation();
        const double th = base_in_floor[f][k].theta();
        kr.q = Eigen::Quaterniond(Eigen::AngleAxisd(th, Vector3d::UnitZ()));
        fd.keyframes.push_back(kr);
      }
      map.floors.push_back(fd);
    }
    add_transition(0, 1, TransitionType::Stairs, false);
    add_transition(1, 2, TransitionType::Elevator, true);
  }

  Pose4 map_pose(int f, int k) const { return truth.at(f) * base_in_floor[f][k]; }

  void add_transition(int a, int b, TransitionType type, bool baro) {
    TransitionRecord t;
    t.type = type;
    t.from = a;
    t.to = b;
    t.kf_before = 10 * a + 1;
    t.kf_after = 10 * b;
    const Pose4 rel = map_pose(a, 1).between(map_pose(b, 0));
    t.relative = std::array<double, 4>{rel.theta(), rel.translation().x(), rel.translation().y(),
                                       rel.translation().z()};
    t.continuous_tracking = true;
    if (baro)  // the base at kf_after above the base at kf_before
      t.delta_z = map_pose(b, 0).translation().z() - map_pose(a, 1).translation().z();
    t.covariance = Eigen::Matrix4d::Identity() * 1e-4;
    map.transitions.push_back(t);
  }
};

}  // namespace

TEST(Fusion, RecoversTheFloorTransformsFromTransitions) {
  const Synthetic s;
  FusionOptions opt;
  opt.floor_height_prior = 3.0;
  const auto r = fuse(s.map, opt);
  ASSERT_TRUE(r.ok()) << r.error().message;
  ASSERT_TRUE(r.value().finite());
  EXPECT_TRUE(r.value().converged);
  for (const auto& [floor, X] : s.truth) {
    EXPECT_LT(pose4_err(r.value().floor_to_map.at(floor), X), 2e-3) << "floor " << floor;
  }
  EXPECT_EQ(r.value().covariance.size(), 3u);
  // The graph and its optimization are a part of the whole, which includes the stacking.
  EXPECT_GT(r.value().optimize_seconds, 0.0);
  EXPECT_LE(r.value().optimize_seconds, r.value().seconds);
}

TEST(Fusion, AnElevatorsHeightIsAConstraintOfItsOwn) {
  const Synthetic s;
  FusionOptions opt;
  const auto r = fuse(s.map, opt);
  ASSERT_TRUE(r.ok());
  bool saw_height = false, saw_transition = false;
  for (const auto& c : r.value().constraints) {
    saw_height = saw_height || c.kind == "elevator_height";
    saw_transition = saw_transition || c.kind == "transition";
    EXPECT_TRUE(c.accepted);
  }
  EXPECT_TRUE(saw_height);
  EXPECT_TRUE(saw_transition);
  EXPECT_NEAR(r.value().floor_to_map.at(2).translation().z(), s.truth.at(2).translation().z(),
              2e-3);
}

// The barometer or the IMU measures an elevator's height: the report says which, and says nothing
// of a map that does not (written before 1.0.1).
TEST(Fusion, TheReportSaysWhatMeasuredAnElevatorsHeight) {
  for (const auto& [source, name] :
       {std::pair{HeightSource::Imu, "imu"}, std::pair{HeightSource::Barometer, "barometer"},
        std::pair{HeightSource::Unknown, ""}}) {
    SCOPED_TRACE(name);
    Synthetic s;
    s.map.transitions.back().height_source = source;
    const auto r = fuse(s.map, FusionOptions{});
    ASSERT_TRUE(r.ok());
    int heights = 0;
    for (const auto& c : r.value().constraints) {
      const bool height = c.kind == "elevator_height";
      heights += height;
      EXPECT_EQ(c.source, height ? name : "") << c.kind;
    }
    EXPECT_EQ(heights, 1);
    const std::string yaml = r.value().report_yaml();
    const std::string line = std::string("source: ") + name;
    EXPECT_EQ(yaml.find(line) != std::string::npos, *name != 0) << yaml;
  }
}

// The elevator's departure keyframe 1.6 m and its arrival keyframe 0.4 m above their floor frames:
// the barometric height is applied between the keyframes, not between the frame origins.
TEST(Fusion, BarometricHeightIsBetweenTheKeyframes) {
  const Synthetic s(0.5, -0.4, 0.4);
  FusionOptions opt;
  const auto r = fuse(s.map, opt);
  ASSERT_TRUE(r.ok());
  for (const auto& c : r.value().constraints) EXPECT_TRUE(c.accepted) << c.kind << " " << c.label;
  EXPECT_NEAR(r.value().floor_to_map.at(2).translation().z(), s.truth.at(2).translation().z(),
              2e-3);
}

TEST(Fusion, GncRejectsAFalseFiveMeterConstraintAmongThreeCorrectOnes) {
  // Two floors, no transition record: four anchor sets relate them; one is shifted by 5 m.
  Synthetic s;
  s.map.transitions.clear();
  s.map.floors.resize(2);
  const Pose4 X1 = s.truth.at(1);
  FusionOptions opt;
  opt.floor_height_prior = 3.0;
  std::mt19937 rng(3);
  std::uniform_real_distribution<double> u(-6, 6);
  for (int i = 0; i < 4; ++i) {
    AnchorSet a;
    a.name = "door" + std::to_string(i);
    for (int k = 0; k < 4; ++k) {
      const Vector3d w(u(rng), u(rng), 1.0 + k * 0.4);
      Vector3d p0 = w,
               p1 = X1.inverse().act(w + Vector3d(0, 0, 3.0));  // the structure repeats 3 m higher
      if (i == 3) p1 += Vector3d(5.0, 0.0, 0.0);                // the false constraint
      a.points[0].push_back(p0);
      a.points[1].push_back(p1);
    }
    opt.anchors.push_back(a);
  }
  const auto r = fuse(s.map, opt);
  ASSERT_TRUE(r.ok()) << r.error().message;
  // The 5 m shift moves all four of the set's points consistently, so only the GNC stage over the
  // constraints (not the per-set robust prefilter) can discard it.
  EXPECT_LT(std::abs(Pose4::WrapAngle(r.value().floor_to_map.at(1).theta() - X1.theta())), 1e-6);
  EXPECT_NEAR(r.value().floor_to_map.at(1).translation().x(), X1.translation().x(), 1e-3);
  EXPECT_NEAR(r.value().floor_to_map.at(1).translation().y(), X1.translation().y(), 1e-3);
  EXPECT_NEAR(r.value().floor_to_map.at(1).translation().z(), 3.0, 0.05);  // from the height prior
  int rejected = 0;
  for (const auto& c : r.value().constraints) rejected += !c.accepted;
  EXPECT_EQ(rejected, 1);
}

// A constraint GNC rejected is no information: the floors are as uncertain as without it (audit
// MAT-07: the marginals counted it).
TEST(Fusion, ARejectedConstraintDoesNotNarrowTheUncertainty) {
  Synthetic s;
  s.map.transitions.clear();
  s.map.floors.resize(2);
  const Pose4 X1 = s.truth.at(1);
  const auto options = [&X1](bool with_false) {
    FusionOptions opt;
    opt.floor_height_prior = 3.0;
    std::mt19937 rng(3);
    std::uniform_real_distribution<double> u(-6, 6);
    for (int i = 0; i < 4; ++i) {
      AnchorSet a;
      a.name = "door" + std::to_string(i);
      for (int k = 0; k < 4; ++k) {
        const Vector3d w(u(rng), u(rng), 1.0 + k * 0.4);
        Vector3d p1 = X1.inverse().act(w + Vector3d(0, 0, 3.0));
        if (i == 3) p1 += Vector3d(5.0, 0.0, 0.0);  // the false constraint
        a.points[0].push_back(w);
        a.points[1].push_back(p1);
      }
      if (i < 3 || with_false) opt.anchors.push_back(a);
    }
    return opt;
  };
  const auto with_false = fuse(s.map, options(true));
  const auto without = fuse(s.map, options(false));
  ASSERT_TRUE(with_false.ok() && without.ok());
  const Eigen::Matrix4d a = with_false.value().covariance.at(1),
                        b = without.value().covariance.at(1);
  for (int i = 0; i < 4; ++i) EXPECT_NEAR(a(i, i), b(i, i), 1e-3 * b(i, i)) << i;
}

// A floor reached by elevator whose frame began in the cabin before it reached the level: its first
// keyframe at the frame's origin, the rest 2.9 m up, on the level. The floor height prior holds
// between the levels: the floor stays where the barometer put it, 0.1 m above the first one's
// frame (audit MULTI-04: the prior between the frame origins put it 2.9 m off and the barometer's
// height was rejected).
TEST(Fusion, TheFloorHeightPriorHoldsBetweenTheLevelsNotTheFrameOrigins) {
  MapData map;
  const double origin1 = 0.1, level1 = 2.9;  // floor 1's frame origin and its level in that frame
  for (int f = 0; f < 2; ++f) {
    FloorData fd;
    fd.metadata.id = f;
    fd.metadata.altitude_m = 3.0 * f;
    for (int k = 0; k < 6; ++k) {
      KeyframeRecord kr;
      kr.id = static_cast<KeyframeId>(10 * f + k);
      kr.t = Vector3d(1.0 * k, 0.5 * k, f == 1 && k > 0 ? level1 : 0.0);
      kr.q = Eigen::Quaterniond::Identity();
      fd.keyframes.push_back(kr);
    }
    map.floors.push_back(fd);
  }
  TransitionRecord t;
  t.type = TransitionType::Elevator;
  t.from = 0;
  t.to = 1;
  t.kf_before = 5;  // (5, 2.5, 0) on floor 0
  t.kf_after = 11;  // (1, 0.5, 2.9) in floor 1's frame: (1, 0.5, 3.0) in the map
  t.relative = std::array<double, 4>{0.0, 1.0 - 5.0, 0.5 - 2.5, origin1 + level1};
  t.continuous_tracking = true;
  t.delta_z = origin1 + level1;  // the barometer: the base 3.0 m up
  t.covariance = Eigen::Matrix4d::Identity() * 1e-4;
  map.transitions.push_back(t);
  FusionOptions opt;
  opt.floor_height_prior = 3.0;
  const auto r = fuse(map, opt);
  ASSERT_TRUE(r.ok()) << r.error().message;
  EXPECT_NEAR(r.value().floor_to_map.at(1).translation().z(), origin1, 0.05);
  for (const auto& c : r.value().constraints) EXPECT_TRUE(c.accepted) << c.kind << " " << c.label;
}

// The same floor just reached, as the fusion online sees it (audit C-13): two keyframes the cabin
// took before it reached the level, one on the level, three on a ramp down that leaves it. The
// level is where the base stands between the two: the median of all of them was off it, the prior
// put the floor a storey off and the barometer's height was rejected.
TEST(Fusion, TheKeyframesOfTheTransitionsAFloorIsInAreNotItsLevel) {
  MapData map;
  const double origin1 = 0.1, level1 = 2.9;
  const auto keyframe = [](KeyframeId id, double x, double z, double t_s) {
    KeyframeRecord kr;
    kr.id = id;
    kr.stamp_ns = static_cast<Timestamp>(t_s * 1e9);
    kr.t = Vector3d(x, 0.0, z);
    kr.q = Eigen::Quaterniond::Identity();
    return kr;
  };
  FloorData f0, f1;
  f0.metadata.id = 0;
  f0.metadata.altitude_m = 0.0;
  for (int k = 0; k < 6; ++k) f0.keyframes.push_back(keyframe(k, 1.0 * k, 0.0, k));
  f1.metadata.id = 1;
  f1.metadata.altitude_m = 3.0;
  // On the level a moment, then down a ramp whose keyframes stay on floor 1 until floor 2.
  f1.keyframes = {keyframe(10, 5.0, 0.0, 6),           keyframe(11, 5.0, 0.0, 7),
                  keyframe(12, 5.0, level1, 30),       keyframe(13, 6.0, level1 - 0.5, 31),
                  keyframe(14, 7.0, level1 - 1.0, 32), keyframe(15, 8.0, level1 - 1.5, 33)};
  FloorData f2;
  f2.metadata.id = 2;
  f2.metadata.altitude_m = 0.0;
  for (int k = 0; k < 4; ++k) f2.keyframes.push_back(keyframe(20 + k, 1.0 * k, 0.0, 40 + k));
  map.floors = {f0, f1, f2};
  TransitionRecord t;
  t.type = TransitionType::Elevator;
  t.from = 0;
  t.to = 1;
  t.kf_before = 5;  // (5, 0, 0) on floor 0
  t.kf_after = 12;  // (5, 0, 2.9) in floor 1's frame: (5, 0, 3.0) in the map
  t.relative = std::array<double, 4>{0.0, 0.0, 0.0, origin1 + level1};
  t.continuous_tracking = true;
  t.delta_z = origin1 + level1;
  t.covariance = Eigen::Matrix4d::Identity() * 1e-4;
  map.transitions.push_back(t);
  TransitionRecord down;  // kf 12 at (5, 0, 3.0) in the map to kf 20 at (9, 0, 0)
  down.type = TransitionType::Ramp;
  down.from = 1;
  down.to = 2;
  down.kf_before = 12;
  down.kf_after = 20;
  down.relative = std::array<double, 4>{0.0, 4.0, 0.0, -3.0};
  down.continuous_tracking = true;
  down.delta_z = -3.0;
  down.covariance = Eigen::Matrix4d::Identity() * 1e-4;
  map.transitions.push_back(down);
  FusionOptions opt;
  opt.floor_height_prior = 3.0;
  const auto r = fuse(map, opt);
  ASSERT_TRUE(r.ok()) << r.error().message;
  EXPECT_NEAR(r.value().floor_to_map.at(1).translation().z(), origin1, 0.05);
  EXPECT_NEAR(r.value().floor_to_map.at(2).translation().z(), 0.0, 0.05);
  for (const auto& c : r.value().constraints) EXPECT_TRUE(c.accepted) << c.kind << " " << c.label;
}

namespace {

/// Two floors, `gap` m apart by an elevator whose height is measured (0.2 m), not by a barometer.
MapData two_floors_by_elevator(double gap) {
  MapData map;
  for (int f = 0; f < 2; ++f) {
    FloorData fd;
    fd.metadata.id = f;
    fd.metadata.altitude_m = gap * f;
    for (int k = 0; k < 4; ++k) {
      KeyframeRecord kr;
      kr.id = static_cast<KeyframeId>(10 * f + k);
      kr.t = Vector3d(1.0 * k, 0.5 * k, 0.0);
      kr.q = Eigen::Quaterniond::Identity();
      fd.keyframes.push_back(kr);
    }
    map.floors.push_back(fd);
  }
  TransitionRecord t;
  t.type = TransitionType::Elevator;
  t.from = 0;
  t.to = 1;
  t.kf_before = 3;  // (3, 1.5, 0) on floor 0
  t.kf_after = 10;  // (0, 0, 0) on floor 1
  t.relative = std::array<double, 4>{0.0, -3.0, -1.5, gap};
  t.continuous_tracking = true;
  t.covariance = Eigen::Vector4d(1e-4, 1e-4, 1e-4, 0.2 * 0.2).asDiagonal();
  map.transitions.push_back(t);
  return map;
}

bool has_warning(const FusionResult& r, const std::string& text) {
  for (const auto& w : r.warnings)
    if (w.find(text) != std::string::npos) return true;
  return false;
}

}  // namespace

// Storeys 3.6 m high, an elevator's measured height, and floor_height_prior 3.0: the prior, with
// its 0.10 m, put the floor 3.12 m up, and nothing said so (audit MULTI-08); at 4.4 m (re-audit
// MULTI-01, the ride ADR-0158 keeps) it was published 1.4 m low. A height off the prior is warned
// about and kept as measured: the prior informs, it does not outvote a measurement (ADR-0158).
TEST(Fusion, AStoreyHeightOtherThanThePriorIsWarnedAboutAndKept) {
  FusionOptions opt;
  opt.floor_height_prior = 3.0;
  for (const double gap : {3.6, 4.4}) {
    const auto r = fuse(two_floors_by_elevator(gap), opt);
    ASSERT_TRUE(r.ok()) << r.error().message;
    EXPECT_TRUE(has_warning(r.value(), "not 1 x floor_height_prior")) << gap;
    for (const auto& c : r.value().constraints) EXPECT_NE(c.kind, "floor_height_prior") << gap;
    EXPECT_NEAR(r.value().floor_to_map.at(1).translation().z(), gap, 0.05);
  }
  // A tenth of a storey off, as a stairwell's LiDAR reads it, is no mismatch: the prior holds.
  const auto near = fuse(two_floors_by_elevator(3.2), opt);
  ASSERT_TRUE(near.ok()) << near.error().message;
  EXPECT_FALSE(has_warning(near.value(), "floor_height_prior"));
  bool prior = false;
  for (const auto& c : near.value().constraints) prior = prior || c.kind == "floor_height_prior";
  EXPECT_TRUE(prior);
}

// Two floors 0.3 m apart (a level mapped twice, a mezzanine's step): the prior held them a whole
// storey apart (audit MULTI-08). Less than half a storey apart, there is no prior between them.
TEST(Fusion, FloorsLessThanHalfAStoreyApartGetNoHeightPrior) {
  FusionOptions opt;
  opt.floor_height_prior = 3.0;
  const auto r = fuse(two_floors_by_elevator(0.3), opt);
  ASSERT_TRUE(r.ok()) << r.error().message;
  EXPECT_NEAR(r.value().floor_to_map.at(1).translation().z(), 0.3, 0.05);
  for (const auto& c : r.value().constraints) EXPECT_NE(c.kind, "floor_height_prior");
  EXPECT_TRUE(has_warning(r.value(), "no height prior between them"));
}

// The stairs arrive 50 m from the origin of the floor they reach: the yaw's uncertainty between the
// keyframes is a horizontal one of 50 m x yaw at that origin (audit MAT-03: left out, right
// transitions far from the origins were rejected).
TEST(Fusion, ATransitionsUncertaintyIsCarriedToTheFloorsOrigin) {
  MapData map;
  for (int f = 0; f < 2; ++f) {
    FloorData fd;
    fd.metadata.id = f;
    KeyframeRecord kr;
    kr.id = static_cast<KeyframeId>(10 * f);
    kr.t = f == 0 ? Vector3d(0, 0, 0) : Vector3d(50, 0, 0);  // floor 1's origin is 50 m behind
    kr.q = Eigen::Quaterniond::Identity();
    fd.keyframes.push_back(kr);
    map.floors.push_back(fd);
  }
  TransitionRecord t;
  t.type = TransitionType::Stairs;
  t.from = 0;
  t.to = 1;
  t.kf_before = 0;
  t.kf_after = 10;
  t.relative = std::array<double, 4>{0.0, 0.0, 0.0, 3.0};
  t.continuous_tracking = true;
  const double var_yaw = 1e-4, var_xyz = 1e-4;
  t.covariance = Eigen::Vector4d(var_yaw, var_xyz, var_xyz, var_xyz).asDiagonal();
  map.transitions.push_back(t);
  FusionOptions opt;
  opt.auto_stacking = false;
  const auto r = fuse(map, opt);
  ASSERT_TRUE(r.ok()) << r.error().message;
  // What fuse adds to every transition, then the lever arm of 50 m.
  const double sy = opt.transition_yaw_drift_per_m * 3.0, sd = opt.transition_drift_per_m * 3.0;
  const double th = var_yaw + 0.005 * 0.005 + sy * sy, xy = var_xyz + 0.02 * 0.02 + sd * sd;
  const Eigen::Matrix4d& c = r.value().covariance.at(1);
  EXPECT_NEAR(c(0, 0), th, 1e-3 * th);
  EXPECT_NEAR(c(1, 1), xy, 1e-3 * xy);
  EXPECT_NEAR(c(2, 2), xy + 50.0 * 50.0 * th, 1e-3 * (xy + 2500.0 * th));
}

// Two staircases 60 m apart, both measured right, on a floor whose own map is stretched by 1 m
// between them: one was rejected and its end left 1 m off; both are kept, and the metre shared
// (audit MAT-03, ADR-0276). One that is really wrong, by 4 m, is still rejected.
TEST(Fusion, TheDriftOfAFloorBetweenTwoStaircasesIsNotTheirError) {
  const auto fused = [](double drift, double wrong) {
    MapData map;
    FloorData below, above;
    below.metadata.id = 0;
    above.metadata.id = 1;
    const auto kf = [](KeyframeId id, double x) {
      KeyframeRecord k;
      k.id = id;
      k.t = Vector3d(x, 0, 0);
      k.q = Eigen::Quaterniond::Identity();
      return k;
    };
    below.keyframes = {kf(0, 0.0), kf(1, 60.0)};
    above.keyframes = {kf(10, 0.0), kf(11, -64.0 - drift)};
    map.floors = {below, above};
    TransitionRecord t;
    t.type = TransitionType::Stairs;
    t.continuous_tracking = true;
    t.covariance = Eigen::Vector4d(9e-4, 0.01, 0.01, 0.0225).asDiagonal();
    t.from = 0;
    t.to = 1;
    t.kf_before = 1;
    t.kf_after = 10;
    t.relative = std::array<double, 4>{0.0, 4.0, 0.0, 3.0};
    map.transitions.push_back(t);
    t.from = 1;
    t.to = 0;
    t.kf_before = 11;
    t.kf_after = 0;
    t.relative = std::array<double, 4>{0.0, wrong, 0.0, -3.0};
    map.transitions.push_back(t);
    FusionOptions opt;
    opt.auto_stacking = false;
    return fuse(map, opt);
  };
  const auto accepted = [](const FusionResult& r) {
    return std::count_if(r.constraints.begin(), r.constraints.end(), [](const ConstraintReport& c) {
      return c.kind == "transition" && c.accepted;
    });
  };
  const auto stretched = fused(1.0, 0.0);
  ASSERT_TRUE(stretched.ok()) << stretched.error().message;
  EXPECT_EQ(accepted(stretched.value()), 2);
  EXPECT_NEAR(stretched.value().floor_to_map.at(1).translation().x(), 64.5, 0.3);
  for (const double wrong : {-6.0, -4.0, 3.0, 4.0, 10.0}) {
    const auto off = fused(0.0, wrong);
    ASSERT_TRUE(off.ok()) << off.error().message;
    EXPECT_EQ(accepted(off.value()), 1) << wrong;
  }
}

TEST(Fusion, AFloorWithoutConstraintsIsReportedNotInvented) {
  Synthetic s;
  s.map.transitions.clear();
  const auto r = fuse(s.map, FusionOptions{});
  ASSERT_TRUE(r.ok());
  int unconnected = 0;
  for (const auto& w : r.value().warnings)
    unconnected += w.find("not connected") != std::string::npos;
  EXPECT_EQ(unconnected, 2);
}

TEST(Fusion, AFloorNoMeasurementLinksIsPlacedWhereTheOdometryLeftIt) {
  // Elevators with neither IMU nor barometer: no transition measured anything, but the map
  // records where the odometry left every floor (ADR-0064).
  Synthetic s;
  s.map.transitions.clear();
  for (auto& f : s.map.floors) {
    const Pose4& X = s.truth.at(f.metadata.id);
    f.metadata.placement =
        Eigen::Vector4d(X.theta(), X.translation().x(), X.translation().y(), X.translation().z());
  }
  const auto r = fuse(s.map, FusionOptions{});
  ASSERT_TRUE(r.ok());
  for (FloorId f : {1, 2}) {
    const Pose4& X = r.value().floor_to_map.at(f);
    EXPECT_LT(std::abs(Pose4::WrapAngle(X.theta() - s.truth.at(f).theta())), 1e-6) << f;
    EXPECT_LT((X.translation() - s.truth.at(f).translation()).norm(), 1e-6) << f;
  }
  int placed = 0, kinds = 0;
  for (const auto& w : r.value().warnings)
    placed += w.find("placed where the odometry left it") != std::string::npos;
  for (const auto& c : r.value().constraints) kinds += c.kind == "odometry_placement";
  EXPECT_EQ(placed, 2);
  EXPECT_EQ(kinds, 2);
}

// The odometry lost in the cabin: where the floor is comes from the live map, 0.6 m too high here,
// but the height the barometer or the IMU measured holds (audit MULTI-12: it was left out). A
// height nothing measured does not.
TEST(Fusion, ARidesMeasuredHeightHoldsWithTheTrackingLostInTheCabin) {
  for (const auto source : {HeightSource::Barometer, HeightSource::Unknown}) {
    Synthetic s;
    for (auto& f : s.map.floors) {
      const Pose4& X = s.truth.at(f.metadata.id);
      f.metadata.placement = Eigen::Vector4d(X.theta(), X.translation().x(), X.translation().y(),
                                             X.translation().z() + 0.3 * f.metadata.id);
    }
    TransitionRecord& ride = s.map.transitions.back();
    ASSERT_EQ(ride.type, TransitionType::Elevator);
    ASSERT_TRUE(ride.delta_z);
    ride.continuous_tracking = false;
    ride.height_source = source;
    ride.covariance(3, 3) = 0.2 * 0.2;
    const auto r = fuse(s.map, FusionOptions{});
    ASSERT_TRUE(r.ok());
    const double off = r.value().floor_to_map.at(ride.to).translation().z() -
                       s.truth.at(ride.to).translation().z();
    if (source == HeightSource::Unknown)
      EXPECT_GT(off, 0.5);
    else
      EXPECT_NEAR(off, 0.0, 0.05);
  }
}

// A transition to a floor that is not in the map (left without keyframes, it was not saved) is said
// (re-audit ARQ-04).
TEST(Fusion, ATransitionToAFloorNotInTheMapIsSaid) {
  Synthetic s;
  s.map.transitions.push_back(s.map.transitions.back());
  s.map.transitions.back().to = 77;
  const auto r = fuse(s.map, FusionOptions{});
  ASSERT_TRUE(r.ok());
  int said = 0;
  for (const auto& w : r.value().warnings)
    said += w.find("floor 77 is not in the map") != std::string::npos;
  EXPECT_EQ(said, 1);
}

TEST(Fusion, AMeasuredLinkIsNotOverriddenByThePlacement) {
  // Transitions tracked continuously: the placement (here 2 m off) is not used at all.
  Synthetic s;
  for (auto& f : s.map.floors) f.metadata.placement = Eigen::Vector4d(0.3, 2, 2, 0);
  s.map.floors[0].metadata.placement = Eigen::Vector4d::Zero();
  const auto r = fuse(s.map, FusionOptions{});
  ASSERT_TRUE(r.ok());
  for (FloorId f : {1, 2})
    EXPECT_LT((r.value().floor_to_map.at(f).translation() - s.truth.at(f).translation()).norm(),
              1e-3)
        << f;
  for (const auto& c : r.value().constraints) EXPECT_NE(c.kind, "odometry_placement");
}

// The live map placed floor 2 a metre too high; the transitions put it right. The fused map says
// so, and says nothing of floor 1, placed where the fusion puts it (audit ARQ-02: floors fused
// 0.2 m from the live map's, without a word).
TEST(Fusion, AFloorFusedFarFromWhereTheLiveMapPlacedItIsSaid) {
  Synthetic s;
  for (auto& f : s.map.floors) {
    const Pose4& X = s.truth.at(f.metadata.id);
    f.metadata.placement =
        Eigen::Vector4d(X.theta(), X.translation().x(), X.translation().y(), X.translation().z());
  }
  (*s.map.floors[2].metadata.placement)(3) += 1.0;
  const auto r = fuse(s.map, FusionOptions{});
  ASSERT_TRUE(r.ok());
  int floor1 = 0, floor2 = 0;
  for (const auto& w : r.value().warnings) {
    floor1 += w.find("floor 1 fused") != std::string::npos;
    floor2 += w.find("floor 2 fused") != std::string::npos;
  }
  EXPECT_EQ(floor1, 0);
  EXPECT_EQ(floor2, 1);
}

TEST(Fusion, ReportAndOutputsAreWritten) {
  const Synthetic s;
  FusionOptions opt;
  opt.floor_height_prior = 3.0;
  const auto r = fuse(s.map, opt);
  ASSERT_TRUE(r.ok());
  MapData m = s.map;
  PointCloud pc;
  pc.points = {Eigen::Vector3f(1, 2, 3), Eigen::Vector3f(0, 0, 1)};
  for (auto& f : m.floors) f.floor_cloud = pc;
  const std::string dir = ::testing::TempDir() + "/strataslam_fused";
  ASSERT_TRUE(write_fusion_outputs(dir, m, r.value()).ok());
  for (const char* f : {"floor_transforms.yaml", "fusion_report.yaml", "global_cloud.pcd"})
    EXPECT_TRUE(std::filesystem::exists(dir + "/" + f)) << f;
  const auto cloud = read_pcd(dir + "/global_cloud.pcd");
  ASSERT_TRUE(cloud.ok());
  EXPECT_EQ(cloud.value().points.size(), 6u);
  std::ifstream in(dir + "/fusion_report.yaml");
  const std::string text((std::istreambuf_iterator<char>(in)), {});
  EXPECT_NE(text.find("constraints:"), std::string::npos);
  EXPECT_NE(text.find("sigma:"), std::string::npos);
}

// The height between floors that the map's profile writes, and only one it writes (ADR-0280): left
// out, mapping takes 3 m, which is nobody's word.
TEST(Fusion, TheHeightBetweenFloorsIsTheOneTheProfileWrites) {
  const auto height = [](const char* yaml) { return floor_height_of_profile(yaml); };
  EXPECT_EQ(height("strataslam: {version: 1}\nmultifloor: {floor_height_prior: 3.9}"), 3.9);
  EXPECT_EQ(height("multifloor:\n  floor_height_prior: 4  # m"), 4.0);
  for (const char* none :
       {"", "strataslam: {version: 1}", "multifloor: {mode: floors}", "multifloor:",
        "multifloor: {floor_height_prior: null}", "multifloor: {floor_height_prior: ~}",
        "multifloor: {floor_height_prior: -3}", "multifloor: {floor_height_prior: .nan}",
        "multifloor: {floor_height_prior: tall}", "multifloor: [3]", "just text", "{unclosed"})
    EXPECT_FALSE(height(none)) << none;
}

// `strataslam fuse` takes that height, unless another one or `none` is given.
TEST(Fusion, TheToolTakesTheHeightOfTheMapsProfile) {
  const Synthetic s;
  MapData m = s.map;
  PointCloud pc;
  pc.points = {Eigen::Vector3f(1, 2, 3), Eigen::Vector3f(0, 0, 1)};
  for (auto& f : m.floors) f.floor_cloud = pc;
  m.profile_yaml = "strataslam: {version: 1}\nmultifloor: {floor_height_prior: 3.1}\n";
  const std::string dir = ::testing::TempDir() + "/strataslam_fuse_profile_height";
  const auto transforms = [&](const std::string& options) {
    std::filesystem::remove_all(dir);
    EXPECT_TRUE(write_map(dir, m).ok());
    const std::string command =
        std::string(STRATASLAM_FUSE_TOOL) + " " + dir + " " + options + " > /dev/null 2>&1";
    EXPECT_EQ(std::system(command.c_str()), 0) << command;
    std::ifstream in(dir + "/fused/floor_transforms.yaml");
    return std::string((std::istreambuf_iterator<char>(in)), {});
  };
  const std::string plain = transforms(""), none = transforms("--floor-height-prior none");
  EXPECT_FALSE(plain.empty());
  EXPECT_EQ(plain, transforms("--floor-height-prior 3.1"));
  EXPECT_NE(plain, none);
  EXPECT_NE(plain, transforms("--floor-height-prior 2.9"));
  m.profile_yaml = "strataslam: {version: 1}\n";  // the profile does not say
  EXPECT_EQ(transforms(""), none);
}

// A map fused when it is saved (`output.fuse_on_save`, ADR-0087) gets what `strataslam fuse`
// writes: `fused/` beside the map, the same transforms as fusing it in memory, and the map's files
// untouched.
TEST(Fusion, AMapFusedWhenSavedGetsTheFusedFolderBesideIt) {
  const Synthetic s;
  MapData m = s.map;
  PointCloud pc;
  pc.points = {Eigen::Vector3f(1, 2, 3), Eigen::Vector3f(0, 0, 1)};
  for (auto& f : m.floors) f.floor_cloud = pc;
  const std::string dir = ::testing::TempDir() + "/strataslam_fuse_on_save";
  std::filesystem::remove_all(dir);
  ASSERT_TRUE(write_map(dir, m).ok());
  const auto before = std::filesystem::last_write_time(dir + "/manifest.yaml");
  const auto r = fuse_and_write(dir, m);
  ASSERT_TRUE(r.ok()) << r.error().message;
  for (const char* f : {"floor_transforms.yaml", "fusion_report.yaml", "global_cloud.pcd"})
    EXPECT_TRUE(std::filesystem::exists(dir + "/fused/" + f)) << f;
  EXPECT_EQ(std::filesystem::last_write_time(dir + "/manifest.yaml"), before);
  const auto in_memory = fuse(m, FusionOptions());
  ASSERT_TRUE(in_memory.ok());
  EXPECT_EQ(r.value().transforms_yaml(), in_memory.value().transforms_yaml());
  // A map that cannot be fused says why and writes nothing.
  MapData empty;
  const std::string none = ::testing::TempDir() + "/strataslam_fuse_on_save_empty";
  std::filesystem::remove_all(none);
  EXPECT_FALSE(fuse_and_write(none, empty).ok());
  EXPECT_FALSE(std::filesystem::exists(none + "/fused"));
}

// `fused/` is replaced whole or not at all, and says of which map it is (audit ROB-10): a fusion
// that could not be written left the new transforms beside the old cloud.
TEST(Fusion, TheFusedFolderIsReplacedWholeOrNotAtAll) {
  const Synthetic s;
  MapData m = s.map;
  PointCloud pc;
  pc.points = {Eigen::Vector3f(1, 2, 3), Eigen::Vector3f(0, 0, 1)};
  for (auto& f : m.floors) f.floor_cloud = pc;
  const auto r = fuse(m, FusionOptions());
  ASSERT_TRUE(r.ok());
  namespace fs = std::filesystem;
  const fs::path dir = fs::path(::testing::TempDir()) / "strataslam_fused_whole";
  const auto text = [&](const char* name) {
    std::ifstream in(dir / name);
    return std::string((std::istreambuf_iterator<char>(in)), {});
  };
  fs::remove_all(dir);
  fs::create_directories(dir / "global_cloud.pcd" / "in_the_way");
  std::ofstream(dir / "floor_transforms.yaml") << "of the fusion before";
  EXPECT_FALSE(write_fusion_outputs(dir.string(), m, r.value()).ok());
  EXPECT_EQ(text("floor_transforms.yaml"), "of the fusion before");

  fs::remove_all(dir / "global_cloud.pcd");
  std::ofstream(dir / "georef.yaml") << "of a map with GNSS";
  ASSERT_TRUE(write_fusion_outputs(dir.string(), m, r.value()).ok());
  EXPECT_EQ(text("floor_transforms.yaml"), r.value().transforms_yaml());
  EXPECT_FALSE(fs::exists(dir / "georef.yaml"));
  size_t keyframes = 0;
  for (const auto& f : m.floors) keyframes += f.keyframes.size();
  EXPECT_NE(text("fusion_report.yaml")
                .find("\nmap:\n  floors: " + std::to_string(m.floors.size()) +
                      "\n  keyframes: " + std::to_string(keyframes) + "\n"),
            std::string::npos)
      << text("fusion_report.yaml");
  for (const auto& e : fs::directory_iterator(dir))
    EXPECT_NE(e.path().extension(), ".part") << e.path();
}

TEST(Fusion, AnchorsLoadFromYaml) {
  const std::string path = ::testing::TempDir() + "/anchors.yaml";
  std::ofstream(path)
      << "anchors:\n  - name: door\n    use_z: false\n    sigma: 0.02\n    points:\n      0: [[1, "
         "2, 0], [3, 4, 0]]\n      1: [[0.5, 1, 0], [2.5, 3, 0]]\n";
  const auto a = load_anchors(path);
  ASSERT_TRUE(a.ok()) << a.error().message;
  ASSERT_EQ(a.value().size(), 1u);
  EXPECT_EQ(a.value()[0].name, "door");
  EXPECT_NEAR(a.value()[0].sigma, 0.02, 1e-12);
  EXPECT_EQ(a.value()[0].points.at(1).size(), 2u);
  EXPECT_FALSE(load_anchors(path + ".missing").ok());
}

// ---------------- same level ----------------

namespace {

void wall_pts(PointCloud& c, double x0, double y0, double x1, double y1) {
  const double len = std::hypot(x1 - x0, y1 - y0);
  for (double s = 0; s <= len; s += 0.05)
    for (double z = 0.5; z <= 2.5; z += 0.5)
      c.points.emplace_back(static_cast<float>(x0 + (x1 - x0) * s / len),
                            static_cast<float>(y0 + (y1 - y0) * s / len), static_cast<float>(z));
}

PointCloud asymmetric_building() {
  PointCloud c;
  wall_pts(c, 0, 0, 30, 0);
  wall_pts(c, 30, 0, 30, 20);
  wall_pts(c, 30, 20, 0, 20);
  wall_pts(c, 0, 20, 0, 0);
  wall_pts(c, 10, 0, 10, 12);
  wall_pts(c, 10, 12, 22, 12);
  return c;
}

/// Two floors joined by one ramp that the odometry measured as `dz` m high; floor 1 sees the same
/// structure (`seen`: what of floor 0's it saw, all of it by default). `sigma`: the ramp's relative
/// pose, one sigma of each component.
MapData two_floors(double dz, const PointCloud& a = asymmetric_building(),
                   const std::function<bool(const Eigen::Vector3f&)>& seen = {},
                   double sigma = 0.01) {
  MapData map;
  const Pose4 rel(0.05, Vector3d(2.0, -1.0, dz));
  PointCloud b;  // floor a's structure as seen from floor b's frame
  const Pose4 inv = rel.inverse();
  const double cs = std::cos(inv.theta()), sn = std::sin(inv.theta());
  for (const auto& p : a.points)
    if (!seen || seen(p))
      b.points.emplace_back(static_cast<float>(cs * p.x() - sn * p.y() + inv.translation().x()),
                            static_cast<float>(sn * p.x() + cs * p.y() + inv.translation().y()),
                            p.z());
  for (int f = 0; f < 2; ++f) {
    FloorData fd;
    fd.metadata.id = f;
    KeyframeRecord kr;
    kr.id = static_cast<KeyframeId>(f);
    kr.t = Vector3d::Zero();
    kr.q = Eigen::Quaterniond::Identity();
    fd.keyframes.push_back(kr);
    fd.floor_cloud = f == 0 ? a : b;
    map.floors.push_back(fd);
  }
  TransitionRecord t;
  t.type = TransitionType::Ramp;
  t.from = 0;
  t.to = 1;
  t.kf_before = 0;
  t.kf_after = 1;
  t.relative = std::array<double, 4>{rel.theta(), rel.translation().x(), rel.translation().y(),
                                     rel.translation().z()};
  t.continuous_tracking = true;
  t.covariance = Eigen::Matrix4d::Identity() * sigma * sigma;
  map.transitions.push_back(t);
  return map;
}

}  // namespace

// Identical floors of a long corridor (ADR-0088): their structure fits slid by a column too, which
// a ramp measured within centimetres rules out, so it stacks them; placed by a transition known to
// metres, it is still ambiguous and not used.
TEST(Fusion, TheTransitionsDecideAStackingTheStructureAloneLeavesAmbiguous) {
  PointCloud corridor;
  const auto wall = [&](double x0, double y0, double x1, double y1) {
    const double len = std::hypot(x1 - x0, y1 - y0);
    for (double s = 0; s <= len; s += 0.05)
      for (double z = 0.5; z <= 2.5; z += 0.5)
        corridor.points.emplace_back(static_cast<float>(x0 + (x1 - x0) * s / len),
                                     static_cast<float>(y0 + (y1 - y0) * s / len),
                                     static_cast<float>(z));
  };
  wall(0, 0, 60, 0);
  wall(0, 6, 60, 6);
  for (double x = 2; x < 60; x += 4) wall(x, 3, x + 0.5, 3);
  const auto middle = [](const Eigen::Vector3f& p) { return p.x() >= 10 && p.x() <= 50; };
  FusionOptions opt;
  opt.floor_height_prior = std::nullopt;
  const auto measured = fuse(two_floors(3.0, corridor, middle), opt);
  ASSERT_TRUE(measured.ok());
  bool stacked = false;
  for (const auto& c : measured.value().constraints)
    stacked = stacked || (c.kind == "cross_floor_match" &&
                          c.label.find("rule out") != std::string::npos && c.accepted);
  EXPECT_TRUE(stacked) << measured.value().report_yaml();
  for (const auto& w : measured.value().warnings)
    EXPECT_EQ(w.find("ambiguous"), std::string::npos) << w;
  EXPECT_NEAR(measured.value().floor_to_map.at(1).translation().x(), 2.0, 0.3);
  const auto loose = fuse(two_floors(3.0, corridor, middle, 5.0), opt);
  ASSERT_TRUE(loose.ok());
  bool said = false;
  for (const auto& w : loose.value().warnings)
    said = said || w.find("ambiguous") != std::string::npos;
  EXPECT_TRUE(said);
}

TEST(Fusion, ADeclaredSameLevelBringsTheTwoFloorsToTheSameHeight) {
  const MapData map =
      two_floors(1.7);  // the odometry drifted: the ramp reads 1.7 m, both floors are one level
  FusionOptions opt;
  opt.floor_height_prior = std::nullopt;
  opt.auto_stacking = false;
  const auto without = fuse(map, opt);
  ASSERT_TRUE(without.ok());
  EXPECT_NEAR(without.value().floor_to_map.at(1).translation().z(), 1.7, 0.05);
  opt.same_level.push_back({0, 1, 0.05});
  const auto with = fuse(map, opt);
  ASSERT_TRUE(with.ok());
  EXPECT_LT(std::abs(with.value().floor_to_map.at(1).translation().z()), 1.0);
  bool listed = false;
  for (const auto& c : with.value().constraints) listed = listed || c.label == "same level 0,1";
  EXPECT_TRUE(listed);
}

TEST(Fusion, FloorsWithCompatibleStructureAndCloseHeightsAreListedAsCandidates) {
  FusionOptions opt;
  opt.floor_height_prior = std::nullopt;
  const auto close = fuse(two_floors(1.7), opt);
  ASSERT_TRUE(close.ok());
  ASSERT_EQ(close.value().same_level_candidates.size(), 1u);
  EXPECT_EQ(close.value().same_level_candidates[0].a, 0);
  EXPECT_EQ(close.value().same_level_candidates[0].b, 1);
  EXPECT_NEAR(close.value().same_level_candidates[0].dz, 1.7, 0.05);
  EXPECT_GT(close.value().same_level_candidates[0].score, 0.9);
  EXPECT_NE(close.value().report_yaml().find("same_level_candidates"), std::string::npos);
  const auto far = fuse(two_floors(3.0), opt);  // a whole floor apart: not a candidate
  ASSERT_TRUE(far.ok());
  EXPECT_TRUE(far.value().same_level_candidates.empty());
}

// Floor 1 reached by elevator: its frame began in the cabin, 0.1 m above floor 0's origin, and its
// keyframes stand 2.9 m up in it. The levels are 3 m apart: not a candidate for the same level
// (audit MULTI-11: the frame origins, 0.1 m apart, made it one).
TEST(Fusion, FloorsWhoseFrameOriginsAreCloseButNotTheirLevelsAreNoCandidates) {
  MapData map = two_floors(0.1);
  for (int k = 0; k < 5; ++k) {
    KeyframeRecord kr;
    kr.id = static_cast<KeyframeId>(10 + k);
    kr.t = Vector3d(1.0 * k, 0.5, 2.9);
    kr.q = Eigen::Quaterniond::Identity();
    map.floors[1].keyframes.push_back(kr);
  }
  FusionOptions opt;
  opt.floor_height_prior = std::nullopt;
  const auto r = fuse(map, opt);
  ASSERT_TRUE(r.ok());
  EXPECT_TRUE(r.value().same_level_candidates.empty());
  for (const auto& w : r.value().warnings)
    EXPECT_EQ(w.find("could be the same level"), std::string::npos) << w;
}

TEST(Fusion, ADeclaredPairIsNotListedAgainAsACandidate) {
  FusionOptions opt;
  opt.floor_height_prior = std::nullopt;
  opt.same_level.push_back({0, 1, 0.05});
  const auto r = fuse(two_floors(1.7), opt);
  ASSERT_TRUE(r.ok());
  EXPECT_TRUE(r.value().same_level_candidates.empty());
}

// The structure of two floors decides their relative heading when the transition knows it only
// loosely: its 0.1 rad error is the stacking's to correct, to a fraction of a degree.
TEST(Fusion, TheStackingCorrectsTheHeadingALooseTransitionGotWrong) {
  MapData map = two_floors(3.0, asymmetric_building(), {}, 0.5);
  constexpr double kTrueYaw = 0.05;  // two_floors' relative pose
  (*map.transitions.front().relative)[0] = kTrueYaw + 0.1;
  FusionOptions opt;
  opt.floor_height_prior = std::nullopt;
  const auto r = fuse(map, opt);
  ASSERT_TRUE(r.ok());
  bool stacked = false;
  for (const auto& c : r.value().constraints)
    stacked = stacked || (c.kind == "cross_floor_match" && c.accepted);
  ASSERT_TRUE(stacked) << r.value().report_yaml();
  const double yaw = r.value().floor_to_map.at(1).theta() - r.value().floor_to_map.at(0).theta();
  EXPECT_NEAR(Pose4::WrapAngle(yaw), kTrueYaw, 0.5 * M_PI / 180) << r.value().report_yaml();
}

// The heading was lost by the door, 15 deg, and the way up and the way down agree on it, both as
// sure as ever: the walls of the two floors say it, and where the body arrived stays (ADR-0225).
TEST(Fusion, TheHeadingEveryTransitionLostIsTheWalls) {
  MapData map = two_floors(3.0);
  const Pose4 truth(0.05, Vector3d(2.0, -1.0, 3.0));  // two_floors' relative pose
  const double lost = 15.0 * M_PI / 180;
  // Floor 1 is reached 20 m from its frame's origin.
  map.floors[1].keyframes[0].t = Vector3d(18.0, 8.0, 0.0);
  const Pose4 arrived = truth * Pose4(0.0, map.floors[1].keyframes[0].t);
  const Pose4 up(arrived.theta() + lost, arrived.translation());
  const auto as_array = [](const Pose4& p) {
    return std::array<double, 4>{p.theta(), p.translation().x(), p.translation().y(),
                                 p.translation().z()};
  };
  map.floors[0].keyframes[0].t = arrived.translation() - Vector3d(0.5, 0.0, 3.0);
  const Pose4 from(0.0, map.floors[0].keyframes[0].t);
  TransitionRecord& t = map.transitions.front();
  t.relative = as_array(from.inverse() * up);
  TransitionRecord down = t;
  std::swap(down.from, down.to);
  std::swap(down.kf_before, down.kf_after);
  down.relative = as_array(up.inverse() * from);
  map.transitions.push_back(down);
  FusionOptions opt;
  opt.floor_height_prior = std::nullopt;
  const auto r = fuse(map, opt);
  ASSERT_TRUE(r.ok());
  const Pose4 placed = r.value().floor_to_map.at(1);
  EXPECT_NEAR((placed.theta() - truth.theta()) * 180 / M_PI, 0.0, 1.0) << r.value().report_yaml();
  EXPECT_LT((placed.translation() - truth.translation()).head<2>().norm(), 0.5);
  EXPECT_NEAR(placed.translation().z(), 3.0, 0.1);
  EXPECT_TRUE(has_warning(r.value(), "the walls' heading taken"));
  opt.auto_stacking = false;  // the floors' structure not used: nothing says it
  const auto off = fuse(map, opt);
  ASSERT_TRUE(off.ok());
  EXPECT_NEAR((off.value().floor_to_map.at(1).theta() - truth.theta() - lost) * 180 / M_PI, 0.0,
              0.5);
}

// A floor laid out at another angle, a small wing over the corner of the one below: its walls are
// 12 deg off, it fits no better along them, and its transition's heading is kept.
TEST(Fusion, AFloorBuiltAtAnotherAngleKeepsItsTransitionsHeading) {
  PointCloud wing;
  wall_pts(wing, 0, 0, 14, 0);
  wall_pts(wing, 14, 0, 14, 9);
  wall_pts(wing, 14, 9, 0, 9);
  wall_pts(wing, 0, 9, 0, 0);
  wall_pts(wing, 5, 0, 5, 9);
  MapData map = two_floors(3.0);
  map.floors[1].floor_cloud = wing;
  const double built = 12.0 * M_PI / 180;
  map.transitions.front().relative = std::array<double, 4>{built, 13.0, 4.0, 3.0};
  FusionOptions opt;
  opt.floor_height_prior = std::nullopt;
  const auto r = fuse(map, opt);
  ASSERT_TRUE(r.ok());
  EXPECT_FALSE(has_warning(r.value(), "the walls' heading taken")) << r.value().report_yaml();
  EXPECT_NEAR(r.value().floor_to_map.at(1).theta() * 180 / M_PI, 12.0, 1.0);
}

TEST(Fusion, AFloorPlacedByTheHeightPriorAloneIsSaid) {
  // A flight whose transition closed at the take-off: floor 1 has the ground and the whole climb
  // (0 to 5.6 m) in its frame, its median a storey low. Its level two storeys up, the prior puts
  // it 6 m above floor 0 and outvotes the transition, which said its frame is floor 0's.
  MapData map;
  const auto keyframe = [](KeyframeId id, double z, double t_s) {
    KeyframeRecord kr;
    kr.id = id;
    kr.stamp_ns = static_cast<Timestamp>(t_s * 1e9);
    kr.t = Vector3d(0.0, 0.0, z);
    kr.q = Eigen::Quaterniond::Identity();
    return kr;
  };
  FloorData f0, f1;
  f0.metadata.id = 0;
  f0.metadata.altitude_m = 0.0;
  f0.keyframes = {keyframe(0, 0.0, 0.0)};
  f1.metadata.id = 1;
  f1.metadata.altitude_m = 5.6;
  f1.keyframes = {keyframe(1, 0.0, 2.0), keyframe(2, 0.0, 4.0)};
  for (int k = 1; k <= 20; ++k) f1.keyframes.push_back(keyframe(2 + k, 0.28 * k, 4.0 + 0.6 * k));
  map.floors = {f0, f1};
  TransitionRecord t;
  t.type = TransitionType::Aerial;
  t.from = 0;
  t.to = 1;
  t.kf_before = 0;
  t.kf_after = 1;
  t.relative = std::array<double, 4>{0.0, 0.0, 0.0, 0.0};
  t.continuous_tracking = true;
  t.delta_z = 0.0;
  t.covariance = Eigen::Vector4d(0.05 * 0.05, 0.15 * 0.15, 0.15 * 0.15, 0.15 * 0.15)
                     .asDiagonal();  // a flight's
  map.transitions.push_back(t);
  FusionOptions opt;
  opt.floor_height_prior = 3.0;
  const auto r = fuse(map, opt);
  ASSERT_TRUE(r.ok()) << r.error().message;
  EXPECT_EQ(r.value().placed_by_prior_alone(), std::set<FloorId>{1}) << r.value().report_yaml();
}

TEST(Fusion, AFloorAnotherMeasurementPlacesIsNotPlacedByThePriorAlone) {
  FusionResult r;
  r.floor_to_map = {{0, Pose4()}, {1, Pose4()}, {2, Pose4()}};
  const auto report = [](const std::string& kind, FloorId a, FloorId b, bool accepted) {
    ConstraintReport c;
    c.kind = kind;
    c.a = a;
    c.b = b;
    c.accepted = accepted;
    return c;
  };
  r.constraints = {report("transition", 0, 1, false), report("elevator_height", 0, 1, true),
                   report("transition", 1, 2, false), report("floor_height_prior", 1, 2, true),
                   report("odometry_placement", 2, 2, true)};
  // Floor 1: its transitions rejected, the barometer measured it. Floor 2: the prior alone.
  EXPECT_EQ(r.placed_by_prior_alone(), std::set<FloorId>{2});
  r.constraints = {report("transition", 0, 1, true)};
  EXPECT_TRUE(r.placed_by_prior_alone().empty());
}

// A floor reached across a turn nothing measured (ADR-0170): the odometry put it turned by 1.6 rad
// about where the body was blind. The run did not place it; its structure, about that point, does.
// Without the point or the structure, the fused map says it is not placed and leaves it out.
TEST(Fusion, AFloorReachedAcrossABlindTurnIsPlacedByItsStructureAboutTheBlindPoint) {
  const Pose4 truth(0.05, Vector3d(2.0, -1.0, 3.0));  // two_floors' ramp
  const Vector3d blind(5.0, 4.0, 0.0);                // in floor 1's frame (its keyframe at 0)
  const Pose4 odom = truth * Pose4(0, blind) * Pose4(1.6, Vector3d::Zero()) * Pose4(0, -blind);
  ASSERT_LT((odom.act(blind) - truth.act(blind)).norm(), 1e-9);
  // As a run saves it: the transition not tracked through, each floor placed where the odometry
  // left it (ADR-0064); or tracked, its heading unknown and nothing else placing the floor.
  for (const bool tracked : {false, true}) {
    SCOPED_TRACE(tracked ? "tracked, heading unknown" : "placed where the odometry left it");
    const auto blind_map = [&](bool with_point, bool with_cloud) {
      MapData m = two_floors(3.0);
      TransitionRecord& t = m.transitions[0];
      t.relative = std::array<double, 4>{odom.theta(), odom.translation().x(),
                                         odom.translation().y(), odom.translation().z()};
      t.covariance = Eigen::Vector4d(M_PI * M_PI, 50 * 50, 50 * 50, 0.01 * 0.01).asDiagonal();
      t.continuous_tracking = tracked;
      if (!tracked) {
        m.floors[0].metadata.placement = Eigen::Vector4d::Zero();
        m.floors[1].metadata.placement = Eigen::Vector4d(
            odom.theta(), odom.translation().x(), odom.translation().y(), odom.translation().z());
      }
      if (with_point) {
        t.blind_point = std::array<double, 3>{blind.x(), blind.y(), blind.z()};
        t.blind_reach_m = 3.0;
      }
      m.floors[1].metadata.placed = false;
      if (!with_cloud) m.floors[1].floor_cloud.reset();
      return m;
    };
    FusionOptions opt;
    opt.floor_height_prior = std::nullopt;
    const auto placed = fuse(blind_map(true, true), opt);
    ASSERT_TRUE(placed.ok()) << placed.error().message;
    const Pose4& X = placed.value().floor_to_map.at(1);
    EXPECT_LT(std::abs(Pose4::WrapAngle(X.theta() - truth.theta())), 2 * M_PI / 180)
        << placed.value().report_yaml();
    EXPECT_LT((X.translation() - truth.translation()).head<2>().norm(), 0.3);
    EXPECT_TRUE(placed.value().unplaced.empty());
    EXPECT_EQ(placed.value().transforms_yaml().find("placed: false"), std::string::npos);
    // Where the odometry left it is no placement the fused one disagrees with.
    for (const auto& w : placed.value().warnings)
      EXPECT_EQ(w.find("where the live map placed it"), std::string::npos) << w;

    for (const auto& [point, cloud] : {std::pair{false, true}, std::pair{true, false}}) {
      const MapData m = blind_map(point, cloud);
      const auto r = fuse(m, opt);
      ASSERT_TRUE(r.ok()) << r.error().message;
      EXPECT_EQ(r.value().unplaced, std::set<FloorId>{1}) << point << cloud;
      EXPECT_NE(r.value().transforms_yaml().find("placed: false"), std::string::npos);
      bool said = false;
      for (const auto& w : r.value().warnings)
        said = said || w.find("is not placed") != std::string::npos;
      EXPECT_TRUE(said);
      MapData with_clouds = m;
      PointCloud pc;
      pc.points = {Eigen::Vector3f(1, 2, 3), Eigen::Vector3f(0, 0, 1)};
      for (auto& f : with_clouds.floors) f.floor_cloud = pc;
      const std::string dir = ::testing::TempDir() + "/strataslam_fused_unplaced";
      std::filesystem::remove_all(dir);
      ASSERT_TRUE(write_fusion_outputs(dir, with_clouds, r.value()).ok());
      const auto global = read_pcd(dir + "/global_cloud.pcd");
      ASSERT_TRUE(global.ok());
      EXPECT_EQ(global.value().points.size(), 2u);  // floor 0's alone
    }
  }
}

// A floor reached across a walk the odometry did not see (re-audit C4: a camera dark at a cabin's
// doors) is where the odometry left it to no better than its transition says, 3.5 m here, not to
// the metre of an unmeasured change (ADR-0171): its structure places it, and the odometry's
// placement 3 m off is no strain on it.
TEST(Fusion, AFloorReachedAcrossAWalkNotSeenIsPlacedNoBetterThanItsTransitionSays) {
  const Pose4 truth(0.05, Vector3d(2.0, -1.0, 3.0));  // two_floors' ramp
  MapData m = two_floors(3.0);
  TransitionRecord& t = m.transitions[0];
  t.continuous_tracking = false;
  t.covariance = Eigen::Vector4d(0.15 * 0.15, 3.5 * 3.5, 3.5 * 3.5, 0.2 * 0.2).asDiagonal();
  m.floors[0].metadata.placement = Eigen::Vector4d::Zero();
  m.floors[1].metadata.placement =
      Eigen::Vector4d(truth.theta(), truth.translation().x(), truth.translation().y() + 3.0,
                      truth.translation().z());
  FusionOptions opt;
  opt.floor_height_prior = std::nullopt;
  const auto r = fuse(m, opt);
  ASSERT_TRUE(r.ok()) << r.error().message;
  EXPECT_LT((r.value().floor_to_map.at(1).translation() - truth.translation()).head<2>().norm(),
            0.3)
      << r.value().report_yaml();
  bool placed = false;
  for (const auto& c : r.value().constraints)
    if (c.kind == "odometry_placement") {
      placed = true;
      EXPECT_TRUE(c.accepted);
      EXPECT_LT(c.residual, 1.5);  // 3 m for its 3.5 m sigma, not for a metre
    }
  EXPECT_TRUE(placed);
}

// Floor 2 opened by a change nothing measured (ADR-0167): its height a storey up is a guess, and
// the run marked it so (ADR-0174). Placed by the odometry or the height prior alone, the fused map
// says its height is not known; an anchor that compares heights, or a measured transition, makes
// it known.
TEST(Fusion, AFloorOfUnknownHeightStaysSoUntilSomethingMeasuresIt) {
  const auto guessed = [] {
    Synthetic s;
    TransitionRecord& t = s.map.transitions[1];  // 1 -> 2
    t.type = TransitionType::Unknown;
    t.relative.reset();
    t.continuous_tracking = false;
    t.delta_z = 3.0;
    for (auto& f : s.map.floors) {
      const Pose4& X = s.truth.at(f.metadata.id);
      f.metadata.placement = Eigen::Vector4d(X.theta(), X.translation().x(), X.translation().y(),
                                             X.translation().z() + (f.metadata.id == 2 ? 1.0 : 0));
    }
    s.map.floors[2].metadata.height_known = false;
    return s;
  };
  FusionOptions opt;
  opt.floor_height_prior = 3.0;
  opt.auto_stacking = false;
  const auto r = fuse(guessed().map, opt);
  ASSERT_TRUE(r.ok()) << r.error().message;
  EXPECT_EQ(r.value().height_unknown, std::set<FloorId>{2});
  EXPECT_NE(r.value().transforms_yaml().find("height_known: false"), std::string::npos);
  bool said = false;
  for (const auto& w : r.value().warnings)
    said = said || w.find("height above the others is not known") != std::string::npos;
  EXPECT_TRUE(said);

  // An anchor that compares heights measures it.
  Synthetic s = guessed();
  AnchorSet a;
  a.name = "stairwell";
  a.use_z = true;
  for (FloorId f : {1, 2})
    for (const Vector3d& p :
         {Vector3d(0, 0, 0), Vector3d(4, 0, 0.5), Vector3d(0, 3, 1), Vector3d(2, 2, 2)})
      a.points[f].push_back(s.truth.at(f).inverse().act(s.truth.at(1).act(p)));
  FusionOptions with_anchor = opt;
  with_anchor.anchors = {a};
  const auto anchored = fuse(s.map, with_anchor);
  ASSERT_TRUE(anchored.ok()) << anchored.error().message;
  EXPECT_TRUE(anchored.value().height_unknown.empty()) << anchored.value().report_yaml();
  EXPECT_EQ(anchored.value().transforms_yaml().find("height_known"), std::string::npos);
  // One that compares only x and y does not.
  with_anchor.anchors[0].use_z = false;
  const auto flat = fuse(s.map, with_anchor);
  ASSERT_TRUE(flat.ok()) << flat.error().message;
  EXPECT_EQ(flat.value().height_unknown, std::set<FloorId>{2});

  // A floor the run measured is not marked, whatever links it here.
  Synthetic known = guessed();
  known.map.floors[2].metadata.height_known = true;
  const auto k = fuse(known.map, opt);
  ASSERT_TRUE(k.ok());
  EXPECT_TRUE(k.value().height_unknown.empty());
}
