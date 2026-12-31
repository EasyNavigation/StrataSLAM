#include <gtest/gtest.h>

#include <cmath>
#include <random>

#include "strataslam/fusion/floor_stacking.hpp"
#include "strataslam/fusion/fusion.hpp"

using namespace strataslam;

namespace {

void wall(PointCloud& c, double x0, double y0, double x1, double y1, double z0 = 0.5,
          double z1 = 2.5) {
  const double len = std::hypot(x1 - x0, y1 - y0);
  for (double s = 0; s <= len; s += 0.05)
    for (double z = z0; z <= z1; z += 0.5)
      c.points.emplace_back(static_cast<float>(x0 + (x1 - x0) * s / len),
                            static_cast<float>(y0 + (y1 - y0) * s / len), static_cast<float>(z));
}

/// An asymmetric building: outer rectangle, an L of inner walls and a few columns.
PointCloud building() {
  PointCloud c;
  wall(c, 0, 0, 30, 0);
  wall(c, 30, 0, 30, 20);
  wall(c, 30, 20, 0, 20);
  wall(c, 0, 20, 0, 0);
  wall(c, 10, 0, 10, 12);
  wall(c, 10, 12, 22, 12);
  for (const auto& p : {Eigen::Vector2d(24, 5), Eigen::Vector2d(26, 16), Eigen::Vector2d(5, 16)})
    wall(c, p.x(), p.y(), p.x() + 0.5, p.y());
  return c;
}

PointCloud moved(
    const PointCloud& c,
    const Pose4& T_a_b) {  // the cloud that floor b would see: points of a in b's frame
  PointCloud out;
  const Pose4 inv = T_a_b.inverse();
  const double cs = std::cos(inv.theta()), sn = std::sin(inv.theta());
  for (const auto& p : c.points)
    out.points.emplace_back(static_cast<float>(cs * p.x() - sn * p.y() + inv.translation().x()),
                            static_cast<float>(sn * p.x() + cs * p.y() + inv.translation().y()),
                            p.z());
  return out;
}

}  // namespace

TEST(FloorStacking, RecoversTheRelativePoseFromADriftedInitialGuess) {
  const PointCloud a = building();
  const Pose4 truth(0.09, Eigen::Vector3d(3.0, -2.0, 4.0));
  const PointCloud b = moved(a, truth);
  const Pose4 guess(0.09 + 0.10,
                    Eigen::Vector3d(3.0 + 4.0, -2.0 - 3.0, 4.0));  // 4+3 m and 6 degrees off
  std::string why;
  const auto m = match_floor_structure(a, b, guess, StackingOptions(), &why);
  ASSERT_TRUE(m.has_value()) << why;
  EXPECT_NEAR(m->a_to_b.translation().x(), 3.0, 0.3);
  EXPECT_NEAR(m->a_to_b.translation().y(), -2.0, 0.3);
  EXPECT_NEAR(m->a_to_b.theta(), 0.09, 0.02);
  EXPECT_DOUBLE_EQ(m->a_to_b.translation().z(), 4.0);  // the height is the caller's
}

// A floor's frame starts where the floor was reached (an elevator), which can lie far from most of
// its structure. Turned about that origin, the structure swings sideways: the best translation of a
// heading a step off lies metres away, on the side of the same peak. That is not another pose,
// wherever the headings searched fall around the true one (on a raster that the structure fills,
// several headings score alike: a plateau, not a valley).
TEST(FloorStacking, TheSideOfThePeakSeenFromAFarOriginIsNotAnotherPose) {
  const PointCloud a = building();
  const Pose4 truth(0.0, Eigen::Vector3d(-200.0, 0.0, 4.0));  // b's origin 200 m from the building
  const PointCloud b = moved(a, truth);
  for (const double yaw : {0.0, 0.01, 0.02, 0.03, 0.04, 0.05, 0.06, 0.07, 0.08}) {
    SCOPED_TRACE(yaw);
    std::string why;
    const auto m = match_floor_structure(a, b, Pose4(yaw, Eigen::Vector3d(-199.0, 3.0, 4.0)),
                                         StackingOptions(), &why);
    ASSERT_TRUE(m.has_value()) << why;
    EXPECT_FALSE(m->ambiguous);
    const Eigen::Vector3d centre = m->a_to_b.act(Eigen::Vector3d(215, 10, 0));
    EXPECT_NEAR(centre.x(), 15.0, 0.3);
    EXPECT_NEAR(centre.y(), 10.0, 0.3);
    EXPECT_LT(std::abs(m->a_to_b.theta()), 0.02);
  }
}

TEST(FloorStacking, TheOtherWayRoundGivesTheInverse) {
  const PointCloud a = building();
  const Pose4 truth(-0.07, Eigen::Vector3d(-5.0, 2.0, 0.0));
  const PointCloud b = moved(a, truth);
  const auto m = match_floor_structure(b, a, truth.inverse());
  ASSERT_TRUE(m.has_value());
  const Pose4 err = m->a_to_b * truth;
  EXPECT_LT(err.translation().head<2>().norm(), 0.3);
  EXPECT_LT(std::abs(err.theta()), 0.02);
}

// The smaller structure is matched onto the larger one whichever is given first: two floors 30 m
// apart were known to 0.4 m seen from one and not from the other (re-audit MAT-16).
TEST(FloorStacking, TheOtherWayRoundIsKnownNoBetter) {
  const PointCloud a = building();
  const Pose4 truth(0.1, Eigen::Vector3d(30.0, 2.0, 0.0));
  PointCloud b = moved(a, truth);
  b.points.resize(b.points.size() * 2 / 3);
  const auto ab = match_floor_structure(a, b, truth),
             ba = match_floor_structure(b, a, truth.inverse());
  ASSERT_TRUE(ab.has_value());
  ASSERT_TRUE(ba.has_value());
  const Eigen::Matrix4d Ad = ba->a_to_b.AdjointMap();
  const Eigen::Matrix4d seen_back = Ad * ba->covariance * Ad.transpose();
  EXPECT_LT((seen_back - ab->covariance).norm(), 0.05 * ab->covariance.norm());
  EXPECT_GT(std::max(ab->covariance(2, 2), ba->covariance(2, 2)),
            1.3 * std::min(ab->covariance(2, 2), ba->covariance(2, 2)));
}

// One point far from all the rest, or of no place, of a cloud damaged or edited by hand: the image
// took 6 GB with one at 10 km and `strataslam fuse` ended with one at 1000 km (re-audit ROB-02).
TEST(FloorStacking, AFarPointChangesNothing) {
  const PointCloud a = building();
  const Pose4 truth(0.09, Eigen::Vector3d(3.0, -2.0, 4.0));
  const PointCloud b = moved(a, truth);
  const Pose4 guess(0.19, Eigen::Vector3d(7.0, -5.0, 4.0));
  const auto clean = match_floor_structure(a, b, guess);
  ASSERT_TRUE(clean.has_value());
  for (const float far : {1e4f, 1e6f, 1e30f, std::numeric_limits<float>::infinity()}) {
    PointCloud c = b;
    c.points.emplace_back(far, 3.f, 1.f);
    const auto m = match_floor_structure(a, c, guess);
    ASSERT_TRUE(m.has_value()) << far;
    EXPECT_EQ(m->a_to_b.translation(), clean->a_to_b.translation()) << far;
    EXPECT_EQ(m->a_to_b.theta(), clean->a_to_b.theta()) << far;
  }
}

TEST(FloorStacking, FloorsThatDoNotStackAreNotMatched) {
  PointCloud other;  // a different layout
  wall(other, 0, 0, 12, 0);
  wall(other, 12, 0, 12, 25);
  wall(other, 3, 8, 3, 25);
  wall(other, 6, 3, 9, 20);
  std::string why;
  EXPECT_FALSE(match_floor_structure(building(), other, Pose4(0, Eigen::Vector3d(0, 0, 3)),
                                     StackingOptions(), &why)
                   .has_value());
  EXPECT_FALSE(why.empty());
}

TEST(FloorStacking, ARepetitiveLayoutIsAmbiguous) {
  PointCloud corridor;  // two long walls and identical columns every 4 m
  wall(corridor, 0, 0, 60, 0);
  wall(corridor, 0, 6, 60, 6);
  for (double x = 2; x < 60; x += 4) wall(corridor, x, 3, x + 0.5, 3);
  PointCloud
      middle;  // what the other floor saw of it: a stretch of 40 m, which fits at every column
  for (const auto& p : corridor.points)
    if (p.x() >= 10 && p.x() <= 50) middle.points.push_back(p);
  std::string why;
  const auto m = match_floor_structure(corridor, middle, Pose4(0, Eigen::Vector3d(0, 0, 3)),
                                       StackingOptions(), &why);
  EXPECT_FALSE(m.has_value());
  EXPECT_NE(why.find("ambiguous"), std::string::npos) << why;
}

// Two plain walls, 80 m long, and the other floor's 40 m of them: the stretch fits anywhere along
// them, a ridge and not a peak (audit MAT-04: one end of it taken as the answer, 20 m off, "not
// ambiguous", with 0.4 m of uncertainty).
TEST(FloorStacking, AStraightCorridorDoesNotSayWhereAlongIt) {
  PointCloud corridor;
  wall(corridor, 0, 0, 80, 0);
  wall(corridor, 0, 6, 80, 6);
  PointCloud middle;
  for (const auto& p : corridor.points)
    if (p.x() >= 20 && p.x() <= 60) middle.points.push_back(p);
  std::string why;
  const auto m = match_floor_structure(corridor, middle, Pose4(0, Eigen::Vector3d(0, 0, 3)),
                                       StackingOptions(), &why);
  EXPECT_FALSE(m.has_value());
  EXPECT_NE(why.find("ambiguous"), std::string::npos) << why;
  // Allowed to be ambiguous (a level candidate), it says so.
  StackingOptions o;
  o.allow_ambiguous = true;
  const auto a = match_floor_structure(corridor, middle, Pose4(0, Eigen::Vector3d(0, 0, 3)), o);
  ASSERT_TRUE(a.has_value());
  EXPECT_TRUE(a->ambiguous);
}

TEST(FloorStacking, TooLittleStructureIsRefused) {
  PointCloud tiny;
  wall(tiny, 0, 0, 3, 0);
  std::string why;
  EXPECT_FALSE(
      match_floor_structure(tiny, building(), Pose4(), StackingOptions(), &why).has_value());
  EXPECT_NE(why.find("too little"), std::string::npos) << why;
}

TEST(FloorStacking, FloorsAndCeilingsAreNotStructure) {
  PointCloud a = building(), b = moved(a, Pose4(0.0, Eigen::Vector3d(2, 1, 3)));
  std::mt19937 rng(7);
  std::uniform_real_distribution<float> ux(-5, 35), uy(-5, 25);
  for (int i = 0; i < 40000; ++i) {  // a floor at z = 0 and a ceiling at z = 3.4 on both clouds
    b.points.emplace_back(ux(rng), uy(rng), 0.0f);
    b.points.emplace_back(ux(rng), uy(rng), 3.4f);
  }
  const auto m = match_floor_structure(a, b, Pose4(0.02, Eigen::Vector3d(1.5, 1.5, 3)));
  ASSERT_TRUE(m.has_value());
  EXPECT_NEAR(m->a_to_b.translation().x(), 2.0, 0.3);
}

TEST(SameLevel, AFloorSplitByDriftIsACandidateAndAFloorAboveIsNot) {
  // The same structure seen as two floors: 1.6 m apart (a drift of the odometry in z) or a storey
  // up (4 m).
  const PointCloud a = building();
  const Pose4 split(0.05, Eigen::Vector3d(1.0, -1.0, 1.6));
  std::string why;
  const auto c = same_level_candidate(2, a, 3, moved(a, split), split, FusionOptions(), &why);
  ASSERT_TRUE(c.has_value()) << why;
  EXPECT_EQ(c->a, 2);
  EXPECT_EQ(c->b, 3);
  EXPECT_DOUBLE_EQ(c->dz, 1.6);
  EXPECT_GE(c->score, FusionOptions().same_level_min_score);
  const Pose4 storey(0.05, Eigen::Vector3d(1.0, -1.0, 4.0));
  EXPECT_FALSE(
      same_level_candidate(2, a, 3, moved(a, storey), storey, FusionOptions(), &why).has_value());
  EXPECT_EQ(why, "heights too far apart");
}

TEST(SameLevel, FloorsWithDifferentStructureAreNotCandidates) {
  PointCloud other;  // a long corridor, nothing like the building
  wall(other, 0, 0, 60, 0);
  wall(other, 0, 3, 60, 3);
  const Pose4 near(0.0, Eigen::Vector3d(0, 0, 1.0));
  EXPECT_FALSE(same_level_candidate(0, building(), 1, other, near).has_value());
}

// A long corridor matches itself slid by a column (ADR-0088). The transitions that placed one floor
// on the other say how far off that placement can be: a pose they rule out competes no more, and
// the match is made. They never make one the structure does not: when the best pose lies outside
// what they allow, it is judged against every other, as without them.
TEST(FloorStacking, TheTransitionsRuleOutThePosesTheyExclude) {
  PointCloud corridor;  // as above: two long walls and identical columns every 4 m
  wall(corridor, 0, 0, 60, 0);
  wall(corridor, 0, 6, 60, 6);
  for (double x = 2; x < 60; x += 4) wall(corridor, x, 3, x + 0.5, 3);
  PointCloud middle;
  for (const auto& p : corridor.points)
    if (p.x() >= 10 && p.x() <= 50) middle.points.push_back(p);
  StackingOptions o;
  o.prior_xy_sigma = 0.2;    // m: a ride's relative pose
  o.prior_yaw_sigma = 0.03;  // rad
  std::string why;
  const auto near =
      match_floor_structure(corridor, middle, Pose4(0.01, Eigen::Vector3d(0.4, 0, 3)), o, &why);
  ASSERT_TRUE(near.has_value()) << why;
  EXPECT_FALSE(near->ambiguous);
  // Where it puts the middle of the stretch seen (a long thin structure trades a little yaw for a
  // sideways shift at its origin, 30 m away): on itself, and not a column along.
  const Eigen::Vector3d centre = near->a_to_b.act(Eigen::Vector3d(30, 3, 0));
  EXPECT_NEAR(centre.x(), 30.0, 0.3);
  EXPECT_NEAR(centre.y(), 3.0, 0.3);
  EXPECT_LT(std::abs(near->a_to_b.theta()), 1.5 * M_PI / 180.0);
  EXPECT_GT(near->ruled_out, near->score / o.peak_ratio);  // the column beside it, ruled out
  // Between two columns: both lie outside what the transitions allow (1 m), the best one is judged
  // against the other.
  const auto between =
      match_floor_structure(corridor, middle, Pose4(0, Eigen::Vector3d(2.0, 0, 3)), o, &why);
  EXPECT_FALSE(between.has_value());
  EXPECT_NE(why.find("ambiguous"), std::string::npos) << why;
  // A loose prior (a floor placed through an unmeasured change) rules nothing out.
  o.prior_xy_sigma = 30.0;
  o.prior_yaw_sigma = 1.0;
  EXPECT_FALSE(
      match_floor_structure(corridor, middle, Pose4(0, Eigen::Vector3d(0.4, 0, 3)), o, &why));
}

// A floor reached across a turn nothing measured (ADR-0170): its heading is unknown, and a building
// that is the same turned half round fits at two poses. Where the body was blind is a point both
// frames know (within how far it may have walked): only the pose that keeps it competes.
TEST(FloorStacking, TheBlindPointTellsApartTheHeadingsASymmetricBuildingFits) {
  PointCloud a;  // a rectangle, and inner walls the same turned half round about its centre
  wall(a, 0, 0, 30, 0);
  wall(a, 30, 0, 30, 20);
  wall(a, 30, 20, 0, 20);
  wall(a, 0, 20, 0, 0);
  wall(a, 8, 0, 8, 8);
  wall(a, 22, 20, 22, 12);
  wall(a, 12, 10, 18, 10);
  const Pose4 truth(1.6, Eigen::Vector3d(25.0, -12.0, 3.0));  // b turned 92 deg, far away
  const PointCloud b = moved(a, truth);
  const Eigen::Vector2d at(6.0, 4.0);  // where the body was blind, in a's frame
  const Eigen::Vector2d in_b = truth.inverse().act(Eigen::Vector3d(at.x(), at.y(), 0)).head<2>();
  StackingOptions o;
  o.yaw_window_deg = 180.0;
  o.search_radius = 60.0;
  const Pose4 start(0.0, Eigen::Vector3d(at.x() - in_b.x(), at.y() - in_b.y(), 3.0));
  std::string why;
  EXPECT_FALSE(match_floor_structure(a, b, start, o, &why).has_value());
  EXPECT_NE(why.find("ambiguous"), std::string::npos) << why;

  o.pivot = StackingOptions::Pivot{at, in_b, 3.0};
  const auto m = match_floor_structure(a, b, start, o, &why);
  ASSERT_TRUE(m.has_value()) << why;
  EXPECT_NEAR(Pose4::WrapAngle(m->a_to_b.theta() - truth.theta()), 0.0, 0.03);
  EXPECT_NEAR(m->a_to_b.translation().x(), truth.translation().x(), 0.3);
  EXPECT_NEAR(m->a_to_b.translation().y(), truth.translation().y(), 0.3);
  // Both ways round: b's structure larger than a's swaps them inside.
  const auto inv = match_floor_structure(
      b, a, start.inverse(),
      [&] {
        StackingOptions s = o;
        s.pivot = StackingOptions::Pivot{in_b, at, 3.0};
        return s;
      }(),
      &why);
  ASSERT_TRUE(inv.has_value()) << why;
  EXPECT_NEAR(Pose4::WrapAngle(inv->a_to_b.theta() + truth.theta()), 0.0, 0.03);

  // A blind point no pose of the structure keeps: no match.
  o.pivot = StackingOptions::Pivot{Eigen::Vector2d(200.0, 200.0), in_b, 3.0};
  EXPECT_FALSE(match_floor_structure(a, b, start, o, &why).has_value());
  EXPECT_NE(why.find("blind point"), std::string::npos) << why;
}

// The walls' direction (ADR-0225): the building's axes, wherever its floor's frame is turned; none
// that is clear for a round building.
TEST(FloorStacking, TheWallsTellTheBuildingsAxesUnlessItIsRound) {
  for (const double yaw : {0.2, -0.3, 0.01}) {
    const auto w = wall_direction(moved(building(), Pose4(yaw, Eigen::Vector3d(3, -2, 0))));
    ASSERT_TRUE(w.has_value());
    EXPECT_TRUE(w->clear()) << w->share << " " << w->elsewhere;
    EXPECT_NEAR(std::remainder(w->yaw + yaw, M_PI / 2) * 180 / M_PI, 0.0, 0.5);
  }
  PointCloud round;
  for (int k = 0; k < 72; ++k) {
    const double a = k * M_PI / 36, b = (k + 1) * M_PI / 36;
    wall(round, 15 * std::cos(a), 15 * std::sin(a), 15 * std::cos(b), 15 * std::sin(b));
  }
  const auto r = wall_direction(round);
  ASSERT_TRUE(r.has_value());
  EXPECT_FALSE(r->clear()) << r->share << " " << r->elsewhere;
  EXPECT_FALSE(wall_direction(PointCloud()).has_value());
}
