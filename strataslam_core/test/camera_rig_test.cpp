// Several cameras as one (ADR-0242): their frames put together, and the pose they give together.
#include "strataslam/sensors/camera_rig.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <memory>
#include <random>
#include <vector>

#include "strataslam/frontend/rig_pose.hpp"
#include "strataslam/frontend/visual_frontend.hpp"

using namespace strataslam;

namespace {

constexpr Timestamp kMs = 1'000'000;

std::shared_ptr<const RgbdFrame> at(double ms) {
  auto f = std::make_shared<RgbdFrame>();
  f->stamp = static_cast<Timestamp>(ms * kMs);
  return f;
}

/// "camera@ms camera@ms ..." of a rig frame, the leader first.
std::string said(const RigFrame& f) {
  std::string out;
  for (const auto& v : f.views)
    out += (out.empty() ? "" : " ") + std::to_string(v.camera) + "@" +
           std::to_string(v.frame->stamp / kMs);
  return out;
}

CameraIntrinsics vga() {
  CameraIntrinsics K;
  K.width = 640;
  K.height = 480;
  K.fx = K.fy = 525.0;
  K.cx = 319.5;
  K.cy = 239.5;
  return K;
}

gtsam::Pose3 looking(double yaw_deg) {
  return gtsam::Pose3(gtsam::Rot3::Yaw(yaw_deg * M_PI / 180.0), gtsam::Point3(0, 0, 0)) *
         Extrinsics::ForwardCamera();
}

/// Four cameras, one a side, among landmarks all round, and what each sees of them.
struct Ring {
  std::vector<RigCamera> cameras;
  std::vector<Eigen::Vector3d> points;
  std::vector<Descriptor> descriptors;
  std::mt19937 rng{5};

  explicit Ring(size_t n) {
    for (const double yaw : {0.0, 90.0, 180.0, 270.0})
      cameras.push_back({vga(), looking(yaw), 1.0, cameras.size()});
    std::uniform_real_distribution<double> angle(-M_PI, M_PI), range(2.0, 5.0), height(-1.0, 1.0);
    std::uniform_int_distribution<int> byte(0, 255);
    for (size_t i = 0; i < n; ++i) {
      const double a = angle(rng), r = range(rng);
      points.emplace_back(r * std::cos(a), r * std::sin(a), height(rng));
      Descriptor d;
      for (auto& b : d) b = static_cast<uint8_t>(byte(rng));
      descriptors.push_back(d);
    }
  }
  /// What camera `c`, with the base at `T`, sees, with `px` of noise.
  VisualObservation see(size_t c, const gtsam::Pose3& T, double px) {
    std::normal_distribution<double> noise(0.0, 1.0);
    const RigCamera& cam = cameras[c];
    VisualObservation o;
    for (size_t i = 0; i < points.size(); ++i) {
      const Eigen::Vector3d p = (T * cam.T_base_cam).transformTo(points[i]);
      if (p.z() < 0.3) continue;
      const double u = cam.K.fx * p.x() / p.z() + cam.K.cx, v = cam.K.fy * p.y() / p.z() + cam.K.cy;
      if (u < 0 || v < 0 || u >= cam.K.width || v >= cam.K.height) continue;
      RgbKeypoint k;
      k.u = static_cast<float>(u + px * noise(rng));
      k.v = static_cast<float>(v + px * noise(rng));
      k.response = 1.f;
      k.descriptor = descriptors[i];
      o.keypoints.push_back(k);
      o.p_cam.push_back(p * (1.0 + 0.003 * noise(rng)));
    }
    return o;
  }
  RigObservation see_all(const gtsam::Pose3& T, double px) {
    RigObservation rig;
    for (size_t c = 0; c < cameras.size(); ++c) {
      rig.cameras.push_back(cameras[c]);
      rig.obs.push_back(see(c, T, px));
    }
    return rig;
  }
};

double metres_apart(const gtsam::Pose3& a, const gtsam::Pose3& b) {
  return (a.translation() - b.translation()).norm();
}
double degrees_apart(const gtsam::Pose3& a, const gtsam::Pose3& b) {
  return gtsam::Rot3::Logmap(a.rotation().between(b.rotation())).norm() * 180.0 / M_PI;
}

}  // namespace

TEST(CameraRig, TheFramesOfOneMomentGoTogether) {
  CameraRig rig(2);
  for (size_t c = 0; c < 3; ++c) rig.add(c, at(967));  // each has spoken
  EXPECT_TRUE(rig.add(1, at(998)).empty());            // an extra may come first
  EXPECT_TRUE(rig.add(0, at(1000)).empty());
  auto out = rig.add(2, at(1002));
  ASSERT_EQ(out.size(), 1u);
  EXPECT_EQ(said(out[0]), "0@1000 1@998 2@1002");
  EXPECT_EQ(out[0].stamp(), 1000 * kMs);
  // An extra that has a frame near enough is not waited for until its next one.
  rig.add(0, at(1033));
  rig.add(1, at(1031));
  out = rig.add(2, at(1030));
  ASSERT_EQ(out.size(), 1u);
  EXPECT_EQ(said(out[0]), "0@1033 1@1031 2@1030");
}

TEST(CameraRig, AnExtraThatIsQuietOrSlowDoesNotHoldTheRestForLong) {
  CameraRig rig(2);
  auto out = rig.add(0, at(1000));  // nobody else has spoken
  ASSERT_EQ(out.size(), 1u);
  EXPECT_EQ(said(out[0]), "0@1000");
  rig.add(1, at(1001));
  out = rig.add(0, at(1100));  // camera 1 speaks: waited for until the next primary's frame
  EXPECT_TRUE(out.empty());
  out = rig.add(0, at(1200));
  ASSERT_EQ(out.size(), 1u);
  EXPECT_EQ(said(out[0]), "0@1100");
  // A second later it is not waited for at all.
  rig.add(0, at(1900));
  out = rig.add(0, at(2100));
  ASSERT_EQ(out.size(), 2u);
  EXPECT_EQ(said(out[1]), "0@2100");
}

TEST(CameraRig, AFasterCameraGivesItsNearestFrames) {
  CameraRig rig(1);
  std::vector<std::string> got;
  for (int i = 0; i < 9; ++i) {  // the primary at 10 Hz, the extra at 30 Hz, 10 ms ahead
    if (i % 3 == 1)
      for (const auto& f : rig.add(0, at(1000 + 100 * (i / 3)))) got.push_back(said(f));
    for (const auto& f : rig.add(1, at(990 + 33.3 * i - 33.3))) got.push_back(said(f));
  }
  EXPECT_EQ(got, (std::vector<std::string>{"0@1000 1@990", "0@1100 1@1089", "0@1200 1@1189"}));
  EXPECT_EQ(rig.joined(0), 3u);
  EXPECT_GE(rig.left_out(0), 4u);
}

TEST(CameraRig, AnExtraLeadsWhileThePrimaryIsSilent) {
  CameraRig rig(2);
  std::vector<std::string> got;
  const auto put = [&](size_t c, double ms) {
    for (const auto& f : rig.add(c, at(ms))) got.push_back(said(f));
  };
  for (int i = 0; i < 20; ++i) {
    if (i < 3 || i > 15) put(0, 1000 + 100 * i);
    put(1, 1001 + 100 * i);
    put(2, 1002 + 100 * i);
    if (i == 10) {
      EXPECT_TRUE(rig.primary_silent());
    }
  }
  EXPECT_FALSE(rig.primary_silent());
  EXPECT_EQ(std::count(got.begin(), got.end(), "1@2001 2@2002"), 1);
  EXPECT_EQ(got.back(), "0@2900 1@2901 2@2902");
  // Never back in time, and no frame twice.
  std::vector<std::string> frames;
  long last = 0;
  for (const auto& g : got) {
    const long t = std::stol(g.substr(g.find('@') + 1));
    EXPECT_GT(t, last);
    last = t;
    for (size_t i = 0; i < g.size();
         i = g.find(' ', i) == std::string::npos ? g.size() : g.find(' ', i) + 1)
      frames.push_back(g.substr(i, g.find(' ', i) - i));
  }
  std::sort(frames.begin(), frames.end());
  EXPECT_EQ(std::adjacent_find(frames.begin(), frames.end()), frames.end());
}

TEST(CameraRig, ACameraOnAnotherClockJoinsNothingAndHoldsNothing) {
  CameraRig rig(1);
  size_t given = 0;
  for (int i = 0; i < 50; ++i) {
    rig.add(1, at(900'000 + 33 * i));
    for (const auto& f : rig.add(0, at(1000 + 33 * i))) {
      EXPECT_EQ(f.views.size(), 1u);
      ++given;
    }
  }
  EXPECT_GE(given, 49u);
  EXPECT_EQ(rig.joined(0), 0u);
}

TEST(CameraRig, ABagPlayedAgainStartsOver) {
  CameraRig rig(1);
  for (int i = 0; i < 30; ++i) {
    rig.add(0, at(100'000 + 33 * i));
    rig.add(1, at(100'001 + 33 * i));
  }
  std::vector<std::string> got;
  for (int i = 0; i < 5; ++i) {
    for (const auto& f : rig.add(0, at(1000 + 33 * i))) got.push_back(said(f));
    for (const auto& f : rig.add(1, at(1001 + 33 * i))) got.push_back(said(f));
  }
  for (const auto& f : rig.flush()) got.push_back(said(f));
  ASSERT_GE(got.size(), 3u);
  EXPECT_EQ(got.back(), "0@1132 1@1133");
}

// Eight landmarks in each camera, under what any of them needs alone, and a third of the matches
// wrong: together they give the pose, from a guess half a metre and 20 degrees off.
TEST(RigPose, AFewLandmarksInEachCameraAreEnoughTogether) {
  Ring ring(400);
  const gtsam::Pose3 truth(gtsam::Rot3::Yaw(0.35), gtsam::Point3(0.4, -0.3, 0.05));
  std::vector<RigMatch> matches;
  std::uniform_real_distribution<double> wrong(-3.0, 3.0);
  for (size_t c = 0; c < 4; ++c) {
    const auto o = ring.see(c, truth, 0.5);
    ASSERT_GE(o.keypoints.size(), 12u);
    for (size_t i = 0; i < 12; ++i) {
      const auto& k = o.keypoints[i];
      const size_t li = std::find(ring.descriptors.begin(), ring.descriptors.end(), k.descriptor) -
                        ring.descriptors.begin();
      Eigen::Vector3d p = ring.points[li];
      if (i >= 8) p = Eigen::Vector3d(wrong(ring.rng), wrong(ring.rng), wrong(ring.rng));
      matches.push_back({c, p, Eigen::Vector2d(k.u, k.v), o.p_cam[i]});
    }
  }
  const RigPose r = solve_rig_pose(matches, ring.cameras, gtsam::Pose3(), RigPoseConfig());
  ASSERT_TRUE(r.ok);
  EXPECT_GE(r.inliers.size(), 30u);
  for (const int i : r.inliers) EXPECT_LT(i % 12, 8) << "a wrong match kept";
  EXPECT_LT(metres_apart(r.T_obj_base, truth), 0.01);
  EXPECT_LT(degrees_apart(r.T_obj_base, truth), 0.2);
  // The same matches, the same pose.
  const RigPose again = solve_rig_pose(matches, ring.cameras, gtsam::Pose3(), RigPoseConfig());
  EXPECT_TRUE(again.T_obj_base.equals(r.T_obj_base, 0.0));
}

TEST(RigPose, TooFewOrOnlyWrongMatchesGiveNoPose) {
  Ring ring(10);
  EXPECT_FALSE(solve_rig_pose({}, ring.cameras, gtsam::Pose3(), RigPoseConfig()).ok);
  std::vector<RigMatch> matches;
  std::uniform_real_distribution<double> u(0.0, 600.0), x(-4.0, 4.0);
  for (int i = 0; i < 40; ++i)
    matches.push_back({static_cast<size_t>(i % 4),
                       {x(ring.rng), x(ring.rng), x(ring.rng)},
                       {u(ring.rng), u(ring.rng) * 0.75},
                       Eigen::Vector3d(0.1, 0.1, 2.0 + 0.01 * i)});
  EXPECT_LT(solve_rig_pose(matches, ring.cameras, gtsam::Pose3(), RigPoseConfig()).inliers.size(),
            12u);
}

// Most matches agree on a pose the body cannot have reached: it is not taken, the one near is.
TEST(RigPose, NoFurtherFromTheGuessThanTheBodyCanBe) {
  Ring ring(400);
  const gtsam::Pose3 truth(gtsam::Rot3::Yaw(0.02), gtsam::Point3(0.03, 0.0, 0.0));
  const gtsam::Pose3 off(gtsam::Rot3(), gtsam::Point3(0.6, 0.0, 0.0));
  std::vector<RigMatch> matches;
  for (size_t c = 0; c < 4; ++c) {
    const auto o = ring.see(c, truth, 0.3);
    for (size_t i = 0; i < 25 && i < o.keypoints.size(); ++i) {
      const auto& k = o.keypoints[i];
      const Eigen::Vector3d p = (truth * ring.cameras[c].T_base_cam).transformFrom(*o.p_cam[i]);
      matches.push_back(
          {c, i < 10 ? p : off.transformFrom(p), Eigen::Vector2d(k.u, k.v), o.p_cam[i]});
    }
  }
  RigPoseConfig cfg;
  const RigPose anywhere = solve_rig_pose(matches, ring.cameras, gtsam::Pose3(), cfg);
  ASSERT_TRUE(anywhere.ok);
  EXPECT_LT(metres_apart(anywhere.T_obj_base, off * truth), 0.02);
  cfg.reach_m = 0.2;
  cfg.reach_rad = 0.2;
  const RigPose near = solve_rig_pose(matches, ring.cameras, gtsam::Pose3(), cfg);
  ASSERT_TRUE(near.ok);
  EXPECT_LT(metres_apart(near.T_obj_base, truth), 0.02);
}

// Through a glass the left camera measures everything at 0.4 of its distance, and it sees more than
// the others together: the way made is still the true one.
TEST(RigTracker, ACameraBehindAGlassDoesNotShortenTheWay) {
  Ring ring(1200);
  const auto view = [&](const gtsam::Pose3& T) {
    RigObservation rig = ring.see_all(T, 0.3);
    for (size_t c = 0; c < 4; ++c) {
      auto& o = rig.obs[c];
      if (c == 1) {
        for (auto& p : o.p_cam) *p *= 0.4;
        continue;
      }
      // Always the same landmarks: those whose descriptor says so.
      VisualObservation few;
      for (size_t i = 0; i < o.keypoints.size(); ++i)
        if (o.keypoints[i].descriptor[0] % 5 == 0) {
          few.keypoints.push_back(o.keypoints[i]);
          few.p_cam.push_back(o.p_cam[i]);
        }
      o = few;
    }
    return rig;
  };
  VisualTracker tracker{VisualTrackerConfig()};
  gtsam::Pose3 at, step;
  tracker.initialize(view(at), at);
  for (int i = 1; i <= 80; ++i) {
    const gtsam::Pose3 truth(gtsam::Rot3(), gtsam::Point3(0.015 * i, 0, 0));
    const RigObservation rig = view(truth);
    const auto r = tracker.track(rig, at * step, false);
    ASSERT_TRUE(r.ok) << "frame " << i;
    step = at.between(r.T_odom_base);
    at = r.T_odom_base;
    if (r.want_keyframe) tracker.insert_keyframe(rig, at);
  }
  EXPECT_NEAR(at.x(), 1.2, 0.06);
}

// A landmark the front camera found is the left one's after a turn to the right: the map is the
// robot's, not a camera's.
TEST(RigTracker, WhatOneCameraFoundAnotherTracks) {
  Ring ring(600);
  VisualTrackerConfig cfg;
  VisualTracker tracker(cfg);
  RigObservation front;
  front.cameras = {ring.cameras[0]};
  front.obs = {ring.see(0, gtsam::Pose3(), 0.3)};
  tracker.initialize(front, gtsam::Pose3());
  const size_t known = tracker.map_size();
  const gtsam::Pose3 turned(gtsam::Rot3::Yaw(-M_PI / 2), gtsam::Point3(0, 0, 0));
  RigObservation left;
  left.cameras = {ring.cameras[1]};
  left.obs = {ring.see(1, turned, 0.3)};
  const auto r = tracker.track(left, turned, false);
  ASSERT_TRUE(r.ok);
  EXPECT_GT(r.inliers, 0.5 * static_cast<double>(known));
  EXPECT_LT(metres_apart(r.T_odom_base, turned), 0.02);
  ASSERT_EQ(tracker.last_rig_use().size(), 1u);
  EXPECT_EQ(std::count(tracker.last_rig_use()[0].begin(), tracker.last_rig_use()[0].end(),
                       KeypointUse::Inlier),
            r.inliers);
}

// A keyframe made with little followed: what is followed grows with the landmarks it added, and the
// next one is due when that falls, not when it falls under the little there was at the keyframe.
TEST(RigTracker, AKeyframeIsDueWhenTheMostFollowedSinceTheLastOneFalls) {
  Ring ring(600);
  VisualTracker tracker{VisualTrackerConfig()};
  const auto view = [&](size_t c) {
    RigObservation o;
    o.cameras = {ring.cameras[c]};
    o.obs = {ring.see(c, gtsam::Pose3(), 0.3)};
    return o;
  };
  RigObservation all = view(0);
  tracker.initialize(all, gtsam::Pose3());
  for (size_t c = 1; c < 4; ++c) {
    const RigObservation one = view(c);
    all.cameras.push_back(one.cameras[0]);
    all.obs.push_back(one.obs[0]);
  }
  ASSERT_TRUE(tracker.track(all, gtsam::Pose3(), false).ok);  // the front's landmarks only
  tracker.insert_keyframe(all, gtsam::Pose3());               // and now all the others'
  EXPECT_FALSE(tracker.track(all, gtsam::Pose3(), false).want_keyframe);
  // As much as at the keyframe, a quarter of what was followed since.
  const auto r = tracker.track(view(0), gtsam::Pose3(), false);
  ASSERT_TRUE(r.ok);
  EXPECT_TRUE(r.want_keyframe);
}

/// The rig's frame number `i` at 15 Hz, the base at `T`: the depths in the pixels around each
/// keypoint, none of either in a `blind` camera.
struct Shot {
  RigFrame rig;
  SensorFrame frame;
  Shot(Ring& ring, int i, const gtsam::Pose3& T, bool blind = false) {
    for (size_t c = 0; c < 4; ++c) {
      auto f = std::make_shared<RgbdFrame>();
      f->stamp = static_cast<Timestamp>(std::llround(1e9 * (1.0 + i / 15.0)));
      f->K = vga();
      f->depth = {f->K.width, f->K.height,
                  std::vector<float>(static_cast<size_t>(f->K.width) * f->K.height, 0.f)};
      const auto o = ring.see(c, T, 0.3);
      for (size_t k = 0; k < o.keypoints.size() && !blind; ++k) {
        f->keypoints.push_back(o.keypoints[k]);
        const int u = static_cast<int>(o.keypoints[k].u), v = static_cast<int>(o.keypoints[k].v);
        for (int dv = -2; dv <= 2; ++dv)
          for (int du = -2; du <= 2; ++du)
            if (u + du >= 0 && v + dv >= 0 && u + du < f->K.width && v + dv < f->K.height)
              f->depth.meters[static_cast<size_t>(v + dv) * f->K.width + u + du] =
                  static_cast<float>(o.p_cam[k]->z());
      }
      rig.views.push_back({c, f});
    }
    frame.stamp = rig.stamp();
    frame.rig = &rig;
    frame.rgbd = rig.views.front().frame.get();
  }
};

VisualFrontend ring_frontend(const Ring& ring, const VisualFrontendConfig& cfg) {
  return VisualFrontend(
      cfg, ring.cameras[0].T_base_cam,
      {ring.cameras[1].T_base_cam, ring.cameras[2].T_base_cam, ring.cameras[3].T_base_cam});
}

// One moment nothing is recognized, and the next nothing is seen for half a second: the base goes
// on as it was going. Blind for longer, it is lost.
TEST(RigFrontend, GoesOnAsItWasGoingThroughAMomentWithoutMatches) {
  Ring ring(900), other(900);
  VisualFrontend fe = ring_frontend(ring, VisualFrontendConfig());
  const auto pose = [](int i) {
    return gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(0.5 * i / 15.0, 0, 0));
  };
  for (int i = 0; i < 45; ++i) {
    // From frame 15 on, the descriptors of another place at the same points.
    if (i == 15)
      ring.descriptors = other.descriptors,
      std::reverse(ring.descriptors.begin(), ring.descriptors.end());
    const Shot shot(ring, i, pose(i), i >= 25 && i < 32);
    const auto r = fe.process(shot.frame);
    ASSERT_TRUE(r.valid) << "frame " << i;
    EXPECT_LT(metres_apart(r.T_odom_base, pose(i)), 0.06) << "frame " << i;
  }
  bool valid = true;
  for (int i = 45; i < 65; ++i) valid = fe.process(Shot(ring, i, pose(i), true).frame).valid;
  EXPECT_FALSE(valid);
}

// What a floor mirrors makes the base climb without its nose rising: not on the ground.
TEST(RigFrontend, OnTheGroundItDoesNotLeaveItsFloorPlane) {
  for (const bool on_ground : {false, true}) {
    Ring ring(900);
    VisualFrontendConfig cfg;
    cfg.on_ground = on_ground;
    VisualFrontend fe = ring_frontend(ring, cfg);
    FrontendResult r;
    for (int i = 0; i <= 45; ++i)
      r = fe.process(
          Shot(ring, i, gtsam::Pose3(gtsam::Rot3(), {i / 45.0, 0, 0.1 * i / 45.0})).frame);
    ASSERT_TRUE(r.valid);
    if (on_ground)
      EXPECT_LT(r.T_odom_base.z(), 0.05);
    else
      EXPECT_NEAR(r.T_odom_base.z(), 0.1, 0.01);
    EXPECT_NEAR(r.T_odom_base.x(), 1.0, 0.03);
  }
}

// The robot drives while the front camera sees nothing: the others carry the pose. The cameras do
// not open at once (12 ms apart, at 1 m/s and 1 rad/s: 1.2 cm and 0.7 deg).
TEST(RigFrontend, TheOthersFollowTheMotionWhileOneIsBlind) {
  Ring ring(900);
  VisualFrontend fe(
      VisualFrontendConfig(), ring.cameras[0].T_base_cam,
      {ring.cameras[1].T_base_cam, ring.cameras[2].T_base_cam, ring.cameras[3].T_base_cam});
  const auto pose = [](double t) {
    return gtsam::Pose3::Expmap((gtsam::Vector6() << 0, 0, 1.0 * t, 1.0 * t, 0, 0).finished());
  };
  FrontendResult r;
  for (int i = 0; i < 20; ++i) {
    RigFrame rig;
    for (size_t c = 0; c < 4; ++c) {
      const double t = i / 15.0 + 0.012 * static_cast<double>(c);
      auto f = std::make_shared<RgbdFrame>();
      f->stamp = static_cast<Timestamp>(std::llround(1e9 * (1.0 + t)));
      f->K = vga();
      f->depth = {f->K.width, f->K.height,
                  std::vector<float>(static_cast<size_t>(f->K.width) * f->K.height, 0.f)};
      const auto o = ring.see(c, pose(t), 0.3);
      for (size_t k = 0; k < o.keypoints.size() && !(c == 0 && i >= 5); ++k) {
        f->keypoints.push_back(o.keypoints[k]);
        // Its depth in the pixels around it.
        const int u = static_cast<int>(o.keypoints[k].u), v = static_cast<int>(o.keypoints[k].v);
        for (int dv = -2; dv <= 2; ++dv)
          for (int du = -2; du <= 2; ++du)
            if (u + du >= 0 && v + dv >= 0 && u + du < f->K.width && v + dv < f->K.height)
              f->depth.meters[static_cast<size_t>(v + dv) * f->K.width + u + du] =
                  static_cast<float>(o.p_cam[k]->z());
      }
      rig.views.push_back({c, f});
    }
    SensorFrame sf;
    sf.stamp = rig.stamp();
    sf.rig = &rig;
    sf.rgbd = rig.views.front().frame.get();
    r = fe.process(sf);
    ASSERT_TRUE(r.valid) << "frame " << i;
    EXPECT_LT(metres_apart(r.T_odom_base, pose(i / 15.0)), 0.03) << "frame " << i;
    EXPECT_LT(degrees_apart(r.T_odom_base, pose(i / 15.0)), 0.45) << "frame " << i;
  }
  EXPECT_EQ(r.quality.state, TrackingState::Good);
  const auto& kf = fe.last_keyframe();
  ASSERT_EQ(kf.others.size(), 3u);
  EXPECT_EQ(kf.others[2].camera, 3u);
}
