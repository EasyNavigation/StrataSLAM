// A backup IMU that takes over while the primary is silent, frozen or saturated (ADR-0196).
#include "strataslam/sensors/imu_failover.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <random>
#include <tuple>
#include <vector>

using namespace strataslam;

namespace {

constexpr Timestamp kMs = 1'000'000;

/// Two IMUs on one body: the backup turned 90 deg about z and 30 deg about x from the primary,
/// 0.3 m from it, with biases of its own; both at 200 Hz, the backup 1 ms after.
struct Rig {
  Eigen::Matrix3d R_pb;  // the backup's axes in the primary's frame
  Eigen::Vector3d lever{0.2, -0.1, 0.2};
  Eigen::Vector3d bias_g{0.01, -0.02, 0.005}, bias_a{0.15, -0.1, 0.2};  // the backup's, its frame
  std::mt19937 rng{7};
  std::normal_distribution<double> noise{0.0, 1.0};

  Rig() {
    R_pb = (Eigen::AngleAxisd(M_PI / 2, Eigen::Vector3d::UnitZ()) *
            Eigen::AngleAxisd(M_PI / 6, Eigen::Vector3d::UnitX()))
               .toRotationMatrix();
  }
  static Eigen::Vector3d gyro(double t) {
    return {0.1 * std::sin(t), 0.05 * std::cos(2 * t), 0.5 + 0.2 * std::sin(0.5 * t)};
  }
  static Eigen::Vector3d accel(double t) {
    return {0.3 * std::sin(3 * t), 0.2 * std::cos(t), 9.81};
  }
  ImuSample primary(Timestamp stamp) {
    const double t = 1e-9 * static_cast<double>(stamp);
    ImuSample m;
    m.stamp = stamp;
    m.gyro = gyro(t) + 1e-3 * Eigen::Vector3d(noise(rng), noise(rng), noise(rng));
    m.accel = accel(t) + 1e-2 * Eigen::Vector3d(noise(rng), noise(rng), noise(rng));
    return m;
  }
  ImuSample backup(Timestamp stamp) {
    const double t = 1e-9 * static_cast<double>(stamp);
    const Eigen::Vector3d w = gyro(t);
    ImuSample m;
    m.stamp = stamp;
    m.gyro =
        R_pb.transpose() * w + bias_g + 1e-3 * Eigen::Vector3d(noise(rng), noise(rng), noise(rng));
    m.accel = R_pb.transpose() * (accel(t) - w.cross(w.cross(lever))) + bias_a +
              1e-2 * Eigen::Vector3d(noise(rng), noise(rng), noise(rng));
    return m;
  }
};

/// Runs both IMUs from `from` to `to` (ms); `primary_on(ms)` says whether the primary speaks.
template <class F, class G>
std::vector<ImuSample> run(Rig& rig, ImuFailover& f, int from, int to, F primary_on, G edit) {
  std::vector<ImuSample> out;
  for (int ms = from; ms < to; ms += 5) {
    if (primary_on(ms)) {
      ImuSample p = rig.primary(ms * kMs);
      edit(ms, p);
      for (auto& s : f.primary(p)) out.push_back(s);
    }
    for (auto& s : f.backup(rig.backup((ms + 1) * kMs))) out.push_back(s);
  }
  return out;
}

const auto kAlways = [](int) { return true; };
const auto kAsIs = [](int, ImuSample&) {};

}  // namespace

// Both healthy: the primary's samples go, the backup's do not, and the offsets are learned.
TEST(ImuFailover, AHealthyPrimaryLeadsAndTheOffsetsAreLearned) {
  Rig rig;
  ImuFailover f(rig.R_pb, rig.lever);
  const auto out = run(rig, f, 0, 60'000, kAlways, kAsIs);
  EXPECT_EQ(out.size(), 12000u);
  EXPECT_FALSE(f.on_backup());
  EXPECT_EQ(f.takeovers(), 0u);
  ASSERT_TRUE(f.offsets_learned());
  EXPECT_LT((f.gyro_offset() - rig.R_pb * rig.bias_g).norm(), 2e-3);
  // The centripetal force of the lever is not part of the offset.
  EXPECT_LT((f.accel_offset() - rig.R_pb * rig.bias_a).norm(), 0.03);
}

// The primary falls silent: within five of its periods the backup goes on, as the primary would
// have read it; the primary back, it leads again after a second.
TEST(ImuFailover, ASilentPrimaryIsReplacedByTheBackupAsItWouldHaveRead) {
  Rig rig;
  ImuFailover f(rig.R_pb, rig.lever);
  run(rig, f, 0, 30'000, kAlways, kAsIs);
  const auto gap =
      run(rig, f, 30'000, 40'000, [](int ms) { return ms < 32'000 || ms >= 38'000; }, kAsIs);
  EXPECT_EQ(f.takeovers(), 1u);
  std::vector<ImuSample> from_backup;
  for (const auto& s : gap)
    if (s.stamp % (5 * kMs) == kMs) from_backup.push_back(s);  // the backup's stamps
  // 32.000 s to 38.000 s plus the second the primary needs to lead again, less the first 25 ms.
  EXPECT_NEAR(static_cast<double>(from_backup.size()), (6000.0 + 1000.0 - 25.0) / 5.0, 2.0);
  ASSERT_FALSE(from_backup.empty());
  EXPECT_LT(from_backup.front().stamp, 32'030 * kMs);
  for (const auto& s : from_backup) {
    const double t = 1e-9 * static_cast<double>(s.stamp);
    EXPECT_LT((s.gyro - Rig::gyro(t)).norm(), 8e-3) << t;
    EXPECT_LT((s.accel - Rig::accel(t)).norm(), 0.08) << t;
  }
  EXPECT_FALSE(f.on_backup());
  for (size_t k = 1; k < gap.size(); ++k) EXPECT_GT(gap[k].stamp, gap[k - 1].stamp);
}

// A frozen driver and an accelerometer at its full scale hand over to the backup too.
TEST(ImuFailover, AFrozenOrSaturatedPrimaryHandsOver) {
  Rig rig;
  ImuFailover f(rig.R_pb, rig.lever);
  run(rig, f, 0, 10'000, kAlways, kAsIs);
  ImuSample frozen;
  run(rig, f, 10'000, 12'000, kAlways, [&](int ms, ImuSample& p) {
    if (ms == 10'500) frozen = p;
    if (ms > 10'500 && ms < 11'000) {
      const Timestamp t = p.stamp;
      p = frozen;
      p.stamp = t;
    }
  });
  EXPECT_EQ(f.takeovers(), 1u);
  run(rig, f, 12'000, 13'500, kAlways, kAsIs);
  EXPECT_FALSE(f.on_backup());
  // Its x axis clipped at 2 g (a vibration of 25 m/s^2).
  const auto clip = [](int ms, ImuSample& p) {
    if (ms >= 14'000 && ms < 15'000)
      p.accel.x() = std::clamp(25.0 * std::sin(ms * 0.3), -19.6, 19.6);
  };
  run(rig, f, 13'500, 15'000, kAlways, clip);
  EXPECT_EQ(f.takeovers(), 2u);
  EXPECT_TRUE(f.on_backup());
  EXPECT_EQ(f.reason(), std::string("saturated"));
  run(rig, f, 15'000, 16'100, kAlways, clip);
  EXPECT_FALSE(f.on_backup());
  EXPECT_TRUE(f.reason().empty());
}

// Without a backup speaking, the primary's samples go whatever they are: the pipeline drops what
// it must.
TEST(ImuFailover, WithoutABackupThePrimaryGoesOn) {
  Rig rig;
  ImuFailover f(rig.R_pb, rig.lever);
  std::vector<ImuSample> out;
  for (int ms = 0; ms < 5'000; ms += 5) {
    ImuSample p = rig.primary(ms * kMs);
    if (ms > 3'000) p.gyro = Eigen::Vector3d::Constant(0.1), p.accel = Eigen::Vector3d(0, 0, 9.8);
    for (auto& s : f.primary(p)) out.push_back(s);
  }
  EXPECT_EQ(out.size(), 1000u);
  EXPECT_EQ(f.takeovers(), 0u);
  ImuHealth h;
  EXPECT_FALSE(h.sound());
  ImuSample nan;
  nan.accel = Eigen::Vector3d::Constant(std::nan(""));
  EXPECT_FALSE(h.add(nan));
  EXPECT_EQ(std::string(h.problem()), "not finite");
}

// The backup heard before the primary does not lead: the pipeline starts from the primary, and a
// primary not heard yet is not silent.
TEST(ImuFailover, ABackupHeardBeforeThePrimaryWaitsForIt) {
  Rig rig;
  ImuFailover f(rig.R_pb, rig.lever);
  const auto before = run(rig, f, 0, 500, [](int) { return false; }, kAsIs);
  EXPECT_TRUE(before.empty());
  EXPECT_FALSE(f.on_backup());
  const auto after = run(rig, f, 500, 2'000, kAlways, kAsIs);
  EXPECT_EQ(f.takeovers(), 0u);
  EXPECT_EQ(after.size(), 300u);
  for (const auto& s : after) EXPECT_EQ(s.stamp % (5 * kMs), 0);  // the primary's stamps
}

// The primary's TF is half a turn off (a Summit XL's, whose pipeline learns the mounting): the
// readings of both show it, and the backup's samples go in the axes the primary truly has.
TEST(ImuFailover, AWrongTfBetweenThemIsSeenInTheirReadings) {
  Rig rig;
  const Eigen::Matrix3d half = Eigen::AngleAxisd(M_PI, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  // By the TFs: the backup's right, the primary's half a turn off.
  ImuFailover f(half * rig.R_pb, half * rig.lever);
  run(rig, f, 0, 60'000, kAlways, kAsIs);
  EXPECT_NEAR(f.turned_from_tf_deg(), 180.0, 5.0);
  EXPECT_LT((f.accel_offset() - rig.R_pb * rig.bias_a).norm(), 0.05);
  const auto gap = run(rig, f, 60'000, 64'000, [](int) { return false; }, kAsIs);
  ASSERT_GT(gap.size(), 700u);
  for (const auto& s : gap) {
    const double t = 1e-9 * static_cast<double>(s.stamp);
    EXPECT_LT((s.gyro - Rig::gyro(t)).norm(), 0.02) << t;
    EXPECT_LT((s.accel - Rig::accel(t)).norm(), 0.12) << t;
  }
}

// A right TF is kept: their readings agree with it, and a robot standing says nothing of the
// heading between them.
TEST(ImuFailover, ARightTfIsKeptAndAStandingRobotSaysNothingOfTheHeading) {
  Rig rig;
  ImuFailover moving(rig.R_pb, rig.lever);
  run(rig, moving, 0, 60'000, kAlways, kAsIs);
  EXPECT_EQ(moving.turned_from_tf_deg(), 0.0);
  std::normal_distribution<double> n(0.0, 0.01);
  ImuFailover standing(Eigen::Matrix3d::Identity(), Eigen::Vector3d::Zero());
  for (int ms = 0; ms < 60'000; ms += 5) {
    ImuSample p, b;
    p.stamp = ms * kMs;
    b.stamp = (ms + 1) * kMs;
    p.accel = Eigen::Vector3d(n(rig.rng), n(rig.rng), 9.81 + n(rig.rng));
    b.accel = Eigen::Vector3d(0.1 + n(rig.rng), n(rig.rng), 9.81 + n(rig.rng));
    p.gyro = 0.1 * Eigen::Vector3d(n(rig.rng), n(rig.rng), n(rig.rng));
    b.gyro = 0.1 * Eigen::Vector3d(n(rig.rng), n(rig.rng), n(rig.rng));
    standing.primary(p);
    standing.backup(b);
  }
  EXPECT_EQ(standing.turned_from_tf_deg(), 0.0);
}

// Shaken by its wheels most of the time and standing now and then: the offsets are those of the
// standing windows, not of the last ten seconds' noise, which a ride would integrate twice.
TEST(ImuFailover, TheOffsetsAreNotTheLastSecondsNoise) {
  Rig rig;
  ImuFailover f(Eigen::Matrix3d::Identity(), Eigen::Vector3d::Zero());
  std::normal_distribution<double> n(0.0, 1.0);
  for (int ms = 0; ms < 120'000; ms += 10) {
    const double shake = ms % 40'000 < 10'000 ? 0.02 : 0.7;
    ImuSample p, b;
    p.stamp = ms * kMs;
    p.accel =
        Eigen::Vector3d(0, 0, 9.7) + shake * Eigen::Vector3d(n(rig.rng), n(rig.rng), n(rig.rng));
    f.primary(p);
    if (ms % 110 != 0) continue;  // the backup nine times a second, as a Summit's camera gave it
    b.stamp = (ms + 1) * kMs;
    b.accel =
        Eigen::Vector3d(0, 0, 9.79) + shake * Eigen::Vector3d(n(rig.rng), n(rig.rng), n(rig.rng));
    f.backup(b);
  }
  EXPECT_NEAR(f.accel_offset().z(), 0.09, 0.015);
  EXPECT_TRUE(f.backup_slow());  // too slow to measure a ride by
  EXPECT_NEAR(f.backup_rate(), 9.1, 0.2);
}

namespace {

/// Both IMUs level on one body at rest, their samples `n` (ms / 5) for `ms`; the primary's reach
/// the failover `late` samples after, in batches of `batch`, and the backup's clock is `ahead` off.
struct Streams {
  int late = 0, batch = 1;
  Timestamp ahead = 0;
  std::mt19937 rng{3};
  std::normal_distribution<double> noise{0.0, 0.01};
  std::vector<ImuSample> held;
  ImuSample at_rest(Timestamp stamp) {
    ImuSample m;
    m.stamp = stamp;
    m.accel = Eigen::Vector3d(noise(rng), noise(rng), 9.81 + noise(rng));
    m.gyro = 0.1 * Eigen::Vector3d(noise(rng), noise(rng), noise(rng));
    return m;
  }
  std::vector<ImuSample> run(ImuFailover& f, int from_ms, int to_ms) {
    std::vector<ImuSample> out;
    for (int ms = from_ms; ms < to_ms; ms += 5) {
      held.push_back(at_rest(ms * kMs));
      if (static_cast<int>(held.size()) >= late + batch)
        for (int k = 0; k < batch; ++k) {
          for (auto& s : f.primary(held.front())) out.push_back(s);
          held.erase(held.begin());
        }
      for (auto& s : f.backup(at_rest((ms + 1) * kMs + ahead))) out.push_back(s);
    }
    return out;
  }
};

ImuFailover level() { return {Eigen::Matrix3d::Identity(), Eigen::Vector3d::Zero()}; }

}  // namespace

// Both healthy, their clocks or their ways here tens of milliseconds apart, the primary's samples
// alone or in batches: the primary leads (ADR-0212). The backup used to take over once a second.
TEST(ImuFailover, TwoClocksOrTransportsApartAreNoSilence) {
  for (const auto& [late, batch, ahead] : {std::tuple{8, 1, Timestamp{0}},
                                           {0, 1, 40 * kMs},
                                           {0, 1, 300 * kMs},
                                           {0, 10, Timestamp{0}},
                                           {0, 1, -300 * kMs},
                                           {0, 1, 37'000 * kMs}}) {
    ImuFailover f = level();
    Streams s;
    s.late = late, s.batch = batch, s.ahead = ahead;
    const auto out = s.run(f, 0, 20'000);
    EXPECT_EQ(f.takeovers(), 0u) << late << " " << batch << " " << ahead;
    EXPECT_GE(out.size(), 3950u);
    for (const auto& m : out) ASSERT_EQ(m.stamp % (5 * kMs), 0);
    EXPECT_EQ(f.clocks_apart_s().has_value(), std::abs(ahead) >= 300 * kMs);
  }
}

// A backup whose clock is another does not take over: its stamps would be of another time.
TEST(ImuFailover, ABackupOnAnotherClockDoesNotTakeOver) {
  ImuFailover f = level();
  Streams s;
  s.ahead = 37'000 * kMs;
  s.run(f, 0, 5'000);
  for (int ms = 5'000; ms < 8'000; ms += 5)
    EXPECT_TRUE(f.backup(s.at_rest(ms * kMs + s.ahead)).empty());
  EXPECT_FALSE(f.on_backup());
}

// One corrupt stamp, far ahead, in either stream: only that sample is lost.
TEST(ImuFailover, OneStampOfTheFutureLosesOneSample) {
  for (const bool of_primary : {true, false}) {
    ImuFailover f = level();
    Streams s;
    s.run(f, 0, 5'000);
    const ImuSample corrupt = s.at_rest(1'000'000 * kMs);
    EXPECT_TRUE((of_primary ? f.primary(corrupt) : f.backup(corrupt)).empty());
    EXPECT_EQ(s.run(f, 5'000, 10'000).size(), 1000u);
    EXPECT_EQ(f.takeovers(), 0u);
  }
}

// The clock set back a minute: the samples go on with the new one.
TEST(ImuFailover, TheClockSetBackGoesOn) {
  ImuFailover f = level();
  Streams s;
  s.run(f, 100'000, 110'000);
  const auto out = s.run(f, 50'000, 60'000);
  EXPECT_GE(out.size(), 1998u);
  EXPECT_LE(out.front().stamp, 50'010 * kMs);
  EXPECT_EQ(f.takeovers(), 0u);
}

// Both shaken past their full scale: the backup is no better, and the primary's samples go as they
// came, the cut ones too, for the pipeline to know them (ADR-0187). Without them the rest of a
// vibration cut on one side has another mean.
TEST(ImuFailover, BothAtFullScaleGoAsOneImu) {
  ImuFailover f = level();
  Streams s;
  s.run(f, 0, 5'000);
  size_t cut = 0, given = 0;
  for (int ms = 5'000; ms < 15'000; ms += 5) {
    const double shake = 3.0 * std::sin(2 * M_PI * 30.0 * 1e-3 * ms);
    ImuSample p = s.at_rest(ms * kMs), b = s.at_rest((ms + 1) * kMs);
    for (auto* m : {&p, &b}) m->accel.z() = std::min(11.0, m->accel.z() + shake);
    for (const auto& m : f.primary(p)) ++given, cut += m.accel.z() >= 11.0;
    given += f.backup(b).size();
  }
  EXPECT_GE(given, 1990u);
  EXPECT_GT(cut, 300u);
}

// A frozen backup does not take over a primary that loses a few samples.
TEST(ImuFailover, AFrozenBackupDoesNotTakeOver) {
  ImuFailover f = level();
  Streams s;
  s.run(f, 0, 5'000);
  const ImuSample stuck = s.at_rest(0);
  Timestamp last = 5'000 * kMs, longest = 0;
  for (int ms = 5'000; ms < 9'000; ms += 5) {
    if (ms < 7'000 || ms >= 7'040)
      for (const auto& m : f.primary(s.at_rest(ms * kMs)))
        longest = std::max(longest, m.stamp - last), last = m.stamp;
    ImuSample b = stuck;
    b.stamp = (ms + 1) * kMs;
    f.backup(b);
  }
  EXPECT_EQ(f.takeovers(), 0u);
  EXPECT_LE(longest, 45 * kMs);
}

// The primary back for a moment and silent again: it leads only after a second healthy on end.
TEST(ImuFailover, APrimaryThatComesAndGoesDoesNotLead) {
  Rig rig;
  ImuFailover f(rig.R_pb, rig.lever);
  run(rig, f, 0, 10'000, kAlways, kAsIs);
  run(rig, f, 10'000, 20'000, [](int ms) { return ms % 2'000 >= 1'900; }, kAsIs);
  EXPECT_TRUE(f.on_backup());
  EXPECT_EQ(f.takeovers(), 1u);
}
