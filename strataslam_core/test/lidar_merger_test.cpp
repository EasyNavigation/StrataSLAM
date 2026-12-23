// More LiDARs merged into the primary's sweeps (ADR-0195).
#include "strataslam/sensors/lidar_merger.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <vector>

using namespace strataslam;

namespace {

constexpr Timestamp kMs = 1'000'000;

/// A sweep of `n` points from `start` (ns) over `span_ms`, each point's x its own time in ms, so
/// that a merged scan says where each point came from and when.
LidarScan sweep(Timestamp start, int n, double span_ms, float tag, bool timed = true) {
  LidarScan s;
  s.stamp = start;
  for (int k = 0; k < n; ++k) {
    const double off_ms = n > 1 ? span_ms * k / (n - 1) : 0.0;
    s.points.emplace_back(static_cast<float>(1e-6 * start + off_ms), tag, 0.0f);
    if (timed) s.time_offsets_s.push_back(static_cast<float>(1e-3 * off_ms));
    s.intensities.push_back(tag);
  }
  return s;
}

/// Every point of `s` at its own time: its x (ms) back from the stamp and offset.
void expect_times_kept(const LidarScan& s) {
  ASSERT_EQ(s.time_offsets_s.size(), s.points.size());
  for (size_t k = 0; k < s.points.size(); ++k)
    EXPECT_NEAR(1e-6 * s.stamp + 1e3 * s.time_offsets_s[k], s.points[k].x(), 1e-2) << k;
}

size_t count_tag(const LidarScan& s, float tag) {
  return static_cast<size_t>(std::count_if(s.points.begin(), s.points.end(),
                                           [tag](const auto& p) { return p.y() == tag; }));
}

}  // namespace

// Without extras speaking the primary's sweep goes as it came.
TEST(LidarMerger, APrimaryAloneGoesAsItCame) {
  LidarMerger m(1);
  const auto out = m.primary(sweep(1000 * kMs, 10, 90.0, 1.0f));
  ASSERT_EQ(out.size(), 1u);
  EXPECT_EQ(out[0].stamp, 1000 * kMs);
  EXPECT_EQ(out[0].points.size(), 10u);
  EXPECT_FALSE(m.primary_silent());
}

// An extra sweep that started before the primary's: the scan starts with it, every point keeps its
// time, and what came after the primary's end waits for the next scan.
TEST(LidarMerger, AnExtraSweepJoinsAtItsOwnTimes) {
  LidarMerger m(1);
  // Both run at 10 Hz, the extra 30 ms ahead.
  EXPECT_TRUE(m.extra(0, sweep(970 * kMs, 10, 90.0, 2.0f)).empty());
  auto out = m.primary(sweep(1000 * kMs, 10, 90.0, 1.0f));
  ASSERT_TRUE(out.empty());  // waits: the extra has not reached 1090 ms yet
  out = m.extra(0, sweep(1070 * kMs, 10, 90.0, 2.0f));
  ASSERT_EQ(out.size(), 1u);
  const LidarScan& s = out[0];
  EXPECT_EQ(s.stamp, 970 * kMs);
  expect_times_kept(s);
  EXPECT_EQ(count_tag(s, 1.0f), 10u);
  // 970..1060 (10 points) and 1070..1090 (3 points, every 10 ms) of the extra.
  EXPECT_EQ(count_tag(s, 2.0f), 13u);
  EXPECT_EQ(s.intensities.size(), s.points.size());
  // The next scan takes the rest, none twice.
  out = m.primary(sweep(1100 * kMs, 10, 90.0, 1.0f));
  ASSERT_TRUE(out.empty());
  out = m.extra(0, sweep(1170 * kMs, 10, 90.0, 2.0f));
  ASSERT_EQ(out.size(), 1u);
  EXPECT_NEAR(out[0].stamp, 1100 * kMs, 1000);  // ns: a float offset rounds
  expect_times_kept(out[0]);
  EXPECT_GT(*std::min_element(out[0].time_offsets_s.begin(), out[0].time_offsets_s.end()), -1e-6);
  EXPECT_EQ(count_tag(out[0], 2.0f), 7u + 3u);
  EXPECT_EQ(m.late_points(), 0u);
}

// An extra that falls behind is waited for a sweep at most: the next primary sweep sends the one
// held; its points that come later than the scan they belonged to are dropped, not put in the past.
TEST(LidarMerger, ALaggingExtraIsNotWaitedForMoreThanASweep) {
  LidarMerger m(1);
  m.extra(0, sweep(900 * kMs, 10, 90.0, 2.0f));
  EXPECT_TRUE(m.primary(sweep(1000 * kMs, 10, 90.0, 1.0f)).empty());
  const auto out = m.primary(sweep(1100 * kMs, 10, 90.0, 1.0f));
  ASSERT_EQ(out.size(), 1u);
  EXPECT_EQ(out[0].stamp, 900 * kMs);
  EXPECT_EQ(count_tag(out[0], 2.0f), 10u);
  // The extra's sweep of 1000-1090 comes now: after the scan it belonged to.
  m.extra(0, sweep(1000 * kMs, 10, 90.0, 2.0f));
  EXPECT_EQ(m.late_points(), 10u);
}

// An extra quiet for a second is not waited for.
TEST(LidarMerger, AQuietExtraIsNotWaitedFor) {
  LidarMerger m(2);
  m.extra(0, sweep(1000 * kMs, 10, 90.0, 2.0f));
  m.extra(1, sweep(1000 * kMs, 10, 90.0, 3.0f));
  ASSERT_EQ(m.primary(sweep(1000 * kMs, 10, 90.0, 1.0f)).size(), 1u);
  // Extra 1 stops; extra 0 goes on.
  for (int k = 1; k <= 15; ++k) {
    const Timestamp t = (1000 + 100 * k) * kMs;
    m.extra(0, sweep(t, 10, 90.0, 2.0f));
    const auto out = m.primary(sweep(t, 10, 90.0, 1.0f));
    if (k > 11) {
      ASSERT_EQ(out.size(), 1u) << k;  // extra 1 quiet over a second: not waited for
      EXPECT_EQ(count_tag(out[0], 3.0f), 0u);
    }
  }
}

// The primary silent: the extras lead, each sweep of the first one speaking a scan, with the
// others' points; the primary back, it leads again.
TEST(LidarMerger, ExtrasLeadWhileThePrimaryIsSilent) {
  LidarMerger m(2);
  std::vector<LidarScan> scans;
  const auto take = [&](std::vector<LidarScan> v) {
    for (auto& s : v) scans.push_back(std::move(s));
  };
  for (int k = 0; k < 5; ++k) {
    const Timestamp t = (1000 + 100 * k) * kMs;
    take(m.extra(0, sweep(t, 10, 90.0, 2.0f)));
    take(m.extra(1, sweep(t + 50 * kMs, 10, 90.0, 3.0f)));
    take(m.primary(sweep(t, 10, 90.0, 1.0f)));
  }
  take(m.extra(0, sweep(1500 * kMs, 10, 90.0, 2.0f)));
  take(m.extra(1, sweep(1550 * kMs, 10, 90.0, 3.0f)));
  EXPECT_EQ(scans.size(), 5u);
  EXPECT_FALSE(m.primary_silent());
  // The primary stops after 1490 ms: the extras lead from 0.3 s on.
  for (int k = 6; k < 12; ++k) {
    const Timestamp t = (1000 + 100 * k) * kMs;
    take(m.extra(0, sweep(t, 10, 90.0, 2.0f)));
    take(m.extra(1, sweep(t + 50 * kMs, 10, 90.0, 3.0f)));
  }
  EXPECT_TRUE(m.primary_silent());
  ASSERT_GE(scans.size(), 8u);
  for (size_t k = 1; k < scans.size(); ++k) {
    EXPECT_GT(scans[k].stamp, scans[k - 1].stamp) << k;
    expect_times_kept(scans[k]);
  }
  const LidarScan& led = scans.back();
  EXPECT_EQ(count_tag(led, 1.0f), 0u);
  EXPECT_GT(count_tag(led, 2.0f), 0u);
  EXPECT_GT(count_tag(led, 3.0f), 0u);
  // Back: the primary leads.
  const size_t before = scans.size();
  take(m.primary(sweep(2200 * kMs, 10, 90.0, 1.0f)));
  take(m.extra(0, sweep(2200 * kMs, 10, 90.0, 2.0f)));
  take(m.extra(1, sweep(2250 * kMs, 10, 90.0, 3.0f)));
  EXPECT_FALSE(m.primary_silent());
  ASSERT_EQ(scans.size(), before + 1);
  EXPECT_EQ(count_tag(scans.back(), 1.0f), 10u);
  EXPECT_GT(scans.back().stamp, scans[before - 1].stamp);
  // Nothing is lost at the end of a bag.
  take(m.primary(sweep(2300 * kMs, 10, 90.0, 1.0f)));
  const auto rest = m.flush();
  ASSERT_EQ(rest.size(), 1u);
  EXPECT_EQ(count_tag(rest[0], 1.0f), 10u);
}

// Extras before the first primary sweep, and sweeps without per-point times or intensities.
TEST(LidarMerger, OldPointsAndUntimedSweeps) {
  LidarMerger m(1);
  m.extra(0, sweep(9'400 * kMs, 10, 90.0, 2.0f));  // more than a scan spans before
  LidarScan untimed = sweep(10'000 * kMs, 10, 0.0, 2.0f, false);
  untimed.intensities.clear();
  m.extra(0, untimed);
  LidarScan p = sweep(10'000 * kMs, 10, 90.0, 1.0f);
  m.extra(0, sweep(10'100 * kMs, 10, 90.0, 2.0f));
  const auto out = m.primary(p);
  ASSERT_EQ(out.size(), 1u);
  EXPECT_EQ(m.late_points(), 10u);  // the old sweep
  EXPECT_EQ(out[0].stamp, 10'000 * kMs);
  EXPECT_EQ(count_tag(out[0], 2.0f), 10u);
  EXPECT_TRUE(out[0].intensities.empty());  // not every point has one
  expect_times_kept(out[0]);
  // An untimed primary: the merged scan is too.
  LidarMerger u(1);
  u.extra(0, sweep(20'000 * kMs, 10, 90.0, 2.0f));
  const auto v = u.primary(sweep(20'000 * kMs, 10, 90.0, 1.0f, false));
  ASSERT_EQ(v.size(), 1u);
  EXPECT_TRUE(v[0].time_offsets_s.empty());
  EXPECT_EQ(v[0].points.size(), 11u);  // the extra's first point, at the primary's stamp
  EXPECT_EQ(sweep_end(v[0]), 20'000 * kMs);
  EXPECT_TRUE(u.extra(7, sweep(20'100 * kMs, 3, 9.0, 2.0f)).empty());  // no such extra
}

// A primary sweep that comes after the extras led past it is dropped: no scan goes back in time.
TEST(LidarMerger, APrimarySweepOvertakenIsDropped) {
  LidarMerger m(1);
  m.extra(0, sweep(1000 * kMs, 10, 90.0, 2.0f));
  ASSERT_EQ(m.primary(sweep(1000 * kMs, 10, 90.0, 1.0f)).size(), 1u);
  size_t led = 0;
  for (int k = 1; k <= 6; ++k)
    led += m.extra(0, sweep((1000 + 100 * k) * kMs, 10, 90.0, 2.0f)).size();
  EXPECT_TRUE(m.primary_silent());
  EXPECT_GE(led, 2u);
  EXPECT_TRUE(m.primary(sweep(1300 * kMs, 10, 90.0, 1.0f)).empty());
  EXPECT_EQ(m.overtaken(), 1u);
}

// The primary silent and an extra covered (a cloud with no points): no scan of nothing, and the
// primary leads again when it is back (audit NUC-02).
TEST(LidarMerger, ACoveredExtraMakesNoScanOfNothing) {
  LidarMerger m(1);
  for (int k = 0; k < 10; ++k) {
    m.primary(sweep((1000 + 100 * k) * kMs, 10, 90.0, 1.0f));
    m.extra(0, sweep((1000 + 100 * k) * kMs, 10, 90.0, 2.0f));
  }
  LidarScan empty;
  for (int k = 10; k < 30; ++k) {
    empty.stamp = (1000 + 100 * k) * kMs;
    for (const auto& s : m.extra(0, empty)) EXPECT_FALSE(s.points.empty());
  }
  size_t scans = 0;
  for (int k = 31; k < 50; ++k) {
    scans += m.primary(sweep((1000 + 100 * k) * kMs, 10, 90.0, 1.0f)).size();
    empty.stamp = (1000 + 100 * k) * kMs;
    m.extra(0, empty);
  }
  EXPECT_GE(scans, 17u);
  EXPECT_EQ(m.overtaken(), 0u);
}

// One sweep stamped far ahead, of the primary's or of an extra's, or an extra on another clock
// (TAI, 37 s ahead; or half a second): the primary goes on leading (audit NUC-03, NODO-06).
TEST(LidarMerger, AnotherClockDoesNotSilenceThePrimary) {
  struct Case {
    bool jump_primary, jump_extra;
    Timestamp ahead;
  };
  for (const Case& c :
       {Case{true, false, 0}, Case{false, true, 0}, Case{false, false, 37'000 * kMs},
        Case{false, false, 500 * kMs}, Case{false, false, -37'000 * kMs}}) {
    LidarMerger m(1);
    size_t scans = 0, primaries = 0;
    for (int k = 0; k < 100; ++k) {
      const Timestamp t = (100'000 + 100 * k) * kMs;
      if (k == 50 && c.jump_primary) m.primary(sweep(t + 1'000'000 * kMs, 10, 90.0, 1.0f));
      if (k == 50 && c.jump_extra) m.extra(0, sweep(t + 1'000'000 * kMs, 10, 90.0, 2.0f));
      for (int side = 0; side < 2; ++side)
        for (const auto& s : side == 0 ? m.primary(sweep(t, 10, 90.0, 1.0f))
                                       : m.extra(0, sweep(t + c.ahead, 10, 90.0, 2.0f))) {
          ++scans;
          primaries += count_tag(s, 1.0f) == 10u;
          EXPECT_LT(s.stamp, 200'000 * kMs);
        }
    }
    EXPECT_GE(primaries, 98u) << c.ahead;
    EXPECT_EQ(scans, primaries);
    EXPECT_EQ(m.overtaken(), 0u);
    EXPECT_FALSE(m.primary_silent());
    EXPECT_EQ(m.clock_apart(0).has_value(), c.ahead != 0);
  }
}

// An extra on another clock never leads: with the primary silent there is no scan.
TEST(LidarMerger, AnExtraOnAnotherClockDoesNotLead) {
  LidarMerger m(1);
  for (int k = 0; k < 10; ++k) {
    m.primary(sweep((1000 + 100 * k) * kMs, 10, 90.0, 1.0f));
    m.extra(0, sweep((38'000 + 100 * k) * kMs, 10, 90.0, 2.0f));
  }
  for (int k = 10; k < 30; ++k)
    EXPECT_TRUE(m.extra(0, sweep((38'000 + 100 * k) * kMs, 10, 90.0, 2.0f)).empty());
  EXPECT_TRUE(m.primary_silent());
}

// The clock set back a minute: the scans go on with the new one (audit NODO-02), the extras' too,
// also while they lead.
TEST(LidarMerger, TheClockSetBackGoesOn) {
  for (const bool primary_on : {true, false}) {
    LidarMerger m(1);
    size_t scans = 0;
    for (int k = 0; k < 120; ++k) {
      const Timestamp t = ((k < 60 ? 100'000 : 40'000) + 100 * k) * kMs;
      size_t now = 0;
      if (primary_on || k < 20) now += m.primary(sweep(t, 10, 90.0, 1.0f)).size();
      now += m.extra(0, sweep(t, 10, 90.0, 2.0f)).size();
      if (k >= 60) scans += now;
    }
    EXPECT_GE(scans, primary_on ? 58u : 50u);
  }
}
