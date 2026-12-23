// The node's overload policy against a simulated queue (ADR-0199): frames at 10 Hz, processed one
// at a time by a machine with or without the time for them.
#include <gtest/gtest.h>

#include <algorithm>
#include <deque>
#include <functional>
#include <vector>

#include "../src/load_policy.hpp"

using strataslam_ros::LoadPolicy;

namespace {
struct Trial {
  std::vector<double> delay;  ///< s, of each frame processed, from its arrival to its end
  std::vector<double> gap;    ///< s, between the frames processed
  size_t dropped = 0;
  LoadPolicy policy;
};

/// `cost(t, overloaded)`: s, to process the frame that starts at `t`.
Trial run(double seconds, const std::function<double(double, bool)>& cost) {
  Trial r;
  std::deque<double> queue;
  double free_at = 0.0, last = -1.0;
  const auto process_until = [&](double t) {
    while (!queue.empty() && std::max(free_at, queue.front()) < t) {
      const double arrived = queue.front();
      queue.pop_front();
      const double start = std::max(free_at, arrived);
      free_at = start + cost(start, r.policy.overloaded());
      r.delay.push_back(free_at - arrived);
      if (last >= 0.0) r.gap.push_back(arrived - last);
      last = arrived;
    }
  };
  for (int i = 0; i * 0.1 < seconds; ++i) {
    const double t = i * 0.1;
    process_until(t);
    if (r.policy.frame(t, queue.empty() ? 0.0 : t - queue.front())) {
      const size_t gone = LoadPolicy::thin(queue, [](double) { return true; }).first;
      r.policy.dropped(gone);
      r.dropped += gone;
    }
    queue.push_back(t);
  }
  process_until(1e9);
  return r;
}

double percentile(std::vector<double> v, double p) {
  std::sort(v.begin(), v.end());
  return v[static_cast<size_t>(p * static_cast<double>(v.size() - 1))];
}
}  // namespace

TEST(LoadPolicy, AMachineWithTimeForThemDropsNothing) {
  // Nor when one frame in fifty takes 0.4 s (a loop closure, a save).
  int n = 0;
  const Trial r = run(300.0, [&](double, bool) { return ++n % 50 == 0 ? 0.4 : 0.01; });
  EXPECT_EQ(r.dropped, 0u);
  EXPECT_EQ(r.policy.episodes(), 0u);
}

TEST(LoadPolicy, ASlowMachineKeepsItsPoseOnTime) {
  // 0.25 s a frame, whatever is shed: 2.5 times what there is time for.
  const Trial r = run(300.0, [](double, bool) { return 0.25; });
  EXPECT_TRUE(r.policy.overloaded());
  EXPECT_EQ(r.policy.episodes(), 1u);
  EXPECT_LT(percentile(r.delay, 0.5), 0.45);
  EXPECT_LT(percentile(r.delay, 0.99), 0.7);
  // And the frames it processes are spread: no gap as long as what waited when it began (0.75 s).
  EXPECT_LE(*std::max_element(r.gap.begin(), r.gap.end()), 0.6 + 1e-6);
}

TEST(LoadPolicy, AnOverloadEndsWithItsCause) {
  // Another program takes the machine for ten seconds.
  const Trial r = run(60.0, [](double t, bool) { return t > 20.0 && t < 30.0 ? 0.3 : 0.01; });
  EXPECT_EQ(r.policy.episodes(), 1u);
  EXPECT_FALSE(r.policy.overloaded());
}

TEST(LoadPolicy, WhatDoesNotFitIsTriedLessAndLess) {
  // The loop search is what does not fit: without it the machine keeps up, with it it never does.
  const Trial r = run(600.0, [](double, bool overloaded) { return overloaded ? 0.05 : 0.3; });
  EXPECT_GE(r.policy.episodes(), 5u);
  EXPECT_LE(r.policy.episodes(), 15u);
  EXPECT_LT(percentile(r.delay, 0.95), 0.3);
}

// The frames of several sensors wait in one queue (a LiDAR and its two extras): each is thinned on
// its own. Counted together, every other frame of three streams could be always the same ones'.
TEST(LoadPolicy, EachSensorIsThinnedOnItsOwn) {
  std::deque<int> queue;
  for (int i = 0; i < 12; ++i) queue.push_back(i);  // sensor i % 3, sweep i / 3
  const auto [gone, place] = LoadPolicy::thin(queue, [](int f) { return f % 3 == 1; });
  EXPECT_EQ(gone, 2u);
  EXPECT_EQ(place, 6u);  // 7 went, after 0, 2, 3, 4, 5 and 6
  EXPECT_EQ(queue, (std::deque<int>{0, 2, 3, 4, 5, 6, 8, 9, 10, 11}));
  std::deque<int> one{4};
  EXPECT_EQ(LoadPolicy::thin(one, [](int) { return false; }).first, 0u);
  EXPECT_EQ(one.size(), 1u);
}
