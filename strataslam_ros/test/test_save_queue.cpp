// The queue of the saves (ADR-0202): in order, off the caller's thread, all done at the end.
#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <thread>
#include <vector>

#include "../src/save_queue.hpp"

using strataslam_ros::SaveQueue;

TEST(SaveQueue, RunsInOrderWithoutHoldingTheCaller) {
  std::vector<int> done;
  std::atomic<bool> go{false};
  const auto caller = std::this_thread::get_id();
  std::thread::id ran;
  SaveQueue q;
  EXPECT_FALSE(q.busy());
  q.wait();  // nothing to wait for
  q.push([&] {
    ran = std::this_thread::get_id();
    while (!go) std::this_thread::sleep_for(std::chrono::milliseconds(1));
    done.push_back(1);
  });
  q.push([&] { done.push_back(2); });  // returns while the first still runs
  EXPECT_TRUE(q.busy());
  go = true;
  q.wait();
  EXPECT_FALSE(q.busy());
  EXPECT_EQ(done, (std::vector<int>{1, 2}));
  EXPECT_NE(ran, caller);
  q.push([&] { done.push_back(3); });
  q.wait();
  EXPECT_EQ(done.back(), 3);
}

TEST(SaveQueue, WhatWasQueuedIsDoneBeforeItGoes) {
  int done = 0;
  {
    SaveQueue q;
    for (int i = 0; i < 5; ++i)
      q.push([&] {
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
        ++done;
      });
  }
  EXPECT_EQ(done, 5);
}
