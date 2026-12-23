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

// A map's grids go after every save, so that a save asked for meanwhile does not wait for them; and
// once the node waits for the saves to write its last map, none starts until it has gone.
TEST(SaveQueue, WhatCanWaitGoesAfterTheSaves) {
  std::vector<int> done;
  std::atomic<bool> go{false};
  {
    SaveQueue q;
    q.push([&] {
      while (!go) std::this_thread::sleep_for(std::chrono::milliseconds(1));
      done.push_back(1);
    });
    q.push_after([&] { done.push_back(10); });
    q.push([&] { done.push_back(2); });
    go = true;
    while (q.busy()) std::this_thread::sleep_for(std::chrono::milliseconds(1));
    EXPECT_EQ(done, (std::vector<int>{1, 2, 10}));

    q.wait();
    q.push_after([&] { done.push_back(11); });
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    EXPECT_EQ(done.size(), 3u);  // the caller writes meanwhile
    EXPECT_TRUE(q.busy());
  }
  EXPECT_EQ(done, (std::vector<int>{1, 2, 10, 11}));  // done before the queue goes
}
