// The saves of a run, one after the other in a thread of their own, so that the processing never
// waits for one (ADR-0202). Before, `~/save_map` made and wrote the map in the executor, and an
// autosave made it there: 0.8 s with 3000 keyframes, and the pose late by as much.
#pragma once

#ifdef __GLIBC__
#include <malloc.h>
#endif

#include <condition_variable>
#include <deque>
#include <functional>
#include <mutex>
#include <thread>
#include <utility>

namespace strataslam_ros {

class SaveQueue {
 public:
  SaveQueue() = default;
  SaveQueue(const SaveQueue&) = delete;
  SaveQueue& operator=(const SaveQueue&) = delete;
  /// What was queued is done first.
  ~SaveQueue() {
    {
      const std::lock_guard<std::mutex> lock(mutex_);
      stop_ = true;
    }
    wake_.notify_all();
    if (thread_.joinable()) thread_.join();
  }

  /// `task` after the ones queued before it. It must not throw.
  void push(std::function<void()> task) {
    const std::lock_guard<std::mutex> lock(mutex_);
    tasks_.push_back(std::move(task));
    ++pending_;
    if (!thread_.joinable()) thread_ = std::thread([this] { run(); });
    wake_.notify_all();
  }
  /// `task` once no pushed one waits, in the order given: what can wait for the saves (a map's
  /// grids), so that a save does not wait for it. It must not throw.
  void push_after(std::function<void()> task) {
    const std::lock_guard<std::mutex> lock(mutex_);
    after_.push_back(std::move(task));
    ++pending_;
    if (!thread_.joinable()) thread_ = std::thread([this] { run(); });
    wake_.notify_all();
  }
  /// Whether a task waits or runs.
  bool busy() const {
    const std::lock_guard<std::mutex> lock(mutex_);
    return pending_ > 0;
  }
  /// Until every pushed one is done and none runs. Those that come after wait from here on, until
  /// the queue ends: the caller may write what they write.
  void wait() {
    std::unique_lock<std::mutex> lock(mutex_);
    hold_ = true;
    idle_.wait(lock, [this] { return tasks_.empty() && !running_; });
  }

 private:
  void run() {
    std::unique_lock<std::mutex> lock(mutex_);
    while (true) {
      wake_.wait(lock, [this] { return stop_ || !tasks_.empty() || (!hold_ && !after_.empty()); });
      if (tasks_.empty() && after_.empty()) return;
      {
        auto& from = tasks_.empty() ? after_ : tasks_;
        const std::function<void()> task = std::move(from.front());
        from.pop_front();
        running_ = true;
        lock.unlock();
        task();
      }  // and what it held is freed here, not by the thread that waits
#ifdef __GLIBC__
      // The copy of the map a save works on goes back to the system: kept by the allocator, the
      // process stayed at its largest (audit PERF-05).
      malloc_trim(0);
#endif
      lock.lock();
      running_ = false;
      --pending_;
      idle_.notify_all();
    }
  }

  mutable std::mutex mutex_;
  std::condition_variable wake_, idle_;
  std::deque<std::function<void()>> tasks_, after_;
  size_t pending_ = 0;
  bool stop_ = false, hold_ = false, running_ = false;
  std::thread thread_;
};

}  // namespace strataslam_ros
