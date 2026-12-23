// What the node does when the frames (scans, images) come faster than it processes them (ADR-0199).
// Before, up to 100 scans waited and the oldest was dropped: every pose came 10 s late for as long
// as it lasted (re-audit PERF-01). Now a frame that has waited `kMaxWaitS` starts an overload: the
// frames waiting are thinned, down to the newest, and the SLAM sheds its loop search until it keeps
// up again. A pause shorter than that (a save, a loop closure) loses nothing.
#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <utility>

namespace strataslam_ros {

class LoadPolicy {
 public:
  static constexpr double kMaxWaitS = 0.5;   ///< a frame waits this long before an overload starts
  static constexpr double kHoldS = 5.0;      ///< an overload lasts at least this
  static constexpr double kMaxHoldS = 60.0;  ///< and this when it comes back again and again
  static constexpr double kMaxDropped = 0.05;  ///< of the frames, in a hold, when it is over

  /// A frame arrived at `now_s` (a steady clock) while the oldest one waiting had waited
  /// `oldest_wait_s` (0: none waiting). Whether the node is overloaded from here on.
  bool frame(double now_s, double oldest_wait_s) {
    if (!overloaded_ && oldest_wait_s > kMaxWaitS) {
      // Back soon after the last one: what it sheds does not fit, tried less often.
      hold_s_ = episodes_ > 0 && now_s - ended_s_ < kMaxHoldS ? std::min(2.0 * hold_s_, kMaxHoldS)
                                                              : kHoldS;
      overloaded_ = true;
      ++episodes_;
      start_window(now_s);
    }
    if (overloaded_) {
      if (now_s - window_s_ >= hold_s_) {
        if (static_cast<double>(dropped_) <= kMaxDropped * static_cast<double>(frames_)) {
          overloaded_ = false;
          ended_s_ = now_s;
        } else {
          start_window(now_s);
        }
      }
      ++frames_;
    }
    return overloaded_;
  }

  /// Frames the node dropped.
  void dropped(size_t n) { dropped_ += n; }

  /// Of the frames of one sensor waiting in `queue` (those `of_it`), a new one having come, every
  /// other one goes, the oldest first: dropped in a row, they would leave the tracking a gap as
  /// long as the wait. How many went, and where in the queue left the last of them was.
  template <class Queue, class OfIt>
  static std::pair<size_t, size_t> thin(Queue& queue, const OfIt& of_it) {
    size_t index = 0, gone = 0, place = 0;
    for (auto it = queue.begin(); it != queue.end();) {
      if (of_it(*it) && index++ % 2 == 0) {
        place = static_cast<size_t>(it - queue.begin());
        it = queue.erase(it);
        ++gone;
      } else {
        ++it;
      }
    }
    return {gone, place};
  }

  bool overloaded() const { return overloaded_; }
  uint64_t episodes() const { return episodes_; }

 private:
  void start_window(double now_s) {
    window_s_ = now_s;
    frames_ = dropped_ = 0;
  }
  bool overloaded_ = false;
  double hold_s_ = kHoldS, window_s_ = 0.0, ended_s_ = 0.0;
  size_t frames_ = 0, dropped_ = 0;  ///< since the window began
  uint64_t episodes_ = 0;
};

}  // namespace strataslam_ros
