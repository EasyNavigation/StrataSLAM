// A LiDAR scan held until the IMU covers its sweep, so that the gyroscope deskews it (ADR-0188).
// A driver publishes a scan once its sweep is over, after the IMU samples taken during it; a bag
// converted from another format (NTU VIRAL, KITTI, Elevator-VIGS) records each scan at its stamp,
// the sweep's start, before them, and the sweep was deskewed at the velocity of the scans before.
// Only the gyroscope's preview of the sweep reaches the system early: what came after a held scan
// (the IMU's samples, the barometer's, the odometry's) is held behind it and goes in the order it
// came, so that the system takes the data as recorded.
#pragma once

#include <cstdint>
#include <deque>
#include <functional>
#include <optional>
#include <utility>

namespace strataslam_ros {

class SweepHold {
 public:
  /// A scan stamped `stamp` (ns, its sweep's start), processed by `process` once the IMU has a
  /// sample a sweep after it (the time between scans; a tenth of a second before the second scan).
  /// Not held while the IMU has been quiet a second, and never more than two scans behind.
  void push(int64_t stamp, std::function<void()> process) {
    if (last_stamp_ && stamp > *last_stamp_ && stamp - *last_stamp_ <= kMaxSweep)
      sweep_ = stamp - *last_stamp_;
    last_stamp_ = stamp;
    held_.push_back({stamp, true, std::move(process)});
    ++scans_;
    const bool quiet = !last_imu_ || *last_imu_ + kQuiet < stamp;
    release([&](int64_t s) { return quiet || scans_ > kMaxHeld || covered(s); });
  }

  /// Anything else (an IMU sample, a barometer's): now, or after the scans held before it.
  void later(std::function<void()> process) {
    if (held_.empty()) return process();
    held_.push_back({0, false, std::move(process)});
  }

  /// An IMU sample stamped `stamp` (ns): the scans whose sweep it covers go.
  void imu(int64_t stamp) {
    // Far behind the last one: the clock went back, or that one was wrong.
    if (!last_imu_ || stamp > *last_imu_ || *last_imu_ - stamp > kQuiet) last_imu_ = stamp;
    release([&](int64_t s) { return covered(s); });
  }

  /// Every scan held goes (the end of a bag, the node stopping).
  void flush() {
    release([](int64_t) { return true; });
  }

 private:
  static constexpr int64_t kMaxSweep = 500'000'000;  // ns: a 2 Hz scanner's
  static constexpr int64_t kQuiet = 1'000'000'000;   // ns
  static constexpr size_t kMaxHeld = 2;

  bool covered(int64_t stamp) const { return last_imu_ && *last_imu_ >= stamp + sweep_; }

  struct Item {
    int64_t stamp;
    bool scan;
    std::function<void()> process;
  };

  template <class Ready>
  void release(Ready ready) {
    while (!held_.empty() && (!held_.front().scan || ready(held_.front().stamp))) {
      Item item = std::move(held_.front());
      held_.pop_front();
      if (item.scan) --scans_;
      item.process();
    }
  }

  std::deque<Item> held_;
  size_t scans_ = 0;
  std::optional<int64_t> last_stamp_, last_imu_;
  int64_t sweep_ = 100'000'000;  // ns
};

}  // namespace strataslam_ros
