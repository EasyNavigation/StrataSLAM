#pragma once

#include <algorithm>
#include <array>
#include <deque>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include "strataslam/sensors/measurements.hpp"
#include "strataslam/sensors/stamp_watch.hpp"

namespace strataslam {

/// Watches one IMU's stream for what makes it unusable: silence, a frozen driver (ADR-0186) and an
/// accelerometer at its full scale (ADR-0187), with the same rules the pipeline applies.
class ImuHealth {
 public:
  /// Feeds a sample; true if it is usable (not a frozen repeat, its force not at full scale).
  bool add(const ImuSample& m);
  /// The period followed from the stamps, s (0 before two samples).
  double period_s() const { return period_s_; }
  std::optional<Timestamp> last_stamp() const { return last_stamp_; }
  /// s without a sample that is a silence: five periods, at least 20 ms.
  double silence_s() const { return std::max(5.0 * period_s_, 0.02); }
  /// Its samples have all been usable for `kSound`: it can stand in for the other.
  bool sound() const {
    return last_stamp_ && usable_since_ && *last_stamp_ - *usable_since_ >= kSound;
  }
  /// Its clock went back: its last stamp no longer holds.
  void clock_back();
  static constexpr Timestamp kSound = 1'000'000'000;  // ns
  /// Why the last sample was not usable ("frozen", "saturated", "not finite"); empty if it was.
  const char* problem() const { return problem_; }

 private:
  std::optional<ImuSample> last_raw_;
  std::optional<Timestamp> last_stamp_, usable_since_;
  double period_s_ = 0.0;
  int repeats_ = 0, seen_ = 0;
  bool noise_free_ = false;
  std::array<double, 3> sat_max_{0.0, 0.0, 0.0};
  std::array<std::deque<Timestamp>, 3> sat_hits_;
  std::array<std::optional<double>, 3> sat_clip_;
  const char* problem_ = "";
};

/// A backup IMU (`sensors.imu.backup_topic`, ADR-0196): while the primary is silent, frozen or at
/// its accelerometer's full scale, and the backup is sound, the backup's samples go in its place,
/// as the primary would have measured them: turned into its frame, the centripetal force of the
/// lever between them added, and the offsets between the two (their biases), learned while both
/// were healthy, taken out. The rotation between them is the TF's unless their readings show
/// another: the pipeline learns the primary's mounting when its TF is wrong, and the backup must
/// read as the primary does, not as its TF says. The pipeline keeps one IMU, with its mounting and
/// its biases. The primary leads again once it has been healthy for `kBackAfter`, or as soon as the
/// backup is no better: what neither measures well goes as it came, for the pipeline to judge as
/// with one IMU. Each one's silence is measured by the other's samples with none of its own between
/// them, not by the difference between their stamps: their clocks and their ways here may differ
/// (ADR-0212).
class ImuFailover {
 public:
  /// `R_primary_backup`: the backup's axes in the primary's frame, by the TF; `lever`: the
  /// primary's origin from the backup's, in the primary's frame (m), by the TF.
  ImuFailover(const Eigen::Matrix3d& R_primary_backup, const Eigen::Vector3d& lever);

  /// A sample of the primary (its frame). Returns the samples to use, in order.
  std::vector<ImuSample> primary(const ImuSample& m);
  /// A sample of the backup (its frame). Returns the samples to use, in order.
  std::vector<ImuSample> backup(const ImuSample& m);

  bool on_backup() const { return on_backup_; }
  /// Why the backup leads ("silent", "frozen", "saturated"), empty while the primary does.
  const std::string& reason() const { return reason_; }
  /// The learned offsets, backup minus primary in the primary's frame (gyro rad/s, accel m/s^2),
  /// and whether any has been learned.
  const Eigen::Vector3d& gyro_offset() const { return gyro_offset_; }
  const Eigen::Vector3d& accel_offset() const { return accel_offset_; }
  bool offsets_learned() const { return windows_ > 0; }
  /// deg between the rotation their readings show and the TF's, when the first is used; 0 with the
  /// TF's.
  double turned_from_tf_deg() const { return turned_deg_; }
  /// The backup too slow to measure a ride by (under kRideRate): its samples alias the wheels'
  /// shaking, and a bump read as a ride's push (a Summit XL's camera IMU recorded at 8.7 Hz: a ride
  /// of 7.8 m measured as 25.6).
  bool backup_slow() const { return backup_health_.period_s() > 1.0 / kRideRate; }
  double backup_rate() const {
    return backup_health_.period_s() > 0.0 ? 1.0 / backup_health_.period_s() : 0.0;
  }
  /// s from the primary's clock to the backup's (ahead positive) when they are not the same one,
  /// more than `kClocksApart` between their samples as they come: the backup does not take over,
  /// its samples would go with stamps of another time.
  std::optional<double> clocks_apart_s() const;
  /// Times the backup has taken over.
  size_t takeovers() const { return takeovers_; }

  static constexpr Timestamp kBackAfter = 1'000'000'000;  // ns
  static constexpr Timestamp kClocksApart = 200'000'000;  // ns
  static constexpr Timestamp kWindow = 500'000'000;       // ns: the offsets' averaging window
  static constexpr double kRideRate = 50.0;               // Hz
  static constexpr double kOffsetMemory = 300.0;          // s: a bias drifts over minutes

 private:
  /// The backup's sample, in its own axes, as it would read at the primary's place.
  ImuSample at_primary(const ImuSample& m) const;
  /// The rotation and the offsets from the windows so far.
  void solve();
  void learn(const ImuSample& m, bool primary_side, bool usable);
  std::vector<ImuSample> emit(ImuSample m);
  /// Its samples have stopped while the other's went on.
  struct Quiet {
    std::optional<Timestamp> since;  ///< the other's first stamp after this one's last sample
    std::optional<Timestamp> last;   ///< and its last
    double usual = 0.0;              ///< s: its samples come in batches this far apart
    void other(Timestamp t);
    void spoke();
    double by_other(Timestamp now) const {
      return since ? 1e-9 * static_cast<double>(now - *since) : 0.0;
    }
    bool silent(Timestamp now, double silence_s) const {
      return by_other(now) > std::max(silence_s, 1.5 * usual);
    }
  };
  bool primary_silent(Timestamp backup_now) const {
    return primary_quiet_.silent(backup_now, primary_health_.silence_s());
  }
  bool backup_ready(Timestamp primary_now) const {
    return backup_health_.last_stamp() && !clocks_apart_s() && backup_health_.sound() &&
           !backup_quiet_.silent(primary_now, backup_health_.silence_s());
  }
  /// A clock went back: the windows open and the stamps given are of the old one.
  void clock_back();

  const Eigen::Matrix3d R_tf_;
  const Eigen::Vector3d lever_b_;  ///< in the backup's axes: right whatever the primary's TF says
  Eigen::Matrix3d R_pb_;           ///< the one used: the TF's or the readings'
  double turned_deg_ = 0.0;
  ImuHealth primary_health_, backup_health_;
  StampWatch primary_stamps_, backup_stamps_;
  Quiet primary_quiet_, backup_quiet_;
  bool on_backup_ = false;
  std::string reason_;
  std::optional<Timestamp> healthy_since_;  ///< the primary healthy again, on the backup
  std::optional<Timestamp> last_out_;
  std::optional<Timestamp> ahead_;  ///< ns, the backup's stamp over the primary's as they come
  size_t takeovers_ = 0;
  // Both streams' means over a window, compared, each window by how well it knows them: a robot
  // standing says a hundred times more of the offsets than one shaken by its wheels.
  struct Sum {
    Eigen::Vector3d gyro = Eigen::Vector3d::Zero(), accel = Eigen::Vector3d::Zero();
    double gyro2 = 0.0, accel2 = 0.0;  ///< the squares, for the variances
    int n = 0;
    void add(const ImuSample& m);
    /// The variance of the mean, per axis.
    double accel_var() const;
    double gyro_var() const;
  };
  /// Weighted sums of pairs (primary's mean, backup's mean), for the rotation between them.
  struct Pairs {
    double w = 0.0, pp = 0.0, bb = 0.0;
    Eigen::Vector3d p = Eigen::Vector3d::Zero(), b = Eigen::Vector3d::Zero();
    Eigen::Matrix3d pb = Eigen::Matrix3d::Zero();
    void add(double weight, const Eigen::Vector3d& vp, const Eigen::Vector3d& vb);
    void fade(double f);
    /// The sums about their means: what a rotation has to explain, their biases apart.
    Eigen::Matrix3d cross() const { return pb - p * b.transpose() / w; }
    double spread() const { return pp - p.squaredNorm() / w + bb - b.squaredNorm() / w; }
  };
  struct Window {
    Sum p, b;
    bool clean = true;
  };
  std::map<int64_t, Window> windows_open_;  ///< by index from `t0_`
  std::optional<Timestamp> t0_;
  int64_t last_p_ = -1, last_b_ = -1;  ///< each stream's latest window
  Pairs accel_all_, gyro_all_;         ///< the whole run: the rotation does not change
  Pairs accel_recent_, gyro_recent_;   ///< over kOffsetMemory: the offsets drift
  Eigen::Vector3d gyro_offset_ = Eigen::Vector3d::Zero(), accel_offset_ = Eigen::Vector3d::Zero();
  size_t windows_ = 0;
};

}  // namespace strataslam
