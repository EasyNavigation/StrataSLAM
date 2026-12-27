#pragma once

#include <cstddef>
#include <memory>
#include <optional>
#include <vector>

#include "strataslam/sensors/measurements.hpp"
#include "strataslam/sensors/stamp_watch.hpp"

namespace strataslam {

/// The frame of one of the robot's RGB-D cameras: 0 is the primary (`sensors.camera`), i + 1 the
/// i-th of `sensors.camera.extra_cameras`.
struct CameraView {
  size_t camera = 0;
  std::shared_ptr<const RgbdFrame> frame;
};

/// What the cameras saw at about one time, each with its own stamp. The first view leads: its
/// stamp is the rig's.
struct RigFrame {
  std::vector<CameraView> views;
  Timestamp stamp() const { return views.empty() ? 0 : views.front().frame->stamp; }
};

/// Puts together the frames of several RGB-D cameras (`sensors.camera.extra_cameras`, ADR-0242).
/// A primary's frame waits until each extra camera that is speaking has one within `kNear` of its
/// period, or a later one, and takes the nearest of each within half a period; no longer than the
/// next primary's frame. No frame is used twice. While the primary is silent (`kSilentPeriods` of
/// its period, at least `kSilentMin`), the first extra speaking leads in its place.
class CameraRig {
 public:
  explicit CameraRig(size_t n_extras);

  /// Camera `camera`'s frame (as CameraView). Returns the rig frames ready, in order.
  std::vector<RigFrame> add(size_t camera, std::shared_ptr<const RgbdFrame> frame);
  /// The frame held (the end of a bag).
  std::vector<RigFrame> flush();

  /// An extra leads: the primary has been silent.
  bool primary_silent() const { return leader_ != 0; }
  /// Frames of extra `i` that no rig frame took: its rate is higher, or its clock is another one.
  size_t left_out(size_t i) const { return cameras_.at(i + 1).left_out; }
  /// Frames of extra `i` that joined one.
  size_t joined(size_t i) const { return cameras_.at(i + 1).joined; }

  static constexpr Timestamp kSilentMin = 300'000'000;  // ns
  static constexpr int kSilentPeriods = 3;
  static constexpr Timestamp kLive =
      1'000'000'000;  // ns: a camera quiet this long is not waited for
  /// ns: the furthest a view is from the rig's stamp, whatever the period.
  static constexpr Timestamp kApart = 50'000'000;
  static constexpr double kNear = 0.25;  ///< of the leader's period

 private:
  struct Camera {
    std::vector<std::shared_ptr<const RgbdFrame>> pending;
    StampWatch stamps;
    std::optional<Timestamp> last;
    Timestamp period = 100'000'000;  // ns
    size_t left_out = 0, joined = 0;
  };
  bool ready() const;
  RigFrame take();

  std::vector<Camera> cameras_;  ///< the primary first
  std::shared_ptr<const RgbdFrame> held_;
  size_t leader_ = 0;
  std::optional<Timestamp> given_;  ///< the stamp of the last rig frame
  std::optional<Timestamp> first_;  ///< the first frame of any camera since the leader's last one
};

}  // namespace strataslam
