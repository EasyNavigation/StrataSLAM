#include "strataslam/sensors/camera_rig.hpp"

#include <algorithm>
#include <cstdlib>
#include <utility>

namespace strataslam {

CameraRig::CameraRig(size_t n_extras) : cameras_(n_extras + 1) {}

std::vector<RigFrame> CameraRig::add(size_t camera, std::shared_ptr<const RgbdFrame> frame) {
  std::vector<RigFrame> out;
  if (camera >= cameras_.size() || !frame) return out;
  Camera& c = cameras_[camera];
  const Timestamp t = frame->stamp;
  const auto step = c.stamps.add(t);
  if (step == StampWatch::Step::Drop) return out;
  if (step == StampWatch::Step::Back) {
    // The leader's clock went back: nothing kept by the old one holds.
    if (camera == leader_) {
      for (auto& other : cameras_) {
        other.pending.clear();
        other.last.reset();
      }
      held_.reset();
      given_.reset();
      first_.reset();
    }
    c.pending.clear();
    c.last.reset();
  }
  if (c.last && t - *c.last < kLive) c.period = t - *c.last;
  c.last = t;

  if (camera == 0) leader_ = 0;  // it speaks again
  if (camera != leader_ && !held_) {
    // Has the leader gone quiet? By this camera's own stamps since the leader's last frame.
    if (!first_) first_ = t;
    const Timestamp silence = std::max(kSilentMin, kSilentPeriods * cameras_[leader_].period);
    if (cameras_[leader_].last && t - *first_ > silence) {
      // The first of the others that speaks.
      const size_t quiet = leader_;
      for (leader_ = 1; leader_ < camera; ++leader_) {
        const std::optional<Timestamp>& last = cameras_[leader_].last;
        if (leader_ != quiet && last && *last + silence >= t) break;
      }
      first_.reset();
    }
  }
  if (camera == leader_) {
    first_.reset();
    if (held_) out.push_back(take());        // an extra that lags a frame is not waited for more
    if (given_ && t <= *given_) return out;  // the extras led past it
    held_ = std::move(frame);
  } else {
    c.pending.push_back(std::move(frame));
    // Bounded: what no rig frame could take any more goes.
    const auto old = std::find_if(c.pending.begin(), c.pending.end(),
                                  [&](const auto& f) { return f->stamp + kLive >= t; });
    c.left_out += static_cast<size_t>(old - c.pending.begin());
    c.pending.erase(c.pending.begin(), old);
  }
  if (held_ && ready()) out.push_back(take());
  return out;
}

std::vector<RigFrame> CameraRig::flush() {
  std::vector<RigFrame> out;
  if (held_) out.push_back(take());
  return out;
}

bool CameraRig::ready() const {
  const Timestamp t = held_->stamp;
  const auto near = static_cast<Timestamp>(kNear * static_cast<double>(cameras_[leader_].period));
  for (size_t i = 0; i < cameras_.size(); ++i) {
    if (i == leader_ || (i == 0 && primary_silent())) continue;
    const auto& last = cameras_[i].last;
    if (last && *last + std::min(near, kApart) < t && *last + kLive >= t) return false;
  }
  return true;
}

RigFrame CameraRig::take() {
  RigFrame out;
  const Timestamp t = held_->stamp;
  const Timestamp apart = std::min(kApart, cameras_[leader_].period / 2);
  out.views.push_back({leader_, std::move(held_)});
  held_.reset();
  given_ = t;
  for (size_t i = 0; i < cameras_.size(); ++i) {
    if (i == leader_) continue;
    Camera& c = cameras_[i];
    const auto best =
        std::min_element(c.pending.begin(), c.pending.end(), [t](const auto& a, const auto& b) {
          return std::llabs(a->stamp - t) < std::llabs(b->stamp - t);
        });
    if (best == c.pending.end()) continue;
    if (std::llabs((*best)->stamp - t) <= apart) {
      out.views.push_back({i, *best});
      ++c.joined;
      c.left_out += static_cast<size_t>(best - c.pending.begin());
      c.pending.erase(c.pending.begin(), best + 1);
    } else {
      // Older than any later rig frame could take.
      const auto old = std::find_if(c.pending.begin(), c.pending.end(),
                                    [&](const auto& f) { return f->stamp + apart >= t; });
      c.left_out += static_cast<size_t>(old - c.pending.begin());
      c.pending.erase(c.pending.begin(), old);
    }
  }
  return out;
}

}  // namespace strataslam
