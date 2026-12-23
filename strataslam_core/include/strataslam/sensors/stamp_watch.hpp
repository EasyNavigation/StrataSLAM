#pragma once

#include <algorithm>
#include <optional>

#include "strataslam/common/types.hpp"

namespace strataslam {

/// The stamps of one stream, as they should come: each after the one before. One far off, ahead or
/// behind, is a corrupt stamp or the clock's own jump, told apart by the next one: it is dropped,
/// and the stream goes on from there if the next follows it (ADR-0212).
class StampWatch {
 public:
  enum class Step {
    Ok,    ///< after the one before
    Drop,  ///< out of order, or far off and not confirmed
    Back,  ///< the clock went back: what was kept by the old one no longer holds
  };
  Step add(Timestamp t) {
    if (!last_ || (t > *last_ && t - *last_ <= std::max(kFar, 2 * step_))) return take(t, Step::Ok);
    // The one before was far ahead and this one comes after it, or far behind and this one follows.
    if (far_ && t > *far_ && (*far_ > *last_ || t - *far_ <= kFar)) {
      const bool back = *far_ < *last_;
      last_ = far_;
      return take(t, back ? Step::Back : Step::Ok);
    }
    // Near and behind: out of order. Far: held to see whether the next one follows it.
    if (t > *last_ || *last_ - t > kFar) far_ = t;
    return Step::Drop;
  }
  std::optional<Timestamp> last() const { return last_; }

  /// ns: more than a sensor's own silences in passing (or twice the step before, of a slower one);
  /// after a longer one a sample is lost.
  static constexpr Timestamp kFar = 1'000'000'000;

 private:
  Step take(Timestamp t, Step step) {
    step_ = last_ ? t - *last_ : 0;
    last_ = t;
    far_.reset();
    return step;
  }
  Timestamp step_ = 0;
  std::optional<Timestamp> last_, far_;
};

}  // namespace strataslam
