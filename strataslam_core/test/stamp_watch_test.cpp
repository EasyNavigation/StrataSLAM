#include "strataslam/sensors/stamp_watch.hpp"

#include <gtest/gtest.h>

#include <vector>

using namespace strataslam;
using Step = StampWatch::Step;

namespace {
/// The step of each stamp (ms).
std::vector<Step> steps(StampWatch& w, const std::vector<double>& ms) {
  std::vector<Step> out;
  for (double t : ms) out.push_back(w.add(static_cast<Timestamp>(t * 1e6)));
  return out;
}
const Step ok = Step::Ok, drop = Step::Drop, back = Step::Back;
}  // namespace

// One corrupt stamp, ahead or behind, loses one sample; one out of order or repeated, that one.
TEST(StampWatch, OneStampFarOffIsDropped) {
  StampWatch w;
  EXPECT_EQ(steps(w, {0, 100, 90000, 200, 300, 250, 300, -90000, 400}),
            (std::vector<Step>{ok, ok, drop, ok, ok, drop, drop, drop, ok}));
}

// A clock set forward or back is followed from the second sample, and the way back is said.
TEST(StampWatch, AClockSetIsFollowed) {
  StampWatch w;
  EXPECT_EQ(steps(w, {0, 100, 60000, 60100, 60200, 5000, 5100, 5200}),
            (std::vector<Step>{ok, ok, drop, ok, ok, drop, back, ok}));
}

// A sensor slower than the bound loses one sample at its start, not every one or every other one.
TEST(StampWatch, ASlowSensorIsFollowed) {
  StampWatch w;
  EXPECT_EQ(steps(w, {0, 3000, 6000, 9000, 12000}), (std::vector<Step>{ok, drop, ok, ok, ok}));
}
