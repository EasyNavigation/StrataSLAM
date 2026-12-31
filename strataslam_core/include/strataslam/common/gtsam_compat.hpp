#pragma once

// GTSAM 4.2 (ROS 2 Jazzy) passes a factor's optional Jacobians and its shared pointers with Boost;
// 4.3 (ROS 2 Lyrical) with the standard library. The factors are written once, against these names.
#include <gtsam/base/Matrix.h>
#include <gtsam/config.h>

#if GTSAM_VERSION_NUMERIC >= 40300
#include <memory>
#else
#include <boost/optional.hpp>
#include <boost/shared_ptr.hpp>
#endif

namespace strataslam {

#if GTSAM_VERSION_NUMERIC >= 40300
/// A Jacobian the caller may ask for (`{}`: none), as GTSAM's evaluateError takes it.
using MaybeJacobian = gtsam::Matrix*;
/// GTSAM's shared pointer.
template <typename T>
using GtsamPtr = std::shared_ptr<T>;
#else
using MaybeJacobian = boost::optional<gtsam::Matrix&>;
template <typename T>
using GtsamPtr = boost::shared_ptr<T>;
#endif

/// The direction an attitude factor measured in the body, which 4.3 renames.
template <typename AttitudeFactor>
const auto& measured_direction(const AttitudeFactor& factor) {
#if GTSAM_VERSION_NUMERIC >= 40300
  return factor.bMeasured();
#else
  return factor.bRef();
#endif
}

}  // namespace strataslam
