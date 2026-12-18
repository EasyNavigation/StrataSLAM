#include "strataslam/floors/transition.hpp"

#include <cmath>

namespace strataslam {

const char* to_string(TransitionType type) {
  switch (type) {
    case TransitionType::Stairs:
      return "stairs";
    case TransitionType::Ramp:
      return "ramp";
    case TransitionType::Elevator:
      return "elevator";
    case TransitionType::Aerial:
      return "aerial";
    case TransitionType::Unknown:
      return "unknown";
  }
  return "unknown";
}

bool TransitionRecord::heading_known() const {
  return type != TransitionType::Unknown && covariance(0, 0) < 0.25 * M_PI * M_PI;
}

bool parse_transition_type(const std::string& name, TransitionType* out) {
  for (TransitionType t : {TransitionType::Stairs, TransitionType::Ramp, TransitionType::Elevator,
                           TransitionType::Aerial, TransitionType::Unknown}) {
    if (name == to_string(t)) {
      *out = t;
      return true;
    }
  }
  return false;
}

}  // namespace strataslam
