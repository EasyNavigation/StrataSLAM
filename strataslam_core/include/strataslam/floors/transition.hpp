#pragma once

#include <Eigen/Core>
#include <array>
#include <optional>
#include <string>
#include <vector>

#include "strataslam/common/types.hpp"

namespace strataslam {

enum class TransitionType { Stairs, Ramp, Elevator, Aerial, Unknown };

const char* to_string(TransitionType type);
/// Returns false if `name` is not a known transition type.
bool parse_transition_type(const std::string& name, TransitionType* out);

/// m: a height known no better than this tells no floor from the next (three sigma, 1.5 m).
inline constexpr double kKnownHeightSigmaM = 0.5;

struct TransitionRecord {
  TransitionType type = TransitionType::Unknown;
  FloorId from = 0;
  FloorId to = 0;
  KeyframeId kf_before = 0;
  KeyframeId kf_after = 0;
  std::optional<double> delta_z;                         ///< m, if measurable
  Eigen::Matrix4d covariance = Eigen::Matrix4d::Zero();  ///< tangent space of Pose4
  bool continuous_tracking = false;
  /// Pose4 (yaw, x, y, z) of the base at `kf_after` relative to the base at `kf_before`, when the
  /// odometry was continuous (z comes from the barometer for elevators).
  std::optional<std::array<double, 4>> relative;
  /// Lost with nothing measuring the turn (heading_known() false, ADR-0170): where the body was
  /// when the odometry restarted, (x, y, z) m in the gravity-aligned frame of the base at
  /// `kf_after`, and how far it may have gone while blind (`blind_reach_m`). The floor reached is
  /// the odometry's turned by an unknown angle about that point.
  std::optional<std::array<double, 3>> blind_point;
  double blind_reach_m = 0.0;
  /// Where it is on the plan (ADR-0193), written at save: the base at `kf_before` in the frame of
  /// floor `from` and at `kf_after` in that of floor `to`, (x, y, z) m; unset when the keyframe is
  /// on no floor of the map. And the keyframes taken on the way (on the stairs or the ramp), on
  /// either floor.
  std::optional<std::array<double, 3>> at_from;
  std::optional<std::array<double, 3>> at_to;
  std::vector<KeyframeId> transit;

  /// A sensor measured the turn across it: not Unknown, and its heading known to less than 90 deg
  /// (a camera blind in a turn without a gyroscope is not, ADR-0168).
  bool heading_known() const;

  bool operator==(const TransitionRecord& o) const {
    return type == o.type && from == o.from && to == o.to && kf_before == o.kf_before &&
           kf_after == o.kf_after && delta_z == o.delta_z && covariance == o.covariance &&
           continuous_tracking == o.continuous_tracking && relative == o.relative &&
           blind_point == o.blind_point && blind_reach_m == o.blind_reach_m &&
           at_from == o.at_from && at_to == o.at_to && transit == o.transit;
  }
};

}  // namespace strataslam
