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

/// What measured the height of an elevator's ride.
enum class HeightSource { Unknown, Barometer, Imu };

/// "barometer" or "imu"; "unknown" is not written to a file.
const char* to_string(HeightSource source);
/// Returns false if `name` is not a known source.
bool parse_height_source(const std::string& name, HeightSource* out);

/// A ride's height by the IMU, its acceleration integrated twice, is known to this share of it:
/// recorded rides were 0.5-8 % off.
inline constexpr double kImuRideRelError = 0.05;

/// m: a height known no better than this tells no floor from the next (three sigma, 1.5 m).
inline constexpr double kKnownHeightSigmaM = 0.5;

struct TransitionRecord {
  TransitionType type = TransitionType::Unknown;
  FloorId from = 0;
  FloorId to = 0;
  KeyframeId kf_before = 0;
  KeyframeId kf_after = 0;
  std::optional<double> delta_z;  ///< m, if measurable
  /// Of an elevator's `delta_z`; Unknown for the other types and in maps written before 1.1.0.
  HeightSource height_source = HeightSource::Unknown;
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
           kf_after == o.kf_after && delta_z == o.delta_z && height_source == o.height_source &&
           covariance == o.covariance && continuous_tracking == o.continuous_tracking &&
           relative == o.relative && blind_point == o.blind_point &&
           blind_reach_m == o.blind_reach_m && at_from == o.at_from && at_to == o.at_to &&
           transit == o.transit;
  }
};

}  // namespace strataslam
