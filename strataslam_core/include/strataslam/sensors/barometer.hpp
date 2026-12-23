#pragma once

#include <optional>

#include "strataslam/common/types.hpp"

namespace strataslam {

constexpr double kDryAirGasConstant = 287.05;  ///< J/(kg K)
constexpr double kStandardGravity = 9.80665;   ///< m/s^2

/// Pressures a barometer can read where a robot goes (ADR-0100): 30 kPa is 9 km up, 120 kPa is
/// beyond the highest air pressure ever recorded at sea level by far. Outside, the sample is broken
/// (0, a negative value).
constexpr double kMinPressurePa = 3.0e4;
constexpr double kMaxPressurePa = 1.2e5;
/// Finite and within [kMinPressurePa, kMaxPressurePa].
bool plausible_pressure(double pa);
/// The power of ten that makes a pressure read in a decimal unit pascals within
/// [kMinPressurePa, kMaxPressurePa]: 1 for Pa, 100 for hPa or mbar, 1e3 for kPa; none for a sample
/// that is not finite and positive, or that no power of ten makes plausible (the range spans less
/// than a factor of ten: at most one does). sensor_msgs/FluidPressure is in Pa, but drivers publish
/// other units (the ZED 2's barometer, 1e4 Pa), and a height is a ratio of pressures: any decimal
/// unit measures it, once known (ADR-0100).
std::optional<double> pressure_unit_scale(double pressure);

/// Hypsometric height of the sensor above the reference level: dh = Rd T / g * ln(p_ref / p).
double hypsometric_height(double p_ref_pa, double p_pa, double temperature_k);

/// The rate gate of the barometer (re-audit CIERRE-02, FUS-06): a change of the height between two
/// samples faster than any vertical motion is not motion. A jump that comes back is a spike and its
/// samples are held; one that stays `step_confirm_s` is a step of the air pressure (a door, the
/// ventilation) and is taken into the reference, so the height goes on from where it was. After a
/// gap, for as long as it lasted, a change is judged from before it too: a sensor that comes back
/// with an old reading catches up in one sample (ADR-0201).
struct BaroJumpGate {
  double max_vertical_speed = 0.0;  ///< m/s; 0: no gate
  double margin_m = 0.6;            ///< m allowed on top of speed x dt: the sensor's noise
  double step_confirm_s = 0.5;      ///< s a jump must hold to be a step of the pressure
};

/// First-order low-pass over the barometric height, reference taken at start-up or from a base
/// station (differential altitude, which cancels the weather drift).
class BaroFilter {
 public:
  /// What the last update() did with its sample.
  enum class Outcome { Taken, Held, StepTaken };

  /// `settle_time_s`: time for a step input to settle within 1 %.
  BaroFilter(double temperature_k, double settle_time_s, const BaroJumpGate& gate = {});

  /// Feeds a pressure sample in the sensor's unit; returns the filtered height relative to the
  /// reference (m). The unit is the first accepted sample's (pressure_unit_scale); a sample that is
  /// not a plausible pressure in it is ignored: the height stays as it was (NaN before the first
  /// plausible one). Before, a single 0 Pa left the height NaN for the rest of the session.
  double update(Timestamp stamp, double pressure);
  /// Whether update() would take this sample.
  bool accepts(double pressure) const { return to_pa(pressure, unit_).has_value(); }
  /// Reference pressure from a fixed base station sample (in its own unit, found the same way),
  /// applied to the next update; ignored when not plausible.
  void set_base_station(double base_pressure);
  bool accepts_base_station(double pressure) const {
    return to_pa(pressure, base_unit_).has_value();
  }
  /// The power of ten the sensor's samples are taken by (1: pascals), once the first is accepted.
  std::optional<double> unit_scale() const { return unit_; }
  std::optional<double> height() const { return height_; }
  Outcome last_outcome() const { return outcome_; }
  /// The step the last StepTaken update took into the reference (m of height).
  double last_step_m() const { return last_step_m_; }
  /// Forgets the reference and the height; the units found stay (the sensors are the same).
  void reset();

 private:
  /// `pressure` in pascals by `unit` (found from it when none yet), if plausible.
  static std::optional<double> to_pa(double pressure, const std::optional<double>& unit);

  double temperature_k_, tau_s_;
  std::optional<double> unit_, base_unit_;
  std::optional<double> p_ref_;
  std::optional<double> base_station_pa_;  ///< latest base-station pressure, if any
  std::optional<double>
      base_station_ref_;  ///< base-station pressure when the rover reference was set
  std::optional<double> height_;
  Timestamp last_stamp_ = 0;
  // The rate gate.
  BaroJumpGate gate_;
  std::optional<double> prev_raw_;  ///< the previous sample's height, taken or held
  Timestamp prev_raw_stamp_ = 0;
  double period_s_ = 0.0;  ///< between the samples, followed
  struct Gap {
    double height;     ///< the last sample's before it (raw)
    Timestamp from;    ///< and its stamp
    Timestamp judged;  ///< until when the changes are judged from there too
  };
  std::optional<Gap> gap_;  ///< the last gap between samples
  double offset_m_ = 0.0;   ///< the pressure steps taken into the reference, in m of height
  struct Jump {
    Timestamp since;
    double m;  ///< summed over the jumps since: 0 again when a spike comes back
  };
  std::optional<Jump> jump_;
  Outcome outcome_ = Outcome::Taken;
  double last_step_m_ = 0.0;
};

}  // namespace strataslam
