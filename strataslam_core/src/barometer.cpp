#include "strataslam/sensors/barometer.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace strataslam {

// The hypsometric equation of an isothermal layer of dry air: dh = (Rd T / g) ln(p1 / p2), e.g. J.
// M. Wallace and P. V. Hobbs, "Atmospheric Science: An Introductory Survey", 2nd ed., Academic
// Press 2006, eq. 3.29.
double hypsometric_height(double p_ref_pa, double p_pa, double temperature_k) {
  return kDryAirGasConstant * temperature_k / kStandardGravity * std::log(p_ref_pa / p_pa);
}

bool plausible_pressure(double pa) {
  return std::isfinite(pa) && pa >= kMinPressurePa && pa <= kMaxPressurePa;
}

std::optional<double> pressure_unit_scale(double pressure) {
  if (!std::isfinite(pressure) || pressure <= 0) return std::nullopt;
  for (int k = -3; k <= 6; ++k) {
    const double scale = std::pow(10.0, k);
    if (plausible_pressure(pressure * scale)) return scale;
  }
  return std::nullopt;
}

std::optional<double> BaroFilter::to_pa(double pressure, const std::optional<double>& unit) {
  const std::optional<double> scale = unit ? unit : pressure_unit_scale(pressure);
  if (!scale || !plausible_pressure(pressure * *scale)) return std::nullopt;
  return pressure * *scale;
}

BaroFilter::BaroFilter(double temperature_k, double settle_time_s, const BaroJumpGate& gate)
    : temperature_k_(temperature_k), tau_s_(settle_time_s / std::log(100.0)), gate_(gate) {}

void BaroFilter::reset() {
  p_ref_.reset();
  height_.reset();
  base_station_ref_.reset();
  last_stamp_ = 0;
  prev_raw_.reset();
  prev_raw_stamp_ = 0;
  period_s_ = 0.0;
  gap_.reset();
  offset_m_ = 0.0;
  jump_.reset();
  outcome_ = Outcome::Taken;
}

void BaroFilter::set_base_station(double base_pressure) {
  const std::optional<double> pa = to_pa(base_pressure, base_unit_);
  if (!pa) return;
  if (!base_unit_) base_unit_ = pressure_unit_scale(base_pressure);
  base_station_pa_ = pa;
}

double BaroFilter::update(Timestamp stamp, double pressure) {
  const std::optional<double> pa = to_pa(pressure, unit_);
  if (!pa) return height_.value_or(std::numeric_limits<double>::quiet_NaN());
  if (!unit_) unit_ = pressure_unit_scale(pressure);
  const double pressure_pa = *pa;
  if (!p_ref_) {
    p_ref_ = pressure_pa;
    base_station_ref_ = base_station_pa_;
  } else if (base_station_pa_ && !base_station_ref_) {
    // The base station's first sample came after the rover's: its reference is taken now, so the
    // weather is cancelled from here on (before 2026-11-04 it was never applied; audit A4A5-02).
    base_station_ref_ = base_station_pa_;
  }
  // Differential altitude: weather-induced pressure changes seen by the base station are removed.
  double p = pressure_pa;
  if (base_station_pa_ && base_station_ref_) p *= *base_station_ref_ / *base_station_pa_;
  double h = hypsometric_height(*p_ref_, p, temperature_k_) - offset_m_;
  outcome_ = Outcome::Taken;
  if (gate_.max_vertical_speed > 0.0 && prev_raw_) {
    const double dt = (stamp - prev_raw_stamp_) * 1e-9;
    const double step = h - *prev_raw_;
    // Written so that a NaN is no motion.
    const auto motion = [&](double change, double seconds) {
      return std::abs(change) <= gate_.max_vertical_speed * std::max(seconds, 0.0) + gate_.margin_m;
    };
    if (period_s_ > 0.0 && dt > 2.5 * period_s_ && !jump_)
      gap_ = Gap{*prev_raw_, prev_raw_stamp_, stamp + (stamp - prev_raw_stamp_)};
    else if (dt > 0.0)
      period_s_ = period_s_ > 0.0 ? period_s_ + 0.05 * (dt - period_s_) : dt;
    if (gap_ && stamp > gap_->judged) gap_.reset();
    const bool caught_up = gap_ && !jump_ && motion(h - gap_->height, (stamp - gap_->from) * 1e-9);
    prev_raw_ = h;
    prev_raw_stamp_ = stamp;
    if (!motion(step, dt) && !caught_up) {
      if (!jump_) jump_ = Jump{stamp, 0.0};
      jump_->m += step;
      if (std::abs(jump_->m) <= gate_.margin_m) {
        jump_.reset();  // a spike that came back: this sample is on the level it left
      } else {
        outcome_ = Outcome::Held;
        return height_.value_or(std::numeric_limits<double>::quiet_NaN());
      }
    } else if (jump_) {
      if ((stamp - jump_->since) * 1e-9 < gate_.step_confirm_s) {
        outcome_ = Outcome::Held;
        return height_.value_or(std::numeric_limits<double>::quiet_NaN());
      }
      // The jump stayed: a step of the air pressure, not a motion. The height goes on from where
      // it was.
      offset_m_ += jump_->m;
      h -= jump_->m;
      prev_raw_ = h;
      last_step_m_ = jump_->m;
      outcome_ = Outcome::StepTaken;
      jump_.reset();
    }
  } else {
    prev_raw_ = h;
    prev_raw_stamp_ = stamp;
  }
  if (!height_) {
    height_ = h;
  } else {
    const double dt = (stamp - last_stamp_) * 1e-9;
    const double a = dt > 0 ? 1.0 - std::exp(-dt / tau_s_) : 1.0;
    height_ = *height_ + a * (h - *height_);
  }
  last_stamp_ = stamp;
  return *height_;
}

}  // namespace strataslam
