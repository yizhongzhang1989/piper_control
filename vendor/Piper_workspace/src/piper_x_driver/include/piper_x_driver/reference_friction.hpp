#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>

namespace piper_x_driver {

inline void validate_reference_friction_velocity_margin(const std::array<double, 6> & margins) {
  for (double v : margins)
    if (!std::isfinite(v) || (v != 0. && (v < .001 || v > .1)))
      throw std::invalid_argument("Reference friction velocity margins require zero or 0.001..0.1 rad/s");
}

// Same rule as the Python tracking backend: remove only driving friction when
// measured speed exceeds the reference in its direction. This sampled gate is
// not a hard speed limit. It never changes measured or commanded velocity.
inline std::array<double, 6> reference_friction_velocity_gains(
  const std::array<double, 6> & torque, const std::array<double, 6> & desired,
  const std::array<double, 6> & measured, const std::array<double, 6> & margins,
  const std::array<double, 6> & motor_age, bool has_velocity)
{
  validate_reference_friction_velocity_margin(margins);
  std::array<double, 6> gains{{1., 1., 1., 1., 1., 1.}};
  for (size_t i = 0; i < 6; ++i) {
    if (margins[i] == 0. || std::abs(desired[i]) <= 1e-6) continue;
    if (!has_velocity || !std::isfinite(measured[i]) || !std::isfinite(desired[i]) ||
        !std::isfinite(torque[i]) || !std::isfinite(motor_age[i]) ||
        motor_age[i] < 0. || motor_age[i] > .03)
      throw std::runtime_error("Fresh motor velocity within 30 ms required for reference friction attenuation");
    if (torque[i] * desired[i] <= 0.) continue;
    const double excess = std::max(0., std::copysign(1., desired[i]) * measured[i] - std::abs(desired[i]));
    gains[i] = std::max(0., 1. - excess / margins[i]);
  }
  return gains;
}

}  // namespace piper_x_driver
