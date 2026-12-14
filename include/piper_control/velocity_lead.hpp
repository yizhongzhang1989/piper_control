#pragma once

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace piper_control {

// Experimental torque equivalent of Kp * horizon * planned velocity. This
// leaves the nominal position reference intact for tracking diagnostics.
// Call only during owned analytic-velocity motion; reset on every stop gate.
inline double velocity_lead(
  double previous, double velocity, double stiffness, double horizon,
  double torque_limit, double torque_rate, double period)
{
  for (double value : {previous, velocity, stiffness, horizon, torque_limit, torque_rate, period})
    if (!std::isfinite(value)) throw std::invalid_argument("Nonfinite velocity lead input");
  if (horizon <= 0. || torque_limit <= 0. || torque_rate <= 0. || stiffness <= 0. ||
      period < .0001 || period > .02) return 0.;
  const double desired = std::clamp(stiffness * horizon * velocity, -torque_limit, torque_limit);
  return std::clamp(previous + std::clamp(desired - previous,
    -torque_rate * period, torque_rate * period), -torque_limit, torque_limit);
}

}  // namespace piper_control
