#pragma once

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace piper_control {

// Bounded integral with quantization deadband, slew limit and clamping anti-windup.
// Lifecycle gating/reset belongs to the hardware owner, not this scalar law.
inline double position_integral(
  double previous, double error, double period, double gain, double limit, double rate,
  double deadband = .00075)
{
  for (double value : {previous, error, period, gain, limit, rate, deadband}) {
    if (!std::isfinite(value)) throw std::invalid_argument("Nonfinite position integral input");
  }
  if (deadband < 0. || deadband > .001) throw std::invalid_argument("Invalid position integral deadband");
  if (gain <= 0. || limit <= 0. || rate <= 0.) return 0.;
  previous = std::clamp(previous, -limit, limit);
  if (period < .0001 || period > .02) return previous;
  double delta;
  if (std::abs(error) > .03) {
    // Outside the local tracking envelope, unwind instead of accumulating.
    delta = -previous;
  } else {
    const double residual = std::copysign(std::max(0., std::abs(error) - deadband), error);
    delta = gain * residual * period;
  }
  return std::clamp(previous + std::clamp(delta, -rate * period, rate * period), -limit, limit);
}

// Only the control error is reconstructed. Nominal commands and acceptance
// clocks remain unchanged. Missing history or a current target outside the
// local envelope unwinds at the same rate, rather than integrating stale error.
inline double position_integral_at_source_time(
  double previous, double current_error, double aligned_error, bool ready,
  double period, double gain, double limit, double rate, double deadband=.00075)
{
  if (!std::isfinite(current_error) || !std::isfinite(aligned_error))
    throw std::invalid_argument("Nonfinite aligned integral error");
  const double error = ready && std::abs(current_error)<=.03 ? aligned_error : .04;
  return position_integral(previous,error,period,gain,limit,rate,deadband);
}

}  // namespace piper_control
