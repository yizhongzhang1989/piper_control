#pragma once

#include <algorithm>
#include <cmath>

namespace piper_control {

// Differentiate the position actually sent after slew limiting, never a distant
// requested target. Invalid/late cycles have no velocity feedforward. Callers
// must also gate this on active, owned position motion (not hold or freedrive).
inline double position_feedforward(
  double previous, double next, double period, double limit, double scale)
{
  if (!std::isfinite(previous) || !std::isfinite(next) ||
      !std::isfinite(period) || period < .0001 || period > .02 ||
      !std::isfinite(limit) || limit <= 0. ||
      !std::isfinite(scale) || scale < 0. || scale > 1.) return 0.;
  return scale * std::clamp((next - previous) / period, -limit, limit);
}

}  // namespace piper_control
