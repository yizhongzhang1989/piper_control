#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace piper_control {

// Small harmonic torque, with reference phase by default. An explicit J3/J4
// measured phase experiment retains the same amplitude/filter/slew constraints.
// This is not a disturbance observer; the owner gates and resets its lifecycle.
class MotionSpatialTorque {
public:
  void reset() noexcept { seeded_ = false; output_ = 0.; phase_lead_ = 0.; }
  double phase_lead() const noexcept { return phase_lead_; }
  static void validate_motor_phase(double maximum_age, unsigned joint_index) {
    if ((joint_index != 2 && joint_index != 3) || !std::isfinite(maximum_age) ||
        maximum_age < .005 || maximum_age > .02)
      throw std::invalid_argument("Motor spatial phase requires J3/J4 and 5-20ms source age");
  }
  static bool motor_phase_ready(double position, double source_time, double calculation_time,
                                double maximum_age) noexcept {
    const double age = calculation_time - source_time;
    // Two independently rounded Unix timestamps can shift their difference by
    // one timestamp ULP. This is a representation allowance, capped at 0.5us;
    // future timestamps remain invalid, and a real 20.001ms gap is rejected.
    const auto ulp = [](double x) {
      return std::nextafter(std::abs(x), std::numeric_limits<double>::infinity()) - std::abs(x);
    };
    const double roundoff = std::min(5e-7, std::max(ulp(source_time), ulp(calculation_time)));
    return std::isfinite(position) && std::isfinite(source_time) &&
      std::isfinite(calculation_time) && source_time > 0. &&
      std::isfinite(maximum_age) && maximum_age >= .005 && maximum_age <= .02 &&
      age >= 0. && age <= maximum_age + roundoff;
  }
  static void validate_phase_lead(double fraction, unsigned joint_index) {
    if (!std::isfinite(fraction) || fraction < 0. || fraction > 1. ||
        (fraction != 0. && joint_index != 2))
      throw std::invalid_argument("Spatial filter phase lead is bounded and J3 only");
  }
  static void validate_velocity_taper(double full_below, double zero_above) {
    if (!std::isfinite(full_below) || !std::isfinite(zero_above) ||
        !((full_below == 0. && zero_above == 0.) ||
          (full_below >= .05 && zero_above > full_below && zero_above <= 1.)))
      throw std::invalid_argument("Invalid J3 spatial torque velocity taper");
  }
  static void validate(double amplitude, double spatial_period, double phase,
                       double origin, double velocity_scale, double filter, double rate,
                       unsigned joint_index = 6) {
    for (double x : {amplitude, spatial_period, phase, origin, velocity_scale, filter, rate})
      if (!std::isfinite(x)) throw std::invalid_argument("Nonfinite spatial torque configuration");
    constexpr double pi = 3.14159265358979323846;
    // J3's separately reviewed shoulder experiment has a 0.3 Nm / 60 Nm/s
    // envelope. Callers without an explicit axis retain the original limits;
    // the wrist and all other axes must not inherit the shoulder budget.
    const double amplitude_limit = joint_index == 2 ? .3 : .1;
    // The finite measured-phase J4 comparison retains its 0.1Nm cap and
    // 10ms filter floor while permitting up to6Nm/s. Other axes stay at2.
    const double rate_limit = joint_index == 2 ? 60. : joint_index == 3 ? 6. : 2.;
    const double minimum_filter = joint_index == 2 ? .001 : .01;
    if (joint_index > 6 || amplitude < 0. || amplitude > amplitude_limit || spatial_period < .005 || spatial_period > .05 ||
        std::abs(phase) > pi || std::abs(origin) > 2. * pi || velocity_scale < .005 ||
        velocity_scale > .05 || filter < minimum_filter || filter > .1 || rate < 0. || rate > rate_limit ||
        (amplitude > 0. && rate <= 0.))
      throw std::invalid_argument("Invalid bounded spatial torque configuration");
  }
  double update(double reference, double nominal_velocity, double dt, double amplitude,
                double spatial_period, double phase, double origin, double velocity_scale,
                double filter, double rate, unsigned joint_index = 6,
                double full_below = 0., double zero_above = 0.,
                double phase_lead_filter_fraction = 0.) {
    validate(amplitude, spatial_period, phase, origin, velocity_scale, filter, rate, joint_index);
    validate_velocity_taper(full_below, zero_above);
    validate_phase_lead(phase_lead_filter_fraction, joint_index);
    if (zero_above > 0. && joint_index != 2)
      throw std::invalid_argument("Spatial torque velocity taper is J3 only");
    if (!std::isfinite(reference) || !std::isfinite(nominal_velocity) || !std::isfinite(dt))
      throw std::invalid_argument("Nonfinite spatial torque input");
    if (dt < .0001 || dt > .02 || amplitude == 0.) { reset(); return 0.; }
    // Seed on each new analytic motion claim. A position rebase with zero
    // nominal velocity must never synthesize a feedforward impulse.
    if (!seeded_) { seeded_ = true; output_ = 0.; return 0.; }
    constexpr double tau = 6.28318530717958647692;
    double weight = 1.;
    if (zero_above > 0.) {
      const double u = std::clamp((std::abs(nominal_velocity) - full_below) /
                                  (zero_above - full_below), 0., 1.);
      weight = 1. - u * u * (3. - 2. * u);
    }
    // Attenuate the desired torque, retaining the same filter and slew state.
    // Crossing the upper threshold must not abruptly reset an existing output.
    // Reference-only feedforward hypothesis. The signed phase advance follows
    // the nominal spatial frequency; it does not shift feedback timestamps or
    // change the requested joint reference. Amplitude, filter and slew remain.
    phase_lead_ = phase_lead_filter_fraction *
      std::atan(tau * nominal_velocity * filter / spatial_period);
    const double desired = amplitude * std::sin(tau * (reference - origin) / spatial_period + phase + phase_lead_) *
                           std::tanh(std::abs(nominal_velocity) / velocity_scale) * weight;
    const double filtered = output_ + (1. - std::exp(-dt / filter)) * (desired - output_);
    output_ = std::clamp(output_ + std::clamp(filtered - output_, -rate * dt, rate * dt),
                         -amplitude, amplitude);
    return output_;
  }
private:
  bool seeded_{false};
  double output_{0.};
  double phase_lead_{0.};
};

}  // namespace piper_control
