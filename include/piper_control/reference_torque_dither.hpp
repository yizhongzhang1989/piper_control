#pragma once

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace piper_control {

// Optional finite-amplitude excitation for friction diagnosis. This is not a
// velocity controller or a calibrated friction model. The owner must reset it
// on every loss of analytic trajectory ownership, fault, stop and teaching.
class ReferenceTorqueDither {
public:
  static void validate(double amplitude, double frequency, double velocity_scale,
                       double onset_time, double rate) {
    for (double x : {amplitude, frequency, velocity_scale, onset_time, rate})
      if (!std::isfinite(x)) throw std::invalid_argument("Nonfinite reference torque dither");
    if (amplitude < 0. || amplitude > .1 || frequency < 20. || frequency > 40. ||
        velocity_scale < .005 || velocity_scale > .05 || onset_time < .02 || onset_time > .1 ||
        rate < 1. || rate > 30.)
      throw std::invalid_argument("Invalid bounded reference torque dither");
  }
  void reset() { phase_=gate_=torque_=0.; seeded_=false; }
  double phase() const { return phase_; }
  double gate() const { return gate_; }
  double update(double reference_velocity, double period, double amplitude,
                double frequency, double velocity_scale, double onset_time, double rate) {
    validate(amplitude, frequency, velocity_scale, onset_time, rate);
    if (!std::isfinite(reference_velocity) || !std::isfinite(period))
      throw std::invalid_argument("Nonfinite reference torque dither input");
    // At least three samples per carrier cycle. Never differentiate or carry
    // oscillator phase across a scheduler gap or a stationary reference.
    if (amplitude == 0. || std::abs(reference_velocity) <= 1e-6 ||
        period < .0001 || period > .02 || period * frequency > 1./3.) {
      reset(); return 0.;
    }
    if (!seeded_) { seeded_=true; return 0.; }
    constexpr double tau=6.2831853071795864769;
    phase_=std::fmod(phase_+tau*frequency*period,tau);
    const double target_gate=std::tanh(std::abs(reference_velocity)/velocity_scale);
    gate_+=(-std::expm1(-period/onset_time))*(target_gate-gate_);
    const double desired=amplitude*gate_*std::sin(phase_);
    torque_+=std::clamp(desired-torque_,-rate*period,rate*period);
    torque_=std::clamp(torque_,-amplitude,amplitude);
    return torque_;
  }
private:
  double phase_{0.}, gate_{0.}, torque_{0.};
  bool seeded_{false};
};

}  // namespace piper_control
