#pragma once

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace piper_control {

// Optional, bounded experiment. This is not a passive controller or a motor
// rating. Its reference must be the last successful write at motor source time.
class JointVelocityFeedback {
public:
  struct Configuration {
    double gain{0.}, limit{0.}, rate{0.}, filter_time{.003}, maximum_age{.012};
    double lead_zero_time{0.}, lead_pole_time{0.};
  };
  static void validate(const Configuration & c) {
    for (double x : {c.gain, c.limit, c.rate, c.filter_time, c.maximum_age,
                     c.lead_zero_time, c.lead_pole_time})
      if (!std::isfinite(x)) throw std::invalid_argument("Invalid joint velocity feedback configuration");
    // Explicit experiment envelope, not an actuator rating. The default stays
    // disabled; output, slew, source age and position bounds remain independent.
    if (c.gain < 0. || c.gain > 4. || c.limit < 0. || c.limit > .3 ||
        c.rate < 0. || c.rate > 40. || c.filter_time < 0. || c.filter_time > .02 ||
        c.maximum_age < .005 || c.maximum_age > .02 ||
        (c.gain > 0. && (c.limit <= 0. || c.rate <= 0.)))
      throw std::invalid_argument("Invalid bounded joint velocity feedback configuration");
    // One explicitly bounded lead stage. It remains experimental; the output
    // amplitude/slew and source checks apply after phase compensation.
    if (!((c.lead_zero_time==0. && c.lead_pole_time==0.) ||
          (c.lead_pole_time>=.005 && c.lead_zero_time>=c.lead_pole_time &&
           c.lead_zero_time<=.03 && c.lead_zero_time/c.lead_pole_time<=6. &&
           c.gain<=.5 && c.limit<=.08 && c.rate<=10.)))
      throw std::invalid_argument("Invalid bounded joint velocity feedback phase lead");
  }
  void reset() { torque_=filtered_=lead_lowpass_=0.; active_=false; reason_="inactive"; }
  double advance(double reference, double measured, double position_error,
                 double age, bool aligned, double dt, const Configuration & c) {
    validate(c);
    for (double x : {reference, measured, position_error, age, dt})
      if (!std::isfinite(x)) { reset(); throw std::invalid_argument("Nonfinite joint velocity feedback input"); }
    const char * invalid = c.gain == 0. ? "disabled" : !aligned ? "reference_unavailable" :
      (dt < .0001 || dt > .02) ? "control_period" :
      (age < 0. || age > c.maximum_age) ? "source_age" :
      std::abs(position_error) > .03 ? "position_envelope" : nullptr;
    if (invalid) { reset(); reason_=invalid; return 0.; }
    double error=reference-measured;
    if (c.lead_pole_time>0.) {
      lead_lowpass_ += dt/(c.lead_pole_time+dt)*(error-lead_lowpass_);
      const double ratio=c.lead_zero_time/c.lead_pole_time;
      error=ratio*error+(1.-ratio)*lead_lowpass_;
    }
    filtered_ += dt/(c.filter_time+dt)*(error-filtered_);
    const double desired=std::clamp(c.gain*filtered_, -c.limit, c.limit);
    torque_ += std::clamp(desired-torque_, -c.rate*dt, c.rate*dt);
    active_=true; reason_="source_time_velocity_error";
    return torque_;
  }
  double torque() const { return torque_; }
  double filtered_error() const { return filtered_; }
  double lead_lowpass() const { return lead_lowpass_; }
  bool active() const { return active_; }
  const char * reason() const { return reason_; }
private:
  double torque_{0.}, filtered_{0.}, lead_lowpass_{0.};
  bool active_{false};
  const char * reason_{"inactive"};
};

}  // namespace piper_control
