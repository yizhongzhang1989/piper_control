#pragma once

#include "piper_control/position_integral.hpp"

namespace piper_control {

// Keep a finite lower bound on target batches after blocking transactions.
// Only explicit extended CPV diagnostics may shorten the normal 4.5 ms guard.
inline void validate_firmware_write_interval(double interval, bool extended_cpv) {
  if (!std::isfinite(interval) || interval < .0035 || interval > .0045 ||
      (interval != .0045 && !extended_cpv))
    throw std::invalid_argument("Firmware write interval requires 3.5..4.5ms extended CPV or default4.5ms");
}
inline bool firmware_target_write_due(double elapsed, double minimum_interval) {
  if (!std::isfinite(elapsed) || elapsed < 0.)
    throw std::invalid_argument("Invalid firmware target write elapsed time");
  return elapsed >= minimum_interval;
}

// Attenuate an already bounded schedule per axis without changing another
// joint's low/high-speed bands. Applied before both velocity and h^2 terms.
inline double scaled_firmware_lead_horizon(double horizon, double scale) {
  if (!std::isfinite(horizon) || horizon < 0. || horizon > .075 ||
      !std::isfinite(scale) || scale < 0. || scale > 1.)
    throw std::invalid_argument("Firmware lead axis scale must be finite in 0..1");
  return horizon * scale;
}

// Continuous speed-dependent lead; nominal trajectory and measured feedback
// are unchanged. The resulting offset still passes through the common slew
// budget in firmware_position_compensation.
inline double scheduled_firmware_lead_horizon(double velocity, double high_horizon,
    double low_horizon, double low_speed, double high_speed, double horizon_cap=.05) {
  for (double value : {velocity, high_horizon, low_horizon, low_speed, high_speed, horizon_cap})
    if (!std::isfinite(value)) throw std::invalid_argument("Nonfinite firmware lead schedule");
  if ((horizon_cap!=.05 && horizon_cap!=.075) || low_horizon < 0. || high_horizon < low_horizon || high_horizon > horizon_cap ||
      low_speed < .005 || high_speed <= low_speed || high_speed > .6)
    throw std::invalid_argument("Invalid bounded firmware lead schedule");
  const double u = std::clamp((std::abs(velocity)-low_speed)/(high_speed-low_speed), 0., 1.);
  return low_horizon + (high_horizon-low_horizon)*u*u*(3.-2.*u);
}

// Smooth commanded-direction position offset for a finite position servo.
// This is an empirical friction compensation, not a torque or velocity command.
// It is exactly zero at zero nominal speed; measured velocity never selects sign.
inline double firmware_friction_position_request(double velocity, double amplitude,
    double velocity_scale) {
  for (double value : {velocity, amplitude, velocity_scale})
    if (!std::isfinite(value)) throw std::invalid_argument("Nonfinite firmware friction compensation");
  if (amplitude < 0. || amplitude > .002 || velocity_scale < .005 || velocity_scale > .05)
    throw std::invalid_argument("Invalid bounded firmware friction compensation");
  return amplitude * std::tanh(velocity / velocity_scale);
}

// Empirical angle-dependent disturbance position offset. Gate with nominal
// speed, filter the request to tolerate encoder steps, and retain the common
// actuator budget below. This does not identify a calibrated physical torque.
struct FirmwareSpatialPositionFeedforward {
  bool valid{false};
  double request{0.};
  void reset() { valid=false; request=0.; }
  double update(double position,double velocity,double dt,double amplitude,
      double period,double phase,double origin,double velocity_scale,double filter,
      double negative_amplitude=-1.,double negative_phase=0.) {
    for(double value : {position,velocity,dt,amplitude,period,phase,origin,velocity_scale,filter,negative_amplitude,negative_phase})
      if(!std::isfinite(value)) throw std::invalid_argument("Nonfinite firmware spatial feedforward");
    // The asymmetric option is restricted by the caller to nominal reference
    // phase, never measured-position feedback. It may reverse the command's
    // local slope; the shared actuator limits still apply.
    const bool directional=negative_amplitude!=-1.;
    const double slope_limit=directional ? 1.3 : .8;
    if(amplitude<0. || amplitude>.002 || period<.005 || period>.05 ||
        6.283185307179586*amplitude/period>slope_limit ||
        (directional && (negative_amplitude<0. || negative_amplitude>.002 ||
          6.283185307179586*negative_amplitude/period>slope_limit ||
          std::abs(negative_phase)>3.141592653589793)) ||
        std::abs(phase)>3.141592653589793 || std::abs(origin)>6.283185307179586 ||
        velocity_scale<.005 || velocity_scale>.05 || filter<.01 || filter>.1)
      throw std::invalid_argument("Invalid bounded firmware spatial feedforward");
    if(!valid || dt<.0001 || dt>.02 || (amplitude==0. && (!directional || negative_amplitude==0.))) {
      valid=true;request=0.;return 0.;
    }
    const double angle=6.283185307179586*(position-origin)/period;
    double desired=amplitude*std::sin(angle+phase);
    if(directional) {
      const double positive_weight=.5*(1.+std::tanh(velocity/velocity_scale));
      desired=positive_weight*desired+(1.-positive_weight)*negative_amplitude*std::sin(angle+negative_phase);
    }
    desired*=std::tanh(std::abs(velocity)/velocity_scale);
    request+=(1.-std::exp(-dt/filter))*(desired-request);
    return request;
  }
};

// Optional zero-mean carrier for local friction diagnostics. Nominal speed
// gates the request; zero speed, a new claim, or a timing gap resets it. The
// carrier's acceleration bound does not bound the combined actuator motion.
struct FirmwarePositionDither {
  bool valid{false};
  double phase{0.};
  void reset() { valid=false; phase=0.; }
  double update(double velocity,double dt,double amplitude,double frequency,
      double velocity_scale) {
    constexpr double two_pi=6.283185307179586;
    for(double value : {velocity,dt,amplitude,frequency,velocity_scale})
      if(!std::isfinite(value)) throw std::invalid_argument("Nonfinite firmware position dither");
    const double omega=two_pi*frequency;
    if(amplitude<0. || amplitude>.0005 || frequency<5. || frequency>15. ||
        amplitude*omega*omega>1. || velocity_scale<.005 || velocity_scale>.05)
      throw std::invalid_argument("Invalid bounded firmware position dither");
    if(dt<.0001 || dt>.02 || amplitude==0. || velocity==0.) { reset(); return 0.; }
    if(!valid) { valid=true; phase=0.; return 0.; }
    phase=std::fmod(phase+omega*dt,two_pi);
    return amplitude*std::sin(phase)*std::tanh(std::abs(velocity)/velocity_scale);
  }
};

struct FirmwarePositionCompensation {
  double lead{0.};
  double integral{0.};
};

// Small, filtered position feedback around the firmware position servo. A new
// claim or a timing gap starts at zero; no integral or measured derivative.
// The request still shares the existing actuator offset and slew budgets.
struct FirmwarePositionFeedback {
  bool valid{false};
  double request{0.};
  void reset() { valid=false; request=0.; }
  double update_at_source_time(double error, bool ready, double dt,
      double gain, double filter, double limit, bool source_time_aligned=false,
      double velocity_error=0., double velocity_gain=0.) {
    if (!ready) { reset(); return 0.; }
    return update(error,dt,gain,filter,limit,source_time_aligned,velocity_error,velocity_gain);
  }
  double update(double error, double dt, double gain, double filter, double limit,
      bool source_time_aligned=false, double velocity_error=0., double velocity_gain=0.) {
    for (double value : {error,dt,gain,filter,limit,velocity_error,velocity_gain})
      if (!std::isfinite(value)) throw std::invalid_argument("Nonfinite firmware position feedback");
    // A source-aligned reference may use one nominal 200 Hz control period.
    // The ordinary feedback keeps its original 10 ms minimum. Both retain
    // the same gain/offset bounds and invalid-period/ownership reset behavior.
    if (gain < 0. || gain > (source_time_aligned ? .8 : .6) || filter < (source_time_aligned ? .005 : .01) || filter > .1 || limit <= 0. || limit > .002)
      throw std::invalid_argument("Invalid bounded firmware position feedback");
    if (velocity_gain < 0. || velocity_gain > .01 ||
        (velocity_gain > 0. && (!source_time_aligned || gain <= 0.)))
      throw std::invalid_argument("Velocity position feedback requires bounded gain and source alignment");
    if (!valid || dt < .0001 || dt > .02 || gain == 0.) {
      valid=true; request=0.; return 0.;
    }
    // Measured velocity is not differentiated. P and optional velocity error
    // share the original offset cap, filter, and downstream actuator slew cap.
    const double desired=std::clamp(gain*error+velocity_gain*velocity_error,-limit,limit);
    request += (1.-std::exp(-dt/filter))*(desired-request);
    return request;
  }
};

// Differentiate the nominal reference only. A gap or a new claim seeds the
// history without an impulse; measured motor velocity is never differentiated.
struct FirmwareReferenceAcceleration {
  bool valid{false};
  double velocity{0.}, acceleration{0.};
  void reset() { valid=false; velocity=acceleration=0.; }
  double update(double next_velocity, double dt, double filter, double limit) {
    for (double value : {next_velocity, dt, filter, limit})
      if (!std::isfinite(value)) throw std::invalid_argument("Nonfinite firmware acceleration input");
    if (filter < .005 || filter > .1 || limit <= 0. || limit > 2.5)
      throw std::invalid_argument("Invalid firmware acceleration filter bounds");
    if (!valid || dt < .0001 || dt > .02) {
      valid=true; velocity=next_velocity; acceleration=0.; return 0.;
    }
    const double derivative=std::clamp((next_velocity-velocity)/dt,-limit,limit);
    acceleration += (1.-std::exp(-dt/filter))*(derivative-acceleration);
    velocity=next_velocity;
    return acceleration;
  }
};

// Position feedforward for the firmware's inner position servo. Both offsets
// share the remaining actuator slew budget after the nominal reference step.
// This does not alter motor feedback, the trajectory, or its timestamps.
inline FirmwarePositionCompensation firmware_position_compensation(
  FirmwarePositionCompensation previous, double reference_before, double reference,
  double velocity, double measured, double dt, double max_velocity,
  double lower, double upper, double horizon, double lead_limit, double lead_rate,
  double integral_gain, double integral_limit, double integral_rate, double deadband,
  double acceleration=0., double acceleration_scale=0., double position_feedback=0.,
  double friction_position=0., double spatial_position=0., double position_dither=0.)
{
  for (double value : {previous.lead, previous.integral, reference_before, reference,
      velocity, measured, dt, max_velocity, lower, upper, horizon, lead_limit,
      lead_rate, integral_gain, integral_limit, integral_rate, deadband, acceleration, acceleration_scale, position_feedback, friction_position, spatial_position, position_dither})
    if (!std::isfinite(value)) throw std::invalid_argument("Nonfinite firmware compensation input");
  if (max_velocity <= 0. || lower >= upper || reference < lower || reference > upper ||
      horizon < 0. || lead_limit <= 0. || lead_rate <= 0. || integral_gain < 0. ||
      integral_limit <= 0. || integral_rate <= 0. || acceleration_scale < 0. || acceleration_scale > 1. ||
      (acceleration_scale > 0. && std::abs(acceleration) > 2.5) || std::abs(position_feedback) > .002 || std::abs(friction_position) > .002 || std::abs(spatial_position) > .002 || std::abs(position_dither) > .0005)
    throw std::invalid_argument("Invalid firmware compensation bounds");
  auto next = previous;
  const double effective_lead_limit = horizon > 0. ? lead_limit : 0.;
  const double effective_integral_limit = integral_gain > 0. ? integral_limit : 0.;
  if (dt >= .0001 && dt <= .02) {
    double budget = std::max(0., max_velocity - std::abs(reference - reference_before) / dt);
    const double desired = std::clamp(horizon * velocity +
      .5 * acceleration_scale * horizon * horizon * acceleration + position_feedback + friction_position + spatial_position + position_dither,
      -effective_lead_limit, effective_lead_limit);
    const double step = std::min(budget, lead_rate) * dt;
    next.lead += std::clamp(desired - next.lead, -step, step);
    budget = std::max(0., budget - std::abs(next.lead - previous.lead) / dt);
    if (budget > 0. && integral_gain > 0.) next.integral = position_integral(
      previous.integral, reference - measured, dt, integral_gain, integral_limit,
      std::min(budget, integral_rate), deadband);
  }
  // Project the summed actuator target at model limits and reversals. The final
  // actuator displacement, including both offsets, remains rate bounded even
  // when projection must redistribute the offsets close to a joint limit.
  const double travel = max_velocity * std::clamp(dt, 0., .05);
  const double old_target = reference_before + previous.lead + previous.integral;
  const double capacity = effective_lead_limit + effective_integral_limit;
  const double low = std::max({-capacity, lower - reference, old_target - travel - reference});
  const double high = std::min({capacity, upper - reference, old_target + travel - reference});
  if (low > high + 1e-12) throw std::runtime_error("Firmware compensation has no bounded target");
  const double total = std::clamp(next.lead + next.integral, low, std::max(low, high));
  next.integral = std::clamp(next.integral,
    std::max(-effective_integral_limit, total - effective_lead_limit),
    std::min(effective_integral_limit, total + effective_lead_limit));
  next.lead = total - next.integral;
  return next;
}

}  // namespace piper_control
