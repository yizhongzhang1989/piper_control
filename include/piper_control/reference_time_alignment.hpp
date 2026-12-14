#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <cmath>
#include <cstdint>

namespace piper_control {

// Optional control reconstruction, not a measured pose or an acceptance
// reference. Each joint keeps its measured value and receive time. Only the
// nominal reference is interpolated, between two known control-cycle points.
// The right endpoint may be the current validated, not-yet-written reference.
struct TimedReference {
  uint64_t sequence{0};
  double unix_time{0.}, monotonic_time{0.};
  std::array<double, 6> position{}, velocity{};
  // Optional component retained only for successfully written references.
  std::array<double, 6> joint_velocity_feedback_torque{};
  std::array<double, 6> reference_dynamics_torque{}, reference_acceleration{};
  // Observability only: the exact read snapshot and period used by a successful
  // write, not the newer measurement available at the later DDS publication.
  double sample_unix_time{0.}, control_period{0.};
  std::array<double, 6> motor_receive_unix{}, measured_position{}, measured_velocity{};
  std::array<double, 6> integral_torque{}, lead_torque{}, spatial_torque{}, cartesian_torque{};
  uint64_t control_epoch_first_sequence{0};
  std::array<double, 6> fixed_target_probe_torque{};
  double fixed_target_probe_elapsed{0.};
  std::array<double,6> firmware_feedback_reference{}, firmware_feedback_error{}, firmware_feedback_request{};
  bool firmware_feedback_alignment_ready{false};
  std::array<double,6> firmware_feedback_reference_velocity{}, firmware_feedback_velocity_error{};
  double j4_spatial_phase_position{0.}, j4_spatial_calculation_unix{0.};
  bool j4_spatial_motor_ready{false};
    double j3_spatial_phase_position{0.}, j3_spatial_calculation_unix{0.};
    bool j3_spatial_motor_ready{false};
  std::array<double, 6> motor{}, output{}, gravity{}, effort{};
};

struct ReferenceAlignment {
  bool ready{false};
  const char * reason{"inactive"};
  std::array<double, 6> position{}, velocity{}, age{};
  double maximum_bracket{0.};
};

template<size_t N>
ReferenceAlignment align_reference_at_motor_time(
    const std::array<TimedReference, N> & history, size_t count, size_t next,
    uint64_t first_sequence, const TimedReference & current,
    const std::array<double, 6> & source_time, bool previous_successful_write = false) {
  ReferenceAlignment result;
  auto fail = [&](const char * reason) { ReferenceAlignment out; out.reason=reason; return out; };
  if (count > N || next >= N || !count || !current.sequence ||
      !std::isfinite(current.unix_time) || !std::isfinite(current.monotonic_time) ||
      current.unix_time <= 0. || current.monotonic_time <= 0.) return fail("history_unavailable");
  for (size_t j=0; j<6; ++j) {
    const double age=current.unix_time-source_time[j];
    if (!std::isfinite(source_time[j]) || source_time[j]<=0. || age<0. || age>.02)
      return fail("source_age");
    result.age[j]=age;
    bool found=false;
    for (size_t n=0; n<count; ++n) {
      const auto & a=history[(next+N-count+n)%N];
      const auto & b=n+1<count ? history[(next+N-count+n+1)%N] : current;
      if (a.sequence<first_sequence || source_time[j]<a.unix_time || source_time[j]>b.unix_time) continue;
      if (previous_successful_write && source_time[j]>=b.unix_time) continue;
      const double dt=b.unix_time-a.unix_time;
      const double mono_dt=b.monotonic_time-a.monotonic_time;
      if (!std::isfinite(dt) || !std::isfinite(mono_dt) || dt<=0. || dt>.02 ||
          mono_dt<=0. || std::abs(dt-mono_dt)>.001 || b.sequence!=a.sequence+1)
        return fail("reference_gap_or_clock");
      for (const double value : {a.position[j], b.position[j], a.velocity[j], b.velocity[j]})
        if (!std::isfinite(value)) return fail("nonfinite_reference");
      const double u=previous_successful_write ? 0. : (source_time[j]-a.unix_time)/dt;
      result.position[j]=a.position[j]+u*(b.position[j]-a.position[j]);
      result.velocity[j]=a.velocity[j]+u*(b.velocity[j]-a.velocity[j]);
      result.maximum_bracket=std::max(result.maximum_bracket,dt);
      found=true;
      break;
    }
    if (!found) return fail("source_unbracketed");
  }
  result.ready=true; result.reason=previous_successful_write ?
    "previous_successful_reference_at_each_motor_receive_time" : "linear_reference_at_each_motor_receive_time";
  return result;
}

}  // namespace piper_control
