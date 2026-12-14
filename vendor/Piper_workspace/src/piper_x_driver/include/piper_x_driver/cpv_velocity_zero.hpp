#pragma once

#include "piper_x_driver/firmware_linear_hold.hpp"

namespace piper_x_driver {

// Finite first-stage diagnostic only. There is deliberately no velocity value
// argument: this API cannot transmit a nonzero CPV velocity reference.
struct CpvVelocityZeroResult {
  bool success{false}, mode_attempted{false}, mode_confirmed{false};
  bool zero_attempted{false}, zero_tx_confirmed{false}, zero_readback_confirmed{false};
  bool observation_complete{false}, position_restore_attempted{false};
  bool position_restore_tx_confirmed{false}, stationary_confirmed{false};
  bool cancellation_requested{false};
  double max_displacement_m{0.};
  Vec6 restored_motor_target{};
  std::string phase{"validation"}, failure_phase, error, cleanup_failure_phase, cleanup_error;
  std::optional<LinearHoldSample> initial, last;
  std::vector<LinearHoldSample> observations;
  std::vector<LinearHoldProbeResult::Event> events;
};

// Separate finite experiment, not a configurable velocity-stream interface.
// The timer is a host-side stop mechanism, not a firmware deadman guarantee.
struct CpvVelocityWrite {
  double write_unix{0.}, write_monotonic{0.}, source_unix{0.}, elapsed{0.};
  double measured_position{0.}, reference_position{0.}, source_reference_position{0.};
  double feedforward_velocity{0.}, correction_velocity{0.};
  double filtered_correction_velocity{0.}, correction_filter_time_s{0.};
  int32_t encoded_velocity{0}; bool tx_confirmed{false},acknowledged{false}; double acknowledgement_unix{0.},acknowledgement_received_monotonic{0.};
};
// Zero-only diagnostic for two non-gravity-dominant holding axes. No nonzero
// value, gain write, position target, or general streaming API is exposed.
struct CpvAuxiliaryZeroResult : CpvVelocityZeroResult {
  std::array<bool,6> attempted{}, transmitted{}, acknowledged{}, response_received{};
  Vec6 zero_write_unix{}, response_unix{};
  std::array<int32_t,6> measured_velocity_raw{};
  std::array<size_t,6> fixed_window_counts{};
  double fixed_window_begin_unix{0.}, fixed_window_end_unix{0.};
  bool zero_retained{false};
};

struct CpvVelocityPulseResult : CpvVelocityZeroResult {
  bool smooth_trajectory{false}, smooth_reference_complete{false};
  bool retain_zero_requested{false}, zero_hold_retained{false};
  double zero_hold_retained_unix_s{0.};
  Vec6 retained_zero_motor_reference{};
  bool reference_ack_waiting{false}, final_reference_acknowledged{false};
  size_t final_zero_reference_coalesced_count{0};
  double first_final_zero_coalesced_elapsed{0.};
  bool reference_ack_failed{false}, ack_abort_retention_attempted{false};
  bool ack_abort_post_zero_ack_observed{false}, ack_abort_zero_retained{false};
  std::string ack_abort_retention_error;
  double reference_ack_wait_max_gap_s{0.}, last_reference_write_gap_s{0.};
  double reference_start_unix{0.}, reference_start_monotonic{0.}, reference_origin{0.},reference_displacement_rad{-.01};
  Vec6 reference_motor_seed{};
  std::vector<CpvVelocityWrite> velocity_writes;
  bool existing_cpv_entry{false}, existing_cpv_entry_confirmed{false};
  bool pulse_attempted{false}, pulse_tx_confirmed{false}, pulse_readback_confirmed{false};
  bool pulse_stop_attempted{false}, pulse_stop_tx_confirmed{false};
  bool pulse_stop_readback_confirmed{false}, pulse_observation_complete{false};
  double pulse_start_monotonic_s{0.}, pulse_stop_monotonic_s{0.}, pulse_stop_unix_s{0.};
  // ASP is measured velocity feedback; matching the command is diagnostic only.
  bool pulse_command_acknowledged{false}, pulse_query_attempted{false};
  bool pulse_feedback_received{false}, pulse_motor_coverage_confirmed{false};
  bool pulse_stop_query_attempted{false}, pulse_stop_feedback_received{false};
  int32_t pulse_feedback_raw{0}, pulse_stop_feedback_raw{0};
  double pulse_feedback_unix_s{0.}, pulse_ack_unix_s{0.}, pulse_query_unix_s{0.};
  double pulse_query_monotonic_s{0.}, pulse_stop_feedback_unix_s{0.};
  bool initial_zero_feedback_received{false}, initial_zero_feedback_near_zero{false};
  int32_t initial_zero_feedback_raw{0};
  bool initial_zero_recheck_attempted{false};
  bool initial_zero_command_acknowledged{false},initial_zero_bounded_baseline_confirmed{false};
  double initial_baseline_begin_unix_s{0},initial_baseline_end_unix_s{0},initial_baseline_max_displacement_m{0},initial_baseline_peak_tcp_m_s{0};
  int32_t initial_zero_first_feedback_raw{0};
  double initial_zero_first_feedback_unix_s{0},initial_zero_feedback_unix_s{0},initial_zero_query_unix_s{0};
  bool pulse_stop_feedback_near_zero{false}, pulse_stop_command_acknowledged{false};
  double pulse_velocity_rad_s{.01};
  bool zero_dwell_requested{false}, zero_dwell_attempted{false}, zero_dwell_complete{false};
  bool zero_dwell_j4_quiet{false};
  double zero_dwell_begin_unix_s{0.},zero_dwell_end_unix_s{0.},zero_dwell_requested_s{0.};
  std::array<size_t,6> zero_dwell_counts{};
  Vec6 zero_dwell_peak_velocity{};
  std::array<size_t,6> pulse_counts{};
  std::string pulse_stop_error;
};

namespace detail {
// Only suppress a redundant final SP0 after the complete reference's required
// >=.98s write was TX/ACK confirmed. The caller still checks fresh feedback,
// owner, cancellation and the unchanged20ms write gap on every observation.
// This is not acknowledgement for a new write and never delays the1s timer.
inline bool coalesce_final_confirmed_zero(const CpvVelocityWrite & last,
    const CpvVelocityWrite & next) {
  return last.tx_confirmed && last.acknowledged && last.encoded_velocity==0 &&
    next.encoded_velocity==0 && last.elapsed>=.98 && last.elapsed<1. &&
    next.elapsed>=last.elapsed && next.elapsed<1. &&
    next.write_monotonic>=last.write_monotonic &&
    next.write_monotonic-last.write_monotonic<=.020001;
}
// Local to one finite reference. It filters only the position correction;
// the independent zero timer never passes through this state.
class CpvCorrectionFilter20 {
public:
  double advance(double input, double stamp) {
    if(!std::isfinite(input) || !std::isfinite(stamp) || stamp<0.)
      throw std::invalid_argument("Finite correction/filter clock required");
    if(!ready_) {value_=input;stamp_=stamp;ready_=true;return value_;}
    const double dt=stamp-stamp_;
    if(dt<=0. || dt>.020001)
      throw std::invalid_argument("Correction filter requires original bounded write clock");
    value_+=(-std::expm1(-dt/.020))*(input-value_);
    stamp_=stamp;
    return value_;
  }
private:
  bool ready_{false};
  double value_{0.},stamp_{0.};
};
// Fixed signed10/20/40/60mrad quintic in0.6s, then0.4s endpoint correction.
inline std::array<double,2> cpv_j4_smooth_reference(double origin,double elapsed,double displacement=-.01) {
  if(!std::isfinite(origin) || !std::isfinite(elapsed) || (displacement!=-.01 && displacement!=.01 && displacement!=-.02 && displacement!=.02 && displacement!=-.04 && displacement!=.04 && displacement!=-.06 && displacement!=.06))throw std::invalid_argument("Finite CPV reference required");
  const double u=std::clamp(elapsed/.6,0.,1.);
  const double blend=u*u*u*(10.+u*(-15.+6.*u));
  const double velocity=(elapsed>0. && elapsed<.6)?displacement/.6*30.*u*u*(1.-u)*(1.-u):0.;
  return {{origin+displacement*blend,velocity}};
}
inline int32_t cpv_j4_smooth_velocity(double origin,double elapsed,double source_elapsed,double measured,double displacement=-.01,bool lead40=false,bool lead60=false,double position_gain=10.,bool ff115=false,bool lead30=false) {
  if(lead30 && !(std::abs(displacement)==.06 && lead40 && lead60 && position_gain==20. && ff115))throw std::invalid_argument("Lead30 only exact60mrad FF115/P20 finite comparison");
  if(!std::isfinite(measured) || source_elapsed>elapsed || elapsed-source_elapsed>.020001 || elapsed<0. || elapsed>=1.)
    throw std::invalid_argument("Fresh source-clock CPV smooth input required");
  if((position_gain!=10. && position_gain!=15. && position_gain!=20.) || (position_gain!=10. && !lead60))throw std::invalid_argument("Explicit position gain10 or finite40mrad lead60 gain15/20 required");
  if(ff115 && (!lead60 || position_gain!=20.))throw std::invalid_argument("FF115 requires finite40mrad lead60 P20 scope");
  if(std::abs(displacement)==.06 && !(lead40 && lead60 && position_gain==20. && ff115))throw std::invalid_argument("Exact60mrad requires FF115 P20 lead60");
  if(lead60 && (!lead40 || (std::abs(displacement)!=.04 && std::abs(displacement)!=.06)))throw std::invalid_argument("Lead60 requires exact40mrad scope");
  if((lead40 && std::abs(displacement)!=.02 && std::abs(displacement)!=.04 && std::abs(displacement)!=.06) || (!lead40 && std::abs(displacement)==.04))throw std::invalid_argument("Lead40 requires exact20/40mrad reference;40mrad requires lead40");
  const auto now=cpv_j4_smooth_reference(origin,elapsed+(lead30?.03:lead60?.06:lead40?.04:0.),displacement), past=cpv_j4_smooth_reference(origin,source_elapsed,displacement);
  const double cap=std::abs(displacement)==.06?.30:std::abs(displacement)==.04?.20:std::abs(displacement)==.02?.12:.08;
  return int32_t(std::llround(1000.*std::clamp((ff115?1.15:1.)*now[1]+position_gain*(past[0]-measured),-cap,cap)));
}
inline RawCanFrame cpv_j4_zero_velocity(bool query = false) {
  RawCanFrame f; f.can_id=0x184; f.dlc=7;
  f.data[0]=query?'r':'w'; f.data[1]='s'; f.data[2]='p';
  return f;
}
inline RawCanFrame cpv_j4_smooth_velocity_frame(int32_t raw, bool double_displacement=false, bool forty_displacement=false,bool sixty_displacement=false) {
  if(sixty_displacement && !(forty_displacement && double_displacement))throw std::invalid_argument("Explicit60mrad frame scope required");
  if(forty_displacement && !double_displacement)throw std::invalid_argument("Explicit40mrad frame scope required");
  const int32_t cap=sixty_displacement?300:forty_displacement?200:double_displacement?120:80;
  if(raw < -cap || raw > cap)throw std::invalid_argument("Finite CPV smooth velocity cap exceeded");
  auto f=cpv_j4_zero_velocity();const auto value=uint32_t(raw);
  f.data[3]=uint8_t(value>>24);f.data[4]=uint8_t(value>>16);f.data[5]=uint8_t(value>>8);f.data[6]=uint8_t(value);
  return f;
}
inline RawCanFrame cpv_j4_finite_velocity_pulse(int32_t raw = 10) {
  if(raw!=10 && raw!=40 && raw!=-40)throw std::invalid_argument("Only fixed CPV J4 +010/+040/-040 encodings exist");
  auto f=cpv_j4_zero_velocity();
  const auto value=uint32_t(raw);
  f.data[3]=uint8_t(value>>24);f.data[4]=uint8_t(value>>16);
  f.data[5]=uint8_t(value>>8);f.data[6]=uint8_t(value); // Fixed signed big-endian SP, 250ms.
  return f;
}
}
}  // namespace piper_x_driver
