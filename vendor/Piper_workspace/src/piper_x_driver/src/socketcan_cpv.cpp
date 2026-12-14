#include "piper_x_driver/socketcan_arm.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace piper_x_driver {
namespace {
double wall_seconds() {
  return std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
}
}

void validate_cpv_gain_change(const std::string & parameter, int joint,
    double expected, double requested) {
  // Diagnostic bounds, not vendor-certified tuning limits. Position P and velocity PI
  // gains, exact wire units, one <=25% reduction or reciprocal increase.
  if(parameter!="ki" && parameter!="kp" && parameter!="pp")
    throw std::invalid_argument("CPV maintenance only supports pp/kp/ki gains");
  // A real single844 write was read back as843. Allow only its exact return
  // to the previously confirmed1125, with PP500/Kp125 checked fresh below.
  // This does not authorize a new843 reduction or relax any hold observation.
  if(parameter=="ki" && joint==4 && expected==8.43 && requested==11.25)return;
  const double low=parameter=="ki" ? (joint==4 ? 8.44 : 15.) : parameter=="pp" ? 2. : .2;
  // J4-only finite position-loop identification may step 6.25 <-> 8.33.
  // Retain the per-transaction ratio and all other axes' original bounds.
  const double high=parameter=="ki" ? 80. : parameter=="pp" ? (joint==4 ? 8.33 : 6.25) : 2.;
  if(joint<1 || joint>6 || !std::isfinite(expected) || !std::isfinite(requested) ||
      expected<low || expected>high || requested<low || requested>high ||
      std::min(expected,requested)<.75*std::max(expected,requested)-1e-10 ||
      std::abs(expected*100.-std::round(expected*100.))>1e-8 ||
      std::abs(requested*100.-std::round(requested*100.))>1e-8)
    throw std::invalid_argument("CPV gain requires axis1..6, exact0.01 units, bounded range and step");
}

void validate_cpv_velocity_gain_change(const std::string & parameter, int joint,
    double expected, double requested) {
  if(parameter!="ki" && parameter!="kp")
    throw std::invalid_argument("Velocity gain interface only supports kp/ki");
  validate_cpv_gain_change(parameter,joint,expected,requested);
}

void validate_cpv_ki_change(int joint, double expected, double requested) {
  validate_cpv_velocity_gain_change("ki",joint,expected,requested);
}

void validate_cpv_profile_velocity_change(int joint, double expected, double requested) {
  // Profile parameter vv, not a persistent velocity command (sp). The upper
  // diagnostic bound is the previously read factory value, not a speed guarantee.
  if(joint<1 || joint>6 || !std::isfinite(expected) || !std::isfinite(requested) ||
      expected<.05 || expected>.4 || requested<.05 || requested>.4 ||
      std::abs(expected*1000.-std::round(expected*1000.))>1e-8 ||
      std::abs(requested*1000.-std::round(requested*1000.))>1e-8)
    throw std::invalid_argument("CPV profile velocity requires axis1..6 and exact0.001 units in[0.05,0.4]rad/s");
}

CpvKiTransactionResult SocketCanArm::tune_cpv_ki_held(int joint, double expected,
    double requested, std::shared_ptr<const detail::JointHoldGeometry> geometry) {
  return tune_cpv_velocity_gain_held(joint,"ki",expected,requested,std::move(geometry));
}

void validate_cpv_profile_acceleration_change(const std::string & parameter,
    int joint, double expected, double requested) {
  // Explicit profile parameters, not position/velocity targets or motor gains.
  // Bounds cover previously read 2.5 and 10 rad/s^2 configurations; they do not
  // establish a physical acceleration limit for streamed CPV positions.
  if ((parameter!="ac" && parameter!="dc") || joint<1 || joint>6 ||
      !std::isfinite(expected) || !std::isfinite(requested) ||
      expected<2.5 || expected>10. || requested<2.5 || requested>10. ||
      std::abs(expected*100.-std::round(expected*100.))>1e-8 ||
      std::abs(requested*100.-std::round(requested*100.))>1e-8)
    throw std::invalid_argument("CPV profile acceleration requires ac/dc, axis1..6 and exact0.01 units in[2.5,10]rad/s2");
}

CpvKiTransactionResult SocketCanArm::tune_cpv_velocity_gain_held(int joint,
    const std::string & parameter, double expected, double requested,
    std::shared_ptr<const detail::JointHoldGeometry> geometry) {
  try { validate_cpv_velocity_gain_change(parameter,joint,expected,requested); }
  catch(const std::exception & e) { CpvKiTransactionResult r; r.error=e.what(); return r; }
  return tune_cpv_gain_held(joint,parameter,expected,requested,std::move(geometry));
}

CpvKiTransactionResult SocketCanArm::tune_cpv_gain_held(int joint,
    const std::string & parameter, double expected, double requested,
    std::shared_ptr<const detail::JointHoldGeometry> geometry) {
  try { validate_cpv_gain_change(parameter,joint,expected,requested); }
  catch(const std::exception & e) { CpvKiTransactionResult r; r.error=e.what(); return r; }
  return change_cpv_parameter_held(joint,parameter,expected,requested,std::move(geometry));
}

CpvKiTransactionResult SocketCanArm::set_cpv_profile_velocity_held(int joint,
    double expected, double requested, std::shared_ptr<const detail::JointHoldGeometry> geometry) {
  try { validate_cpv_profile_velocity_change(joint,expected,requested); }
  catch(const std::exception & e) { CpvKiTransactionResult r; r.error=e.what(); return r; }
  return change_cpv_parameter_held(joint,"vv",expected,requested,std::move(geometry));
}

CpvKiTransactionResult SocketCanArm::set_cpv_profile_acceleration_held(int joint,
    const std::string & parameter, double expected, double requested,
    std::shared_ptr<const detail::JointHoldGeometry> geometry) {
  try { validate_cpv_profile_acceleration_change(parameter,joint,expected,requested); }
  catch(const std::exception & e) { CpvKiTransactionResult r; r.error=e.what(); return r; }
  return change_cpv_parameter_held(joint,parameter,expected,requested,std::move(geometry));
}

CpvKiTransactionResult SocketCanArm::restore_cpv_j4_kp195_held(
    std::shared_ptr<const detail::JointHoldGeometry> geometry) {
  return change_cpv_parameter_held(4,"kp",1.95,1.56,std::move(geometry),false,true);
}

CpvKiTransactionResult SocketCanArm::reduce_cpv_j4_kp156_held(
    std::shared_ptr<const detail::JointHoldGeometry> geometry) {
  return change_cpv_parameter_held(4,"kp",1.56,1.25,std::move(geometry),false,true);
}

CpvKiTransactionResult SocketCanArm::restore_cpv_j4_pp625_held(
    std::shared_ptr<const detail::JointHoldGeometry> geometry) {
  return change_cpv_parameter_held(4,"pp",6.25,5.,std::move(geometry),false,true);
}

CpvKiTransactionResult SocketCanArm::restore_cpv_j4_ki900_held(
    std::shared_ptr<const detail::JointHoldGeometry> geometry) {
  return change_cpv_parameter_held(4,"ki",9.,11.25,std::move(geometry),true);
}

CpvKiTransactionResult SocketCanArm::restore_cpv_j4_low_ki_held(
    std::shared_ptr<const detail::JointHoldGeometry> geometry) {
  return change_cpv_parameter_held(4,"ki",11.25,15.,std::move(geometry),true);
}

CpvKiTransactionResult SocketCanArm::change_cpv_parameter_held(int joint,
    const std::string & parameter, double expected, double requested,
    std::shared_ptr<const detail::JointHoldGeometry> geometry, bool low_ki_restoration, bool pp_restoration) {
  CpvKiTransactionResult result;
  result.low_ki_restoration=low_ki_restoration;result.pp_restoration=pp_restoration && parameter=="pp";
  result.kp_restoration=pp_restoration && parameter=="kp";
  try {
    const bool ki900_restoration=low_ki_restoration && joint==4 && parameter=="ki" && expected==9. && requested==11.25;
    const bool kp156_reduction=pp_restoration && parameter=="kp" && expected==1.56 && requested==1.25;
    if(pp_restoration && (low_ki_restoration || joint!=4 || !((parameter=="pp" && expected==6.25 && requested==5.) || (parameter=="kp" && expected==1.95 && requested==1.56) || kp156_reduction)))
      throw std::invalid_argument("Recovery only fixed J4 PP625/Kp195 or Kp156to125 atPP5Ki20");
    if(low_ki_restoration && !ki900_restoration && (joint!=4 || parameter!="ki" || expected!=11.25 || requested!=15.))
      throw std::invalid_argument("Low Ki recovery is only J4 11.25 to15 at PP5/Kp1.56");
    if(parameter=="vv") validate_cpv_profile_velocity_change(joint,expected,requested);
    else if(parameter=="ac" || parameter=="dc") validate_cpv_profile_acceleration_change(parameter,joint,expected,requested);
    else validate_cpv_gain_change(parameter,joint,expected,requested);
    const double units=parameter=="vv" ? 1000. : 100.;
    if(!geometry) throw std::invalid_argument("CPV gain requires frozen holding geometry");
    require_control();
    std::lock_guard<std::mutex> tx_lock(tx_mu_);
    if (access_ != Access::Control || !cpv_joint_stream_ || current_mode_ != "standby")
      throw std::runtime_error("CPV gain maintenance requires a standalone exclusive owner before any motion command");
    uint64_t foreign_revision; uint32_t dropped;
    { std::lock_guard<std::mutex> lock(rx_mu_); foreign_revision=foreign_actuator_revision_; dropped=rx_dropped_; }
    const auto clock_start=std::chrono::steady_clock::now(); const double wall_start=wall_seconds();
    const size_t axis=static_cast<size_t>(joint-1);
    result.requested_raw=static_cast<int32_t>(std::llround(requested*units));
    auto sample=snapshot();
    result.initial_feedback=sample;result.initial_snapshot_time=wall_seconds();
    if (!sample.motor_position || !sample.status) throw std::runtime_error("Missing CPV holding feedback");
    const auto initial=sample;
    Vec6 lo=*sample.motor_position, hi=lo;
    auto guard=[&](bool require_all_component_freshness=true) {
      require_control();
      if(std::abs(wall_seconds()-wall_start-std::chrono::duration<double>(std::chrono::steady_clock::now()-clock_start).count())>.005)
        throw std::runtime_error("Clock discontinuity during CPV parameter transaction");
      const auto s=snapshot();
      result.last_feedback=s;result.last_snapshot_time=wall_seconds();
      { std::lock_guard<std::mutex> lock(rx_mu_);
        if (foreign_actuator_revision_!=foreign_revision || rx_dropped_!=dropped)
          throw std::runtime_error("Foreign actuator command during CPV parameter transaction"); }
      if (!s.motor_position || !s.position || !s.status || !s.has_velocity_torque ||
          !fresh(s.motor_age,.025) || (require_all_component_freshness && !fresh(s.age,.2)) || s.age[4]>.025 ||
          s.status->ctrl_mode!=initial.status->ctrl_mode ||
          (s.status->ctrl_mode!=0 && s.status->ctrl_mode!=1) ||
          s.status->mode_feedback!=5 || s.status->arm_status || s.status->err_code ||
          s.status->teach_status==1 || s.status->motion_status ||
          s.physical_teach_generation!=initial.physical_teach_generation)
        throw std::runtime_error("CPV parameter transaction lost fresh healthy holding mode");
      for(size_t i=0;i<6;++i) {
        if(!s.enabled[i] || s.age[i/2]>.025 || std::abs((*s.position)[i])<.006 ||
            std::abs((*s.position)[i]-(*s.motor_position)[i])>.05 || !std::isfinite((*s.motor_position)[i]) ||
            !std::isfinite(s.velocity[i]) || std::abs(s.velocity[i])>(ki900_restoration ? detail::JointHoldObservation::ki900_restore_speed_bounds[i] : pp_restoration ? detail::JointHoldObservation::pp_restore_speed_bounds[i] : detail::JointHoldObservation::cpv_speed_bounds[i]))
          throw std::runtime_error("CPV parameter transaction joint feedback/velocity bound");
        lo[i]=std::min(lo[i],(*s.motor_position)[i]);hi[i]=std::max(hi[i],(*s.motor_position)[i]);
        if(hi[i]-lo[i]>.004+1e-12) throw std::runtime_error("CPV parameter transaction joint displacement bound");
      }
      if(geometry->span_bound(lo,hi)>.002 || geometry->tcp_speed(*s.motor_position,s.velocity)>(ki900_restoration ? detail::JointHoldObservation::ki900_restore_tcp_speed : pp_restoration ? .2 : .1))
        throw std::runtime_error("CPV parameter transaction TCP envelope exceeded");
      return s;
    };
    auto observe_hold=[&] {
      detail::JointHoldObservation observation(5,geometry,low_ki_restoration,pp_restoration,ki900_restoration);
      const auto start=std::chrono::steady_clock::now();
      while(!observation.complete()) {
        if(std::chrono::steady_clock::now()-start>std::chrono::milliseconds(180))
          throw std::runtime_error("CPV fixed holding observation incomplete");
        observation.observe(guard(),wall_seconds());
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
      }
      observation.require_current(guard(),wall_seconds());
    };
    // A cold transport may finish its firmware query with staggered low-rate
    // driver frames older than 200 ms, even while all motor/status frames are
    // current. Wait for fresh complete evidence BEFORE the fixed hold window.
    // No quiet-speed-window search, relaxed freshness threshold or CAN write.
    result.phase="await_initial_driver_feedback";
    const auto warmup_start=std::chrono::steady_clock::now();
    while(true) {
      const auto s=guard(false);
      result.initial_wait_s=std::chrono::duration<double>(std::chrono::steady_clock::now()-warmup_start).count();
      if(fresh(s.age,.2)) break;
      if(result.initial_wait_s>=.5) throw std::runtime_error("Complete driver feedback did not refresh within 500 ms");
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    result.phase="initial_fixed_hold";observe_hold();
    auto query=[&](const std::string & key) {
      guard();
      const auto deadline=std::chrono::steady_clock::now()+std::chrono::milliseconds(150);
      RawCanFrame request;request.can_id=0x180+joint;request.dlc=7;
      request.data[0]='r';request.data[1]=key[0];request.data[2]=key[1];
      const double after=wall_seconds();
      send_frames_batch(&request,1,true);wait_for_tx_confirmation(deadline);
      while(std::chrono::steady_clock::now()<deadline) {
        guard();
        { std::lock_guard<std::mutex> lock(rx_mu_);
          const auto stamp=key=="ac" ? cpv_ac_stamp_[axis] : key=="dc" ? cpv_dc_stamp_[axis] : key=="vv" ? cpv_vv_stamp_[axis] : key=="ki" ? cpv_ki_stamp_[axis] : key=="kp" ? cpv_kp_stamp_[axis] : cpv_pp_stamp_[axis];
          if(stamp>=after && stamp<=wall_seconds()+.001)
            return key=="ac" ? cpv_ac_raw_[axis] : key=="dc" ? cpv_dc_raw_[axis] : key=="vv" ? cpv_vv_raw_[axis] : key=="ki" ? cpv_ki_raw_[axis] : key=="kp" ? cpv_kp_raw_[axis] : cpv_pp_raw_[axis]; }
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
      }
      throw std::runtime_error("Fresh CPV gain read response missing; no query retry");
    };
    if(pp_restoration) {
      result.phase="read_gain_restoration_context";
      result.context_ki_raw=query("ki");
      if(parameter=="pp")result.context_kp_raw=query("kp");
      else result.context_pp_raw=query("pp");
      if(result.context_ki_raw!=(kp156_reduction ? 2000 : 1500) || (parameter=="pp" ? result.context_kp_raw!=195 : result.context_pp_raw!=500))
        throw std::runtime_error("Restoration fresh PP/Kp/Ki context mismatch");
    }
    const bool wire_ki_restoration=joint==4 && parameter=="ki" && expected==8.43 && requested==11.25;
    if(wire_ki_restoration) {
      result.phase="read_wire_ki_restoration_context";
      result.context_pp_raw=query("pp");result.context_kp_raw=query("kp");
      if(result.context_pp_raw!=500 || result.context_kp_raw!=125)
        throw std::runtime_error("Wire843 restoration requires fresh J4 PP500/Kp125");
    }
    if(low_ki_restoration) {
      result.phase="read_restoration_context";
      result.context_pp_raw=query("pp");result.context_kp_raw=query("kp");
      if(result.context_pp_raw!=500 || result.context_kp_raw!=(ki900_restoration ? 195 : 156))
        throw std::runtime_error("Low Ki restoration PP/Kp fresh context mismatch");
    }
    result.phase="read_expected";result.before_raw=query(parameter);
    if(result.before_raw!=static_cast<int32_t>(std::llround(expected*units)))
      throw std::runtime_error("CPV gain expected value differs from fresh hardware readback");
    if(result.before_raw==result.requested_raw)
      throw std::invalid_argument("CPV gain unchanged; use a read-only query");
    // Re-establish the complete fixed observation after the read transaction.
    result.phase="pre_write_fixed_hold";observe_hold();guard();
    RawCanFrame write;write.can_id=0x180+joint;write.dlc=7;
    write.data[0]='w';write.data[1]=parameter[0];write.data[2]=parameter[1];
    for(int i=0;i<4;++i) write.data[3+i]=static_cast<uint8_t>(result.requested_raw>>(24-8*i));
    const auto deadline=std::chrono::steady_clock::now()+std::chrono::milliseconds(150);
    result.phase="write_once";result.write_attempted=true;result.write_time=wall_seconds();
    send_frames_batch(&write,1,true);wait_for_tx_confirmation(deadline);result.tx_confirmed=true;
    result.phase="acknowledgement";
    while(std::chrono::steady_clock::now()<deadline) {
      guard();
      { std::lock_guard<std::mutex> lock(rx_mu_);
        result.acknowledged=cpv_ack_stamp_[axis]>=result.write_time && cpv_ack_stamp_[axis]<=wall_seconds()+.001; }
      if(result.acknowledged) break;
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    // A missing ACK never causes a second write. An independent fresh read is
    // still useful, but a lost ACK remains a failed transaction in the result.
    result.phase="read_after";result.after_raw=query(parameter);result.readback_confirmed=result.after_raw==result.requested_raw;
    result.phase="post_write_fixed_hold";observe_hold();result.post_hold_confirmed=true;
    result.success=result.acknowledged && result.readback_confirmed;
    if(!result.success) result.error="CPV gain ACK or fresh readback mismatch; no write retry";
    if(result.success) result.phase="complete";
  } catch(const std::exception & e) { result.error=e.what(); }
  return result;
}
} // namespace piper_x_driver
