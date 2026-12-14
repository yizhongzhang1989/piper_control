#include "piper_x_driver/socketcan_arm.hpp"
#include <chrono>
#include <thread>

namespace piper_x_driver {
namespace {
double linear_wall() {
  return std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
}
double linear_mono() {
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}
}

LinearHoldSample SocketCanArm::linear_sample() {
  LinearHoldSample o;const double before=linear_wall();o.feedback=snapshot();
  {
    std::lock_guard<std::mutex> lock(rx_mu_);o.unix_time=linear_wall();o.feedback.pose=pose_;
    if(has_joint_pair_[0] && has_joint_pair_[1] && has_joint_pair_[2]) {
      const double grip=o.feedback.position?(*o.feedback.position)[6]:0.;
      o.feedback.position=std::array<double,7>{{joint_pos_[0],joint_pos_[1],joint_pos_[2],joint_pos_[3],joint_pos_[4],joint_pos_[5],grip}};
    }
    for(size_t i=0;i<3;++i) {
      o.pose_stamp[i]=has_pose_part_[i]?pose_stamp_[i]:-1.;
      o.pose_age[i]=normalize_feedback_age(o.unix_time,o.pose_stamp[i]);
      o.fine_stamp[i]=has_joint_pair_[i]?joint_pair_stamp_[i]:-1.;
    }
  }
  for(double & age:o.feedback.age)if(age>=0.)age+=std::max(0.,o.unix_time-before);
  for(size_t i=0;i<6;++i)o.feedback.motor_age[i]=normalize_feedback_age(o.unix_time,o.feedback.motor_stamp[i]);
  for(size_t i=0;i<3;++i)o.feedback.age[i]=normalize_feedback_age(o.unix_time,o.fine_stamp[i]);
  return o;
}

LinearHoldProbeResult SocketCanArm::probe_firmware_linear_hold(
    std::shared_ptr<const detail::JointHoldGeometry> geometry,
    const std::function<bool()> & cancelled) {
  return probe_firmware_linear_impl(std::move(geometry),Vec3{},cancelled);
}

LinearHoldProbeResult SocketCanArm::probe_firmware_linear_step(
    std::shared_ptr<const detail::JointHoldGeometry> geometry, const Vec3 & displacement,
    const std::function<bool()> & cancelled) {
  detail::require_linear_step(displacement);
  return probe_firmware_linear_impl(std::move(geometry),displacement,cancelled);
}

LinearHoldProbeResult SocketCanArm::probe_firmware_linear_impl(
    std::shared_ptr<const detail::JointHoldGeometry> geometry, const Vec3 & displacement,
    const std::function<bool()> & cancelled, bool bounded_standby_entry) {
  LinearHoldProbeResult result;
  result.bounded_standby_entry_requested=bounded_standby_entry;
  result.displacement_m=displacement;
  std::unique_lock<std::mutex> tx_lock(tx_mu_);
  uint64_t foreign_revision=0;
  uint32_t dropped=0;
  const double clock_offset=linear_wall()-linear_mono();
  auto read=[&]() {
    auto o=linear_sample();result.last=o;
    if(result.observations.size()<(bounded_standby_entry?4000u:2000u))result.observations.push_back(o);
    return o;
  };
  auto ownership=[&]() {
    require_control();
    std::lock_guard<std::mutex> lock(rx_mu_);
    if(foreign_actuator_revision_!=foreign_revision || rx_dropped_!=dropped)
      throw std::runtime_error("Linear hold probe lost exclusive CAN or complete receive evidence");
    if(std::abs(linear_wall()-linear_mono()-clock_offset)>.005)
      throw std::runtime_error("Linear hold probe clock offset changed");
  };
  auto check_cancel=[&]() {
    if(cancelled && cancelled()) throw std::runtime_error("Linear hold probe cancelled");
  };
  auto send=[&](const std::string & phase,const RawCanFrame * frames,size_t count,bool drain_prior=true) {
    result.phase=phase;
    ownership();
    result.events.push_back({phase,linear_wall(),false});
    const auto deadline=std::chrono::steady_clock::now()+std::chrono::milliseconds(100);
    if(drain_prior) wait_for_tx_confirmation(deadline);
    send_frames_batch(frames,count,true);
    wait_for_tx_confirmation(deadline);
    result.events.back().tx_confirmed=true;
  };
  auto sleep=[](){std::this_thread::sleep_for(std::chrono::milliseconds(5));};
  try {
    if(!geometry || access_!=Access::Control || current_mode_!="standby" ||
        cpv_joint_stream_ || direct_joint_stream_ || !tx_confirmation_supported_)
      throw std::invalid_argument("Linear hold probe requires standalone exclusive ordinary owner, geometry and native TX echo");
    require_control();
    {std::lock_guard<std::mutex> lock(rx_mu_);foreign_revision=foreign_actuator_revision_;dropped=rx_dropped_;}
    result.phase="passive_initial_refresh";
    const double refresh_end=linear_mono()+.5;
    LinearHoldSample first;
    while(true) {
      ownership();check_cancel();first=read();
      try {
        if(bounded_standby_entry) {
          detail::require_linear_hold_feedback(first);
          if(first.feedback.status->ctrl_mode!=0 || first.feedback.status->mode_feedback!=0)
            throw std::runtime_error("Bounded L entry requires existing ctrl0/mode0 standby");
        }else detail::require_linear_hold_entry(first);
        break;
      }
      catch(const std::exception &) {if(linear_mono()>=refresh_end) throw;}
      sleep();
    }
    result.initial=first;
    std::optional<detail::LinearRecoveryObservation> bounded;
    if(bounded_standby_entry) {
      bounded.emplace(*geometry);bounded->observe(first,0);
      result.phase="fixed_five_second_bounded_standby_entry";
      const double deadline=linear_mono()+5.1;
      while(!bounded->complete()) {
        if(linear_mono()>deadline)throw std::runtime_error("Bounded standby entry fixed five-second proof incomplete");
        ownership();check_cancel();sleep();bounded->observe(read(),0);
      }
      result.bounded_standby_entry_confirmed=true;
      result.entry_strict_stationary_confirmed=bounded->strict_velocity();
    }else {
    detail::require_linear_hold_envelope(first,first,*geometry);
    result.phase="fixed_stationary_entry";
    Vec6 lo=*first.feedback.motor_position,hi=lo;
    Vec6 previous_stamp{};std::array<size_t,6> counts{};
    const double entry_begin=linear_mono();
    while(linear_mono()-entry_begin<.12 || *std::min_element(counts.begin(),counts.end())<10) {
      if(linear_mono()-entry_begin>.2) throw std::runtime_error("Linear hold entry lacks complete fixed-window motor samples");
      ownership();check_cancel();const auto o=read();detail::require_linear_hold_entry(o);
      if(o.feedback.physical_teach_generation!=first.feedback.physical_teach_generation ||
          o.feedback.status->ctrl_mode!=first.feedback.status->ctrl_mode ||
          o.feedback.status->mode_feedback!=first.feedback.status->mode_feedback)
        throw std::runtime_error("Linear hold entry physical ownership generation changed");
      for(size_t j=0;j<6;++j) {
        lo[j]=std::min(lo[j],(*o.feedback.motor_position)[j]);hi[j]=std::max(hi[j],(*o.feedback.motor_position)[j]);
        if(o.feedback.motor_stamp[j]>previous_stamp[j]) {++counts[j];previous_stamp[j]=o.feedback.motor_stamp[j];}
        if(hi[j]-lo[j]>.00101) throw std::runtime_error("Linear hold entry motor span exceeded one encoder step");
      }
      if(geometry->span_bound(lo,hi)>.00075) throw std::runtime_error("Linear hold entry combined TCP span exceeded budget");
      sleep();
    }
    result.entry_strict_stationary_confirmed=true;
    }
    check_cancel();ownership();const auto seed=read();
    if(bounded) {bounded->observe(seed,0);result.entry_strict_stationary_confirmed=bounded->strict_velocity();}
    else detail::require_linear_hold_entry(seed);
    if(seed.feedback.status->ctrl_mode!=first.feedback.status->ctrl_mode ||
        seed.feedback.status->mode_feedback!=first.feedback.status->mode_feedback ||
        seed.feedback.physical_teach_generation!=first.feedback.physical_teach_generation)
      throw std::runtime_error("Linear hold entry ownership changed before preload");
    // Same frozen firmware pose in both target batches. No model FK or motor
    // coordinates are substituted into the firmware Cartesian command.
    const auto target=encode_end_pose_ctrl(*seed.feedback.pose);
    send("preload_firmware_pose",target.data(),target.size());
    check_cancel();
    // Close the previous trajectory-control request (B1=0). This is neither
    // continue (B1=2) nor an electronic-stop reset (B0=2). A preceding terminate
    // request must not be left active while selecting a new finite L hold.
    // The measured current pose is already preloaded and the entry is static.
    const auto close_track_control=encode_motion_ctrl(0,0,0);
    send("close_previous_trajectory_control",&close_track_control,1);
    check_cancel();
    const auto selector=encode_mode_ctrl(1,2,1,0);
    result.mode_attempted=true;
    send("select_linear",&selector,1);
    current_mode_="linear";cached_speed_percent_=1;cached_move_mode_=2;cached_mit_mode_=0;
    send("repeat_preloaded_pose",target.data(),target.size());
    result.phase="linear_acknowledgement";
    const double acknowledge_begin=linear_mono(),ack_wall=linear_wall();
    while(linear_mono()-acknowledge_begin<.2) {
      ownership();check_cancel();const auto o=read();detail::require_linear_hold_envelope(first,o,*geometry);
      result.zero_hold_max_displacement_m=std::max(result.zero_hold_max_displacement_m,
        detail::linear_hold_displacement(first,o,*geometry));
      if(o.feedback.status->ctrl_mode==1 && o.feedback.status->mode_feedback==2 &&
          o.feedback.age[4]<o.unix_time-ack_wall) {result.mode_confirmed=true;break;}
      sleep();
    }
    if(!result.mode_confirmed) throw std::runtime_error("Firmware did not freshly acknowledge linear hold");
    result.phase="zero_displacement_observation";
    const double hold_end=linear_mono()+.5;
    while(linear_mono()<hold_end) {
      ownership();check_cancel();const auto o=read();detail::require_linear_hold_envelope(first,o,*geometry);
      if(o.feedback.status->ctrl_mode!=1 || o.feedback.status->mode_feedback!=2)
        throw std::runtime_error("Firmware left confirmed linear hold");
      result.zero_hold_max_displacement_m=std::max(result.zero_hold_max_displacement_m,
        detail::linear_hold_displacement(first,o,*geometry));
      sleep();
    }
    result.zero_hold_observation_complete=true;
    result.zero_hold_accuracy_passed=result.zero_hold_max_displacement_m<=.001;
    // Preserve the entire bounded zero-hold transient. Accuracy failure still
    // prevents the relative step; it never becomes a new accepted start pose.
    if(!result.zero_hold_accuracy_passed)
      throw std::runtime_error("Completed zero-displacement observation exceeded one-millimetre model acceptance; relative step not submitted");
    const bool step=std::any_of(displacement.begin(),displacement.end(),[](double v){return v!=0.;});
    if(step) {
      check_cancel();ownership();
      // The relative command is applied to the measured firmware flange pose,
      // while acceptance uses the separately frozen motor-feedback model.
      auto pose=*seed.feedback.pose;
      for(size_t i=0;i<3;++i)pose[i]+=displacement[i];
      const auto step_target=encode_end_pose_ctrl(pose);
      send("submit_relative_linear_step",step_target.data(),step_target.size());
      result.phase="relative_step_observation";
      const auto start=fast_fk_with_model(geometry->model,*first.feedback.motor_position,geometry->tool).centers[6];
      const double step_end=linear_mono()+5.;double settled=-1.;
      while(linear_mono()<step_end) {
        ownership();check_cancel();const auto o=read();
        detail::require_linear_hold_envelope(first,o,*geometry,true,displacement==Vec3{{.005,0.,0.}});
        if(o.feedback.status->ctrl_mode!=1 || o.feedback.status->mode_feedback!=2)
          throw std::runtime_error("Firmware left confirmed linear step ownership");
        const auto actual=fast_fk_with_model(geometry->model,*o.feedback.motor_position,geometry->tool).centers[6];
        result.endpoint_error_m=std::hypot(actual[0]-start[0]-displacement[0],
          actual[1]-start[1]-displacement[1],actual[2]-start[2]-displacement[2]);
        const bool at_endpoint=result.endpoint_error_m<=.001 && o.feedback.status->motion_status==0 &&
          std::all_of(o.feedback.velocity.begin(),o.feedback.velocity.end(),[](double v){return std::abs(v)<=.02;});
        if(!at_endpoint)settled=-1.;
        else if(settled<0.)settled=linear_mono();
        else if(linear_mono()-settled>=.15){result.endpoint_confirmed=true;break;}
        sleep();
      }
      if(!result.endpoint_confirmed)throw std::runtime_error("Linear step did not confirm one-millimetre endpoint within five seconds");
    }else result.endpoint_confirmed=true;
  } catch(const std::exception & e) {result.failure_phase=result.phase;result.error=e.what();}

  // Cleanup is required after any attempted mode selection, even cancellation.
  // Ordinary `mode(hold)` ends teaching recording and is NOT used here.
  if(result.mode_attempted) try {
    // A stop must still be attempted after stale feedback or an incomplete
    // previous batch. It never selects/reclaims a motion mode. The reservation,
    // physical button and observed foreign-writer checks still apply.
    ownership();
    const auto abort=encode_motion_ctrl(0,6,0);
    result.abort_attempted=true;send("terminate_planned_trajectory",&abort,1,false);result.abort_tx_confirmed=true;
    const double abort_wall=linear_wall(),deadline=linear_mono()+3.;
    double quiet_begin=-1.;Vec6 previous_stamp{};std::array<size_t,6> counts{};
    result.phase="fixed_raw_stationary_after_abort";
    while(linear_mono()<deadline) {
      ownership();const auto s=read();detail::require_linear_hold_feedback(s);
      // TX echo confirms transmission, not a fresh firmware response. Do not
      // classify the pre-abort snapshot as an ownership change during an
      // immediately cancelled mode transition.
      if(s.feedback.age[4]>=s.unix_time-abort_wall) {sleep();continue;}
      if(s.feedback.status->mode_feedback!=2)
        throw std::runtime_error("Linear firmware ownership changed during stop confirmation");
      // B4 means target reached, not moving. An aborted endpoint can remain
      // unreached forever; fresh ctrl0 acknowledges trajectory control standby.
      result.idle_confirmed=s.feedback.status->ctrl_mode==0;
      const bool quiet=result.idle_confirmed && std::all_of(s.feedback.velocity.begin(),s.feedback.velocity.end(),[](double v){return std::abs(v)<=.02;});
      if(!quiet) {quiet_begin=-1.;counts.fill(0);previous_stamp.fill(0.);}
      else {
        if(quiet_begin<0.) quiet_begin=linear_mono();
        bool skipped=false;
        for(size_t j=0;j<6;++j)
          if(previous_stamp[j]>0. && s.feedback.motor_stamp[j]-previous_stamp[j]>.015) skipped=true;
        if(skipped) {quiet_begin=linear_mono();counts.fill(0);previous_stamp.fill(0.);}
        for(size_t j=0;j<6;++j) if(s.feedback.motor_stamp[j]>previous_stamp[j]) {
          ++counts[j];previous_stamp[j]=s.feedback.motor_stamp[j];
        }
        if(linear_mono()-quiet_begin>=1. && *std::min_element(counts.begin(),counts.end())>=80) {
          result.stationary_confirmed=true;break;
        }
      }
      sleep();
    }
    if(!result.stationary_confirmed) throw std::runtime_error("Linear abort strict motor stop window not confirmed");
    const auto standby=encode_mode_ctrl(0,0,1,0);send("standby_after_confirmed_stop",&standby,1);
    const double standby_wall=linear_wall(),standby_end=linear_mono()+.2;
    while(linear_mono()<standby_end) {
      ownership();const auto s=read();detail::require_linear_hold_feedback(s);
      if(s.feedback.status->ctrl_mode==0 && s.feedback.status->mode_feedback==0 && s.feedback.age[4]<s.unix_time-standby_wall &&
          std::all_of(s.feedback.velocity.begin(),s.feedback.velocity.end(),[](double v){return std::abs(v)<=.02;})) {
        result.standby_confirmed=true;current_mode_="standby";break;
      }
      sleep();
    }
    if(!result.standby_confirmed) throw std::runtime_error("Linear hold standby acknowledgement missing");
  } catch(const std::exception & e) {result.cleanup_failure_phase=result.phase;result.cleanup_error=e.what();}
  result.success=result.error.empty() && result.cleanup_error.empty() && result.mode_confirmed && result.endpoint_confirmed &&
    result.abort_tx_confirmed && result.idle_confirmed && result.stationary_confirmed && result.standby_confirmed;
  result.phase=result.success?"complete":"failed";
  return result;
}

LinearHoldProbeResult SocketCanArm::probe_firmware_linear_step_from_bounded_standby(
    std::shared_ptr<const detail::JointHoldGeometry> geometry, const Vec3 & displacement,
    const std::function<bool()> & cancelled) {
  if(displacement!=Vec3{{.005,0.,0.}})
    throw std::invalid_argument("Bounded standby entry is reviewed only for one positive X five-millimetre step");
  return probe_firmware_linear_impl(std::move(geometry),displacement,cancelled,true);
}

LinearHoldProbeResult SocketCanArm::recover_bounded_linear_standby(
    std::shared_ptr<const detail::JointHoldGeometry> geometry,
    const std::function<bool()> & cancelled, bool close_terminated_control, bool terminated_linear_margin,
    bool terminated_origin_margin, bool terminated_auxiliary_margin) {
  LinearHoldProbeResult result;result.recovery_only=true;
  bool clear_attempted=false;
  std::unique_lock<std::mutex> tx_lock(tx_mu_);uint64_t foreign_revision=0;uint32_t dropped=0;
  const double offset=linear_wall()-linear_mono();
  auto read=[&](){auto o=linear_sample();result.last=o;if(result.observations.size()<2000)result.observations.push_back(o);return o;};
  auto own=[&](){require_control();std::lock_guard<std::mutex> lock(rx_mu_);
    if(foreign_actuator_revision_!=foreign_revision || rx_dropped_!=dropped || std::abs(linear_wall()-linear_mono()-offset)>.005)
      throw std::runtime_error("Bounded L recovery ownership, receive evidence or clock changed");};
  auto record_cancel=[&](){
    if(cancelled && cancelled() && !result.cancellation_requested) {
      result.cancellation_requested=true;result.failure_phase=result.phase;
      result.events.push_back({"cancellation_requested",linear_wall(),false});
    }
  };
  auto cancel=[&](){record_cancel();if(result.cancellation_requested)throw std::runtime_error("Bounded L recovery cancelled");};
  try {
    if((terminated_linear_margin && !close_terminated_control) || (terminated_origin_margin && !terminated_linear_margin) || (terminated_auxiliary_margin && !terminated_origin_margin))
      throw std::invalid_argument("Terminated L recovery margin requires explicit standby/close protocol");
    if(!geometry || access_!=Access::Control || current_mode_!="standby" || cpv_joint_stream_ || direct_joint_stream_ || !tx_confirmation_supported_)
      throw std::invalid_argument("Bounded L recovery requires exclusive ordinary owner, geometry and native TX echo");
    require_control();{std::lock_guard<std::mutex> lock(rx_mu_);foreign_revision=foreign_actuator_revision_;dropped=rx_dropped_;}
    result.phase="passive_recovery_refresh";const double refresh_end=linear_mono()+.5;LinearHoldSample first;
    while(true) {
      own();cancel();first=read();
      try {detail::require_linear_hold_feedback(first);
        const auto mode=first.feedback.status->mode_feedback;
        if(first.feedback.status->ctrl_mode!=0 ||
            (!(mode==2 || (close_terminated_control && (mode==0 || mode==6))) || (terminated_linear_margin && mode!=2)))
          throw std::runtime_error("Bounded recovery requires existing ctrl0 and an explicitly supported held mode; no mode reclaim");
        break;
      }catch(const std::exception &){if(linear_mono()>=refresh_end)throw;}
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    const auto initial_mode=first.feedback.status->mode_feedback;
    result.initial=first;detail::LinearRecoveryObservation observation(*geometry,terminated_linear_margin,terminated_origin_margin,terminated_auxiliary_margin);observation.observe(first,initial_mode);
    result.phase="fixed_five_second_bounded_recovery";const double fixed_end=linear_mono()+5.1;
    while(!observation.complete() && linear_mono()<fixed_end) {
      own();cancel();observation.observe(read(),initial_mode);std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    if(!observation.complete())throw std::runtime_error("Bounded L recovery fixed five-second evidence incomplete");
    result.position_hold_confirmed=true;result.idle_confirmed=true;
    own();cancel();observation.observe(read(),initial_mode);
    result.phase="standby_after_bounded_recovery";result.events.push_back({result.phase,linear_wall(),false});
    const auto frame=encode_mode_ctrl(0,0,1,0);const auto tx_deadline=std::chrono::steady_clock::now()+std::chrono::milliseconds(100);
    wait_for_tx_confirmation(tx_deadline);send_frames_batch(&frame,1,true);wait_for_tx_confirmation(tx_deadline);result.events.back().tx_confirmed=true;
    const double sent=linear_wall(),ack_end=linear_mono()+.2;
    while(linear_mono()<ack_end) {
      record_cancel();own();const auto o=read();detail::require_linear_hold_feedback(o);
      if(o.feedback.status->ctrl_mode!=0 || (o.feedback.status->mode_feedback!=0 && o.feedback.status->mode_feedback!=initial_mode))
        throw std::runtime_error("Bounded L recovery lost standby ownership");
      observation.observe(o,o.feedback.status->mode_feedback);
      if(o.feedback.status->ctrl_mode==0 && o.feedback.status->mode_feedback==0 && o.feedback.age[4]<o.unix_time-sent) {
        result.standby_confirmed=true;current_mode_="standby";break;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    if(!result.standby_confirmed)throw std::runtime_error("Bounded L recovery standby acknowledgement missing");
    record_cancel();
    if(close_terminated_control && !result.cancellation_requested) {
      // Close the retained terminate request only after confirmed ctrl0/mode0.
      // No target, enable, resume or active mode selector is sent. The caller
      // must bind this explicit option to its earlier confirmed abort record.
      own();observation.observe(read(),0);result.phase="close_terminated_control_in_standby";
      result.events.push_back({result.phase,linear_wall(),false});clear_attempted=true;
      const auto close=encode_motion_ctrl(0,0,0);
      const auto deadline=std::chrono::steady_clock::now()+std::chrono::milliseconds(100);
      wait_for_tx_confirmation(deadline);send_frames_batch(&close,1,true);wait_for_tx_confirmation(deadline);
      result.events.back().tx_confirmed=true;result.terminated_control_closed=true;
    }
    result.phase="post_standby_bounded_observation";const double post_end=linear_mono()+1.;
    // A cancellation after the only write cannot erase or skip its finite
    // acknowledgement/holding proof. Preserve recovery and interruption as
    // separate outcomes; never report an interrupted transaction as success.
    while(linear_mono()<post_end) {record_cancel();own();observation.observe(read(),0);std::this_thread::sleep_for(std::chrono::milliseconds(5));}
    record_cancel();result.stationary_confirmed=observation.strict_velocity();result.recovery_confirmed=true;
    result.success=!result.cancellation_requested;result.phase=result.success?"complete":"cancelled";
    if(result.cancellation_requested)result.error="Bounded L recovery cancelled; finite standby observation completed";
  }catch(const std::exception & e){
    result.failure_phase=result.phase;result.error=e.what();result.phase="failed";
    if(clear_attempted)try {
      // Unexpected movement/feedback loss after closing the request requires
      // another finite termination attempt, never an active mode reclaim.
      own();result.abort_attempted=true;
      result.events.push_back({"terminate_after_failed_control_close",linear_wall(),false});
      const auto abort=encode_motion_ctrl(0,6,0);
      const auto deadline=std::chrono::steady_clock::now()+std::chrono::milliseconds(100);
      send_frames_batch(&abort,1,true);wait_for_tx_confirmation(deadline);
      result.events.back().tx_confirmed=true;result.abort_tx_confirmed=true;
    }catch(const std::exception & stop_error){result.cleanup_failure_phase="terminate_after_failed_control_close";result.cleanup_error=stop_error.what();}
  }
  return result;
}
} // namespace piper_x_driver
