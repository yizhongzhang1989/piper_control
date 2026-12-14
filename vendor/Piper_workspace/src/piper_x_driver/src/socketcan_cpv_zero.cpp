#include "piper_x_driver/socketcan_arm.hpp"
#include <condition_variable>

namespace piper_x_driver {
namespace {
double wall() { return std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count(); }
double mono() { return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); }
void pause() { std::this_thread::sleep_for(std::chrono::milliseconds(2)); }

// Constructed before the nonzero write. Its deadline is never renewed by a
// query, feedback callback or observation. Destruction requests zero and joins.
class PulseDeadline {
 public:
  explicit PulseDeadline(std::function<void()> stop) : stop_(std::move(stop)), worker_([this] {
    std::unique_lock<std::mutex> lock(mutex_);
    cv_.wait(lock,[this]{return armed_ || requested_;});
    if(armed_) {
      cv_.wait_until(lock,deadline_,[this]{return requested_;});
      lock.unlock();stop_();
    }
    done_.store(true);
  }) {}
  ~PulseDeadline(){finish();}
  void arm(int duration_ms = 250) {
    std::lock_guard<std::mutex> lock(mutex_);
    deadline_=std::chrono::steady_clock::now()+std::chrono::milliseconds(duration_ms);
    armed_=true;cv_.notify_one();
  }
  bool done()const{return done_.load();}
  void finish() {
    {std::lock_guard<std::mutex> lock(mutex_);requested_=true;cv_.notify_one();}
    if(worker_.joinable())worker_.join();
  }
 private:
  std::function<void()> stop_;
  std::mutex mutex_;std::condition_variable cv_;
  bool armed_{false},requested_{false};std::atomic<bool> done_{false};
  std::chrono::steady_clock::time_point deadline_;
  std::thread worker_;
};
}

CpvVelocityZeroResult SocketCanArm::probe_cpv_j4_zero_velocity(
    std::shared_ptr<const detail::JointHoldGeometry> geometry,
    const std::function<bool()> & cancelled) {
  return probe_cpv_j4_velocity_impl(std::move(geometry),cancelled,false);
}

CpvVelocityPulseResult SocketCanArm::probe_cpv_j4_finite_velocity_pulse(
    std::shared_ptr<const detail::JointHoldGeometry> geometry,
    const std::function<bool()> & cancelled) {
  return probe_cpv_j4_velocity_impl(std::move(geometry),cancelled,true);
}

CpvVelocityPulseResult SocketCanArm::probe_cpv_j4_finite_velocity_pulse_from_hold(
    std::shared_ptr<const detail::JointHoldGeometry> geometry,
    const std::function<bool()> & cancelled) {
  return probe_cpv_j4_velocity_impl(std::move(geometry),cancelled,true,true);
}

CpvVelocityPulseResult SocketCanArm::probe_cpv_j4_finite_velocity_pulse040_from_hold(
    std::shared_ptr<const detail::JointHoldGeometry> geometry,
    const std::function<bool()> & cancelled) {
  return probe_cpv_j4_velocity_impl(std::move(geometry),cancelled,true,true,40);
}

CpvVelocityPulseResult SocketCanArm::probe_cpv_j4_finite_velocity_pulse_negative040_from_hold(
    std::shared_ptr<const detail::JointHoldGeometry> geometry,
    const std::function<bool()> & cancelled) {
  return probe_cpv_j4_velocity_impl(std::move(geometry),cancelled,true,true,-40);
}

CpvVelocityPulseResult SocketCanArm::probe_cpv_j4_negative040_brake500_from_hold(
    std::shared_ptr<const detail::JointHoldGeometry> geometry,
    const std::function<bool()> & cancelled) {
  return probe_cpv_j4_velocity_impl(std::move(geometry),cancelled,true,true,-40,true);
}

CpvVelocityPulseResult SocketCanArm::probe_cpv_j4_smooth010_from_hold(
    std::shared_ptr<const detail::JointHoldGeometry> geometry,
    const std::function<bool()> & cancelled) {
  return probe_cpv_j4_velocity_impl(std::move(geometry),cancelled,true,true,-40,true,true);
}

CpvVelocityPulseResult SocketCanArm::probe_cpv_j4_smooth010_zero5000_from_hold(
    std::shared_ptr<const detail::JointHoldGeometry> geometry,
    const std::function<bool()> & cancelled) {
  return probe_cpv_j4_velocity_impl(std::move(geometry),cancelled,true,true,-40,true,true,true);
}

CpvVelocityPulseResult SocketCanArm::probe_cpv_j4_smooth_positive010_zero5000_from_hold(
    std::shared_ptr<const detail::JointHoldGeometry> geometry,
    const std::function<bool()> & cancelled) {
  return probe_cpv_j4_velocity_impl(std::move(geometry),cancelled,true,true,-40,true,true,true,true);
}

CpvVelocityPulseResult SocketCanArm::probe_cpv_j4_smooth010_retain_zero_from_hold(
    std::shared_ptr<const detail::JointHoldGeometry> geometry, bool positive,
    const std::function<bool()> & cancelled) {
  return probe_cpv_j4_velocity_impl(std::move(geometry),cancelled,true,true,-40,true,true,true,positive,true);
}

CpvVelocityPulseResult SocketCanArm::probe_cpv_j4_smooth020_retain_zero_from_hold(
    std::shared_ptr<const detail::JointHoldGeometry> geometry, bool positive,
    const std::function<bool()> & cancelled) {
  return probe_cpv_j4_velocity_impl(std::move(geometry),cancelled,true,true,-40,true,true,true,positive,true,true);
}

CpvVelocityPulseResult SocketCanArm::probe_cpv_j4_smooth020_lead040_retain_zero_from_hold(
    std::shared_ptr<const detail::JointHoldGeometry> geometry, bool positive,
    const std::function<bool()> & cancelled) {
  return probe_cpv_j4_velocity_impl(std::move(geometry),cancelled,true,true,-40,true,true,true,positive,true,true,true);
}

CpvVelocityPulseResult SocketCanArm::probe_cpv_j4_smooth040_lead040_retain_zero_from_hold(
    std::shared_ptr<const detail::JointHoldGeometry> geometry, bool positive,
    const std::function<bool()> & cancelled) {
  return probe_cpv_j4_velocity_impl(std::move(geometry),cancelled,true,true,-40,true,true,true,positive,true,true,true,true);
}

CpvVelocityPulseResult SocketCanArm::probe_cpv_j4_smooth040_lead060_retain_zero_from_hold(
    std::shared_ptr<const detail::JointHoldGeometry> geometry, bool positive,
    const std::function<bool()> & cancelled) {
  return probe_cpv_j4_velocity_impl(std::move(geometry),cancelled,true,true,-40,true,true,true,positive,true,true,true,true,true);
}

CpvVelocityPulseResult SocketCanArm::probe_cpv_j4_smooth040_lead060_p15_retain_zero_from_hold(
    std::shared_ptr<const detail::JointHoldGeometry> geometry, bool positive,
    const std::function<bool()> & cancelled) {
  return probe_cpv_j4_velocity_impl(std::move(geometry),cancelled,true,true,-40,true,true,true,positive,true,true,true,true,true,15.);
}

CpvVelocityPulseResult SocketCanArm::probe_cpv_j4_smooth040_lead060_p20_retain_zero_from_hold(
    std::shared_ptr<const detail::JointHoldGeometry> geometry, bool positive,
    const std::function<bool()> & cancelled) {
  return probe_cpv_j4_velocity_impl(std::move(geometry),cancelled,true,true,-40,true,true,true,positive,true,true,true,true,true,20.);
}

CpvVelocityPulseResult SocketCanArm::probe_cpv_j4_smooth040_lead060_p20_ff115_retain_zero_from_hold(
    std::shared_ptr<const detail::JointHoldGeometry> geometry, bool positive,
    const std::function<bool()> & cancelled) {
  return probe_cpv_j4_velocity_impl(std::move(geometry),cancelled,true,true,-40,true,true,true,positive,true,true,true,true,true,20.,true);
}

CpvVelocityPulseResult SocketCanArm::probe_cpv_j4_smooth060_lead060_p20_ff115_retain_zero_from_hold(
    std::shared_ptr<const detail::JointHoldGeometry> geometry, bool positive,
    const std::function<bool()> & cancelled) {
  return probe_cpv_j4_velocity_impl(std::move(geometry),cancelled,true,true,-40,true,true,true,positive,true,true,true,true,true,20.,true,true);
}

CpvVelocityPulseResult SocketCanArm::probe_cpv_j4_smooth060_lead030_retain_zero_from_hold(
    std::shared_ptr<const detail::JointHoldGeometry> geometry, bool positive,
    const std::function<bool()> & cancelled) {
  return probe_cpv_j4_velocity_impl(std::move(geometry),cancelled,true,true,-40,true,true,true,positive,true,true,true,true,true,20.,true,true,false,true);
}

CpvVelocityPulseResult SocketCanArm::probe_cpv_j4_smooth060_correction_filter20_from_hold(
    std::shared_ptr<const detail::JointHoldGeometry> geometry, bool positive,
    const std::function<bool()> & cancelled) {
  return probe_cpv_j4_velocity_impl(std::move(geometry),cancelled,true,true,-40,true,true,true,positive,true,true,true,true,true,20.,true,true,true);
}

CpvVelocityPulseResult SocketCanArm::probe_cpv_j4_velocity_impl(
    std::shared_ptr<const detail::JointHoldGeometry> geometry,
    const std::function<bool()> & cancelled, bool pulse, bool existing_cpv, int32_t pulse_raw, bool brake500, bool smooth, bool zero5000, bool positive, bool retain_zero, bool double_displacement, bool lead40, bool forty_displacement, bool lead60, double position_gain, bool ff115, bool sixty_displacement, bool correction_filter20, bool lead30) {
  CpvVelocityPulseResult r;r.pulse_velocity_rad_s=pulse_raw*.001;r.retain_zero_requested=retain_zero;
  r.existing_cpv_entry=existing_cpv;r.zero_dwell_requested=brake500;r.smooth_trajectory=smooth;r.reference_displacement_rad=(positive?1.:-1.)*(sixty_displacement?.06:forty_displacement?.04:double_displacement?.02:.01);r.zero_dwell_requested_s=brake500?(zero5000?5.:.5):0.;if(smooth)r.pulse_velocity_rad_s=0.;
  std::unique_lock<std::mutex> lock(tx_mu_);
  std::mutex pulse_io;
  std::unique_ptr<PulseDeadline> pulse_deadline;
  uint64_t revision=0; uint32_t dropped=0;
  const double offset=wall()-mono();
  auto read=[&] {
    auto s=linear_sample(); r.last=s;
    if(r.observations.size()<(zero5000?8000u:5000u))r.observations.push_back(s);
    return s;
  };
  auto owner=[&] {
    require_control();
    std::lock_guard<std::mutex> rx(rx_mu_);
    if(foreign_actuator_revision_!=revision || rx_dropped_!=dropped ||
        std::abs(wall()-mono()-offset)>.005)
      throw std::runtime_error("CPV zero probe lost exclusive complete clocked transport evidence");
  };
  auto cancel=[&] {
    if(cancelled && cancelled()) {r.cancellation_requested=true; throw std::runtime_error("CPV zero probe cancelled");}
  };
  auto send=[&](const std::string & phase,const RawCanFrame * frames,size_t count,bool drain=true) {
    std::lock_guard<std::mutex> io(pulse_io);
    r.phase=phase;owner();r.events.push_back({phase,wall(),false});
    const auto deadline=std::chrono::steady_clock::now()+std::chrono::milliseconds(100);
    if(drain)wait_for_tx_confirmation(deadline);
    send_frames_batch(frames,count,true);wait_for_tx_confirmation(deadline);
    r.events.back().tx_confirmed=true;
  };
  auto envelope=[&](const LinearHoldSample & s) {
    detail::require_linear_hold_feedback(s);
    if(!r.initial)throw std::runtime_error("CPV zero origin unavailable");
    if(s.feedback.physical_teach_generation!=r.initial->feedback.physical_teach_generation)
      throw std::runtime_error("CPV zero physical ownership generation changed");
    for(size_t j=0;j<6;++j) {
      const double q=(*s.feedback.motor_position)[j];
      if(q<geometry->model.joint_lower[j] || q>geometry->model.joint_upper[j] ||
          std::abs(q-(*r.initial->feedback.motor_position)[j])>(sixty_displacement && j==3?.075:forty_displacement && j==3?.055:double_displacement && j==3?.03:.015) ||
          std::abs(s.feedback.velocity[j])>((pulse && j==3)?.5:.25) ||
          s.feedback.motor_stamp[j]<r.initial->feedback.motor_stamp[j])
        throw std::runtime_error("CPV zero joint observation limit: axis="+std::to_string(j+1));
    }
    const double displacement=detail::linear_hold_displacement(*r.initial,s,*geometry);
    r.max_displacement_m=std::max(r.max_displacement_m,displacement);
    if(displacement>(sixty_displacement?.02:forty_displacement?.014:double_displacement?.008:pulse?.005:.003) || geometry->tcp_speed(*s.feedback.motor_position,s.feedback.velocity)>(pulse?.15:.08))
      throw std::runtime_error("CPV zero TCP observation envelope exceeded");
  };
  auto cpv=[&](const LinearHoldSample & s) {
    envelope(s);
    if(s.feedback.status->ctrl_mode!=1 || s.feedback.status->mode_feedback!=5)
      throw std::runtime_error("CPV zero lost acknowledged external CPV mode");
  };
  try {
    if((lead30 && (!sixty_displacement || correction_filter20)) || (correction_filter20 && !sixty_displacement) || (sixty_displacement && !(ff115 && forty_displacement && lead60 && position_gain==20.)) || (ff115 && (!lead60 || position_gain!=20.)) || ((position_gain!=10. && position_gain!=15. && position_gain!=20.) || (position_gain!=10. && !lead60)) || (lead60 && !forty_displacement) || (forty_displacement && !(lead40 && double_displacement)) || (lead40 && !double_displacement) || (double_displacement && !(retain_zero && smooth && zero5000 && existing_cpv)) || !geometry || access_!=Access::Control || !cpv_joint_stream_ || direct_joint_stream_ ||
        current_mode_!="standby" || !tx_confirmation_supported_)
      throw std::invalid_argument("CPV zero requires standalone CPV owner, frozen geometry and native TX echo");
    require_control();
    {std::lock_guard<std::mutex> rx(rx_mu_);revision=foreign_actuator_revision_;dropped=rx_dropped_;}
    r.phase="passive_refresh";
    const double deadline=mono()+.5;
    while(true) {
      owner();cancel();const auto s=read();
      try {
        if(existing_cpv) {
          detail::require_linear_hold_feedback(s);
          if(s.feedback.status->mode_feedback!=5 ||
              (s.feedback.status->ctrl_mode!=0 && s.feedback.status->ctrl_mode!=1))
            throw std::runtime_error("CPV pulse held entry requires existing CPV position holding");
        } else {
          detail::require_linear_hold_entry(s);
          if(s.feedback.status->mode_feedback!=6)
            throw std::runtime_error("CPV zero entry requires existing stationary MIT mode");
        }
        r.initial=s;break;
      } catch(const std::exception &) {if(mono()>=deadline)throw;}
      pause();
    }
    if(existing_cpv) {
      r.phase="fixed_existing_cpv_entry";
      detail::JointHoldObservation proof(5,geometry);
      const double started=mono();
      do {
        owner();cancel();const auto s=read();envelope(s);proof.observe(s.feedback,mono());pause();
        if(mono()-started>.2 && !proof.complete())throw std::runtime_error("CPV pulse held entry lacks complete fixed-window evidence");
      }while(mono()-started<.12 || !proof.complete());
      owner();cancel();const auto current=read();envelope(current);proof.require_current(current.feedback,mono());
      r.existing_cpv_entry_confirmed=true;
      if(current.feedback.status->ctrl_mode==0) {
        // Same already-verified CPV hold: keep every retained position target.
        // Explicitly acquire CAN control once and confirm a new status frame;
        // accepting ctrl0 as a holding input never bypasses running ctrl1.
        const auto selector=encode_mode_ctrl(1,5,1,0);r.mode_attempted=true;
        send("adopt_existing_cpv_control",&selector,1);
        const double after=wall(),end=mono()+.2;r.phase="existing_cpv_control_acknowledgement";
        while(mono()<end) {
          owner();cancel();const auto s=read();envelope(s);
          if(s.feedback.status->mode_feedback!=5)throw std::runtime_error("CPV held adoption changed motion mode");
          if(s.feedback.status->ctrl_mode==1 && s.feedback.age[4]<s.unix_time-after){r.mode_confirmed=true;break;}
          pause();
        }
        if(!r.mode_confirmed)throw std::runtime_error("CPV held CAN control acknowledgement missing");
      } else r.mode_confirmed=true;
      current_mode_="joint_stream";cached_speed_percent_=1;cached_move_mode_=5;cached_mit_mode_=0;
    } else {
    r.phase="fixed_stationary_entry";
    Vec6 lo=*r.initial->feedback.motor_position,hi=lo,last_stamp{};
    std::array<size_t,6> counts{};const double start=mono();
    while(mono()-start<.12) {
      owner();cancel();const auto s=read();detail::require_linear_hold_entry(s);envelope(s);
      if(s.feedback.status->ctrl_mode!=r.initial->feedback.status->ctrl_mode || s.feedback.status->mode_feedback!=6)
        throw std::runtime_error("CPV zero entry mode changed");
      for(size_t j=0;j<6;++j) {
        lo[j]=std::min(lo[j],(*s.feedback.motor_position)[j]);hi[j]=std::max(hi[j],(*s.feedback.motor_position)[j]);
        if(hi[j]-lo[j]>.00101)throw std::runtime_error("CPV zero entry position span");
        if(last_stamp[j]>0. && s.feedback.motor_stamp[j]-last_stamp[j]>.025)
          throw std::runtime_error("CPV zero entry motor evidence gap");
        if(s.feedback.motor_stamp[j]>last_stamp[j]){last_stamp[j]=s.feedback.motor_stamp[j];++counts[j];}
      }
      pause();
    }
    if(*std::min_element(counts.begin(),counts.end())<10)throw std::runtime_error("CPV zero entry lacks complete motor frames");
    cancel();owner();auto seed=read();detail::require_linear_hold_entry(seed);envelope(seed);
    auto targets=encode_cpv_position(*seed.feedback.motor_position);
    send("preload_motor_position",targets.data(),targets.size());cancel();
    const auto selector=encode_mode_ctrl(1,5,1,0);r.mode_attempted=true;
    send("select_cpv",&selector,1);
    current_mode_="joint_stream";cached_speed_percent_=1;cached_move_mode_=5;cached_mit_mode_=0;
    for(int n=0;n<2;++n)send("repeat_motor_position",targets.data(),targets.size());
    r.phase="cpv_acknowledgement";const double after=wall(),ack_end=mono()+.2;
    while(mono()<ack_end) {
      owner();cancel();const auto s=read();envelope(s);
      if(s.feedback.status->ctrl_mode==1 && s.feedback.status->mode_feedback==5 && s.feedback.age[4]<s.unix_time-after) {
        r.mode_confirmed=true;break;
      }
      pause();
    }
    if(!r.mode_confirmed)throw std::runtime_error("CPV zero mode acknowledgement missing");
    }
    r.phase="position_baseline_observation";const double baseline_end=mono()+.5;
    while(mono()<baseline_end){owner();cancel();cpv(read());pause();}
    cancel();owner();cpv(read());const auto zero=detail::cpv_j4_zero_velocity();r.zero_attempted=true;
    const double initial_zero_after=wall();send("write_j4_zero_velocity",&zero,1);r.zero_tx_confirmed=true;
    const double zero_end=mono()+1.;
    const auto query=detail::cpv_j4_zero_velocity(true);double query_after=wall();r.initial_zero_query_unix_s=query_after;
    send("read_j4_velocity",&query,1);
    r.phase="zero_velocity_observation";
    Vec6 observed_stamp{};std::array<size_t,6> observed_count{};
    while(mono()<zero_end) {
      owner();cancel();const auto s=read();cpv(s);
      for(size_t j=0;j<6;++j){
        if(observed_stamp[j]>0. && s.feedback.motor_stamp[j]-observed_stamp[j]>.025)
          throw std::runtime_error("CPV zero observation motor evidence gap");
        if(s.feedback.motor_stamp[j]>observed_stamp[j]){observed_stamp[j]=s.feedback.motor_stamp[j];++observed_count[j];}
      }
      {std::lock_guard<std::mutex> rx(rx_mu_);
        if(cpv_sp_stamp_[3]>=query_after && cpv_sp_stamp_[3]<=wall()+.001) {
          r.zero_readback_confirmed=cpv_sp_raw_[3]==0;
          if(r.initial_zero_first_feedback_unix_s==0.) {r.initial_zero_first_feedback_unix_s=cpv_sp_stamp_[3];r.initial_zero_first_feedback_raw=cpv_sp_raw_[3];}
          r.initial_zero_feedback_unix_s=cpv_sp_stamp_[3];
          r.initial_zero_feedback_received=true;r.initial_zero_feedback_raw=cpv_sp_raw_[3];
          r.initial_zero_feedback_near_zero=std::abs(double(cpv_sp_raw_[3]))<=20.;
        }
      }
      pause();
    }
    if(*std::min_element(observed_count.begin(),observed_count.end())<90)
      throw std::runtime_error("CPV zero observation incomplete motor coverage");
    r.observation_complete=true;
    if(!retain_zero && !(pulse?r.initial_zero_feedback_near_zero:r.zero_readback_confirmed))throw std::runtime_error("Fresh zero CPV velocity readback not confirmed");
    if(pulse) {
      // Require a complete, quiet *position* baseline before the new pulse;
      // bounded holding and strict raw stationary remain different evidence.
      const auto baseline=read();cpv(baseline);const double end=mono()+.25;
      Vec6 stamps{};std::array<size_t,6> counts{};
      r.initial_baseline_begin_unix_s=wall();
      while(mono()<end) {
        owner();cancel();const auto s=read();cpv(s);
        const double baseline_displacement=detail::linear_hold_displacement(baseline,s,*geometry);
        const double baseline_speed=geometry->tcp_speed(*s.feedback.motor_position,s.feedback.velocity);
        r.initial_baseline_max_displacement_m=std::max(r.initial_baseline_max_displacement_m,baseline_displacement);
        r.initial_baseline_peak_tcp_m_s=std::max(r.initial_baseline_peak_tcp_m_s,baseline_speed);
        r.initial_baseline_end_unix_s=s.unix_time;
        if(baseline_displacement>.00075 || baseline_speed>.06)
          throw std::runtime_error("CPV pulse baseline position holding not confirmed");
        for(size_t j=0;j<6;++j) {
          if(stamps[j]>0. && s.feedback.motor_stamp[j]-stamps[j]>.025)
            throw std::runtime_error("CPV pulse baseline motor evidence gap");
          if(s.feedback.motor_stamp[j]>stamps[j]){
            stamps[j]=s.feedback.motor_stamp[j];++counts[j];
          }
        }
        // Refresh measured velocity at the end of the already-required250ms
        // bounded position baseline, not from the immediate SP0 transient.
        // Total initial1s+baseline250ms is unchanged; no repeated SP write.
        if(retain_zero && !r.initial_zero_recheck_attempted && mono()>=end-.05) {
          r.initial_zero_recheck_attempted=true;query_after=wall();r.initial_zero_query_unix_s=query_after;
          r.initial_zero_feedback_received=false;r.initial_zero_feedback_near_zero=false;r.zero_readback_confirmed=false;
          send("read_j4_velocity_after_fixed_braking",&query,1);r.phase="position_baseline_observation";
        }
        if(retain_zero && r.initial_zero_recheck_attempted) {
          std::lock_guard<std::mutex> rx(rx_mu_);
          if(cpv_sp_stamp_[3]>=query_after && cpv_sp_stamp_[3]<=wall()+.001) {
            r.initial_zero_feedback_received=true;r.initial_zero_feedback_raw=cpv_sp_raw_[3];
            r.initial_zero_feedback_unix_s=cpv_sp_stamp_[3];
            r.initial_zero_feedback_near_zero=std::abs(double(cpv_sp_raw_[3]))<=20.;
            r.zero_readback_confirmed=cpv_sp_raw_[3]==0;
          }
        }
        pause();
      }
      if(retain_zero && (!r.initial_zero_recheck_attempted || !r.initial_zero_feedback_received || wall()-r.initial_zero_feedback_unix_s>.075))
        throw std::runtime_error("Fresh end-of-braking CPV velocity measurement missing");
      if(*std::min_element(counts.begin(),counts.end())<20)
        throw std::runtime_error("CPV pulse baseline lacks motor coverage");
      if(retain_zero) {
        std::lock_guard<std::mutex> rx(rx_mu_);
        r.initial_zero_command_acknowledged=cpv_ack_stamp_[3]>=initial_zero_after;
        if(!r.initial_zero_command_acknowledged)throw std::runtime_error("Initial SP0 command acknowledgement missing before bounded reference");
        r.initial_zero_bounded_baseline_confirmed=true;
      }
      cancel();owner();cpv(read());
      pulse_deadline=std::make_unique<PulseDeadline>([&] {
        // No telemetry/accuracy prerequisite for a zero stop. A changed owner
        // still forbids reclaim; report that failure instead of claiming stop.
        std::lock_guard<std::mutex> io(pulse_io);
        try {
          owner();r.pulse_stop_attempted=true;r.pulse_stop_monotonic_s=mono();r.pulse_stop_unix_s=wall();
          const auto zero=detail::cpv_j4_zero_velocity();
          send_frames_batch(&zero,1,true);
          wait_for_tx_confirmation(std::chrono::steady_clock::now()+std::chrono::milliseconds(100));
          r.pulse_stop_tx_confirmed=true;
        }catch(const std::exception & e){r.pulse_stop_error=e.what();}
      });
      if(smooth) {
        r.phase="smooth_velocity_reference";
        const auto seed=read();cpv(seed);r.reference_motor_seed=*seed.feedback.motor_position;r.reference_origin=r.reference_motor_seed[3];
        r.reference_start_unix=wall();r.reference_start_monotonic=mono();
        r.pulse_start_monotonic_s=r.reference_start_monotonic;
        pulse_deadline->arm(1000);r.pulse_attempted=true;
        Vec6 stamps{};double previous_write=-1.;
        detail::CpvCorrectionFilter20 correction_filter;
        while(!pulse_deadline->done()) {
          owner();cancel();const auto sample=read();cpv(sample);
          for(size_t j=0;j<6;++j) {
            if(stamps[j]>0. && sample.feedback.motor_stamp[j]-stamps[j]>.025)
              throw std::runtime_error("CPV smooth motor evidence gap");
            if(sample.feedback.motor_stamp[j]>stamps[j]){stamps[j]=sample.feedback.motor_stamp[j];++r.pulse_counts[j];}
          }
          const double now=mono(),elapsed=now-r.reference_start_monotonic;
          if(!r.velocity_writes.empty()) {
            std::lock_guard<std::mutex> rx(rx_mu_);auto & last=r.velocity_writes.back();
            const auto ack=cpv_ack_history_[3].before_stop(last.write_unix,r.reference_start_unix+1.,r.reference_start_unix+1.);
            if(ack) {
              last.acknowledged=true;last.acknowledgement_unix=ack->kernel_unix;
              last.acknowledgement_received_monotonic=ack->received_monotonic;
              r.final_reference_acknowledged=true;r.reference_ack_waiting=false;
            }
          }
          if(elapsed>=1.)break;
          r.last_reference_write_gap_s=previous_write>=0.?now-previous_write:0.;
          if(previous_write>=0. && now-previous_write>.020001) {
            r.reference_ack_failed=r.reference_ack_waiting;
            throw std::runtime_error(r.reference_ack_waiting?"CPV smooth preceding command ACK missing within20ms write budget; no retransmit":"CPV smooth write gap exceeded20ms; no catchup");
          }
          if(previous_write<0. || now-previous_write>=.01) {
            if(!r.velocity_writes.empty() && !r.velocity_writes.back().acknowledged) {
              r.reference_ack_waiting=true;
              r.reference_ack_wait_max_gap_s=std::max(r.reference_ack_wait_max_gap_s,now-previous_write);
              pause();continue; // New feedback/reference next iteration; never resend.
            }
            // Serialize against the independent stop; never send a reference
            // after its deadline, even if observer scheduling resumed late.
            std::lock_guard<std::mutex> io(pulse_io);
            const double mt=mono(),wt=wall();
            if(pulse_deadline->done() || mt-r.reference_start_monotonic>=1.)break;
            const double age=wt-sample.feedback.motor_stamp[3];
            if(age<0. || age>.020001)throw std::runtime_error("CPV smooth motor source stale/future");
            CpvVelocityWrite w;w.write_unix=wt;w.write_monotonic=mt;
            w.source_unix=sample.feedback.motor_stamp[3];w.elapsed=mt-r.reference_start_monotonic;
            w.measured_position=(*sample.feedback.motor_position)[3];
            const auto ref=detail::cpv_j4_smooth_reference(r.reference_origin,w.elapsed,r.reference_displacement_rad);
            const double source_elapsed=w.source_unix-r.reference_start_unix;
            const auto source_ref=detail::cpv_j4_smooth_reference(r.reference_origin,source_elapsed,r.reference_displacement_rad);
            w.reference_position=ref[0];w.source_reference_position=source_ref[0];
            w.feedforward_velocity=(ff115?1.15:1.)*detail::cpv_j4_smooth_reference(r.reference_origin,w.elapsed+(lead30?.03:lead60?.06:lead40?.04:0.),r.reference_displacement_rad)[1];w.correction_velocity=position_gain*(source_ref[0]-w.measured_position);
            // Unix source timestamp and monotonic reference share the frozen
            // initial offset, with the existing wall/mono drift guard active.
            w.encoded_velocity=detail::cpv_j4_smooth_velocity(r.reference_origin,w.elapsed,source_elapsed,w.measured_position,r.reference_displacement_rad,lead40,lead60,position_gain,ff115,lead30);
            w.correction_filter_time_s=correction_filter20?.020:0.;
            w.filtered_correction_velocity=w.correction_velocity;
            if(correction_filter20) {
              w.filtered_correction_velocity=correction_filter.advance(w.correction_velocity,w.write_monotonic);
              w.encoded_velocity=int32_t(std::llround(1000.*std::clamp(w.feedforward_velocity+w.filtered_correction_velocity,-.30,.30)));
            }
            if(retain_zero && !correction_filter20 && !r.velocity_writes.empty() &&
                detail::coalesce_final_confirmed_zero(r.velocity_writes.back(),w)) {
              if(!r.final_zero_reference_coalesced_count)r.first_final_zero_coalesced_elapsed=w.elapsed;
              ++r.final_zero_reference_coalesced_count;
              // Keep the acknowledged SP0. Do not append a fictional write,
              // refresh previous_write, or wait for/borrow the timer-zero ACK.
            } else {
              r.velocity_writes.push_back(w);r.final_reference_acknowledged=false;
              const auto frame=detail::cpv_j4_smooth_velocity_frame(w.encoded_velocity,double_displacement,forty_displacement,sixty_displacement);
              owner();send_frames_batch(&frame,1,true);
              wait_for_tx_confirmation(std::chrono::steady_clock::now()+std::chrono::milliseconds(10));
              r.velocity_writes.back().tx_confirmed=true;r.pulse_tx_confirmed=true;previous_write=mt;
            }
          }
          pause();
        }
        // Waiting until the fixed deadline must not cancel it early.
        while(!pulse_deadline->done()){owner();cancel();cpv(read());pause();}
        // Snapshot already-received bounded history after the timer fired: the
        // final observer pause can cross the deadline. No extra wait or write;
        // kernel ACK must precede both the frozen deadline and timer-zero TX.
        if(!r.velocity_writes.empty()) {
          std::lock_guard<std::mutex> rx(rx_mu_);auto & last=r.velocity_writes.back();
          const auto ack=cpv_ack_history_[3].before_stop(last.write_unix,r.reference_start_unix+1.,r.pulse_stop_unix_s);
          if(ack) {
            last.acknowledged=true;last.acknowledgement_unix=ack->kernel_unix;
            last.acknowledgement_received_monotonic=ack->received_monotonic;
            r.final_reference_acknowledged=true;r.reference_ack_waiting=false;
          }
        }
        // The timer-zero ACK must never stand in for the last reference ACK.
        if(!r.final_reference_acknowledged) {
          r.reference_ack_failed=true;
          throw std::runtime_error("CPV smooth final reference ACK missing before independent deadline");
        }
        r.smooth_reference_complete=r.velocity_writes.size()>=80 && !r.velocity_writes.empty() && r.velocity_writes.back().elapsed>=.98;
        r.pulse_motor_coverage_confirmed=*std::min_element(r.pulse_counts.begin(),r.pulse_counts.end())>=90;
        if(!r.smooth_reference_complete || !r.pulse_motor_coverage_confirmed)
          throw std::runtime_error("CPV smooth full reference/feedback coverage missing");
      } else {
      r.phase="finite_velocity_pulse";
      {
        std::lock_guard<std::mutex> io(pulse_io);
        owner();cancel();cpv(read());
        wait_for_tx_confirmation(std::chrono::steady_clock::now()+std::chrono::milliseconds(100));
        r.pulse_start_monotonic_s=mono();pulse_deadline->arm();r.pulse_attempted=true;
        r.events.push_back({"write_j4_finite_velocity_pulse",wall(),false});
        const auto command=detail::cpv_j4_finite_velocity_pulse(pulse_raw);send_frames_batch(&command,1,true);
        wait_for_tx_confirmation(std::chrono::steady_clock::now()+std::chrono::milliseconds(100));
        r.pulse_tx_confirmed=true;r.events.back().tx_confirmed=true;
      }
      const auto query=detail::cpv_j4_zero_velocity(true);
      const double write_after=r.events.back().unix_time;
      r.phase="finite_velocity_pulse_observation";
      Vec6 pulse_stamps{};
      while(!pulse_deadline->done()) {
        owner();cancel();const auto s=read();cpv(s);
        for(size_t j=0;j<6;++j){
          if(pulse_stamps[j]>0. && s.feedback.motor_stamp[j]-pulse_stamps[j]>.025)
            throw std::runtime_error("CPV pulse observation motor evidence gap");
          if(s.feedback.motor_stamp[j]>pulse_stamps[j]){pulse_stamps[j]=s.feedback.motor_stamp[j];++r.pulse_counts[j];}
        }
        // Leave the first 150ms query-free. This changes observation timing,
        // never the independent 250ms deadline or nonzero command count.
        if(!r.pulse_query_attempted && mono()-r.pulse_start_monotonic_s>=.150 && !pulse_deadline->done()) {
          r.pulse_query_attempted=true;r.pulse_query_unix_s=wall();r.pulse_query_monotonic_s=mono();
          send("read_j4_pulse_velocity",&query,1);
          r.phase="finite_velocity_pulse_observation";
        }
        {std::lock_guard<std::mutex> rx(rx_mu_);
          // Only acknowledge the pulse, never a later timer-zero ACK.
          if(cpv_ack_stamp_[3]>=write_after && cpv_ack_stamp_[3]<write_after+.150) {
            r.pulse_command_acknowledged=true;r.pulse_ack_unix_s=cpv_ack_stamp_[3];
          }
          if(r.pulse_query_attempted && cpv_sp_stamp_[3]>=r.pulse_query_unix_s && cpv_sp_stamp_[3]<=wall()+.001) {
            r.pulse_feedback_received=true;r.pulse_feedback_raw=cpv_sp_raw_[3];
            r.pulse_feedback_unix_s=cpv_sp_stamp_[3];
            r.pulse_readback_confirmed=cpv_sp_raw_[3]==pulse_raw;
          }
        }
        pause();
      }
      }
      pulse_deadline->finish();
      if(!r.pulse_stop_tx_confirmed || !r.pulse_stop_error.empty())
        throw std::runtime_error("CPV pulse timed zero stop unconfirmed: "+r.pulse_stop_error);
      if(r.pulse_stop_monotonic_s-r.pulse_start_monotonic_s>(smooth?1.020:.260))
        throw std::runtime_error("CPV finite velocity timed zero stop exceeded diagnostic deadline");
      if(!smooth)r.pulse_motor_coverage_confirmed=*std::min_element(r.pulse_counts.begin(),r.pulse_counts.end())>=20;
      const double zero_after=wall();r.pulse_stop_query_attempted=true;
      send("read_j4_post_pulse_zero",&query,1);
      const double zero_deadline=mono()+.15;
      while(mono()<zero_deadline) {
        owner();cancel();cpv(read());
        {std::lock_guard<std::mutex> rx(rx_mu_);
          if(cpv_sp_stamp_[3]>=zero_after && cpv_sp_stamp_[3]<=wall()+.001) {
            r.pulse_stop_feedback_received=true;r.pulse_stop_feedback_raw=cpv_sp_raw_[3];
            r.pulse_stop_feedback_unix_s=cpv_sp_stamp_[3];
            r.pulse_stop_readback_confirmed=cpv_sp_raw_[3]==0;
            r.pulse_stop_feedback_near_zero=std::abs(double(cpv_sp_raw_[3]))<=20.;
          }
          r.pulse_stop_command_acknowledged=cpv_ack_stamp_[3]>=r.pulse_stop_unix_s && cpv_ack_stamp_[3]<=wall()+.001;
        }
        if(r.pulse_stop_feedback_received && r.pulse_stop_command_acknowledged && (brake500 || r.pulse_stop_feedback_near_zero))break;
        pause();
      }
      // Collect final zero feedback before reporting an earlier diagnostic
      // failure. Health/ownership/cancellation faults still stop immediately.
      if(!smooth && !r.pulse_command_acknowledged)throw std::runtime_error("CPV pulse fresh write acknowledgement missing");
      if(!smooth && !r.pulse_feedback_received)throw std::runtime_error("CPV pulse fresh measured velocity response missing");
      if(!r.pulse_motor_coverage_confirmed)throw std::runtime_error("CPV pulse motor observation coverage incomplete");
      if(!r.pulse_stop_command_acknowledged)throw std::runtime_error("CPV pulse final zero command acknowledgement missing");
      if(!r.pulse_stop_feedback_received)throw std::runtime_error("CPV pulse final measured velocity response missing");
      if(!brake500 && !r.pulse_stop_feedback_near_zero)throw std::runtime_error("CPV pulse final measured velocity exceeds existing 0.02rad/s stop bound");
      if(brake500) {
        // The nonzero deadline already completed. Keep SP=0 without any PO
        // writes for this fixed window, isolating braking from PO handoff.
        r.phase="zero_velocity_braking_observation";r.zero_dwell_attempted=true;
        r.zero_dwell_begin_unix_s=wall();const double until=mono()+r.zero_dwell_requested_s;
        Vec6 stamps{};double quiet=-1.;size_t quiet_count=0;
        while(mono()<until) {
          owner();cancel();const auto s=read();cpv(s);
          for(size_t j=0;j<6;++j) {
            if(stamps[j]>0. && s.feedback.motor_stamp[j]-stamps[j]>.025)
              throw std::runtime_error("CPV zero-only braking motor evidence gap");
            if(s.feedback.motor_stamp[j]>stamps[j] && (!zero5000 || s.feedback.motor_stamp[j]>=r.zero_dwell_begin_unix_s)) {
              stamps[j]=s.feedback.motor_stamp[j];++r.zero_dwell_counts[j];
              r.zero_dwell_peak_velocity[j]=std::max(r.zero_dwell_peak_velocity[j],std::abs(s.feedback.velocity[j]));
              if(j==3) {
                if(std::abs(s.feedback.velocity[j])>.02){quiet=-1.;quiet_count=0;}
                else {if(quiet<0.)quiet=stamps[j];++quiet_count;}
              }
            }
          }
          r.zero_dwell_end_unix_s=s.unix_time;pause();
        }
        r.zero_dwell_complete=*std::min_element(r.zero_dwell_counts.begin(),r.zero_dwell_counts.end())>=(zero5000?450u:45u);
        r.zero_dwell_j4_quiet=quiet>=0. && stamps[3]-quiet>=.12 && quiet_count>=12;
        if(!r.zero_dwell_complete)throw std::runtime_error("CPV zero-only braking coverage incomplete");
        // A PO handoff needs this local quiet proof. Continuing the already
        // acknowledged SP=0 instead enters the separate all-axis strict-stop
        // observation below; its final one-second criterion is unchanged.
        if(!retain_zero && !r.zero_dwell_j4_quiet)throw std::runtime_error("CPV J4 did not remain below existing stop velocity for final120ms before PO handoff");
      }
      r.pulse_observation_complete=true;
    }
  }catch(const std::exception & e){r.failure_phase=r.phase;r.error=e.what();}

  // Complete the independent stop even when the main observer failed, was
  // cancelled, or waited too long for a response. Never resend nonzero speed.
  if(pulse_deadline) {
    pulse_deadline->finish();
    if(r.pulse_stop_attempted)r.events.push_back({"deadline_j4_zero_velocity",r.pulse_stop_unix_s,r.pulse_stop_tx_confirmed});
  }

  // Exact P20 experiment only: a lost reference ACK is still a failed motion.
  // Observe the timer's already-transmitted zero before choosing a PO handoff.
  // Generic AC has no sequence number: an AC after zero is recorded as an
  // observation, never retroactively assigned to the missing reference ACK.
  if(retain_zero && forty_displacement && lead60 && position_gain==20. &&
     r.reference_ack_failed && r.failure_phase=="smooth_velocity_reference" &&
     r.pulse_stop_tx_confirmed && r.pulse_stop_error.empty() && !r.cancellation_requested)try {
    r.ack_abort_retention_attempted=true;r.phase="ack_abort_zero_confirmation";
    owner();cancel();cpv(read());
    const double query_after=wall();const auto query=detail::cpv_j4_zero_velocity(true);
    r.pulse_stop_query_attempted=true;send("read_j4_after_ack_abort_zero",&query,1);
    const double reply_end=mono()+.15;
    while(mono()<reply_end) {
      owner();cancel();cpv(read());
      {std::lock_guard<std::mutex> rx(rx_mu_);
        r.ack_abort_post_zero_ack_observed=cpv_ack_stamp_[3]>=r.pulse_stop_unix_s && cpv_ack_stamp_[3]<=wall()+.001;
        if(cpv_sp_stamp_[3]>=query_after && cpv_sp_stamp_[3]<=wall()+.001) {
          r.pulse_stop_feedback_received=true;r.pulse_stop_feedback_raw=cpv_sp_raw_[3];
          r.pulse_stop_feedback_unix_s=cpv_sp_stamp_[3];
          r.pulse_stop_feedback_near_zero=std::abs(double(cpv_sp_raw_[3]))<=20.;
        }
      }
      if(r.ack_abort_post_zero_ack_observed && r.pulse_stop_feedback_received)break;
      pause();
    }
    if(!r.ack_abort_post_zero_ack_observed || !r.pulse_stop_feedback_received)
      throw std::runtime_error("ACK-abort zero lacks fresh response evidence");
    r.phase="ack_abort_fixed_zero_observation";
    const auto seed=read();cpv(seed);r.retained_zero_motor_reference=*seed.feedback.motor_position;
    r.zero_dwell_attempted=true;r.zero_dwell_begin_unix_s=wall();
    const double end=mono()+5.;Vec6 stamps{};double quiet=-1.;size_t quiet_count=0;
    while(mono()<end) {
      owner();cancel();const auto s=read();cpv(s);
      for(size_t j=0;j<6;++j) {
        if(stamps[j]>0. && s.feedback.motor_stamp[j]-stamps[j]>.025)
          throw std::runtime_error("ACK-abort zero motor evidence gap");
        if(s.feedback.motor_stamp[j]>stamps[j] && s.feedback.motor_stamp[j]>=r.zero_dwell_begin_unix_s) {
          stamps[j]=s.feedback.motor_stamp[j];++r.zero_dwell_counts[j];
          r.zero_dwell_peak_velocity[j]=std::max(r.zero_dwell_peak_velocity[j],std::abs(s.feedback.velocity[j]));
          if(j==3) {
            if(std::abs(s.feedback.velocity[j])>.02){quiet=-1.;quiet_count=0;}
            else {if(quiet<0.)quiet=stamps[j];++quiet_count;}
          }
        }
      }
      r.zero_dwell_end_unix_s=s.unix_time;pause();
    }
    r.zero_dwell_complete=*std::min_element(r.zero_dwell_counts.begin(),r.zero_dwell_counts.end())>=450;
    r.zero_dwell_j4_quiet=quiet>=0. && stamps[3]-quiet>=.12 && quiet_count>=12;
    if(!r.zero_dwell_complete)throw std::runtime_error("ACK-abort fixed zero coverage incomplete");
    r.ack_abort_zero_retained=true;r.zero_hold_retained=true;r.zero_hold_retained_unix_s=wall();
  }catch(const std::exception & e){r.ack_abort_retention_error=e.what();}

  // Other failures/cancellation retain the original measured-position recovery.
  // Do not reclaim a changed mode or overwrite a physical/foreign controller.
  if((r.mode_attempted && (!existing_cpv || r.mode_confirmed)) || r.zero_attempted)try {
    owner();auto s=read();detail::require_linear_hold_feedback(s);
    if(s.feedback.status->mode_feedback!=5 || s.feedback.physical_teach_generation!=r.initial->feedback.physical_teach_generation)
      throw std::runtime_error("CPV cleanup mode or physical ownership changed; no reclaim");
    const bool retain_qualified=retain_zero && smooth && zero5000 && r.error.empty() &&
      !r.cancellation_requested && !(cancelled && cancelled()) && r.smooth_reference_complete &&
      r.pulse_observation_complete && r.zero_dwell_complete &&
      r.pulse_stop_tx_confirmed && r.pulse_stop_command_acknowledged && r.pulse_stop_feedback_received;
    if(retain_qualified) {
      // Zero is already TX/ACK confirmed and has been observed for fixed5s.
      // Do not reset the velocity loop through an unnecessary PO handoff.
      cpv(s);r.zero_hold_retained=true;r.zero_hold_retained_unix_s=s.unix_time;
      r.retained_zero_motor_reference=r.reference_motor_seed;
      r.retained_zero_motor_reference[3]+=r.reference_displacement_rad;
    } else if(r.ack_abort_zero_retained) {
      cpv(s); // Original error remains; final all-axis strict stop still required.
    } else {
      if(r.zero_attempted) {
        const auto zero=detail::cpv_j4_zero_velocity();send("cleanup_j4_zero_velocity",&zero,1,false);
      }
      // A local observation fault can be exactly why a stop is necessary. The
      // old motion envelope is not a prerequisite to issuing the current hold;
      // fresh healthy finite in-limit feedback and ownership remain mandatory.
      s=read();detail::require_linear_hold_feedback(s);
      if(s.feedback.status->mode_feedback!=5)throw std::runtime_error("CPV cleanup left CPV before hold");
      r.restored_motor_target=*s.feedback.motor_position;
      auto target=encode_cpv_position(r.restored_motor_target);r.position_restore_attempted=true;
      send("restore_motor_position",target.data(),target.size(),false);
      send("repeat_restored_motor_position",target.data(),target.size());r.position_restore_tx_confirmed=true;
    }
    r.phase="strict_stop_observation";const double end=mono()+4.;double quiet=-1.;
    Vec6 first_stamp{},latest{};std::array<size_t,6> counts{};
    while(mono()<end) {
      owner();const auto now=read();detail::require_linear_hold_feedback(now);
      if(now.feedback.status->mode_feedback!=5)throw std::runtime_error("CPV stop mode changed");
      if(r.zero_hold_retained)cpv(now);
      if(cancelled && cancelled())r.cancellation_requested=true;
      const bool low=std::all_of(now.feedback.velocity.begin(),now.feedback.velocity.end(),[](double v){return std::abs(v)<=.02;});
      bool gap=false;for(size_t j=0;j<6;++j)gap=gap || (latest[j]>0. && now.feedback.motor_stamp[j]-latest[j]>.025);
      if(!low || gap){quiet=-1.;counts.fill(0);latest.fill(0);first_stamp.fill(0);}
      else {
        if(quiet<0.)quiet=mono();
        for(size_t j=0;j<6;++j)if(now.feedback.motor_stamp[j]>latest[j]) {
          if(!counts[j])first_stamp[j]=now.feedback.motor_stamp[j];
          latest[j]=now.feedback.motor_stamp[j];++counts[j];
        }
        bool covered=true;for(size_t j=0;j<6;++j)covered=covered && counts[j]>=80 && latest[j]-first_stamp[j]>=.8;
        if(mono()-quiet>=1. && covered){r.stationary_confirmed=true;break;}
      }
      pause();
    }
    if(!r.stationary_confirmed)throw std::runtime_error(r.zero_hold_retained?"CPV retained zero velocity did not confirm strict raw stop":"CPV zero restored position did not confirm strict raw stop");
  }catch(const std::exception & e){r.cleanup_failure_phase=r.phase;r.cleanup_error=e.what();}
  if(cancelled && cancelled())r.cancellation_requested=true;
  r.success=r.error.empty() && r.cleanup_error.empty() && !r.cancellation_requested &&
    r.observation_complete && (retain_zero?r.initial_zero_bounded_baseline_confirmed:(pulse?r.initial_zero_feedback_near_zero:r.zero_readback_confirmed)) && (r.position_restore_tx_confirmed || r.zero_hold_retained) && r.stationary_confirmed;
  if(pulse)r.success=r.success && r.pulse_observation_complete && r.pulse_stop_tx_confirmed && r.pulse_stop_command_acknowledged && (brake500?r.zero_dwell_complete && (retain_zero || r.zero_dwell_j4_quiet):r.pulse_stop_feedback_near_zero);
  if(r.success)r.phase="complete";
  return r;
}

CpvAuxiliaryZeroResult SocketCanArm::probe_cpv_j1_j6_zero_from_hold(
    std::shared_ptr<const detail::JointHoldGeometry> geometry,
    const std::function<bool()> & cancelled) {
  return probe_cpv_selected_zero_impl(std::move(geometry),cancelled,false);
}
CpvAuxiliaryZeroResult SocketCanArm::probe_cpv_j1_j4_j6_zero_from_hold(
    std::shared_ptr<const detail::JointHoldGeometry> geometry,
    const std::function<bool()> & cancelled) {
  return probe_cpv_selected_zero_impl(std::move(geometry),cancelled,true);
}
CpvAuxiliaryZeroResult SocketCanArm::probe_cpv_selected_zero_impl(
    std::shared_ptr<const detail::JointHoldGeometry> geometry,
    const std::function<bool()> & cancelled,bool include_j4) {
  CpvAuxiliaryZeroResult r;
  std::unique_lock<std::mutex> lock(tx_mu_);
  uint64_t revision=0;uint32_t dropped=0;const double offset=wall()-mono();
  auto read=[&] {auto s=linear_sample();r.last=s;if(r.observations.size()<6500)r.observations.push_back(s);return s;};
  auto owner=[&] {require_control();std::lock_guard<std::mutex> rx(rx_mu_);
    if(foreign_actuator_revision_!=revision || rx_dropped_!=dropped || std::abs(wall()-mono()-offset)>.005)
      throw std::runtime_error("Auxiliary zero lost exclusive complete clocked transport evidence");};
  auto cancel=[&] {if(cancelled && cancelled()){r.cancellation_requested=true;throw std::runtime_error("Auxiliary zero cancelled");}};
  auto check=[&](const LinearHoldSample & s,bool running) {
    detail::require_linear_hold_feedback(s);
    if(s.feedback.status->mode_feedback!=5 || (running?s.feedback.status->ctrl_mode!=1:
        (s.feedback.status->ctrl_mode!=0 && s.feedback.status->ctrl_mode!=1)))
      throw std::runtime_error("Auxiliary zero requires existing CPV control");
    if(!r.initial)return;
    if(s.feedback.physical_teach_generation!=r.initial->feedback.physical_teach_generation)
      throw std::runtime_error("Auxiliary zero physical ownership changed");
    for(size_t j=0;j<6;++j) {
      const double q=(*s.feedback.motor_position)[j];
      if(q<geometry->model.joint_lower[j] || q>geometry->model.joint_upper[j] ||
          std::abs(q-(*r.initial->feedback.motor_position)[j])>.01 || std::abs(s.feedback.velocity[j])>.25 ||
          s.feedback.motor_stamp[j]<r.initial->feedback.motor_stamp[j])
        throw std::runtime_error("Auxiliary zero joint observation limit: axis="+std::to_string(j+1));
    }
    const double distance=detail::linear_hold_displacement(*r.initial,s,*geometry);
    r.max_displacement_m=std::max(r.max_displacement_m,distance);
    if(distance>.003 || geometry->tcp_speed(*s.feedback.motor_position,s.feedback.velocity)>.08)
      throw std::runtime_error("Auxiliary zero TCP observation limit");
  };
  auto send=[&](const std::string & phase,const RawCanFrame & frame) {
    r.phase=phase;owner();r.events.push_back({phase,wall(),false});
    const auto deadline=std::chrono::steady_clock::now()+std::chrono::milliseconds(100);
    wait_for_tx_confirmation(deadline);send_frames_batch(&frame,1,true);wait_for_tx_confirmation(deadline);
    r.events.back().tx_confirmed=true;
  };
  try {
    if(!geometry || access_!=Access::Control || !cpv_joint_stream_ || direct_joint_stream_ ||
        current_mode_!="standby" || !tx_confirmation_supported_)
      throw std::invalid_argument("Auxiliary zero requires standalone CPV owner and frozen geometry");
    require_control();{std::lock_guard<std::mutex> rx(rx_mu_);revision=foreign_actuator_revision_;dropped=rx_dropped_;}
    r.phase="passive_refresh";const double end=mono()+.5;
    while(true){owner();cancel();const auto s=read();try{check(s,false);r.initial=s;break;}catch(const std::exception &){if(mono()>=end)throw;}pause();}
    r.phase="fixed_existing_cpv_entry";detail::JointHoldObservation proof(5,geometry);const double begin=mono();
    do {owner();cancel();const auto s=read();check(s,false);proof.observe(s.feedback,mono());pause();
      if(mono()-begin>.2 && !proof.complete())throw std::runtime_error("Auxiliary zero incomplete entry");
    }while(mono()-begin<.12 || !proof.complete());
    const auto current=read();owner();cancel();check(current,false);proof.require_current(current.feedback,mono());
    if(current.feedback.status->ctrl_mode==0) {
      r.mode_attempted=true;const auto selector=encode_mode_ctrl(1,5,1,0);send("adopt_existing_cpv_control",selector);
      const double after=wall(),deadline=mono()+.2;r.phase="existing_cpv_control_acknowledgement";
      while(mono()<deadline){owner();cancel();const auto s=read();check(s,false);
        if(s.feedback.status->ctrl_mode==1 && s.feedback.age[4]<s.unix_time-after){r.mode_confirmed=true;break;}pause();}
      if(!r.mode_confirmed)throw std::runtime_error("Auxiliary zero missing fresh CAN control acknowledgement");
    } else r.mode_confirmed=true;
    current_mode_="joint_stream";cached_speed_percent_=1;cached_move_mode_=5;cached_mit_mode_=0;
    // Exactly one SP0 per declared axis. No value argument, no retries, no PO,
    // no enable and no gain write. ASP is measured velocity, never a register echo.
    for(size_t j:{size_t(0),size_t(3),size_t(5)}) {
      if(j==3 && !include_j4)continue;
      owner();cancel();check(read(),true);auto zero=detail::cpv_j4_zero_velocity();zero.can_id=0x181+j;
      r.attempted[j]=true;r.zero_attempted=true;r.zero_write_unix[j]=wall();
      send("write_j"+std::to_string(j+1)+"_zero_velocity",zero);r.transmitted[j]=true;
      cancel();auto query=detail::cpv_j4_zero_velocity(true);query.can_id=zero.can_id;const double query_after=wall();
      send("read_j"+std::to_string(j+1)+"_measured_velocity",query);
      r.phase="auxiliary_zero_acknowledgement";const double deadline=mono()+.15;
      while(mono()<deadline) {
        owner();cancel();check(read(),true);
        {std::lock_guard<std::mutex> rx(rx_mu_);
          r.acknowledged[j]=cpv_ack_stamp_[j]>=r.zero_write_unix[j] && cpv_ack_stamp_[j]<=wall()+.001;
          if(cpv_sp_stamp_[j]>=query_after && cpv_sp_stamp_[j]<=wall()+.001) {
            r.response_received[j]=true;r.response_unix[j]=cpv_sp_stamp_[j];r.measured_velocity_raw[j]=cpv_sp_raw_[j];
          }}
        if(r.acknowledged[j] && r.response_received[j])break;pause();
      }
      if(!r.acknowledged[j] || !r.response_received[j])throw std::runtime_error("Auxiliary zero missing fresh ACK or measured response: axis="+std::to_string(j+1));
    }
    r.zero_tx_confirmed=r.transmitted[0] && r.transmitted[5] && (!include_j4 || r.transmitted[3]);
    r.zero_retained=r.zero_tx_confirmed && r.acknowledged[0] && r.acknowledged[5] && (!include_j4 || r.acknowledged[3]);
    r.phase="fixed_five_second_zero_observation";r.fixed_window_begin_unix=wall();const double deadline=mono()+5.;
    Vec6 stamps{};
    while(mono()<deadline) {
      owner();cancel();const auto s=read();check(s,true);r.fixed_window_end_unix=s.unix_time;
      for(size_t j=0;j<6;++j){if(stamps[j]>0. && s.feedback.motor_stamp[j]-stamps[j]>.025)
          throw std::runtime_error("Auxiliary zero fixed window motor gap");
        if(s.feedback.motor_stamp[j]>stamps[j]){stamps[j]=s.feedback.motor_stamp[j];++r.fixed_window_counts[j];}}
      pause();
    }
    if(*std::min_element(r.fixed_window_counts.begin(),r.fixed_window_counts.end())<450)
      throw std::runtime_error("Auxiliary zero fixed window coverage incomplete");
    r.observation_complete=true;
  }catch(const std::exception & e){r.failure_phase=r.phase;r.error=e.what();}
  // Zero commands already sent stay zero. Do not introduce a position target
  // during cleanup. Partial sends and missing ACK remain failed; unattempted
  // axes retain their prior mode. Cancellation never authorizes another write.
  r.zero_tx_confirmed=r.transmitted[0] && r.transmitted[5] && (!include_j4 || r.transmitted[3]);
  r.zero_retained=r.zero_tx_confirmed && r.acknowledged[0] && r.acknowledged[5] && (!include_j4 || r.acknowledged[3]);
  if(r.initial)try {
    r.phase="strict_stop_observation";const double deadline=mono()+4.;double quiet=-1.;
    Vec6 first{},last{};std::array<size_t,6> counts{};
    while(mono()<deadline) {
      owner();const auto s=read();check(s,r.mode_confirmed);
      if(cancelled && cancelled())r.cancellation_requested=true;
      bool low=true,gap=false;
      for(size_t j=0;j<6;++j){low=low && std::abs(s.feedback.velocity[j])<=.02;gap=gap || (last[j]>0. && s.feedback.motor_stamp[j]-last[j]>.025);}
      if(!low || gap){quiet=-1.;counts.fill(0);first.fill(0);last.fill(0);}
      else {
        if(quiet<0.)quiet=mono();
        for(size_t j=0;j<6;++j)if(s.feedback.motor_stamp[j]>last[j]){if(!counts[j])first[j]=s.feedback.motor_stamp[j];last[j]=s.feedback.motor_stamp[j];++counts[j];}
        bool covered=true;for(size_t j=0;j<6;++j)covered=covered && counts[j]>=80 && last[j]-first[j]>=.8;
        if(mono()-quiet>=1. && covered){r.stationary_confirmed=true;break;}
      }pause();
    }
    if(!r.stationary_confirmed)throw std::runtime_error("Auxiliary retained zero did not confirm strict raw stop");
  }catch(const std::exception & e){r.cleanup_failure_phase=r.phase;r.cleanup_error=e.what();}
  if(cancelled && cancelled())r.cancellation_requested=true;
  r.success=r.error.empty() && r.cleanup_error.empty() && !r.cancellation_requested && r.observation_complete && r.zero_retained && r.stationary_confirmed;
  if(r.success)r.phase="complete";return r;
}
}  // namespace piper_x_driver
