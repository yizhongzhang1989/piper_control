#pragma once

#include "piper_x_driver/joint_hold_observation.hpp"
#include <string>
#include <vector>

namespace piper_x_driver {

// Diagnostic evidence for a current-pose mode transition, optionally followed
// by one explicitly requested <=5 mm translation. No enable or gain writes.
struct LinearHoldSample {
  double unix_time{0.};
  Feedback feedback;
  Vec3 pose_age{{-1., -1., -1.}};
  Vec3 pose_stamp{{-1., -1., -1.}};
  Vec3 fine_stamp{{-1., -1., -1.}};
};

struct LinearHoldProbeResult {
  bool success{false}, mode_attempted{false}, mode_confirmed{false};
  bool abort_attempted{false}, abort_tx_confirmed{false};
  bool idle_confirmed{false}, stationary_confirmed{false}, standby_confirmed{false};
  Vec3 displacement_m{};
  bool endpoint_confirmed{false};
  double endpoint_error_m{-1.};
  bool recovery_only{false}, position_hold_confirmed{false};
  bool recovery_confirmed{false}, cancellation_requested{false};
  bool terminated_control_closed{false};
  bool zero_hold_observation_complete{false}, zero_hold_accuracy_passed{false};
  double zero_hold_max_displacement_m{0.};
  bool bounded_standby_entry_requested{false}, bounded_standby_entry_confirmed{false};
  bool entry_strict_stationary_confirmed{false};
  std::string phase{"validation"}, failure_phase, cleanup_failure_phase, error, cleanup_error;
  std::optional<LinearHoldSample> initial, last;
  std::vector<LinearHoldSample> observations;
  struct Event { std::string phase; double unix_time; bool tx_confirmed; };
  std::vector<Event> events;
};

namespace detail {

inline void require_linear_hold_feedback(const LinearHoldSample & o) {
  const auto & s=o.feedback;
  if (!std::isfinite(o.unix_time) || o.unix_time<=0. ||
      !s.motor_position || !s.position || !s.pose || !s.status || !s.has_velocity_torque ||
      !fresh(s.motor_age,.05) || !fresh(s.age,.2) || s.age[4]>.025 || !fresh(o.pose_age,.05) ||
      s.physical_teach_active || s.physical_teach_pending ||
      s.status->arm_status!=0 || s.status->err_code!=0 || s.status->teach_status==1 ||
      (s.status->ctrl_mode!=0 && s.status->ctrl_mode!=1))
    throw std::runtime_error("Linear hold probe requires fresh healthy owned motor and firmware-pose feedback");
  for (size_t j=0;j<6;++j) {
    if (!s.enabled[j] || !std::isfinite((*s.motor_position)[j]) ||
        !std::isfinite((*s.position)[j]) || !std::isfinite((*s.pose)[j]) ||
        !std::isfinite(s.velocity[j]) || !std::isfinite(s.motor_stamp[j]) || s.motor_stamp[j]<=0.)
      throw std::runtime_error("Linear hold probe requires six enabled finite timestamped joints");
  }
  for(double stamp:o.pose_stamp) if(!std::isfinite(stamp) || stamp<=0.)
    throw std::runtime_error("Linear hold probe requires three firmware-pose source timestamps");
}

inline void require_linear_hold_entry(const LinearHoldSample & o) {
  require_linear_hold_feedback(o);
  const auto & s=o.feedback;
  const bool stationary_mode=s.status->mode_feedback==6 ||
    (s.status->ctrl_mode==0 && s.status->mode_feedback==0);
  // The planner's arrived bit can remain "unreached" after a cancelled L
  // destination, including a healthy stationary MIT hold. It does not measure
  // motion; the fixed motor velocity/span/timestamp proof still applies.
  if (!stationary_mode || (s.status->motion_status!=0 && s.status->motion_status!=1) ||
      std::any_of(s.velocity.begin(),s.velocity.end(),[](double v){return std::abs(v)>.02;}))
    throw std::runtime_error("Linear hold probe must start from stationary existing MIT holding or enabled standby");
}

inline double linear_hold_displacement(const LinearHoldSample & origin,
    const LinearHoldSample & current, const JointHoldGeometry & geometry) {
  const auto a=fast_fk_with_model(geometry.model,*origin.feedback.motor_position,geometry.tool);
  const auto b=fast_fk_with_model(geometry.model,*current.feedback.motor_position,geometry.tool);
  return std::hypot(a.centers[6][0]-b.centers[6][0],a.centers[6][1]-b.centers[6][1],
                    a.centers[6][2]-b.centers[6][2]);
}

inline void require_linear_hold_envelope(const LinearHoldSample & origin,
    const LinearHoldSample & current, const JointHoldGeometry & geometry, bool short_step=false,
    bool reviewed_x5_step=false) {
  require_linear_hold_feedback(current);
  const auto & s=current.feedback;
  for(size_t j=0;j<6;++j) {
    const double velocity_limit=short_step && reviewed_x5_step && j==3?.50:.25;
    if ((*s.motor_position)[j]<geometry.model.joint_lower[j] ||
        (*s.motor_position)[j]>geometry.model.joint_upper[j] ||
        std::abs((*s.motor_position)[j]-(*origin.feedback.motor_position)[j])>(short_step?.04:.015) ||
        std::abs(s.velocity[j])>velocity_limit || s.motor_stamp[j]<origin.feedback.motor_stamp[j])
      throw std::runtime_error("Linear joint observation envelope exceeded: axis="+std::to_string(j+1)+
        " q="+std::to_string((*s.motor_position)[j])+" origin="+std::to_string((*origin.feedback.motor_position)[j])+
        " velocity="+std::to_string(s.velocity[j])+" velocity_limit="+std::to_string(velocity_limit)+
        " motor_kernel_stamp="+std::to_string(s.motor_stamp[j])+" observation_unix="+std::to_string(current.unix_time));
  }
  if (linear_hold_displacement(origin,current,geometry)>(short_step?.008:.003) ||
      geometry.tcp_speed(*s.motor_position,s.velocity)>(short_step?.15:.08))
    throw std::runtime_error("Linear zero-displacement handoff exceeded model TCP observation envelope");
}

inline void require_linear_step(const Vec3 & displacement) {
  size_t nonzero=0;
  for(double value:displacement) {
    if(!std::isfinite(value) || std::abs(value)>.005)
      throw std::invalid_argument("Linear diagnostic displacement must be finite and at most five millimetres");
    if(value!=0.)++nonzero;
  }
  if(nonzero!=1)throw std::invalid_argument("Linear diagnostic step requires exactly one nonzero translation axis");
}

// Recovery of an already aborted L hold. This does not certify raw stillness
// or arrival at the cancelled endpoint. One complete fixed window, never a
// search for a quiet subwindow, precedes the only write: ctrl0/mode0 standby.
class LinearRecoveryObservation {
public:
  explicit LinearRecoveryObservation(const JointHoldGeometry & geometry,
      bool terminated_linear_margin=false,bool terminated_origin_margin=false,bool terminated_auxiliary_margin=false)
      :geometry_(geometry),terminated_linear_margin_(terminated_linear_margin),
       origin_limit_(terminated_origin_margin?.0015:.001),auxiliary_margin_(terminated_auxiliary_margin) {
    if((terminated_origin_margin && !terminated_linear_margin) || (terminated_auxiliary_margin && !terminated_origin_margin))
      throw std::invalid_argument("Origin recovery margin requires the explicit terminated-L policy");
  }
  void observe(const LinearHoldSample & o,int expected_mode=2) {
    require_linear_hold_feedback(o);const auto & f=o.feedback;
    if(f.status->ctrl_mode!=0 || f.status->mode_feedback!=expected_mode ||
        (f.status->motion_status!=0 && f.status->motion_status!=1))
      throw std::runtime_error("L recovery requires already-standby control, not an arrived-target bit");
    if(first_ && (o.unix_time<last_time_ || o.unix_time-last_time_>.025 ||
        f.physical_teach_generation!=first_->feedback.physical_teach_generation))
      throw std::runtime_error("L recovery fixed-window clock or ownership changed");
    Vec6 fine{};std::copy_n(f.position->begin(),6,fine.begin());
    if(!first_) {
      first_=o;motor_lo_=motor_hi_=*f.motor_position;fine_lo_=fine_hi_=fine;
      motor_origin_=fast_fk_with_model(geometry_.model,*f.motor_position,geometry_.tool).centers[6];
      fine_origin_=fast_fk_with_model(geometry_.model,fine,geometry_.tool).centers[6];
    }
    static constexpr Vec6 speeds{{.1,.1,.1,.2,.2,.2}};
    for(size_t j=0;j<6;++j) {
      const auto q=(*f.motor_position)[j];
      if(q<geometry_.model.joint_lower[j] || q>geometry_.model.joint_upper[j] ||
          std::abs(f.velocity[j])>(auxiliary_margin_ && j==4?.3:speeds[j]))throw std::runtime_error("L recovery joint observation bound exceeded");
      strict_velocity_=strict_velocity_ && std::abs(f.velocity[j])<=.02;
      if(f.motor_stamp[j]<motor_stamp_[j] || (motor_stamp_[j]>0 && f.motor_stamp[j]-motor_stamp_[j]>.025))
        throw std::runtime_error("L recovery motor evidence gap");
      if(f.motor_stamp[j]>motor_stamp_[j]){++motor_count_[j];motor_stamp_[j]=f.motor_stamp[j];}
      motor_lo_[j]=std::min(motor_lo_[j],q);motor_hi_[j]=std::max(motor_hi_[j],q);
      fine_lo_[j]=std::min(fine_lo_[j],fine[j]);fine_hi_[j]=std::max(fine_hi_[j],fine[j]);
      const bool wrist_margin=terminated_linear_margin_ && j==3;
      if(motor_hi_[j]-motor_lo_[j]>(wrist_margin?.005:.0021) ||
          fine_hi_[j]-fine_lo_[j]>(wrist_margin?.005:.002))
        throw std::runtime_error("L recovery joint holding span exceeded");
    }
    for(size_t j=0;j<3;++j) {
      if(!std::isfinite(o.fine_stamp[j]) || o.fine_stamp[j]<=0 ||
          o.unix_time-o.fine_stamp[j]<0 || o.unix_time-o.fine_stamp[j]>.025 ||
          o.fine_stamp[j]<fine_stamp_[j] || (fine_stamp_[j]>0 && o.fine_stamp[j]-fine_stamp_[j]>.025))
        throw std::runtime_error("L recovery fine-position evidence gap");
      if(o.fine_stamp[j]>fine_stamp_[j]){++fine_count_[j];fine_stamp_[j]=o.fine_stamp[j];}
    }
    if(geometry_.span_bound(motor_lo_,motor_hi_)>(terminated_linear_margin_?.002:.00075))
      throw std::runtime_error("L recovery motor TCP box exceeded declared policy budget");
    // Fine feedback is an auxiliary coordinate stream. Its fixed-window
    // budget is separate from the tighter motor box and from the unchanged
    // one-millimetre relative displacement agreement below.
    if(geometry_.span_bound(fine_lo_,fine_hi_)>(auxiliary_margin_?.00125:.001))
      throw std::runtime_error("L recovery fine TCP box exceeded declared auxiliary budget");
    if(geometry_.tcp_speed(*f.motor_position,f.velocity)>.05)
      throw std::runtime_error("L recovery model TCP speed exceeded observation bound");
    const auto m=fast_fk_with_model(geometry_.model,*f.motor_position,geometry_.tool).centers[6];
    const auto a=fast_fk_with_model(geometry_.model,fine,geometry_.tool).centers[6];
    Vec3 dm{},difference{};for(size_t j=0;j<3;++j){dm[j]=m[j]-motor_origin_[j];difference[j]=dm[j]-(a[j]-fine_origin_[j]);}
    const double origin_displacement=std::hypot(dm[0],dm[1],dm[2]);
    const double dual_displacement=std::hypot(difference[0],difference[1],difference[2]);
    if(origin_displacement>origin_limit_ || dual_displacement>.001)
      throw std::runtime_error("L recovery displacement budget exceeded: origin="+
        std::to_string(origin_displacement)+" origin_limit="+std::to_string(origin_limit_)+
        " dual="+std::to_string(dual_displacement)+" dual_limit=0.001000");
    last_time_=o.unix_time;
  }
  bool complete() const {
    return first_ && last_time_-first_->unix_time>=5. &&
      *std::min_element(motor_count_.begin(),motor_count_.end())>=450 &&
      *std::min_element(fine_count_.begin(),fine_count_.end())>=850;
  }
  bool strict_velocity() const {return strict_velocity_;}
private:
  const JointHoldGeometry & geometry_;
  bool terminated_linear_margin_{false};
  double origin_limit_{.001};
  bool auxiliary_margin_{false};
  std::optional<LinearHoldSample> first_;
  Vec6 motor_lo_{},motor_hi_{},fine_lo_{},fine_hi_{},motor_stamp_{};
  Vec3 fine_stamp_{},motor_origin_{},fine_origin_{};
  std::array<size_t,6> motor_count_{};std::array<size_t,3> fine_count_{};
  double last_time_{0.};bool strict_velocity_{true};
};

} // namespace detail
} // namespace piper_x_driver
