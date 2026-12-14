// Explicit, finite diagnostic; never registered as an automatic launch action.
#include "piper_x_driver/socketcan_arm.hpp"
#include <yaml-cpp/yaml.h>
#include <cerrno>
#include <csignal>
#include <fcntl.h>
#include <iostream>
#include <system_error>
#include <unistd.h>

namespace {
volatile std::sig_atomic_t requested_signal=0;
void request_cancel(int signal) { requested_signal=signal; }
template<class Values> YAML::Node sequence(const Values & values) {
  YAML::Node n(YAML::NodeType::Sequence);for(const auto & v:values)n.push_back(v);return n;
}
YAML::Node sample(const piper_x_driver::LinearHoldSample & o) {
  const auto & f=o.feedback;YAML::Node n;
  n["unix_time"]=o.unix_time;n["component_age_s"]=sequence(f.age);
  n["motor_age_s"]=sequence(f.motor_age);n["motor_kernel_stamps"]=sequence(f.motor_stamp);
  n["pose_age_s"]=sequence(o.pose_age);n["pose_kernel_stamps"]=sequence(o.pose_stamp);
  n["fine_kernel_stamps"]=sequence(o.fine_stamp);
  if(f.motor_position)n["motor_position"]=sequence(*f.motor_position);
  if(f.position)n["firmware_position"]=sequence(*f.position);
  if(f.pose)n["firmware_pose"]=sequence(*f.pose);
  n["velocity"]=sequence(f.velocity);n["enabled"]=sequence(f.enabled);
  n["physical_teach_active"]=f.physical_teach_active;
  n["physical_teach_pending"]=f.physical_teach_pending;
  n["physical_teach_generation"]=f.physical_teach_generation;
  if(f.status) {auto s=n["status"];s["ctrl_mode"]=f.status->ctrl_mode;
    s["mode_feedback"]=f.status->mode_feedback;s["arm_status"]=f.status->arm_status;
    s["motion_status"]=f.status->motion_status;s["teach_status"]=f.status->teach_status;
    s["trajectory_num"]=f.status->trajectory_num;s["err_code"]=f.status->err_code;}
  return n;
}
YAML::Node report(const piper_x_driver::LinearHoldProbeResult & r) {
  YAML::Node n;n["success"]=r.success;n["phase"]=r.phase;n["error"]=r.error;
  n["failure_phase"]=r.failure_phase;n["cleanup_failure_phase"]=r.cleanup_failure_phase;
  n["cleanup_error"]=r.cleanup_error;n["mode_attempted"]=r.mode_attempted;
  n["mode_confirmed"]=r.mode_confirmed;n["abort_attempted"]=r.abort_attempted;
  n["abort_tx_confirmed"]=r.abort_tx_confirmed;n["idle_confirmed"]=r.idle_confirmed;
  n["stationary_confirmed"]=r.stationary_confirmed;n["standby_confirmed"]=r.standby_confirmed;
  n["displacement_m"]=sequence(r.displacement_m);n["endpoint_confirmed"]=r.endpoint_confirmed;
  n["endpoint_error_m"]=r.endpoint_error_m;
  n["recovery_only"]=r.recovery_only;n["position_hold_confirmed"]=r.position_hold_confirmed;
  n["recovery_confirmed"]=r.recovery_confirmed;n["cancellation_requested"]=r.cancellation_requested;
  n["terminated_control_closed"]=r.terminated_control_closed;
  n["zero_hold_observation_complete"]=r.zero_hold_observation_complete;
  n["zero_hold_accuracy_passed"]=r.zero_hold_accuracy_passed;
  n["zero_hold_max_displacement_m"]=r.zero_hold_max_displacement_m;
  n["bounded_standby_entry_requested"]=r.bounded_standby_entry_requested;
  n["bounded_standby_entry_confirmed"]=r.bounded_standby_entry_confirmed;
  // This reports velocity samples only; bounded entry does not certify the
  // legacy one-encoder-step position-span gate. Independent raw audit remains separate.
  n["entry_observed_velocity_below_0_02"]=r.entry_strict_stationary_confirmed;
  if(r.initial)n["initial"]=sample(*r.initial);
  if(r.last)n["last"]=sample(*r.last);
  n["observations"]=YAML::Node(YAML::NodeType::Sequence);
  for(const auto & o:r.observations)n["observations"].push_back(sample(o));
  n["events"]=YAML::Node(YAML::NodeType::Sequence);
  for(const auto & e:r.events) {YAML::Node v;v["phase"]=e.phase;v["unix_time"]=e.unix_time;
    v["tx_confirmed"]=e.tx_confirmed;n["events"].push_back(v);}
  return n;
}
void save_new(const std::string & path,const YAML::Node & data) {
  YAML::Emitter out;out.SetDoublePrecision(17);out<<data;
  if(!out.good())throw std::runtime_error("Cannot serialize diagnostic report");
  const int fd=::open(path.c_str(),O_WRONLY|O_CREAT|O_EXCL|O_CLOEXEC,0600);
  if(fd<0)throw std::system_error(errno,std::generic_category(),"Create diagnostic evidence");
  const std::string text=std::string(out.c_str())+"\n";size_t written=0;
  try {while(written<text.size()) {
    const auto count=::write(fd,text.data()+written,text.size()-written);
    if(count<0 && errno==EINTR)continue;
    if(count<=0)throw std::system_error(errno,std::generic_category(),"Write diagnostic evidence");
    written+=size_t(count);
  }
  if(::fsync(fd))throw std::system_error(errno,std::generic_category(),"Sync diagnostic evidence");
  }catch(...){::close(fd);throw;}::close(fd);
}
}
int main(int argc,char ** argv) {
  if(argc!=3 || (std::string(argv[1])!="--execute-zero-hold" && std::string(argv[1])!="--execute-relative-step" && std::string(argv[1])!="--execute-bounded-standby-x5" && std::string(argv[1])!="--recover-bounded-linear-standby" && std::string(argv[1])!="--recover-terminated-standby" && std::string(argv[1])!="--recover-terminated-linear-v3" && std::string(argv[1])!="--recover-terminated-linear-v4" && std::string(argv[1])!="--recover-terminated-linear-v5")) {
    std::cerr<<"Usage: linear_hold_probe (--execute-zero-hold|--execute-relative-step|--execute-bounded-standby-x5|--recover-bounded-linear-standby|--recover-terminated-standby|--recover-terminated-linear-v3|--recover-terminated-linear-v4|--recover-terminated-linear-v5) REQUEST.yaml\n"
      <<"Request keys: channel, model_urdf, tool_offset[3], output (new YAML file).\n"
      <<"Relative step additionally requires displacement_m[3]: one axis, at most 5 mm.\n"
      <<"Requires exclusive existing stationary enabled MIT holding or ctrl0/mode0 standby. Never enables motors or changes gains.\n";
    return argc==2 && std::string(argv[1])=="--help"?0:1;
  }
  struct sigaction action{};action.sa_handler=request_cancel;sigemptyset(&action.sa_mask);
  if(sigaction(SIGINT,&action,nullptr) || sigaction(SIGTERM,&action,nullptr))return 1;
  std::string output;YAML::Node document;bool evidence_started=false;
  try {
    const auto request=YAML::LoadFile(argv[2]);
    const bool bounded_entry=std::string(argv[1])=="--execute-bounded-standby-x5";
    const bool step=bounded_entry || std::string(argv[1])=="--execute-relative-step";
    const bool terminated_auxiliary_margin=std::string(argv[1])=="--recover-terminated-linear-v5";
    const bool terminated_origin_margin=terminated_auxiliary_margin || std::string(argv[1])=="--recover-terminated-linear-v4";
    const bool terminated_linear_margin=terminated_origin_margin || std::string(argv[1])=="--recover-terminated-linear-v3";
    const bool close_terminated=terminated_linear_margin || std::string(argv[1])=="--recover-terminated-standby";
    const bool recovery=close_terminated || std::string(argv[1])=="--recover-bounded-linear-standby";
    if(!request.IsMap() || request.size()!=(step?5u:4u))throw std::invalid_argument("Exactly the documented request keys required");
    piper_x_driver::Vec3 displacement{};
    if(step) {
      const auto delta=request["displacement_m"];
      if(!delta.IsSequence() || delta.size()!=3)throw std::invalid_argument("Three displacement coordinates required");
      for(size_t i=0;i<3;++i)displacement[i]=delta[i].as<double>();
      piper_x_driver::detail::require_linear_step(displacement);
      if(bounded_entry && displacement!=piper_x_driver::Vec3{{.005,0.,0.}})throw std::invalid_argument("Bounded standby entry requires exact +X5mm");
    }
    const auto channel=request["channel"].as<std::string>();
    const auto model=request["model_urdf"].as<std::string>();
    const auto t=request["tool_offset"];
    if(channel.empty() || model.empty() || !t.IsSequence() || t.size()!=3)
      throw std::invalid_argument("Explicit channel, model and three tool coordinates required");
    output=request["output"].as<std::string>();
    if(output.empty() || ::access(output.c_str(),F_OK)==0)
      throw std::invalid_argument("New diagnostic output path required");
    const piper_x_driver::Vec3 tool{{t[0].as<double>(),t[1].as<double>(),t[2].as<double>()}};
    auto geometry=std::make_shared<const piper_x_driver::detail::JointHoldGeometry>(
      piper_x_driver::load_arm_chain_model(model),tool);
    document["request"]=request;document["status"]="starting";
    document["pid"]=::getpid();document["physical_accuracy_verified"]=false;
    document["close_terminated_control_requested"]=close_terminated;
    document["entry_policy"]=bounded_entry?"linear_bounded_standby_v1":"strict_stationary_entry_v1";
    auto limits=document["diagnostic_observation_limits"];
    limits["tcp_speed_m_s"]=recovery?.05:step?.15:.08;
    limits["pre_step_zero_hold_tcp_speed_m_s"]=.08;
    limits["tcp_displacement_m"]=recovery?.001:step?.008:.003;
    limits["joint_excursion_rad"]=step?.04:.015;
    piper_x_driver::Vec6 axis_limits{{.25,.25,.25,.25,.25,.25}};
    if(step && displacement==piper_x_driver::Vec3{{.005,0.,0.}})axis_limits[3]=.50;
    limits["active_step_joint_speed_rad_s"]=sequence(axis_limits);
    limits["zero_hold_joint_speed_rad_s"]=.25;
    limits["acceptance_tcp_speed_m_s"]=.1;limits["acceptance_position_m"]=.001;
    limits["diagnostic_margin_is_not_acceptance"]=true;
    if(recovery) {
      limits["recovery_policy"]=terminated_auxiliary_margin?"linear_terminated_recovery_v5":terminated_origin_margin?"linear_terminated_recovery_v4":terminated_linear_margin?"linear_terminated_recovery_v3":"linear_bounded_hold_v2";
      limits["motor_origin_limit_m"]=terminated_origin_margin?.0015:.001;
      limits["motor_tcp_box_m"]=terminated_linear_margin?.002:.00075;limits["fine_tcp_box_m"]=terminated_auxiliary_margin?.00125:.001;
      limits["j5_speed_limit_rad_s"]=terminated_auxiliary_margin?.3:.2;
      limits["dual_displacement_m"]=.001;
      limits["j4_motor_span_rad"]=terminated_linear_margin?.005:.0021;
      limits["j4_fine_span_rad"]=terminated_linear_margin?.005:.002;
    }
    save_new(output+".started.yaml",document);evidence_started=true;
    if(requested_signal)throw std::runtime_error("Cancelled before opening CAN owner");
    piper_x_driver::SocketCanArm arm(channel,piper_x_driver::SocketCanArm::Access::Control);
    auto result=recovery?arm.recover_bounded_linear_standby(geometry,[]{return requested_signal!=0;},close_terminated,terminated_linear_margin,terminated_origin_margin,terminated_auxiliary_margin):
      bounded_entry?arm.probe_firmware_linear_step_from_bounded_standby(geometry,displacement,[]{return requested_signal!=0;}):
      step?arm.probe_firmware_linear_step(geometry,displacement,[]{return requested_signal!=0;}):
      arm.probe_firmware_linear_hold(geometry,[]{return requested_signal!=0;});
    arm.close();
    if(requested_signal) {
      result.cancellation_requested=true;result.success=false;
      if(result.error.empty())result.error="Diagnostic cancelled before final report";
    }
    document["status"]=result.cancellation_requested?"cancelled":result.success?"succeeded":"failed";
    document["termination_signal"]=int(requested_signal);document["result"]=report(result);
    save_new(output,document);
    std::cout<<document["status"].as<std::string>()<<": "<<result.error<<" / "<<result.cleanup_error<<std::endl;
    return result.success?0:2;
  }catch(const std::exception & e) {
    std::cerr<<e.what()<<std::endl;
    if(evidence_started)try {document["status"]="failed";document["exception"]=e.what();
      document["termination_signal"]=int(requested_signal);save_new(output,document);
    }catch(const std::exception & save_error){std::cerr<<save_error.what()<<std::endl;}
    return 2;
  }
}
