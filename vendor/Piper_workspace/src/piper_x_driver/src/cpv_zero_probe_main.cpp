// Explicit fixed diagnostics. No launch registration or streaming endpoint.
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
void cancel(int value){requested_signal=value;}
template<class T> YAML::Node seq(const T & values){YAML::Node n(YAML::NodeType::Sequence);for(const auto & v:values)n.push_back(v);return n;}
YAML::Node sample(const piper_x_driver::LinearHoldSample & o){
  YAML::Node n;const auto & f=o.feedback;n["unix_time"]=o.unix_time;
  n["component_age_s"]=seq(f.age);n["motor_age_s"]=seq(f.motor_age);n["motor_kernel_stamps"]=seq(f.motor_stamp);
  n["fine_kernel_stamps"]=seq(o.fine_stamp);n["pose_kernel_stamps"]=seq(o.pose_stamp);n["pose_age_s"]=seq(o.pose_age);
  if(f.motor_position)n["motor_position"]=seq(*f.motor_position);
  if(f.position)n["firmware_position"]=seq(*f.position);
  if(f.pose)n["firmware_pose"]=seq(*f.pose);
  n["velocity"]=seq(f.velocity);n["enabled"]=seq(f.enabled);
  n["physical_teach_active"]=f.physical_teach_active;n["physical_teach_pending"]=f.physical_teach_pending;
  n["physical_teach_generation"]=f.physical_teach_generation;
  if(f.status){auto s=n["status"];s["ctrl_mode"]=f.status->ctrl_mode;s["mode_feedback"]=f.status->mode_feedback;
    s["arm_status"]=f.status->arm_status;s["teach_status"]=f.status->teach_status;
    s["motion_status"]=f.status->motion_status;s["err_code"]=f.status->err_code;}
  return n;
}
YAML::Node result(const piper_x_driver::CpvVelocityZeroResult & r){
  YAML::Node n;
#define FIELD(name) n[#name]=r.name
  FIELD(success);FIELD(phase);FIELD(failure_phase);FIELD(error);FIELD(cleanup_failure_phase);FIELD(cleanup_error);
  FIELD(mode_attempted);FIELD(mode_confirmed);FIELD(zero_attempted);FIELD(zero_tx_confirmed);FIELD(zero_readback_confirmed);
  FIELD(observation_complete);FIELD(position_restore_attempted);FIELD(position_restore_tx_confirmed);
  FIELD(stationary_confirmed);FIELD(cancellation_requested);FIELD(max_displacement_m);
#undef FIELD
  n["zero_position_accuracy_passed"]=r.observation_complete && r.max_displacement_m<=.001;
  n["restored_motor_target"]=seq(r.restored_motor_target);
  if(r.initial)n["initial"]=sample(*r.initial);
  if(r.last)n["last"]=sample(*r.last);
  n["observations"]=YAML::Node(YAML::NodeType::Sequence);for(const auto & s:r.observations)n["observations"].push_back(sample(s));
  n["events"]=YAML::Node(YAML::NodeType::Sequence);
  for(const auto & e:r.events){YAML::Node v;v["phase"]=e.phase;v["unix_time"]=e.unix_time;v["tx_confirmed"]=e.tx_confirmed;n["events"].push_back(v);}
  return n;
}
YAML::Node result(const piper_x_driver::CpvAuxiliaryZeroResult & r){
  auto n=result(static_cast<const piper_x_driver::CpvVelocityZeroResult &>(r));
  n["attempted"]=seq(r.attempted);n["transmitted"]=seq(r.transmitted);n["acknowledged"]=seq(r.acknowledged);
  n["response_received"]=seq(r.response_received);n["zero_write_unix"]=seq(r.zero_write_unix);
  n["response_unix"]=seq(r.response_unix);n["measured_velocity_raw"]=seq(r.measured_velocity_raw);
  n["fixed_window_counts"]=seq(r.fixed_window_counts);n["fixed_window_begin_unix"]=r.fixed_window_begin_unix;
  n["fixed_window_end_unix"]=r.fixed_window_end_unix;n["zero_retained"]=r.zero_retained;
  n["response_semantics"]="ASP measured velocity, not target-register echo; zero retention is finite observed evidence only";
  return n;
}
YAML::Node result(const piper_x_driver::CpvVelocityPulseResult & r){
  auto n=result(static_cast<const piper_x_driver::CpvVelocityZeroResult &>(r));
  n.remove("zero_position_accuracy_passed");
#define FIELD(name) n[#name]=r.name
  FIELD(retain_zero_requested);FIELD(zero_hold_retained);FIELD(zero_hold_retained_unix_s);
  FIELD(reference_ack_failed);FIELD(ack_abort_retention_attempted);FIELD(ack_abort_post_zero_ack_observed);
  FIELD(ack_abort_zero_retained);FIELD(ack_abort_retention_error);
  n["ack_abort_ack_semantics"]="Unsequenced AC after zero is observed, not proof for the missing reference or uniquely attributable zero ACK; TX, measured response, full5s and strict stop are separate.";
  n["retained_zero_motor_reference"]=seq(r.retained_zero_motor_reference);
  FIELD(smooth_trajectory);FIELD(smooth_reference_complete);FIELD(reference_ack_waiting);FIELD(final_reference_acknowledged);FIELD(reference_ack_wait_max_gap_s);FIELD(last_reference_write_gap_s);FIELD(reference_start_unix);FIELD(reference_start_monotonic);FIELD(reference_origin);FIELD(reference_displacement_rad);
  FIELD(final_zero_reference_coalesced_count);FIELD(first_final_zero_coalesced_elapsed);
  FIELD(pulse_attempted);FIELD(pulse_tx_confirmed);FIELD(pulse_readback_confirmed);
  FIELD(existing_cpv_entry);FIELD(existing_cpv_entry_confirmed);
  FIELD(pulse_stop_attempted);FIELD(pulse_stop_tx_confirmed);FIELD(pulse_stop_readback_confirmed);
  FIELD(pulse_observation_complete);FIELD(pulse_start_monotonic_s);FIELD(pulse_stop_monotonic_s);
  FIELD(pulse_stop_unix_s);FIELD(pulse_stop_error);
  FIELD(pulse_command_acknowledged);FIELD(pulse_query_attempted);FIELD(pulse_feedback_received);
  FIELD(pulse_feedback_raw);FIELD(pulse_feedback_unix_s);FIELD(pulse_ack_unix_s);
  FIELD(pulse_query_unix_s);FIELD(pulse_query_monotonic_s);FIELD(pulse_motor_coverage_confirmed);
  FIELD(pulse_stop_query_attempted);FIELD(pulse_stop_feedback_received);FIELD(pulse_stop_feedback_raw);
  FIELD(pulse_stop_feedback_unix_s);FIELD(pulse_stop_feedback_near_zero);FIELD(pulse_stop_command_acknowledged);
  FIELD(initial_zero_feedback_received);FIELD(initial_zero_feedback_raw);FIELD(initial_zero_feedback_near_zero);
  FIELD(initial_zero_recheck_attempted);FIELD(initial_zero_command_acknowledged);FIELD(initial_zero_bounded_baseline_confirmed);FIELD(initial_baseline_begin_unix_s);FIELD(initial_baseline_end_unix_s);FIELD(initial_baseline_max_displacement_m);FIELD(initial_baseline_peak_tcp_m_s);FIELD(initial_zero_first_feedback_raw);FIELD(initial_zero_first_feedback_unix_s);FIELD(initial_zero_feedback_unix_s);FIELD(initial_zero_query_unix_s);
  FIELD(pulse_velocity_rad_s);FIELD(zero_dwell_requested);FIELD(zero_dwell_attempted);
  FIELD(zero_dwell_complete);FIELD(zero_dwell_j4_quiet);
  FIELD(zero_dwell_begin_unix_s);FIELD(zero_dwell_end_unix_s);FIELD(zero_dwell_requested_s);
  for(const auto count:r.zero_dwell_counts)n["zero_dwell_counts"].push_back(count);
  n["zero_dwell_peak_velocity"]=seq(r.zero_dwell_peak_velocity);
  for(const auto count:r.pulse_counts)n["pulse_counts"].push_back(count);
  n["pulse_feedback_semantics"]="measured_velocity; exact command match is diagnostic, not a target-register contract";
#undef FIELD
  n["reference_motor_seed"]=seq(r.reference_motor_seed);
  n["velocity_writes"]=YAML::Node(YAML::NodeType::Sequence);
  for(const auto & w:r.velocity_writes){YAML::Node x;
#define WRITE_FIELD(name) x[#name]=w.name
    WRITE_FIELD(write_unix);WRITE_FIELD(write_monotonic);WRITE_FIELD(source_unix);WRITE_FIELD(elapsed);
    WRITE_FIELD(measured_position);WRITE_FIELD(reference_position);WRITE_FIELD(source_reference_position);
    WRITE_FIELD(feedforward_velocity);WRITE_FIELD(correction_velocity);WRITE_FIELD(filtered_correction_velocity);WRITE_FIELD(correction_filter_time_s);WRITE_FIELD(encoded_velocity);WRITE_FIELD(tx_confirmed);WRITE_FIELD(acknowledged);WRITE_FIELD(acknowledgement_unix);WRITE_FIELD(acknowledgement_received_monotonic);
#undef WRITE_FIELD
    n["velocity_writes"].push_back(x);
  }
  n["trajectory_accuracy_verified"]=false;
  return n;
}
void save(const std::string & path,const YAML::Node & n){
  YAML::Emitter out;out.SetDoublePrecision(17);out<<n;if(!out.good())throw std::runtime_error("Cannot serialize CPV zero evidence");
  const int fd=::open(path.c_str(),O_WRONLY|O_CREAT|O_EXCL|O_CLOEXEC,0600);
  if(fd<0)throw std::system_error(errno,std::generic_category(),"Create CPV zero evidence");
  const std::string data=std::string(out.c_str())+"\n";size_t done=0;
  try{while(done<data.size()) {const auto k=::write(fd,data.data()+done,data.size()-done);
    if(k<0 && errno==EINTR)continue;
    if(k<=0)throw std::system_error(errno,std::generic_category(),"Write CPV zero evidence");
    done+=size_t(k);}
    if(::fsync(fd))throw std::system_error(errno,std::generic_category(),"Sync CPV zero evidence");
  }catch(...){::close(fd);throw;}::close(fd);
}
}
int main(int argc,char ** argv){
  const bool recoveryzero=argc==3 && std::string(argv[1])=="--execute-j1-j4-j6-zero-from-hold";
  const bool auxzero=recoveryzero || argc==3 && std::string(argv[1])=="--execute-j1-j6-zero-from-hold";
  const bool lead30=argc==3 && (std::string(argv[1])=="--execute-j4-smooth060-lead030" || std::string(argv[1])=="--execute-j4-smooth-positive060-lead030");
  const bool correction_filter20=argc==3 && (std::string(argv[1])=="--execute-j4-smooth060-correction-filter20" || std::string(argv[1])=="--execute-j4-smooth-positive060-correction-filter20");
  const bool sixty=lead30 || correction_filter20 || argc==3 && (std::string(argv[1])=="--execute-j4-smooth060-lead060-p20-ff115-zero5000-retain-zero" || std::string(argv[1])=="--execute-j4-smooth-positive060-lead060-p20-ff115-zero5000-retain-zero");
  const bool ff115=sixty || argc==3 && (std::string(argv[1])=="--execute-j4-smooth040-lead060-p20-ff115-zero5000-retain-zero" || std::string(argv[1])=="--execute-j4-smooth-positive040-lead060-p20-ff115-zero5000-retain-zero");
  const bool position20=ff115 || argc==3 && (std::string(argv[1])=="--execute-j4-smooth040-lead060-p20-zero5000-retain-zero" || std::string(argv[1])=="--execute-j4-smooth-positive040-lead060-p20-zero5000-retain-zero");
  const bool position15=argc==3 && (std::string(argv[1])=="--execute-j4-smooth040-lead060-p15-zero5000-retain-zero" || std::string(argv[1])=="--execute-j4-smooth-positive040-lead060-p15-zero5000-retain-zero");
  const bool lead60=position20 || position15 || (argc==3 && (std::string(argv[1])=="--execute-j4-smooth040-lead060-zero5000-retain-zero" || std::string(argv[1])=="--execute-j4-smooth-positive040-lead060-zero5000-retain-zero"));
  const bool forty_displacement=lead60 || (argc==3 && (std::string(argv[1])=="--execute-j4-smooth040-lead040-zero5000-retain-zero" || std::string(argv[1])=="--execute-j4-smooth-positive040-lead040-zero5000-retain-zero"));
  const bool lead40=forty_displacement || (argc==3 && (std::string(argv[1])=="--execute-j4-smooth020-lead040-zero5000-retain-zero" || std::string(argv[1])=="--execute-j4-smooth-positive020-lead040-zero5000-retain-zero"));
  const bool double_displacement=lead40 || (argc==3 && (std::string(argv[1])=="--execute-j4-smooth020-zero5000-retain-zero" || std::string(argv[1])=="--execute-j4-smooth-positive020-zero5000-retain-zero"));
  const bool retain_zero=double_displacement || (argc==3 && (std::string(argv[1])=="--execute-j4-smooth010-zero5000-retain-zero" || std::string(argv[1])=="--execute-j4-smooth-positive010-zero5000-retain-zero"));
  const bool positive=argc==3 && (std::string(argv[1])=="--execute-j4-smooth-positive060-lead030" || std::string(argv[1])=="--execute-j4-smooth-positive060-correction-filter20" || std::string(argv[1])=="--execute-j4-smooth-positive060-lead060-p20-ff115-zero5000-retain-zero" || std::string(argv[1])=="--execute-j4-smooth-positive040-lead060-p20-ff115-zero5000-retain-zero" || std::string(argv[1])=="--execute-j4-smooth-positive040-lead060-p20-zero5000-retain-zero" || std::string(argv[1])=="--execute-j4-smooth-positive040-lead060-p15-zero5000-retain-zero" || std::string(argv[1])=="--execute-j4-smooth-positive040-lead060-zero5000-retain-zero" || std::string(argv[1])=="--execute-j4-smooth-positive040-lead040-zero5000-retain-zero" || std::string(argv[1])=="--execute-j4-smooth-positive020-lead040-zero5000-retain-zero" || std::string(argv[1])=="--execute-j4-smooth-positive020-zero5000-retain-zero" || std::string(argv[1])=="--execute-j4-smooth-positive010-zero5000-from-hold" || std::string(argv[1])=="--execute-j4-smooth-positive010-zero5000-retain-zero");
  const bool zero5000=retain_zero || positive || (argc==3 && std::string(argv[1])=="--execute-j4-smooth010-zero5000-from-hold");
  const bool smooth=zero5000 || (argc==3 && std::string(argv[1])=="--execute-j4-smooth010-from-hold");
  const bool brake500=smooth || (argc==3 && std::string(argv[1])=="--execute-j4-pulse-negative040-brake500-from-hold");
  const bool negative040=brake500 || (argc==3 && std::string(argv[1])=="--execute-j4-pulse-negative040-250ms-from-hold");
  const bool pulse040=argc==3 && std::string(argv[1])=="--execute-j4-pulse040-250ms-from-hold";
  const bool held=negative040 || pulse040 || (argc==3 && std::string(argv[1])=="--execute-j4-pulse010-250ms-from-hold");
  const bool pulse=held || (argc==3 && std::string(argv[1])=="--execute-j4-pulse010-250ms");
  if(argc!=3 || (std::string(argv[1])!="--execute-j4-zero" && !pulse && !auxzero)){
    std::cout<<"Usage: cpv_zero_probe (--execute-j4-smooth060-lead030 | --execute-j4-smooth-positive060-lead030 | --execute-j1-j4-j6-zero-from-hold | --execute-j4-smooth060-correction-filter20 | --execute-j4-smooth-positive060-correction-filter20 | --execute-j4-smooth060-lead060-p20-ff115-zero5000-retain-zero | --execute-j4-smooth-positive060-lead060-p20-ff115-zero5000-retain-zero | --execute-j1-j6-zero-from-hold | --execute-j4-smooth040-lead060-p20-ff115-zero5000-retain-zero | --execute-j4-smooth-positive040-lead060-p20-ff115-zero5000-retain-zero | --execute-j4-smooth040-lead060-p20-zero5000-retain-zero | --execute-j4-smooth-positive040-lead060-p20-zero5000-retain-zero | --execute-j4-smooth040-lead060-p15-zero5000-retain-zero | --execute-j4-smooth-positive040-lead060-p15-zero5000-retain-zero | --execute-j4-smooth040-lead060-zero5000-retain-zero | --execute-j4-smooth-positive040-lead060-zero5000-retain-zero | --execute-j4-smooth040-lead040-zero5000-retain-zero | --execute-j4-smooth-positive040-lead040-zero5000-retain-zero | --execute-j4-smooth020-lead040-zero5000-retain-zero | --execute-j4-smooth-positive020-lead040-zero5000-retain-zero | --execute-j4-smooth020-zero5000-retain-zero | --execute-j4-smooth-positive020-zero5000-retain-zero | --execute-j4-smooth010-zero5000-retain-zero | --execute-j4-smooth-positive010-zero5000-retain-zero | --execute-j4-smooth-positive010-zero5000-from-hold | --execute-j4-smooth010-zero5000-from-hold | --execute-j4-smooth010-from-hold | --execute-j4-zero | --execute-j4-pulse010-250ms | --execute-j4-pulse010-250ms-from-hold | --execute-j4-pulse040-250ms-from-hold | --execute-j4-pulse-negative040-250ms-from-hold | --execute-j4-pulse-negative040-brake500-from-hold) REQUEST.yaml\n"
      <<"Exactly channel, model_urdf, tool_offset[3], output. Requires stationary enabled MIT and exclusive CAN.\n"
      <<"Preloads measured CPV positions, commands ONLY J4 zero velocity for one second, restores position and checks stop.\n"
      <<"Never enables motors or writes gains. Nonzero CPV velocity and communication-loss behaviour are not validated.\n";
    std::cout<<"The pulse option additionally commands exactly J4 +0.010 rad/s for 250ms with a separate host zero timer.\n"
      <<"The pulse040 option uses +0.040 rad/s only from held CPV with the same timer and bounds.\nIt is a finite diagnostic, not a firmware deadman or arbitrary velocity-stream interface.\n";
    return argc==2 && std::string(argv[1])=="--help"?0:1;
  }
  struct sigaction sa{};sa.sa_handler=cancel;sigemptyset(&sa.sa_mask);
  if(sigaction(SIGINT,&sa,nullptr) || sigaction(SIGTERM,&sa,nullptr))return 1;
  std::string output;YAML::Node document;bool started=false;
  try {
    const auto request=YAML::LoadFile(argv[2]);
    if(!request.IsMap() || request.size()!=4 || !request["channel"] || !request["model_urdf"] || !request["tool_offset"] || !request["output"])
      throw std::invalid_argument("Exactly the documented CPV zero keys required");
    const auto channel=request["channel"].as<std::string>(),model=request["model_urdf"].as<std::string>();const auto t=request["tool_offset"];
    output=request["output"].as<std::string>();
    if(channel.empty() || model.empty() || output.empty() || ::access(output.c_str(),F_OK)==0 || !t.IsSequence() || t.size()!=3)
      throw std::invalid_argument("Explicit channel, model, new output and three tool coordinates required");
    auto geometry=std::make_shared<const piper_x_driver::detail::JointHoldGeometry>(piper_x_driver::load_arm_chain_model(model),
      piper_x_driver::Vec3{{t[0].as<double>(),t[1].as<double>(),t[2].as<double>()}});
    document["request"]=request;document["pid"]=::getpid();document["status"]="starting";
    document["physical_accuracy_verified"]=false;document["nonzero_velocity_validated"]=false;
    document["diagnostic"]=lead30?(positive?"j4_smooth_positive060_lead030":"j4_smooth060_lead030"):recoveryzero?"j1_j4_j6_zero_fixed5s_from_hold":correction_filter20?(positive?"j4_smooth_positive060_correction_filter20":"j4_smooth060_correction_filter20"):sixty?(positive?"j4_smooth_positive060_lead060_p20_ff115_zero5000_retain_zero":"j4_smooth060_lead060_p20_ff115_zero5000_retain_zero"):auxzero?"j1_j6_zero_fixed5s_from_hold":ff115?(positive?"j4_smooth_positive040_lead060_p20_ff115_zero5000_retain_zero":"j4_smooth040_lead060_p20_ff115_zero5000_retain_zero"):position20?(positive?"j4_smooth_positive040_lead060_p20_zero5000_retain_zero":"j4_smooth040_lead060_p20_zero5000_retain_zero"):position15?(positive?"j4_smooth_positive040_lead060_p15_zero5000_retain_zero":"j4_smooth040_lead060_p15_zero5000_retain_zero"):lead60?(positive?"j4_smooth_positive040_lead060_zero5000_retain_zero":"j4_smooth040_lead060_zero5000_retain_zero"):forty_displacement?(positive?"j4_smooth_positive040_lead040_zero5000_retain_zero":"j4_smooth040_lead040_zero5000_retain_zero"):lead40?(positive?"j4_smooth_positive020_lead040_zero5000_retain_zero":"j4_smooth020_lead040_zero5000_retain_zero"):double_displacement?(positive?"j4_smooth_positive020_zero5000_retain_zero":"j4_smooth020_zero5000_retain_zero"):retain_zero?(positive?"j4_smooth_positive010_zero5000_retain_zero":"j4_smooth010_zero5000_retain_zero"):positive?"j4_smooth_positive010_zero5000_from_hold":zero5000?"j4_smooth010_zero5000_from_hold":smooth?"j4_smooth010_from_hold":brake500?"j4_pulse_negative040_brake500_from_hold":negative040?"j4_pulse_negative040_250ms_from_hold":pulse040?"j4_pulse040_250ms_from_hold":held?"j4_pulse010_250ms_from_hold":pulse?"j4_pulse010_250ms":"j4_zero";
    auto limits=document["diagnostic_observation_limits"];limits["retain_confirmed_zero_after_full_braking"]=retain_zero;limits["retain_zero_final_strict_stop_v3"]=retain_zero;limits["tcp_displacement_m"]=sixty?.02:forty_displacement?.014:double_displacement?.008:pulse?.005:.003;limits["tcp_speed_m_s"]=pulse?.15:.08;
    limits["p20_missing_ack_bounded_zero_cleanup_v1"]=position20;
    limits["joint_excursion_rad"]=.015;
    if(double_displacement)limits["joint_excursion_rad"]=seq(piper_x_driver::Vec6{{.015,.015,.015,sixty?.075:forty_displacement?.055:.03,.015,.015}});
    if(pulse)limits["joint_speed_rad_s"]=seq(piper_x_driver::Vec6{{.25,.25,.25,.5,.25,.25}});
    else limits["joint_speed_rad_s"]=.25;
    limits["acceptance_position_m"]=.001;limits["acceptance_actual_speed_m_s"]=.1;
    limits["commanded_j4_velocity_rad_s"]=negative040?-.04:pulse040?.04:pulse?.01:0.;limits["pulse_duration_s"]=pulse?.25:0.;limits["zero_observation_s"]=1.;limits["post_pulse_zero_observation_s"]=zero5000?5.:brake500?.5:0.;
    if(smooth){limits["correction_filter_time_s"]=correction_filter20?.020:0.;limits["reference_displacement_rad"]=(positive?1.:-1.)*(sixty?.06:forty_displacement?.04:double_displacement?.02:.01);limits["reference_duration_s"]=.6;
      limits["feedforward_scale"]=ff115?1.15:1.;limits["feedforward_lead_s"]=lead30?.03:lead60?.06:lead40?.04:0.;limits["endpoint_correction_s"]=.4;limits["velocity_cap_rad_s"]=sixty?.30:forty_displacement?.20:double_displacement?.12:.08;limits["position_gain_s_inv"]=position20?20.:position15?15.:10.;
      limits["command_period_s"]=.01;limits["max_write_gap_s"]=.02;limits["max_source_age_s"]=.02;
      limits["independent_zero_deadline_s"]=1.;limits.remove("commanded_j4_velocity_rad_s");limits.remove("pulse_duration_s");}
    if(auxzero) {
      limits.remove("commanded_j4_velocity_rad_s");if(recoveryzero)limits["zero_axes"]=seq(std::array<int,3>{{1,4,6}});else limits["zero_axes"]=seq(std::array<int,2>{{1,6}});
      limits["joint_excursion_rad"]=.01;limits["joint_speed_rad_s"]=.25;
      limits["zero_observation_s"]=5.;limits["no_position_or_gain_writes"]=true;
      limits["strict_stop_window_s"]=1.;limits["strict_stop_speed_rad_s"]=.02;
      limits["strict_stop_wait_limit_s"]=4.;limits["no_nonzero_velocity_command"]=true;
    }
    save(output+".started.yaml",document);started=true;
    if(requested_signal)throw std::runtime_error("Cancelled before CPV zero transport open");
    piper_x_driver::SocketCanArm arm(channel,piper_x_driver::SocketCanArm::Access::Control,false,true);
    bool success=false;
    if(auxzero){const auto r=recoveryzero?arm.probe_cpv_j1_j4_j6_zero_from_hold(geometry,[]{return requested_signal!=0;}):arm.probe_cpv_j1_j6_zero_from_hold(geometry,[]{return requested_signal!=0;});
      success=r.success;document["result"]=result(r);}
    else if(lead30){const auto r=arm.probe_cpv_j4_smooth060_lead030_retain_zero_from_hold(geometry,positive,[]{return requested_signal!=0;});
      success=r.success;document["result"]=result(r);}
    else if(correction_filter20){const auto r=arm.probe_cpv_j4_smooth060_correction_filter20_from_hold(geometry,positive,[]{return requested_signal!=0;});
      success=r.success;document["result"]=result(r);}
    else if(sixty){const auto r=arm.probe_cpv_j4_smooth060_lead060_p20_ff115_retain_zero_from_hold(geometry,positive,[]{return requested_signal!=0;});
      success=r.success;document["result"]=result(r);}
    else if(ff115){const auto r=arm.probe_cpv_j4_smooth040_lead060_p20_ff115_retain_zero_from_hold(geometry,positive,[]{return requested_signal!=0;});
      success=r.success;document["result"]=result(r);}
    else if(position20){const auto r=arm.probe_cpv_j4_smooth040_lead060_p20_retain_zero_from_hold(geometry,positive,[]{return requested_signal!=0;});
      success=r.success;document["result"]=result(r);}
    else if(position15){const auto r=arm.probe_cpv_j4_smooth040_lead060_p15_retain_zero_from_hold(geometry,positive,[]{return requested_signal!=0;});
      success=r.success;document["result"]=result(r);}
    else if(lead60){const auto r=arm.probe_cpv_j4_smooth040_lead060_retain_zero_from_hold(geometry,positive,[]{return requested_signal!=0;});
      success=r.success;document["result"]=result(r);}
    else if(forty_displacement){const auto r=arm.probe_cpv_j4_smooth040_lead040_retain_zero_from_hold(geometry,positive,[]{return requested_signal!=0;});
      success=r.success;document["result"]=result(r);}
    else if(lead40){const auto r=arm.probe_cpv_j4_smooth020_lead040_retain_zero_from_hold(geometry,positive,[]{return requested_signal!=0;});
      success=r.success;document["result"]=result(r);}
    else if(double_displacement){const auto r=arm.probe_cpv_j4_smooth020_retain_zero_from_hold(geometry,positive,[]{return requested_signal!=0;});
      success=r.success;document["result"]=result(r);}
    else if(retain_zero){const auto r=arm.probe_cpv_j4_smooth010_retain_zero_from_hold(geometry,positive,[]{return requested_signal!=0;});
      success=r.success;document["result"]=result(r);}
    else if(positive){const auto r=arm.probe_cpv_j4_smooth_positive010_zero5000_from_hold(geometry,[]{return requested_signal!=0;});
      success=r.success;document["result"]=result(r);}
    else if(zero5000){const auto r=arm.probe_cpv_j4_smooth010_zero5000_from_hold(geometry,[]{return requested_signal!=0;});
      success=r.success;document["result"]=result(r);}
    else if(smooth){const auto r=arm.probe_cpv_j4_smooth010_from_hold(geometry,[]{return requested_signal!=0;});
      success=r.success;document["result"]=result(r);}
    else if(brake500){const auto r=arm.probe_cpv_j4_negative040_brake500_from_hold(geometry,[]{return requested_signal!=0;});
      success=r.success;document["result"]=result(r);}
    else if(negative040){const auto r=arm.probe_cpv_j4_finite_velocity_pulse_negative040_from_hold(geometry,[]{return requested_signal!=0;});
      success=r.success;document["result"]=result(r);}
    else if(pulse040){const auto r=arm.probe_cpv_j4_finite_velocity_pulse040_from_hold(geometry,[]{return requested_signal!=0;});
      success=r.success;document["result"]=result(r);}
    else if(held){const auto r=arm.probe_cpv_j4_finite_velocity_pulse_from_hold(geometry,[]{return requested_signal!=0;});
      success=r.success;document["result"]=result(r);}
    else if(pulse){const auto r=arm.probe_cpv_j4_finite_velocity_pulse(geometry,[]{return requested_signal!=0;});
      success=r.success;document["result"]=result(r);}
    else {const auto r=arm.probe_cpv_j4_zero_velocity(geometry,[]{return requested_signal!=0;});
      success=r.success;document["result"]=result(r);}
    arm.close();document["termination_signal"]=int(requested_signal);
    document["status"]=success && !requested_signal?"succeeded":"failed";save(output,document);
    return success && !requested_signal?0:2;
  }catch(const std::exception & e){
    std::cerr<<e.what()<<'\n';if(started){document["status"]="failed";document["error"]=e.what();document["termination_signal"]=int(requested_signal);
      try{save(output,document);}catch(const std::exception & x){std::cerr<<x.what()<<'\n';}}
    return 2;
  }
}
