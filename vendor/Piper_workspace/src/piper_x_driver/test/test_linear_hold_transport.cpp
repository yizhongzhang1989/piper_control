// Private vCAN control-flow tests, not evidence of physical L-mode behaviour.
#include <gtest/gtest.h>
#include <atomic>
#include <chrono>
#include <cstring>
#include <filesystem>
#include <iomanip>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <sys/socket.h>
#include <unistd.h>
#include "piper_x_driver/socketcan_arm.hpp"

namespace piper_x_driver {
struct SocketCanArmTestPeer {
  static void echo_fixture(SocketCanArm & a,bool drop_mode_echo=false) {
    if(!std::getenv("PIPER_TEST_VCAN") || a.channel()!="testcan0" || ::if_nametoindex("can1"))
      throw std::runtime_error("Private vCAN fixture required");
    std::lock_guard<std::mutex> lock(a.rx_mu_);a.tx_confirmation_supported_=true;
    if(drop_mode_echo) {can_filter filter{0x151|CAN_INV_FILTER,CAN_SFF_MASK};
      if(::setsockopt(a.sock_,SOL_CAN_RAW,CAN_RAW_FILTER,&filter,sizeof(filter)))
        throw std::runtime_error("Cannot inject missing selector echo");}
  }
  static void drop_cpv_j4_echo(SocketCanArm & a) {
    if(!std::getenv("PIPER_TEST_VCAN") || a.channel()!="testcan0" || ::if_nametoindex("can1"))
      throw std::runtime_error("Private vCAN fixture required");
    can_filter filter{0x184|CAN_INV_FILTER,CAN_SFF_MASK};
    if(::setsockopt(a.sock_,SOL_CAN_RAW,CAN_RAW_FILTER,&filter,sizeof(filter)))
      throw std::runtime_error("Cannot inject missing CPV transmit echo");
  }
};
namespace {
using Clock=std::chrono::steady_clock;
using namespace std::chrono_literals;
class LinearHoldTransport:public ::testing::Test {
protected:
 virtual bool cpv_fixture() const {return false;}
 int fd{-1};std::atomic<bool> stop{false},pose_feedback{true},all_feedback{true};
 std::atomic<bool> acknowledge_mode{true},lose_feedback_on_mode{false},move_on_mode{false},foreign_on_mode{false};
 std::atomic<int> ctrl{1},mode{6},motion{0},selectors{0},aborts{0},standbys{0};
 std::atomic<bool> follow_step{false}, report_arrived_after_step{true};std::atomic<int> step_commands{0};
 std::atomic<bool> terminated_control{false};std::atomic<int> close_track_commands{0};
 std::atomic<bool> unreached_after_abort{false},acknowledge_standby{true},recovery_drift{false};
 std::atomic<int> recovery_velocity_raw{0};
 std::atomic<bool> drift_on_close_control{false};
 std::atomic<bool> bounded_zero_hold_error{false}, quiet_after_selection{false};
 std::atomic<int> cpv_zero_writes{0},cpv_position_writes{0};
 std::atomic<int> aux_zero_writes{0};
 std::atomic<bool> aux_ack{true},aux_response{true},aux_foreign{false},aux_feedback_loss{false},aux_drift{false};
 std::atomic<int> cpv_pulse_writes{0},cpv_speed_raw{0},cpv_zero_response_raw{0};
 std::atomic<bool> cpv_pulse_ack{true},cpv_measured_velocity_zero{false},cpv_postzero_ack{true};
 std::atomic<int> cpv_delay_ack_once_ms{0};
 std::atomic<int> cpv_smooth_endpoint_mrad{0};
 std::atomic<bool> cpv_final_braking_spike{false};std::atomic<int> cpv_postzero_j4_velocity_raw{0};
 std::atomic<int> cpv_initial_j4_velocity_raw{0};std::atomic<bool> cpv_initial_zero_ack{true};
 std::atomic<int> cpv_velocity_queries{0};std::atomic<bool> cpv_first_read_transient{false},cpv_only_first_read{false};
 std::atomic<bool> cpv_pulse_readback{true},cpv_pulse_lost_feedback{false},cpv_pulse_foreign{false},cpv_pulse_drift{false};
 std::atomic<double> cpv_pulse_time{0.},cpv_pulse_stop_time{0.};
 std::atomic<bool> cpv_readback{true},cpv_drift{false},cpv_foreign{false};
 std::mutex frames_mutex;std::vector<can_frame> commands;
 std::vector<std::array<double,2>> cpv_ack_send_times;
 std::thread firmware;std::unique_ptr<SocketCanArm> arm;
 std::shared_ptr<const detail::JointHoldGeometry> geometry;
 const Vec6 q{{-.068,1.24,-1.057,1.322,.088,-.133}};
 const Vec6 pose{{.236,-.019,.284,-3.02,-.105,-1.517}};
 void send(uint32_t id,std::array<uint8_t,8> data,uint8_t len=8) {
  if(id==0x184 && len==1 && data[0]==0xac) {
   std::lock_guard<std::mutex> lock(frames_mutex);
   cpv_ack_send_times.push_back({{std::chrono::duration<double>(Clock::now().time_since_epoch()).count(),double(cpv_speed_raw.load())}});
  }
  can_frame f{};f.can_id=id;f.can_dlc=len;std::copy(data.begin(),data.end(),f.data);
  if(::send(fd,&f,sizeof(f),MSG_DONTWAIT)!=sizeof(f)) stop=true;
 }
 void SetUp() override {
  if(!std::getenv("PIPER_TEST_VCAN"))GTEST_SKIP()<<"Private vCAN required";
  const char * parent=std::getenv("PIPER_TEST_PARENT_NETNS");ASSERT_NE(parent,nullptr);
  ASSERT_NE(std::filesystem::read_symlink("/proc/self/ns/net").string(),std::string(parent));
  ASSERT_EQ(::if_nametoindex("can1"),0u);
  const char * domain=std::getenv("ROS_DOMAIN_ID");ASSERT_NE(domain,nullptr);ASSERT_EQ(std::string(domain),"198");
  auto * names=::if_nameindex();ASSERT_NE(names,nullptr);
  for(auto * n=names;n->if_index;++n) EXPECT_TRUE(std::string(n->if_name)=="lo" || std::string(n->if_name)=="testcan0");
  ::if_freenameindex(names);
  fd=::socket(PF_CAN,SOCK_RAW|SOCK_CLOEXEC,CAN_RAW);ASSERT_GE(fd,0);
  sockaddr_can addr{};addr.can_family=AF_CAN;addr.can_ifindex=::if_nametoindex("testcan0");ASSERT_NE(addr.can_ifindex,0);
  ASSERT_EQ(::bind(fd,reinterpret_cast<sockaddr *>(&addr),sizeof(addr)),0);
  firmware=std::thread([this] {
   auto next=Clock::now(),next_fine=next,started=next;const auto encoded_pose=encode_end_pose_ctrl(pose);
   Vec6 step_position=q;bool step_received=false;std::vector<Clock::time_point> pending_cpv_acks;
   std::optional<Clock::time_point> first_nonzero_cpv;
   while(!stop) {
    can_frame f{};
    while(::recv(fd,&f,sizeof(f),MSG_DONTWAIT)==sizeof(f)) {
     if(f.can_id==0x4af && f.can_dlc==1 && f.data[0]==1) {
      std::array<uint8_t,88> fw{};std::memcpy(fw.data(),"H-V1.2-1",8);std::memcpy(fw.data()+60,"S-V1.9-1",8);
      for(size_t i=0;i<88;i+=8) {std::array<uint8_t,8> chunk{};std::copy_n(fw.begin()+i,8,chunk.begin());send(0x4af,chunk);}
     }
     if((f.can_id>=0x150 && f.can_id<=0x15f) || (f.can_id>=0x181 && f.can_id<=0x186)) {std::lock_guard<std::mutex> lock(frames_mutex);commands.push_back(f);}
     if(cpv_fixture() && f.can_id==0x151 && f.data[0]==1 && f.data[1]==5) {
      ++selectors;if(acknowledge_mode){ctrl=1;mode=5;}
      if(lose_feedback_on_mode)all_feedback=false;
     }
     if(cpv_fixture() && (f.can_id==0x181 || f.can_id==0x186) && f.can_dlc==7 && f.data[1]=='s' && f.data[2]=='p') {
      if(f.data[0]=='w'){
       ++aux_zero_writes;
       if(aux_ack)send(f.can_id,{{0xac,0,0,0,0,0,0,0}},1);
       if(aux_foreign)send(0x15a,{{0,0,0,0,0,0,0,0}});
       if(aux_feedback_loss)all_feedback=false;
      }
      if(f.data[0]=='r' && aux_response)send(f.can_id,{{'a','s','p',0,0,0,3,0}},7);
     }
     if(cpv_fixture() && f.can_id==0x184 && f.can_dlc==7 && f.data[1]=='s' && f.data[2]=='p') {
      if(f.data[0]=='w'){
       const uint32_t raw=(uint32_t(f.data[3])<<24)|(uint32_t(f.data[4])<<16)|(uint32_t(f.data[5])<<8)|f.data[6];
       cpv_speed_raw=int32_t(raw);
       if(cpv_speed_raw==0) {
        ++cpv_zero_writes;
        if(cpv_pulse_writes>0 && cpv_pulse_stop_time==0.)cpv_pulse_stop_time=std::chrono::duration<double>(Clock::now().time_since_epoch()).count();
       } else {
        if(!first_nonzero_cpv)first_nonzero_cpv=Clock::now();
        ++cpv_pulse_writes;cpv_pulse_time=std::chrono::duration<double>(Clock::now().time_since_epoch()).count();
        if(cpv_pulse_lost_feedback)all_feedback=false;
        if(cpv_pulse_foreign)send(0x15a,{{0,0,0,0,0,0,0,0}});
       }
       if((cpv_speed_raw==0 || cpv_pulse_ack) && (cpv_initial_zero_ack || cpv_pulse_writes>0) &&
          (cpv_postzero_ack || cpv_speed_raw!=0 || cpv_pulse_writes==0)) {
        const int delay=cpv_speed_raw!=0?cpv_delay_ack_once_ms.exchange(0):0;
        if(delay)pending_cpv_acks.push_back(Clock::now()+std::chrono::milliseconds(delay));
        else send(0x184,{{0xac,0,0,0,0,0,0,0}},1);
       }
       if(cpv_foreign && cpv_zero_writes==1)send(0x15a,{{0,0,0,0,0,0,0,0}});
      }
      if(f.data[0]=='r' && cpv_readback && (cpv_speed_raw==0 || cpv_pulse_readback)) {
       const int count=++cpv_velocity_queries;
       const auto raw=uint32_t(cpv_first_read_transient && count==1?-161:cpv_speed_raw==0?cpv_zero_response_raw.load():cpv_measured_velocity_zero?0:cpv_speed_raw.load());
       if(cpv_only_first_read && count>1)continue;
       send(0x184,{{'a','s','p',uint8_t(raw>>24),uint8_t(raw>>16),uint8_t(raw>>8),uint8_t(raw),0}},7);
      }
     }
     if(cpv_fixture() && f.can_id>=0x181 && f.can_id<=0x186 && f.can_dlc==7 && f.data[0]=='w' && f.data[1]=='p' && f.data[2]=='o')++cpv_position_writes;
     if(f.can_id==0x151 && f.data[0]==1 && f.data[1]==2) {
      ++selectors;if(quiet_after_selection)recovery_velocity_raw=0;
      if(acknowledge_mode){ctrl=terminated_control?0:1;mode=2;}
      if(lose_feedback_on_mode) all_feedback=false;
      if(foreign_on_mode) send(0x15a,{{0,0,0,0,0,0,0,0}});
     }
     if(f.can_id==0x151 && f.data[0]==0) {++standbys;if(acknowledge_standby){ctrl=0;mode=0;}}
     if(f.can_id==0x150 && f.data[0]==0 && f.data[1]==6 && f.data[2]==0) {++aborts;ctrl=0;motion=unreached_after_abort?1:0;}
     if(f.can_id==0x150 && std::all_of(f.data,f.data+8,[](uint8_t b){return b==0;})) {++close_track_commands;terminated_control=false;}
     if(f.can_id==0x152 && selectors>0) {
      const uint32_t raw=(uint32_t(f.data[0])<<24)|(uint32_t(f.data[1])<<16)|(uint32_t(f.data[2])<<8)|f.data[3];
      const double dx=double(int32_t(raw))*1e-6-pose[0];
      if(std::abs(dx)>.001) {
       ++step_commands;step_received=true;
       const Vec3 tool{{-.0022,-.034,.155}};const auto fk=fast_fk(q,tool);auto target=fk.centers[6];target[0]+=dx;
       const auto ik=inverse_kinematics(target,fk.rots[5],q,tool);
       if(ik.converged)step_position=ik.joints;
      }
     }
    }
    for(auto it=pending_cpv_acks.begin();it!=pending_cpv_acks.end();) {
     if(Clock::now()>=*it){send(0x184,{{0xac,0,0,0,0,0,0,0}},1);it=pending_cpv_acks.erase(it);}else ++it;
    }
    auto actual=(follow_step && step_received)?step_position:q;
    if(first_nonzero_cpv && Clock::now()-*first_nonzero_cpv>700ms)
      actual[3]+=.001*cpv_smooth_endpoint_mrad.load();
    if(cpv_drift && cpv_zero_writes>0)actual[3]+=.02;
    if(aux_drift && aux_zero_writes>0)actual[0]+=.02;
    if(cpv_pulse_drift && cpv_pulse_writes>0)actual[3]+=.02;
    if(follow_step && step_received && report_arrived_after_step && aborts==0)motion=0;
    if(move_on_mode && selectors>0) actual[2]+=.02;
    if(bounded_zero_hold_error && selectors>0) actual[2]+=.003;
    if(recovery_drift && Clock::now()-started>300ms)actual[2]+=.003;
    if(drift_on_close_control && close_track_commands>0)actual[2]+=.003;
    if(all_feedback && Clock::now()>=next_fine) {
     const auto fine=encode_joint_ctrl(actual);
     for(size_t i=0;i<3;++i)send(0x2a5+i,fine[i].data);
     next_fine=Clock::now()+5ms;
    }
    if(all_feedback && Clock::now()>=next) {
     for(size_t i=0;i<3;++i)if(pose_feedback)send(0x2a2+i,encoded_pose[i].data);
     send(0x2a1,{{uint8_t(ctrl),0,uint8_t(mode),2,uint8_t(motion),0,0,0}});
     send(0x2a8,{{0,0,0,0,0,0,64,0}});
     for(size_t i=0;i<6;++i) {const auto v=uint32_t(int32_t(std::llround(actual[i]*1000.)));
      int j4speed=cpv_zero_writes>0 && cpv_pulse_writes==0?cpv_initial_j4_velocity_raw.load():0;
      if(cpv_pulse_stop_time>0.) {
       const double elapsed=std::chrono::duration<double>(Clock::now().time_since_epoch()).count()-cpv_pulse_stop_time;
       j4speed=cpv_postzero_j4_velocity_raw;
       if(cpv_final_braking_spike && elapsed>=4.91 && elapsed<=4.97)j4speed=49;
      }
      const auto speed=uint16_t(i==0?recovery_velocity_raw.load():(i==3?j4speed:0));
      send(0x251+i,{{uint8_t(speed>>8),uint8_t(speed),0,0,uint8_t(v>>24),uint8_t(v>>16),uint8_t(v>>8),uint8_t(v)}});
      send(0x261+i,{{0,0,0,0,0,64,0,0}});}
     next=Clock::now()+10ms;
    }
    std::this_thread::sleep_for(200us);
   }
  });
  arm=std::make_unique<SocketCanArm>("testcan0",SocketCanArm::Access::Control,false,cpv_fixture());
  SocketCanArmTestPeer::echo_fixture(*arm);
  geometry=std::make_shared<const detail::JointHoldGeometry>(load_arm_chain_model(),Vec3{{-.0022,-.034,.155}});
 }
 void TearDown() override {if(arm)arm->close();stop=true;if(firmware.joinable())firmware.join();if(fd>=0)::close(fd);}
 void await_abort_delivery() {
  // Kernel TX echo can precede this independent firmware thread consuming the
  // frame. The fixture observation is bounded and does not change the result.
  const auto deadline=Clock::now()+100ms;
  while(aborts==0 && Clock::now()<deadline) std::this_thread::sleep_for(1ms);
 }
};

TEST_F(LinearHoldTransport, PreloadsSameFirmwarePoseAndUsesActualTrajectoryAbortThenStandby) {
 auto r=arm->probe_firmware_linear_hold(geometry);
 ASSERT_TRUE(r.success)<<r.failure_phase<<":"<<r.error<<" cleanup "<<r.cleanup_failure_phase<<":"<<r.cleanup_error;
 EXPECT_TRUE(r.mode_confirmed && r.abort_attempted && r.abort_tx_confirmed && r.idle_confirmed && r.stationary_confirmed && r.standby_confirmed);
 EXPECT_EQ(selectors,1);EXPECT_EQ(aborts,1);EXPECT_EQ(standbys,1);
 std::lock_guard<std::mutex> lock(frames_mutex);ASSERT_EQ(commands.size(),10u);
 const auto target=encode_end_pose_ctrl(pose);
 for(size_t i=0;i<3;++i) {EXPECT_EQ(commands[i].can_id,target[i].can_id);EXPECT_TRUE(std::equal(target[i].data.begin(),target[i].data.end(),commands[i].data));
  EXPECT_EQ(commands[i+5].can_id,target[i].can_id);EXPECT_TRUE(std::equal(target[i].data.begin(),target[i].data.end(),commands[i+5].data));}
 EXPECT_EQ(commands[3].can_id,0x150u);EXPECT_TRUE(std::all_of(commands[3].data,commands[3].data+8,[](uint8_t b){return b==0;}));
 EXPECT_EQ(commands[4].can_id,0x151u);EXPECT_EQ(commands[4].data[1],2);EXPECT_EQ(commands[4].data[2],1);
 EXPECT_EQ(commands[8].can_id,0x150u);EXPECT_EQ(commands[8].data[1],6);EXPECT_EQ(commands[8].data[2],0);
 EXPECT_EQ(commands[9].can_id,0x151u);EXPECT_EQ(commands[9].data[0],0);
}
TEST_F(LinearHoldTransport, BoundedZeroHoldAccuracyFailureCollectsFullWindowWithoutSubmittingStep) {
 bounded_zero_hold_error=true;
 auto r=arm->probe_firmware_linear_step(geometry,Vec3{{.005,0,0}});
 EXPECT_FALSE(r.success);EXPECT_TRUE(r.zero_hold_observation_complete);
 EXPECT_FALSE(r.zero_hold_accuracy_passed);EXPECT_GT(r.zero_hold_max_displacement_m,.001);
 EXPECT_LT(r.zero_hold_max_displacement_m,.003);EXPECT_EQ(step_commands.load(),0);
 EXPECT_TRUE(r.abort_tx_confirmed && r.stationary_confirmed && r.standby_confirmed)<<r.cleanup_error;
 double selected=0.,aborted=0.;for(const auto & e:r.events) {
  if(e.phase=="select_linear")selected=e.unix_time;
  if(e.phase=="terminate_planned_trajectory")aborted=e.unix_time;
 }
 EXPECT_GE(aborted-selected,.5);
}

TEST_F(LinearHoldTransport, ExplicitBoundedStandbyEntryPreservesStrictFalseAndCompletesStep) {
 ctrl=0;mode=0;motion=1;recovery_velocity_raw=35;quiet_after_selection=true;follow_step=true;
 auto r=arm->probe_firmware_linear_step_from_bounded_standby(geometry,Vec3{{.005,0,0}});
 ASSERT_TRUE(r.success)<<r.error<<" / "<<r.cleanup_error;
 EXPECT_TRUE(r.bounded_standby_entry_requested && r.bounded_standby_entry_confirmed);
 EXPECT_FALSE(r.entry_strict_stationary_confirmed);EXPECT_TRUE(r.zero_hold_observation_complete);
 ASSERT_TRUE(r.initial);ASSERT_FALSE(r.events.empty());EXPECT_GE(r.events.front().unix_time-r.initial->unix_time,5.);
}
TEST_F(LinearHoldTransport, BoundedStandbyEntryRejectsDriftBeforePreload) {
 ctrl=0;mode=0;recovery_drift=true;
 auto r=arm->probe_firmware_linear_step_from_bounded_standby(geometry,Vec3{{.005,0,0}});
 EXPECT_FALSE(r.success);EXPECT_FALSE(r.mode_attempted);EXPECT_TRUE(r.events.empty());
}
TEST_F(LinearHoldTransport, BoundedStandbyEntryNeverReclaimsMitOrOtherControl) {
 auto r=arm->probe_firmware_linear_step_from_bounded_standby(geometry,Vec3{{.005,0,0}});
 EXPECT_FALSE(r.success);EXPECT_FALSE(r.mode_attempted);EXPECT_TRUE(r.events.empty());
 EXPECT_THROW(arm->probe_firmware_linear_step_from_bounded_standby(geometry,Vec3{{0,.005,0}}),std::invalid_argument);
}
TEST_F(LinearHoldTransport, BoundedStandbyEntryCancellationIsPrewrite) {
 ctrl=0;mode=0;auto begin=Clock::now();
 auto r=arm->probe_firmware_linear_step_from_bounded_standby(geometry,Vec3{{.005,0,0}},[&]{return Clock::now()-begin>300ms;});
 EXPECT_FALSE(r.success);EXPECT_FALSE(r.mode_attempted);EXPECT_TRUE(r.events.empty());
 EXPECT_NE(r.error.find("cancelled"),std::string::npos);
}

TEST_F(LinearHoldTransport, MissingFreshPoseNeverSendsAnyActuatorCommand) {
 pose_feedback=false;std::this_thread::sleep_for(60ms);
 auto r=arm->probe_firmware_linear_hold(geometry);EXPECT_FALSE(r.success);EXPECT_FALSE(r.mode_attempted);
 EXPECT_EQ(selectors,0);EXPECT_EQ(aborts,0);EXPECT_EQ(standbys,0);
 std::lock_guard<std::mutex> lock(frames_mutex);EXPECT_TRUE(commands.empty());
}
TEST_F(LinearHoldTransport, CancellationAfterSelectionStillTerminatesAndConfirmsStop) {
 auto r=arm->probe_firmware_linear_hold(geometry,[&]{return selectors>0;});
 EXPECT_FALSE(r.success);EXPECT_NE(r.error.find("cancelled"),std::string::npos);
 EXPECT_TRUE(r.abort_tx_confirmed && r.stationary_confirmed && r.standby_confirmed)<<r.cleanup_error;
 EXPECT_EQ(selectors,1);EXPECT_EQ(aborts,1);EXPECT_EQ(standbys,1);
}
TEST_F(LinearHoldTransport, MissingModeAckDoesNotRetryOrChangeToStandby) {
 acknowledge_mode=false;auto r=arm->probe_firmware_linear_hold(geometry);
 await_abort_delivery();
 EXPECT_FALSE(r.success);EXPECT_FALSE(r.mode_confirmed);EXPECT_TRUE(r.abort_attempted);
 EXPECT_EQ(selectors,1);EXPECT_EQ(aborts,1);EXPECT_EQ(standbys,0);EXPECT_FALSE(r.stationary_confirmed);
}
TEST_F(LinearHoldTransport, LostFeedbackStillAttemptsAbortButNeverClaimsStop) {
 lose_feedback_on_mode=true;auto r=arm->probe_firmware_linear_hold(geometry);
 await_abort_delivery();
 EXPECT_FALSE(r.success);EXPECT_TRUE(r.abort_attempted);EXPECT_TRUE(r.abort_tx_confirmed);
 EXPECT_EQ(selectors,1);EXPECT_EQ(aborts,1);EXPECT_EQ(standbys,0);EXPECT_FALSE(r.stationary_confirmed);
}
TEST_F(LinearHoldTransport, UnacknowledgedPreviousSelectorCannotPreventStopSubmission) {
 SocketCanArmTestPeer::echo_fixture(*arm,true);auto r=arm->probe_firmware_linear_hold(geometry);
 EXPECT_FALSE(r.success);EXPECT_TRUE(r.mode_attempted && r.abort_attempted);EXPECT_FALSE(r.abort_tx_confirmed);
 EXPECT_EQ(selectors,1);EXPECT_EQ(aborts,1);EXPECT_EQ(standbys,0);
}
TEST_F(LinearHoldTransport, ExcessDisplacementIsFailedEvenAfterSuccessfulCleanup) {
 move_on_mode=true;auto r=arm->probe_firmware_linear_hold(geometry);
 EXPECT_FALSE(r.success);EXPECT_FALSE(r.error.empty());EXPECT_TRUE(r.abort_tx_confirmed && r.stationary_confirmed && r.standby_confirmed)<<r.cleanup_error;
 EXPECT_EQ(selectors,1);EXPECT_EQ(aborts,1);EXPECT_EQ(standbys,1);
}
TEST_F(LinearHoldTransport, CancellationBeforeSelectionDoesNotTransmitTargetsOrSelectMode) {
 auto r=arm->probe_firmware_linear_hold(geometry,[]{return true;});
 EXPECT_FALSE(r.success);EXPECT_FALSE(r.mode_attempted);EXPECT_FALSE(r.abort_attempted);
 std::lock_guard<std::mutex> lock(frames_mutex);EXPECT_TRUE(commands.empty());
}
TEST_F(LinearHoldTransport, ForeignActuatorCommandNeverReclaimsModeOrClaimsStop) {
 foreign_on_mode=true;auto r=arm->probe_firmware_linear_hold(geometry);
 EXPECT_FALSE(r.success);EXPECT_TRUE(r.mode_attempted);EXPECT_FALSE(r.stationary_confirmed);
 EXPECT_NE(r.cleanup_error.find("exclusive CAN"),std::string::npos);
 EXPECT_EQ(aborts,0);EXPECT_EQ(standbys,0);
}
TEST_F(LinearHoldTransport, RelativeStepCompletesMeasuredEndpointThenTerminates) {
 follow_step=true;auto r=arm->probe_firmware_linear_step(geometry,Vec3{{.005,0,0}});
 ASSERT_TRUE(r.success)<<r.error<<" / "<<r.cleanup_error;
 EXPECT_TRUE(r.endpoint_confirmed);EXPECT_LE(r.endpoint_error_m,.001);
 EXPECT_EQ(step_commands,1);EXPECT_EQ(selectors,1);EXPECT_EQ(aborts,1);EXPECT_EQ(standbys,1);
}
TEST_F(LinearHoldTransport, EnabledStationaryStandbyUsesSameBoundedHandoffWithoutEnable) {
 ctrl=0;mode=0;std::this_thread::sleep_for(20ms);follow_step=true;
 auto r=arm->probe_firmware_linear_step(geometry,Vec3{{.005,0,0}});
 ASSERT_TRUE(r.success)<<r.error<<" / "<<r.cleanup_error;
 EXPECT_EQ(r.initial->feedback.status->ctrl_mode,0);EXPECT_EQ(r.initial->feedback.status->mode_feedback,0);
 EXPECT_EQ(selectors,1);EXPECT_EQ(step_commands,1);EXPECT_EQ(aborts,1);EXPECT_EQ(standbys,1);
}
TEST_F(LinearHoldTransport, ClosesPriorTrajectoryControlAfterPreloadBeforeModeSelection) {
 ctrl=0;mode=0;terminated_control=true;std::this_thread::sleep_for(20ms);
 auto r=arm->probe_firmware_linear_hold(geometry);
 ASSERT_TRUE(r.success)<<r.error<<" / "<<r.cleanup_error;
 EXPECT_EQ(close_track_commands,1);EXPECT_EQ(selectors,1);EXPECT_EQ(aborts,1);
 ASSERT_GE(r.events.size(),3u);
 EXPECT_EQ(r.events[0].phase,"preload_firmware_pose");
 EXPECT_EQ(r.events[1].phase,"close_previous_trajectory_control");
 EXPECT_EQ(r.events[2].phase,"select_linear");
}
TEST_F(LinearHoldTransport, ReachedPositionWithoutNewArrivalStatusDoesNotCompleteStep) {
 motion=1;follow_step=true;report_arrived_after_step=false;
 auto r=arm->probe_firmware_linear_step(geometry,Vec3{{.005,0,0}});
 EXPECT_FALSE(r.success);EXPECT_FALSE(r.endpoint_confirmed);EXPECT_LT(r.endpoint_error_m,.001);
 EXPECT_NE(r.error.find("within five seconds"),std::string::npos);
 EXPECT_TRUE(r.abort_tx_confirmed && r.stationary_confirmed && r.standby_confirmed)<<r.cleanup_error;
}

TEST_F(LinearHoldTransport, RelativeStepWithoutMeasuredResponseTimesOutAndStillStops) {
 auto r=arm->probe_firmware_linear_step(geometry,Vec3{{.005,0,0}});
 EXPECT_FALSE(r.success);EXPECT_FALSE(r.endpoint_confirmed);
 EXPECT_NE(r.error.find("within five seconds"),std::string::npos);
 EXPECT_TRUE(r.abort_tx_confirmed && r.stationary_confirmed && r.standby_confirmed);
 EXPECT_EQ(step_commands,1);
}
TEST_F(LinearHoldTransport, RelativeStepCancellationAfterTargetStillStopsWithoutSuccess) {
 follow_step=true;auto r=arm->probe_firmware_linear_step(geometry,Vec3{{.005,0,0}},[&]{return step_commands>0;});
 EXPECT_FALSE(r.success);EXPECT_NE(r.error.find("cancelled"),std::string::npos);
 EXPECT_TRUE(r.abort_tx_confirmed && r.stationary_confirmed && r.standby_confirmed)<<r.cleanup_error;
 EXPECT_EQ(step_commands,1);EXPECT_EQ(aborts,1);
}
TEST_F(LinearHoldTransport, RelativeStepRejectsUnreviewableDisplacementsBeforeCommands) {
 for(const Vec3 v:{Vec3{{0,0,0}},Vec3{{.006,0,0}},Vec3{{.001,.001,0}},Vec3{{NAN,0,0}}})
  EXPECT_THROW(arm->probe_firmware_linear_step(geometry,v),std::invalid_argument);
 std::lock_guard<std::mutex> lock(frames_mutex);EXPECT_TRUE(commands.empty());
}
TEST_F(LinearHoldTransport, AbortedUnreachedTargetDoesNotPreventIndependentStrictStop) {
 unreached_after_abort=true;auto r=arm->probe_firmware_linear_hold(geometry);
 ASSERT_TRUE(r.success)<<r.error<<" / "<<r.cleanup_error;
 EXPECT_TRUE(r.idle_confirmed && r.stationary_confirmed && r.standby_confirmed);
 EXPECT_EQ(r.last->feedback.status->motion_status,1);
}
TEST_F(LinearHoldTransport, FreshCtrlZeroAloneDoesNotProveStandbyModeAcknowledgement) {
 acknowledge_standby=false;auto r=arm->probe_firmware_linear_hold(geometry);
 EXPECT_FALSE(r.success);EXPECT_TRUE(r.stationary_confirmed);EXPECT_FALSE(r.standby_confirmed);
}
TEST_F(LinearHoldTransport, BoundedRecoveryPreservesUnreachedAndNonstationarySemantics) {
 ctrl=0;mode=2;motion=1;recovery_velocity_raw=35;std::this_thread::sleep_for(20ms);
 auto r=arm->recover_bounded_linear_standby(geometry);
 ASSERT_TRUE(r.success)<<r.error;
 EXPECT_TRUE(r.recovery_only && r.position_hold_confirmed && r.standby_confirmed);
 EXPECT_FALSE(r.stationary_confirmed);EXPECT_FALSE(r.endpoint_confirmed);EXPECT_FALSE(r.abort_attempted);
 EXPECT_EQ(selectors,0);EXPECT_EQ(aborts,0);EXPECT_EQ(standbys,1);
 std::lock_guard<std::mutex> lock(frames_mutex);ASSERT_EQ(commands.size(),1u);EXPECT_EQ(commands[0].can_id,0x151u);EXPECT_EQ(commands[0].data[0],0);
}
TEST_F(LinearHoldTransport, BoundedRecoveryRejectsRealDriftBeforeAnyStandbyWrite) {
 ctrl=0;mode=2;motion=1;recovery_drift=true;std::this_thread::sleep_for(20ms);
 auto r=arm->recover_bounded_linear_standby(geometry);
 EXPECT_FALSE(r.success);EXPECT_FALSE(r.standby_confirmed);EXPECT_FALSE(r.error.empty());
 std::lock_guard<std::mutex> lock(frames_mutex);EXPECT_TRUE(commands.empty());
}
TEST_F(LinearHoldTransport, TerminatedLinearRecoveryUsesStandbyThenCloseWithContinuedObservation) {
 ctrl=0;mode=2;motion=1;recovery_velocity_raw=35;
 auto r=arm->recover_bounded_linear_standby(geometry,{},true,true);
 ASSERT_TRUE(r.success)<<r.error;
 EXPECT_TRUE(r.recovery_confirmed && r.position_hold_confirmed && r.standby_confirmed && r.terminated_control_closed);
 EXPECT_FALSE(r.stationary_confirmed);EXPECT_FALSE(r.endpoint_confirmed);
 ASSERT_EQ(r.events.size(),2u);EXPECT_EQ(r.events[0].phase,"standby_after_bounded_recovery");
 EXPECT_EQ(r.events[1].phase,"close_terminated_control_in_standby");
 EXPECT_GE(r.last->unix_time-r.events[1].unix_time,.99);
}

TEST_F(LinearHoldTransport, TerminatedOriginMarginRetainsFiniteRecoveryProtocol) {
 ctrl=0;mode=2;motion=1;recovery_velocity_raw=35;
 auto r=arm->recover_bounded_linear_standby(geometry,{},true,true,true);
 ASSERT_TRUE(r.success)<<r.error;
 EXPECT_TRUE(r.recovery_confirmed && r.terminated_control_closed && r.standby_confirmed);
 EXPECT_FALSE(r.stationary_confirmed);ASSERT_EQ(r.events.size(),2u);
 EXPECT_GE(r.last->unix_time-r.events[1].unix_time,.99);
}

TEST_F(LinearHoldTransport, TerminatedAuxiliaryMarginRetainsFiniteRecoveryProtocol) {
 ctrl=0;mode=2;motion=1;recovery_velocity_raw=35;
 auto r=arm->recover_bounded_linear_standby(geometry,{},true,true,true,true);
 ASSERT_TRUE(r.success)<<r.error;
 EXPECT_TRUE(r.recovery_confirmed && r.terminated_control_closed && r.standby_confirmed);
 EXPECT_FALSE(r.stationary_confirmed);ASSERT_EQ(r.events.size(),2u);
 EXPECT_GE(r.last->unix_time-r.events[1].unix_time,.99);
}

TEST_F(LinearHoldTransport, TerminatedLinearMarginRequiresHeldLAndExplicitCloseProtocol) {
 ctrl=0;mode=0;
 auto r=arm->recover_bounded_linear_standby(geometry,{},true,true);
 EXPECT_FALSE(r.success);EXPECT_TRUE(r.events.empty());
 r=arm->recover_bounded_linear_standby(geometry,{},false,true);
 EXPECT_FALSE(r.success);EXPECT_TRUE(r.events.empty());
 r=arm->recover_bounded_linear_standby(geometry,{},true,false,true);
 EXPECT_FALSE(r.success);EXPECT_TRUE(r.events.empty());
 r=arm->recover_bounded_linear_standby(geometry,{},true,true,false,true);
 EXPECT_FALSE(r.success);EXPECT_TRUE(r.events.empty());
}

TEST_F(LinearHoldTransport, BoundedRecoveryRefusesActiveCanOwnership) {
 ctrl=1;mode=2;std::this_thread::sleep_for(20ms);auto r=arm->recover_bounded_linear_standby(geometry);
 EXPECT_FALSE(r.success);EXPECT_FALSE(r.standby_confirmed);
 std::lock_guard<std::mutex> lock(frames_mutex);EXPECT_TRUE(commands.empty());
}
TEST_F(LinearHoldTransport, BoundedRecoveryCancellationBeforeWriteSendsNothing) {
 ctrl=0;mode=2;motion=1;std::this_thread::sleep_for(20ms);
 auto r=arm->recover_bounded_linear_standby(geometry,[]{return true;});
 EXPECT_FALSE(r.success);EXPECT_TRUE(r.cancellation_requested);EXPECT_FALSE(r.recovery_confirmed);
 std::lock_guard<std::mutex> lock(frames_mutex);EXPECT_TRUE(commands.empty());
}
TEST_F(LinearHoldTransport, BoundedRecoveryCancellationAfterWriteStillCompletesObservation) {
 ctrl=0;mode=2;motion=1;recovery_velocity_raw=35;std::this_thread::sleep_for(20ms);
 auto r=arm->recover_bounded_linear_standby(geometry,[&]{return standbys>0;});
 EXPECT_FALSE(r.success);EXPECT_TRUE(r.cancellation_requested);
 EXPECT_TRUE(r.position_hold_confirmed && r.recovery_confirmed && r.standby_confirmed)<<r.error;
 EXPECT_FALSE(r.stationary_confirmed);ASSERT_TRUE(r.last && r.initial);
 EXPECT_GE(r.last->unix_time-r.initial->unix_time,6.);
 EXPECT_EQ(standbys,1);EXPECT_EQ(aborts,0);EXPECT_EQ(selectors,0);
}
TEST_F(LinearHoldTransport, BoundedRecoveryCancellationDuringPostObservationIsNotSuccess) {
 ctrl=0;mode=2;motion=1;std::this_thread::sleep_for(20ms);auto first_standby=Clock::time_point{};
 auto r=arm->recover_bounded_linear_standby(geometry,[&]{
   if(standbys>0 && first_standby==Clock::time_point{})first_standby=Clock::now();
   return first_standby!=Clock::time_point{} && Clock::now()-first_standby>100ms;
 });
 EXPECT_FALSE(r.success);EXPECT_TRUE(r.cancellation_requested && r.recovery_confirmed);
 EXPECT_EQ(r.failure_phase,"post_standby_bounded_observation");
 ASSERT_TRUE(r.last && r.initial);EXPECT_GE(r.last->unix_time-r.initial->unix_time,6.);
 EXPECT_EQ(standbys,1);EXPECT_EQ(aborts,0);EXPECT_EQ(selectors,0);
}
TEST_F(LinearHoldTransport, TerminatedControlClosesOnlyAfterBoundedProofAndAcknowledgedStandby) {
 ctrl=0;mode=6;motion=1;terminated_control=true;recovery_velocity_raw=35;std::this_thread::sleep_for(20ms);
 auto r=arm->recover_bounded_linear_standby(geometry,{},true);
 ASSERT_TRUE(r.success)<<r.error;EXPECT_TRUE(r.terminated_control_closed && r.recovery_confirmed);
 EXPECT_FALSE(r.stationary_confirmed);EXPECT_EQ(selectors,0);EXPECT_EQ(aborts,0);
 EXPECT_EQ(standbys,1);EXPECT_EQ(close_track_commands,1);EXPECT_FALSE(terminated_control);
 std::lock_guard<std::mutex> lock(frames_mutex);ASSERT_EQ(commands.size(),2u);
 EXPECT_EQ(commands[0].can_id,0x151u);EXPECT_EQ(commands[0].data[0],0);EXPECT_EQ(commands[0].data[1],0);
 EXPECT_EQ(commands[1].can_id,0x150u);EXPECT_TRUE(std::all_of(commands[1].data,commands[1].data+8,[](uint8_t b){return b==0;}));
}
TEST_F(LinearHoldTransport, CancellationAfterStandbySkipsOptionalTerminatedControlClose) {
 ctrl=0;mode=6;motion=1;terminated_control=true;std::this_thread::sleep_for(20ms);
 auto r=arm->recover_bounded_linear_standby(geometry,[&]{return standbys>0;},true);
 EXPECT_FALSE(r.success);EXPECT_TRUE(r.cancellation_requested && r.recovery_confirmed);
 EXPECT_FALSE(r.terminated_control_closed);EXPECT_EQ(close_track_commands,0);EXPECT_EQ(aborts,0);
}
TEST_F(LinearHoldTransport, MovementAfterTerminatedControlCloseFailsAndAttemptsAbort) {
 ctrl=0;mode=6;motion=1;terminated_control=true;drift_on_close_control=true;std::this_thread::sleep_for(20ms);
 auto r=arm->recover_bounded_linear_standby(geometry,{},true);await_abort_delivery();
 EXPECT_FALSE(r.success);EXPECT_FALSE(r.recovery_confirmed);EXPECT_TRUE(r.terminated_control_closed);
 EXPECT_TRUE(r.abort_attempted && r.abort_tx_confirmed);EXPECT_EQ(aborts,1);EXPECT_EQ(selectors,0);
}
class CpvZeroTransport:public LinearHoldTransport {
protected: bool cpv_fixture() const override {return true;}
};
TEST_F(CpvZeroTransport, AuxiliaryZeroOnlyWritesJ1J6ZeroAndNeverPosition) {
 mode=5;const auto r=arm->probe_cpv_j1_j6_zero_from_hold(geometry);
 EXPECT_TRUE(r.success)<<r.error<<r.cleanup_error;EXPECT_TRUE(r.zero_retained);EXPECT_TRUE(r.stationary_confirmed);
 EXPECT_TRUE(r.observation_complete);EXPECT_EQ(aux_zero_writes,2);EXPECT_EQ(cpv_position_writes,0);EXPECT_EQ(cpv_zero_writes,0);
 EXPECT_GE(*std::min_element(r.fixed_window_counts.begin(),r.fixed_window_counts.end()),450u);
 for(size_t j:{size_t(0),size_t(5)}){EXPECT_TRUE(r.transmitted[j]);EXPECT_TRUE(r.acknowledged[j]);EXPECT_TRUE(r.response_received[j]);EXPECT_EQ(r.measured_velocity_raw[j],3);}
 std::lock_guard<std::mutex> lock(frames_mutex);
 for(const auto & f:commands)if(f.can_id>=0x181 && f.can_id<=0x186){
   EXPECT_TRUE(f.can_id==0x181 || f.can_id==0x186);EXPECT_EQ(f.data[1],'s');EXPECT_EQ(f.data[2],'p');
   for(size_t i=3;i<7;++i)EXPECT_EQ(f.data[i],0);
 }
}
TEST_F(CpvZeroTransport, AuxiliaryZeroMissingAckNeverRetriesOrWritesSecondAxis) {
 mode=5;aux_ack=false;const auto r=arm->probe_cpv_j1_j6_zero_from_hold(geometry);
 EXPECT_FALSE(r.success);EXPECT_FALSE(r.acknowledged[0]);EXPECT_TRUE(r.response_received[0]);EXPECT_FALSE(r.attempted[5]);
 EXPECT_EQ(aux_zero_writes,1);EXPECT_EQ(cpv_position_writes,0);EXPECT_TRUE(r.stationary_confirmed);
}
TEST_F(CpvZeroTransport, AuxiliaryZeroMissingMeasuredResponsePreservesFailure) {
 mode=5;aux_response=false;const auto r=arm->probe_cpv_j1_j6_zero_from_hold(geometry);
 EXPECT_FALSE(r.success);EXPECT_TRUE(r.acknowledged[0]);EXPECT_FALSE(r.response_received[0]);EXPECT_EQ(aux_zero_writes,1);EXPECT_EQ(cpv_position_writes,0);
}
TEST_F(CpvZeroTransport, AuxiliaryZeroCancelAfterFirstWriteNeverSendsMoreOrClaimsSuccess) {
 mode=5;const auto r=arm->probe_cpv_j1_j6_zero_from_hold(geometry,[&]{return aux_zero_writes>0;});
 EXPECT_FALSE(r.success);EXPECT_TRUE(r.cancellation_requested);EXPECT_EQ(aux_zero_writes,1);EXPECT_EQ(cpv_position_writes,0);EXPECT_FALSE(r.attempted[5]);
}
TEST_F(CpvZeroTransport, AuxiliaryZeroForeignOwnerNeverReclaimsOrWritesPosition) {
 mode=5;aux_foreign=true;const auto r=arm->probe_cpv_j1_j6_zero_from_hold(geometry);
 EXPECT_FALSE(r.success);EXPECT_FALSE(r.stationary_confirmed);EXPECT_EQ(aux_zero_writes,1);EXPECT_EQ(cpv_position_writes,0);EXPECT_EQ(selectors,0);
}
TEST_F(CpvZeroTransport, AuxiliaryZeroFeedbackLossCannotClaimStop) {
 mode=5;aux_feedback_loss=true;const auto r=arm->probe_cpv_j1_j6_zero_from_hold(geometry);
 EXPECT_FALSE(r.success);EXPECT_FALSE(r.stationary_confirmed);EXPECT_EQ(cpv_position_writes,0);
}
TEST_F(CpvZeroTransport, AuxiliaryZeroDisplacementFaultCannotClaimHolding) {
 mode=5;aux_drift=true;const auto r=arm->probe_cpv_j1_j6_zero_from_hold(geometry);
 EXPECT_FALSE(r.success);EXPECT_FALSE(r.stationary_confirmed);EXPECT_FALSE(r.observation_complete);EXPECT_EQ(cpv_position_writes,0);
}
TEST_F(CpvZeroTransport, AuxiliaryZeroFinalRawPulseRemainsStrictFailure) {
 mode=5;const auto r=arm->probe_cpv_j1_j6_zero_from_hold(geometry,[&]{if(aux_zero_writes==2)recovery_velocity_raw=30;return false;});
 EXPECT_FALSE(r.success);EXPECT_TRUE(r.observation_complete);EXPECT_TRUE(r.zero_retained);EXPECT_FALSE(r.stationary_confirmed);
 EXPECT_EQ(aux_zero_writes,2);EXPECT_EQ(cpv_position_writes,0);EXPECT_NE(r.cleanup_error.find("strict raw stop"),std::string::npos);
}
TEST_F(CpvZeroTransport, AuxiliaryZeroCancelAfterBothWritesStillFailsAndRetainsZero) {
 mode=5;const auto r=arm->probe_cpv_j1_j6_zero_from_hold(geometry,[&]{return aux_zero_writes==2;});
 EXPECT_FALSE(r.success);EXPECT_TRUE(r.cancellation_requested);EXPECT_EQ(aux_zero_writes,2);EXPECT_EQ(cpv_position_writes,0);
 EXPECT_FALSE(r.observation_complete);
}
TEST_F(CpvZeroTransport, AuxiliaryZeroCtrlZeroUnacknowledgedNeverWritesVelocity) {
 mode=5;ctrl=0;acknowledge_mode=false;const auto r=arm->probe_cpv_j1_j6_zero_from_hold(geometry);
 EXPECT_FALSE(r.success);EXPECT_TRUE(r.mode_attempted);EXPECT_FALSE(r.mode_confirmed);EXPECT_EQ(selectors,1);EXPECT_EQ(aux_zero_writes,0);EXPECT_EQ(cpv_position_writes,0);
}
TEST_F(CpvZeroTransport, AuxiliaryZeroWrongModeNeverWrites) {
 mode=6;const auto r=arm->probe_cpv_j1_j6_zero_from_hold(geometry);
 EXPECT_FALSE(r.success);EXPECT_EQ(aux_zero_writes,0);EXPECT_EQ(cpv_position_writes,0);EXPECT_EQ(selectors,0);
}
TEST_F(CpvZeroTransport, AuxiliaryZeroCtrlZeroRequiresFreshSameModeAdoption) {
 mode=5;ctrl=0;const auto r=arm->probe_cpv_j1_j6_zero_from_hold(geometry);
 EXPECT_TRUE(r.success)<<r.error<<r.cleanup_error;EXPECT_TRUE(r.mode_attempted);EXPECT_TRUE(r.mode_confirmed);EXPECT_EQ(selectors,1);
}
TEST_F(CpvZeroTransport, OnlyZeroVelocityAndMeasuredMotorPositionCanBeWritten) {
 auto r=arm->probe_cpv_j4_zero_velocity(geometry);
 ASSERT_TRUE(r.success)<<r.failure_phase<<":"<<r.error<<" cleanup "<<r.cleanup_error;
 EXPECT_TRUE(r.zero_readback_confirmed && r.observation_complete && r.stationary_confirmed);
 EXPECT_TRUE(r.position_restore_tx_confirmed);EXPECT_EQ(r.restored_motor_target,q);
 EXPECT_EQ(cpv_zero_writes,2);EXPECT_EQ(cpv_position_writes,30);EXPECT_EQ(selectors,1);
 std::lock_guard<std::mutex> lock(frames_mutex);
 const auto expected=encode_cpv_position(q);
 for(const auto & f:commands){
  if(f.can_id>=0x181 && f.can_id<=0x186 && f.data[0]=='w'){
   if(f.data[1]=='s') {EXPECT_EQ(f.can_id,0x184u);EXPECT_EQ(f.data[2],'p');
    EXPECT_TRUE(std::all_of(f.data+3,f.data+7,[](uint8_t b){return b==0;}));}
   else {const auto & e=expected[f.can_id-0x181];EXPECT_TRUE(std::equal(e.data.begin(),e.data.begin()+7,f.data));}
  }
  EXPECT_FALSE(f.can_id==0x471 || f.can_id==0x150);
 }
}
TEST_F(CpvZeroTransport, CancelAfterZeroRestoresPositionButNeverReportsSuccess) {
 auto r=arm->probe_cpv_j4_zero_velocity(geometry,[&]{return cpv_zero_writes>0;});
 EXPECT_FALSE(r.success);EXPECT_TRUE(r.cancellation_requested);
 EXPECT_TRUE(r.position_restore_tx_confirmed && r.stationary_confirmed)<<r.cleanup_error;
 EXPECT_FALSE(r.observation_complete);
}
TEST_F(CpvZeroTransport, CancelDuringCleanupPreservesStopButFailsExecution) {
 auto r=arm->probe_cpv_j4_zero_velocity(geometry,[&]{return cpv_position_writes>18;});
 EXPECT_FALSE(r.success);EXPECT_TRUE(r.cancellation_requested);
 EXPECT_TRUE(r.observation_complete && r.position_restore_tx_confirmed && r.stationary_confirmed);
}
TEST_F(CpvZeroTransport, NoVelocityReadbackDoesNotRetryAndStillRestoresPosition) {
 cpv_readback=false;auto r=arm->probe_cpv_j4_zero_velocity(geometry);
 EXPECT_FALSE(r.success);EXPECT_TRUE(r.observation_complete);EXPECT_FALSE(r.zero_readback_confirmed);
 EXPECT_TRUE(r.position_restore_tx_confirmed && r.stationary_confirmed)<<r.cleanup_error;
 EXPECT_EQ(cpv_zero_writes,2);
}
TEST_F(CpvZeroTransport, ModeNotAcknowledgedNeverSendsVelocityOrReclaimsMode) {
 acknowledge_mode=false;auto r=arm->probe_cpv_j4_zero_velocity(geometry);
 EXPECT_FALSE(r.success);EXPECT_TRUE(r.mode_attempted);EXPECT_FALSE(r.mode_confirmed);
 EXPECT_FALSE(r.zero_attempted || r.position_restore_attempted);EXPECT_EQ(cpv_zero_writes,0);
 EXPECT_FALSE(r.cleanup_error.empty());EXPECT_EQ(selectors,1);
}
TEST_F(CpvZeroTransport, ObservationExcursionStillAllowsCurrentPositionStop) {
 cpv_drift=true;auto r=arm->probe_cpv_j4_zero_velocity(geometry);
 EXPECT_FALSE(r.success);EXPECT_TRUE(r.zero_attempted);EXPECT_FALSE(r.observation_complete);
 EXPECT_TRUE(r.position_restore_tx_confirmed && r.stationary_confirmed)<<r.cleanup_error;
 EXPECT_NEAR(r.restored_motor_target[3],q[3]+.02,1e-12);
}
TEST_F(CpvZeroTransport, ForeignActuatorWriteBlocksCleanupReclaim) {
 cpv_foreign=true;auto r=arm->probe_cpv_j4_zero_velocity(geometry);
 EXPECT_FALSE(r.success);EXPECT_TRUE(r.zero_attempted);EXPECT_FALSE(r.position_restore_attempted);
 EXPECT_FALSE(r.cleanup_error.empty());EXPECT_EQ(cpv_zero_writes,1);
}
TEST_F(CpvZeroTransport, StaleFeedbackBeforeEntryNeverWrites) {
 pose_feedback=false;std::this_thread::sleep_for(60ms);auto r=arm->probe_cpv_j4_zero_velocity(geometry);
 EXPECT_FALSE(r.success);EXPECT_TRUE(r.events.empty());EXPECT_FALSE(r.mode_attempted);
 EXPECT_EQ(cpv_position_writes,0);EXPECT_EQ(cpv_zero_writes,0);
}
TEST_F(CpvZeroTransport, LostFeedbackAfterModeDoesNotClaimAStop) {
 lose_feedback_on_mode=true;auto r=arm->probe_cpv_j4_zero_velocity(geometry);
 EXPECT_FALSE(r.success);EXPECT_FALSE(r.stationary_confirmed || r.position_restore_tx_confirmed);
 EXPECT_EQ(cpv_zero_writes,0);
}
TEST_F(CpvZeroTransport, MissingZeroTransmitEchoNeverClaimsRestorationOrRetriesMotion) {
 bool injected=false;
 auto r=arm->probe_cpv_j4_zero_velocity(geometry,[&]{
  if(cpv_position_writes>=18 && !injected){SocketCanArmTestPeer::drop_cpv_j4_echo(*arm);injected=true;}
  return false;
 });
 EXPECT_TRUE(injected && r.mode_confirmed && r.zero_attempted);
 EXPECT_FALSE(r.success || r.zero_tx_confirmed || r.position_restore_tx_confirmed || r.stationary_confirmed);
 EXPECT_FALSE(r.cleanup_error.empty());EXPECT_EQ(selectors,1);
 // Initial zero and one explicit zero stop attempt, never a nonzero command
 // or a mode-select replay after uncertain transmit confirmation.
 EXPECT_EQ(cpv_zero_writes,2);
}
TEST_F(CpvZeroTransport, FinitePulseWritesExactlyOneTenMilliradianSpeedThenTimedZero) {
 auto r=arm->probe_cpv_j4_finite_velocity_pulse(geometry);
 ASSERT_TRUE(r.success)<<r.failure_phase<<":"<<r.error<<" cleanup "<<r.cleanup_error;
 EXPECT_TRUE(r.pulse_readback_confirmed && r.pulse_stop_readback_confirmed && r.pulse_observation_complete);
 EXPECT_TRUE(r.stationary_confirmed && r.position_restore_tx_confirmed);
 EXPECT_TRUE(r.pulse_command_acknowledged && r.pulse_feedback_received && r.pulse_motor_coverage_confirmed);
 EXPECT_EQ(r.pulse_feedback_raw,10);EXPECT_TRUE(r.pulse_stop_query_attempted && r.pulse_stop_feedback_received);
 EXPECT_EQ(r.pulse_stop_feedback_raw,0);
 EXPECT_GE(r.pulse_query_monotonic_s-r.pulse_start_monotonic_s,.150);
 EXPECT_LT(r.pulse_query_monotonic_s-r.pulse_start_monotonic_s,.250);
 for(auto count:r.pulse_counts)EXPECT_GE(count,20u);
 EXPECT_EQ(cpv_pulse_writes,1);EXPECT_EQ(cpv_zero_writes,3);
 EXPECT_GE(cpv_pulse_stop_time-cpv_pulse_time,.23);EXPECT_LE(cpv_pulse_stop_time-cpv_pulse_time,.260);
 std::lock_guard<std::mutex> lock(frames_mutex);
 bool pulse_seen=false,zero_after=false;
 for(const auto & f:commands)if(f.can_id>=0x181 && f.can_id<=0x186 && f.data[0]=='w') {
  if(f.data[1]=='s') {
   EXPECT_EQ(f.can_id,0x184u);EXPECT_EQ(f.can_dlc,7);EXPECT_EQ(f.data[2],'p');
   EXPECT_EQ(f.data[3],0);EXPECT_EQ(f.data[4],0);EXPECT_EQ(f.data[5],0);
   EXPECT_TRUE(f.data[6]==0 || f.data[6]==10);
   if(f.data[6]==10){EXPECT_FALSE(pulse_seen);pulse_seen=true;}
   else if(pulse_seen)zero_after=true;
  } else if(pulse_seen)EXPECT_TRUE(zero_after)<<"Position restoration before zero";
 }
 EXPECT_TRUE(pulse_seen && zero_after);
}
TEST_F(CpvZeroTransport, PulseTimerStopsWhileMainObservationCallbackIsBlocked) {
 bool blocked=false;
 auto r=arm->probe_cpv_j4_finite_velocity_pulse(geometry,[&] {
  if(cpv_pulse_writes>0 && !blocked){blocked=true;std::this_thread::sleep_for(400ms);}
  return false;
 });
 EXPECT_TRUE(blocked);EXPECT_FALSE(r.success); // Complete coverage was lost.
 EXPECT_TRUE(r.pulse_stop_tx_confirmed && r.stationary_confirmed);
 EXPECT_EQ(cpv_pulse_writes,1);EXPECT_LE(cpv_pulse_stop_time-cpv_pulse_time,.260);
}
TEST_F(CpvZeroTransport, PulseCancellationRequestsZeroImmediatelyAndPreservesFailure) {
 auto r=arm->probe_cpv_j4_finite_velocity_pulse(geometry,[&]{return cpv_pulse_writes>0;});
 EXPECT_FALSE(r.success);EXPECT_TRUE(r.cancellation_requested && r.pulse_stop_tx_confirmed);
 EXPECT_TRUE(r.stationary_confirmed && r.position_restore_tx_confirmed);
 EXPECT_EQ(cpv_pulse_writes,1);EXPECT_LT(cpv_pulse_stop_time-cpv_pulse_time,.15);
}
TEST_F(CpvZeroTransport, PulseFeedbackLossStillSendsTimedZeroButCannotClaimPositionStop) {
 cpv_pulse_lost_feedback=true;
 auto r=arm->probe_cpv_j4_finite_velocity_pulse(geometry);
 EXPECT_FALSE(r.success);EXPECT_TRUE(r.pulse_attempted && r.pulse_stop_tx_confirmed);
 EXPECT_FALSE(r.position_restore_tx_confirmed || r.stationary_confirmed);
 // Kernel TX echo precedes the independent fake firmware consuming the zero.
 const auto consumed_deadline=Clock::now()+100ms;
 while(cpv_pulse_stop_time==0. && Clock::now()<consumed_deadline)std::this_thread::sleep_for(1ms);
 EXPECT_EQ(cpv_pulse_writes,1);EXPECT_GE(cpv_zero_writes,2);
 EXPECT_GT(cpv_pulse_stop_time,cpv_pulse_time);
 EXPECT_LE(cpv_pulse_stop_time-cpv_pulse_time,.260);
}
TEST_F(CpvZeroTransport, PulseForeignOwnerBlocksReclaimAndCannotClaimStop) {
 cpv_pulse_foreign=true;
 auto r=arm->probe_cpv_j4_finite_velocity_pulse(geometry);
 EXPECT_FALSE(r.success);EXPECT_TRUE(r.pulse_attempted);
 EXPECT_FALSE(r.position_restore_tx_confirmed || r.stationary_confirmed || r.pulse_stop_tx_confirmed);
 EXPECT_FALSE(r.pulse_stop_error.empty());EXPECT_EQ(cpv_pulse_writes,1);EXPECT_EQ(cpv_zero_writes,1);
}
TEST_F(CpvZeroTransport, PulseReadbackFailureDoesNotResendPulseAndStillRestoresPosition) {
 cpv_pulse_readback=false;
 auto r=arm->probe_cpv_j4_finite_velocity_pulse(geometry);
 EXPECT_FALSE(r.success);EXPECT_FALSE(r.pulse_readback_confirmed || r.pulse_feedback_received);
 EXPECT_TRUE(r.pulse_command_acknowledged && r.pulse_stop_query_attempted && r.pulse_stop_feedback_received);
 EXPECT_NE(r.error.find("measured velocity response missing"),std::string::npos);
 EXPECT_TRUE(r.pulse_stop_tx_confirmed && r.position_restore_tx_confirmed && r.stationary_confirmed);
 EXPECT_EQ(cpv_pulse_writes,1);
}
TEST_F(CpvZeroTransport, FreshMeasuredZeroIsNotMissingFeedbackOrCommandReadback) {
 cpv_measured_velocity_zero=true;
 auto r=arm->probe_cpv_j4_finite_velocity_pulse(geometry);
 ASSERT_TRUE(r.success)<<r.error<<":"<<r.cleanup_error;
 EXPECT_TRUE(r.pulse_command_acknowledged && r.pulse_feedback_received);
 EXPECT_FALSE(r.pulse_readback_confirmed);EXPECT_EQ(r.pulse_feedback_raw,0);
 EXPECT_TRUE(r.pulse_motor_coverage_confirmed && r.pulse_stop_readback_confirmed);
 EXPECT_EQ(cpv_pulse_writes,1);
}
TEST_F(CpvZeroTransport, MissingPulseAckCannotUseLaterZeroAckAsProof) {
 cpv_pulse_ack=false;
 auto r=arm->probe_cpv_j4_finite_velocity_pulse(geometry);
 EXPECT_FALSE(r.success || r.pulse_command_acknowledged);
 EXPECT_TRUE(r.pulse_feedback_received && r.pulse_stop_query_attempted && r.pulse_stop_readback_confirmed);
 EXPECT_TRUE(r.pulse_stop_tx_confirmed && r.position_restore_tx_confirmed && r.stationary_confirmed);
 EXPECT_NE(r.error.find("write acknowledgement missing"),std::string::npos);
 EXPECT_EQ(cpv_pulse_writes,1);
}
TEST_F(CpvZeroTransport, MeasuredThreeMilliradianSpeedIsNearZeroButNotExactZero) {
 cpv_zero_response_raw=3;
 auto r=arm->probe_cpv_j4_finite_velocity_pulse(geometry);
 ASSERT_TRUE(r.success)<<r.error<<":"<<r.cleanup_error;
 EXPECT_TRUE(r.initial_zero_feedback_received && r.initial_zero_feedback_near_zero);
 EXPECT_FALSE(r.zero_readback_confirmed);EXPECT_EQ(r.initial_zero_feedback_raw,3);
 EXPECT_TRUE(r.pulse_stop_feedback_received && r.pulse_stop_feedback_near_zero && r.pulse_stop_command_acknowledged);
 EXPECT_FALSE(r.pulse_stop_readback_confirmed);EXPECT_EQ(r.pulse_stop_feedback_raw,3);
 EXPECT_TRUE(r.stationary_confirmed);
}
TEST_F(CpvZeroTransport, MeasuredVelocityAboveExistingStopBoundNeverStartsPulse) {
 cpv_zero_response_raw=21;
 auto r=arm->probe_cpv_j4_finite_velocity_pulse(geometry);
 EXPECT_FALSE(r.success || r.initial_zero_feedback_near_zero || r.pulse_attempted);
 EXPECT_TRUE(r.initial_zero_feedback_received);EXPECT_EQ(r.initial_zero_feedback_raw,21);
 EXPECT_TRUE(r.position_restore_tx_confirmed && r.stationary_confirmed);
}
TEST_F(CpvZeroTransport, FixedFortyPulseUsesSameDeadlineAndOnlyHeldEntry) {
 auto rejected=arm->probe_cpv_j4_finite_velocity_pulse040_from_hold(geometry);
 EXPECT_FALSE(rejected.success || rejected.mode_attempted || rejected.pulse_attempted);
 ctrl=1;mode=5;std::this_thread::sleep_for(20ms);
 auto r=arm->probe_cpv_j4_finite_velocity_pulse040_from_hold(geometry);
 ASSERT_TRUE(r.success)<<r.error<<":"<<r.cleanup_error;
 EXPECT_DOUBLE_EQ(r.pulse_velocity_rad_s,.04);EXPECT_EQ(r.pulse_feedback_raw,40);
 EXPECT_EQ(cpv_pulse_writes,1);EXPECT_LE(cpv_pulse_stop_time-cpv_pulse_time,.260);
 EXPECT_TRUE(r.pulse_stop_tx_confirmed && r.pulse_stop_command_acknowledged && r.stationary_confirmed);
 std::lock_guard<std::mutex> lock(frames_mutex);
 int nonzero=0;for(const auto & f:commands)if(f.can_id==0x184 && f.can_dlc==7 && f.data[0]=='w' && f.data[1]=='s' && f.data[2]=='p' && f.data[6]) {
  ++nonzero;EXPECT_EQ(f.data[6],40);EXPECT_EQ(f.data[3]|f.data[4]|f.data[5],0);
 }
 EXPECT_EQ(nonzero,1);EXPECT_THROW(detail::cpv_j4_finite_velocity_pulse(41),std::invalid_argument);
}
TEST_F(CpvZeroTransport, NegativeFortyIsOneSignedBigEndianPulseThenIndependentZero) {
 ctrl=1;mode=5;std::this_thread::sleep_for(20ms);
 auto r=arm->probe_cpv_j4_finite_velocity_pulse_negative040_from_hold(geometry);
 ASSERT_TRUE(r.success)<<r.error<<":"<<r.cleanup_error;
 EXPECT_DOUBLE_EQ(r.pulse_velocity_rad_s,-.04);EXPECT_EQ(r.pulse_feedback_raw,-40);
 EXPECT_EQ(cpv_pulse_writes,1);EXPECT_TRUE(r.pulse_stop_tx_confirmed && r.stationary_confirmed);
 EXPECT_GE(cpv_pulse_stop_time-cpv_pulse_time,.23);EXPECT_LE(cpv_pulse_stop_time-cpv_pulse_time,.260);
 std::lock_guard<std::mutex> lock(frames_mutex);
 int nonzero=0;for(const auto & f:commands)if(f.can_id==0x184 && f.can_dlc==7 && f.data[0]=='w' && f.data[1]=='s' && f.data[2]=='p' && f.data[6]) {
  ++nonzero;EXPECT_EQ(f.data[3],255);EXPECT_EQ(f.data[4],255);EXPECT_EQ(f.data[5],255);EXPECT_EQ(f.data[6],216);
 }
 EXPECT_EQ(nonzero,1);EXPECT_THROW(detail::cpv_j4_finite_velocity_pulse(-41),std::invalid_argument);
}
TEST_F(CpvZeroTransport, ZeroOnlyBrakingWindowPrecedesAnyPositionRestoration) {
 ctrl=1;mode=5;std::this_thread::sleep_for(20ms);
 auto r=arm->probe_cpv_j4_negative040_brake500_from_hold(geometry);
 ASSERT_TRUE(r.success)<<r.error<<":"<<r.cleanup_error;
 EXPECT_TRUE(r.zero_dwell_requested && r.zero_dwell_attempted && r.zero_dwell_complete && r.zero_dwell_j4_quiet);
 for(auto count:r.zero_dwell_counts)EXPECT_GE(count,45u);
 auto restore=std::find_if(r.events.begin(),r.events.end(),[](const auto & e){return e.phase=="restore_motor_position";});
 ASSERT_NE(restore,r.events.end());EXPECT_GE(restore->unix_time-r.pulse_stop_unix_s,.5);
 EXPECT_EQ(cpv_pulse_writes,1);EXPECT_EQ(cpv_zero_writes,3);
 EXPECT_LE(cpv_pulse_stop_time-cpv_pulse_time,.260);
}
TEST_F(CpvZeroTransport, CancellationDuringZeroBrakingStillRestoresAndFails) {
 ctrl=1;mode=5;std::this_thread::sleep_for(20ms);
 auto r=arm->probe_cpv_j4_negative040_brake500_from_hold(geometry,[&] {
  return cpv_pulse_stop_time>0. && std::chrono::duration<double>(Clock::now().time_since_epoch()).count()-cpv_pulse_stop_time>.1;
 });
 EXPECT_FALSE(r.success || r.zero_dwell_complete);
 EXPECT_TRUE(r.cancellation_requested && r.zero_dwell_attempted && r.pulse_stop_tx_confirmed && r.position_restore_tx_confirmed && r.stationary_confirmed);
 EXPECT_EQ(cpv_pulse_writes,1);
}
TEST_F(CpvZeroTransport, BrakingStartsWithFreshMovingAspAndQualifiesOnlyFullRawWindow) {
 ctrl=1;mode=5;std::this_thread::sleep_for(20ms);
 auto r=arm->probe_cpv_j4_negative040_brake500_from_hold(geometry,[&] {
  if(cpv_pulse_writes>0)cpv_zero_response_raw=-24;
  return false;
 });
 ASSERT_TRUE(r.success)<<r.error<<":"<<r.cleanup_error;
 EXPECT_TRUE(r.pulse_stop_feedback_received && r.pulse_stop_command_acknowledged);
 EXPECT_EQ(r.pulse_stop_feedback_raw,-24);EXPECT_FALSE(r.pulse_stop_feedback_near_zero);
 EXPECT_TRUE(r.zero_dwell_attempted && r.zero_dwell_complete && r.zero_dwell_j4_quiet && r.stationary_confirmed);
 for(auto count:r.zero_dwell_counts)EXPECT_GE(count,45u);
 EXPECT_EQ(cpv_pulse_writes,1);
}
TEST_F(CpvZeroTransport, OrdinaryPulseKeepsItsExistingFinalFeedbackBound) {
 ctrl=1;mode=5;std::this_thread::sleep_for(20ms);
 auto r=arm->probe_cpv_j4_finite_velocity_pulse_negative040_from_hold(geometry,[&] {
  if(cpv_pulse_writes>0)cpv_zero_response_raw=-24;
  return false;
 });
 EXPECT_FALSE(r.success || r.zero_dwell_attempted || r.pulse_stop_feedback_near_zero);
 EXPECT_TRUE(r.pulse_stop_feedback_received && r.pulse_stop_command_acknowledged && r.stationary_confirmed);
 EXPECT_NE(r.error.find("existing 0.02rad/s stop bound"),std::string::npos);
}
TEST_F(CpvZeroTransport, PulseEnvelopeFaultZerosImmediatelyThenRestoresMeasuredPosition) {
 cpv_pulse_drift=true;
 auto r=arm->probe_cpv_j4_finite_velocity_pulse(geometry);
 EXPECT_FALSE(r.success);EXPECT_TRUE(r.pulse_stop_tx_confirmed && r.stationary_confirmed);
 EXPECT_NEAR(r.restored_motor_target[3],q[3]+.02,1e-12);
 EXPECT_EQ(cpv_pulse_writes,1);EXPECT_LT(cpv_pulse_stop_time-cpv_pulse_time,.15);
}
TEST_F(CpvZeroTransport, PulseCancellationDuringRestoreNeverReportsUninterruptedSuccess) {
 auto r=arm->probe_cpv_j4_finite_velocity_pulse(geometry,[&]{return cpv_position_writes>18;});
 EXPECT_FALSE(r.success);EXPECT_TRUE(r.cancellation_requested && r.pulse_observation_complete);
 EXPECT_TRUE(r.pulse_stop_tx_confirmed && r.stationary_confirmed);
}
TEST_F(CpvZeroTransport, ExistingCpvPulseNeverSelectsModeOrPreloadsNewPosition) {
 ctrl=1;mode=5;recovery_velocity_raw=35;std::this_thread::sleep_for(20ms);
 auto r=arm->probe_cpv_j4_finite_velocity_pulse_from_hold(geometry,[&]{
  if(cpv_zero_writes>0)recovery_velocity_raw=0;
  return false;
 });
 ASSERT_TRUE(r.success)<<r.failure_phase<<":"<<r.error<<" cleanup "<<r.cleanup_error;
 EXPECT_TRUE(r.existing_cpv_entry && r.existing_cpv_entry_confirmed && r.mode_confirmed);
 EXPECT_FALSE(r.mode_attempted);EXPECT_EQ(selectors,0);EXPECT_EQ(cpv_pulse_writes,1);EXPECT_EQ(cpv_position_writes,12);
 ASSERT_TRUE(r.initial);EXPECT_NEAR(r.initial->feedback.velocity[0],.035,1e-12);
 std::lock_guard<std::mutex> lock(frames_mutex);
 auto first=std::find_if(commands.begin(),commands.end(),[](const can_frame & f){return f.can_id>=0x181 && f.can_id<=0x186 && f.data[0]=='w';});
 ASSERT_NE(first,commands.end());EXPECT_EQ(first->can_id,0x184u);EXPECT_EQ(first->data[1],'s');EXPECT_EQ(first->data[6],0);
}
TEST_F(CpvZeroTransport, ExistingCpvPulseRejectsMitWithoutAnyWriteOrReclaim) {
 auto r=arm->probe_cpv_j4_finite_velocity_pulse_from_hold(geometry);
 EXPECT_FALSE(r.success || r.existing_cpv_entry_confirmed || r.mode_attempted || r.zero_attempted);
 EXPECT_TRUE(r.events.empty());EXPECT_EQ(selectors,0);EXPECT_EQ(cpv_position_writes,0);EXPECT_EQ(cpv_pulse_writes,0);
}
TEST_F(CpvZeroTransport, ExistingCpvPulseAdoptsCtrlZeroWithOneFreshSameModeAcknowledgement) {
 ctrl=0;mode=5;std::this_thread::sleep_for(20ms);
 auto r=arm->probe_cpv_j4_finite_velocity_pulse_from_hold(geometry);
 ASSERT_TRUE(r.success)<<r.error<<":"<<r.cleanup_error;
 EXPECT_TRUE(r.existing_cpv_entry_confirmed && r.mode_attempted && r.mode_confirmed);
 EXPECT_EQ(selectors,1);EXPECT_EQ(cpv_position_writes,12);EXPECT_EQ(cpv_pulse_writes,1);
 ASSERT_FALSE(r.events.empty());EXPECT_EQ(r.events.front().phase,"adopt_existing_cpv_control");
}
TEST_F(CpvZeroTransport, ExistingCpvPulseUnacknowledgedCtrlZeroNeverSendsVelocityOrPosition) {
 ctrl=0;mode=5;acknowledge_mode=false;std::this_thread::sleep_for(20ms);
 auto r=arm->probe_cpv_j4_finite_velocity_pulse_from_hold(geometry);
 EXPECT_FALSE(r.success || r.mode_confirmed || r.zero_attempted || r.position_restore_attempted);
 EXPECT_TRUE(r.mode_attempted && r.existing_cpv_entry_confirmed);
 EXPECT_EQ(selectors,1);EXPECT_EQ(cpv_position_writes,0);EXPECT_EQ(cpv_pulse_writes,0);EXPECT_EQ(cpv_zero_writes,0);
}
TEST(CpvSmoothReference, FixedQuinticSourceTimeCorrectionAndCaps) {
 const double q=1.3;
 auto a=detail::cpv_j4_smooth_reference(q,0.),b=detail::cpv_j4_smooth_reference(q,.3),c=detail::cpv_j4_smooth_reference(q,.6);
 EXPECT_DOUBLE_EQ(a[0],q);EXPECT_DOUBLE_EQ(a[1],0.);
 EXPECT_NEAR(b[0],q-.005,1e-14);EXPECT_NEAR(b[1],-.03125,1e-14);
 EXPECT_DOUBLE_EQ(c[0],q-.01);EXPECT_DOUBLE_EQ(c[1],0.);
 const auto past=detail::cpv_j4_smooth_reference(q,.29);
 EXPECT_EQ(detail::cpv_j4_smooth_velocity(q,.3,.29,past[0]),-31);
 EXPECT_EQ(detail::cpv_j4_smooth_velocity(q,.8,.79,q),-80);
 EXPECT_EQ(detail::cpv_j4_smooth_velocity(q,.8,.79,q-.03),80);
 EXPECT_THROW(detail::cpv_j4_smooth_velocity(q,1.,.99,q),std::invalid_argument);
 EXPECT_THROW(detail::cpv_j4_smooth_velocity(q,.3,.279,q),std::invalid_argument);
 EXPECT_THROW(detail::cpv_j4_smooth_velocity(q,.3,.301,q),std::invalid_argument);
 EXPECT_THROW(detail::cpv_j4_smooth_velocity_frame(81),std::invalid_argument);
 const auto f=detail::cpv_j4_smooth_velocity_frame(-80);EXPECT_EQ(f.data[3],255);EXPECT_EQ(f.data[6],176);
}
TEST_F(CpvZeroTransport, SmoothReferenceIsFiniteSourceClockedAndBrakesBeforePosition) {
 ctrl=1;mode=5;std::this_thread::sleep_for(20ms);
 auto r=arm->probe_cpv_j4_smooth010_from_hold(geometry);
 ASSERT_TRUE(r.success)<<r.failure_phase<<":"<<r.error<<":"<<r.cleanup_error;
 EXPECT_TRUE(r.smooth_reference_complete && r.zero_dwell_j4_quiet && r.stationary_confirmed);
 ASSERT_GE(r.velocity_writes.size(),80u);EXPECT_LT(r.velocity_writes.size(),102u);
 for(size_t i=0;i<r.velocity_writes.size();++i){const auto & w=r.velocity_writes[i];
   EXPECT_TRUE(w.tx_confirmed);EXPECT_LE(std::abs(w.encoded_velocity),80);EXPECT_LT(w.elapsed,1.);
   EXPECT_LE(w.source_unix,w.write_unix);EXPECT_LE(w.write_unix-w.source_unix,.020001);
   if(i)EXPECT_GE(w.write_monotonic-r.velocity_writes[i-1].write_monotonic,.01);
 }
 EXPECT_GE(r.pulse_stop_monotonic_s-r.reference_start_monotonic,.999);
 EXPECT_LE(r.pulse_stop_monotonic_s-r.reference_start_monotonic,1.020);
 auto restore=std::find_if(r.events.begin(),r.events.end(),[](const auto & e){return e.phase=="restore_motor_position";});
 ASSERT_NE(restore,r.events.end());EXPECT_GE(restore->unix_time-r.pulse_stop_unix_s,.5);
 EXPECT_EQ(cpv_position_writes,12);EXPECT_EQ(cpv_speed_raw,0);
}
TEST_F(CpvZeroTransport, SmoothTimerZerosBlockedObserverWithoutLateReferenceRestart) {
 ctrl=1;mode=5;std::this_thread::sleep_for(20ms);bool blocked=false;
 auto r=arm->probe_cpv_j4_smooth010_from_hold(geometry,[&]{
  if(cpv_pulse_writes>1 && !blocked){blocked=true;std::this_thread::sleep_for(1200ms);}return false;
 });
 EXPECT_TRUE(blocked && r.pulse_stop_tx_confirmed && r.position_restore_tx_confirmed);
 EXPECT_FALSE(r.success || r.smooth_reference_complete);
 EXPECT_LE(r.pulse_stop_monotonic_s-r.reference_start_monotonic,1.020);
 for(const auto & w:r.velocity_writes)EXPECT_LT(w.write_monotonic,r.pulse_stop_monotonic_s);
 EXPECT_EQ(cpv_speed_raw,0);
}
TEST_F(CpvZeroTransport, SmoothCancellationZerosAndRetainsFailure) {
 ctrl=1;mode=5;std::this_thread::sleep_for(20ms);
 auto r=arm->probe_cpv_j4_smooth010_from_hold(geometry,[&]{return cpv_pulse_writes>2;});
 EXPECT_FALSE(r.success);EXPECT_TRUE(r.cancellation_requested && r.pulse_stop_tx_confirmed && r.stationary_confirmed);
 EXPECT_LT(r.pulse_stop_monotonic_s-r.reference_start_monotonic,.5);EXPECT_EQ(cpv_speed_raw,0);
}
TEST_F(CpvZeroTransport, SmoothLostFeedbackZerosWithoutFalseStrictStop) {
 ctrl=1;mode=5;cpv_pulse_lost_feedback=true;std::this_thread::sleep_for(20ms);
 auto r=arm->probe_cpv_j4_smooth010_from_hold(geometry);
 EXPECT_FALSE(r.success || r.stationary_confirmed)<<r.error<<":"<<r.cleanup_error;
 EXPECT_TRUE(r.pulse_stop_tx_confirmed);EXPECT_LT(r.pulse_stop_monotonic_s-r.reference_start_monotonic,1.020);
 // The20ms smooth-input limit can stop before the existing50ms motor hold
 // freshness expires. A fresh measured-position stop is allowed; it must not
 // be confused with a subsequently confirmed full stationary window.
 if(r.position_restore_tx_confirmed) {
   EXPECT_EQ(r.restored_motor_target,q);
   for(const auto & e:r.events)if(e.phase=="restore_motor_position") {
     const LinearHoldSample * latest=nullptr;
     for(const auto & o:r.observations)if(o.unix_time<=e.unix_time)latest=&o;
     ASSERT_NE(latest,nullptr);detail::require_linear_hold_feedback(*latest);
     for(double stamp:latest->feedback.motor_stamp)EXPECT_LT(e.unix_time-stamp,.05);
   }
 }
}
TEST(CpvSmoothReference, PositiveCounterpartReversesReferenceAndPreservesCaps) {
 const auto p=detail::cpv_j4_smooth_reference(1.3,.3,.01),n=detail::cpv_j4_smooth_reference(1.3,.3);
 EXPECT_NEAR(p[0]+n[0],2.6,1e-14);EXPECT_DOUBLE_EQ(p[1],-n[1]);
 EXPECT_EQ(detail::cpv_j4_smooth_velocity(1.3,.8,.79,1.3,.01),80);
 EXPECT_THROW(detail::cpv_j4_smooth_reference(1.3,.3,.03),std::invalid_argument);
}
TEST_F(CpvZeroTransport, SmoothPositiveFiveSecondsKeepsDirectionTimerAndStop) {
 ctrl=1;mode=5;std::this_thread::sleep_for(20ms);
 auto r=arm->probe_cpv_j4_smooth_positive010_zero5000_from_hold(geometry);
 ASSERT_TRUE(r.success)<<r.error<<":"<<r.cleanup_error;
 EXPECT_DOUBLE_EQ(r.reference_displacement_rad,.01);EXPECT_TRUE(r.smooth_reference_complete && r.zero_dwell_complete && r.stationary_confirmed);
 for(const auto & w:r.velocity_writes){EXPECT_GE(w.encoded_velocity,0);EXPECT_LE(w.encoded_velocity,80);EXPECT_GE(w.reference_position,r.reference_origin);}
 EXPECT_LE(r.pulse_stop_monotonic_s-r.reference_start_monotonic,1.020);
 for(auto count:r.zero_dwell_counts)EXPECT_GE(count,450u);
 EXPECT_EQ(cpv_position_writes,12);
}
TEST_F(CpvZeroTransport, SmoothFixedFiveSecondZeroObservationDoesNotWritePositionEarly) {
 ctrl=1;mode=5;std::this_thread::sleep_for(20ms);
 auto r=arm->probe_cpv_j4_smooth010_zero5000_from_hold(geometry);
 ASSERT_TRUE(r.success)<<r.error<<":"<<r.cleanup_error;
 EXPECT_DOUBLE_EQ(r.zero_dwell_requested_s,5.);EXPECT_TRUE(r.zero_dwell_complete && r.zero_dwell_j4_quiet);
 for(auto count:r.zero_dwell_counts)EXPECT_GE(count,450u);
 EXPECT_GE(r.zero_dwell_end_unix_s-r.zero_dwell_begin_unix_s,4.995);
 for(const auto & e:r.events)if(e.phase=="restore_motor_position")EXPECT_GE(e.unix_time-r.pulse_stop_unix_s,5.);
 EXPECT_EQ(cpv_position_writes,12);EXPECT_TRUE(r.smooth_reference_complete);
}
TEST_F(CpvZeroTransport, SmoothFiveSecondObservationCancellationIsNotACompletedWindow) {
 ctrl=1;mode=5;std::this_thread::sleep_for(20ms);
 const double begin=std::chrono::duration<double>(Clock::now().time_since_epoch()).count();
 auto r=arm->probe_cpv_j4_smooth010_zero5000_from_hold(geometry,[&]{return std::chrono::duration<double>(Clock::now().time_since_epoch()).count()-begin>3.5;});
 EXPECT_FALSE(r.success || r.zero_dwell_complete);EXPECT_TRUE(r.zero_dwell_attempted && r.cancellation_requested);
 EXPECT_TRUE(r.pulse_stop_tx_confirmed && r.position_restore_tx_confirmed && r.stationary_confirmed);
}
TEST_F(CpvZeroTransport, RetainedZeroObservesFinalStrictStopWithoutRequiringPrecedingQuiet) {
 ctrl=1;mode=5;cpv_final_braking_spike=true;std::this_thread::sleep_for(20ms);
 auto r=arm->probe_cpv_j4_smooth010_retain_zero_from_hold(geometry,false);
 ASSERT_TRUE(r.success)<<r.error<<":"<<r.cleanup_error;
 EXPECT_FALSE(r.zero_dwell_j4_quiet || r.position_restore_attempted);
 EXPECT_TRUE(r.zero_dwell_complete && r.zero_hold_retained && r.stationary_confirmed);
 EXPECT_EQ(cpv_position_writes,0);
 EXPECT_GT(r.zero_dwell_peak_velocity[3],.02);
}
TEST_F(CpvZeroTransport, RetainedZeroUnquietJ4StillFailsOriginalAllAxisStrictStop) {
 ctrl=1;mode=5;cpv_postzero_j4_velocity_raw=30;std::this_thread::sleep_for(20ms);
 auto r=arm->probe_cpv_j4_smooth010_retain_zero_from_hold(geometry,false);
 EXPECT_FALSE(r.success || r.zero_dwell_j4_quiet || r.stationary_confirmed || r.position_restore_attempted);
 EXPECT_TRUE(r.zero_dwell_complete && r.zero_hold_retained)<<r.error<<":"<<r.cleanup_error;
 EXPECT_EQ(cpv_position_writes,0);EXPECT_NE(r.cleanup_error.find("strict raw stop"),std::string::npos);
}
TEST_F(CpvZeroTransport, SmoothOriginalPoHandoffStillRequiresPrecedingQuiet) {
 ctrl=1;mode=5;cpv_final_braking_spike=true;std::this_thread::sleep_for(20ms);
 auto r=arm->probe_cpv_j4_smooth010_zero5000_from_hold(geometry);
 EXPECT_FALSE(r.success || r.zero_dwell_j4_quiet || r.zero_hold_retained);
 EXPECT_TRUE(r.zero_dwell_complete && r.position_restore_tx_confirmed && r.stationary_confirmed);
 EXPECT_NE(r.error.find("before PO handoff"),std::string::npos);EXPECT_EQ(cpv_position_writes,12);
}
TEST(CpvSmoothReference, DoubleDisplacementIsExactFiniteOptionWithSeparateEncodingCap) {
 EXPECT_DOUBLE_EQ(detail::cpv_j4_smooth_reference(1.,.3,.02)[0],1.01);
 EXPECT_DOUBLE_EQ(detail::cpv_j4_smooth_reference(1.,.3,.02)[1],.0625);
 EXPECT_NEAR(detail::cpv_j4_smooth_reference(1.,.6,-.02)[0],.98,1e-12);
 EXPECT_EQ(detail::cpv_j4_smooth_velocity(1.,.8,.79,1.,-.02),-120);
 EXPECT_THROW(detail::cpv_j4_smooth_reference(1.,.3,.03),std::invalid_argument);
 EXPECT_THROW(detail::cpv_j4_smooth_velocity_frame(120),std::invalid_argument);
 EXPECT_NO_THROW(detail::cpv_j4_smooth_velocity_frame(120,true));
 EXPECT_THROW(detail::cpv_j4_smooth_velocity_frame(121,true),std::invalid_argument);
 EXPECT_THROW(detail::cpv_j4_smooth_velocity(1.,1.,.99,1.,.02),std::invalid_argument);
}
TEST_F(CpvZeroTransport, RetainedZeroDoubleDisplacementNegativeKeepsTimerAndStop) {
 ctrl=1;mode=5;std::this_thread::sleep_for(20ms);
 auto r=arm->probe_cpv_j4_smooth020_retain_zero_from_hold(geometry,false);
 ASSERT_TRUE(r.success)<<r.error<<":"<<r.cleanup_error;
 EXPECT_DOUBLE_EQ(r.reference_displacement_rad,-.02);EXPECT_TRUE(r.zero_hold_retained && r.stationary_confirmed);
 for(const auto & w:r.velocity_writes){EXPECT_GE(w.encoded_velocity,-120);EXPECT_LE(w.encoded_velocity,0);}
 EXPECT_LE(r.pulse_stop_monotonic_s-r.reference_start_monotonic,1.020);EXPECT_EQ(cpv_position_writes,0);
}
TEST_F(CpvZeroTransport, RetainedZeroDoubleDisplacementPositiveKeepsTimerAndStop) {
 ctrl=1;mode=5;std::this_thread::sleep_for(20ms);
 auto r=arm->probe_cpv_j4_smooth020_retain_zero_from_hold(geometry,true);
 ASSERT_TRUE(r.success)<<r.error<<":"<<r.cleanup_error;
 EXPECT_DOUBLE_EQ(r.reference_displacement_rad,.02);EXPECT_TRUE(r.zero_hold_retained && r.stationary_confirmed);
 for(const auto & w:r.velocity_writes){EXPECT_GE(w.encoded_velocity,0);EXPECT_LE(w.encoded_velocity,120);}
 EXPECT_EQ(cpv_position_writes,0);
}
TEST_F(CpvZeroTransport, RetainedZeroDoubleDisplacementCancellationCannotCompleteOrRetain) {
 ctrl=1;mode=5;std::this_thread::sleep_for(20ms);const auto start=Clock::now();
 auto r=arm->probe_cpv_j4_smooth020_retain_zero_from_hold(geometry,false,[&]{return Clock::now()-start>2200ms;});
 EXPECT_FALSE(r.success || r.zero_hold_retained);EXPECT_TRUE(r.cancellation_requested && r.pulse_stop_tx_confirmed && r.position_restore_tx_confirmed);
 EXPECT_LE(r.pulse_stop_monotonic_s-r.reference_start_monotonic,1.020);
}
TEST_F(CpvZeroTransport, RetainedZeroNegativeCompletesFixedReferenceAndNeverWritesPosition) {
 ctrl=1;mode=5;std::this_thread::sleep_for(20ms);
 auto r=arm->probe_cpv_j4_smooth010_retain_zero_from_hold(geometry,false);
 std::cerr<<std::setprecision(17)<<"ACK_TIMING success="<<r.success<<" start="<<r.reference_start_monotonic<<" zero="<<r.pulse_stop_monotonic_s;
 if(!r.velocity_writes.empty()) {const auto & w=r.velocity_writes.back();std::cerr<<" last_write="<<w.write_monotonic<<" elapsed="<<w.elapsed<<" raw="<<w.encoded_velocity<<" ack="<<w.acknowledged<<" ack_received="<<w.acknowledgement_received_monotonic;}
 {std::lock_guard<std::mutex> lock(frames_mutex);std::cerr<<" fixture_ack_sends=";for(size_t i=cpv_ack_send_times.size()>12?cpv_ack_send_times.size()-12:0;i<cpv_ack_send_times.size();++i)std::cerr<<" ["<<cpv_ack_send_times[i][0]<<","<<cpv_ack_send_times[i][1]<<"]";}
 std::cerr<<"\n";
 ASSERT_TRUE(r.success)<<r.error<<":"<<r.cleanup_error;
 EXPECT_TRUE(r.retain_zero_requested && r.zero_hold_retained && r.smooth_reference_complete && r.zero_dwell_complete && r.stationary_confirmed);
 EXPECT_FALSE(r.position_restore_attempted || r.position_restore_tx_confirmed);EXPECT_EQ(cpv_position_writes,0);
 EXPECT_NEAR(r.retained_zero_motor_reference[3],r.reference_origin-.01,1e-12);
 EXPECT_GE(r.zero_hold_retained_unix_s-r.pulse_stop_unix_s,5.);
}
TEST_F(CpvZeroTransport, RetainedZeroPositiveCompletesFixedReferenceAndNeverWritesPosition) {
 ctrl=1;mode=5;std::this_thread::sleep_for(20ms);
 auto r=arm->probe_cpv_j4_smooth010_retain_zero_from_hold(geometry,true);
 ASSERT_TRUE(r.success)<<r.error<<":"<<r.cleanup_error;
 EXPECT_TRUE(r.zero_hold_retained && r.stationary_confirmed);EXPECT_FALSE(r.position_restore_tx_confirmed);
 EXPECT_NEAR(r.retained_zero_motor_reference[3],r.reference_origin+.01,1e-12);EXPECT_EQ(cpv_position_writes,0);
}
TEST_F(CpvZeroTransport, RetainedZeroDoesNotBypassIncompleteBrakingOrCancellation) {
 ctrl=1;mode=5;std::this_thread::sleep_for(20ms);const auto start=Clock::now();
 auto r=arm->probe_cpv_j4_smooth010_retain_zero_from_hold(geometry,false,[&]{return Clock::now()-start>3500ms;});
 EXPECT_FALSE(r.success || r.zero_hold_retained || r.zero_dwell_complete);
 EXPECT_TRUE(r.cancellation_requested && r.pulse_stop_tx_confirmed && r.position_restore_tx_confirmed);
 EXPECT_EQ(cpv_position_writes,12);
}
TEST_F(CpvZeroTransport, RetainedZeroDoesNotReplaceOriginalMissingAckRecovery) {
 ctrl=1;mode=5;cpv_pulse_ack=false;std::this_thread::sleep_for(20ms);
 auto r=arm->probe_cpv_j4_smooth010_retain_zero_from_hold(geometry,true);
 EXPECT_FALSE(r.success || r.zero_hold_retained);EXPECT_TRUE(r.pulse_stop_tx_confirmed && r.position_restore_tx_confirmed);
 EXPECT_EQ(cpv_position_writes,12);EXPECT_EQ(cpv_pulse_writes,1);
}
TEST_F(CpvZeroTransport, RetainedZeroQuietJ4CannotHideOtherAxisStrictStopFailure) {
 ctrl=1;mode=5;std::this_thread::sleep_for(20ms);
 auto r=arm->probe_cpv_j4_smooth010_retain_zero_from_hold(geometry,false,[&]{if(cpv_pulse_writes>0)recovery_velocity_raw=30;return false;});
 EXPECT_FALSE(r.success || r.stationary_confirmed);EXPECT_TRUE(r.zero_hold_retained && r.zero_dwell_complete)<<r.error<<":"<<r.cleanup_error<<":"<<r.failure_phase;
 EXPECT_EQ(cpv_position_writes,0);EXPECT_NE(r.cleanup_error.find("strict raw stop"),std::string::npos);
}
TEST(CpvSmoothReference, Lead30ChangesOnlyVelocityForExactSixtyReference) {
 for(double sign:{-1.,1.}) {
  const double delta=sign*.06,origin=1.3,elapsed=.2,source=.19;
  const double measured=detail::cpv_j4_smooth_reference(origin,source,delta)[0];
  const double ff=1.15*detail::cpv_j4_smooth_reference(origin,elapsed+.03,delta)[1];
  EXPECT_EQ(detail::cpv_j4_smooth_velocity(origin,elapsed,source,measured,delta,true,true,20.,true,true),int32_t(std::llround(1000.*ff)));
  EXPECT_NE(detail::cpv_j4_smooth_velocity(origin,elapsed,source,measured,delta,true,true,20.,true,true),detail::cpv_j4_smooth_velocity(origin,elapsed,source,measured,delta,true,true,20.,true));
  EXPECT_LE(std::abs(detail::cpv_j4_smooth_velocity(origin,.3,.29,origin+sign*.1,delta,true,true,20.,true,true)),300);
 }
 EXPECT_THROW(detail::cpv_j4_smooth_velocity(1.3,.2,.19,1.3,.04,true,true,20.,true,true),std::invalid_argument);
 EXPECT_THROW(detail::cpv_j4_smooth_velocity(1.3,.2,.19,1.3,.06,true,true,20.,false,true),std::invalid_argument);
 EXPECT_THROW(detail::cpv_j4_smooth_velocity(1.3,.2,.17,1.3,.06,true,true,20.,true,true),std::invalid_argument);
 EXPECT_THROW(detail::cpv_j4_smooth_velocity(1.3,1.,.99,1.3,.06,true,true,20.,true,true),std::invalid_argument);
}
TEST_F(CpvZeroTransport, Lead30NegativeKeepsUnshiftedReferenceAndOriginalStop) {
 ctrl=1;mode=5;cpv_smooth_endpoint_mrad=-60;std::this_thread::sleep_for(20ms);
 auto r=arm->probe_cpv_j4_smooth060_lead030_retain_zero_from_hold(geometry,false);
 ASSERT_TRUE(r.success)<<r.error<<":"<<r.cleanup_error;
 EXPECT_DOUBLE_EQ(r.reference_displacement_rad,-.06);
 for(const auto & w:r.velocity_writes) {
  EXPECT_DOUBLE_EQ(w.reference_position,detail::cpv_j4_smooth_reference(r.reference_origin,w.elapsed,-.06)[0]);
  EXPECT_DOUBLE_EQ(w.feedforward_velocity,1.15*detail::cpv_j4_smooth_reference(r.reference_origin,w.elapsed+.03,-.06)[1]);
  EXPECT_EQ(w.encoded_velocity,detail::cpv_j4_smooth_velocity(r.reference_origin,w.elapsed,w.source_unix-r.reference_start_unix,w.measured_position,-.06,true,true,20.,true,true));
  EXPECT_TRUE(w.tx_confirmed && w.acknowledged);
 }
 EXPECT_TRUE(r.smooth_reference_complete && r.zero_dwell_complete && r.stationary_confirmed && r.zero_hold_retained);
 EXPECT_LE(r.pulse_stop_monotonic_s-r.reference_start_monotonic,1.020);EXPECT_EQ(cpv_position_writes,0);
}
TEST_F(CpvZeroTransport, Lead30PositiveKeepsUnshiftedReferenceAndOriginalStop) {
 ctrl=1;mode=5;cpv_smooth_endpoint_mrad=60;std::this_thread::sleep_for(20ms);
 auto r=arm->probe_cpv_j4_smooth060_lead030_retain_zero_from_hold(geometry,true);
 ASSERT_TRUE(r.success)<<r.error<<":"<<r.cleanup_error;
 EXPECT_DOUBLE_EQ(r.reference_displacement_rad,.06);
 for(const auto & w:r.velocity_writes) {
  EXPECT_DOUBLE_EQ(w.feedforward_velocity,1.15*detail::cpv_j4_smooth_reference(r.reference_origin,w.elapsed+.03,.06)[1]);
  EXPECT_LE(std::abs(w.encoded_velocity),300);EXPECT_TRUE(w.tx_confirmed && w.acknowledged);
 }
 EXPECT_TRUE(r.smooth_reference_complete && r.zero_dwell_complete && r.stationary_confirmed && r.zero_hold_retained);
 EXPECT_LE(r.pulse_stop_monotonic_s-r.reference_start_monotonic,1.020);EXPECT_EQ(cpv_position_writes,0);
}
TEST_F(CpvZeroTransport, Lead30MissingAckAndCancellationNeverBecomeSuccess) {
 ctrl=1;mode=5;cpv_pulse_ack=false;std::this_thread::sleep_for(20ms);
 auto r=arm->probe_cpv_j4_smooth060_lead030_retain_zero_from_hold(geometry,true);
 EXPECT_FALSE(r.success || r.smooth_reference_complete);EXPECT_TRUE(r.pulse_stop_tx_confirmed && r.stationary_confirmed);
 EXPECT_EQ(cpv_pulse_writes,1);EXPECT_NE(r.error.find("ACK missing"),std::string::npos);
}
TEST_F(CpvZeroTransport, Lead30CancellationStillZerosAndReportsFailure) {
 ctrl=1;mode=5;std::this_thread::sleep_for(20ms);
 auto r=arm->probe_cpv_j4_smooth060_lead030_retain_zero_from_hold(geometry,false,[&]{return cpv_pulse_writes>2;});
 EXPECT_FALSE(r.success || r.smooth_reference_complete);
 EXPECT_TRUE(r.cancellation_requested && r.pulse_stop_tx_confirmed && r.stationary_confirmed);
}
TEST(CpvSmoothReference, FinalConfirmedZeroCoalescesLateDuplicateWithoutNewAck) {
 CpvVelocityWrite last,next;
 last.elapsed=.988707826;last.write_monotonic=843481.+last.elapsed;
 last.encoded_velocity=0;last.tx_confirmed=true;last.acknowledged=true;
 next.elapsed=.999254531;next.write_monotonic=843481.+next.elapsed;next.encoded_velocity=0;
 EXPECT_TRUE(detail::coalesce_final_confirmed_zero(last,next));
 // No acknowledgement is invented for the suppressed candidate.
 EXPECT_FALSE(next.tx_confirmed || next.acknowledged);
 auto changed=last;changed.acknowledged=false;EXPECT_FALSE(detail::coalesce_final_confirmed_zero(changed,next));
 changed=last;changed.tx_confirmed=false;EXPECT_FALSE(detail::coalesce_final_confirmed_zero(changed,next));
 changed=last;changed.encoded_velocity=1;EXPECT_FALSE(detail::coalesce_final_confirmed_zero(changed,next));
 changed=last;changed.elapsed=.979;EXPECT_FALSE(detail::coalesce_final_confirmed_zero(changed,next));
 changed=next;changed.encoded_velocity=-1;EXPECT_FALSE(detail::coalesce_final_confirmed_zero(last,changed));
 changed=next;changed.elapsed=1.;EXPECT_FALSE(detail::coalesce_final_confirmed_zero(last,changed));
 changed=next;changed.elapsed=.98;EXPECT_FALSE(detail::coalesce_final_confirmed_zero(last,changed));
 changed=next;changed.write_monotonic=last.write_monotonic+.020002;
 EXPECT_FALSE(detail::coalesce_final_confirmed_zero(last,changed));
 changed=next;changed.write_monotonic=last.write_monotonic-.001;
 EXPECT_FALSE(detail::coalesce_final_confirmed_zero(last,changed));
}
TEST_F(CpvZeroTransport, RetainedZeroEndpointUsesOnlyRealWritesAndKeepsIndependentDeadline) {
 ctrl=1;mode=5;cpv_smooth_endpoint_mrad=-10;std::this_thread::sleep_for(20ms);
 auto r=arm->probe_cpv_j4_smooth010_retain_zero_from_hold(geometry,false);
 ASSERT_TRUE(r.success)<<r.error<<":"<<r.cleanup_error;
 ASSERT_GE(r.velocity_writes.size(),80u);
 const auto & last=r.velocity_writes.back();
 EXPECT_EQ(last.encoded_velocity,0);EXPECT_GE(last.elapsed,.98);
 EXPECT_TRUE(last.tx_confirmed && last.acknowledged && r.final_reference_acknowledged);
 for(const auto & w:r.velocity_writes)EXPECT_TRUE(w.tx_confirmed && w.acknowledged);
 if(r.final_zero_reference_coalesced_count) {
  EXPECT_GT(r.first_final_zero_coalesced_elapsed,last.elapsed);
  EXPECT_LT(r.first_final_zero_coalesced_elapsed,1.);
 }
 EXPECT_GE(r.pulse_stop_monotonic_s-r.reference_start_monotonic,1.);
 EXPECT_LE(r.pulse_stop_monotonic_s-r.reference_start_monotonic,1.020);
 EXPECT_TRUE(r.smooth_reference_complete && r.zero_dwell_complete && r.stationary_confirmed && r.zero_hold_retained);
 EXPECT_EQ(cpv_position_writes,0);
}
TEST_F(CpvZeroTransport, SmoothWaitsForDelayedAckWithinExistingBudgetWithFreshReference) {
 ctrl=1;mode=5;cpv_delay_ack_once_ms=14;std::this_thread::sleep_for(20ms);
 auto r=arm->probe_cpv_j4_smooth010_from_hold(geometry);
 ASSERT_TRUE(r.success)<<r.error<<":"<<r.cleanup_error;
 EXPECT_GT(r.reference_ack_wait_max_gap_s,.01);EXPECT_LE(r.reference_ack_wait_max_gap_s,.020001);
 EXPECT_TRUE(r.final_reference_acknowledged);
 for(const auto & w:r.velocity_writes){EXPECT_TRUE(w.tx_confirmed && w.acknowledged);EXPECT_GE(w.acknowledgement_unix,w.write_unix);}
}
TEST_F(CpvZeroTransport, SmoothDelayedAckBeyondBudgetZerosWithoutRetransmit) {
 ctrl=1;mode=5;cpv_delay_ack_once_ms=35;std::this_thread::sleep_for(20ms);
 auto r=arm->probe_cpv_j4_smooth010_from_hold(geometry);
 EXPECT_FALSE(r.success);EXPECT_TRUE(r.pulse_stop_tx_confirmed && r.stationary_confirmed);
 EXPECT_NE(r.error.find("ACK missing within20ms"),std::string::npos);EXPECT_EQ(cpv_pulse_writes,1);
}
TEST_F(CpvZeroTransport, SmoothFinalReferenceCannotBorrowTimerZeroAck) {
 ctrl=1;mode=5;std::this_thread::sleep_for(20ms);double started=0.;
 auto r=arm->probe_cpv_j4_smooth010_from_hold(geometry,[&]{
  if(cpv_pulse_writes>0 && started==0.)started=std::chrono::duration<double>(Clock::now().time_since_epoch()).count();
  if(started>0. && std::chrono::duration<double>(Clock::now().time_since_epoch()).count()-started>.92)cpv_pulse_ack=false;
  return false;
 });
 EXPECT_FALSE(r.success || r.smooth_reference_complete || r.final_reference_acknowledged);
 EXPECT_TRUE(r.pulse_stop_tx_confirmed && r.stationary_confirmed);
 EXPECT_NE(r.error.find("ACK missing"),std::string::npos);
}
TEST_F(CpvZeroTransport, SmoothMissingCommandAckStopsWithoutResending) {
 ctrl=1;mode=5;cpv_pulse_ack=false;std::this_thread::sleep_for(20ms);
 auto r=arm->probe_cpv_j4_smooth010_from_hold(geometry);
 EXPECT_FALSE(r.success);EXPECT_TRUE(r.pulse_stop_tx_confirmed && r.stationary_confirmed);
 EXPECT_NE(r.error.find("ACK missing"),std::string::npos);EXPECT_EQ(cpv_pulse_writes,1);
}
TEST_F(CpvZeroTransport, SmoothForeignControlNeverReclaimsActuators) {
 ctrl=1;mode=5;cpv_pulse_foreign=true;std::this_thread::sleep_for(20ms);
 auto r=arm->probe_cpv_j4_smooth010_from_hold(geometry);
 EXPECT_FALSE(r.success || r.position_restore_tx_confirmed || r.pulse_stop_tx_confirmed);
 EXPECT_FALSE(r.pulse_stop_error.empty());
}
TEST_F(CpvZeroTransport, ExistingCpvPulseCancellationRetainsModeAndZeros) {
 ctrl=1;mode=5;std::this_thread::sleep_for(20ms);
 auto r=arm->probe_cpv_j4_finite_velocity_pulse_from_hold(geometry,[&]{return cpv_pulse_writes>0;});
 EXPECT_FALSE(r.success);EXPECT_TRUE(r.cancellation_requested && r.pulse_stop_tx_confirmed && r.stationary_confirmed);
 EXPECT_EQ(selectors,0);EXPECT_EQ(cpv_pulse_writes,1);
}

TEST_F(CpvZeroTransport, RetainedZeroRechecksTransientAtFixedEndWithoutRepeatingZero) {
 ctrl=1;mode=5;cpv_first_read_transient=true;std::this_thread::sleep_for(20ms);
 auto r=arm->probe_cpv_j4_smooth010_retain_zero_from_hold(geometry,false);
 ASSERT_TRUE(r.success)<<r.error<<":"<<r.cleanup_error;
 EXPECT_EQ(r.initial_zero_first_feedback_raw,-161);EXPECT_EQ(r.initial_zero_feedback_raw,0);
 EXPECT_TRUE(r.initial_zero_recheck_attempted && r.zero_hold_retained);
 EXPECT_GT(r.initial_zero_query_unix_s-r.initial_zero_first_feedback_unix_s,1.19);
 EXPECT_LT(r.initial_zero_query_unix_s-r.initial_zero_first_feedback_unix_s,1.25);
 EXPECT_EQ(std::count_if(r.events.begin(),r.events.end(),[](const auto&e){return e.phase=="write_j4_zero_velocity";}),1);
}
TEST_F(CpvZeroTransport, RetainedZeroRejectsMissingEndMeasurementDespiteEarlyZero) {
 ctrl=1;mode=5;cpv_only_first_read=true;std::this_thread::sleep_for(20ms);
 auto r=arm->probe_cpv_j4_smooth010_retain_zero_from_hold(geometry,false);
 EXPECT_FALSE(r.success || r.pulse_attempted || r.zero_hold_retained);
 EXPECT_TRUE(r.initial_zero_recheck_attempted && r.position_restore_tx_confirmed);
 EXPECT_NE(r.error.find("end-of-braking"),std::string::npos);
}
TEST_F(CpvZeroTransport, RetainedZeroAllowsFreshMeasured159OnlyWithCompleteBoundedBaseline) {
 ctrl=1;mode=5;cpv_zero_response_raw=159;cpv_initial_j4_velocity_raw=162;std::this_thread::sleep_for(20ms);
 auto r=arm->probe_cpv_j4_smooth010_retain_zero_from_hold(geometry,false);
 ASSERT_TRUE(r.success)<<r.error<<":"<<r.cleanup_error;
 EXPECT_TRUE(r.initial_zero_bounded_baseline_confirmed && r.initial_zero_command_acknowledged && r.stationary_confirmed);
 EXPECT_FALSE(r.initial_zero_feedback_near_zero);EXPECT_EQ(r.initial_zero_feedback_raw,159);
 EXPECT_GT(r.initial_baseline_peak_tcp_m_s,.04);EXPECT_LT(r.initial_baseline_peak_tcp_m_s,.06);
}
TEST_F(CpvZeroTransport, RetainedZeroRejectsActualBaselineSpeedOverOriginalBound) {
 ctrl=1;mode=5;cpv_initial_j4_velocity_raw=250;std::this_thread::sleep_for(20ms);
 auto r=arm->probe_cpv_j4_smooth010_retain_zero_from_hold(geometry,false);
 EXPECT_FALSE(r.success || r.initial_zero_bounded_baseline_confirmed || r.pulse_attempted);
 EXPECT_NE(r.error.find("baseline position holding"),std::string::npos);
}
TEST_F(CpvZeroTransport, RetainedZeroFreshAspDoesNotReplaceInitialCommandAck) {
 ctrl=1;mode=5;cpv_initial_zero_ack=false;std::this_thread::sleep_for(20ms);
 auto r=arm->probe_cpv_j4_smooth010_retain_zero_from_hold(geometry,false);
 EXPECT_FALSE(r.success || r.initial_zero_command_acknowledged || r.pulse_attempted);
 EXPECT_TRUE(r.initial_zero_feedback_received);EXPECT_NE(r.error.find("Initial SP0 command acknowledgement"),std::string::npos);
}

TEST(CpvAckWindow, LateObserverRetainsPredeadlineAckAcrossTimerZeroAck) {
 detail::CpvAckWindow h;const double epoch=1797188034.1481507;
 h.observe(epoch+.9987,827038.2743);h.observe(epoch+1.001,827038.277);
 auto ack=h.before_stop(epoch+.998,epoch+1.,epoch+1.0001);
 ASSERT_TRUE(ack);EXPECT_DOUBLE_EQ(ack->kernel_unix,epoch+.9987);
 EXPECT_DOUBLE_EQ(ack->received_monotonic,827038.2743);
}
TEST(CpvAckWindow, ZeroAckLateAckAndOldReferenceAckCannotSubstitute) {
 detail::CpvAckWindow h;const double t=1797188034.1481507;
 h.observe(t+.987,10.);h.observe(t+1.,10.01);h.observe(t+1.002,10.02);
 EXPECT_FALSE(h.before_stop(t+.998,t+1.,t+1.0001));
 h.observe(t+.9987,10.03);EXPECT_FALSE(h.before_stop(t+.998,t+1.,t+.9985));
}
TEST(CpvAckWindow, HistoryIsBoundedAndRejectsInvalidClock) {
 detail::CpvAckWindow h;h.observe(1.,10.);
 for(int i=0;i<32;++i)h.observe(20.+i,30.+i);
 EXPECT_FALSE(h.before_stop(1.,2.,2.));
 h.observe(NAN,100.);EXPECT_FALSE(h.before_stop(51.,NAN,52.));
}
TEST(CpvSmoothReference, Lead40AdvancesOnlyVelocityAndPreservesFiniteScope) {
 const auto now=detail::cpv_j4_smooth_reference(1.,.26,.02);
 const auto source=detail::cpv_j4_smooth_reference(1.,.25,.02);
 EXPECT_EQ(detail::cpv_j4_smooth_velocity(1.,.26,.25,source[0],.02,true),63);
 EXPECT_LT(now[0],1.01); // Nominal clock was not advanced.
 EXPECT_THROW(detail::cpv_j4_smooth_velocity(1.,.2,.19,1.,.01,true),std::invalid_argument);
 EXPECT_THROW(detail::cpv_j4_smooth_velocity(1.,1.,.99,1.,.02,true),std::invalid_argument);
 EXPECT_THROW(detail::cpv_j4_smooth_velocity(1.,.2,.17,1.,.02,true),std::invalid_argument);
 EXPECT_EQ(detail::cpv_j4_smooth_velocity(1.,.3,.29,0.,.02,true),120);
}
TEST_F(CpvZeroTransport, RetainedZeroLead40NegativePreservesReferenceClockAndTimer) {
 ctrl=1;mode=5;std::this_thread::sleep_for(20ms);
 auto r=arm->probe_cpv_j4_smooth020_lead040_retain_zero_from_hold(geometry,false);
 ASSERT_TRUE(r.success)<<r.error<<":"<<r.cleanup_error;
 ASSERT_GT(r.velocity_writes.size(),80u);
 for(const auto & w:r.velocity_writes) {
  EXPECT_DOUBLE_EQ(w.reference_position,detail::cpv_j4_smooth_reference(r.reference_origin,w.elapsed,-.02)[0]);
  EXPECT_DOUBLE_EQ(w.feedforward_velocity,detail::cpv_j4_smooth_reference(r.reference_origin,w.elapsed+.04,-.02)[1]);
  EXPECT_LE(std::abs(w.encoded_velocity),120);EXPECT_LT(w.write_monotonic,r.pulse_stop_monotonic_s);
 }
 EXPECT_LE(r.pulse_stop_monotonic_s-r.reference_start_monotonic,1.020);
 EXPECT_TRUE(r.zero_hold_retained && r.stationary_confirmed);EXPECT_EQ(cpv_position_writes,0);
}
TEST_F(CpvZeroTransport, RetainedZeroLead40PositiveCompletesOriginalStop) {
 ctrl=1;mode=5;std::this_thread::sleep_for(20ms);
 auto r=arm->probe_cpv_j4_smooth020_lead040_retain_zero_from_hold(geometry,true);
 ASSERT_TRUE(r.success)<<r.error<<":"<<r.cleanup_error;
 EXPECT_TRUE(r.zero_hold_retained && r.stationary_confirmed && r.zero_dwell_complete);
 EXPECT_GT(r.velocity_writes.front().feedforward_velocity,0.);
 EXPECT_EQ(cpv_position_writes,0);for(const auto & w:r.velocity_writes)EXPECT_LE(std::abs(w.encoded_velocity),120);
}
TEST_F(CpvZeroTransport, RetainedZeroLead40CancellationPreservesFailureAndZero) {
 ctrl=1;mode=5;std::this_thread::sleep_for(20ms);const auto start=Clock::now();
 auto r=arm->probe_cpv_j4_smooth020_lead040_retain_zero_from_hold(geometry,false,[&]{return Clock::now()-start>2200ms;});
 EXPECT_FALSE(r.success || r.zero_hold_retained);
 EXPECT_TRUE(r.cancellation_requested && r.pulse_stop_tx_confirmed && r.position_restore_tx_confirmed);
 EXPECT_LE(r.pulse_stop_monotonic_s-r.reference_start_monotonic,1.020);
}

TEST(CpvSmoothReference, FortyMradLead40KeepsNominalClockAndExactCaps) {
 for(double delta:{-.04,.04}) {
  EXPECT_DOUBLE_EQ(detail::cpv_j4_smooth_reference(1.,.6,delta)[0],1.+delta);
  EXPECT_NEAR(std::abs(detail::cpv_j4_smooth_reference(1.,.3,delta)[1]),.125,1e-14);
  const auto source=detail::cpv_j4_smooth_reference(1.,.25,delta);
  EXPECT_EQ(detail::cpv_j4_smooth_velocity(1.,.26,.25,source[0],delta,true),delta>0?125:-125);
  EXPECT_THROW(detail::cpv_j4_smooth_velocity(1.,.26,.25,source[0],delta,false),std::invalid_argument);
 }
 EXPECT_EQ(detail::cpv_j4_smooth_velocity(1.,.3,.29,0.,.04,true),200);
 EXPECT_EQ(detail::cpv_j4_smooth_velocity(1.,.3,.29,2.,-.04,true),-200);
 EXPECT_NO_THROW(detail::cpv_j4_smooth_velocity_frame(200,true,true));
 EXPECT_THROW(detail::cpv_j4_smooth_velocity_frame(201,true,true),std::invalid_argument);
 EXPECT_THROW(detail::cpv_j4_smooth_velocity_frame(121,true),std::invalid_argument);
 EXPECT_THROW(detail::cpv_j4_smooth_velocity_frame(200,false,true),std::invalid_argument);
 EXPECT_THROW(detail::cpv_j4_smooth_reference(1.,.3,.05),std::invalid_argument);
}
TEST_F(CpvZeroTransport, RetainedZeroFortyMradNegativePreservesReferenceAndTimer) {
 // This success scenario reaches the endpoint. A permanently frozen motor
 // instead leaves a nonzero correction until the deadline; its late ACK is
 // correctly rejected, as covered by the missing-ACK failure scenarios.
 ctrl=1;mode=5;cpv_smooth_endpoint_mrad=-40;std::this_thread::sleep_for(20ms);
 auto r=arm->probe_cpv_j4_smooth040_lead040_retain_zero_from_hold(geometry,false);
 ASSERT_TRUE(r.success)<<r.error<<":"<<r.cleanup_error;
 ASSERT_GT(r.velocity_writes.size(),80u);EXPECT_DOUBLE_EQ(r.reference_displacement_rad,-.04);
 for(const auto & w:r.velocity_writes) {
  EXPECT_DOUBLE_EQ(w.reference_position,detail::cpv_j4_smooth_reference(r.reference_origin,w.elapsed,-.04)[0]);
  EXPECT_DOUBLE_EQ(w.feedforward_velocity,detail::cpv_j4_smooth_reference(r.reference_origin,w.elapsed+.04,-.04)[1]);
  EXPECT_LE(std::abs(w.encoded_velocity),200);EXPECT_LT(w.write_monotonic,r.pulse_stop_monotonic_s);
 }
 EXPECT_LE(r.pulse_stop_monotonic_s-r.reference_start_monotonic,1.020);
 EXPECT_TRUE(r.zero_hold_retained && r.stationary_confirmed);EXPECT_EQ(cpv_position_writes,0);
}
TEST_F(CpvZeroTransport, RetainedZeroFortyMradPositiveCompletesOriginalStop) {
 ctrl=1;mode=5;std::this_thread::sleep_for(20ms);
 auto r=arm->probe_cpv_j4_smooth040_lead040_retain_zero_from_hold(geometry,true);
 ASSERT_TRUE(r.success)<<r.error<<":"<<r.cleanup_error;
 EXPECT_DOUBLE_EQ(r.reference_displacement_rad,.04);
 EXPECT_TRUE(r.zero_hold_retained && r.stationary_confirmed && r.zero_dwell_complete);
 EXPECT_GT(r.velocity_writes.front().feedforward_velocity,0.);
 EXPECT_EQ(cpv_position_writes,0);for(const auto & w:r.velocity_writes)EXPECT_LE(std::abs(w.encoded_velocity),200);
}
TEST_F(CpvZeroTransport, RetainedZeroFortyMradCancellationPreservesFailureAndZero) {
 ctrl=1;mode=5;std::this_thread::sleep_for(20ms);const auto start=Clock::now();
 auto r=arm->probe_cpv_j4_smooth040_lead040_retain_zero_from_hold(geometry,false,[&]{return Clock::now()-start>2200ms;});
 EXPECT_FALSE(r.success || r.zero_hold_retained);
 EXPECT_TRUE(r.cancellation_requested && r.pulse_stop_tx_confirmed && r.position_restore_tx_confirmed);
 EXPECT_LE(r.pulse_stop_monotonic_s-r.reference_start_monotonic,1.020);
}

TEST(CpvSmoothReference, Lead60ChangesOnlyFortyMradVelocityAdvance) {
 const auto source=detail::cpv_j4_smooth_reference(1.,.23,.04);
 EXPECT_EQ(detail::cpv_j4_smooth_velocity(1.,.24,.23,source[0],.04,true,true),125);
 EXPECT_LT(detail::cpv_j4_smooth_velocity(1.,.24,.23,source[0],.04,true,false),125);
 EXPECT_THROW(detail::cpv_j4_smooth_velocity(1.,.24,.23,source[0],.02,true,true),std::invalid_argument);
 EXPECT_THROW(detail::cpv_j4_smooth_velocity(1.,.24,.23,source[0],.04,false,true),std::invalid_argument);
 EXPECT_THROW(detail::cpv_j4_smooth_velocity(1.,1.,.99,source[0],.04,true,true),std::invalid_argument);
 EXPECT_EQ(detail::cpv_j4_smooth_velocity(1.,.3,.29,0.,.04,true,true),200);
}
TEST_F(CpvZeroTransport, RetainedZeroFortyMradLead60NegativePreservesReferenceAndTimer) {
 ctrl=1;mode=5;std::this_thread::sleep_for(20ms);
 auto r=arm->probe_cpv_j4_smooth040_lead060_retain_zero_from_hold(geometry,false);
 ASSERT_TRUE(r.success)<<r.error<<":"<<r.cleanup_error;
 ASSERT_GT(r.velocity_writes.size(),80u);EXPECT_DOUBLE_EQ(r.reference_displacement_rad,-.04);
 for(const auto & w:r.velocity_writes) {
  EXPECT_DOUBLE_EQ(w.reference_position,detail::cpv_j4_smooth_reference(r.reference_origin,w.elapsed,-.04)[0]);
  EXPECT_DOUBLE_EQ(w.feedforward_velocity,detail::cpv_j4_smooth_reference(r.reference_origin,w.elapsed+.06,-.04)[1]);
  EXPECT_LE(std::abs(w.encoded_velocity),200);EXPECT_LT(w.write_monotonic,r.pulse_stop_monotonic_s);
 }
 EXPECT_LE(r.pulse_stop_monotonic_s-r.reference_start_monotonic,1.020);
 EXPECT_TRUE(r.zero_hold_retained && r.stationary_confirmed);EXPECT_EQ(cpv_position_writes,0);
}
TEST_F(CpvZeroTransport, RetainedZeroFortyMradLead60PositiveCompletesOriginalStop) {
 ctrl=1;mode=5;std::this_thread::sleep_for(20ms);
 auto r=arm->probe_cpv_j4_smooth040_lead060_retain_zero_from_hold(geometry,true);
 ASSERT_TRUE(r.success)<<r.error<<":"<<r.cleanup_error;
 EXPECT_DOUBLE_EQ(r.reference_displacement_rad,.04);
 EXPECT_TRUE(r.zero_hold_retained && r.stationary_confirmed && r.zero_dwell_complete);
 EXPECT_GT(r.velocity_writes.front().feedforward_velocity,0.);
 EXPECT_EQ(cpv_position_writes,0);for(const auto & w:r.velocity_writes)EXPECT_LE(std::abs(w.encoded_velocity),200);
}
TEST_F(CpvZeroTransport, RetainedZeroFortyMradLead60CancellationPreservesFailureAndZero) {
 ctrl=1;mode=5;std::this_thread::sleep_for(20ms);const auto start=Clock::now();
 auto r=arm->probe_cpv_j4_smooth040_lead060_retain_zero_from_hold(geometry,false,[&]{return Clock::now()-start>2200ms;});
 EXPECT_FALSE(r.success || r.zero_hold_retained);
 EXPECT_TRUE(r.cancellation_requested && r.pulse_stop_tx_confirmed && r.position_restore_tx_confirmed);
 EXPECT_LE(r.pulse_stop_monotonic_s-r.reference_start_monotonic,1.020);
}

TEST(CpvSmoothReference, Lead60P15ChangesOnlyFortyMradVelocityAdvance) {
 EXPECT_THROW(detail::cpv_j4_smooth_velocity(1.,.24,.23,1.,.04,true,false,15.),std::invalid_argument);
 const auto source=detail::cpv_j4_smooth_reference(1.,.23,.04);
 EXPECT_EQ(detail::cpv_j4_smooth_velocity(1.,.24,.23,source[0],.04,true,true,15.),125);
 EXPECT_EQ(detail::cpv_j4_smooth_velocity(1.,.24,.23,source[0]-.002,.04,true,true,15.),155);
 EXPECT_EQ(detail::cpv_j4_smooth_velocity(1.,.24,.23,source[0]-.002,.04,true,true,10.),145);
 EXPECT_THROW(detail::cpv_j4_smooth_velocity(1.,.24,.21,source[0],.04,true,true,15.),std::invalid_argument);
 EXPECT_LT(detail::cpv_j4_smooth_velocity(1.,.24,.23,source[0],.04,true,false),125);
 EXPECT_THROW(detail::cpv_j4_smooth_velocity(1.,.24,.23,source[0],.02,true,true,15.),std::invalid_argument);
 EXPECT_THROW(detail::cpv_j4_smooth_velocity(1.,.24,.23,source[0],.04,false,true,15.),std::invalid_argument);
 EXPECT_THROW(detail::cpv_j4_smooth_velocity(1.,1.,.99,source[0],.04,true,true,15.),std::invalid_argument);
 EXPECT_EQ(detail::cpv_j4_smooth_velocity(1.,.3,.29,0.,.04,true,true,15.),200);
}
TEST_F(CpvZeroTransport, RetainedZeroFortyMradLead60P15NegativePreservesReferenceAndTimer) {
 ctrl=1;mode=5;std::this_thread::sleep_for(20ms);
 auto r=arm->probe_cpv_j4_smooth040_lead060_p15_retain_zero_from_hold(geometry,false);
 ASSERT_TRUE(r.success)<<r.error<<":"<<r.cleanup_error;
 ASSERT_GT(r.velocity_writes.size(),80u);EXPECT_DOUBLE_EQ(r.reference_displacement_rad,-.04);
 for(const auto & w:r.velocity_writes) {
  EXPECT_DOUBLE_EQ(w.reference_position,detail::cpv_j4_smooth_reference(r.reference_origin,w.elapsed,-.04)[0]);
  EXPECT_DOUBLE_EQ(w.feedforward_velocity,detail::cpv_j4_smooth_reference(r.reference_origin,w.elapsed+.06,-.04)[1]);
  EXPECT_DOUBLE_EQ(w.correction_velocity,15.*(w.source_reference_position-w.measured_position));
  EXPECT_LE(std::abs(w.encoded_velocity),200);EXPECT_LT(w.write_monotonic,r.pulse_stop_monotonic_s);
 }
 EXPECT_LE(r.pulse_stop_monotonic_s-r.reference_start_monotonic,1.020);
 EXPECT_TRUE(r.zero_hold_retained && r.stationary_confirmed);EXPECT_EQ(cpv_position_writes,0);
}
TEST_F(CpvZeroTransport, RetainedZeroFortyMradLead60P15PositiveCompletesOriginalStop) {
 ctrl=1;mode=5;std::this_thread::sleep_for(20ms);
 auto r=arm->probe_cpv_j4_smooth040_lead060_p15_retain_zero_from_hold(geometry,true);
 ASSERT_TRUE(r.success)<<r.error<<":"<<r.cleanup_error;
 EXPECT_DOUBLE_EQ(r.reference_displacement_rad,.04);
 EXPECT_TRUE(r.zero_hold_retained && r.stationary_confirmed && r.zero_dwell_complete);
 EXPECT_GT(r.velocity_writes.front().feedforward_velocity,0.);
 EXPECT_EQ(cpv_position_writes,0);for(const auto & w:r.velocity_writes)EXPECT_LE(std::abs(w.encoded_velocity),200);
}
TEST_F(CpvZeroTransport, RetainedZeroFortyMradLead60P15CancellationPreservesFailureAndZero) {
 ctrl=1;mode=5;std::this_thread::sleep_for(20ms);const auto start=Clock::now();
 auto r=arm->probe_cpv_j4_smooth040_lead060_p15_retain_zero_from_hold(geometry,false,[&]{return Clock::now()-start>2200ms;});
 EXPECT_FALSE(r.success || r.zero_hold_retained);
 EXPECT_TRUE(r.cancellation_requested && r.pulse_stop_tx_confirmed && r.position_restore_tx_confirmed);
 EXPECT_LE(r.pulse_stop_monotonic_s-r.reference_start_monotonic,1.020);
}

TEST(CpvSmoothReference, Lead60P20ChangesOnlyFortyMradVelocityAdvance) {
 EXPECT_THROW(detail::cpv_j4_smooth_velocity(1.,.24,.23,1.,.04,true,false,20.),std::invalid_argument);
 EXPECT_THROW(detail::cpv_j4_smooth_velocity(1.,.24,.23,1.,.04,true,true,17.),std::invalid_argument);
 const auto source=detail::cpv_j4_smooth_reference(1.,.23,.04);
 EXPECT_EQ(detail::cpv_j4_smooth_velocity(1.,.24,.23,source[0],.04,true,true,20.),125);
 EXPECT_EQ(detail::cpv_j4_smooth_velocity(1.,.24,.23,source[0]-.002,.04,true,true,20.),165);
 EXPECT_EQ(detail::cpv_j4_smooth_velocity(1.,.24,.23,source[0]-.002,.04,true,true,10.),145);
 EXPECT_THROW(detail::cpv_j4_smooth_velocity(1.,.24,.21,source[0],.04,true,true,20.),std::invalid_argument);
 EXPECT_LT(detail::cpv_j4_smooth_velocity(1.,.24,.23,source[0],.04,true,false),125);
 EXPECT_THROW(detail::cpv_j4_smooth_velocity(1.,.24,.23,source[0],.02,true,true,20.),std::invalid_argument);
 EXPECT_THROW(detail::cpv_j4_smooth_velocity(1.,.24,.23,source[0],.04,false,true,20.),std::invalid_argument);
 EXPECT_THROW(detail::cpv_j4_smooth_velocity(1.,1.,.99,source[0],.04,true,true,20.),std::invalid_argument);
 EXPECT_EQ(detail::cpv_j4_smooth_velocity(1.,.3,.29,0.,.04,true,true,20.),200);
}
TEST_F(CpvZeroTransport, RetainedZeroFortyMradLead60P20NegativePreservesReferenceAndTimer) {
 ctrl=1;mode=5;std::this_thread::sleep_for(20ms);
 auto r=arm->probe_cpv_j4_smooth040_lead060_p20_retain_zero_from_hold(geometry,false);
 ASSERT_TRUE(r.success)<<r.error<<":"<<r.cleanup_error;
 ASSERT_GT(r.velocity_writes.size(),80u);EXPECT_DOUBLE_EQ(r.reference_displacement_rad,-.04);
 for(const auto & w:r.velocity_writes) {
  EXPECT_DOUBLE_EQ(w.reference_position,detail::cpv_j4_smooth_reference(r.reference_origin,w.elapsed,-.04)[0]);
  EXPECT_DOUBLE_EQ(w.feedforward_velocity,detail::cpv_j4_smooth_reference(r.reference_origin,w.elapsed+.06,-.04)[1]);
  EXPECT_DOUBLE_EQ(w.correction_velocity,20.*(w.source_reference_position-w.measured_position));
  EXPECT_LE(std::abs(w.encoded_velocity),200);EXPECT_LT(w.write_monotonic,r.pulse_stop_monotonic_s);
 }
 EXPECT_LE(r.pulse_stop_monotonic_s-r.reference_start_monotonic,1.020);
 EXPECT_TRUE(r.zero_hold_retained && r.stationary_confirmed);EXPECT_EQ(cpv_position_writes,0);
}
TEST_F(CpvZeroTransport, RetainedZeroFortyMradLead60P20PositiveCompletesOriginalStop) {
 ctrl=1;mode=5;std::this_thread::sleep_for(20ms);
 auto r=arm->probe_cpv_j4_smooth040_lead060_p20_retain_zero_from_hold(geometry,true);
 ASSERT_TRUE(r.success)<<r.error<<":"<<r.cleanup_error;
 EXPECT_DOUBLE_EQ(r.reference_displacement_rad,.04);
 EXPECT_TRUE(r.zero_hold_retained && r.stationary_confirmed && r.zero_dwell_complete);
 EXPECT_GT(r.velocity_writes.front().feedforward_velocity,0.);
 EXPECT_EQ(cpv_position_writes,0);for(const auto & w:r.velocity_writes)EXPECT_LE(std::abs(w.encoded_velocity),200);
}
TEST_F(CpvZeroTransport, RetainedZeroFortyMradLead60P20CancellationPreservesFailureAndZero) {
 ctrl=1;mode=5;std::this_thread::sleep_for(20ms);const auto start=Clock::now();
 auto r=arm->probe_cpv_j4_smooth040_lead060_p20_retain_zero_from_hold(geometry,false,[&]{return Clock::now()-start>2200ms;});
 EXPECT_FALSE(r.success || r.zero_hold_retained);
 EXPECT_TRUE(r.cancellation_requested && r.pulse_stop_tx_confirmed && r.position_restore_tx_confirmed);
 EXPECT_LE(r.pulse_stop_monotonic_s-r.reference_start_monotonic,1.020);
}

TEST_F(CpvZeroTransport, RetainedZeroP20AckAbortPreservesFailureWithoutPositionHandoff) {
 ctrl=1;mode=5;cpv_pulse_ack=false;std::this_thread::sleep_for(20ms);
 auto r=arm->probe_cpv_j4_smooth040_lead060_p20_retain_zero_from_hold(geometry,true);
 EXPECT_FALSE(r.success || r.smooth_reference_complete || r.final_reference_acknowledged || r.pulse_observation_complete);
 EXPECT_TRUE(r.reference_ack_failed && r.ack_abort_retention_attempted && r.ack_abort_zero_retained && r.zero_hold_retained);
 EXPECT_TRUE(r.pulse_stop_tx_confirmed && r.ack_abort_post_zero_ack_observed && r.pulse_stop_feedback_received && r.zero_dwell_complete && r.stationary_confirmed)<<r.error<<":"<<r.cleanup_error<<":"<<r.ack_abort_retention_error;
 EXPECT_FALSE(r.pulse_stop_command_acknowledged); // unsequenced AC not uniquely attributed
 EXPECT_EQ(r.failure_phase,"smooth_velocity_reference");EXPECT_NE(r.error.find("ACK missing"),std::string::npos);
 EXPECT_EQ(cpv_position_writes,0);EXPECT_EQ(cpv_pulse_writes,1);EXPECT_EQ(cpv_zero_writes,2);
 EXPECT_EQ(r.retained_zero_motor_reference,q);EXPECT_GE(r.zero_hold_retained_unix_s-r.zero_dwell_begin_unix_s,5.);
 for(auto n:r.zero_dwell_counts)EXPECT_GE(n,450u);
}
TEST_F(CpvZeroTransport, RetainedZeroP20AckAbortMissingZeroResponseUsesOriginalRecovery) {
 ctrl=1;mode=5;cpv_pulse_ack=false;std::this_thread::sleep_for(20ms);
 auto r=arm->probe_cpv_j4_smooth040_lead060_p20_retain_zero_from_hold(geometry,false,[&]{if(cpv_pulse_writes>0)cpv_readback=false;return false;});
 EXPECT_FALSE(r.success || r.ack_abort_zero_retained || r.zero_hold_retained);
 EXPECT_TRUE(r.ack_abort_retention_attempted && r.position_restore_tx_confirmed && r.stationary_confirmed);
 EXPECT_FALSE(r.ack_abort_retention_error.empty());EXPECT_EQ(cpv_position_writes,12);
}
TEST_F(CpvZeroTransport, RetainedZeroP20AckAbortMissingPostZeroAckUsesOriginalRecovery) {
 ctrl=1;mode=5;cpv_pulse_ack=false;cpv_postzero_ack=false;std::this_thread::sleep_for(20ms);
 auto r=arm->probe_cpv_j4_smooth040_lead060_p20_retain_zero_from_hold(geometry,false);
 EXPECT_FALSE(r.success || r.ack_abort_zero_retained || r.zero_hold_retained || r.ack_abort_post_zero_ack_observed);
 EXPECT_TRUE(r.ack_abort_retention_attempted && r.position_restore_tx_confirmed && r.stationary_confirmed);
 EXPECT_EQ(cpv_position_writes,12);
}
TEST_F(CpvZeroTransport, RetainedZeroP20AckAbortDoesNotWaiveFinalStrictStop) {
 ctrl=1;mode=5;cpv_pulse_ack=false;std::this_thread::sleep_for(20ms);
 auto r=arm->probe_cpv_j4_smooth040_lead060_p20_retain_zero_from_hold(geometry,false,[&]{if(cpv_pulse_writes>0)recovery_velocity_raw=30;return false;});
 EXPECT_FALSE(r.success || r.stationary_confirmed);
 EXPECT_TRUE(r.ack_abort_zero_retained && r.zero_hold_retained && r.zero_dwell_complete);
 EXPECT_EQ(cpv_position_writes,0);EXPECT_NE(r.cleanup_error.find("strict raw stop"),std::string::npos);
}
TEST_F(CpvZeroTransport, RetainedZeroP20AckAbortCancellationCannotCompleteRecoveryProof) {
 ctrl=1;mode=5;cpv_pulse_ack=false;std::this_thread::sleep_for(20ms);const auto start=Clock::now();
 auto r=arm->probe_cpv_j4_smooth040_lead060_p20_retain_zero_from_hold(geometry,false,[&]{return Clock::now()-start>2200ms;});
 EXPECT_FALSE(r.success || r.ack_abort_zero_retained || r.zero_hold_retained || r.zero_dwell_complete);
 EXPECT_TRUE(r.ack_abort_retention_attempted && r.cancellation_requested && r.position_restore_tx_confirmed);
 EXPECT_NE(r.error.find("ACK missing"),std::string::npos);EXPECT_EQ(cpv_position_writes,12);
}
TEST_F(CpvZeroTransport, RetainedZeroP20AckAbortKeepsOriginalMotionEnvelope) {
 ctrl=1;mode=5;cpv_pulse_ack=false;std::this_thread::sleep_for(20ms);
 auto r=arm->probe_cpv_j4_smooth040_lead060_p20_retain_zero_from_hold(geometry,false,[&]{if(cpv_pulse_stop_time>0.)cpv_postzero_j4_velocity_raw=510;return false;});
 EXPECT_FALSE(r.success || r.ack_abort_zero_retained || r.zero_hold_retained);
 EXPECT_TRUE(r.ack_abort_retention_attempted && r.position_restore_tx_confirmed);
 EXPECT_FALSE(r.ack_abort_retention_error.empty());EXPECT_EQ(cpv_position_writes,12);
}

TEST(CpvSmoothReference, FF115OnlyScalesVelocityOnExplicitP20FortyMrad) {
 for(double delta:{-.04,.04})for(double t:{0.,.1,.24,.4,.599,.8}) {
  const double source=t-.005;const auto q=detail::cpv_j4_smooth_reference(1.3,source,delta);
  const double ff=detail::cpv_j4_smooth_reference(1.3,t+.06,delta)[1];
  EXPECT_EQ(detail::cpv_j4_smooth_velocity(1.3,t,source,q[0],delta,true,true,20.,true),int32_t(std::llround(1150.*ff)));
  EXPECT_EQ(detail::cpv_j4_smooth_velocity(1.3,t,source,q[0],delta,true,true,20.),int32_t(std::llround(1000.*ff)));
 }
 EXPECT_THROW(detail::cpv_j4_smooth_velocity(1.3,.2,.195,1.3,.04,true,true,15.,true),std::invalid_argument);
 EXPECT_THROW(detail::cpv_j4_smooth_velocity(1.3,.2,.195,1.3,.02,true,false,20.,true),std::invalid_argument);
 EXPECT_EQ(detail::cpv_j4_smooth_velocity(1.3,.2,.195,1.,.04,true,true,20.,true),200);
 EXPECT_EQ(detail::cpv_j4_smooth_velocity(1.3,.2,.195,1.6,-.04,true,true,20.,true),-200);
}
TEST_F(CpvZeroTransport, RetainedZeroFortyMradLead60P20FF115NegativePreservesReferenceAndTimer) {
 ctrl=1;mode=5;std::this_thread::sleep_for(20ms);
 auto r=arm->probe_cpv_j4_smooth040_lead060_p20_ff115_retain_zero_from_hold(geometry,false);
 if(!r.success) {
  std::cerr<<std::setprecision(17)<<" final_reference_diagnostic start="<<r.reference_start_monotonic<<" zero="<<r.pulse_stop_monotonic_s;
  for(size_t i=r.velocity_writes.size()>5?r.velocity_writes.size()-5:0;i<r.velocity_writes.size();++i) {
   const auto & w=r.velocity_writes[i];std::cerr<<" [write="<<w.write_monotonic<<",elapsed="<<w.elapsed<<",ack="<<w.acknowledged<<",rx="<<w.acknowledgement_received_monotonic<<"]";
  }
  {std::lock_guard<std::mutex> lock(frames_mutex);std::cerr<<" fixture_ack_sends=";for(size_t i=cpv_ack_send_times.size()>12?cpv_ack_send_times.size()-12:0;i<cpv_ack_send_times.size();++i)std::cerr<<" ["<<cpv_ack_send_times[i][0]<<","<<cpv_ack_send_times[i][1]<<"]";}
  std::cerr<<std::endl;
 }
 ASSERT_TRUE(r.success)<<r.error<<":"<<r.cleanup_error;
 EXPECT_TRUE(r.smooth_reference_complete && r.zero_hold_retained && r.stationary_confirmed);
 EXPECT_LE(r.pulse_stop_monotonic_s-r.reference_start_monotonic,1.020);EXPECT_EQ(cpv_position_writes,0);
 for(const auto & w:r.velocity_writes) {
  EXPECT_DOUBLE_EQ(w.reference_position,detail::cpv_j4_smooth_reference(r.reference_origin,w.elapsed,-.04)[0]);
  EXPECT_NEAR(w.feedforward_velocity,1.15*detail::cpv_j4_smooth_reference(r.reference_origin,w.elapsed+.06,-.04)[1],1e-14);
  EXPECT_LE(std::abs(w.encoded_velocity),200);
 }
}
TEST_F(CpvZeroTransport, RetainedZeroFortyMradLead60P20FF115PositiveCompletesOriginalStop) {
 ctrl=1;mode=5;std::this_thread::sleep_for(20ms);
 auto r=arm->probe_cpv_j4_smooth040_lead060_p20_ff115_retain_zero_from_hold(geometry,true);
 {
  std::cerr<<std::setprecision(17)<<" final_reference_diagnostic start="<<r.reference_start_monotonic<<" zero="<<r.pulse_stop_monotonic_s;
  for(size_t i=r.velocity_writes.size()>5?r.velocity_writes.size()-5:0;i<r.velocity_writes.size();++i) {
   const auto & w=r.velocity_writes[i];std::cerr<<" [write="<<w.write_monotonic<<",elapsed="<<w.elapsed<<",ack="<<w.acknowledged<<",rx="<<w.acknowledgement_received_monotonic<<"]";
  }
  {std::lock_guard<std::mutex> lock(frames_mutex);std::cerr<<" fixture_ack_sends=";for(size_t i=cpv_ack_send_times.size()>12?cpv_ack_send_times.size()-12:0;i<cpv_ack_send_times.size();++i)std::cerr<<" ["<<cpv_ack_send_times[i][0]<<","<<cpv_ack_send_times[i][1]<<"]";}
  std::cerr<<std::endl;
 }
 ASSERT_TRUE(r.success)<<r.error<<":"<<r.cleanup_error;
 EXPECT_DOUBLE_EQ(r.reference_displacement_rad,.04);EXPECT_GT(r.velocity_writes.front().feedforward_velocity,0.);
 EXPECT_TRUE(r.zero_hold_retained && r.stationary_confirmed && r.zero_dwell_complete);EXPECT_EQ(cpv_position_writes,0);
}
TEST_F(CpvZeroTransport, RetainedZeroFortyMradLead60P20FF115CancellationPreservesFailure) {
 ctrl=1;mode=5;std::this_thread::sleep_for(20ms);const auto start=Clock::now();
 auto r=arm->probe_cpv_j4_smooth040_lead060_p20_ff115_retain_zero_from_hold(geometry,false,[&]{return Clock::now()-start>2200ms;});
 EXPECT_FALSE(r.success || r.zero_hold_retained);EXPECT_TRUE(r.cancellation_requested && r.pulse_stop_tx_confirmed && r.position_restore_tx_confirmed);
}
TEST_F(CpvZeroTransport, RetainedZeroFortyMradLead60P20FF115MissingAckKeepsFailureAndZero) {
 ctrl=1;mode=5;cpv_pulse_ack=false;std::this_thread::sleep_for(20ms);
 auto r=arm->probe_cpv_j4_smooth040_lead060_p20_ff115_retain_zero_from_hold(geometry,true);
 EXPECT_FALSE(r.success || r.smooth_reference_complete || r.final_reference_acknowledged);
 EXPECT_TRUE(r.reference_ack_failed && r.ack_abort_zero_retained && r.zero_hold_retained && r.stationary_confirmed)<<r.error<<":"<<r.cleanup_error<<":"<<r.ack_abort_retention_error;
 EXPECT_EQ(cpv_position_writes,0);EXPECT_EQ(cpv_pulse_writes,1);EXPECT_EQ(cpv_zero_writes,2);
}

TEST(CpvSmoothReference, SixtyRequiresExactFF115P20AndKeepsClockAndFrameCaps) {
 for(double delta:{-.06,.06}) {
  EXPECT_DOUBLE_EQ(detail::cpv_j4_smooth_reference(1.,0.,delta)[0],1.);
  EXPECT_DOUBLE_EQ(detail::cpv_j4_smooth_reference(1.,.6,delta)[0],1.+delta);
  EXPECT_NEAR(std::abs(detail::cpv_j4_smooth_reference(1.,.3,delta)[1]),.1875,1e-14);
  const auto src=detail::cpv_j4_smooth_reference(1.,.235,delta);
  EXPECT_EQ(detail::cpv_j4_smooth_velocity(1.,.24,.235,src[0],delta,true,true,20.,true),delta>0?216:-216);
  EXPECT_THROW(detail::cpv_j4_smooth_velocity(1.,.24,.235,src[0],delta,true,true,20.,false),std::invalid_argument);
  EXPECT_THROW(detail::cpv_j4_smooth_velocity(1.,.24,.235,src[0],delta,true,true,15.,true),std::invalid_argument);
  EXPECT_THROW(detail::cpv_j4_smooth_velocity(1.,.24,.235,src[0],delta,true,false,20.,true),std::invalid_argument);
 }
 EXPECT_EQ(detail::cpv_j4_smooth_velocity(1.,.24,.235,0.,.06,true,true,20.,true),300);
 EXPECT_NO_THROW(detail::cpv_j4_smooth_velocity_frame(-300,true,true,true));
 EXPECT_THROW(detail::cpv_j4_smooth_velocity_frame(301,true,true,true),std::invalid_argument);
 EXPECT_THROW(detail::cpv_j4_smooth_velocity_frame(201,true,true,false),std::invalid_argument);
 EXPECT_THROW(detail::cpv_j4_smooth_velocity_frame(0,true,false,true),std::invalid_argument);
}
TEST_F(CpvZeroTransport, RetainedZeroSixtyNegativePreservesReferenceAndTimer) {
 ctrl=1;mode=5;std::this_thread::sleep_for(20ms);
 auto r=arm->probe_cpv_j4_smooth060_lead060_p20_ff115_retain_zero_from_hold(geometry,false);
 ASSERT_TRUE(r.success)<<r.error<<r.cleanup_error;EXPECT_DOUBLE_EQ(r.reference_displacement_rad,-.06);
 EXPECT_TRUE(r.smooth_reference_complete && r.zero_hold_retained && r.stationary_confirmed);EXPECT_EQ(cpv_position_writes,0);
 EXPECT_LE(r.pulse_stop_monotonic_s-r.reference_start_monotonic,1.020);
 for(const auto & w:r.velocity_writes){EXPECT_DOUBLE_EQ(w.correction_filter_time_s,0.);EXPECT_DOUBLE_EQ(w.filtered_correction_velocity,w.correction_velocity);EXPECT_DOUBLE_EQ(w.reference_position,detail::cpv_j4_smooth_reference(r.reference_origin,w.elapsed,-.06)[0]);EXPECT_LE(std::abs(w.encoded_velocity),300);}
}
TEST_F(CpvZeroTransport, RetainedZeroSixtyPositivePreservesReferenceAndStop) {
 ctrl=1;mode=5;std::this_thread::sleep_for(20ms);
 const auto r=arm->probe_cpv_j4_smooth060_lead060_p20_ff115_retain_zero_from_hold(geometry,true);
 EXPECT_TRUE(r.success)<<r.error<<r.cleanup_error;EXPECT_DOUBLE_EQ(r.reference_displacement_rad,.06);
 EXPECT_TRUE(r.zero_dwell_complete && r.zero_hold_retained && r.stationary_confirmed);EXPECT_EQ(cpv_position_writes,0);
}
TEST_F(CpvZeroTransport, RetainedZeroSixtyCancellationZerosAndPreservesFailure) {
 ctrl=1;mode=5;std::this_thread::sleep_for(20ms);const auto start=Clock::now();
 const auto r=arm->probe_cpv_j4_smooth060_lead060_p20_ff115_retain_zero_from_hold(geometry,false,[&]{return Clock::now()-start>2200ms;});
 EXPECT_FALSE(r.success);EXPECT_TRUE(r.cancellation_requested && r.pulse_stop_tx_confirmed && r.position_restore_tx_confirmed);
}
TEST_F(CpvZeroTransport, RetainedZeroSixtyMissingAckKeepsOriginalFailureAndZero) {
 ctrl=1;mode=5;cpv_pulse_ack=false;std::this_thread::sleep_for(20ms);
 const auto r=arm->probe_cpv_j4_smooth060_lead060_p20_ff115_retain_zero_from_hold(geometry,true);
 EXPECT_FALSE(r.success || r.smooth_reference_complete || r.final_reference_acknowledged);
 EXPECT_TRUE(r.reference_ack_failed && r.ack_abort_zero_retained && r.zero_hold_retained && r.stationary_confirmed)<<r.error<<r.cleanup_error;
 EXPECT_EQ(cpv_position_writes,0);EXPECT_EQ(cpv_pulse_writes,1);
}

TEST(CpvCorrectionFilter, UsesActualClockConvexDecayAndFreshState) {
 detail::CpvCorrectionFilter20 f;const double t=839123.125;
 EXPECT_DOUBLE_EQ(f.advance(.1,t),.1);
 const double dt=(t+.01)-t;
 EXPECT_NEAR(f.advance(-.1,t+.01),-.1+.2*std::exp(-dt/.02),1e-14);
 const double last=f.advance(-.1,t+.02);EXPECT_GT(last,-.1);EXPECT_LT(last,.1);
 detail::CpvCorrectionFilter20 fresh;EXPECT_DOUBLE_EQ(fresh.advance(-.2,t+.02),-.2);
}
TEST(CpvCorrectionFilter, RejectsBadInputClockAndGaps) {
 for(double v:{NAN,INFINITY}){detail::CpvCorrectionFilter20 f;EXPECT_THROW(f.advance(v,839123.),std::invalid_argument);}
 for(double dt:{0.,-.001,.020002}){detail::CpvCorrectionFilter20 f;f.advance(0.,839123.);EXPECT_THROW(f.advance(.1,839123.+dt),std::invalid_argument);}
 detail::CpvCorrectionFilter20 f;EXPECT_THROW(f.advance(.1,NAN),std::invalid_argument);
}
static void check_filter20_history(const CpvVelocityPulseResult & r) {
 ASSERT_GE(r.velocity_writes.size(),80u);double filtered=0.,previous=0.;bool first=true;
 for(const auto & w:r.velocity_writes){
  const double correction=20.*(w.source_reference_position-w.measured_position);
  if(first){filtered=correction;first=false;}else filtered+=(1.-std::exp(-(w.write_monotonic-previous)/.020))*(correction-filtered);
  previous=w.write_monotonic;
  EXPECT_NEAR(w.correction_velocity,correction,1e-14);EXPECT_NEAR(w.filtered_correction_velocity,filtered,1e-14);EXPECT_DOUBLE_EQ(w.correction_filter_time_s,.020);
  EXPECT_EQ(w.encoded_velocity,int32_t(std::llround(1000.*std::clamp(w.feedforward_velocity+filtered,-.30,.30))));
  EXPECT_DOUBLE_EQ(w.reference_position,detail::cpv_j4_smooth_reference(r.reference_origin,w.elapsed,r.reference_displacement_rad)[0]);
  EXPECT_TRUE(w.tx_confirmed && w.acknowledged);
 }
 EXPECT_LE(r.pulse_stop_monotonic_s-r.reference_start_monotonic,1.020);
}
TEST_F(CpvZeroTransport, CorrectionFilter20PositivePreservesStopAndReplaysActualWrites) {
 ctrl=1;mode=5;std::this_thread::sleep_for(20ms);
 const auto r=arm->probe_cpv_j4_smooth060_correction_filter20_from_hold(geometry,true);
 ASSERT_TRUE(r.success)<<r.error<<r.cleanup_error;check_filter20_history(r);
 EXPECT_TRUE(r.zero_dwell_complete && r.zero_hold_retained && r.stationary_confirmed);EXPECT_EQ(cpv_position_writes,0);
}
TEST_F(CpvZeroTransport, CorrectionFilter20NegativePreservesStopAndReplaysActualWrites) {
 ctrl=1;mode=5;std::this_thread::sleep_for(20ms);
 const auto r=arm->probe_cpv_j4_smooth060_correction_filter20_from_hold(geometry,false);
 ASSERT_TRUE(r.success)<<r.error<<r.cleanup_error;check_filter20_history(r);
 EXPECT_TRUE(r.zero_dwell_complete && r.zero_hold_retained && r.stationary_confirmed);EXPECT_EQ(cpv_position_writes,0);
}
TEST_F(CpvZeroTransport, CorrectionFilter20MissingAckKeepsFailureAndTimedZero) {
 ctrl=1;mode=5;cpv_pulse_ack=false;std::this_thread::sleep_for(20ms);
 const auto r=arm->probe_cpv_j4_smooth060_correction_filter20_from_hold(geometry,true);
 EXPECT_FALSE(r.success || r.smooth_reference_complete || r.final_reference_acknowledged);
 EXPECT_TRUE(r.reference_ack_failed && r.ack_abort_zero_retained && r.zero_hold_retained && r.stationary_confirmed)<<r.error<<r.cleanup_error;
 EXPECT_EQ(cpv_position_writes,0);EXPECT_EQ(cpv_pulse_writes,1);
}
TEST_F(CpvZeroTransport, CorrectionFilter20CancellationStillZerosAndRestores) {
 ctrl=1;mode=5;std::this_thread::sleep_for(20ms);const auto start=Clock::now();
 const auto r=arm->probe_cpv_j4_smooth060_correction_filter20_from_hold(geometry,false,[&]{return Clock::now()-start>2200ms;});
 EXPECT_FALSE(r.success);EXPECT_TRUE(r.cancellation_requested && r.pulse_stop_tx_confirmed && r.position_restore_tx_confirmed);
}

TEST_F(CpvZeroTransport, RecoveryThreeZeroAxesFullObservationAndStrictStop) {
 ctrl=1;mode=5;std::this_thread::sleep_for(20ms);
 const auto r=arm->probe_cpv_j1_j4_j6_zero_from_hold(geometry);
 ASSERT_TRUE(r.success)<<r.error<<r.cleanup_error;
 const std::array<bool,6> expected{{true,false,false,true,false,true}};
 EXPECT_EQ(r.attempted,expected);EXPECT_EQ(r.transmitted,expected);EXPECT_EQ(r.acknowledged,expected);EXPECT_EQ(r.response_received,expected);
 EXPECT_TRUE(r.zero_retained && r.observation_complete && r.stationary_confirmed);
 EXPECT_EQ(aux_zero_writes,2);EXPECT_EQ(cpv_zero_writes,1);EXPECT_EQ(cpv_position_writes,0);EXPECT_EQ(cpv_pulse_writes,0);
 EXPECT_GE(*std::min_element(r.fixed_window_counts.begin(),r.fixed_window_counts.end()),450u);
}
TEST_F(CpvZeroTransport, RecoveryThreeZeroAxesMissingJ4AckPreservesKnownPrefix) {
 ctrl=1;mode=5;cpv_initial_zero_ack=false;std::this_thread::sleep_for(20ms);
 const auto r=arm->probe_cpv_j1_j4_j6_zero_from_hold(geometry);
 EXPECT_FALSE(r.success || r.zero_retained);EXPECT_TRUE(r.transmitted[0] && r.transmitted[3]);EXPECT_FALSE(r.attempted[5]);
 EXPECT_EQ(aux_zero_writes,1);EXPECT_EQ(cpv_zero_writes,1);EXPECT_EQ(cpv_position_writes,0);
}
TEST_F(CpvZeroTransport, RecoveryThreeZeroAxesCancelAfterJ4NeverWritesJ6OrPO) {
 ctrl=1;mode=5;std::this_thread::sleep_for(20ms);
 const auto r=arm->probe_cpv_j1_j4_j6_zero_from_hold(geometry,[&]{return cpv_zero_writes.load()>0;});
 EXPECT_FALSE(r.success);EXPECT_TRUE(r.cancellation_requested && r.transmitted[0] && r.transmitted[3]);EXPECT_FALSE(r.attempted[5]);
 EXPECT_EQ(aux_zero_writes,1);EXPECT_EQ(cpv_zero_writes,1);EXPECT_EQ(cpv_position_writes,0);
}
TEST_F(CpvZeroTransport, RecoveryThreeZeroAxesRejectsWrongModeBeforeWrites) {
 ctrl=1;mode=6;std::this_thread::sleep_for(20ms);
 const auto r=arm->probe_cpv_j1_j4_j6_zero_from_hold(geometry);
 EXPECT_FALSE(r.success || r.zero_attempted);EXPECT_EQ(aux_zero_writes,0);EXPECT_EQ(cpv_zero_writes,0);
}

} // namespace
} // namespace piper_x_driver
