// Isolated virtual CAN only; simulated gain ACK/readback is not hardware evidence.
#include <gtest/gtest.h>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <sys/socket.h>
#include <unistd.h>
#include "piper_x_driver/socketcan_arm.hpp"

namespace piper_x_driver {
struct SocketCanArmTestPeer {
  static void echo_fixture(SocketCanArm & a) {
    if (!std::getenv("PIPER_TEST_VCAN") || a.channel()!="testcan0" || ::if_nametoindex("can1"))
      throw std::runtime_error("Private vCAN fixture required");
    std::lock_guard<std::mutex> lock(a.rx_mu_);a.tx_confirmation_supported_=true;
  }
};
namespace {
using Clock=std::chrono::steady_clock;
using namespace std::chrono_literals;
class CpvParameterTransport : public ::testing::Test {
protected:
 int fd{-1};std::atomic<bool> stop{false},ack{true},readback{true},feedback{true},driver_feedback{true};
 std::atomic<int> gain{8000},kp{80},pp{500},vv{400},ac{1000},dc{1000},writes{0},targets{0},modes{0},reads{0};
 std::atomic<bool> ignore_write{false},foreign_on_query{false},wrong_gain_response{false};
 std::atomic<int> alternating_j4_fine_mdeg{0},j4_velocity_millirad{0},alternating_j4_motor_millirad{0};
 std::thread firmware;std::unique_ptr<SocketCanArm> arm;
 std::shared_ptr<const detail::JointHoldGeometry> geometry;
 void send(uint32_t id,std::array<uint8_t,8> data,uint8_t len=8) {
   can_frame f{};f.can_id=id;f.can_dlc=len;std::copy(data.begin(),data.end(),f.data);
   if(::send(fd,&f,sizeof(f),MSG_DONTWAIT)!=sizeof(f)) stop=true;
 }
 void SetUp() override {
   if(!std::getenv("PIPER_TEST_VCAN")) GTEST_SKIP()<<"Private vCAN required";
   const auto * parent=std::getenv("PIPER_TEST_PARENT_NETNS");ASSERT_NE(parent,nullptr);
   ASSERT_NE(std::filesystem::read_symlink("/proc/self/ns/net").string(),std::string(parent));
   auto * names=::if_nameindex();ASSERT_NE(names,nullptr);
   for(auto * n=names;n->if_index;++n) EXPECT_TRUE(std::string(n->if_name)=="lo" || std::string(n->if_name)=="testcan0");
   ::if_freenameindex(names);ASSERT_EQ(::if_nametoindex("can1"),0u);
   fd=::socket(PF_CAN,SOCK_RAW|SOCK_CLOEXEC,CAN_RAW);ASSERT_GE(fd,0);
   sockaddr_can addr{};addr.can_family=AF_CAN;addr.can_ifindex=::if_nametoindex("testcan0");ASSERT_NE(addr.can_ifindex,0);
   ASSERT_EQ(::bind(fd,reinterpret_cast<sockaddr *>(&addr),sizeof(addr)),0);
   const Vec6 q{{.1,.5,-.5,.2,.2,.2}};const auto fine=encode_joint_ctrl(q);
   firmware=std::thread([this,fine,q] {
     auto next=Clock::now();unsigned ticks=0;
     while(!stop) {
       can_frame f{};
       while(::recv(fd,&f,sizeof(f),MSG_DONTWAIT)==sizeof(f)) {
         if(f.can_id==0x4af && f.can_dlc==1 && f.data[0]==1) {
           std::array<uint8_t,88> fw{};std::memcpy(fw.data(),"H-V1.2-1",8);std::memcpy(fw.data()+60,"S-V1.9-1",8);
           for(size_t i=0;i<88;i+=8) {std::array<uint8_t,8> chunk{};std::copy_n(fw.begin()+i,8,chunk.begin());send(0x4af,chunk);}
         }
         if(f.can_id==0x151) ++modes;
         if(f.can_id==0x184 && f.can_dlc==7 && f.data[0]=='r' && ((f.data[1]=='k' && (f.data[2]=='i' || f.data[2]=='p')) || (f.data[1]=='p' && f.data[2]=='p') || ((f.data[1]=='v' && f.data[2]=='v') || ((f.data[1]=='a' || f.data[1]=='d') && f.data[2]=='c')))) {
           ++reads;
           if(foreign_on_query) send(0x185,{{'w','p','o',0,0,0,0,0}},7);
           if(readback || writes==0) { const int g=f.data[1]=='a' ? int(ac) : f.data[1]=='d' ? int(dc) : f.data[1]=='v' ? int(vv) : f.data[1]=='p' ? int(pp) : f.data[2]=='i' ? int(gain) : int(kp);const uint8_t family=wrong_gain_response ? 'k' : f.data[1];const uint8_t kind=wrong_gain_response ? (f.data[2]=='i' || f.data[1]=='p' ? 'p' : 'i') : f.data[2];send(0x184,{{'a',family,kind,uint8_t(g>>24),uint8_t(g>>16),uint8_t(g>>8),uint8_t(g),0}},7); }
         }
         if(f.can_id>=0x181 && f.can_id<=0x186 && f.can_dlc==7 && f.data[0]=='w') {
           if(f.data[1]=='p' && f.data[2]=='o') ++targets;
           if(((f.data[1]=='k' && (f.data[2]=='i' || f.data[2]=='p')) || (f.data[1]=='p' && f.data[2]=='p') || ((f.data[1]=='v' && f.data[2]=='v') || ((f.data[1]=='a' || f.data[1]=='d') && f.data[2]=='c')))) {
             ++writes;if(!ignore_write)(f.data[1]=='a' ? ac : f.data[1]=='d' ? dc : f.data[1]=='v' ? vv : f.data[1]=='p' ? pp : f.data[2]=='i' ? gain : kp)=int32_t((uint32_t(f.data[3])<<24)|(uint32_t(f.data[4])<<16)|(uint32_t(f.data[5])<<8)|f.data[6]);
             if(ack)send(f.can_id,{{0xAC,0,0,0,0,0,0,0}},1);
           }
         }
       }
       if(feedback && Clock::now()>=next) {
         auto fine_now=fine;++ticks;
         if(alternating_j4_fine_mdeg && (ticks%2)) {
           auto q_now=q;q_now[3]+=double(alternating_j4_fine_mdeg)*3.141592653589793/180000.;
           fine_now=encode_joint_ctrl(q_now);
         }
         for(size_t i=0;i<3;++i)send(0x2a5+i,fine_now[i].data);
         send(0x2a1,{{1,0,5,2,0,0,0,0}});send(0x2a8,{{0,0,0,0,0,0,64,0}});
         for(size_t i=0;i<6;++i) {const auto v=uint32_t(int32_t(std::llround(q[i]*1000.)+(i==3 && ticks%2 ? int(alternating_j4_motor_millirad) : 0)));
           const auto velocity=uint16_t(int16_t(i==3 ? int(j4_velocity_millirad) : 0));
           send(0x251+i,{{uint8_t(velocity>>8),uint8_t(velocity),0,0,uint8_t(v>>24),uint8_t(v>>16),uint8_t(v>>8),uint8_t(v)}});
           if(driver_feedback)send(0x261+i,{{0,0,0,0,0,64,0,0}});}
         next=Clock::now()+5ms;
       }
       std::this_thread::sleep_for(200us);
     }
   });
   arm=std::make_unique<SocketCanArm>("testcan0",SocketCanArm::Access::Control,false,true);
   SocketCanArmTestPeer::echo_fixture(*arm);
   geometry=std::make_shared<const detail::JointHoldGeometry>(load_arm_chain_model(),Vec3{{0,0,.15}});
 }
 void TearDown() override {if(arm)arm->close();stop=true;if(firmware.joinable())firmware.join();if(fd>=0)::close(fd);}
 CpvKiTransactionResult tune(double expected=80.,double next=60.) {return arm->tune_cpv_ki_held(4,expected,next,geometry);}
 void no_motion() {EXPECT_EQ(targets,0);EXPECT_EQ(modes,0);}
};
TEST_F(CpvParameterTransport, Pp625RecoveryBoundsDoNotRelaxOrdinaryMaintenance) {
 pp=625;kp=195;gain=1500;j4_velocity_millirad=580;alternating_j4_motor_millirad=3;
 std::this_thread::sleep_for(30ms);
 auto old=arm->tune_cpv_gain_held(4,"pp",6.25,5.,geometry);
 EXPECT_FALSE(old.success);EXPECT_FALSE(old.write_attempted);EXPECT_EQ(writes,0);
 auto r=arm->restore_cpv_j4_pp625_held(geometry);
 EXPECT_TRUE(r.success)<<r.error;EXPECT_TRUE(r.pp_restoration);
 EXPECT_EQ(r.context_kp_raw,195);EXPECT_EQ(r.context_ki_raw,1500);
 EXPECT_EQ(pp,500);EXPECT_EQ(kp,195);EXPECT_EQ(gain,1500);EXPECT_EQ(writes,1);no_motion();
}
TEST_F(CpvParameterTransport, Pp625RecoveryRejectsWrongContextAndMotionEnvelope) {
 pp=625;kp=156;gain=1500;j4_velocity_millirad=580;
 std::this_thread::sleep_for(30ms);
 auto wrong=arm->restore_cpv_j4_pp625_held(geometry);EXPECT_FALSE(wrong.write_attempted);
 kp=195;gain=2000;auto ki=arm->restore_cpv_j4_pp625_held(geometry);EXPECT_FALSE(ki.write_attempted);
 gain=1500;j4_velocity_millirad=701;std::this_thread::sleep_for(30ms);
 auto speed=arm->restore_cpv_j4_pp625_held(geometry);EXPECT_FALSE(speed.write_attempted);
 j4_velocity_millirad=100;alternating_j4_motor_millirad=4;std::this_thread::sleep_for(30ms);
 auto span=arm->restore_cpv_j4_pp625_held(geometry);EXPECT_FALSE(span.write_attempted);
 EXPECT_EQ(writes,0);no_motion();
}
TEST_F(CpvParameterTransport, Pp625RecoveryMissingAckNeverRetriesAndPreservesReadback) {
 pp=625;kp=195;gain=1500;ack=false;j4_velocity_millirad=580;
 std::this_thread::sleep_for(30ms);
 auto r=arm->restore_cpv_j4_pp625_held(geometry);
 EXPECT_FALSE(r.success);EXPECT_TRUE(r.write_attempted);EXPECT_TRUE(r.tx_confirmed);
 EXPECT_FALSE(r.acknowledged);EXPECT_TRUE(r.readback_confirmed);EXPECT_TRUE(r.post_hold_confirmed);
 EXPECT_EQ(pp,500);EXPECT_EQ(writes,1);no_motion();
}
TEST_F(CpvParameterTransport, Pp625RecoveryRejectsForeignCommandOrWrongInitialPp) {
 pp=500;kp=195;gain=1500;
 auto r=arm->restore_cpv_j4_pp625_held(geometry);EXPECT_FALSE(r.write_attempted);
 pp=625;foreign_on_query=true;r=arm->restore_cpv_j4_pp625_held(geometry);
 EXPECT_FALSE(r.write_attempted);EXPECT_EQ(writes,0);no_motion();
}
TEST_F(CpvParameterTransport, Kp195RecoveryAfterPpRestoreUsesExactContextAndNoMotion) {
 pp=500;kp=195;gain=1500;j4_velocity_millirad=580;alternating_j4_motor_millirad=3;
 std::this_thread::sleep_for(30ms);
 auto r=arm->restore_cpv_j4_kp195_held(geometry);
 EXPECT_TRUE(r.success)<<r.error;EXPECT_TRUE(r.kp_restoration);EXPECT_FALSE(r.pp_restoration);
 EXPECT_EQ(r.context_pp_raw,500);EXPECT_EQ(r.context_ki_raw,1500);
 EXPECT_EQ(kp,156);EXPECT_EQ(pp,500);EXPECT_EQ(gain,1500);EXPECT_EQ(writes,1);no_motion();
}
TEST_F(CpvParameterTransport, Kp195RecoveryRejectsWrongContextAndNeverRetriesMissingAck) {
 pp=625;kp=195;gain=1500;
 auto r=arm->restore_cpv_j4_kp195_held(geometry);EXPECT_FALSE(r.write_attempted);
 pp=500;gain=1125;r=arm->restore_cpv_j4_kp195_held(geometry);EXPECT_FALSE(r.write_attempted);
 gain=1500;ack=false;r=arm->restore_cpv_j4_kp195_held(geometry);
 EXPECT_FALSE(r.success);EXPECT_TRUE(r.readback_confirmed);EXPECT_TRUE(r.post_hold_confirmed);
 EXPECT_EQ(kp,156);EXPECT_EQ(writes,1);no_motion();
}
TEST_F(CpvParameterTransport, Kp156ReductionUsesExactKi20ContextWithoutTargetOrModeWrites) {
 pp=500;kp=156;gain=2000;j4_velocity_millirad=540;alternating_j4_motor_millirad=3;
 std::this_thread::sleep_for(30ms);
 auto ordinary=arm->tune_cpv_gain_held(4,"kp",1.56,1.25,geometry);
 EXPECT_FALSE(ordinary.write_attempted);
 auto r=arm->reduce_cpv_j4_kp156_held(geometry);
 EXPECT_TRUE(r.success)<<r.error;EXPECT_TRUE(r.kp_restoration);EXPECT_FALSE(r.pp_restoration);
 EXPECT_EQ(r.context_pp_raw,500);EXPECT_EQ(r.context_ki_raw,2000);
 EXPECT_EQ(r.before_raw,156);EXPECT_EQ(r.after_raw,125);
 EXPECT_EQ(kp,125);EXPECT_EQ(pp,500);EXPECT_EQ(gain,2000);EXPECT_EQ(writes,1);no_motion();
}
TEST_F(CpvParameterTransport, Kp156ReductionRejectsOtherGainsAndExcessiveHoldingMotion) {
 pp=500;kp=156;gain=1500;
 auto r=arm->reduce_cpv_j4_kp156_held(geometry);EXPECT_FALSE(r.write_attempted);
 gain=2000;pp=625;r=arm->reduce_cpv_j4_kp156_held(geometry);EXPECT_FALSE(r.write_attempted);
 pp=500;kp=195;r=arm->reduce_cpv_j4_kp156_held(geometry);EXPECT_FALSE(r.write_attempted);
 kp=156;j4_velocity_millirad=701;std::this_thread::sleep_for(30ms);
 r=arm->reduce_cpv_j4_kp156_held(geometry);EXPECT_FALSE(r.write_attempted);
 j4_velocity_millirad=100;alternating_j4_motor_millirad=4;std::this_thread::sleep_for(30ms);
 r=arm->reduce_cpv_j4_kp156_held(geometry);EXPECT_FALSE(r.write_attempted);
 EXPECT_EQ(writes,0);no_motion();
}
TEST_F(CpvParameterTransport, Kp156ReductionMissingAckNeverRetriesAndKeepsReadback) {
 pp=500;kp=156;gain=2000;ack=false;j4_velocity_millirad=540;
 std::this_thread::sleep_for(30ms);auto r=arm->reduce_cpv_j4_kp156_held(geometry);
 EXPECT_FALSE(r.success);EXPECT_TRUE(r.write_attempted && r.tx_confirmed && r.readback_confirmed && r.post_hold_confirmed);
 EXPECT_FALSE(r.acknowledged);EXPECT_EQ(kp,125);EXPECT_EQ(writes,1);no_motion();
}
TEST_F(CpvParameterTransport, Kp156ReductionRejectsForeignControlAndNeverRepeatsUnknownWrite) {
 pp=500;kp=156;gain=2000;foreign_on_query=true;
 auto r=arm->reduce_cpv_j4_kp156_held(geometry);EXPECT_FALSE(r.write_attempted);EXPECT_EQ(writes,0);no_motion();
}
TEST(CpvParameterBounds, AccelerationUnitsBoundsAndSeparateInterface) {
 for(const auto * key:{"ac","dc"}) {
  EXPECT_NO_THROW(validate_cpv_profile_acceleration_change(key,4,10.,2.5));
  EXPECT_NO_THROW(validate_cpv_profile_acceleration_change(key,4,2.5,10.));
  EXPECT_THROW(validate_cpv_profile_acceleration_change(key,4,10.,2.49),std::invalid_argument);
  EXPECT_THROW(validate_cpv_profile_acceleration_change(key,4,10.,10.01),std::invalid_argument);
  EXPECT_THROW(validate_cpv_profile_acceleration_change(key,4,10.,2.501),std::invalid_argument);
  EXPECT_THROW(validate_cpv_profile_acceleration_change(key,4,NAN,2.5),std::invalid_argument);
  EXPECT_THROW(validate_cpv_profile_acceleration_change(key,0,10.,2.5),std::invalid_argument);
  EXPECT_THROW(validate_cpv_gain_change(key,4,10.,2.5),std::invalid_argument);
 }
 for(const auto * key:{"po","sp","pp","kp","ki","vv"})
  EXPECT_THROW(validate_cpv_profile_acceleration_change(key,4,10.,2.5),std::invalid_argument);
}
TEST_F(CpvParameterTransport, AccelerationSingleWriteRestoreAndSeparateDeceleration) {
 auto r=arm->set_cpv_profile_acceleration_held(4,"ac",10.,2.5,geometry);
 ASSERT_TRUE(r.success)<<r.error;EXPECT_EQ(r.before_raw,1000);EXPECT_EQ(r.after_raw,250);
 EXPECT_EQ(writes,1);EXPECT_EQ(dc,1000);EXPECT_EQ(pp,500);EXPECT_EQ(kp,80);EXPECT_EQ(gain,8000);EXPECT_EQ(vv,400);no_motion();
 r=arm->set_cpv_profile_acceleration_held(4,"ac",2.5,10.,geometry);
 ASSERT_TRUE(r.success)<<r.error;EXPECT_EQ(writes,2);EXPECT_EQ(ac,1000);no_motion();
 r=arm->set_cpv_profile_acceleration_held(4,"dc",10.,2.5,geometry);
 ASSERT_TRUE(r.success)<<r.error;EXPECT_EQ(writes,3);EXPECT_EQ(dc,250);EXPECT_EQ(ac,1000);no_motion();
}
TEST_F(CpvParameterTransport, AccelerationMissingAckReadsActualWithoutRetry) {
 ack=false;auto r=arm->set_cpv_profile_acceleration_held(4,"ac",10.,2.5,geometry);
 EXPECT_FALSE(r.success);EXPECT_TRUE(r.write_attempted && r.tx_confirmed && r.readback_confirmed && r.post_hold_confirmed);
 EXPECT_FALSE(r.acknowledged);EXPECT_EQ(writes,1);EXPECT_EQ(r.after_raw,250);no_motion();
}
TEST_F(CpvParameterTransport, AccelerationWrongReplyCannotAuthorizeWrite) {
 wrong_gain_response=true;auto r=arm->set_cpv_profile_acceleration_held(4,"ac",10.,2.5,geometry);
 EXPECT_FALSE(r.success);EXPECT_FALSE(r.write_attempted);EXPECT_EQ(writes,0);no_motion();
}
TEST_F(CpvParameterTransport, AccelerationStaleFeedbackCannotAuthorizeWrite) {
 feedback=false;std::this_thread::sleep_for(40ms);
 auto r=arm->set_cpv_profile_acceleration_held(4,"dc",10.,2.5,geometry);
 EXPECT_FALSE(r.success);EXPECT_FALSE(r.write_attempted);EXPECT_EQ(writes,0);no_motion();
}
TEST_F(CpvParameterTransport, AccelerationForeignCommandCannotAuthorizeWrite) {
 foreign_on_query=true;auto r=arm->set_cpv_profile_acceleration_held(4,"ac",10.,2.5,geometry);
 EXPECT_FALSE(r.success);EXPECT_FALSE(r.write_attempted);EXPECT_EQ(writes,0);
}
TEST(CpvParameterBounds, RejectsInvalidAndAllowsBoundedRestoration) {
 EXPECT_NO_THROW(validate_cpv_ki_change(4,80,60));
 EXPECT_NO_THROW(validate_cpv_ki_change(4,20.,15.));
 EXPECT_NO_THROW(validate_cpv_ki_change(4,15.,20.));
 EXPECT_NO_THROW(validate_cpv_ki_change(4,15.,11.25));
 EXPECT_NO_THROW(validate_cpv_ki_change(4,11.25,15.));
 EXPECT_THROW(validate_cpv_ki_change(4,15.,11.24),std::invalid_argument);
 EXPECT_THROW(validate_cpv_ki_change(3,15.,11.25),std::invalid_argument);
 EXPECT_THROW(validate_cpv_ki_change(4,20.,14.99),std::invalid_argument);
 EXPECT_THROW(validate_cpv_ki_change(4,25.32,15.),std::invalid_argument);
 EXPECT_NO_THROW(validate_cpv_ki_change(4,60,80));
 EXPECT_THROW(validate_cpv_ki_change(4,80,40),std::invalid_argument);
 EXPECT_THROW(validate_cpv_ki_change(0,80,60),std::invalid_argument);
 EXPECT_THROW(validate_cpv_ki_change(4,80,60.001),std::invalid_argument);
 EXPECT_THROW(validate_cpv_ki_change(4,80,NAN),std::invalid_argument);
}
TEST(CpvParameterBounds, KpRangeUnitsStepAndParameterWhitelist) {
 EXPECT_NO_THROW(validate_cpv_velocity_gain_change("kp",4,.8,1.));
 EXPECT_NO_THROW(validate_cpv_velocity_gain_change("kp",4,1.,.8));
 EXPECT_THROW(validate_cpv_velocity_gain_change("kp",4,.8,1.1),std::invalid_argument);
 EXPECT_THROW(validate_cpv_velocity_gain_change("kp",4,.8,.801),std::invalid_argument);
 EXPECT_THROW(validate_cpv_velocity_gain_change("kp",4,.19,.2),std::invalid_argument);
 EXPECT_THROW(validate_cpv_velocity_gain_change("kp",4,2.,2.01),std::invalid_argument);
 EXPECT_THROW(validate_cpv_velocity_gain_change("vv",4,.4,.5),std::invalid_argument);
 EXPECT_THROW(validate_cpv_velocity_gain_change("pp",4,5.,6.),std::invalid_argument);
}
TEST_F(CpvParameterTransport, KpSingleWriteRestoreDoesNotAlterKi) {
 auto r=arm->tune_cpv_velocity_gain_held(4,"kp",.8,1.,geometry);
 ASSERT_TRUE(r.success)<<r.error;EXPECT_EQ(r.before_raw,80);EXPECT_EQ(r.after_raw,100);
 EXPECT_EQ(writes,1);EXPECT_EQ(gain,8000);no_motion();
 r=arm->tune_cpv_velocity_gain_held(4,"kp",1.,.8,geometry);
 ASSERT_TRUE(r.success)<<r.error;EXPECT_EQ(writes,2);EXPECT_EQ(kp,80);no_motion();
}
TEST_F(CpvParameterTransport, KpMissingAckReadsActualWithoutRetry) {
 ack=false;auto r=arm->tune_cpv_velocity_gain_held(4,"kp",.8,1.,geometry);
 EXPECT_FALSE(r.success);EXPECT_TRUE(r.write_attempted && r.tx_confirmed && r.readback_confirmed);
 EXPECT_FALSE(r.acknowledged);EXPECT_EQ(writes,1);EXPECT_EQ(r.after_raw,100);no_motion();
}
TEST_F(CpvParameterTransport, WrongGainReplyCannotAuthorizeKpWrite) {
 wrong_gain_response=true;auto r=arm->tune_cpv_velocity_gain_held(4,"kp",.8,1.,geometry);
 EXPECT_FALSE(r.success);EXPECT_FALSE(r.write_attempted);EXPECT_EQ(writes,0);no_motion();
}
TEST_F(CpvParameterTransport, WrongGainReplyCannotAuthorizeKiWrite) {
 wrong_gain_response=true;auto r=tune();
 EXPECT_FALSE(r.success);EXPECT_FALSE(r.write_attempted);EXPECT_EQ(writes,0);no_motion();
}
TEST(CpvParameterBounds, PositionGainHasSeparateBoundedInterface) {
 EXPECT_NO_THROW(validate_cpv_gain_change("pp",4,5.,3.75));
 EXPECT_NO_THROW(validate_cpv_gain_change("pp",4,3.75,5.));
 EXPECT_NO_THROW(validate_cpv_gain_change("pp",4,5.,6.25));
 EXPECT_NO_THROW(validate_cpv_gain_change("pp",4,6.25,5.));
 EXPECT_THROW(validate_cpv_velocity_gain_change("pp",4,5.,3.75),std::invalid_argument);
 EXPECT_THROW(validate_cpv_gain_change("pp",4,5.,3.74),std::invalid_argument);
 EXPECT_THROW(validate_cpv_gain_change("pp",4,2.,1.99),std::invalid_argument);
 EXPECT_NO_THROW(validate_cpv_gain_change("pp",4,6.25,8.33));
 EXPECT_NO_THROW(validate_cpv_gain_change("pp",4,8.33,6.25));
 EXPECT_THROW(validate_cpv_gain_change("pp",4,6.25,8.34),std::invalid_argument);
 EXPECT_THROW(validate_cpv_gain_change("pp",4,5.,8.33),std::invalid_argument);
 EXPECT_THROW(validate_cpv_gain_change("pp",5,6.25,8.33),std::invalid_argument);
 EXPECT_THROW(validate_cpv_gain_change("pp",4,3.75,6.25),std::invalid_argument);
 EXPECT_THROW(validate_cpv_gain_change("po",4,5.,3.75),std::invalid_argument);
 EXPECT_THROW(validate_cpv_gain_change("sp",4,.05,.04),std::invalid_argument);
}
TEST_F(CpvParameterTransport, PositionGainSingleWriteRestoreDoesNotAlterVelocityGains) {
 auto r=arm->tune_cpv_gain_held(4,"pp",5.,3.75,geometry);
 ASSERT_TRUE(r.success)<<r.error;EXPECT_EQ(r.before_raw,500);EXPECT_EQ(r.after_raw,375);
 EXPECT_EQ(writes,1);EXPECT_EQ(kp,80);EXPECT_EQ(gain,8000);no_motion();
 r=arm->tune_cpv_gain_held(4,"pp",3.75,5.,geometry);
 ASSERT_TRUE(r.success)<<r.error;EXPECT_EQ(writes,2);EXPECT_EQ(pp,500);no_motion();
}
TEST_F(CpvParameterTransport, PositionGainMissingAckReadsActualWithoutRetry) {
 ack=false;auto r=arm->tune_cpv_gain_held(4,"pp",5.,3.75,geometry);
 EXPECT_FALSE(r.success);EXPECT_TRUE(r.write_attempted && r.tx_confirmed && r.readback_confirmed);
 EXPECT_FALSE(r.acknowledged);EXPECT_EQ(writes,1);EXPECT_EQ(r.after_raw,375);no_motion();
}
TEST_F(CpvParameterTransport, PositionGainBoundedIncreaseAndRestore) {
 auto r=arm->tune_cpv_gain_held(4,"pp",5.,6.25,geometry);
 ASSERT_TRUE(r.success)<<r.error;EXPECT_EQ(r.before_raw,500);EXPECT_EQ(r.after_raw,625);
 EXPECT_EQ(writes,1);EXPECT_EQ(kp,80);EXPECT_EQ(gain,8000);EXPECT_EQ(vv,400);no_motion();
 r=arm->tune_cpv_gain_held(4,"pp",6.25,5.,geometry);
 ASSERT_TRUE(r.success)<<r.error;EXPECT_EQ(writes,2);EXPECT_EQ(pp,500);no_motion();
}
TEST_F(CpvParameterTransport, J4PositionGain833StepAndReciprocalRestoreOnly) {
 pp=625;
 auto r=arm->tune_cpv_gain_held(4,"pp",6.25,8.33,geometry);
 ASSERT_TRUE(r.success)<<r.error;EXPECT_EQ(r.before_raw,625);EXPECT_EQ(r.after_raw,833);
 EXPECT_EQ(writes,1);EXPECT_EQ(kp,80);EXPECT_EQ(gain,8000);EXPECT_EQ(ac,1000);EXPECT_EQ(dc,1000);no_motion();
 r=arm->tune_cpv_gain_held(4,"pp",8.33,6.25,geometry);
 ASSERT_TRUE(r.success)<<r.error;EXPECT_EQ(writes,2);EXPECT_EQ(pp,625);no_motion();
 r=arm->tune_cpv_gain_held(4,"pp",6.25,5.,geometry);
 ASSERT_TRUE(r.success)<<r.error;EXPECT_EQ(writes,3);EXPECT_EQ(pp,500);no_motion();
}
TEST_F(CpvParameterTransport, VelocityGainReplyCannotAuthorizePositionGainWrite) {
 wrong_gain_response=true;auto r=arm->tune_cpv_gain_held(4,"pp",5.,3.75,geometry);
 EXPECT_FALSE(r.success);EXPECT_FALSE(r.write_attempted);EXPECT_EQ(writes,0);no_motion();
}
TEST_F(CpvParameterTransport, VelocityOnlyInterfaceRejectsPositionGainBeforeQuery) {
 auto r=arm->tune_cpv_velocity_gain_held(4,"pp",5.,3.75,geometry);
 EXPECT_FALSE(r.success);EXPECT_FALSE(r.write_attempted);EXPECT_EQ(writes,0);EXPECT_EQ(reads,0);no_motion();
}
TEST(CpvParameterBounds, ProfileVelocityRangeAndUnitsAreSeparateFromGains) {
 EXPECT_NO_THROW(validate_cpv_profile_velocity_change(4,.4,.15));
 EXPECT_NO_THROW(validate_cpv_profile_velocity_change(4,.15,.4));
 EXPECT_THROW(validate_cpv_profile_velocity_change(4,.4,.401),std::invalid_argument);
 EXPECT_THROW(validate_cpv_profile_velocity_change(4,.4,.049),std::invalid_argument);
 EXPECT_THROW(validate_cpv_profile_velocity_change(4,.4,.1501),std::invalid_argument);
 EXPECT_THROW(validate_cpv_profile_velocity_change(0,.4,.15),std::invalid_argument);
 EXPECT_THROW(validate_cpv_profile_velocity_change(4,NAN,.15),std::invalid_argument);
 EXPECT_THROW(validate_cpv_gain_change("vv",4,.4,.15),std::invalid_argument);
}
TEST_F(CpvParameterTransport, ProfileVelocitySingleWriteRestoreUsesMilliUnits) {
 auto r=arm->set_cpv_profile_velocity_held(4,.4,.15,geometry);
 ASSERT_TRUE(r.success)<<r.error;EXPECT_EQ(r.before_raw,400);EXPECT_EQ(r.after_raw,150);
 EXPECT_EQ(writes,1);EXPECT_EQ(pp,500);EXPECT_EQ(kp,80);EXPECT_EQ(gain,8000);no_motion();
 r=arm->set_cpv_profile_velocity_held(4,.15,.4,geometry);
 ASSERT_TRUE(r.success)<<r.error;EXPECT_EQ(writes,2);EXPECT_EQ(vv,400);no_motion();
}
TEST_F(CpvParameterTransport, ProfileVelocityMissingAckPreservesFailureWithoutRetry) {
 ack=false;auto r=arm->set_cpv_profile_velocity_held(4,.4,.15,geometry);
 EXPECT_FALSE(r.success);EXPECT_TRUE(r.write_attempted && r.tx_confirmed && r.readback_confirmed && r.post_hold_confirmed);
 EXPECT_FALSE(r.acknowledged);EXPECT_EQ(writes,1);EXPECT_EQ(r.after_raw,150);no_motion();
}
TEST_F(CpvParameterTransport, OtherParameterReplyCannotAuthorizeProfileVelocityWrite) {
 wrong_gain_response=true;auto r=arm->set_cpv_profile_velocity_held(4,.4,.15,geometry);
 EXPECT_FALSE(r.success);EXPECT_FALSE(r.write_attempted);EXPECT_EQ(writes,0);no_motion();
}
TEST_F(CpvParameterTransport, ProfileVelocityWrongExpectedValueNeverWrites) {
 auto r=arm->set_cpv_profile_velocity_held(4,.3,.15,geometry);
 EXPECT_FALSE(r.success);EXPECT_FALSE(r.write_attempted);EXPECT_EQ(writes,0);no_motion();
}
TEST_F(CpvParameterTransport, ProfileVelocityForeignCommandPreventsWrite) {
 foreign_on_query=true;auto r=arm->set_cpv_profile_velocity_held(4,.4,.15,geometry);
 EXPECT_FALSE(r.success);EXPECT_FALSE(r.write_attempted);EXPECT_EQ(writes,0);no_motion();
}
TEST_F(CpvParameterTransport, GainInterfaceRejectsProfileVelocityBeforeQuery) {
 auto r=arm->tune_cpv_gain_held(4,"vv",.4,.15,geometry);
 EXPECT_FALSE(r.success);EXPECT_FALSE(r.write_attempted);EXPECT_EQ(reads,0);EXPECT_EQ(writes,0);no_motion();
}
TEST_F(CpvParameterTransport, ConfirmedSingleWriteAndExplicitRestore) {
 auto r=tune();ASSERT_TRUE(r.success)<<r.error;EXPECT_TRUE(r.tx_confirmed && r.acknowledged && r.readback_confirmed && r.post_hold_confirmed);
 EXPECT_EQ(r.before_raw,8000);EXPECT_EQ(r.after_raw,6000);EXPECT_EQ(writes,1);no_motion();
 r=tune(60,80);ASSERT_TRUE(r.success)<<r.error;EXPECT_EQ(writes,2);EXPECT_EQ(gain,8000);no_motion();
}
TEST_F(CpvParameterTransport, WrongExpectedValueNeverWrites) {
 auto r=tune(60,45);EXPECT_FALSE(r.success);EXPECT_FALSE(r.write_attempted);EXPECT_EQ(writes,0);no_motion();
}
TEST_F(CpvParameterTransport, MissingAckReadsActualWithoutRetry) {
 ack=false;auto r=tune();EXPECT_FALSE(r.success);EXPECT_TRUE(r.write_attempted && r.tx_confirmed && r.readback_confirmed);EXPECT_FALSE(r.acknowledged);EXPECT_EQ(writes,1);EXPECT_EQ(r.after_raw,6000);no_motion();
}
TEST_F(CpvParameterTransport, StaleAckCannotConfirmNewWrite) {
 ack=false;send(0x184,{{0xAC,0,0,0,0,0,0,0}},1);std::this_thread::sleep_for(20ms);
 auto r=tune();EXPECT_FALSE(r.success);EXPECT_FALSE(r.acknowledged);EXPECT_TRUE(r.readback_confirmed);EXPECT_EQ(writes,1);no_motion();
}
TEST_F(CpvParameterTransport, AckWithoutFreshReadbackStaysUncertain) {
 readback=false;auto r=tune();EXPECT_FALSE(r.success);EXPECT_TRUE(r.write_attempted && r.acknowledged);EXPECT_FALSE(r.readback_confirmed);EXPECT_EQ(r.after_raw,-1);EXPECT_EQ(writes,1);no_motion();
}
TEST_F(CpvParameterTransport, WrongReadbackStaysFailedWithoutRetry) {
 ignore_write=true;auto r=tune();EXPECT_FALSE(r.success);EXPECT_TRUE(r.write_attempted && r.acknowledged);EXPECT_FALSE(r.readback_confirmed);EXPECT_EQ(r.after_raw,8000);EXPECT_EQ(writes,1);no_motion();
}
TEST_F(CpvParameterTransport, ForeignCommandPreventsWrite) {
 foreign_on_query=true;auto r=tune();EXPECT_FALSE(r.success);EXPECT_FALSE(r.write_attempted);EXPECT_EQ(writes,0);no_motion();
}
TEST_F(CpvParameterTransport, StaleFeedbackPreventsWrite) {
 feedback=false;std::this_thread::sleep_for(50ms);auto r=tune();EXPECT_FALSE(r.success);EXPECT_FALSE(r.write_attempted);EXPECT_EQ(writes,0);no_motion();
 EXPECT_EQ(r.phase,"await_initial_driver_feedback");ASSERT_TRUE(r.initial_feedback);ASSERT_TRUE(r.last_feedback);
 EXPECT_GT(r.last_feedback->motor_age[0],.025);EXPECT_GT(r.last_feedback->motor_stamp[0],0.);
}
TEST_F(CpvParameterTransport, ColdDriverFramesWaitBeforeFixedObservation) {
 driver_feedback=false;std::this_thread::sleep_for(220ms);
 std::thread refresh([this]{std::this_thread::sleep_for(80ms);driver_feedback=true;});
 auto r=tune();refresh.join();ASSERT_TRUE(r.success)<<r.error;
 EXPECT_GE(r.initial_wait_s,.06);EXPECT_LT(r.initial_wait_s,.5);
 EXPECT_GT(r.initial_feedback->age[5],.2);EXPECT_LT(r.last_feedback->age[5],.2);
 EXPECT_EQ(writes,1);no_motion();
}
TEST_F(CpvParameterTransport, PermanentlyStaleDriverFramesNeverWrite) {
 driver_feedback=false;std::this_thread::sleep_for(220ms);auto r=tune();
 EXPECT_FALSE(r.success);EXPECT_FALSE(r.write_attempted);EXPECT_EQ(writes,0);
 EXPECT_EQ(r.phase,"await_initial_driver_feedback");EXPECT_GE(r.initial_wait_s,.5);no_motion();
}
TEST_F(CpvParameterTransport, NativeReservationExcludesSecondWriter) {
 EXPECT_THROW(SocketCanArm("testcan0",SocketCanArm::Access::Control,false,true),std::runtime_error);
 EXPECT_EQ(writes,0);no_motion();
}

TEST_F(CpvParameterTransport, LowerKiSingleWriteAndRestoreRetainsOtherParameters) {
 gain=2000;
 auto r=tune(20.,15.);
 ASSERT_TRUE(r.success)<<r.error;
 EXPECT_EQ(r.before_raw,2000);EXPECT_EQ(r.after_raw,1500);EXPECT_EQ(writes,1);
 EXPECT_EQ(kp,80);EXPECT_EQ(pp,500);EXPECT_EQ(vv,400);no_motion();
 r=tune(15.,20.);
 ASSERT_TRUE(r.success)<<r.error;EXPECT_EQ(r.after_raw,2000);EXPECT_EQ(writes,2);no_motion();
}

TEST_F(CpvParameterTransport, J4LowerIntegralUsesOneExactWriteAndBoundedRestoration) {
 gain=1500;
 auto r=tune(15.,11.25);
 ASSERT_TRUE(r.success)<<r.error;
 EXPECT_EQ(r.before_raw,1500);EXPECT_EQ(r.after_raw,1125);EXPECT_EQ(writes,1);no_motion();
 r=tune(11.25,15.);
 ASSERT_TRUE(r.success)<<r.error;
 EXPECT_EQ(r.before_raw,1125);EXPECT_EQ(r.after_raw,1500);EXPECT_EQ(writes,2);no_motion();
}

TEST_F(CpvParameterTransport, J4Integral844SingleWriteAndRestorationPreserveContext) {
 gain=1125;
 auto r=tune(11.25,8.44);
 ASSERT_TRUE(r.success)<<r.error;
 EXPECT_EQ(r.before_raw,1125);EXPECT_EQ(r.after_raw,844);EXPECT_EQ(writes,1);
 EXPECT_EQ(kp,80);EXPECT_EQ(pp,500);EXPECT_EQ(vv,400);no_motion();
 r=tune(8.44,11.25);
 ASSERT_TRUE(r.success)<<r.error;
 EXPECT_EQ(r.before_raw,844);EXPECT_EQ(r.after_raw,1125);EXPECT_EQ(writes,2);no_motion();
 EXPECT_THROW(validate_cpv_ki_change(3,11.25,8.44),std::invalid_argument);
 EXPECT_THROW(validate_cpv_ki_change(4,11.25,8.43),std::invalid_argument);
 EXPECT_THROW(validate_cpv_ki_change(4,15.,8.44),std::invalid_argument);
}

} // namespace
} // namespace piper_x_driver

namespace piper_x_driver { namespace {
TEST_F(CpvParameterTransport, LowKiRecoveryUsesFullFineSpanAndDoesNotRelaxNormalMaintenance) {
 gain=1125;kp=156;alternating_j4_fine_mdeg=120;
 auto normal=arm->tune_cpv_ki_held(4,11.25,15.,geometry);
 EXPECT_FALSE(normal.write_attempted);EXPECT_FALSE(normal.low_ki_restoration);EXPECT_EQ(writes,0);
 auto r=arm->restore_cpv_j4_low_ki_held(geometry);
 ASSERT_TRUE(r.success)<<r.error;EXPECT_TRUE(r.low_ki_restoration);
 EXPECT_EQ(r.context_pp_raw,500);EXPECT_EQ(r.context_kp_raw,156);
 EXPECT_EQ(r.before_raw,1125);EXPECT_EQ(r.after_raw,1500);EXPECT_EQ(writes,1);no_motion();
}
TEST_F(CpvParameterTransport, LowKiRecoveryRejectsWrongContextBeforeWrite) {
 gain=1125;kp=195;
 auto r=arm->restore_cpv_j4_low_ki_held(geometry);
 EXPECT_FALSE(r.success);EXPECT_FALSE(r.write_attempted);EXPECT_EQ(r.context_kp_raw,195);EXPECT_EQ(writes,0);no_motion();
}
TEST_F(CpvParameterTransport, LowKiRecoveryRejectsFineSpanAndNoSecondWriteOnMissingAck) {
 gain=1125;kp=156;alternating_j4_fine_mdeg=200;
 auto r=arm->restore_cpv_j4_low_ki_held(geometry);
 EXPECT_FALSE(r.write_attempted);EXPECT_EQ(writes,0);
 alternating_j4_fine_mdeg=0;ack=false;std::this_thread::sleep_for(20ms);
 r=arm->restore_cpv_j4_low_ki_held(geometry);
 EXPECT_FALSE(r.success);EXPECT_TRUE(r.write_attempted && r.tx_confirmed && r.readback_confirmed && r.post_hold_confirmed);
 EXPECT_FALSE(r.acknowledged);EXPECT_EQ(writes,1);EXPECT_EQ(r.after_raw,1500);no_motion();
}
TEST_F(CpvParameterTransport, LowKiRecoveryCannotOverrideForeignCommandOrWrongKi) {
 gain=1500;kp=156;
 auto r=arm->restore_cpv_j4_low_ki_held(geometry);
 EXPECT_FALSE(r.write_attempted);EXPECT_EQ(writes,0);
 gain=1125;foreign_on_query=true;r=arm->restore_cpv_j4_low_ki_held(geometry);
 EXPECT_FALSE(r.write_attempted);EXPECT_EQ(writes,0);EXPECT_EQ(modes,0);
}
} }

namespace piper_x_driver { namespace {
TEST(CpvParameterBounds, Wire843OnlyExactJ4Restoration) {
 EXPECT_NO_THROW(validate_cpv_ki_change(4,8.43,11.25));
 EXPECT_THROW(validate_cpv_ki_change(4,11.25,8.43),std::invalid_argument);
 EXPECT_THROW(validate_cpv_ki_change(3,8.43,11.25),std::invalid_argument);
 EXPECT_THROW(validate_cpv_ki_change(4,8.43,11.24),std::invalid_argument);
 EXPECT_THROW(validate_cpv_ki_change(4,8.42,11.25),std::invalid_argument);
}
TEST_F(CpvParameterTransport, Wire843RestorationRequiresFreshContextAndOneWrite) {
 gain=843;kp=125;pp=500;auto r=tune(8.43,11.25);
 ASSERT_TRUE(r.success)<<r.error;EXPECT_EQ(r.before_raw,843);EXPECT_EQ(r.after_raw,1125);
 EXPECT_EQ(r.context_pp_raw,500);EXPECT_EQ(r.context_kp_raw,125);EXPECT_EQ(writes,1);no_motion();
}
TEST_F(CpvParameterTransport, Wire843WrongContextOrValueNeverWrites) {
 gain=843;kp=156;pp=500;auto r=tune(8.43,11.25);EXPECT_FALSE(r.write_attempted);EXPECT_EQ(writes,0);
 kp=125;pp=625;r=tune(8.43,11.25);EXPECT_FALSE(r.write_attempted);EXPECT_EQ(writes,0);
 pp=500;gain=844;r=tune(8.43,11.25);EXPECT_FALSE(r.write_attempted);EXPECT_EQ(writes,0);no_motion();
}
TEST_F(CpvParameterTransport, Wire843MissingAckReadsActualWithoutRetry) {
 gain=843;kp=125;pp=500;ack=false;auto r=tune(8.43,11.25);
 EXPECT_FALSE(r.success);EXPECT_TRUE(r.tx_confirmed && r.readback_confirmed && r.post_hold_confirmed);
 EXPECT_EQ(r.after_raw,1125);EXPECT_EQ(writes,1);no_motion();
}
} }

namespace piper_x_driver { namespace {
TEST_F(CpvParameterTransport, Ki900RecoveryPreservesOrdinaryGateAndOneExactWrite) {
 gain=900;kp=195;j4_velocity_millirad=600;alternating_j4_fine_mdeg=120;
 std::this_thread::sleep_for(30ms);
 auto normal=arm->tune_cpv_ki_held(4,9.,11.25,geometry);
 EXPECT_FALSE(normal.write_attempted);EXPECT_EQ(writes,0);
 auto r=arm->restore_cpv_j4_ki900_held(geometry);
 ASSERT_TRUE(r.success)<<r.error;EXPECT_TRUE(r.low_ki_restoration);
 EXPECT_EQ(r.context_pp_raw,500);EXPECT_EQ(r.context_kp_raw,195);
 EXPECT_EQ(r.before_raw,900);EXPECT_EQ(r.after_raw,1125);
 EXPECT_EQ(writes,1);EXPECT_EQ(kp,195);EXPECT_EQ(pp,500);no_motion();
}
TEST_F(CpvParameterTransport, Ki900RecoveryRejectsWrongContextAndBoundedMotion) {
 gain=900;kp=156;
 auto r=arm->restore_cpv_j4_ki900_held(geometry);EXPECT_FALSE(r.write_attempted);
 kp=195;pp=625;r=arm->restore_cpv_j4_ki900_held(geometry);EXPECT_FALSE(r.write_attempted);
 pp=500;gain=1125;r=arm->restore_cpv_j4_ki900_held(geometry);EXPECT_FALSE(r.write_attempted);
 gain=900;j4_velocity_millirad=701;std::this_thread::sleep_for(30ms);
 r=arm->restore_cpv_j4_ki900_held(geometry);EXPECT_FALSE(r.write_attempted);
 j4_velocity_millirad=100;alternating_j4_fine_mdeg=200;std::this_thread::sleep_for(30ms);
 r=arm->restore_cpv_j4_ki900_held(geometry);EXPECT_FALSE(r.write_attempted);
 EXPECT_EQ(writes,0);no_motion();
}
TEST_F(CpvParameterTransport, Ki900RecoveryMissingAckNeverRetries) {
 gain=900;kp=195;ack=false;j4_velocity_millirad=600;
 std::this_thread::sleep_for(30ms);
 auto r=arm->restore_cpv_j4_ki900_held(geometry);
 EXPECT_FALSE(r.success);EXPECT_TRUE(r.tx_confirmed && r.readback_confirmed && r.post_hold_confirmed);
 EXPECT_FALSE(r.acknowledged);EXPECT_EQ(r.after_raw,1125);EXPECT_EQ(writes,1);no_motion();
}
TEST_F(CpvParameterTransport, Ki900RecoveryRejectsForeignCommands) {
 gain=900;kp=195;foreign_on_query=true;
 auto r=arm->restore_cpv_j4_ki900_held(geometry);
 EXPECT_FALSE(r.write_attempted);EXPECT_EQ(writes,0);no_motion();
}
} }
