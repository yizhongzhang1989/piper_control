// Control-flow/fault tests with simulated driver ECHO on PRIVATE virtual CAN.
// These do not prove physical TX acknowledgement or robot handoff performance.
#include <gtest/gtest.h>
#include <atomic>
#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <signal.h>
#include <sys/socket.h>
#include <sys/syscall.h>
#include <sys/wait.h>
#include <unistd.h>

#include "piper_x_driver/socketcan_arm.hpp"
#include "piper_x_driver/node.hpp"
#include <yaml-cpp/yaml.h>

namespace piper_x_driver {
struct SocketCanArmTestPeer {
  static void simulated_echo(SocketCanArm & arm) {
    if (!std::getenv("PIPER_TEST_VCAN") || arm.channel() != "testcan0" || ::if_nametoindex("can1")) {
      throw std::runtime_error("Echo simulation is restricted to isolated testcan0");
    }
    std::lock_guard<std::mutex> lock(arm.rx_mu_);
    arm.tx_confirmation_supported_ = true;
  }
  static void drop_last_echo(SocketCanArm & arm) {
    can_filter filter{0x15f | CAN_INV_FILTER, CAN_SFF_MASK};
    if (::setsockopt(arm.sock_, SOL_CAN_RAW, CAN_RAW_FILTER, &filter, sizeof(filter)) != 0) {
      throw std::runtime_error("Cannot inject missing echo");
    }
  }
};

namespace {
using Clock = std::chrono::steady_clock;

template<class Predicate>
bool eventually(Predicate predicate, double timeout = .2) {
  const auto deadline = Clock::now()+std::chrono::duration<double>(timeout);
  while (Clock::now() < deadline) {
    if (predicate()) return true;
    std::this_thread::sleep_for(std::chrono::microseconds(500));
  }
  return false;
}

class MitAdoptionLifecycle : public ::testing::TestWithParam<std::string> {
protected:
  int firmware_{-1}, writer_fd_{-1}, pidfd_{-1};
  pid_t writer_pid_{-1};
  std::atomic<bool> stop_{false}, stream_ok_{true};
  std::thread firmware_thread_;
  std::unique_ptr<SocketCanArm> arm_;
  MitTarget command_;

  static int connect_can(unsigned index) {
    const int fd = ::socket(PF_CAN, SOCK_RAW | SOCK_CLOEXEC, CAN_RAW);
    if (fd < 0) throw std::runtime_error("Test socket failed");
    sockaddr_can address{}; address.can_family=AF_CAN; address.can_ifindex=index;
    if (::bind(fd,reinterpret_cast<sockaddr *>(&address),sizeof(address)) != 0) {
      ::close(fd); throw std::runtime_error("Test bind failed");
    }
    return fd;
  }
  bool feedback(uint32_t id, const std::array<uint8_t,8> & bytes) {
    can_frame frame{}; frame.can_id=id; frame.can_dlc=8;
    std::copy(bytes.begin(),bytes.end(),frame.data);
    return ::send(firmware_,&frame,sizeof(frame),MSG_DONTWAIT) == sizeof(frame);
  }
  std::vector<can_frame> drain() {
    std::vector<can_frame> result;
    can_frame frame{};
    while (::recv(firmware_,&frame,sizeof(frame),MSG_DONTWAIT) == sizeof(frame)) result.push_back(frame);
    return result;
  }
  void SetUp() override {
    if (!std::getenv("PIPER_TEST_VCAN")) GTEST_SKIP() << "Requires private testcan0";
    const char * original = std::getenv("PIPER_TEST_PARENT_NETNS");
    ASSERT_NE(original,nullptr);
    ASSERT_NE(std::filesystem::read_symlink("/proc/self/ns/net").string(),std::string(original));
    ASSERT_EQ(::if_nametoindex("can1"),0u);
    const auto index = ::if_nametoindex("testcan0"); ASSERT_NE(index,0u);
    firmware_=connect_can(index); writer_fd_=connect_can(index);
    command_.position={{.1,.5,-.5,.2,.2,.2}}; command_.kp.fill(30.); command_.kd.fill(2.);
    const auto encoded=encode_mit_command(command_);
    can_frame frames[6]{};
    for (size_t i=0;i<6;++i) {
      frames[i].can_id=encoded[i].can_id; frames[i].can_dlc=8;
      std::copy(encoded[i].data.begin(),encoded[i].data.end(),frames[i].data);
    }
    // Fork before this fixture starts any thread; child only uses syscalls.
    writer_pid_=::fork();
    if (writer_pid_==0) {
      const timespec delay{0,5000000};
      for (;;) {
        for (const auto & frame:frames) {
          if (::send(writer_fd_,&frame,sizeof(frame),MSG_DONTWAIT) != sizeof(frame)) ::_exit(3);
        }
        ::nanosleep(&delay,nullptr);
      }
    }
    ASSERT_GT(writer_pid_,0);
    pidfd_=static_cast<int>(::syscall(SYS_pidfd_open,writer_pid_,0)); ASSERT_GE(pidfd_,0);
    ::close(writer_fd_); writer_fd_=-1;
    const auto positions=encode_joint_ctrl(command_.position);
    firmware_thread_=std::thread([&,positions] {
      while (!stop_.load()) {
        bool ok=true;
        for (size_t i=0;i<3;++i) ok=feedback(0x2a5+i,positions[i].data)&&ok;
        ok=feedback(0x2a8,{{0,0,0,0,0,0,64,0}})&&ok;
        ok=feedback(0x2a1,{{1,0,6,2,0,0,0,0}})&&ok;
        for (size_t i=0;i<6;++i) {
          ok=feedback(0x251+i,{})&&ok;
          ok=feedback(0x261+i,{{0,0,0,0,0,64,0,0}})&&ok;
        }
        if (!ok) { stream_ok_.store(false); return; }
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
      }
    });
    arm_=std::make_unique<SocketCanArm>("testcan0",SocketCanArm::Access::Prepared);
    ASSERT_FALSE(arm_->tx_confirmation_status().supported); // Actual vcan capability remains false.
    SocketCanArmTestPeer::simulated_echo(*arm_);
    if (GetParam()=="node_commit") return; // Warm the actual node/ROS path in that case.
    const auto deadline=Clock::now()+std::chrono::seconds(6);
    bool ready=false;
    while (Clock::now()<deadline) {
      try { arm_->mit(command_); }
      catch (const std::runtime_error &) {} // Initially incomplete sensor segments.
      if (arm_->staging_status().ready) { ready=true; break; }
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    ASSERT_TRUE(ready);
    ASSERT_EQ(arm_->can_tx_frames(),0u);
    ASSERT_EQ(::kill(writer_pid_,SIGSTOP),0);
    int status=0;
    ASSERT_EQ(::waitpid(writer_pid_,&status,WUNTRACED),writer_pid_);
    ASSERT_TRUE(WIFSTOPPED(status));
    std::this_thread::sleep_for(std::chrono::milliseconds(7));
    arm_->mit(command_); // Refresh the computed candidate; still sends nothing.
    drain();
  }
  void exit_old() {
    ASSERT_EQ(::kill(writer_pid_,SIGKILL),0);
    ASSERT_EQ(::waitpid(writer_pid_,nullptr,0),writer_pid_);
    writer_pid_=-1;
  }
  void continue_old() {
    ASSERT_EQ(::kill(writer_pid_,SIGCONT),0);
    int status=0;
    ASSERT_EQ(::waitpid(writer_pid_,&status,WCONTINUED),writer_pid_);
    ASSERT_TRUE(WIFCONTINUED(status));
  }
  void exercise_node_commit() {
    // Exercise real ROS warmup/adoption/authorization, caller disappearance,
    // old exit, autonomous node activation and public API.
    if (!rclcpp::ok()) rclcpp::init(0,nullptr);
    auto * raw=arm_.get();
    rclcpp::NodeOptions options;
    options.arguments({"--ros-args","-r","__ns:=/arm_1"});
    options.parameter_overrides({rclcpp::Parameter("config_file",default_config_path()),
      rclcpp::Parameter("arm_id","arm_1"),rclcpp::Parameter("startup_mode","prepare"),
      rclcpp::Parameter("handoff_writer_pidfd",pidfd_)});
    auto driver=std::make_shared<DriverNode>(options,std::move(arm_),false);
    ControllerReconfigureArgs settings;
    settings.gravity_scale=0.;settings.friction_scale=0.;settings.s_a=0.;
    driver->controller().reconfigure(settings);
    auto fixture=std::make_shared<rclcpp::Node>("commit_on_exit_fixture");
    auto publisher=fixture->create_publisher<piper_x_interfaces::msg::MitCommand>(
      "/arm_1/command/mit",rclcpp::QoS(5).best_effort());
    auto authorize=fixture->create_client<std_srvs::srv::Trigger>("/arm_1/handoff/arm_commit");
    auto adopt=fixture->create_client<std_srvs::srv::Trigger>("/arm_1/handoff/adopt");
    std::string public_state;
    auto subscription=fixture->create_subscription<std_msgs::msg::String>(
      "/arm_1/control_state",10,[&](std_msgs::msg::String::SharedPtr msg) {public_state=msg->data;});
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(driver);executor.add_node(fixture);
    piper_x_interfaces::msg::MitCommand message;
    message.position=command_.position;message.velocity=command_.velocity;
    message.kp=command_.kp;message.kd=command_.kd;message.torque=command_.torque;
    auto tick=[&] {
      publisher->publish(message);executor.spin_some();driver->publish_step();
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    };
    const auto deadline=Clock::now()+std::chrono::seconds(6);
    while ((!authorize->service_is_ready() || driver->count_publishers("command/mit")!=1 ||
            !adopt->service_is_ready() || !raw->staging_status().ready) && Clock::now()<deadline) tick();
    ASSERT_TRUE(authorize->service_is_ready());
    ASSERT_TRUE(adopt->service_is_ready());
    ASSERT_TRUE(raw->staging_status().ready);
    ASSERT_EQ(raw->can_tx_frames(),0u);
    ASSERT_EQ(::kill(writer_pid_,SIGSTOP),0);
    int status=0;
    ASSERT_EQ(::waitpid(writer_pid_,&status,WUNTRACED),writer_pid_);
    ASSERT_TRUE(WIFSTOPPED(status));
    std::this_thread::sleep_for(std::chrono::milliseconds(7));
    drain();
    auto adoption=adopt->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
    while (adoption.wait_for(std::chrono::seconds(0))!=std::future_status::ready && Clock::now()<deadline) {
      publisher->publish(message);executor.spin_some();
      std::this_thread::sleep_for(std::chrono::microseconds(100));
    }
    ASSERT_EQ(adoption.wait_for(std::chrono::seconds(0)),std::future_status::ready);
    const auto adoption_response=adoption.get();
    ASSERT_TRUE(adoption_response->success) << adoption_response->message;
    ASSERT_EQ(raw->adoption(),SocketCanArm::Adoption::Holding);
    auto future=authorize->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
    while (future.wait_for(std::chrono::seconds(0))!=std::future_status::ready && Clock::now()<deadline) tick();
    ASSERT_EQ(future.wait_for(std::chrono::seconds(0)),std::future_status::ready);
    const auto response=future.get();
    ASSERT_TRUE(response->success) << response->message;
    EXPECT_EQ(raw->adoption(),SocketCanArm::Adoption::Holding);
    EXPECT_EQ(fixture->count_publishers("/arm_1/control_state"),0u);
    EXPECT_EQ(fixture->get_service_names_and_types().count("/arm_1/enable_srv"),0u);
    authorize.reset(); // There is no live commit caller after old retirement.
    exit_old();
    const auto activation_deadline=Clock::now()+std::chrono::seconds(2);
    while (public_state.empty() && Clock::now()<activation_deadline) tick();
    ASSERT_FALSE(public_state.empty());
    const auto state=YAML::Load(public_state);
    EXPECT_EQ(state["adoption_phase"].as<std::string>(),"committed");
    EXPECT_TRUE(state["handoff_interfaces_ready"].as<bool>());
    EXPECT_FALSE(state["commit_on_writer_exit"].as<bool>());
    EXPECT_EQ(state["mit_target"].as<std::vector<double>>(),std::vector<double>(command_.position.begin(),command_.position.end()));
    EXPECT_EQ(fixture->count_publishers("/arm_1/control_state"),1u);
    ASSERT_TRUE(eventually([&] {
      executor.spin_some();
      const auto services=fixture->get_service_names_and_types();
      return services.count("/arm_1/enable_srv") && services.count("/arm_1/set_mode");
    },2.));
    for (const auto & frame:drain()) {
      EXPECT_GE(frame.can_id,0x15au);EXPECT_LE(frame.can_id,0x15fu);
    }
    EXPECT_EQ(raw->adoption(),SocketCanArm::Adoption::Committed);
    executor.remove_node(driver);executor.remove_node(fixture);
    driver->shutdown_driver(); // Explicit ordinary committed shutdown after assertions.
  }
  void TearDown() override {
    arm_.reset(); // A pending/failed takeover must emit no drag command here.
    if (writer_pid_>0) { ::kill(writer_pid_,SIGKILL); ::waitpid(writer_pid_,nullptr,0); }
    stop_.store(true);
    if (firmware_thread_.joinable()) firmware_thread_.join();
    for (int fd:{firmware_,writer_fd_,pidfd_}) if (fd>=0) ::close(fd);
  }
};

TEST_P(MitAdoptionLifecycle, EnforcesExclusiveHoldingCommitAndFailureCleanup) {
  const auto scenario=GetParam();
  EXPECT_FALSE(arm_->complete_armed_mit_commit());
  EXPECT_THROW(arm_->arm_mit_commit_on_exit(),std::runtime_error);
  if (scenario=="node_commit") { exercise_node_commit(); return; }
  if (scenario=="missing_echo") {
    SocketCanArmTestPeer::drop_last_echo(*arm_);
    EXPECT_THROW(arm_->adopt_static_mit(command_,pidfd_),std::runtime_error);
    EXPECT_EQ(arm_->adoption(),SocketCanArm::Adoption::Failed);
    EXPECT_EQ(arm_->can_tx_frames(),6u);
    EXPECT_EQ(arm_->tx_confirmation_status().pending,1u);
    EXPECT_THROW(arm_->retain_mit(),std::runtime_error);
    arm_->close(); EXPECT_EQ(arm_->can_tx_frames(),6u);
    for (const auto & frame:drain()) EXPECT_GE(frame.can_id,0x15au);
    return;
  }
  ASSERT_NO_THROW(arm_->adopt_static_mit(command_,pidfd_));
  EXPECT_EQ(arm_->adoption(),SocketCanArm::Adoption::Holding);
  EXPECT_EQ(arm_->can_tx_frames(),6u);
  EXPECT_EQ(arm_->tx_confirmation_status().confirmed,6u);
  EXPECT_THROW(arm_->power(true),std::runtime_error);
  EXPECT_THROW(arm_->mode("joint"),std::runtime_error);
  EXPECT_THROW(arm_->grip(.02,1.),std::runtime_error);
  EXPECT_THROW(arm_->commit_mit_adoption(),std::runtime_error);
  EXPECT_EQ(arm_->can_tx_frames(),6u);
  if (scenario=="interface_hold" || scenario=="interface_error" || scenario=="interface_stale") {
    exit_old();arm_->commit_mit_adoption();
    std::vector<Clock::time_point> held;
    auto hold=[&] {
      detail::require_static_mit_feedback(arm_->snapshot());
      arm_->retain_mit();held.push_back(Clock::now());
    };
    if (scenario=="interface_error") {
      EXPECT_THROW(detail::with_periodic_static_hold(hold,[] {
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
        throw std::logic_error("simulated DDS construction failure");
      }),std::logic_error);
    } else if (scenario=="interface_stale") {
      EXPECT_THROW(detail::with_periodic_static_hold(hold,[&] {
        stop_.store(true);firmware_thread_.join();
        std::this_thread::sleep_for(std::chrono::milliseconds(150));
      }),std::runtime_error);
      EXPECT_LT(held.size(),25u); // No continuing sends after stale feedback.
    } else {
      EXPECT_NO_THROW(detail::with_periodic_static_hold(hold,[] {
        std::this_thread::sleep_for(std::chrono::milliseconds(150));
      }));
      ASSERT_GE(held.size(),20u);
      for (size_t i=1;i<held.size();++i) {
        EXPECT_LT(std::chrono::duration<double>(held[i]-held[i-1]).count(),.025);
      }
    }
    const auto count=arm_->can_tx_frames();
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    EXPECT_EQ(arm_->can_tx_frames(),count); // Worker joined, even on failure.
    const auto expected=encode_mit_command(command_);
    for (const auto & frame:drain()) {
      ASSERT_GE(frame.can_id,0x15au);ASSERT_LE(frame.can_id,0x15fu);
      EXPECT_TRUE(std::equal(std::begin(frame.data),std::end(frame.data),expected[frame.can_id-0x15a].data.begin()));
    }
    return;
  }
  if (scenario=="armed_commit" || scenario=="armed_rollback" || scenario=="armed_foreign" ||
      scenario=="armed_missing_echo") {
    ASSERT_NO_THROW(arm_->arm_mit_commit_on_exit());
    EXPECT_FALSE(arm_->complete_armed_mit_commit()); // Authorization alone does not commit.
    EXPECT_EQ(arm_->adoption(),SocketCanArm::Adoption::Holding);
    EXPECT_EQ(arm_->can_tx_frames(),6u);
    if (scenario=="armed_rollback") {
      arm_->close(); EXPECT_EQ(arm_->can_tx_frames(),6u);
      continue_old();
      return;
    }
    if (scenario=="armed_foreign") {
      const auto mode=encode_mode_ctrl(1,1,1,0);
      ASSERT_TRUE(feedback(mode.can_id,mode.data));
      ASSERT_TRUE(eventually([&] { return arm_->adoption()==SocketCanArm::Adoption::Failed; }));
      exit_old();
      EXPECT_THROW(arm_->complete_armed_mit_commit(),std::runtime_error);
      EXPECT_EQ(arm_->adoption(),SocketCanArm::Adoption::Failed);
      return;
    }
    if (scenario=="armed_missing_echo") {
      SocketCanArmTestPeer::drop_last_echo(*arm_);
      arm_->retain_mit();
      ASSERT_TRUE(eventually([&] { return arm_->tx_confirmation_status().pending==1; }));
      exit_old();
      EXPECT_THROW(arm_->complete_armed_mit_commit(),std::runtime_error);
      EXPECT_NE(arm_->adoption(),SocketCanArm::Adoption::Committed);
      arm_->close(); EXPECT_EQ(arm_->can_tx_frames(),12u);
      return;
    }
    exit_old();
    ASSERT_TRUE(arm_->complete_armed_mit_commit());
    EXPECT_TRUE(arm_->complete_armed_mit_commit()); // Repeated checks are idempotent.
    EXPECT_EQ(arm_->can_tx_frames(),6u); // Commit neither transmits nor resets target.
    EXPECT_EQ(arm_->adoption(),SocketCanArm::Adoption::Committed);
    auto next=command_; next.position[0]+=.001;
    EXPECT_NO_THROW(arm_->mit(next));
    return;
  }
  if (scenario=="unarmed_exit") {
    exit_old();
    EXPECT_FALSE(arm_->complete_armed_mit_commit());
    EXPECT_EQ(arm_->adoption(),SocketCanArm::Adoption::Holding);
    EXPECT_THROW(arm_->arm_mit_commit_on_exit(),std::runtime_error);
    arm_->close(); EXPECT_EQ(arm_->can_tx_frames(),6u);
    return;
  }
  if (scenario=="commit") {
    exit_old();
    ASSERT_NO_THROW(arm_->commit_mit_adoption());
    EXPECT_EQ(arm_->adoption(),SocketCanArm::Adoption::Committed);
    auto next=command_; next.position[0]+=.001;
    arm_->mit(next);
    EXPECT_EQ(arm_->can_tx_frames(),12u);
    const auto sent=drain();
    ASSERT_EQ(sent.size(),12u);
    for (const auto & frame:sent) {
      EXPECT_GE(frame.can_id,0x15au); EXPECT_LE(frame.can_id,0x15fu);
    }
    // The usual committed lifecycle may enter drag on destruction. The checks
    // above specifically cover takeover+commit, before that explicit close.
    return;
  }
  if (scenario=="rollback") {
    arm_->retain_mit();
    ASSERT_TRUE(eventually([&] { return arm_->tx_confirmation_status().pending==0; }));
    const auto count=arm_->can_tx_frames();
    arm_->close();
    EXPECT_EQ(arm_->can_tx_frames(),count);
    for (const auto & frame:drain()) {
      EXPECT_GE(frame.can_id,0x15au); EXPECT_LE(frame.can_id,0x15fu);
    }
    continue_old(); // Resume only AFTER replacement close.
    return;
  }
  if (scenario=="changed_target") {
    auto changed=command_; changed.position[0]+=.001;
    EXPECT_THROW(arm_->mit(changed),std::runtime_error);
  } else if (scenario=="old_resumed") {
    continue_old();
    ASSERT_TRUE(eventually([&] { return arm_->adoption()==SocketCanArm::Adoption::Failed; }));
  } else if (scenario=="foreign_mode") {
    const auto mode=encode_mode_ctrl(1,1,1,0);
    ASSERT_TRUE(feedback(mode.can_id,mode.data));
    ASSERT_TRUE(eventually([&] { return arm_->adoption()==SocketCanArm::Adoption::Failed; }));
  }
  EXPECT_EQ(arm_->adoption(),SocketCanArm::Adoption::Failed);
  EXPECT_EQ(arm_->can_tx_frames(),6u);
  EXPECT_THROW(arm_->retain_mit(),std::runtime_error);
  EXPECT_THROW(arm_->commit_mit_adoption(),std::runtime_error);
  arm_->close(); EXPECT_EQ(arm_->can_tx_frames(),6u);
  EXPECT_TRUE(stream_ok_.load());
}

INSTANTIATE_TEST_SUITE_P(SimulatedEcho,MitAdoptionLifecycle,
  ::testing::Values("commit","rollback","changed_target","old_resumed","foreign_mode","missing_echo",
                   "armed_commit","armed_rollback","armed_foreign","armed_missing_echo","unarmed_exit","node_commit",
                   "interface_hold","interface_error","interface_stale"));
}  // namespace
}  // namespace piper_x_driver
