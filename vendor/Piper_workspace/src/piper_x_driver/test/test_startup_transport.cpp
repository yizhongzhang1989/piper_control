// Private virtual CAN only. The firmware and driver ECHO capability are TEST
// FIXTURES; these tests make no claim about physical firmware/timing/stability.
#include <gtest/gtest.h>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <thread>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <sys/socket.h>
#include <unistd.h>

#include "piper_x_driver/socketcan_arm.hpp"
#include "piper_x_driver/node.hpp"

namespace piper_x_driver {
struct SocketCanArmTestPeer {
  static void echo_fixture(SocketCanArm & arm) {
    if (!std::getenv("PIPER_TEST_VCAN") || arm.channel() != "testcan0" || ::if_nametoindex("can1")) {
      throw std::runtime_error("Echo fixture requires isolated testcan0");
    }
    std::lock_guard<std::mutex> lock(arm.rx_mu_);
    arm.tx_confirmation_supported_ = true;
  }
  static void drop_seed_echo(SocketCanArm & arm) {
    can_filter filter{0x15f | CAN_INV_FILTER, CAN_SFF_MASK};
    if (::setsockopt(arm.sock_, SOL_CAN_RAW, CAN_RAW_FILTER, &filter, sizeof(filter)) != 0) {
      throw std::runtime_error("Cannot inject missing echo");
    }
  }
  static void receive_fault(SocketCanArm & arm) {
    std::lock_guard<std::mutex> lock(arm.rx_mu_);
    arm.startup_rx_fault_ = true;
  }
  static void bias_epoch_estimate(SocketCanArm & arm) {
    std::lock_guard<std::mutex> lock(arm.rx_mu_);
    // Amplify the fixed clock-pair sampling error without crossing the 5 ms
    // clock-step guard. It must not date a current first echo before issue.
    arm.startup_clock_offset_ -= .0002;
  }
};
namespace {
using Clock = std::chrono::steady_clock;
using Phase = detail::ControlledStartup::Phase;
using namespace std::chrono_literals;
template<class Predicate> bool eventually(Predicate predicate, double timeout = 2.) {
  const auto deadline = Clock::now() + std::chrono::duration<double>(timeout);
  do {
    if (predicate()) return true;
    std::this_thread::sleep_for(500us);
  } while (Clock::now() < deadline);
  return false;
}

class StartupTransport : public ::testing::Test {
protected:
  int firmware_{-1};
  std::unique_ptr<SocketCanArm> arm_;
  std::thread firmware_thread_;
  std::atomic<bool> stop_{false}, feedback_{true}, acknowledge_mode_{true}, valid_firmware_{true};
  std::atomic<bool> answer_firmware_{true};
  std::atomic<bool> existing_mit_{false};
  std::atomic<int16_t> reported_speed_{0};
  std::atomic<uint8_t> physical_teach_{2};
  std::atomic<bool> stream_ok_{true};
  std::mutex recorded_mu_;
  std::vector<can_frame> recorded_;
  detail::StartupIdentity identity_{"startup-test", "test-supervisor", "fixed-test-model-and-gains"};
  MitTarget output_;

  bool send(uint32_t id, const std::array<uint8_t, 8> & bytes, uint8_t dlc = 8) {
    can_frame frame{}; frame.can_id = id; frame.can_dlc = dlc;
    std::copy(bytes.begin(), bytes.end(), frame.data);
    return ::send(firmware_, &frame, sizeof(frame), MSG_DONTWAIT) == sizeof(frame);
  }
  std::vector<can_frame> recorded() {
    std::lock_guard<std::mutex> lock(recorded_mu_);
    return recorded_;
  }
  void SetUp() override {
    if (!std::getenv("PIPER_TEST_VCAN")) GTEST_SKIP() << "Requires private virtual CAN";
    const auto * original = std::getenv("PIPER_TEST_PARENT_NETNS");
    ASSERT_NE(original, nullptr);
    ASSERT_NE(std::filesystem::read_symlink("/proc/self/ns/net").string(), std::string(original));
    // This executable must never see ANY physical CAN interface.
    auto * names = ::if_nameindex(); ASSERT_NE(names, nullptr);
    for (auto * item = names; item->if_index; ++item) {
      EXPECT_TRUE(std::string(item->if_name) == "lo" || std::string(item->if_name) == "testcan0");
    }
    ::if_freenameindex(names);
    ASSERT_EQ(::if_nametoindex("can1"), 0u);
    const auto index = ::if_nametoindex("testcan0"); ASSERT_NE(index, 0u);
    firmware_ = ::socket(PF_CAN, SOCK_RAW | SOCK_CLOEXEC, CAN_RAW); ASSERT_GE(firmware_, 0);
    sockaddr_can address{}; address.can_family = AF_CAN; address.can_ifindex = index;
    ASSERT_EQ(::bind(firmware_, reinterpret_cast<sockaddr *>(&address), sizeof(address)), 0);
    output_.position = {{.1, .5, -.5, .2, .2, .2}};
    output_.kp.fill(3.); output_.kd.fill(.1);
    const auto positions = encode_joint_ctrl(output_.position);
    firmware_thread_ = std::thread([this, positions] {
      uint8_t control = 2, motion = 6;
      auto next_feedback = Clock::now();
      while (!stop_.load()) {
        can_frame frame{};
        while (::recv(firmware_, &frame, sizeof(frame), MSG_DONTWAIT) == sizeof(frame)) {
          { std::lock_guard<std::mutex> lock(recorded_mu_); recorded_.push_back(frame); }
          if (frame.can_id == 0x4af && frame.can_dlc == 1 && frame.data[0] == 1 && answer_firmware_.load()) {
            std::array<uint8_t, 88> bytes{};
            std::memcpy(bytes.data(), "H-V1.2-1", 8);
            std::memcpy(bytes.data() + 60, valid_firmware_.load() ? "S-V1.9-1" : "S-V0.0-0", 8);
            for (size_t i = 0; i < bytes.size(); i += 8) {
              std::array<uint8_t, 8> chunk{};
              std::copy_n(bytes.begin() + i, 8, chunk.begin());
              if (!send(0x4af, chunk)) stream_ok_.store(false);
            }
          }
          if (frame.can_id == 0x151 && acknowledge_mode_.load()) {
            control = frame.data[0]; motion = frame.data[1];
          }
        }
        if (feedback_.load() && Clock::now() >= next_feedback) {
          if (existing_mit_.load()) { control = 1; motion = 6; }
          bool ok = true;
          for (size_t i = 0; i < 3; ++i) ok = send(0x2a5 + i, positions[i].data) && ok;
          ok = send(0x2a8, {{0, 0, 0, 0, 0, 0, 64, 0}}) && ok;
          ok = send(0x2a1, {{physical_teach_.load() == 1 ? uint8_t(2) : control, 0, motion, physical_teach_.load(), 0, 0, 0, 0}}) && ok;
          for (size_t i = 0; i < 6; ++i) {
            const auto speed = static_cast<uint16_t>(i == 0 ? reported_speed_.load() : 0);
            // Independent high-speed encoder coordinates, in milliradians.
            const std::array<int32_t, 6> motor{{103, 498, -508, 205, 196, 201}};
            const auto position = static_cast<uint32_t>(motor[i]);
            ok = send(0x251 + i, {{static_cast<uint8_t>(speed >> 8), static_cast<uint8_t>(speed), 0, 0,
              static_cast<uint8_t>(position >> 24), static_cast<uint8_t>(position >> 16),
              static_cast<uint8_t>(position >> 8), static_cast<uint8_t>(position)}}) && ok;
            ok = send(0x261 + i, {{0, 0, 0, 0, 0, 64, 0, 0}}) && ok;
          }
          if (!ok) stream_ok_.store(false);
          next_feedback = Clock::now() + 3ms;
        }
        std::this_thread::sleep_for(200us);
      }
    });
    arm_ = std::make_unique<SocketCanArm>("testcan0", SocketCanArm::Access::ControlledStartup);
    ASSERT_TRUE(eventually([&] {
      const auto sample = arm_->snapshot();
      return sample.position && sample.status && sample.has_velocity_torque && fresh(sample.age, .2);
    }));
    ASSERT_FALSE(arm_->tx_confirmation_status().supported); // Real vcan cannot prove physical TX.
    ASSERT_EQ(arm_->can_tx_frames(), 0u);
  }
  void prepare() {
    SocketCanArmTestPeer::echo_fixture(*arm_);
    ASSERT_NO_THROW(arm_->prepare_controlled_startup(identity_));
    ASSERT_TRUE(eventually([&] { return arm_->controlled_startup_status().phase == Phase::Prepared; }))
      << arm_->controlled_startup_status().failure;
    const auto sample = arm_->snapshot(); ASSERT_TRUE(sample.motor_position);
    output_.position = *sample.motor_position;
    ASSERT_NO_THROW(arm_->freeze_controlled_startup(identity_, output_));
    ASSERT_EQ(arm_->can_tx_frames(), 1u); // Diagnostic query only.
  }
  void ready() {
    prepare(); ASSERT_FALSE(HasFatalFailure());
    ASSERT_NO_THROW(arm_->activate_controlled_startup(identity_));
    ASSERT_TRUE(eventually([&] { return arm_->controlled_startup_status().phase == Phase::Ready; }))
      << arm_->controlled_startup_status().failure;
  }
  void unchanged_after_failure() {
    ASSERT_TRUE(eventually([&] {
      const auto phase = arm_->controlled_startup_status().phase;
      return phase == Phase::Cancelled || phase == Phase::Uncertain;
    }));
    const auto count = arm_->can_tx_frames();
    EXPECT_THROW(arm_->power(true), std::runtime_error);
    EXPECT_THROW(arm_->mit(output_), std::runtime_error);
    EXPECT_THROW(arm_->retain_mit(), std::runtime_error);
    EXPECT_THROW(arm_->commit_controlled_startup(identity_), std::runtime_error);
    std::this_thread::sleep_for(40ms);
    EXPECT_EQ(arm_->can_tx_frames(), count);
    arm_->close(); EXPECT_EQ(arm_->can_tx_frames(), count);
    EXPECT_FALSE(arm_->controlled_startup_status().hold_confirmed);
  }
  void exercise_ros(const std::string & scenario) {
    const bool reseed = scenario == "reseed_commit";
    existing_mit_.store(reseed);
    const auto * domain = std::getenv("ROS_DOMAIN_ID");
    const auto * localhost = std::getenv("ROS_LOCALHOST_ONLY");
    ASSERT_NE(domain, nullptr); ASSERT_STREQ(domain, "198");
    ASSERT_NE(localhost, nullptr); ASSERT_STREQ(localhost, "1");
    if (!rclcpp::ok()) rclcpp::init(0, nullptr);
    SocketCanArmTestPeer::echo_fixture(*arm_);
    auto * raw = arm_.get();
    const std::string owner = "test-only-owner-token-0000000000000001";
    rclcpp::NodeOptions options;
    options.arguments({"--ros-args", "-r", "__ns:=/arm_1"});
    options.parameter_overrides({rclcpp::Parameter("config_file", default_config_path()),
      rclcpp::Parameter("arm_id", "arm_1"), rclcpp::Parameter("startup_mode", "controlled"),
      rclcpp::Parameter("startup_owner_token", owner)});
    auto driver = std::make_shared<DriverNode>(options, std::move(arm_), true);
    auto client_node = std::make_shared<rclcpp::Node>("controlled_startup_fixture");
    using Service = piper_x_interfaces::srv::ControlledStartup;
    auto client = client_node->create_client<Service>("/arm_1/startup/transaction");
    std::string public_state, startup_state;
    auto public_sub = client_node->create_subscription<std_msgs::msg::String>("/arm_1/control_state", 10,
      [&](std_msgs::msg::String::SharedPtr msg) { public_state = msg->data; });
    auto startup_sub = client_node->create_subscription<std_msgs::msg::String>("/arm_1/startup/control_state", 10,
      [&](std_msgs::msg::String::SharedPtr msg) { startup_state = msg->data; });
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(driver); executor.add_node(client_node);
    ASSERT_TRUE(eventually([&] { executor.spin_some(); return client->service_is_ready() && !startup_state.empty(); }));
    EXPECT_EQ(raw->can_tx_frames(), 0u);
    EXPECT_TRUE(public_state.empty());
    EXPECT_EQ(driver->count_subscribers("command/mit"), 0u);
    EXPECT_EQ(driver->get_service_names_and_types().count("/arm_1/enable_srv"), 0u);
    EXPECT_EQ(startup_state.find(owner), std::string::npos);
    auto base = std::make_shared<Service::Request>(); base->action = "status";
    auto request = [&](const std::string & action) {
      auto message = std::make_shared<Service::Request>(*base); message->action = action;
      auto future = client->async_send_request(message);
      if (!eventually([&] {
          executor.spin_some(); return future.wait_for(0s) == std::future_status::ready;
        }, 1.)) throw std::runtime_error("ROS startup response exceeded one second");
      return future.get();
    };
    const auto initial = request("status"); ASSERT_TRUE(initial->accepted);
    EXPECT_EQ(initial->phase, "inactive");
    base->instance_id = initial->instance_id; base->configuration_id = initial->configuration_id;
    base->operation_id = "ros-startup-operation"; base->owner_token = "wrong";
    EXPECT_FALSE(request("prepare")->accepted); EXPECT_EQ(raw->can_tx_frames(), 0u);
    base->owner_token = owner; base->instance_id = "previous-driver-instance";
    EXPECT_FALSE(request("prepare")->accepted); EXPECT_EQ(raw->can_tx_frames(), 0u);
    base->instance_id = initial->instance_id;
    EXPECT_FALSE(driver->set_parameter(rclcpp::Parameter("s_a", .1)).successful);
    if (scenario == "inactive") {
      driver->shutdown_driver(); EXPECT_EQ(raw->can_tx_frames(), 0u);
      return;
    }
    if (scenario == "cancel_preparing") answer_firmware_.store(false);
    const auto started = Clock::now();
    const std::string prepare_action = reseed ? "prepare_recovery" : "prepare";
    ASSERT_TRUE(request(prepare_action)->accepted);
    EXPECT_LT(std::chrono::duration<double>(Clock::now() - started).count(), .25);
    ASSERT_TRUE(request(prepare_action)->accepted); // Lost response: no second query.
    EXPECT_FALSE(request(reseed ? "prepare" : "prepare_recovery")->accepted);
    if (scenario == "cancel_preparing") {
      const auto cancel_started = Clock::now();
      ASSERT_TRUE(request("cancel")->accepted);
      EXPECT_LT(std::chrono::duration<double>(Clock::now() - cancel_started).count(), .25);
      ASSERT_TRUE(eventually([&] {
        executor.spin_some(); return raw->controlled_startup_status().phase == Phase::Cancelled;
      }, 3.));
      EXPECT_EQ(raw->can_tx_frames(), 1u);
      driver->shutdown_driver(); EXPECT_EQ(raw->can_tx_frames(), 1u);
      EXPECT_TRUE(public_state.empty());
      return;
    }
    ASSERT_TRUE(eventually([&] { executor.spin_some(); return raw->controlled_startup_status().phase == Phase::Prepared; }));
    const auto frozen = request("freeze"); ASSERT_TRUE(frozen->accepted) << frozen->message;
    EXPECT_TRUE(frozen->output_present);
    EXPECT_FALSE(frozen->hold_confirmed);
    EXPECT_EQ(raw->can_tx_frames(), 1u);
    ASSERT_TRUE(request("activate")->accepted);
    ASSERT_TRUE(eventually([&] { executor.spin_some(); return raw->controlled_startup_status().phase == Phase::Ready; }))
      << raw->controlled_startup_status().failure;
    if (scenario == "cancel_holding") {
      ASSERT_TRUE(request("cancel")->accepted);
      EXPECT_EQ(raw->controlled_startup_status().phase, Phase::HeldCancelled);
      EXPECT_FALSE(request("commit")->accepted);
      const auto before = raw->can_tx_frames();
      ASSERT_TRUE(eventually([&] { executor.spin_some(); return raw->can_tx_frames() >= before + 30; }));
      EXPECT_TRUE(public_state.empty());
      EXPECT_EQ(driver->count_subscribers("command/mit"), 0u);
      driver->shutdown_driver();
      EXPECT_EQ(raw->controlled_startup_status().phase, Phase::Uncertain);
      return;
    }
    ASSERT_TRUE(request("commit")->accepted);
    client.reset(); // Completion does not depend on the caller remaining alive.
    ASSERT_TRUE(eventually([&] { executor.spin_some(); return raw->controlled_startup_status().transferred && !public_state.empty(); }, 3.))
      << raw->controlled_startup_status().failure;
    EXPECT_EQ(driver->controller().mode, "mit");
    EXPECT_TRUE(driver->controller().mit_ready);
    ASSERT_TRUE(driver->controller().mit_target);
    for (size_t i = 0; i < 6; ++i) {
      EXPECT_NEAR(driver->controller().mit_target->position[i], frozen->nominal_position[i], 1e-12);
    }
    client = client_node->create_client<Service>("/arm_1/startup/transaction");
    ASSERT_TRUE(eventually([&] { executor.spin_some(); return client->service_is_ready(); }));
    const auto resolved = request("status");
    EXPECT_EQ(resolved->phase, "running"); EXPECT_TRUE(resolved->interfaces_ready);
    EXPECT_EQ(resolved->operation_id, base->operation_id);
    EXPECT_TRUE(request("activate")->accepted); // Does not resend startup modes.
    EXPECT_FALSE(request("cancel")->accepted); // Ordinary stop now owns cancellation.
    EXPECT_FALSE(request("status")->cancel_requested);
    ASSERT_TRUE(eventually([&] { executor.spin_some(); return !startup_state.empty(); }));
    EXPECT_EQ(startup_state.find(owner), std::string::npos);
    size_t mode_count = 0;
    for (const auto & frame : recorded()) {
      if (frame.can_id == 0x151) ++mode_count;
      else EXPECT_TRUE(frame.can_id == 0x4af || (frame.can_id >= 0x15a && frame.can_id <= 0x15f));
    }
    EXPECT_EQ(mode_count, reseed ? 0u : 2u);
    const auto count = raw->can_tx_frames();
    driver->shutdown_driver();
    EXPECT_EQ(raw->can_tx_frames(), count);
  }
  void TearDown() override {
    arm_.reset(); // Never writes drag/reset/disable before explicit transfer.
    stop_.store(true);
    if (firmware_thread_.joinable()) firmware_thread_.join();
    if (firmware_ >= 0) ::close(firmware_);
    EXPECT_TRUE(stream_ok_.load());
  }
};

TEST_F(StartupTransport, InactiveAndCloseNeverWriteAndOrdinaryMethodsAreBlocked) {
  EXPECT_THROW(arm_->power(true), std::runtime_error);
  EXPECT_THROW(arm_->mode("mit"), std::runtime_error);
  EXPECT_THROW(arm_->grip(.01, 1.), std::runtime_error);
  EXPECT_THROW(arm_->mit(output_), std::runtime_error);
  std::this_thread::sleep_for(20ms);
  arm_->close();
  EXPECT_EQ(arm_->can_tx_frames(), 0u);
  EXPECT_TRUE(recorded().empty());
}
TEST_F(StartupTransport, RosInactiveHasNoOrdinaryInterfacesOrWrites) { exercise_ros("inactive"); }
TEST_F(StartupTransport, RosFirmwareWaitKeepsStatusAndCancellationResponsive) { exercise_ros("cancel_preparing"); }
TEST_F(StartupTransport, RosCancelledHoldNeverExposesOrdinaryControl) { exercise_ros("cancel_holding"); }
TEST_F(StartupTransport, RosCommitInitializesRealControllerAndSurvivesCallerExit) { exercise_ros("commit"); }
TEST_F(StartupTransport, RosExplicitRecoveryReseedsExistingMitWithoutModeOrEnableWrites) { exercise_ros("reseed_commit"); }
TEST_F(StartupTransport, TransientCancellationKeepsSameOutputUntilStationarityIsConfirmed) {
  prepare(); ASSERT_FALSE(HasFatalFailure());
  arm_->activate_controlled_startup(identity_);
  ASSERT_TRUE(eventually([&] { return arm_->controlled_startup_status().phase == Phase::Settling; }));
  reported_speed_.store(16);
  ASSERT_TRUE(eventually([&] { return arm_->snapshot().velocity[0] == .016; }));
  arm_->cancel_controlled_startup(identity_);
  EXPECT_EQ(arm_->controlled_startup_status().phase, Phase::Settling);
  EXPECT_FALSE(arm_->controlled_startup_status().hold_confirmed);
  const auto before = arm_->can_tx_frames();
  ASSERT_TRUE(eventually([&] { return arm_->can_tx_frames() >= before + 18; }));
  EXPECT_FALSE(arm_->controlled_startup_status().hold_confirmed);
  reported_speed_.store(0);
  ASSERT_TRUE(eventually([&] { return arm_->controlled_startup_status().phase == Phase::HeldCancelled; }));
  EXPECT_TRUE(arm_->controlled_startup_status().hold_confirmed);
  EXPECT_THROW(arm_->commit_controlled_startup(identity_), std::runtime_error);
}
TEST_F(StartupTransport, CurrentBatchEchoDoesNotDependOnFixedEpochSamplingError) {
  prepare(); ASSERT_FALSE(HasFatalFailure());
  SocketCanArmTestPeer::bias_epoch_estimate(*arm_);
  arm_->activate_controlled_startup(identity_);
  ASSERT_TRUE(eventually([&] { return arm_->controlled_startup_status().phase == Phase::Ready; }))
    << arm_->controlled_startup_status().failure;
  arm_->cancel_controlled_startup(identity_);
  EXPECT_EQ(arm_->controlled_startup_status().phase, Phase::HeldCancelled);
}
TEST_F(StartupTransport, PhysicalEchoCapabilityIsRequiredBeforeFirmwareQuery) {
  EXPECT_THROW(arm_->prepare_controlled_startup(identity_), std::runtime_error);
  EXPECT_EQ(arm_->can_tx_frames(), 0u);
  EXPECT_EQ(arm_->controlled_startup_status().phase, Phase::Cancelled);
}
TEST_F(StartupTransport, WriterReservationRejectsSecondNativeWriterBeforeAnyCanWrite) {
  EXPECT_THROW(SocketCanArm("testcan0", SocketCanArm::Access::ControlledStartup), std::runtime_error);
  EXPECT_THROW(SocketCanArm("testcan0", SocketCanArm::Access::Control), std::runtime_error);
  { SocketCanArm observer("testcan0", SocketCanArm::Access::Observe); EXPECT_EQ(observer.can_tx_frames(), 0u); }
  EXPECT_EQ(arm_->can_tx_frames(), 0u);
  arm_->close();
  { SocketCanArm replacement("testcan0", SocketCanArm::Access::ControlledStartup); EXPECT_EQ(replacement.can_tx_frames(), 0u); }
  EXPECT_TRUE(recorded().empty());
}
TEST_F(StartupTransport, UnsupportedFirmwareIsQueriedOnceAndNeverRetried) {
  valid_firmware_.store(false);
  SocketCanArmTestPeer::echo_fixture(*arm_);
  EXPECT_THROW(arm_->prepare_controlled_startup(identity_), std::invalid_argument);
  EXPECT_THROW(arm_->prepare_controlled_startup(identity_), std::runtime_error);
  unchanged_after_failure();
  EXPECT_EQ(arm_->can_tx_frames(), 1u);
}
TEST_F(StartupTransport, PreparedCancelAndForeignIdentityDoNotWriteActuators) {
  prepare(); ASSERT_FALSE(HasFatalFailure());
  auto wrong = identity_; wrong.owner = "other";
  EXPECT_THROW(arm_->activate_controlled_startup(wrong), std::invalid_argument);
  EXPECT_THROW(arm_->cancel_controlled_startup(wrong), std::invalid_argument);
  EXPECT_EQ(arm_->controlled_startup_status().phase, Phase::Prepared);
  arm_->cancel_controlled_startup(identity_);
  unchanged_after_failure();
  EXPECT_EQ(arm_->can_tx_frames(), 1u);
}
TEST_F(StartupTransport, FirmwareConfigurationWriterInvalidatesPreparation) {
  prepare(); ASSERT_FALSE(HasFatalFailure());
  ASSERT_TRUE(send(0x470, {})); // Was missing from the old actuator filter.
  unchanged_after_failure();
  EXPECT_EQ(arm_->can_tx_frames(), 1u);
}
TEST_F(StartupTransport, MissingSixthSeedEchoNeverSelectsCanAndNeverRetries) {
  prepare(); ASSERT_FALSE(HasFatalFailure());
  SocketCanArmTestPeer::drop_seed_echo(*arm_);
  arm_->activate_controlled_startup(identity_);
  unchanged_after_failure();
  EXPECT_EQ(arm_->can_tx_frames(), 8u); // query, standby, six seed frames only.
  const auto frames = recorded();
  ASSERT_EQ(frames.size(), 8u);
  EXPECT_EQ(frames[1].can_id, 0x151u); EXPECT_EQ(frames[1].data[0], 0);
  for (size_t i = 2; i < frames.size(); ++i) EXPECT_EQ(frames[i].can_id, 0x15au + i - 2);
}
TEST_F(StartupTransport, MissingFirmwareAcknowledgementDoesNotSeedOrSelectCan) {
  prepare(); ASSERT_FALSE(HasFatalFailure());
  acknowledge_mode_.store(false);
  arm_->activate_controlled_startup(identity_);
  unchanged_after_failure();
  EXPECT_EQ(arm_->can_tx_frames(), 2u);
}
TEST_F(StartupTransport, ConfirmedCancellationRetainsIdenticalBytesWithoutOrdinaryControl) {
  ready(); ASSERT_FALSE(HasFatalFailure());
  arm_->cancel_controlled_startup(identity_);
  const auto before = arm_->can_tx_frames();
  ASSERT_TRUE(eventually([&] { return arm_->can_tx_frames() >= before + 30; }));
  EXPECT_EQ(arm_->controlled_startup_status().phase, Phase::HeldCancelled);
  EXPECT_TRUE(arm_->controlled_startup_status().hold_confirmed);
  EXPECT_THROW(arm_->commit_controlled_startup(identity_), std::runtime_error);
  EXPECT_THROW(arm_->power(false), std::runtime_error);
  EXPECT_THROW(arm_->grip(0, 0), std::runtime_error);
  const auto expected = encode_mit_command(output_);
  for (const auto & frame : recorded()) {
    if (frame.can_id >= 0x15a && frame.can_id <= 0x15f) {
      EXPECT_TRUE(std::equal(std::begin(frame.data), std::end(frame.data), expected[frame.can_id - 0x15a].data.begin()));
    } else EXPECT_TRUE(frame.can_id == 0x4af || frame.can_id == 0x151);
  }
  arm_->close();
  const auto count = arm_->can_tx_frames();
  std::this_thread::sleep_for(20ms);
  EXPECT_EQ(arm_->can_tx_frames(), count);
  EXPECT_EQ(arm_->controlled_startup_status().phase, Phase::Uncertain);
  EXPECT_FALSE(arm_->controlled_startup_status().hold_confirmed);
}
TEST_F(StartupTransport, FeedbackLossAfterHoldLatchesAndCloseAddsNoCommands) {
  ready(); ASSERT_FALSE(HasFatalFailure());
  feedback_.store(false);
  unchanged_after_failure();
}
TEST_F(StartupTransport, ForeignCommandAfterHoldLatchesAndCloseAddsNoCommands) {
  ready(); ASSERT_FALSE(HasFatalFailure());
  ASSERT_TRUE(send(0x191, {}));
  unchanged_after_failure();
}
TEST_F(StartupTransport, InvalidReceiveEvidenceStopsProgress) {
  prepare(); ASSERT_FALSE(HasFatalFailure());
  SocketCanArmTestPeer::receive_fault(*arm_);
  EXPECT_THROW(arm_->activate_controlled_startup(identity_), std::runtime_error);
  unchanged_after_failure();
  EXPECT_EQ(arm_->can_tx_frames(), 1u);
}
TEST_F(StartupTransport, PhysicalButtonBlocksEveryCommandAndLatchesBriefCycles) {
  ready(); ASSERT_FALSE(HasFatalFailure());
  ASSERT_TRUE(eventually([&] { try { arm_->commit_controlled_startup(identity_); return true; } catch (...) { return false; } }));
  ASSERT_TRUE(eventually([&] { try { arm_->transfer_controlled_startup(identity_,output_); return true; } catch (...) { return false; } }));
  physical_teach_.store(1);
  ASSERT_TRUE(eventually([&] { return arm_->snapshot().physical_teach_active; }));
  const auto count=arm_->can_tx_frames();
  EXPECT_THROW(arm_->mit(output_),std::runtime_error);
  EXPECT_THROW(arm_->retain_mit(),std::runtime_error);
  EXPECT_THROW(arm_->mode("mit"),std::runtime_error);
  EXPECT_THROW(arm_->mode("hold"),std::runtime_error);
  EXPECT_THROW(arm_->power(false),std::runtime_error);
  EXPECT_THROW(arm_->grip(.01,1.),std::runtime_error);
  EXPECT_EQ(arm_->can_tx_frames(),count);
  physical_teach_.store(2);
  ASSERT_TRUE(eventually([&] { return !arm_->snapshot().physical_teach_active; }));
  EXPECT_TRUE(arm_->snapshot().physical_teach_pending);
  EXPECT_THROW(arm_->mit(output_),std::runtime_error);
  EXPECT_THROW(arm_->recover_physical_teach(0,[&] { arm_->mit(output_); }),std::runtime_error);
  const auto generation=arm_->snapshot().physical_teach_generation;
  arm_->recover_physical_teach(generation,[&] { arm_->mit(output_); });
  EXPECT_FALSE(arm_->snapshot().physical_teach_pending);
  EXPECT_EQ(arm_->can_tx_frames(),count+6);
  physical_teach_.store(1);
  ASSERT_TRUE(eventually([&] { return arm_->snapshot().physical_teach_generation==generation+1; }));
  physical_teach_.store(2);
  ASSERT_TRUE(eventually([&] { return !arm_->snapshot().physical_teach_active; }));
  const auto before_close=arm_->can_tx_frames();
  // Even a complete second cycle inside recovery invalidates its write permit.
  EXPECT_THROW(arm_->recover_physical_teach(generation+1,[&] {
    physical_teach_.store(1);
    if (!eventually([&] { return arm_->snapshot().physical_teach_active; })) throw std::runtime_error("fixture timeout");
    physical_teach_.store(2);
    if (!eventually([&] { return !arm_->snapshot().physical_teach_active; })) throw std::runtime_error("fixture timeout");
    arm_->mit(output_);
  }),std::runtime_error);
  EXPECT_EQ(arm_->can_tx_frames(),before_close);
  EXPECT_TRUE(arm_->snapshot().physical_teach_pending);
  arm_->close();
  EXPECT_EQ(arm_->can_tx_frames(),before_close);
}

TEST_F(StartupTransport, CommitContinuesHoldUntilExactOutputTransfer) {
  ready(); ASSERT_FALSE(HasFatalFailure());
  ASSERT_TRUE(eventually([&] {
    try { arm_->commit_controlled_startup(identity_); return true; }
    catch (const std::runtime_error &) { return false; }
  }));
  const auto count = arm_->can_tx_frames();
  std::this_thread::sleep_for(150ms); // Simulates slow interface construction.
  EXPECT_GE(arm_->can_tx_frames(), count + 60);
  EXPECT_EQ(arm_->controlled_startup_status().phase, Phase::Committed);
  EXPECT_THROW(arm_->mit(output_), std::runtime_error);
  auto changed = output_; changed.position[0] += .001;
  EXPECT_THROW(arm_->transfer_controlled_startup(identity_, changed), std::invalid_argument);
  ASSERT_TRUE(eventually([&] {
    try { arm_->transfer_controlled_startup(identity_, output_); return true; }
    catch (const std::runtime_error &) { return false; }
  })) << arm_->controlled_startup_status().failure;
  EXPECT_TRUE(arm_->controlled_startup_status().transferred);
  const auto transferred_count = arm_->can_tx_frames();
  EXPECT_NO_THROW(arm_->mit(output_));
  EXPECT_EQ(arm_->can_tx_frames(), transferred_count + 6);
  EXPECT_NO_THROW(arm_->transfer_controlled_startup(identity_, output_));
  EXPECT_EQ(arm_->can_tx_frames(), transferred_count + 6); // Lost response: no replay.
  EXPECT_THROW(arm_->cancel_controlled_startup(identity_), std::runtime_error);
  arm_->close();
  EXPECT_EQ(arm_->can_tx_frames(), transferred_count + 6); // No implicit drag/disable on shutdown.
  EXPECT_EQ(arm_->controlled_startup_status().phase, Phase::Uncertain);
}

TEST_F(StartupTransport, TransferredControllerStillRejectsForeignWriterAndCannotAutoResume) {
  ready(); ASSERT_FALSE(HasFatalFailure());
  ASSERT_TRUE(eventually([&] {
    try { arm_->commit_controlled_startup(identity_); return true; }
    catch (const std::runtime_error &) { return false; }
  }));
  ASSERT_TRUE(eventually([&] {
    try { arm_->transfer_controlled_startup(identity_, output_); return true; }
    catch (const std::runtime_error &) { return false; }
  }));
  ASSERT_TRUE(send(0x477, {}));
  ASSERT_TRUE(eventually([&] { return arm_->controlled_startup_status().phase == Phase::Uncertain; }));
  const auto count = arm_->can_tx_frames();
  EXPECT_THROW(arm_->mit(output_), std::runtime_error);
  EXPECT_THROW(arm_->mode("mit"), std::runtime_error);
  EXPECT_THROW(arm_->power(true), std::runtime_error);
  std::this_thread::sleep_for(40ms);
  EXPECT_THROW(arm_->retain_mit(), std::runtime_error);
  arm_->close();
  EXPECT_EQ(arm_->can_tx_frames(), count);
}
}  // namespace
}  // namespace piper_x_driver
