#include <gtest/gtest.h>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cerrno>
#include <cstdlib>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <poll.h>
#include <sys/socket.h>
#include <sys/syscall.h>
#include <sys/wait.h>
#include <signal.h>
#include <unistd.h>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/set_bool.hpp>

#include "piper_x_driver/can_protocol.hpp"
#include "piper_x_driver/configuration.hpp"
#include "piper_x_driver/controller.hpp"
#include "piper_x_driver/reference_friction.hpp"
#include "piper_x_driver/node.hpp"
#include "piper_x_driver/mit_shadow.hpp"
#include "piper_x_driver/firmware_linear_hold.hpp"
#include "piper_x_driver/mit_handoff.hpp"
#include "piper_x_driver/socketcan_arm.hpp"
#include "piper_x_interfaces/msg/cartesian_command.hpp"
#include "piper_x_interfaces/msg/joint_command.hpp"
#include "piper_x_interfaces/msg/mit_command.hpp"
#include "piper_x_interfaces/srv/calibrate_effector.hpp"
#include "piper_x_interfaces/srv/configure_arm.hpp"
#include "piper_x_interfaces/srv/enable.hpp"
#include "piper_x_interfaces/srv/set_mode.hpp"

namespace piper_x_driver {
namespace {

// These fixtures deliberately reuse driver service names. Never join a production domain,
// including when this executable is invoked directly rather than through CTest.
void require_isolated_ros() {
  const char * domain = std::getenv("ROS_DOMAIN_ID");
  const char * localhost = std::getenv("ROS_LOCALHOST_ONLY");
  if (!domain || std::string(domain) != "198" || !localhost || std::string(localhost) != "1") {
    throw std::runtime_error("Driver tests require ROS_DOMAIN_ID=198 ROS_LOCALHOST_ONLY=1");
  }
}

struct DatagramPair {
  int fd[2]{-1, -1};
  ~DatagramPair() {
    for (int socket : fd) if (socket >= 0) ::close(socket);
  }
};

class MockArm final : public ArmBackend {
public:
  explicit MockArm(std::string ch = "can0") : ch_(std::move(ch)) {
    pos_ = {{0.0, 0.5, -0.5, 0.0, 0.0, 0.0, 0.02}};
    status_ = ArmStatusFields{0, 0, 1, 0, 0, 0, 0};
  }

  std::string channel() const override { return ch_; }
  bool is_real_hardware() const override { return false; }
  bool is_powered() const override { return powered_; }
  uint64_t can_rx_updates() const override { return updates_; }

  Feedback snapshot() override {
    Feedback fb;
    fb.position = pos_;
    fb.status = status_;
    fb.enabled = enabled_;
    fb.age.fill(0.0);
    fb.age = ages_;
    fb.pose = Vec6{{0.2, 0.0, 0.2, 0.0, 0.0, 0.0}};
    fb.has_velocity_torque = true;
    fb.velocity = velocity_;
    fb.motor_age = motor_ages_;
    fb.motor_stamp = motor_stamps_;
    fb.motor_position = motor_position_;
    return fb;
  }

  void calibrate_effector() override {
    calls.emplace_back("calibrate_effector");
    pos_[6] = 0.0;
  }

  void power(bool en, double /*width*/) override {
    calls.emplace_back(en ? "power_on" : "power_off");
    powered_ = en;
    enabled_.fill(en);
    if (!en) {
      mode_ = "standby";
      mit_out_.reset();
    }
  }

  void mode(const std::string & name) override {
    calls.emplace_back("mode:" + name);
    mode_ = name;
    if (name == "drag" || name == "hold") {
      status_.ctrl_mode = 2;
      status_.teach_status = (name == "drag") ? 1 : 2;
      status_.mode_feedback = 0;
    } else if (name == "mit") {
      status_.ctrl_mode = 1;
      status_.teach_status = 0;
      status_.mode_feedback = 6;
    } else {
      // Match real arm_3/arm_4 firmware: standalone 0x151 without target frames
      // drops ctrl_mode back to 0 and keeps previous mode_feedback (e.g. 6).
      status_.ctrl_mode = 0;
      status_.teach_status = 0;
    }
  }

  void leave_drag() override {
    if (mode_ == "drag") {
      mode_ = "standby";
    }
  }

  void enter_drag() override {
    mode("drag");
    powered_ = false;
    mit_out_.reset();
  }

  int joint_stream_mode() const override { return stream_mode_; }

  void joints(const Vec6 & p, uint8_t /*speed*/) override {
    calls.emplace_back("joints");
    status_.ctrl_mode = 1;
    status_.mode_feedback = stream_mode_;
    for (size_t i = 0; i < 6; ++i) {
      if (stream_mode_ == 5 && motor_position_) {
        const double offset = pos_[i] - (*motor_position_)[i];
        pos_[i] = p[i] + offset; (*motor_position_)[i] = p[i];
      } else pos_[i] = p[i];
    }
  }

  void enter_joint_hold(const Vec6 & p, uint8_t speed) override {
    calls.emplace_back("joint_hold_entry");
    if (fail_joint_entry_) throw std::runtime_error("injected transport failure");
    joints(p, speed);
    mode_ = "joint";
  }

  void cartesian(const Vec6 & p, uint8_t /*speed*/, const std::string & m) override {
    calls.emplace_back("cartesian:" + m);
    status_.ctrl_mode = 1;
    status_.mode_feedback = (m == "point") ? 0 : 2;
    pose_ = p;
  }

  void mit(const MitTarget & cmd) override {
    calls.emplace_back("mit");
    mit_out_ = cmd;
    mit_history.push_back(cmd);
  }

  void retain_mit() override {
    if (!mit_out_.has_value()) {
      throw std::runtime_error("no mit output");
    }
    calls.emplace_back("retain_mit");
  }

  void grip(double w, double eff, bool) override {
    calls.emplace_back("grip");
    if (eff > 0.0) pos_[6] = w;
  }

  void close() override {}

  std::string ch_;
  std::array<double, 7> pos_{};
  Vec6 pose_{{0.2, 0.0, 0.2, 0.0, 0.0, 0.0}};
  Vec6 velocity_{};
  Vec6 motor_ages_{{-1., -1., -1., -1., -1., -1.}};
  Vec6 motor_stamps_{{-1., -1., -1., -1., -1., -1.}};
  std::optional<Vec6> motor_position_;
  std::array<double, 11> ages_{};
  bool fail_joint_entry_{false};
  int stream_mode_{1};
  std::array<bool, 7> enabled_{{false, false, false, false, false, false, false}};
  ArmStatusFields status_{};
  bool powered_{false};
  std::string mode_{"standby"};
  std::optional<MitTarget> mit_out_;
  std::vector<MitTarget> mit_history;
  uint64_t updates_{1};
  std::vector<std::string> calls;
};

TEST(PiperXDriverCppTest, ExplicitJointStiffnessLimitsKeepDefaultsAndWireScaling) {
  MockArm arm; double now = 1.;
  arm.enabled_.fill(true); arm.motor_ages_.fill(0.);
  arm.status_ = ArmStatusFields{1, 0, 6, 2, 0, 0, 0};
  for (const Vec6 limits : {DEFAULT_JOINT_STIFFNESS_LIMITS,
                            Vec6{{750., 500., 600., 500., 500., 500.}}}) {
    Controller control(arm, [&] { return now; }, std::nullopt, 0., std::nullopt,
      0., std::nullopt, .05, .02, 5., 0., .08, 3., 0.,
      Vec6{{100., 100., 100., 30., 10., 10.}}, Vec6{{5., 5., 5., 1., 1., 1.}}, limits);
    EXPECT_EQ(control.stiffness_limits(), limits);
    control.position_hold_on_timeout = true;
    control.start_mit();
    auto command = *control.mit_target;
    command.kp.fill(1000.);
    now += .01; control.mit(command); control.watchdog(false);
    EXPECT_EQ(control.mit_target->kp, limits);
    EXPECT_EQ(control.applied_kp, limits);
    const auto frames = encode_mit_command(*arm.mit_out_);
    for (size_t j = 0; j < 6; ++j) {
      const auto & frame = frames[j];
      const double decoded = (((frame.data[3] & 15) << 8) | frame.data[4]) * MIT_KP_LSB[j];
      EXPECT_NEAR(decoded, limits[j], MIT_KP_LSB[j]);
    }
    command.kp.fill(300.);
    command.position[0] += .02;  // Adaptive gain is strongest near the target.
    control.adaptive_stiffness_scale_val = 20.;
    control.adaptive_stiffness_scale_applied = 20.;
    now += .01; control.mit(command); control.watchdog(false);
    EXPECT_DOUBLE_EQ(control.applied_kp[0], limits[0]);
  }
}

TEST(PiperXDriverCppTest, JointStiffnessLimitValidationRejectsBeforeActuation) {
  for (size_t j = 0; j < 6; ++j) {
    auto limits = DEFAULT_JOINT_STIFFNESS_LIMITS;
    limits[j] = EXPERIMENTAL_JOINT_STIFFNESS_CEILINGS[j] + 1.;
    EXPECT_THROW(validate_joint_stiffness_limits(limits), std::invalid_argument);
    limits[j] = 0.;
    EXPECT_THROW(validate_joint_stiffness_limits(limits), std::invalid_argument);
    limits[j] = std::numeric_limits<double>::quiet_NaN();
    EXPECT_THROW(validate_joint_stiffness_limits(limits), std::invalid_argument);
  }
  MockArm arm;
  EXPECT_THROW((Controller(arm, [] { return 1.; }, std::nullopt, 0., std::nullopt,
    0., std::nullopt, .05, .02, 5., 0., .08, 3., 0.,
    Vec6{{600., 100., 100., 30., 10., 10.}}, Vec6{{5., 5., 5., 1., 1., 1.}})), std::invalid_argument);
  EXPECT_TRUE(arm.calls.empty());
}

TEST(PiperXDriverCppTest, StartupComputationMatchesProductionCompensationWithoutAnyWrite) {
  MockArm passive, ordinary;
  passive.enabled_.fill(true); ordinary.enabled_.fill(true);
  passive.motor_ages_.fill(0.); ordinary.motor_ages_.fill(0.);
  passive.status_ = ordinary.status_ = ArmStatusFields{2, 0, 6, 2, 0, 0, 0};
  double now = 1.;
  const Vec6 kp{{17., 16., 15., 4., 3., 3.}}, kd{{6., 6., 3., .6, .4, .1}};
  Controller preview(passive, [&] { return now; }, std::nullopt, 1., std::nullopt,
    0., std::nullopt, .05, .02, 5., 0., .08, 3., 0., kp, kd);
  Controller standard(ordinary, [&] { return now; }, std::nullopt, 1., std::nullopt,
    0., std::nullopt, .05, .02, 5., 0., .08, 3., 0., kp, kd);
  standard.position_hold_on_timeout = true;
  standard.start_mit();
  const auto candidate = preview.prepare_startup_hold();
  EXPECT_TRUE(passive.calls.empty());
  EXPECT_FALSE(preview.mit_target);
  ASSERT_TRUE(ordinary.mit_out_);
  EXPECT_TRUE(detail::same_mit_frames(encode_mit_command(candidate), encode_mit_command(*ordinary.mit_out_)));
  EXPECT_GT(std::abs(candidate.gravity_offset[1]), .001);
  for (size_t i = 0; i < 6; ++i) {
    EXPECT_NEAR(candidate.position[i] - candidate.gravity_offset[i], passive.pos_[i], 1e-12);
  }
  ControllerReconfigureArgs update; update.gravity_scale = 0.;
  EXPECT_THROW(preview.reconfigure(update), std::runtime_error);
  EXPECT_THROW(preview.prepare_startup_hold(), std::runtime_error);
  EXPECT_THROW(preview.initialize_verified_startup_hold(), std::runtime_error);
  EXPECT_TRUE(passive.calls.empty());
  passive.status_.ctrl_mode = 1; passive.status_.mode_feedback = 6;
  passive.mit_out_ = candidate; // Native transaction already verified this output.
  preview.initialize_verified_startup_hold();
  EXPECT_TRUE(passive.calls.empty());
  now += .005;
  preview.watchdog(false);
  ASSERT_EQ(passive.calls, std::vector<std::string>{"retain_mit"});
  now += .005;
  preview.watchdog(false);
  ASSERT_EQ(passive.calls, (std::vector<std::string>{"retain_mit", "mit"}));
  EXPECT_TRUE(detail::same_mit_frames(encode_mit_command(candidate), encode_mit_command(*passive.mit_out_)));
  for (size_t i = 0; i < 6; ++i) EXPECT_EQ(preview.mit_target->position[i], passive.pos_[i]);
  passive.calls.clear(); passive.status_.ctrl_mode = 2;
  EXPECT_THROW(preview.watchdog(false), std::runtime_error);
  EXPECT_TRUE(preview.startup_faulted());
  passive.status_.ctrl_mode = 1;
  EXPECT_THROW(preview.watchdog(false), std::runtime_error);
  EXPECT_TRUE(passive.calls.empty()); // No automatic regain, mode switch or retry.
}

TEST(PiperXDriverCppTest, StartupCalculationRejectsBadMeasurementsWithoutActuation) {
  for (const std::string fault : {"stale", "moving", "teaching", "disabled"}) {
    MockArm arm; double now = 1.;
    arm.enabled_.fill(true); arm.motor_ages_.fill(0.);
    arm.status_ = ArmStatusFields{2, 0, 6, 2, 0, 0, 0};
    if (fault == "stale") arm.motor_ages_[0] = .2;
    if (fault == "moving") arm.velocity_[1] = .1;
    if (fault == "teaching") arm.status_.teach_status = 4;
    if (fault == "disabled") arm.enabled_[2] = false;
    Controller control(arm, [&] { return now; }, std::nullopt, 1., std::nullopt,
      0., std::nullopt, .05, .02, 5., 0., .08, 3., 0.,
      Vec6{{17., 16., 15., 4., 3., 3.}}, Vec6{{6., 6., 3., .6, .4, .1}});
    EXPECT_THROW(control.prepare_startup_hold(), std::exception) << fault;
    EXPECT_TRUE(arm.calls.empty()) << fault;
  }
}

TEST(PiperXDriverCppTest, RecoveryComputationRequiresExplicitExistingMitIntentAndNeverWrites) {
  MockArm arm; double now = 1.;
  arm.enabled_.fill(true); arm.motor_ages_.fill(0.);
  arm.status_ = ArmStatusFields{1, 0, 6, 2, 0, 0, 0};
  Controller control(arm, [&] { return now; }, std::nullopt, 1., std::nullopt,
    0., std::nullopt, .05, .02, 5., 0., .08, 3., 0.,
    Vec6{{17., 16., 15., 4., 3., 3.}}, Vec6{{6., 6., 3., .6, .4, .1}});
  EXPECT_THROW(control.prepare_startup_hold(), std::runtime_error);
  const auto output = control.prepare_startup_hold(true);
  EXPECT_TRUE(arm.calls.empty());
  EXPECT_FALSE(control.mit_target);
  for (size_t i = 0; i < 6; ++i) {
    EXPECT_NEAR(output.position[i] - output.gravity_offset[i], arm.pos_[i], 1e-12);
    EXPECT_EQ(output.velocity[i], 0.);
  }
}

TEST(PiperXDriverCppTest, StartupUsesMotorCoordinatesDespiteJointEncoderOffset) {
  MockArm arm; double now = 1.;
  arm.enabled_.fill(true); arm.motor_ages_.fill(0.);
  arm.status_ = ArmStatusFields{1, 0, 6, 2, 0, 0, 0};
  arm.motor_position_ = Vec6{{.003, .498, -.508, .005, -.004, .001}};
  Controller control(arm, [&] { return now; }, std::nullopt, 1., std::nullopt,
    0., std::nullopt, .05, .02, 5., 0., .08, 3., 0.,
    Vec6{{17., 16., 15., 4., 3., 3.}}, Vec6{{6., 6., 3., .6, .4, .1}});
  const auto output = control.prepare_startup_hold(true);
  EXPECT_TRUE(arm.calls.empty());
  for (size_t i = 0; i < 6; ++i) {
    EXPECT_NEAR(output.position[i] - output.gravity_offset[i], (*arm.motor_position_)[i], 1e-12);
    EXPECT_EQ(output.velocity[i], 0.);
  }
  arm.mit_out_ = output;
  EXPECT_NO_THROW(control.initialize_verified_startup_hold());
  now += .005; control.watchdog(false);
  now += .005; control.watchdog(false);
  EXPECT_TRUE(detail::same_mit_frames(encode_mit_command(output), encode_mit_command(*arm.mit_out_)));
  EXPECT_EQ(control.mit_target->position, *arm.motor_position_);
}

TEST(PiperXDriverCppTest, MotorReferenceDoesNotTurnEncoderOffsetIntoStictionTorque) {
  MockArm arm; double now = 1.;
  arm.enabled_.fill(true); arm.motor_ages_.fill(0.);
  arm.status_ = ArmStatusFields{1, 0, 6, 2, 0, 0, 0};
  arm.motor_position_ = Vec6{{.02, .498, -.508, .005, -.004, .001}};
  JointFrictionModel friction; friction.fc = .2; friction.fs = .4;
  ArmFrictionModel model; model.joints[1] = friction;
  for (bool motor_reference : {false, true}) {
    Controller control(arm, [&] { return now; }, std::nullopt, 0., std::nullopt,
      1., model, .05, .02, 5., 0., .08, 3., 0.,
      Vec6{{17., 16., 15., 4., 3., 3.}}, Vec6{{6., 6., 3., .6, .4, .1}});
    control.mit_motor_position_reference = motor_reference;
    const auto output = control.prepare_startup_hold(true);
    if (motor_reference) EXPECT_NEAR(output.torque[0], 0., 1e-12);
    else EXPECT_GT(output.torque[0], .01);
    EXPECT_TRUE(arm.calls.empty());
  }
}

TEST(PiperXDriverCppTest, TargetVelocityFrictionDoesNotAmplifyStationaryAxisSpeedNoise) {
  MockArm arm; double now = 1.;
  arm.enabled_.fill(true); arm.motor_ages_.fill(0.);
  arm.status_ = ArmStatusFields{1, 0, 6, 2, 0, 0, 0};
  arm.motor_position_ = Vec6{{0., .5, -.5, 0., 0., 0.}};
  JointFrictionModel friction; friction.fc = .2; friction.fs = .4;
  ArmFrictionModel model; model.joints[1] = friction;
  for (bool target_velocity : {false, true}) {
    Controller control(arm, [&] { return now; }, std::nullopt, 0., std::nullopt,
      1., model, 0., .02, 5., 0., .08, 3., 0.,
      Vec6{{17., 16., 15., 4., 3., 3.}}, Vec6{{6., 6., 3., .6, .4, .1}});
    control.mit_motor_position_reference = true;
    control.mit_target_velocity_friction = target_velocity;
    control.mit_velocity_reference_only = target_velocity;
    arm.velocity_.fill(0.);
    control.position_hold_on_timeout = true;
    control.start_mit();
    auto command = *control.mit_target;
    arm.velocity_[0] = .08;  // Inject only after entry, with a stationary target.
    now += .01; control.mit(command); control.watchdog(false);
    const auto output = *arm.mit_out_;
    if (target_velocity) EXPECT_NEAR(output.torque[0], 0., 1e-12);
    else EXPECT_GT(output.torque[0], .1);
    command.velocity[0] = .03;
    now += .01; control.mit(command); control.watchdog(false);
    EXPECT_GT(arm.mit_out_->torque[0], .1);
    if (target_velocity) EXPECT_EQ(arm.mit_out_->velocity, Vec6{});
    else EXPECT_DOUBLE_EQ(arm.mit_out_->velocity[0], .03);
    command.velocity.fill(0.); command.position[0] += .003;
    now += .01; control.mit(command); control.watchdog(false);
    if (target_velocity) EXPECT_NEAR(arm.mit_out_->torque[0], 0., 1e-12);
  }
}

TEST(PiperXDriverCppTest, ReferenceFrictionVelocityAttenuationOnlyRemovesDrivingEffort) {
  Vec6 margins{}; margins[3] = .02;
  for (double direction : {-1., 1.}) {
    Vec6 torque{}, reference{}, velocity{}, ages{};
    torque.fill(direction*.2); reference.fill(direction*.03);
    for (const auto & point : {std::pair{.02,1.}, {.03,1.}, {.04,.5}, {.05,0.}, {.2,0.}}) {
      velocity.fill(direction*point.first);
      const auto gain = reference_friction_velocity_gains(torque, reference, velocity, margins, ages, true);
      EXPECT_NEAR(gain[3], point.second, 1e-12);
      for (size_t j : {0u,1u,2u,4u,5u}) EXPECT_DOUBLE_EQ(gain[j], 1.);
      EXPECT_LE(torque[3]*gain[3]*velocity[3], torque[3]*velocity[3]+1e-12);
    }
    torque[3] *= -1.; velocity.fill(direction*.2);
    EXPECT_DOUBLE_EQ(reference_friction_velocity_gains(torque,reference,velocity,margins,ages,true)[3], 1.);
  }
  for (double invalid : {-.001,.0009,.1001,std::numeric_limits<double>::quiet_NaN()}) {
    margins[3]=invalid;
    EXPECT_THROW(validate_reference_friction_velocity_margin(margins), std::invalid_argument);
  }
}

TEST(PiperXDriverCppTest, ReferenceFrictionVelocityAttenuationUsesFreshSelectedMotorOnly) {
  Vec6 margins{}, reference{}, torque{}, measured{}, ages{};
  margins[3]=.02; reference[3]=.03; torque[3]=.2; measured[3]=.04;
  ages[0]=.1;  // An unselected axis retains its original freshness contract.
  EXPECT_NEAR(reference_friction_velocity_gains(torque,reference,measured,margins,ages,true)[3], .5, 1e-12);
  for (double age : {-.001,.030001,std::numeric_limits<double>::infinity()}) {
    ages[3]=age;
    EXPECT_THROW(reference_friction_velocity_gains(torque,reference,measured,margins,ages,true), std::runtime_error);
  }
  ages[3]=0.;
  EXPECT_THROW(reference_friction_velocity_gains(torque,reference,measured,margins,ages,false), std::runtime_error);
  reference[3]=0.; ages[3]=.1;
  EXPECT_DOUBLE_EQ(reference_friction_velocity_gains(torque,reference,measured,margins,ages,false)[3],1.);
  margins.fill(0.); reference[3]=.03;
  EXPECT_DOUBLE_EQ(reference_friction_velocity_gains(torque,reference,measured,margins,ages,false)[3],1.);
}

TEST(PiperXDriverCppTest, ReferenceFrictionVelocityAttenuationNativeOutputAndTimeoutReset) {
  MockArm arm; double now=1.;
  arm.enabled_.fill(true); arm.motor_ages_.fill(0.);
  arm.status_=ArmStatusFields{1,0,6,2,0,0,0};
  arm.motor_position_=Vec6{{0.,.5,-.5,0.,0.,0.}};
  JointFrictionModel friction;friction.fc=.2;friction.fs=.4;
  ArmFrictionModel model;model.joints[1]=friction;model.joints[4]=friction;
  Controller control(arm,[&]{return now;},std::nullopt,0.,std::nullopt,1.,model,
    0.,.02,5.,0.,.08,3.,0.,Vec6{{17.,16.,15.,4.,3.,3.}},Vec6{{6.,6.,3.,.6,.4,.1}});
  control.mit_motor_position_reference=true;control.mit_target_velocity_friction=true;
  control.mit_velocity_reference_only=true;control.position_hold_on_timeout=true;
  control.start_mit();auto command=*control.mit_target;
  command.velocity[0]=command.velocity[3]=.03;arm.velocity_[3]=.04;
  now+=.01;control.mit(command);control.watchdog(false);const auto before=*arm.mit_out_;
  Vec6 margins{};margins[3]=.02;control.set_reference_friction_velocity_margin(margins);
  control.set_reference_friction_velocity_attenuation(true);
  now+=.01;control.mit(command);control.watchdog(false);
  EXPECT_EQ(arm.mit_out_->position,before.position);EXPECT_EQ(arm.mit_out_->velocity,before.velocity);
  EXPECT_EQ(arm.mit_out_->kp,before.kp);EXPECT_EQ(arm.mit_out_->kd,before.kd);
  EXPECT_NEAR(arm.mit_out_->torque[3],before.torque[3]*.5,1e-12);
  EXPECT_NEAR(arm.mit_out_->torque[0],before.torque[0],1e-12);
  EXPECT_NEAR(control.reference_friction_velocity_gain()[3],.5,1e-12);
  const auto count=arm.mit_history.size();arm.motor_ages_[3]=.04;
  now+=.01;control.mit(command);EXPECT_THROW(control.watchdog(false),std::invalid_argument);
  EXPECT_EQ(arm.mit_history.size(),count);EXPECT_FALSE(control.mit_ready);
  EXPECT_NE(control.hold_reason.find("30 ms"),std::string::npos);
  EXPECT_FALSE(control.reference_friction_velocity_attenuation_active());
  arm.motor_ages_[3]=0.;control.set_reference_friction_velocity_attenuation(true);
  now+=.01;control.mit(command);control.watchdog(false);
  now+=.3;control.watchdog(false);
  EXPECT_FALSE(control.reference_friction_velocity_attenuation_active());
  EXPECT_EQ(control.reference_friction_velocity_gain(),(Vec6{{1.,1.,1.,1.,1.,1.}}));
  EXPECT_EQ(control.mit_target->velocity,Vec6{});
}

TEST(PiperXDriverCppTest, PositionHoldTimeoutKeepsPositionWithoutModeSwitch) {
  MockArm arm;
  double now = 0.0;
  const Vec6 kp{{17.0, 16.0, 15.0, 4.0, 3.0, 3.0}};
  const Vec6 kd{{6.0, 6.0, 3.0, 0.6, 0.4, 0.1}};
  Controller ctrl(arm, [&] { return now; }, std::nullopt, 1.0, std::nullopt,
                  0.0, std::nullopt, 0.05, 0.02, 5.0, 0.0, 0.08, 3.0, 0.0, kp, kd);
  ctrl.position_hold_on_timeout = true;
  ctrl.start_mit();
  ASSERT_TRUE(ctrl.mit_target.has_value());
  const auto startup = ctrl.mit_target->position;
  arm.pos_[1] += 0.02;
  now = 1.0;
  ctrl.watchdog(false);
  EXPECT_EQ(ctrl.mit_target->position, startup);

  MitTarget command = *ctrl.mit_target;
  command.position[0] += 0.01;
  command.velocity.fill(0.1);
  command.torque.fill(0.2);
  arm.calls.clear();
  for (double invalid : {-0.1, 1.1, std::numeric_limits<double>::quiet_NaN()}) {
    command.position_quantization_compensation_scale = invalid;
    EXPECT_THROW(ctrl.mit(command), std::invalid_argument);
    EXPECT_TRUE(arm.calls.empty());
  }
  command.position_quantization_compensation_scale = .5;
  command.position_quantization_compensation_mask = 0x40;
  EXPECT_THROW(ctrl.mit(command), std::invalid_argument);
  EXPECT_TRUE(arm.calls.empty());
  command.position_quantization_compensation_mask = 1u << 3;
  ctrl.mit(command);
  ctrl.watchdog(false);
  EXPECT_EQ(arm.mit_out_->position_quantization_compensation_scale, .5);
  EXPECT_EQ(arm.mit_out_->position_quantization_compensation_mask, 1u << 3);
  const auto gravity_before = ctrl.gravity;
  arm.calls.clear();
  arm.pos_[2] -= 0.03;
  now += 1.0;
  ctrl.watchdog(false);
  ASSERT_TRUE(arm.mit_out_.has_value());
  EXPECT_EQ(ctrl.mit_target->position, command.position);
  EXPECT_EQ(ctrl.mit_target->kp, command.kp);
  EXPECT_EQ(ctrl.mit_target->kd, command.kd);
  EXPECT_EQ(arm.mit_out_->velocity, Vec6{});
  EXPECT_EQ(ctrl.mit_target->torque, Vec6{});
  EXPECT_EQ(arm.mit_out_->position_quantization_compensation_scale, 0.);
  EXPECT_NE(ctrl.gravity, gravity_before);
  EXPECT_EQ(arm.calls, std::vector<std::string>{"mit"});
  now += 10.0;
  ctrl.watchdog(false);
  EXPECT_EQ(ctrl.mit_target->position, command.position);
  command.position[0] += 0.01;
  ctrl.mit(command);
  ctrl.watchdog(false);
  EXPECT_EQ(arm.mit_out_->velocity, command.velocity);
}

TEST(PiperXDriverCppTest, PositionQuantizationCompensationPreservesWordsAndEquivalentSpringTorque) {
  // Decode the wire independently: full compensation should recover the
  // pre-quantization spring force to within one feedforward-torque LSB.
  for (double position : {-.712345, 0., .123456, 1.234567}) {
    for (double kp : {0., 45., 240., 350., 500.}) {
      MitTarget command;
      command.position.fill(position); command.kp.fill(kp); command.kd.fill(1.);
      command.torque.fill(.073);
      const auto baseline = encode_mit_command(command);
      command.position_quantization_compensation_scale = 1.;
      const auto compensated = encode_mit_command(command);
      command.position_quantization_compensation_mask = 1u << 3;
      const auto selected = encode_mit_command(command);
      for (size_t j = 0; j < 6; ++j)
        EXPECT_EQ(selected[j].data, j == 3 ? compensated[j].data : baseline[j].data);
      command.position_quantization_compensation_scale = 0.;
      const auto disabled = encode_mit_command(command);
      for (size_t j = 0; j < 6; ++j) EXPECT_EQ(disabled[j].data, baseline[j].data);
      command.position_quantization_compensation_mask = 0x40;
      EXPECT_THROW(encode_mit_command(command), std::invalid_argument);
      for (size_t j = 0; j < 6; ++j) {
        const auto & b = baseline[j].data;
        const auto & c = compensated[j].data;
        for (size_t k = 0; k < 6; ++k) EXPECT_EQ(b[k], c[k]);
        EXPECT_EQ(b[6] & 0xf0, c[6] & 0xf0);
        const double wire_q = ((c[0] << 8) | c[1]) * 25. / 65535. - 12.5;
        const double wire_kp = ((c[3] & 15) << 8 | c[4]) * 500. / 4095. * MIT_GAIN_SCALE[j];
        const double wire_tau = (((c[6] & 15) << 8 | c[7]) * 32. / 4095. - 16.) * JOINT_TORQUE_C[j];
        const double loss = wire_kp * (position - wire_q);
        EXPECT_GE(loss, -1e-10);
        EXPECT_LE(loss, wire_kp * 25. / 65535. + 1e-10);
        EXPECT_NEAR(wire_tau - loss, .073, 32. * JOINT_TORQUE_C[j] / 4095. + 1e-10);
        if (kp == 0.) EXPECT_EQ(b, c);
      }
    }
  }
}

TEST(PiperXDriverCppTest, PositionQuantizationCompensationRetainsBoundsAndGravityMapping) {
  MitTarget command;
  command.kp.fill(500.); command.kd.fill(1.);
  command.position_quantization_compensation_scale = 1.;
  for (double torque : {-100., 100.}) {
    command.torque.fill(torque);
    const auto frames = encode_mit_command(command);
    for (const auto & f : frames)
      EXPECT_EQ(((f.data[6] & 15) << 8) | f.data[7], torque > 0. ? 4095 : 0);
  }
  command.torque.fill(0.);
  for (double position : {-100., 100.}) {
    command.position.fill(position);
    const auto bounded = encode_mit_command(command);
    command.position.fill(std::clamp(position, -12.5, 12.5));
    EXPECT_TRUE(detail::same_mit_frames(bounded, encode_mit_command(command)));
  }
  command.position.fill(.723456); command.gravity_offset.fill(.123456);
  const auto compensated = encode_mit_command(command);
  command.position_quantization_compensation_scale = 0.;
  const auto baseline = encode_mit_command(command);
  for (size_t j = 0; j < 6; ++j) {
    const auto & b = baseline[j].data; const auto & c = compensated[j].data;
    const double wire_kp = ((c[3] & 15) << 8 | c[4]) * 500. / 4095. * MIT_GAIN_SCALE[j];
    const double wire_q = ((c[0] << 8) | c[1]) * 25. / 65535. - 12.5;
    const double tau = (((c[6] & 15) << 8 | c[7]) * 32. / 4095. - 16.) * JOINT_TORQUE_C[j];
    // At nominal q=.6, gravity from offset contributes exactly Kp*offset.
    EXPECT_NEAR(wire_kp * (wire_q - .6) + tau, 500. * .123456,
                32. * JOINT_TORQUE_C[j] / 4095. + 1e-10);
    for (size_t k = 0; k < 6; ++k) EXPECT_EQ(b[k], c[k]);
  }
}

TEST(PiperXDriverCppTest, JointStreamTimeoutRetainsTargetAndRequiresExplicitRecovery) {
  MockArm arm;
  arm.pos_ = {{.1, .5, -.5, .2, .2, .2, .02}};
  double now = 0.0;
  const Vec6 kp{{17, 16, 15, 4, 3, 3}}, kd{{6, 6, 3, .6, .4, .1}};
  Controller ctrl(arm, [&] { return now; }, std::nullopt, 1, std::nullopt,
                  0, std::nullopt, .05, .02, 5, 0, .08, 3, 0, kp, kd);
  ctrl.position_hold_on_timeout = true;
  ctrl.start_mit();
  ASSERT_TRUE(ctrl.mit_target.has_value());
  const auto original = ctrl.mit_target->position;
  arm.pos_[0] += .003;  // A measured holding error must not seed an old target.
  arm.calls.clear();
  ctrl.set_mode("joint_stream");
  EXPECT_DOUBLE_EQ((*ctrl.joint_stream_target)[0], arm.pos_[0]);
  EXPECT_NE(*ctrl.joint_stream_target, original);
  EXPECT_EQ(arm.calls.front(), "joint_hold_entry");
  EXPECT_EQ(std::count(arm.calls.begin(), arm.calls.end(), "power_on"), 0);
  ctrl.watchdog(false);
  ASSERT_TRUE(ctrl.joint_stream_ready);
  auto target = *ctrl.joint_stream_target;
  target[1] += .002;
  ctrl.joints(target, 2);
  arm.pos_[1] -= .001;  // Feedback drift does not move the held target.
  arm.calls.clear();
  now += .201;
  ctrl.watchdog(false);
  EXPECT_TRUE(ctrl.joint_stream_latched);
  EXPECT_EQ(*ctrl.joint_stream_target, target);
  EXPECT_TRUE(arm.calls.empty());
  EXPECT_THROW(ctrl.joints(target, 2), std::invalid_argument);
  ctrl.set_mode("joint_stream");
  EXPECT_FALSE(ctrl.joint_stream_latched);
  EXPECT_DOUBLE_EQ((*ctrl.joint_stream_target)[1], arm.pos_[1]);
  ctrl.set_mode("joint_stream_hold");
  EXPECT_THROW(ctrl.joints(*ctrl.joint_stream_target, 1), std::invalid_argument);
  EXPECT_THROW(ctrl.set_mode("mit", true), std::invalid_argument);
  MitTarget restore = *ctrl.mit_target;
  ctrl.mit(restore);  // Explicit fresh target, not an automatic mode fallback.
  EXPECT_NO_THROW(ctrl.set_mode("mit", true));
  EXPECT_EQ(ctrl.mode, "mit");
}

TEST(PiperXDriverCppTest, JointStreamRejectsUnsafeCommandsAndForeignControlWithoutWriting) {
  MockArm arm;
  arm.pos_ = {{.1, .5, -.5, .2, .2, .2, .02}};
  double now = 0.0;
  const Vec6 kp{{17, 16, 15, 4, 3, 3}}, kd{{6, 6, 3, .6, .4, .1}};
  Controller ctrl(arm, [&] { return now; }, std::nullopt, 1, std::nullopt,
                  0, std::nullopt, .05, .02, 5, 0, .08, 3, 0, kp, kd);
  ctrl.position_hold_on_timeout = true;
  ctrl.start_mit();
  arm.velocity_[0] = .02;
  arm.calls.clear();
  EXPECT_THROW(ctrl.set_mode("joint_stream"), std::invalid_argument);
  EXPECT_TRUE(arm.calls.empty());
  arm.velocity_[0] = 0;
  arm.pos_[4] = 0;
  EXPECT_THROW(ctrl.set_mode("joint_stream"), std::invalid_argument);
  EXPECT_TRUE(arm.calls.empty());
  arm.pos_[4] = .2;
  auto moving = *ctrl.mit_target;
  moving.velocity[0] = .1;  // Stationary feedback alone does not mean a held command.
  ctrl.mit(moving);
  EXPECT_THROW(ctrl.set_mode("joint_stream"), std::invalid_argument);
  EXPECT_TRUE(arm.calls.empty());
  moving.velocity[0] = 0;
  moving.kp[0] = 0;
  ctrl.mit(moving);
  EXPECT_THROW(ctrl.set_mode("joint_stream"), std::invalid_argument);
  EXPECT_TRUE(arm.calls.empty());
  moving.kp[0] = kp[0];
  ctrl.mit(moving);
  ctrl.set_mode("joint_stream");
  auto bad = *ctrl.joint_stream_target;
  bad[1] += .006;
  arm.calls.clear();
  EXPECT_THROW(ctrl.joints(bad, 1), std::invalid_argument);
  EXPECT_TRUE(ctrl.joint_stream_latched);
  EXPECT_TRUE(arm.calls.empty());
  // An old MIT target with the same clock value is still an old command.
  EXPECT_THROW(ctrl.set_mode("mit", true), std::invalid_argument);
  ctrl.set_mode("joint_stream");
  EXPECT_NO_THROW(ctrl.joints(*ctrl.joint_stream_target, 10));
  EXPECT_NO_THROW(ctrl.joints(*ctrl.joint_stream_target, 20));
  EXPECT_THROW(ctrl.joints(*ctrl.joint_stream_target, 21), std::invalid_argument);
  ctrl.set_mode("joint_stream");
  now += 1.01;  // A missed watchdog tick must not allow a late first command.
  EXPECT_THROW(ctrl.joints(*ctrl.joint_stream_target, 1), std::invalid_argument);
  EXPECT_TRUE(ctrl.joint_stream_latched);
  ctrl.set_mode("joint_stream");
  ctrl.watchdog(false);
  arm.status_.ctrl_mode = 2;
  arm.status_.teach_status = 1;
  arm.calls.clear();
  ctrl.watchdog(false);
  EXPECT_TRUE(ctrl.joint_stream_latched);
  EXPECT_FALSE(ctrl.joint_stream_ready);
  EXPECT_TRUE(arm.calls.empty());  // Never force MIT or joint after takeover.
  EXPECT_THROW(ctrl.set_mode("joint_stream"), std::invalid_argument);
}

TEST(PiperXDriverCppTest, FixedBoundedJointHoldAdoptionPreservesPreloadAndOrdinaryGate) {
  MockArm arm;
  arm.pos_ = {{.1,.5,-.5,.2,.2,.2,.02}};
  arm.motor_position_ = Vec6{{.098,.485,-.508,.202,.199,.201}};
  arm.power(true,.02); arm.motor_ages_.fill(.005);
  arm.velocity_[0] = .03; arm.velocity_[3] = .1;
  double now=1.;
  const Vec6 kp{{17,16,15,4,3,3}}, kd{{6,6,3,.6,.4,.1}};
  Controller ctrl(arm,[&]{return now;},std::nullopt,1,std::nullopt,
                  0,std::nullopt,.05,.02,5,0,.08,3,0,kp,kd);
  detail::JointHoldObservation observation;
  for (int i=0;i<=13;++i) {
    now=1.+i*.01; arm.motor_stamps_.fill(100.+i*.01);
    observation.observe(arm.snapshot(),now);
  }
  ASSERT_TRUE(observation.complete());
  arm.calls.clear();
  EXPECT_THROW(ctrl.set_mode("joint_stream"),std::invalid_argument);
  EXPECT_TRUE(arm.calls.empty());
  EXPECT_NO_THROW(ctrl.adopt_bounded_joint_hold(observation));
  EXPECT_EQ(arm.calls,(std::vector<std::string>{"joint_hold_entry","joints"}));
  EXPECT_EQ((*ctrl.joint_stream_target)[3],arm.pos_[3]);
  EXPECT_FALSE(ctrl.mit_target.has_value());
}

TEST(PiperXDriverCppTest, BoundedJointHoldRejectsChangedIncompleteAndExpiredEvidence) {
  Feedback sample;
  sample.position=std::array<double,7>{{.1,.5,-.5,.2,.2,.2,.02}};
  sample.motor_position=Vec6{{.1,.5,-.5,.2,.2,.2}};
  sample.status=ArmStatusFields{1,0,1,0,0,0,0};
  sample.enabled.fill(true); sample.age.fill(.005); sample.motor_age.fill(.005);
  sample.has_velocity_torque=true; sample.motor_stamp.fill(100.);
  detail::JointHoldObservation duplicates;
  for (int i=0;i<=13;++i) duplicates.observe(sample,1.+i*.01);
  EXPECT_FALSE(duplicates.complete());
  for (const std::string bad : {"motor","firmware","speed","mode","owner","disabled",
       "teaching","stale","zero","offset","timestamp","nan","status","gap","generation"}) {
    detail::JointHoldObservation observation;
    auto current=sample; observation.observe(current,1.);
    current.motor_stamp.fill(100.01);
    if(bad=="motor") (*current.motor_position)[3]+=.002;
    if(bad=="firmware") (*current.position)[3]+=.00006;
    if(bad=="speed") current.velocity[3]=.231;
    if(bad=="mode") current.status->mode_feedback=6;
    if(bad=="owner") current.status->ctrl_mode=2;
    if(bad=="disabled") current.enabled[3]=false;
    if(bad=="teaching") current.physical_teach_pending=true;
    if(bad=="stale") current.motor_age[3]=.026;
    if(bad=="zero") (*current.position)[3]=.005;
    if(bad=="offset") (*current.position)[3]+=.051;
    if(bad=="timestamp") current.motor_stamp[3]=-1.;
    if(bad=="nan") current.velocity[3]=NAN;
    if(bad=="status") current.status->err_code=1;
    if(bad=="generation") ++current.physical_teach_generation;
    EXPECT_THROW(observation.observe(current,bad=="gap"?1.03:1.01),std::invalid_argument) << bad;
  }
  detail::JointHoldObservation valid;
  for(int i=0;i<=13;++i) {sample.motor_stamp.fill(100.+i*.01);valid.observe(sample,1.+i*.01);}
  EXPECT_NO_THROW(valid.require_current(sample,1.14));
  EXPECT_THROW(valid.require_current(sample,1.16),std::invalid_argument);
  (*sample.motor_position)[3]+=.002;
  EXPECT_THROW(valid.require_current(sample,1.14),std::invalid_argument);
}

TEST(PiperXDriverCppTest, RecentJointHoldUsesEntireFixedWindowWithoutWaiting) {
  Feedback sample;
  sample.position=std::array<double,7>{{.1,.5,-.5,.2,.2,.2,.02}};
  sample.motor_position=Vec6{{.1,.5,-.5,.2,.2,.2}};
  sample.status=ArmStatusFields{1,0,1,0,0,0,0};
  sample.enabled.fill(true); sample.age.fill(.005); sample.motor_age.fill(.005);
  sample.has_velocity_torque=true; sample.velocity[3]=.1;
  for (const std::string bad : {"none","motor","speed","owner","gap","eligible","duplicates"}) {
    detail::RecentJointHoldObservation history;
    for (int i=0;i<=20;++i) {
      auto current=sample; current.motor_stamp.fill(100.+(bad=="duplicates"?0:i*.01));
      if (i==15) {
        if(bad=="motor") (*current.motor_position)[3]+=.002;
        if(bad=="speed") current.velocity[3]=.3;
        if(bad=="owner") current.status->ctrl_mode=2;
      }
      if (bad=="gap" && i>=14 && i<=16) continue;
      history.record(current,1.+i*.01,!(bad=="eligible" && i==15));
    }
    sample.motor_stamp.fill(100.21);
    if(bad=="none") {
      auto proof=history.proof(sample,1.21);
      EXPECT_TRUE(proof.complete());
      EXPECT_THROW(history.proof(sample,1.24),std::invalid_argument);
      history.clear();
      EXPECT_THROW(history.proof(sample,1.21),std::invalid_argument);
    } else EXPECT_THROW(history.proof(sample,1.21),std::invalid_argument) << bad;
  }
}

TEST(PiperXDriverCppTest, RecentJointHoldRejectsShortWindowAndClockDiscontinuity) {
  Feedback sample;
  detail::RecentJointHoldObservation history;
  history.record(sample,1.,true);
  EXPECT_THROW(history.proof(sample,1.01),std::invalid_argument);
  history.record(sample,.9,true);
  EXPECT_THROW(history.proof(sample,1.01),std::invalid_argument);
  history.record(sample,NAN,true);
  EXPECT_THROW(history.proof(sample,1.01),std::invalid_argument);
}

TEST(PiperXDriverCppTest, BoundedJointHoldAllowsOnlyOneTotalJ4MotorStep) {
  Feedback sample;
  sample.position=std::array<double,7>{{.1,.5,-.5,.2,.2,.2,.02}};
  sample.motor_position=Vec6{{.1,.5,-.5,.2,.2,.2}};
  sample.status=ArmStatusFields{1,0,1,0,0,0,0};
  sample.enabled.fill(true); sample.age.fill(.005); sample.motor_age.fill(.005);
  sample.has_velocity_torque=true;
  detail::JointHoldObservation observation;
  for(int i=0;i<=13;++i) {
    sample.motor_stamp.fill(100.+i*.01);
    (*sample.motor_position)[3]=.2+(i%2)*.001;
    sample.velocity[3]=i%2?.132:-.092;
    observation.observe(sample,1.+i*.01);
  }
  ASSERT_TRUE(observation.complete());
  EXPECT_NO_THROW(observation.require_current(sample,1.14));
  // Both extremes are only 1 mrad from the first value, but together span
  // 2 mrad. The total range, not a +/- allowance around the first, rejects.
  (*sample.motor_position)[3]=.199;
  EXPECT_THROW(observation.require_current(sample,1.14),std::invalid_argument);
  (*sample.motor_position)[3]=.2;
  (*sample.motor_position)[2]+=.001;
  EXPECT_THROW(observation.require_current(sample,1.14),std::invalid_argument);
  (*sample.motor_position)[2]-=.001;
  (*sample.position)[3]+=.00006;
  EXPECT_THROW(observation.require_current(sample,1.14),std::invalid_argument);
}

TEST(PiperXDriverCppTest, NewOwnerExplicitlyAdoptsConfirmedJointHoldWithoutMitDetour) {
  MockArm arm;
  arm.pos_ = {{.1, .5, -.5, .2, .2, .2, .02}};
  arm.power(true, .02);
  double now = 0.;
  const Vec6 kp{{17, 16, 15, 4, 3, 3}}, kd{{6, 6, 3, .6, .4, .1}};
  arm.calls.clear();
  Controller ctrl(arm, [&] { return now; }, std::nullopt, 1, std::nullopt,
                  0, std::nullopt, .05, .02, 5, 0, .08, 3, 0, kp, kd);
  EXPECT_TRUE(arm.calls.empty());
  arm.status_.ctrl_mode = 2;
  EXPECT_THROW(ctrl.set_mode("joint_stream"), std::invalid_argument);
  arm.status_.ctrl_mode = 1; arm.status_.mode_feedback = 6;
  EXPECT_THROW(ctrl.set_mode("joint_stream"), std::invalid_argument);
  arm.status_.mode_feedback = 1; arm.enabled_[2] = false;
  EXPECT_THROW(ctrl.set_mode("joint_stream"), std::invalid_argument);
  EXPECT_TRUE(arm.calls.empty());
  arm.enabled_[2] = true;
  arm.status_.ctrl_mode = 0;  // Follower initialization retains enabled J hold.
  ctrl.set_mode("joint_stream");
  EXPECT_EQ(arm.calls, (std::vector<std::string>{"joint_hold_entry", "joints"}));
  EXPECT_FALSE(ctrl.mit_target.has_value());
  EXPECT_DOUBLE_EQ((*ctrl.joint_stream_target)[2], arm.pos_[2]);
  ctrl.watchdog(false);
  EXPECT_TRUE(ctrl.joint_stream_ready);
  ctrl.set_mode("joint_stream_hold");
  EXPECT_TRUE(ctrl.joint_stream_latched);
}

TEST(PiperXDriverCppTest, UnchangedModeRecoveryRequiresOptInAndMeasuredPreload) {
  MockArm arm;
  arm.pos_ = {{.1, .5, -.5, .2, .2, .2, .02}};
  arm.power(true, .02);
  const Vec6 kp{{17, 16, 15, 4, 3, 3}}, kd{{6, 6, 3, .6, .4, .1}};
  Controller ctrl(arm, [] { return 0.; }, std::nullopt, 1, std::nullopt,
                  0, std::nullopt, .05, .02, 5, 0, .08, 3, 0, kp, kd);
  arm.calls.clear();
  arm.status_.ctrl_mode = 1; arm.status_.mode_feedback = 0xff;
  EXPECT_THROW(ctrl.set_mode("joint_stream"), std::invalid_argument);
  ctrl.joint_stream_recover_unchanged_mode = true;
  arm.status_.ctrl_mode = 2;
  EXPECT_THROW(ctrl.set_mode("joint_stream"), std::invalid_argument);
  arm.status_.ctrl_mode = 0; arm.status_.mode_feedback = 5;
  EXPECT_THROW(ctrl.set_mode("joint_stream"), std::invalid_argument);
  arm.status_.mode_feedback = 0xff; arm.velocity_[3] = .02;
  EXPECT_THROW(ctrl.set_mode("joint_stream"), std::invalid_argument);
  arm.velocity_[3] = 0.; arm.enabled_[2] = false;
  EXPECT_THROW(ctrl.set_mode("joint_stream"), std::invalid_argument);
  EXPECT_TRUE(arm.calls.empty());
  arm.enabled_[2] = true;
  ctrl.set_mode("joint_stream");
  EXPECT_EQ(arm.calls, (std::vector<std::string>{"joint_hold_entry", "joints"}));
  EXPECT_FALSE(ctrl.mit_target.has_value());
  EXPECT_DOUBLE_EQ((*ctrl.joint_stream_target)[2], arm.pos_[2]);
  EXPECT_FALSE(ctrl.joint_stream_ready);
  ctrl.watchdog(false);
  EXPECT_TRUE(ctrl.joint_stream_ready);
}

TEST(PiperXDriverCppTest, JointStreamExplicitLeadLimitRetainsBoundAndLatchesFailure) {
  MockArm arm;
  arm.pos_ = {{.1, .5, -.5, .2, .2, .2, .02}};
  const Vec6 kp{{17, 16, 15, 4, 3, 3}}, kd{{6, 6, 3, .6, .4, .1}};
  Controller ctrl(arm, [] { return 0.; }, std::nullopt, 1, std::nullopt,
                  0, std::nullopt, .05, .02, 5, 0, .08, 3, 0, kp, kd);
  ctrl.position_hold_on_timeout = true;
  ctrl.start_mit();
  ctrl.set_mode("joint_stream");
  ctrl.watchdog(false);
  const auto seed = *ctrl.joint_stream_target;
  ctrl.joint_stream_max_lead = .015;
  auto target = seed; target[2] += .014;
  ctrl.joints(target, 5);
  EXPECT_EQ(*ctrl.joint_stream_target, target);
  arm.calls.clear();
  arm.pos_[2] = seed[2];  // Model an actuator that has not followed the first target.
  target[2] = seed[2] + .016;
  EXPECT_THROW(ctrl.joints(target, 5), std::invalid_argument);
  EXPECT_TRUE(ctrl.joint_stream_latched);
  EXPECT_TRUE(arm.calls.empty());
  ctrl.set_mode("joint_stream");
  ctrl.joint_stream_max_lead = .021;
  arm.calls.clear();
  EXPECT_THROW(ctrl.joints(seed, 5), std::invalid_argument);
  EXPECT_TRUE(arm.calls.empty());
}

TEST(PiperXDriverCppTest, JointStreamQueuedCommandsPreserveFirstFailureAndHeldTarget) {
  MockArm arm;
  arm.pos_ = {{.1, .5, -.5, .2, .2, .2, .02}};
  double now = 0.0;
  const Vec6 kp{{17, 16, 15, 4, 3, 3}}, kd{{6, 6, 3, .6, .4, .1}};
  Controller ctrl(arm, [&] { return now; }, std::nullopt, 1, std::nullopt,
                  0, std::nullopt, .05, .02, 5, 0, .08, 3, 0, kp, kd);
  ctrl.position_hold_on_timeout = true;
  ctrl.start_mit();
  ctrl.set_mode("joint_stream");
  const auto held = *ctrl.joint_stream_target;
  arm.pos_[3] += .006;  // Real trial: entry transient exceeded measured lead.
  arm.calls.clear();
  EXPECT_THROW(ctrl.joints(held, 1), std::invalid_argument);
  const auto cause = ctrl.hold_reason;
  ASSERT_NE(cause.find("measured lead bound"), std::string::npos);
  for (int i = 0; i < 3; ++i) {
    try {
      ctrl.joints(held, 1);
      FAIL() << "Latched stream accepted a queued target";
    } catch (const std::invalid_argument & error) {
      EXPECT_EQ(error.what(), cause);
    }
    EXPECT_EQ(ctrl.hold_reason, cause);
    EXPECT_EQ(*ctrl.joint_stream_target, held);
  }
  EXPECT_TRUE(arm.calls.empty());
  ctrl.set_mode("joint_stream_hold");
  const auto explicit_reason = ctrl.hold_reason;
  EXPECT_NE(explicit_reason.find("explicitly held"), std::string::npos);
  EXPECT_THROW(ctrl.joints(held, 1), std::invalid_argument);
  EXPECT_EQ(ctrl.hold_reason, explicit_reason);
}

TEST(PiperXDriverCppTest, JointStreamFailedEntryRetainsMitAndFeedbackLossLatches) {
  MockArm arm;
  arm.pos_ = {{.1, .5, -.5, .2, .2, .2, .02}};
  double now = 0.0;
  const Vec6 kp{{17, 16, 15, 4, 3, 3}}, kd{{6, 6, 3, .6, .4, .1}};
  Controller ctrl(arm, [&] { return now; }, std::nullopt, 1, std::nullopt,
                  0, std::nullopt, .05, .02, 5, 0, .08, 3, 0, kp, kd);
  ctrl.position_hold_on_timeout = true;
  ctrl.start_mit();
  const auto held = arm.mit_out_->position;
  arm.fail_joint_entry_ = true;
  EXPECT_THROW(ctrl.set_mode("joint_stream"), std::runtime_error);
  EXPECT_TRUE(ctrl.joint_stream_latched);
  arm.calls.clear();
  now += .3;
  ctrl.watchdog(false);
  EXPECT_EQ(arm.calls, std::vector<std::string>{"retain_mit"});
  EXPECT_EQ(arm.mit_out_->position, held);
  arm.ages_.fill(.3);
  EXPECT_THROW(ctrl.watchdog(false), std::invalid_argument);
  EXPECT_TRUE(ctrl.joint_stream_latched);
}

TEST(PiperXDriverCppTest, JointStreamInvalidFeedbackAndZeroBandCannotAdvanceTheTarget) {
  for (int fault = 0; fault < 5; ++fault) {
    SCOPED_TRACE(fault);
    MockArm arm;
    arm.pos_ = {{.007, .5, -.5, .2, .2, .2, .02}};
    double now = 0.0;
    const Vec6 kp{{17, 16, 15, 4, 3, 3}}, kd{{6, 6, 3, .6, .4, .1}};
    Controller ctrl(arm, [&] { return now; }, std::nullopt, 1, std::nullopt,
                    0, std::nullopt, .05, .02, 5, 0, .08, 3, 0, kp, kd);
    ctrl.position_hold_on_timeout = true;
    ctrl.start_mit();
    ctrl.set_mode("joint_stream");
    const auto held = *ctrl.joint_stream_target;
    auto next = held;
    if (fault == 0) arm.pos_[0] = std::numeric_limits<double>::quiet_NaN();
    if (fault == 1) arm.velocity_[0] = std::numeric_limits<double>::quiet_NaN();
    if (fault == 2) arm.pos_[0] = 0.0;
    if (fault == 3) arm.ages_[0] = .201;
    if (fault == 4) next[0] = .004;  // Within lead bound, but inside censored region.
    arm.calls.clear();
    if (fault != 4) EXPECT_THROW(ctrl.watchdog(false), std::invalid_argument);
    EXPECT_THROW(ctrl.joints(next, 1), std::invalid_argument);
    EXPECT_TRUE(ctrl.joint_stream_latched);
    EXPECT_EQ(*ctrl.joint_stream_target, held);
    EXPECT_TRUE(arm.calls.empty());
  }
}

TEST(PiperXDriverCppTest, JointStreamMitReturnRequiresFreshStationaryOwnedFeedback) {
  MockArm arm;
  arm.pos_ = {{.1, .5, -.5, .2, .2, .2, .02}};
  double now = 0.0;
  const Vec6 kp{{17, 16, 15, 4, 3, 3}}, kd{{6, 6, 3, .6, .4, .1}};
  Controller ctrl(arm, [&] { return now; }, std::nullopt, 1, std::nullopt,
                  0, std::nullopt, .05, .02, 5, 0, .08, 3, 0, kp, kd);
  ctrl.position_hold_on_timeout = true;
  ctrl.start_mit();
  ctrl.set_mode("joint_stream");
  ctrl.watchdog(false);
  ctrl.set_mode("joint_stream_hold");
  ctrl.mit(*ctrl.mit_target);
  arm.calls.clear();
  arm.velocity_[0] = .02;
  EXPECT_THROW(ctrl.set_mode("mit", true), std::invalid_argument);
  arm.velocity_[0] = 0;
  arm.ages_[0] = .201;
  EXPECT_THROW(ctrl.set_mode("mit", true), std::invalid_argument);
  arm.ages_[0] = 0;
  arm.status_.mode_feedback = 6;  // A later MIT producer, not failed-entry recovery.
  EXPECT_THROW(ctrl.set_mode("mit", true), std::invalid_argument);
  arm.status_.mode_feedback = 1;
  arm.status_.ctrl_mode = 2;
  EXPECT_THROW(ctrl.set_mode("mit", true), std::invalid_argument);
  EXPECT_EQ(ctrl.mode, "joint_stream");
  EXPECT_TRUE(ctrl.joint_stream_latched);
  EXPECT_TRUE(arm.calls.empty());
  arm.status_.ctrl_mode = 1;
  EXPECT_NO_THROW(ctrl.set_mode("mit", true));
  EXPECT_EQ(ctrl.mode, "mit");
}

TEST(PiperXDriverCppTest, JointHoldEntryPreloadsEveryJointBeforePositionMode) {
  const Vec6 target{{.23, .51, -.65, .12, -.18, .4}};
  const auto encoded = encode_joint_ctrl(target);
  std::array<std::array<uint8_t, 8>, 3> stored{};  // Arbitrary old firmware target.
  unsigned seen = 0;
  bool position_mode = false;
  for (const auto & frame : encode_joint_hold_entry_batch(target, 1, 0xAD)) {
    EXPECT_FALSE(frame.can_id == 0x151u && frame.data[1] == 255u);
    if (frame.can_id >= 0x155 && frame.can_id <= 0x157) {
      const auto pair = frame.can_id - 0x155;
      stored[pair] = frame.data;
      seen |= 1u << pair;
    } else if (frame.can_id == 0x151 && frame.data[1] == 1) {
      position_mode = true;
      EXPECT_EQ(seen, 7u);  // No stale pair may become active at the mode edge.
      for (size_t pair = 0; pair < 3; ++pair) EXPECT_EQ(stored[pair], encoded[pair].data);
      EXPECT_EQ(frame.data[2], 1u);
      EXPECT_EQ(frame.data[3], 0u);
    } else {
      EXPECT_EQ(frame.can_id, 0x151u);  // No enable/disable/gripper side effects.
    }
  }
  EXPECT_TRUE(position_mode);
}

TEST(PiperXDriverCppTest, StrictCanTransportDeliversCompleteDatagramsWithoutHardware) {
  DatagramPair pair;
  ASSERT_EQ(::socketpair(AF_UNIX, SOCK_DGRAM | SOCK_NONBLOCK, 0, pair.fd), 0);
  const auto frames = encode_joint_hold_entry_batch(Vec6{{.1, .5, -.5, .2, .2, .2}}, 1, 0xAD);
  ASSERT_TRUE(detail::send_can_batch(pair.fd[0], frames.data(), frames.size(), true));
  for (const auto & expected : frames) {
    struct can_frame received{};
    ASSERT_EQ(::recv(pair.fd[1], &received, sizeof(received), MSG_DONTWAIT), sizeof(received));
    EXPECT_EQ(received.can_id, expected.can_id);
    EXPECT_EQ(received.can_dlc, expected.dlc);
    EXPECT_TRUE(std::equal(expected.data.begin(), expected.data.end(), received.data));
  }
  auto invalid = frames;
  invalid[0].dlc = 9;
  EXPECT_THROW(detail::send_can_batch(pair.fd[0], invalid.data(), invalid.size(), true), std::invalid_argument);
  struct can_frame none{};
  EXPECT_EQ(::recv(pair.fd[1], &none, sizeof(none), MSG_DONTWAIT), -1);
}

TEST(PiperXDriverCppTest, StrictCanTransportRejectsFullAndPartialQueueBeforeModeBatch) {
  DatagramPair pair;
  ASSERT_EQ(::socketpair(AF_UNIX, SOCK_DGRAM | SOCK_NONBLOCK, 0, pair.fd), 0);
  int bytes = 4096;
  ASSERT_EQ(::setsockopt(pair.fd[0], SOL_SOCKET, SO_SNDBUF, &bytes, sizeof(bytes)), 0);
  struct can_frame filler{};
  filler.can_id = 0x700;
  size_t queued = 0;
  while (::send(pair.fd[0], &filler, sizeof(filler), MSG_DONTWAIT) >= 0) {
    ASSERT_LT(++queued, 1000u);
  }
  ASSERT_GT(queued, 0u);
  ASSERT_TRUE(errno == EAGAIN || errno == EWOULDBLOCK);
  const auto frames = encode_joint_hold_entry_batch(Vec6{{.1, .5, -.5, .2, .2, .2}}, 1, 0xAD);
  EXPECT_FALSE(detail::send_can_batch(pair.fd[0], frames.data(), 3, false));
  EXPECT_THROW(detail::send_can_batch(pair.fd[0], frames.data(), 3, true), std::runtime_error);
  // Free one datagram, forcing an accepted prefix followed by EAGAIN.
  ASSERT_EQ(::recv(pair.fd[1], &filler, sizeof(filler), MSG_DONTWAIT), sizeof(filler));
  detail::CanTxConfirmation confirmation;
  const auto record_queued = [&](const RawCanFrame * accepted, size_t count) { confirmation.accepted(accepted, count); };
  EXPECT_THROW({
    detail::send_can_batch(pair.fd[0], frames.data(), 3, true, record_queued);
    detail::send_can_batch(pair.fd[0], frames.data() + 3, frames.size() - 3, true);
  }, std::runtime_error);
  size_t preloaded = 0;
  struct can_frame received{};
  while (::recv(pair.fd[1], &received, sizeof(received), MSG_DONTWAIT) >= 0) {
    EXPECT_NE(received.can_id, 0x151u);  // Mode batch was never enqueued.
    if (received.can_id >= 0x155 && received.can_id <= 0x157) ++preloaded;
  }
  EXPECT_GT(preloaded, 0u);
  EXPECT_LT(preloaded, 3u);
  EXPECT_EQ(confirmation.pending(), preloaded);  // Unsent suffix never awaits an echo.
}

TEST(PiperXDriverCppTest, StartupTransportNeverRetriesShortBatchEvenWhenQueueBecomesWritable) {
  DatagramPair pair;
  ASSERT_EQ(::socketpair(AF_UNIX, SOCK_DGRAM | SOCK_NONBLOCK, 0, pair.fd), 0);
  int bytes = 4096;
  ASSERT_EQ(::setsockopt(pair.fd[0], SOL_SOCKET, SO_SNDBUF, &bytes, sizeof(bytes)), 0);
  struct can_frame filler{}; filler.can_id = 0x700;
  size_t filled = 0;
  while (::send(pair.fd[0], &filler, sizeof(filler), MSG_DONTWAIT) >= 0) ASSERT_LT(++filled, 1000u);
  ASSERT_GT(filled, 0u);
  ASSERT_EQ(::recv(pair.fd[1], &filler, sizeof(filler), MSG_DONTWAIT), sizeof(filler));
  MitTarget command; command.position = {{.1, .5, -.5, .2, .2, .2}};
  command.kp.fill(3); command.kd.fill(.1);
  const auto frames = encode_mit_command(command);
  size_t accepted = 0, callbacks = 0;
  auto record_and_free_queue = [&](const RawCanFrame *, size_t count) {
    accepted += count; ++callbacks;
    // The remaining suffix WOULD be accepted if the transport retried it.
    while (::recv(pair.fd[1], &filler, sizeof(filler), MSG_DONTWAIT) >= 0) {}
  };
  EXPECT_THROW(detail::send_can_batch(pair.fd[0], frames.data(), frames.size(), true,
                                    record_and_free_queue, false), std::runtime_error);
  EXPECT_EQ(callbacks, 1u);
  EXPECT_GT(accepted, 0u); EXPECT_LT(accepted, 6u);
  EXPECT_EQ(::recv(pair.fd[1], &filler, sizeof(filler), MSG_DONTWAIT), -1);
}

TEST(PiperXDriverCppTest, CanTxConfirmationRequiresEveryOwnEchoIncludingDuplicates) {
  detail::CanTxConfirmation confirmation;
  const auto frames = encode_joint_ctrl(Vec6{{.1, .5, -.5, .2, .2, .2}});
  confirmation.accepted(frames.data(), frames.size());
  confirmation.accepted(frames.data(), 1);
  EXPECT_FALSE(confirmation.observe(frames[0], false));  // Identical foreign traffic.
  EXPECT_EQ(confirmation.pending(), 4u);
  EXPECT_TRUE(confirmation.observe(frames[2], true));  // Echoes may arrive out of order.
  EXPECT_TRUE(confirmation.observe(frames[0], true));
  EXPECT_TRUE(confirmation.observe(frames[1], true));
  EXPECT_FALSE(confirmation.complete());
  EXPECT_TRUE(confirmation.observe(frames[0], true));
  EXPECT_TRUE(confirmation.complete());
  EXPECT_EQ(confirmation.confirmed(), 4u);
  RawCanFrame untracked;
  untracked.can_id = 0x15A;
  EXPECT_TRUE(confirmation.observe(untracked, true));  // Still not sensor feedback.
  EXPECT_TRUE(confirmation.complete());
}

TEST(PiperXDriverCppTest, CanTxConfirmationMissingUnexpectedAndOverflowRemainUnconfirmed) {
  const auto frames = encode_joint_ctrl(Vec6{{.1, .5, -.5, .2, .2, .2}});
  detail::CanTxConfirmation confirmation;
  confirmation.accepted(frames.data(), frames.size());
  confirmation.observe(frames[0], true);
  confirmation.observe(frames[1], true);
  EXPECT_FALSE(confirmation.complete());  // Dropped last echo cannot be guessed.
  auto wrong = frames[2];
  wrong.data[0] ^= 1;
  confirmation.observe(wrong, true);
  EXPECT_TRUE(confirmation.failed());
  confirmation.observe(frames[2], true);
  EXPECT_FALSE(confirmation.complete());  // Unexpected echo fault is latched.
  detail::CanTxConfirmation overflow;
  for (int i = 0; i < 513; ++i) overflow.accepted(frames.data(), 1);
  EXPECT_TRUE(overflow.failed());
  EXPECT_EQ(overflow.pending(), 512u);
}

TEST(PiperXDriverCppTest, CanTxEchoKernelFlagsInIsolatedVirtualNetwork) {
  if (!std::getenv("PIPER_TEST_VCAN")) {
    GTEST_SKIP() << "Requires an explicit isolated network namespace with testcan0";
  }
  const char * parent_namespace = std::getenv("PIPER_TEST_PARENT_NETNS");
  ASSERT_NE(parent_namespace, nullptr);
  ASSERT_NE(std::filesystem::read_symlink("/proc/self/ns/net").string(), std::string(parent_namespace));
  ASSERT_EQ(::if_nametoindex("can1"), 0u);
  const auto index = ::if_nametoindex("testcan0");
  ASSERT_NE(index, 0u);
  // vcan has kernel loopback, not a physical driver's round-trip echo. The
  // production gate must not advertise this as hardware transmission proof.
  ASSERT_FALSE(detail::interface_supports_tx_echo("testcan0"));
  DatagramPair pair;
  for (int & fd : pair.fd) {
    fd = ::socket(PF_CAN, SOCK_RAW | SOCK_CLOEXEC, CAN_RAW);
    ASSERT_GE(fd, 0);
    sockaddr_can address{};
    address.can_family = AF_CAN;
    address.can_ifindex = static_cast<int>(index);
    ASSERT_EQ(::bind(fd, reinterpret_cast<sockaddr *>(&address), sizeof(address)), 0);
  }
  int own = 1;
  ASSERT_EQ(::setsockopt(pair.fd[0], SOL_CAN_RAW, CAN_RAW_RECV_OWN_MSGS, &own, sizeof(own)), 0);
  const auto frames = encode_joint_ctrl(Vec6{{.1, .5, -.5, .2, .2, .2}});
  detail::CanTxConfirmation confirmation;
  auto receive = [&]() {
    pollfd ready{pair.fd[0], POLLIN, 0};
    if (::poll(&ready, 1, 1000) != 1) throw std::runtime_error("Missing virtual CAN test frame");
    can_frame frame{};
    iovec data{&frame, sizeof(frame)};
    msghdr message{};
    message.msg_iov = &data;
    message.msg_iovlen = 1;
    if (::recvmsg(pair.fd[0], &message, 0) != sizeof(frame)) throw std::runtime_error("Incomplete virtual CAN frame");
    RawCanFrame received;
    received.can_id = frame.can_id;
    received.dlc = frame.can_dlc;
    std::copy_n(frame.data, 8, received.data.begin());
    return std::make_pair(received, message.msg_flags);
  };
  // Same bytes from another local socket have DONTROUTE, but not CONFIRM.
  ASSERT_TRUE(detail::send_can_batch(pair.fd[1], frames.data(), 1, true));
  auto foreign = receive();
  EXPECT_TRUE(foreign.second & MSG_DONTROUTE);
  EXPECT_FALSE(foreign.second & MSG_CONFIRM);
  EXPECT_FALSE(confirmation.observe(foreign.first, foreign.second & MSG_CONFIRM));
  ASSERT_TRUE(detail::send_can_batch(pair.fd[0], frames.data(), frames.size(), true,
    [&](const RawCanFrame * sent, size_t count) { confirmation.accepted(sent, count); }));
  for (size_t i = 0; i < frames.size(); ++i) {
    const auto echo = receive();
    ASSERT_TRUE(echo.second & MSG_CONFIRM);
    EXPECT_TRUE(confirmation.observe(echo.first, true));
  }
  EXPECT_TRUE(confirmation.complete());
  EXPECT_EQ(confirmation.confirmed(), 3u);
}

TEST(PiperXDriverCppTest, FleetConfigAndDynamicsLoadCleanly) {
  FleetConfig fleet(default_config_path());
  ASSERT_EQ(fleet.arms.size(), 4u);
  EXPECT_EQ(fleet.arms[0].can_port, "can0");
  EXPECT_EQ(fleet.arms[3].can_port, "can3");

  // Example calibration files do not exist, so the arms load uncalibrated.
  const auto & a3 = fleet.arm("arm_3");
  EXPECT_EQ(fleet.friction_model("arm_3"), nullptr);
  const auto * gm = fleet.gravity_model("arm_3");
  ASSERT_NE(gm, nullptr);

  const Vec6 q{{0.1, 0.5, -0.8, 0.2, -0.3, 0.1}};
  const Vec6 g = gm->torques(q, fleet.effectors.at(a3.end_effector).mass_kg,
                             fleet.effectors.at(a3.end_effector).com_m);
  for (double val : g) {
    EXPECT_TRUE(std::isfinite(val));
  }
}

TEST(PiperXDriverCppTest, MitShadowWarmsAdaptiveStateWithoutPowerModeOrCan) {
  MitShadow shadow(default_config_path(), "arm_1", {{"gravity_scale", 0}, {"friction_scale", 0},
    {"s_a", 2}, {"offset_ramp_s", 2}});
  Feedback sample;
  sample.position = std::array<double, 7>{{.1, .5, -.5, .2, .2, .2, .02}};
  sample.status = ArmStatusFields{1, 0, 6, 2, 0, 0, 0};
  sample.enabled.fill(true);
  sample.age.fill(.005);
  sample.has_velocity_torque = true;
  MitTarget command;
  std::copy_n(sample.position->begin(), 6, command.position.begin());
  command.kp.fill(30);
  command.kd.fill(2);
  auto initial = shadow.step(sample, command, .005);
  EXPECT_NEAR(initial.adaptive_scale, .005, 1e-12);
  EXPECT_NEAR(initial.output.kp[0], 30.15, 1e-12);
  MitShadowResult settled = initial;
  for (int i = 1; i < 500; ++i) settled = shadow.step(sample, command, .005);
  EXPECT_EQ(settled.computed_outputs, 500u);
  EXPECT_NEAR(settled.adaptive_scale, 2.0, 1e-12);
  EXPECT_NEAR(settled.output.kp[0], 90.0, 1e-12);
  EXPECT_NEAR(settled.output.kd[0], 2.0 * std::sqrt(3.0), 1e-12);
  EXPECT_EQ(settled.output.position, command.position);
  EXPECT_EQ(settled.output.gravity_offset, Vec6{});
  EXPECT_EQ(settled.output.torque, Vec6{});
}

TEST(PiperXDriverCppTest, MitShadowRejectsBadFeedbackAndCommandsBeforeAdvancingReplay) {
  MitShadow shadow(default_config_path(), "arm_1", {{"gravity_scale", 0}, {"friction_scale", 0}});
  Feedback sample;
  sample.position = std::array<double, 7>{{.1, .5, -.5, .2, .2, .2, .02}};
  sample.status = ArmStatusFields{1, 0, 6, 2, 0, 0, 0};
  sample.enabled.fill(true);
  sample.age.fill(.005);
  sample.has_velocity_torque = true;
  MitTarget command;
  std::copy_n(sample.position->begin(), 6, command.position.begin());
  command.kp.fill(30);
  command.kd.fill(2);
  for (const auto invalid_dt : {0., -.1, .051, std::numeric_limits<double>::quiet_NaN()}) {
    EXPECT_THROW(shadow.step(sample, command, invalid_dt), std::invalid_argument);
  }
  auto invalid = sample;
  invalid.age[10] = .201;
  EXPECT_THROW(shadow.step(invalid, command, .005), std::invalid_argument);
  invalid = sample;
  invalid.status->mode_feedback = 1;
  EXPECT_THROW(shadow.step(invalid, command, .005), std::invalid_argument);
  invalid = sample;
  invalid.velocity[0] = std::numeric_limits<double>::infinity();
  EXPECT_THROW(shadow.step(invalid, command, .005), std::invalid_argument);
  auto invalid_command = command;
  invalid_command.gravity_offset[0] = .01;
  EXPECT_THROW(shadow.step(sample, invalid_command, .005), std::invalid_argument);
  const auto valid = shadow.step(sample, command, .005);
  EXPECT_EQ(valid.computed_outputs, 1u);
  EXPECT_NEAR(valid.elapsed, .005, 1e-12);
  EXPECT_THROW(MitShadow(default_config_path(), "arm_1", {{"gravity_scale", 1.01}}), std::invalid_argument);
  EXPECT_THROW(MitShadow(default_config_path(), "arm_1", {{"unknown_setting", 0}}), std::invalid_argument);
}

TEST(PiperXDriverCppTest, StaticMitHistoryRequiresUnchangedLocalCompleteRecentAndQuietOutput) {
  detail::MitHoldHistory history;
  MitTarget command;
  command.position = {{.1,.5,-.5,.2,.2,.2}};
  command.kp.fill(30.);
  command.kd.fill(2.);
  const auto frames = encode_mit_command(command);
  double stamp = 10.;
  for (int tick = 0; tick < 125; ++tick) {
    stamp = 10.+tick*.005;
    for (const auto & frame : frames) history.observe(frame, stamp, true);
  }
  EXPECT_NO_THROW(history.require_match(frames, stamp+.001, false));
  EXPECT_THROW(history.require_match(frames, stamp+.001, true), std::runtime_error);
  EXPECT_NO_THROW(history.require_match(frames, stamp+.007, true));
  EXPECT_THROW(history.require_match(frames, stamp+.031, true), std::runtime_error);
  EXPECT_THROW(history.require_match(frames, stamp-.001, false), std::runtime_error);
  EXPECT_THROW(history.require_match(frames, std::numeric_limits<double>::quiet_NaN(), true), std::invalid_argument);
  auto wrong = frames;
  wrong[5].data[0] ^= 1;
  EXPECT_THROW(history.require_match(wrong, stamp+.007, true), std::runtime_error);
  history.observe(wrong[5], stamp+.005, true);
  EXPECT_THROW(history.require_match(wrong, stamp+.012, true), std::runtime_error);
  EXPECT_EQ(history.snapshot(stamp+.012).count[5], 1u);
}

TEST(PiperXDriverCppTest, StaticMitHistoryRejectsMissingRemoteMalformedAndInterruptedSequences) {
  const auto frames = encode_mit_command(MitTarget{});
  for (const std::string bad : {"missing", "remote", "invalid", "gap", "backwards"}) {
    detail::MitHoldHistory history;
    for (int tick = 0; tick < 125; ++tick) {
      for (size_t i = 0; i < 6; ++i) {
        if (bad == "missing" && i == 2) continue;
        history.observe(frames[i], 10.+tick*.005, !(bad == "remote" && i == 2));
      }
    }
    const double last = 10.+124*.005;
    double now = last+.007;
    if (bad == "invalid") {
      auto malformed = frames[2]; malformed.dlc = 7;
      history.observe(malformed, last+.001, true);
    }
    if (bad == "gap") { history.observe(frames[2], last+.020, true); now = last+.027; }
    if (bad == "backwards") history.observe(frames[2], last-.005, true);
    EXPECT_THROW(history.require_match(frames, now, true), std::runtime_error) << bad;
  }
}

TEST(PiperXDriverCppTest, StaticMitFeedbackRejectsMotionStaleAndForeignMode) {
  Feedback sample;
  sample.position = std::array<double,7>{{.1,.5,-.5,.2,.2,.2,.02}};
  sample.status = ArmStatusFields{1,0,6,2,0,0,0};
  sample.enabled.fill(true);
  sample.age.fill(.005);
  sample.motor_age.fill(.005);
  sample.has_velocity_torque = true;
  EXPECT_NO_THROW(detail::require_static_mit_feedback(sample));
  auto bad = sample; bad.velocity[1] = .006;
  EXPECT_THROW(detail::require_static_mit_feedback(bad), std::runtime_error);
  bad = sample; bad.age[8] = .201;
  EXPECT_THROW(detail::require_static_mit_feedback(bad), std::runtime_error);
  bad = sample; bad.age[4] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(detail::require_static_mit_feedback(bad), std::runtime_error);
  bad = sample; bad.status->mode_feedback = 1;
  EXPECT_THROW(detail::require_static_mit_feedback(bad), std::runtime_error);
  bad = sample; bad.enabled[5] = false;
  EXPECT_THROW(detail::require_static_mit_feedback(bad), std::runtime_error);
  bad = sample; bad.status->err_code = 1;
  EXPECT_THROW(detail::require_static_mit_feedback(bad), std::runtime_error);
  bad = sample; bad.motor_age[5] = .051;
  EXPECT_THROW(detail::require_static_mit_feedback(bad), std::runtime_error);
}

TEST(PiperXDriverCppTest, MitConfirmationTracksSixOwnEchoesOnlyWhenExplicitlyEnabled) {
  const auto frames = encode_mit_command(MitTarget{});
  detail::CanTxConfirmation ordinary, adoption(true);
  ordinary.accepted(frames.data(), frames.size());
  adoption.accepted(frames.data(), frames.size());
  EXPECT_TRUE(ordinary.complete());
  EXPECT_EQ(adoption.pending(), 6u);
  for (const auto & frame : frames) EXPECT_FALSE(adoption.observe(frame, false));
  EXPECT_EQ(adoption.pending(), 6u);
  for (size_t i = 0; i < 5; ++i) adoption.observe(frames[i], true);
  EXPECT_FALSE(adoption.complete());
  adoption.observe(frames[5], true);
  EXPECT_TRUE(adoption.complete());
  EXPECT_EQ(adoption.confirmed(), 6u);
  adoption.observe(frames[5], true);
  EXPECT_TRUE(adoption.failed());
}

TEST(PiperXDriverCppTest, StoppedWriterUsesPidfdAndRejectsLiveOrUnrelatedDescriptors) {
  struct Child {
    pid_t pid{-1};
    int fd{-1};
    ~Child() {
      if (pid > 0) { ::kill(pid, SIGKILL); ::waitpid(pid, nullptr, 0); }
      if (fd >= 0) ::close(fd);
    }
  } child;
  child.pid = ::fork();
  if (child.pid == 0) { for (;;) ::pause(); }
  ASSERT_GE(child.pid, 0);
  child.fd = static_cast<int>(::syscall(SYS_pidfd_open, child.pid, 0));
  ASSERT_GE(child.fd, 0);
  EXPECT_THROW(detail::StoppedWriter{child.fd}, std::runtime_error);
  EXPECT_THROW(detail::StoppedWriter{-1}, std::runtime_error);
  ASSERT_EQ(::kill(child.pid, SIGSTOP), 0);
  int status = 0;
  ASSERT_EQ(::waitpid(child.pid, &status, WUNTRACED), child.pid);
  ASSERT_TRUE(WIFSTOPPED(status));
  detail::StoppedWriter writer(child.fd);
  EXPECT_TRUE(writer.stopped());
  EXPECT_FALSE(writer.exited());
  ::close(child.fd); child.fd = -1;  // The proof owns an independent descriptor.
  ASSERT_EQ(::kill(child.pid, SIGCONT), 0);
  ASSERT_EQ(::waitpid(child.pid, &status, WCONTINUED), child.pid);
  EXPECT_FALSE(writer.stopped());
  EXPECT_FALSE(writer.exited());
  ASSERT_EQ(::kill(child.pid, SIGKILL), 0);
  ASSERT_EQ(::waitpid(child.pid, &status, 0), child.pid);
  child.pid = -1;
  EXPECT_TRUE(writer.exited());
  EXPECT_FALSE(writer.stopped());
}

TEST(PiperXDriverCppTest, ReadOnlyAndPreparedSocketLifecyclesSendNoVirtualCanFrames) {
  if (!std::getenv("PIPER_TEST_VCAN")) {
    GTEST_SKIP() << "Requires an explicit isolated network namespace with testcan0";
  }
  const char * parent_namespace = std::getenv("PIPER_TEST_PARENT_NETNS");
  ASSERT_NE(parent_namespace, nullptr);
  ASSERT_NE(std::filesystem::read_symlink("/proc/self/ns/net").string(), std::string(parent_namespace));
  ASSERT_EQ(::if_nametoindex("can1"), 0u);
  const auto index = ::if_nametoindex("testcan0");
  ASSERT_NE(index, 0u);
  DatagramPair pair;
  pair.fd[0] = ::socket(PF_CAN, SOCK_RAW | SOCK_CLOEXEC, CAN_RAW);
  ASSERT_GE(pair.fd[0], 0);
  sockaddr_can address{};
  address.can_family = AF_CAN;
  address.can_ifindex = static_cast<int>(index);
  ASSERT_EQ(::bind(pair.fd[0], reinterpret_cast<sockaddr *>(&address), sizeof(address)), 0);
  const Vec6 q{{.1, .5, -.5, .2, .2, .2}};
  const auto encoded = encode_joint_ctrl(q);
  // This socket does not receive its own traffic. Anything it receives would
  // be an observer write, including startup queries or destructor side effects.
  auto stream = std::async(std::launch::async, [&] {
    for (unsigned tick = 0; tick < 200; ++tick) {
      for (size_t i = 0; i < encoded.size(); ++i) {
        can_frame frame{};
        frame.can_id = 0x2A5 + i;
        frame.can_dlc = 8;
        std::copy_n(encoded[i].data.begin(), 8, frame.data);
        if (::send(pair.fd[0], &frame, sizeof(frame), MSG_DONTWAIT) != sizeof(frame)) return false;
      }
      can_frame gripper{};
      gripper.can_id = 0x2A8;
      gripper.can_dlc = 8;
      if (::send(pair.fd[0], &gripper, sizeof(gripper), MSG_DONTWAIT) != sizeof(gripper)) return false;
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    return true;
  });
  for (const auto access : {SocketCanArm::Access::Observe, SocketCanArm::Access::Prepared}) {
    SocketCanArm observer("testcan0", access);
    EXPECT_EQ(observer.read_only(), access == SocketCanArm::Access::Observe);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(200);
    while (!observer.snapshot().position.has_value() && std::chrono::steady_clock::now() < deadline) {
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    ASSERT_TRUE(observer.snapshot().position.has_value());
    // Wire feedback uses integer millidegrees (5730 for the 0.1 rad fixture).
    EXPECT_NEAR((*observer.snapshot().position)[0], 5.730 * 3.14159265358979323846 / 180., 1e-12);
    EXPECT_THROW(observer.power(true), std::runtime_error);
    EXPECT_THROW(observer.power(false), std::runtime_error);
    EXPECT_THROW(observer.mode("mit"), std::runtime_error);
    EXPECT_THROW(observer.leave_drag(), std::runtime_error);
    EXPECT_THROW(observer.enter_drag(), std::runtime_error);
    EXPECT_THROW(observer.joints(q, 1), std::runtime_error);
    EXPECT_THROW(observer.enter_joint_hold(q, 1), std::runtime_error);
    EXPECT_THROW(observer.cartesian(q, 1, "point"), std::runtime_error);
    if (access == SocketCanArm::Access::Observe) {
      EXPECT_THROW(observer.mit(MitTarget{}), std::runtime_error);
    } else {
      EXPECT_THROW(observer.mit(MitTarget{}), std::invalid_argument);
    }
    EXPECT_THROW(observer.retain_mit(), std::runtime_error);
    EXPECT_THROW(observer.grip(.02, 1, false), std::runtime_error);
    EXPECT_THROW(observer.grip(.02, 1, true), std::runtime_error);
    EXPECT_THROW(observer.calibrate_effector(), std::runtime_error);
    EXPECT_THROW(observer.adopt_static_mit(MitTarget{}, -1), std::runtime_error);
    EXPECT_THROW(observer.commit_mit_adoption(), std::runtime_error);
    observer.close();
    EXPECT_EQ(observer.can_tx_frames(), 0u);
  }
  // future waits for the bounded sender before closing its socket.
  EXPECT_TRUE(stream.get());
  pollfd unexpected{pair.fd[0], POLLIN, 0};
  EXPECT_EQ(::poll(&unexpected, 1, 20), 0);
}

TEST(PiperXDriverCppTest, PreparedDriverWarmsFromRosAndLiveCanWithoutPublishingAsControllerOrSending) {
  if (!std::getenv("PIPER_TEST_VCAN")) GTEST_SKIP() << "Requires isolated testcan0";
  const char * original_namespace = std::getenv("PIPER_TEST_PARENT_NETNS");
  ASSERT_NE(original_namespace, nullptr);
  ASSERT_NE(std::filesystem::read_symlink("/proc/self/ns/net").string(), std::string(original_namespace));
  ASSERT_EQ(::if_nametoindex("can1"), 0u);
  const auto index = ::if_nametoindex("testcan0");
  ASSERT_NE(index, 0u);
  DatagramPair pair;
  pair.fd[0] = ::socket(PF_CAN, SOCK_RAW | SOCK_CLOEXEC, CAN_RAW);
  ASSERT_GE(pair.fd[0], 0);
  sockaddr_can address{}; address.can_family = AF_CAN; address.can_ifindex = index;
  ASSERT_EQ(::bind(pair.fd[0], reinterpret_cast<sockaddr *>(&address), sizeof(address)), 0);
  MitTarget command;
  command.position = {{.1,.5,-.5,.2,.2,.2}};
  command.kp.fill(30.); command.kd.fill(2.);
  const auto positions = encode_joint_ctrl(command.position);
  const auto output = encode_mit_command(command);
  std::atomic<bool> stop{false};
  struct StopOnExit { std::atomic<bool> & flag; ~StopOnExit() { flag.store(true); } };
  auto stream = std::async(std::launch::async, [&] {
    auto send = [&](uint32_t id, const std::array<uint8_t,8> & bytes) {
      can_frame frame{}; frame.can_id = id; frame.can_dlc = 8;
      std::copy(bytes.begin(),bytes.end(),frame.data);
      return ::send(pair.fd[0],&frame,sizeof(frame),MSG_DONTWAIT) == sizeof(frame);
    };
    for (unsigned tick = 0; tick < 1600 && !stop.load(); ++tick) {
      for (size_t i = 0; i < 3; ++i) if (!send(0x2a5+i, positions[i].data)) return false;
      if (!send(0x2a8, {{0,0,0,0,0,0,64,0}})) return false;
      if (!send(0x2a1, {{1,0,6,2,0,0,0,0}})) return false;
      for (size_t i = 0; i < 6; ++i) {
        if (!send(0x251+i, {})) return false;
        if (!send(0x261+i, {{0,0,0,0,0,64,0,0}})) return false;
        if (!send(output[i].can_id, output[i].data)) return false;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    return true;
  });
  StopOnExit finish{stop};
  require_isolated_ros();
  if (!rclcpp::ok()) rclcpp::init(0,nullptr);
  auto arm = std::make_unique<SocketCanArm>("testcan0", SocketCanArm::Access::Prepared);
  auto * raw = arm.get();
  rclcpp::NodeOptions options;
  options.arguments({"--ros-args", "-r", "__ns:=/arm_1"});
  options.parameter_overrides({rclcpp::Parameter("config_file",default_config_path()),
                              rclcpp::Parameter("arm_id","arm_1"),
                              rclcpp::Parameter("startup_mode","prepare")});
  auto driver = std::make_shared<DriverNode>(options,std::move(arm),false);
  EXPECT_FALSE(driver->interactive_startup());
  ControllerReconfigureArgs settings;
  settings.gravity_scale = 0.; settings.friction_scale = 0.; settings.s_a = 0.;
  driver->controller().reconfigure(settings);
  auto fixture = std::make_shared<rclcpp::Node>("prepared_driver_fixture");
  auto publisher = fixture->create_publisher<piper_x_interfaces::msg::MitCommand>(
    "/arm_1/command/mit",rclcpp::QoS(5).best_effort());
  std::vector<std::string> states;
  auto subscription = fixture->create_subscription<std_msgs::msg::String>(
    "/arm_1/handoff/control_state",10,[&](std_msgs::msg::String::SharedPtr msg) { states.push_back(msg->data); });
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(driver); executor.add_node(fixture);
  piper_x_interfaces::msg::MitCommand message;
  message.position = command.position; message.velocity = command.velocity;
  message.kp = command.kp; message.kd = command.kd; message.torque = command.torque;
  bool ready = false;
  const auto deadline = std::chrono::steady_clock::now()+std::chrono::seconds(6);
  while (std::chrono::steady_clock::now() < deadline) {
    publisher->publish(message);
    executor.spin_some();
    driver->publish_step();
    const auto staged = raw->staging_status();
    if (staged.ready) { ready = true; break; }
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  ASSERT_TRUE(ready);
  EXPECT_GE(raw->staging_status().steps,500u);
  EXPECT_EQ(raw->can_tx_frames(),0u);
  ASSERT_FALSE(states.empty());
  const auto state = YAML::Load(states.back());
  EXPECT_EQ(state["adoption_phase"].as<std::string>(),"prepared");
  EXPECT_TRUE(state["applied_kp"].IsNull());
  for (size_t i = 0; i < 6; ++i) {
    EXPECT_DOUBLE_EQ(state["mit_target_kp"][i].as<double>(), 30);
    EXPECT_DOUBLE_EQ(state["mit_target_kd"][i].as<double>(), 2);
  }
  EXPECT_EQ(state["rates"]["mit_tx_hz"].as<double>(),0.);
  EXPECT_EQ(fixture->count_publishers("/arm_1/control_state"),0u);
  EXPECT_EQ(fixture->count_publishers("/arm_1/joint_states_feedback"),0u);
  const auto services = fixture->get_service_names_and_types();
  EXPECT_EQ(services.count("/arm_1/enable_srv"),0u);
  EXPECT_EQ(services.count("/arm_1/set_mode"),0u);
  EXPECT_EQ(services.count("/arm_1/configure_arm"),0u);
  EXPECT_NE(services.count("/arm_1/handoff/adopt"),0u);
  EXPECT_NE(services.count("/arm_1/handoff/commit"),0u);
  EXPECT_FALSE(driver->set_parameter(rclcpp::Parameter("s_a",1.)).successful);
  // Virtual CAN lacks driver ECHO: it cannot authorize an actual adoption.
  EXPECT_THROW(raw->adopt_static_mit(*raw->staging_status().computed_output,-1),std::runtime_error);
  EXPECT_THROW(raw->commit_mit_adoption(),std::runtime_error);
  message.velocity[0] = .01;
  for (int tick = 0; tick < 5; ++tick) {
    publisher->publish(message); executor.spin_some(); driver->publish_step();
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  EXPECT_FALSE(raw->staging_status().ready);
  EXPECT_EQ(raw->can_tx_frames(),0u);
  driver->shutdown_driver();
  EXPECT_EQ(raw->can_tx_frames(),0u);
  executor.remove_node(driver); driver.reset();
  executor.remove_node(fixture); fixture.reset();
  stop.store(true);
  EXPECT_TRUE(stream.get());
  pollfd unexpected{pair.fd[0],POLLIN,0};
  EXPECT_EQ(::poll(&unexpected,1,20),0);
}

TEST(PiperXDriverCppTest, ReadOnlyDriverPublishesFeedbackWithoutControlInterfacesOrShutdownMotion) {
  require_isolated_ros();
  if (!rclcpp::ok()) rclcpp::init(0, nullptr);
  auto mock = std::make_unique<MockArm>("can0");
  MockArm * arm = mock.get();
  arm->status_.ctrl_mode = 1;
  arm->status_.mode_feedback = 6;
  arm->enabled_.fill(true);  // Actual feedback is enabled, but this observer does not own it.
  rclcpp::NodeOptions options;
  options.arguments({"--ros-args", "-r", "__ns:=/arm_1", "-p", "startup_mode:=observe"});
  auto driver = std::make_shared<DriverNode>(options, std::move(mock), true);
  auto client = std::make_shared<rclcpp::Node>("readonly_driver_test_client");
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(driver);
  executor.add_node(client);
  std::string telemetry;
  auto sub = client->create_subscription<std_msgs::msg::String>(
    "/arm_1/control_state", 10,
    [&](const std_msgs::msg::String::SharedPtr msg) { telemetry = msg->data; });
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
  while (telemetry.empty() && std::chrono::steady_clock::now() < deadline) {
    executor.spin_some();
    driver->fast_control_step();
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  ASSERT_FALSE(telemetry.empty());
  const auto state = YAML::Load(telemetry);
  EXPECT_TRUE(state["read_only"].as<bool>());
  EXPECT_EQ(state["mode"].as<std::string>(), "observe");
  EXPECT_TRUE(state["mit_target_kp"].IsNull());
  EXPECT_TRUE(state["mit_target_kd"].IsNull());
  EXPECT_FALSE(state["mit_ready"].as<bool>());
  EXPECT_EQ(state["can_tx_frames"].as<int>(), 0);
  EXPECT_TRUE(state["applied_kp"].IsNull());
  EXPECT_TRUE(state["output_torque"].IsNull());
  EXPECT_TRUE(state["gravity_scale_applied"].IsNull());
  EXPECT_EQ(state["calibration_blocked_reason"].as<std::string>(), "Read-only observer cannot calibrate");
  EXPECT_EQ(driver->count_subscribers("/arm_1/command/mit"), 0u);
  EXPECT_EQ(driver->count_subscribers("/arm_1/command/joints"), 0u);
  for (const auto & [name, types] : driver->get_service_names_and_types()) {
    EXPECT_NE(name, "/arm_1/enable_srv");
    EXPECT_NE(name, "/arm_1/set_mode");
    EXPECT_NE(name, "/arm_1/calibrate_effector");
  }
  EXPECT_FALSE(driver->set_parameter(rclcpp::Parameter("startup_mode", "mit")).successful);
  driver->trigger_teaching_retry();
  executor.remove_node(driver);
  executor.remove_node(client);
  driver->shutdown_driver();
  EXPECT_TRUE(arm->calls.empty());
}

TEST(PiperXDriverCppTest, SameModelDriversScopeTeachingAndCommandEndpoints) {
  require_isolated_ros();
  if (!rclcpp::ok()) rclcpp::init(0, nullptr);
  rclcpp::NodeOptions first_options, second_options;
  first_options.arguments({"--ros-args", "-r", "__ns:=/arm_3"});
  second_options.arguments({"--ros-args", "-r", "__ns:=/arm_4"});
  auto first = std::make_shared<DriverNode>(first_options, std::make_unique<MockArm>("can2"), false);
  auto second = std::make_shared<DriverNode>(second_options, std::make_unique<MockArm>("can3"), false);
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(first); executor.add_node(second);
  for (int i = 0; i < 50; ++i) {
    executor.spin_some();
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  for (const std::string ns : {"/arm_3", "/arm_4"}) {
    EXPECT_EQ(first->get_subscriptions_info_by_topic(ns + "/command/mit").size(), 1u);
    EXPECT_EQ(first->get_subscriptions_info_by_topic(ns + "/bilateral_teaching/active").size(), 1u);
    auto clients = first->get_node_graph_interface()->get_client_names_and_types_by_node(first->get_name(), ns);
    EXPECT_EQ(clients.count(ns + "/bilateral_teaching/start"), 1u);
    EXPECT_EQ(clients.count("/bilateral_teaching/start"), 0u);
  }
  EXPECT_TRUE(first->get_subscriptions_info_by_topic("/bilateral_teaching/active").empty());
}

TEST(PiperXDriverCppTest, PhysicalButtonPreemptsAndNewRequestCapturesMovedPose) {
  MockArm arm; arm.motor_ages_.fill(0.);
  double now = 0.;
  const Vec6 kp{{17,16,15,4,3,3}}, kd{{6,6,3,.6,.4,.1}};
  Controller ctrl(arm, [&] { return now; }, std::nullopt, 1., std::nullopt,
                  0., std::nullopt, .05, .02, 5., 0., .08, 3., 0., kp, kd);
  ctrl.start_mit(); ctrl.watchdog(false); ASSERT_TRUE(ctrl.mit_ready);
  arm.status_.ctrl_mode=2; arm.status_.teach_status=1; arm.calls.clear();
  ctrl.watchdog(false); ctrl.watchdog(false);
  EXPECT_FALSE(ctrl.mit_ready); EXPECT_FALSE(ctrl.startup_faulted());
  EXPECT_TRUE(ctrl.physical_teach_active); EXPECT_FALSE(ctrl.mit_target.has_value());
  EXPECT_THROW(ctrl.set_mode("mit",true), std::invalid_argument);
  EXPECT_THROW(ctrl.power(true), std::invalid_argument);
  EXPECT_THROW(ctrl.power(false), std::invalid_argument);
  EXPECT_THROW(ctrl.gripper(.01,1.), std::invalid_argument);
  EXPECT_TRUE(arm.calls.empty());
  arm.pos_[0]+=.2; arm.status_.teach_status=2;
  ctrl.watchdog(false);
  EXPECT_TRUE(ctrl.physical_teach_pending); EXPECT_TRUE(arm.calls.empty());
  EXPECT_THROW(ctrl.resume_physical_teach(0), std::runtime_error);
  ctrl.resume_physical_teach(ctrl.physical_teach_generation);
  ASSERT_TRUE(ctrl.mit_target); EXPECT_DOUBLE_EQ(ctrl.mit_target->position[0],arm.pos_[0]);
  EXPECT_TRUE(ctrl.mit_ready); EXPECT_FALSE(ctrl.physical_teach_pending);
  ctrl.watchdog(false);
  arm.status_.err_code=1;
  EXPECT_THROW(ctrl.watchdog(false), std::invalid_argument);
  EXPECT_FALSE(ctrl.mit_ready);
}

TEST(PiperXDriverCppTest, ControlledHoldYieldsToButtonWithoutLatchingModeLoss) {
  MockArm arm;arm.enabled_.fill(true);arm.motor_ages_.fill(0.);
  arm.status_=ArmStatusFields{2,0,6,2,0,0,0};double now=1.;
  Controller ctrl(arm,[&]{return now;},std::nullopt,1.,std::nullopt,
    0.,std::nullopt,.05,.02,5.,0.,.08,3.,0.,Vec6{{17,16,15,4,3,3}},Vec6{{6,6,3,.6,.4,.1}});
  arm.mit_out_=ctrl.prepare_startup_hold();arm.status_.ctrl_mode=1;
  ctrl.initialize_verified_startup_hold();
  arm.status_.ctrl_mode=2;arm.status_.teach_status=1;arm.calls.clear();
  ctrl.watchdog(false);
  EXPECT_FALSE(ctrl.startup_faulted());EXPECT_TRUE(arm.calls.empty());
  arm.status_.teach_status=2;arm.pos_[0]+=.1;
  ctrl.resume_physical_teach(ctrl.physical_teach_generation);
  EXPECT_TRUE(ctrl.mit_ready);EXPECT_FALSE(ctrl.startup_faulted());
  EXPECT_DOUBLE_EQ(ctrl.mit_target->position[0],arm.pos_[0]);
}

TEST(PiperXDriverCppTest, RosModeServiceCannotOverridePhysicalButton) {
  require_isolated_ros();
  if (!rclcpp::ok()) rclcpp::init(0,nullptr);
  auto mock=std::make_unique<MockArm>(); auto * raw=mock.get();
  raw->motor_ages_.fill(0.);
  rclcpp::NodeOptions options;options.arguments({"--ros-args","-r","__ns:=/arm_1"});
  auto driver=std::make_shared<DriverNode>(options,std::move(mock),false);
  auto client_node=std::make_shared<rclcpp::Node>("physical_button_service_test");
  auto client=client_node->create_client<piper_x_interfaces::srv::SetMode>("/arm_1/set_mode");
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(driver);executor.add_node(client_node);
  ASSERT_TRUE(client->wait_for_service(std::chrono::seconds(2)));
  raw->status_.ctrl_mode=2;raw->status_.teach_status=1;raw->calls.clear();
  auto request=std::make_shared<piper_x_interfaces::srv::SetMode::Request>();request->mode="mit";
  auto future=client->async_send_request(request);
  ASSERT_EQ(executor.spin_until_future_complete(future,std::chrono::seconds(2)),rclcpp::FutureReturnCode::SUCCESS);
  EXPECT_FALSE(future.get()->success);EXPECT_TRUE(raw->calls.empty());
  raw->status_.teach_status=2;raw->pos_[0]+=.2;
  request->mode="resume_physical_teach";
  request->physical_teach_generation=driver->controller().physical_teach_generation;
  auto resume=client->async_send_request(request);
  ASSERT_EQ(executor.spin_until_future_complete(resume,std::chrono::seconds(2)),rclcpp::FutureReturnCode::SUCCESS);
  ASSERT_TRUE(resume.get()->success);ASSERT_TRUE(driver->controller().mit_ready);
  EXPECT_DOUBLE_EQ(driver->controller().mit_target->position[0],raw->pos_[0]);
  auto publisher=client_node->create_publisher<piper_x_interfaces::msg::MitCommand>(
    "/arm_1/command/mit",rclcpp::QoS(1).best_effort());
  piper_x_interfaces::msg::MitCommand message;
  message.position=driver->controller().mit_target->position;message.position[0]+=.01;
  message.kp=driver->controller().mit_target->kp;message.kd=driver->controller().mit_target->kd;
  const auto pump=[&] {
    for (int i=0;i<30;++i) {
      publisher->publish(message);executor.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
  };
  raw->calls.clear();pump();
  EXPECT_TRUE(raw->calls.empty());
  EXPECT_DOUBLE_EQ(driver->controller().mit_target->position[0],raw->pos_[0]);
  message.physical_teach_generation=request->physical_teach_generation;
  pump();
  EXPECT_DOUBLE_EQ(driver->controller().mit_target->position[0],message.position[0]);
}

TEST(PiperXDriverCppTest, InverseKinematicsAndFeedbackAgeSkewHandling) {
  const Vec6 q_true{{0.25, 0.95, -1.35, 0.2, 0.45, -0.4}};
  const Vec3 tool_off{{0.0, 0.0, 0.16}};
  const FkResult fk = fast_fk(q_true, tool_off);
  const Vec6 q_seed{{0.15, 0.80, -1.15, 0.05, 0.30, -0.20}};
  const IkResult ik = inverse_kinematics(fk.centers[6], fk.rots[5], q_seed, tool_off);
  EXPECT_TRUE(ik.converged);
  EXPECT_LT(ik.position_error_m, 1e-4);
  EXPECT_LT(ik.orientation_error_rad, 1e-3);
  const FkResult fk_sol = fast_fk(ik.joints, tool_off);
  for (int i = 0; i < 3; ++i) {
    EXPECT_NEAR(fk_sol.centers[6][i], fk.centers[6][i], 1e-4);
  }

  // Joint-limit clamping and calibrated joint angle_offset consistency
  const auto & chain = load_arm_chain_model();
  ArmGravityModel gm;
  gm.joints[2] = JointGravityModel{1.0, 0.03, 0.0, 0.0};
  gm.joints[3] = JointGravityModel{1.0, -0.02, 0.0, 0.0};
  Vec6 q_eff_true = q_true;
  q_eff_true[1] += 0.03;
  q_eff_true[2] -= 0.02;
  const FkResult fk_cal = fast_fk(q_eff_true, tool_off);
  const IkResult ik_cal = gm.inverse_kinematics(fk_cal.centers[6], fk_cal.rots[5], q_seed, tool_off);
  EXPECT_TRUE(ik_cal.converged);
  const FkResult fk_cal_check = fast_fk(
    Vec6{{ik_cal.joints[0], ik_cal.joints[1] + 0.03, ik_cal.joints[2] - 0.02,
          ik_cal.joints[3], ik_cal.joints[4], ik_cal.joints[5]}},
    tool_off);
  for (int i = 0; i < 3; ++i) {
    EXPECT_NEAR(fk_cal_check.centers[6][i], fk_cal.centers[6][i], 1e-4);
  }
  const IkResult ik_unreachable = inverse_kinematics(
    Vec3{{2.0, 0.0, 2.0}}, fk.rots[5], q_seed, tool_off);
  EXPECT_FALSE(ik_unreachable.converged);
  for (int i = 0; i < 6; ++i) {
    EXPECT_GE(ik_unreachable.joints[i], chain.joint_lower[i] - 1e-12);
    EXPECT_LE(ik_unreachable.joints[i], chain.joint_upper[i] + 1e-12);
  }

  // Microsecond SO_TIMESTAMPNS vs CLOCK_REALTIME skew clamps cleanly to 0 without failing fresh()
  EXPECT_DOUBLE_EQ(normalize_feedback_age(100.0, -1.0), -1.0);
  EXPECT_DOUBLE_EQ(normalize_feedback_age(100.0, 100.000005), 0.0);
  EXPECT_DOUBLE_EQ(normalize_feedback_age(100.0, 100.000091), 0.0);
  EXPECT_LT(normalize_feedback_age(100.0, 100.200), 0.0);
  std::array<double, 11> ages{};
  ages.fill(normalize_feedback_age(100.0, 100.000005));
  EXPECT_TRUE(fresh(ages));
  EXPECT_TRUE(feedback_problem(ages).empty());
}

TEST(PiperXDriverCppTest, ProtocolMoveBatchesPreserveModeAndFrameOrder) {
  const Vec6 position{{0.25, 0.5, -0.5, 0.0, 0.0, 0.0}};
  const auto joint_batch = encode_joint_move_batch(position, 20, 0xAD);
  EXPECT_EQ(joint_batch[0].can_id, 0x151u);
  EXPECT_EQ(joint_batch[0].data[1], 255u);
  EXPECT_EQ(joint_batch[0].data[2], 20u);
  EXPECT_EQ(joint_batch[0].data[3], 0xADu);
  EXPECT_EQ(joint_batch[1].can_id, 0x151u);
  EXPECT_EQ(joint_batch[1].data[1], 1u);
  EXPECT_EQ(joint_batch[1].data[3], 0x00u);
  EXPECT_EQ(joint_batch[2].can_id, 0x155u);
  EXPECT_EQ(joint_batch[3].can_id, 0x156u);
  EXPECT_EQ(joint_batch[4].can_id, 0x157u);
  EXPECT_EQ(encode_joint_move_batch(position, 20)[0].data[3], 0x00u);
  const auto direct = encode_joint_move_batch(position, 5, 0xAD, true);
  EXPECT_EQ(direct[1].data[1], 1u);
  EXPECT_EQ(direct[1].data[3], 0xADu);
  const auto direct_entry = encode_joint_hold_entry_batch(position, 1, 0xAD, true);
  for (size_t i = 0; i < 3; ++i) {
    EXPECT_EQ(direct_entry[i].can_id, 0x155u + i);
    EXPECT_EQ(direct_entry[i].data, direct_entry[i + 4].data);
  }
  EXPECT_EQ(direct_entry[3].can_id, 0x151u);
  EXPECT_EQ(direct_entry[3].data[1], 1u);
  EXPECT_EQ(direct_entry[3].data[3], 0xADu);

  const Vec6 pose{{0.28, -0.05, 0.24, 0.0, 1.2, 0.0}};
  const auto cartesian_batch = encode_cartesian_move_batch(pose, 15, true, 0xAD);
  EXPECT_EQ(cartesian_batch[0].can_id, 0x151u);
  EXPECT_EQ(cartesian_batch[0].data[1], 255u);
  EXPECT_EQ(cartesian_batch[0].data[2], 15u);
  EXPECT_EQ(cartesian_batch[0].data[3], 0xADu);
  EXPECT_EQ(cartesian_batch[1].can_id, 0x151u);
  EXPECT_EQ(cartesian_batch[1].data[1], 2u);
  EXPECT_EQ(cartesian_batch[1].data[3], 0x00u);
  EXPECT_EQ(cartesian_batch[2].can_id, 0x152u);
  EXPECT_EQ(cartesian_batch[3].can_id, 0x153u);
  EXPECT_EQ(cartesian_batch[4].can_id, 0x154u);

  const auto mit_frames = encode_mit_command(MitTarget{});
  EXPECT_EQ(mit_frames[0].can_id, 0x15Au);
  EXPECT_EQ(mit_frames[5].can_id, 0x15Fu);
}

TEST(PiperXDriverCppTest, DriverNodeServicesCommandsAndShutdownPreservesMode) {
  require_isolated_ros();
  if (!rclcpp::ok()) {
    rclcpp::init(0, nullptr);
  }
  auto mock = std::make_unique<MockArm>("can0");
  MockArm * raw_mock = mock.get();

  rclcpp::NodeOptions opts;
  opts.arguments({"--ros-args", "-r", "__ns:=/arm_1"});
  auto driver = std::make_shared<DriverNode>(opts, std::move(mock), true);
  auto client_node = std::make_shared<rclcpp::Node>("cpp_driver_test_client");

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(driver);
  exec.add_node(client_node);

  std::string latest_ctrl;
  auto sub = client_node->create_subscription<std_msgs::msg::String>(
    "/arm_1/control_state", 10,
    [&](const std_msgs::msg::String::SharedPtr msg) { latest_ctrl = msg->data; });

  auto mode_cli = client_node->create_client<piper_x_interfaces::srv::SetMode>("/arm_1/set_mode");
  auto power_cli = client_node->create_client<piper_x_interfaces::srv::Enable>("/arm_1/enable_srv");
  auto j_pub = client_node->create_publisher<piper_x_interfaces::msg::JointCommand>(
    "/arm_1/command/joints", 10);
  auto c_pub = client_node->create_publisher<piper_x_interfaces::msg::CartesianCommand>(
    "/arm_1/command/cartesian", 10);

  auto spin_until = [&](auto pred, double timeout_s = 2.0) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(timeout_s);
    while (!pred() && std::chrono::steady_clock::now() < deadline) {
      exec.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    return pred();
  };

  ASSERT_TRUE(spin_until([&] {
    return mode_cli->service_is_ready() && power_cli->service_is_ready() && !latest_ctrl.empty();
  }));
  EXPECT_EQ(driver->controller().mode, "mit");
  EXPECT_TRUE(raw_mock->is_powered());

  auto mode_req = std::make_shared<piper_x_interfaces::srv::SetMode::Request>();
  mode_req->mode = "joint";
  auto mode_fut = mode_cli->async_send_request(mode_req).future.share();
  ASSERT_TRUE(spin_until([&] {
    return mode_fut.wait_for(std::chrono::seconds(0)) == std::future_status::ready;
  }));
  EXPECT_TRUE(mode_fut.get()->success);
  // Before any JointCommand target is sent, firmware still reports ctrl_mode=0, mode_feedback=6
  EXPECT_EQ(raw_mock->status_.ctrl_mode, 0);
  EXPECT_EQ(raw_mock->status_.mode_feedback, 6);

  piper_x_interfaces::msg::JointCommand jcmd;
  jcmd.position = {{0.25, 0.5, -0.5, 0.0, 0.0, 0.0}};
  jcmd.speed_percent = 20;
  j_pub->publish(jcmd);
  ASSERT_TRUE(spin_until([&] { return std::abs(raw_mock->pos_[0] - 0.25) < 1e-9; }));
  EXPECT_EQ(raw_mock->status_.ctrl_mode, 1);
  EXPECT_EQ(raw_mock->status_.mode_feedback, 1);

  // Switch to point / linear mode: firmware drops back to ctrl_mode=0 until CartesianCommand arrives
  mode_req->mode = "point";
  auto p_mode_fut = mode_cli->async_send_request(mode_req).future.share();
  ASSERT_TRUE(spin_until([&] {
    return p_mode_fut.wait_for(std::chrono::seconds(0)) == std::future_status::ready;
  }));
  ASSERT_TRUE(p_mode_fut.get()->success);
  EXPECT_EQ(raw_mock->status_.ctrl_mode, 0);

  piper_x_interfaces::msg::CartesianCommand ccmd;
  ccmd.pose = {{0.28, -0.05, 0.24, 0.0, 1.2, 0.0}};
  ccmd.speed_percent = 15;
  c_pub->publish(ccmd);
  ASSERT_TRUE(spin_until([&] { return std::abs(raw_mock->pose_[0] - 0.28) < 1e-9; }));
  EXPECT_EQ(raw_mock->status_.ctrl_mode, 1);
  EXPECT_EQ(raw_mock->status_.mode_feedback, 0);

  auto p_req = std::make_shared<piper_x_interfaces::srv::Enable::Request>();
  p_req->enable_request = false;
  auto p_fut = power_cli->async_send_request(p_req).future.share();
  ASSERT_TRUE(spin_until([&] {
    return p_fut.wait_for(std::chrono::seconds(0)) == std::future_status::ready;
  }));
  EXPECT_TRUE(p_fut.get()->enable_response);
  EXPECT_FALSE(raw_mock->is_powered());

  p_req->enable_request = true;
  auto p_on = power_cli->async_send_request(p_req).future.share();
  ASSERT_TRUE(spin_until([&] {
    return p_on.wait_for(std::chrono::seconds(0)) == std::future_status::ready;
  }));
  EXPECT_TRUE(p_on.get()->enable_response);

  exec.remove_node(driver);
  exec.remove_node(client_node);
  driver->shutdown_driver();
  ASSERT_FALSE(raw_mock->calls.empty());
  EXPECT_NE(raw_mock->calls.back(), "mode:drag");
  EXPECT_TRUE(raw_mock->is_powered());
  EXPECT_TRUE(driver->shutdown_succeeded());
}

TEST(PiperXDriverCppTest, ShutdownLatchesStaticMitTargetWithoutPowerOrModeWrites) {
  require_isolated_ros();
  if (!rclcpp::ok()) rclcpp::init(0, nullptr);
  auto mock = std::make_unique<MockArm>();
  auto * raw = mock.get();
  rclcpp::NodeOptions options;
  options.arguments({"--ros-args", "-r", "__ns:=/arm_1", "-p", "position_hold_on_timeout:=true"});
  DriverNode driver(options, std::move(mock), false);
  const auto target = driver.controller().mit_target.value();
  raw->calls.clear();
  driver.shutdown_driver();
  EXPECT_TRUE(driver.shutdown_succeeded());
  EXPECT_TRUE(raw->is_powered());
  EXPECT_EQ(driver.controller().mode, "mit");
  EXPECT_EQ(driver.controller().mit_target->position, target.position);
  ASSERT_TRUE(raw->mit_out_);
  EXPECT_EQ(raw->mit_out_->velocity, Vec6{});
  EXPECT_EQ(raw->calls, (std::vector<std::string>{"mit"}));
  driver.shutdown_driver();
  EXPECT_EQ(raw->calls.size(), 1u);
}

TEST(PiperXDriverCppTest, ShutdownReplacesVelocityForceAndZeroStiffnessWithMotorPositionHold) {
  require_isolated_ros();
  if (!rclcpp::ok()) rclcpp::init(0, nullptr);
  auto mock = std::make_unique<MockArm>();
  auto * raw = mock.get();
  rclcpp::NodeOptions options;
  options.arguments({"--ros-args", "-r", "__ns:=/arm_1"});
  DriverNode driver(options, std::move(mock), false);
  MitTarget command;
  command.kp.fill(10.); command.kp[0] = 0.;
  command.kd.fill(1.); command.velocity.fill(.1); command.torque.fill(.1);
  driver.controller().mit(command);
  raw->motor_position_ = Vec6{{.02, .49, -.48, .01, .02, -.03}};
  raw->motor_ages_.fill(0.);
  raw->calls.clear();
  driver.shutdown_driver();
  EXPECT_TRUE(driver.shutdown_succeeded());
  EXPECT_EQ(driver.controller().mit_target->position, *raw->motor_position_);
  EXPECT_EQ(driver.controller().mit_target->velocity, Vec6{});
  EXPECT_EQ(driver.controller().mit_target->torque, Vec6{});
  for (auto stiffness : raw->mit_out_->kp) EXPECT_GT(stiffness, 0.);
  EXPECT_EQ(raw->calls, (std::vector<std::string>{"mit"}));
}

TEST(PiperXDriverCppTest, ShutdownDoesNotOverrideButtonDisabledMotorsOrMissingFeedback) {
  require_isolated_ros();
  if (!rclcpp::ok()) rclcpp::init(0, nullptr);
  for (int scenario = 0; scenario < 3; ++scenario) {
    auto mock = std::make_unique<MockArm>();
    auto * raw = mock.get();
    rclcpp::NodeOptions options;
    options.arguments({"--ros-args", "-r", "__ns:=/arm_1"});
    DriverNode driver(options, std::move(mock), false);
    if (scenario == 0) raw->status_.teach_status = 1;
    if (scenario == 1) driver.controller().power(false);
    if (scenario == 2) raw->ages_.fill(1.);
    raw->calls.clear();
    driver.shutdown_driver();
    EXPECT_EQ(driver.shutdown_succeeded(), scenario != 2);
    EXPECT_TRUE(raw->calls.empty());
    EXPECT_EQ(raw->is_powered(), scenario != 1);
  }
}

TEST(PiperXDriverCppTest, JointStreamRosServicePublishesTargetAndRejectsLateCommands) {
  require_isolated_ros();
  if (!rclcpp::ok()) {
    int argc = 0;
    rclcpp::init(argc, nullptr);
  }
  auto mock = std::make_unique<MockArm>("can0");
  mock->pos_ = {{.1, .5, -.5, .2, .2, .2, .02}};
  MockArm * arm = mock.get();
  rclcpp::NodeOptions options;
  options.arguments({"--ros-args", "-r", "__ns:=/arm_1", "-p", "position_hold_on_timeout:=true"});
  auto driver = std::make_shared<DriverNode>(options, std::move(mock), true);
  auto client = std::make_shared<rclcpp::Node>("joint_stream_test_client");
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(driver);
  executor.add_node(client);
  std::string telemetry;
  auto sub = client->create_subscription<std_msgs::msg::String>(
    "/arm_1/control_state", 10,
    [&](const std_msgs::msg::String::SharedPtr msg) { telemetry = msg->data; });
  auto modes = client->create_client<piper_x_interfaces::srv::SetMode>("/arm_1/set_mode");
  auto commands = client->create_publisher<piper_x_interfaces::msg::JointCommand>(
    "/arm_1/command/joints", 10);
  auto mit_commands = client->create_publisher<piper_x_interfaces::msg::MitCommand>(
    "/arm_1/command/mit", 10);
  const auto spin_until = [&](auto predicate) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (!predicate() && std::chrono::steady_clock::now() < deadline) {
      executor.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    return predicate();
  };
  ASSERT_TRUE(spin_until([&] { return modes->service_is_ready() && !telemetry.empty(); }));
  const auto before_revision = YAML::Load(telemetry)["mit_target_revision"].as<uint64_t>();
  piper_x_interfaces::msg::MitCommand prepared;
  for (size_t i = 0; i < 6; ++i) {
    prepared.position[i] = arm->pos_[i];
    prepared.kp[i] = 20;
    prepared.kd[i] = 2;
  }
  mit_commands->publish(prepared);
  ASSERT_TRUE(spin_until([&] {
    return YAML::Load(telemetry)["mit_target_revision"].as<uint64_t>() > before_revision;
  }));
  const auto prepared_state = YAML::Load(telemetry);
  for (size_t i = 0; i < 6; ++i) {
    EXPECT_DOUBLE_EQ(prepared_state["mit_target_velocity"][i].as<double>(), 0);
    EXPECT_DOUBLE_EQ(prepared_state["mit_target_torque"][i].as<double>(), 0);
    EXPECT_DOUBLE_EQ(prepared_state["mit_target_kp"][i].as<double>(), 20);
    EXPECT_DOUBLE_EQ(prepared_state["mit_target_kd"][i].as<double>(), 2);
  }
  ASSERT_TRUE(spin_until([&] {
    return YAML::Load(telemetry)["position_hold_active"].as<bool>();
  }));
  const auto timeout_state = YAML::Load(telemetry);
  for (size_t i = 0; i < 6; ++i) {
    EXPECT_DOUBLE_EQ(timeout_state["mit_target_kp"][i].as<double>(), 20);
    EXPECT_DOUBLE_EQ(timeout_state["mit_target_kd"][i].as<double>(), 2);
  }
  auto request = std::make_shared<piper_x_interfaces::srv::SetMode::Request>();
  request->mode = "joint_stream";
  auto response = modes->async_send_request(request).future.share();
  ASSERT_TRUE(spin_until([&] {
    return response.wait_for(std::chrono::seconds(0)) == std::future_status::ready;
  }));
  ASSERT_TRUE(response.get()->success);
  ASSERT_TRUE(spin_until([&] {
    const auto data = YAML::Load(telemetry);
    return data["mode"].as<std::string>() == "joint_stream" && data["joint_stream_ready"].as<bool>();
  }));
  auto data = YAML::Load(telemetry);
  ASSERT_EQ(data["joint_stream_target"].size(), 6u);
  EXPECT_FALSE(data["can_tx_confirmation"]["supported"].as<bool>());  // Mock has no CAN interface.
  EXPECT_FALSE(data["can_tx_confirmation"]["failed"].as<bool>());
  EXPECT_EQ(data["can_tx_confirmation"]["pending"].as<int>(), 0);
  piper_x_interfaces::msg::JointCommand command;
  for (size_t i = 0; i < 6; ++i) command.position[i] = arm->pos_[i];
  command.position[0] += .001;
  command.speed_percent = 1;
  commands->publish(command);
  ASSERT_TRUE(spin_until([&] { return std::abs(arm->pos_[0] - .101) < 1e-10; }));
  ASSERT_TRUE(spin_until([&] {
    data = YAML::Load(telemetry);
    return data["joint_stream_latched"].as<bool>();
  }));
  EXPECT_NEAR(data["joint_stream_target"][0].as<double>(), .101, 1e-10);
  const auto timeout_reason = driver->controller().hold_reason;
  ASSERT_NE(timeout_reason.find("timed out"), std::string::npos);
  command.position[0] += .001;
  commands->publish(command);
  ASSERT_TRUE(spin_until([&] {
    return YAML::Load(telemetry)["last_error"].as<std::string>() == timeout_reason;
  }));
  EXPECT_EQ(driver->controller().hold_reason, timeout_reason);
  EXPECT_NEAR(arm->pos_[0], .101, 1e-10);
  EXPECT_EQ(arm->status_.mode_feedback, 1);
  executor.remove_node(driver);
  executor.remove_node(client);
  driver->shutdown_driver();
}

TEST(PiperXDriverCppTest, ControllerAdaptiveStiffnessStictionGripperAndWrenchLaws) {
  MockArm arm("can0");
  double now = 0.0;
  JointFrictionModel j1_fric;
  j1_fric.fc = 0.2;
  j1_fric.fs = 0.4;
  j1_fric.load_ratio = 0.15;
  j1_fric.error_epsilon = 0.05;
  j1_fric.velocity_epsilon = 0.02;
  ArmFrictionModel f_model;
  f_model.arm_id = "arm_4";
  f_model.joints[1] = j1_fric;
  f_model.joints[2] = j1_fric;

  GripperFrictionModel gf;
  gf.fc = 0.4;
  gf.fs = 0.7;
  gf.vs = 0.015;
  gf.fv = 2.0;
  gf.v0 = 0.002;
  gf.vr = 0.08;
  gf.kp_equiv = 100.0;
  gf.w_grid = {0.005, 0.035, 0.065};
  gf.bias_grid = {-0.20, -0.35, -0.55};
  gf.modulation_grid = {0.15, -0.10, 0.20};
  f_model.gripper = gf;

  ArmGravityModel g_model;
  g_model.arm_id = "arm_4";
  g_model.joints[1] = JointGravityModel{1.0, 0.0, 0.0, 0.4};
  g_model.joints[2] = JointGravityModel{1.0, 0.0, 0.0, 0.5};

  const Vec6 base_kp{{17.0, 16.0, 15.0, 4.0, 3.0, 3.0}};
  const Vec6 base_kd{{6.0, 6.0, 3.0, 0.6, 0.4, 0.1}};
  Controller ctrl(
    arm, [&] { return now; }, std::nullopt, 1.0, g_model, 1.0, f_model,
    0.05, 0.02, 5.0, 2.0, 0.05, 2.0, 2.0, base_kp, base_kd);

  ctrl.start_mit();
  EXPECT_DOUBLE_EQ(ctrl.applied_kp[0], base_kp[0]);

  MitTarget cmd;
  for (int i = 0; i < 6; ++i) cmd.position[i] = arm.pos_[i];
  cmd.kp = base_kp;
  cmd.kd = base_kd;

  now = 1.0;
  ctrl.mit(cmd);
  ctrl.watchdog();
  EXPECT_NEAR(ctrl.applied_kp[0], 2.0 * base_kp[0], 1e-9);

  now = 2.5;
  ctrl.mit(cmd);
  ctrl.watchdog();
  EXPECT_NEAR(ctrl.applied_kp[0], 3.0 * base_kp[0], 1e-9);
  EXPECT_NEAR(ctrl.applied_kd[0], std::sqrt(3.0) * base_kd[0], 1e-9);

  // Negative kd auto-derives critical damping
  MitTarget auto_cmd = cmd;
  auto_cmd.kp = {{60.0, 60.0, 60.0, 12.0, 8.0, 8.0}};
  auto_cmd.kd = {{-1.0, -1.0, -1.0, -1.0, -1.0, -1.0}};
  ctrl.mit(auto_cmd);
  ASSERT_TRUE(ctrl.mit_target.has_value());
  EXPECT_DOUBLE_EQ(ctrl.mit_target->kd[0], 9.25);

  // Out-of-range MIT fields clamp cleanly without rejecting execution; release_mit drops target to gravity fallback
  MitTarget over_cmd = cmd;
  over_cmd.position[0] = 20.0;
  over_cmd.kp[0] = 600.0;
  ctrl.mit(over_cmd);
  EXPECT_DOUBLE_EQ(ctrl.mit_target->position[0], 12.5);
  EXPECT_DOUBLE_EQ(ctrl.mit_target->kp[0], 500.0);
  ctrl.release_mit();
  EXPECT_FALSE(ctrl.mit_target.has_value());

  // Simulate arm_3/arm_4 firmware reporting ctrl_mode=0 while in MIT mode:
  // watchdog(!ready) must still send full gravity/friction-compensated MIT frames (never zero offset/torque)
  arm.mit_history.clear();
  arm.status_.ctrl_mode = 0;
  arm.status_.mode_feedback = 6;
  now = 4.0;
  ctrl.watchdog();
  ASSERT_FALSE(arm.mit_history.empty());
  const MitTarget & recovery_mit = arm.mit_history.back();
  const Vec6 expected_g = g_model.torques({{arm.pos_[0], arm.pos_[1], arm.pos_[2], arm.pos_[3], arm.pos_[4], arm.pos_[5]}});
  EXPECT_GT(std::abs(expected_g[1]), 0.4);
  EXPECT_NEAR(
    recovery_mit.gravity_offset[1] * ctrl.applied_kp[1] + recovery_mit.torque[1],
    expected_g[1],
    1e-9);

  const Vec6 estimated_wrench = ctrl.end_wrench;
  Vec6 held_wrench;
  held_wrench.fill(123.0);
  ctrl.end_wrench = held_wrench;
  for (const int control_mode : {1, 0}) {
    arm.status_.ctrl_mode = control_mode;
    now += 0.005;
    ctrl.watchdog(false);
    EXPECT_EQ(ctrl.end_wrench, held_wrench);
  }
  ctrl.watchdog();
  EXPECT_EQ(ctrl.end_wrench, estimated_wrench);

  MitTarget zero_gain_command = cmd;
  zero_gain_command.kp.fill(0.0);
  zero_gain_command.kd.fill(0.0);
  ctrl.mit(zero_gain_command);
  ctrl.watchdog(false);
  ASSERT_TRUE(arm.mit_out_.has_value());
  EXPECT_EQ(arm.mit_out_->gravity_offset, Vec6{});
  EXPECT_EQ(arm.mit_out_->position, zero_gain_command.position);
  for (size_t joint = 0; joint < 6; ++joint) {
    EXPECT_DOUBLE_EQ(arm.mit_out_->torque[joint], ctrl.gravity[joint] + ctrl.friction[joint]);
  }

  // Task-space Cartesian MIT folds J_tip^T F_tip into 20 kHz FOC carrier and auto-derives damping from live tool_offset
  const Vec6 q_now{{arm.pos_[0], arm.pos_[1], arm.pos_[2], arm.pos_[3], arm.pos_[4], arm.pos_[5]}};
  Vec6 q_eff_now = q_now;
  for (int i = 0; i < 6; ++i) {
    q_eff_now[i] += g_model.joint(i + 1).angle_offset;
  }
  const Vec3 tool_off{{0.0, 0.0, 0.220}};
  const FkResult fk_now = fast_fk(q_eff_now, tool_off);
  const Mat6 jac_b = g_model.jacobian(q_now, tool_off, "base_link");
  CartesianMitTarget cart_cmd;
  cart_cmd.position = {{fk_now.centers[6][0] + 0.005, fk_now.centers[6][1] - 0.004, fk_now.centers[6][2] - 0.010}};
  // Identity orientation error by matching current link6 rotation
  const Mat3 & rc = fk_now.rots[5];
  const double tr = rc[0][0] + rc[1][1] + rc[2][2];
  if (tr > 0.0) {
    const double s = std::sqrt(tr + 1.0) * 2.0;
    cart_cmd.quat_wxyz = {{0.25 * s, (rc[2][1] - rc[1][2]) / s, (rc[0][2] - rc[2][0]) / s, (rc[1][0] - rc[0][1]) / s}};
  } else {
    const double s = std::sqrt(1.0 + rc[0][0] - rc[1][1] - rc[2][2]) * 2.0;
    cart_cmd.quat_wxyz = {{(rc[2][1] - rc[1][2]) / s, 0.25 * s, (rc[0][1] + rc[1][0]) / s, (rc[0][2] + rc[2][0]) / s}};
  }
  cart_cmd.tool_offset = tool_off;
  cart_cmd.kp = {{650.0, 650.0, 650.0, 4.8, 4.8, 4.8}};
  ctrl.cartesian_mit(cart_cmd);
  EXPECT_FALSE(ctrl.mit_target.has_value());
  EXPECT_TRUE(ctrl.cartesian_mit_target.has_value());
  arm.status_.ctrl_mode = 1;
  arm.status_.mode_feedback = 6;
  ctrl.watchdog(false);
  ASSERT_TRUE(arm.mit_out_.has_value());
  const Vec6 auto_kd_long = arm.mit_out_->kd;
  const Vec3 expected_fb{{650.0 * 0.005, 650.0 * (-0.004), 650.0 * (-0.010)}};
  for (size_t j = 0; j < 6; ++j) {
    EXPECT_GT(arm.mit_out_->kp[j], 0.0);
    EXPECT_GT(auto_kd_long[j], 0.0);
    const double expected_imp =
      jac_b[0][j] * expected_fb[0] + jac_b[1][j] * expected_fb[1] + jac_b[2][j] * expected_fb[2];
    const double realized_joint_tau =
      arm.mit_out_->kp[j] * (arm.mit_out_->position[j] - q_now[j]) + arm.mit_out_->torque[j];
    EXPECT_NEAR(realized_joint_tau, expected_imp + ctrl.gravity[j] + ctrl.friction[j], 1e-6);
  }
  cart_cmd.tool_offset = {{0.0, 0.0, 0.110}};
  ctrl.cartesian_mit(cart_cmd);
  ctrl.watchdog(false);
  const Vec6 auto_kd_short = arm.mit_out_->kd;
  EXPECT_NE(auto_kd_short, auto_kd_long);
  // Zero Cartesian kp cleanly collapses to pure gravity + friction compensation
  cart_cmd.kp = {{0.0, 0.0, 0.0, 0.0, 0.0, 0.0}};
  ctrl.cartesian_mit(cart_cmd);
  ctrl.watchdog(false);
  EXPECT_EQ(arm.mit_out_->kp, Vec6{});
  EXPECT_EQ(arm.mit_out_->kd, Vec6{});
  // Joint MIT command cleanly supersedes Cartesian MIT
  ctrl.mit(zero_gain_command);
  EXPECT_FALSE(ctrl.cartesian_mit_target.has_value());
  EXPECT_TRUE(ctrl.mit_target.has_value());

  ControllerReconfigureArgs invalid_updates;
  invalid_updates.s_a = 0.0;
  invalid_updates.adaptive_stiffness_b = 0.0;
  EXPECT_THROW(ctrl.reconfigure(invalid_updates), std::invalid_argument);
  EXPECT_DOUBLE_EQ(ctrl.adaptive_stiffness_scale_val, 2.0);
  EXPECT_DOUBLE_EQ(ctrl.adaptive_stiffness_scale_applied, 2.0);
}

TEST(PiperXDriverCppTest, EffectorCalibrationSafetyGatesAndConfigureProtocol) {
  require_isolated_ros();
  if (!rclcpp::ok()) {
    rclcpp::init(0, nullptr);
  }
  const auto tmp_dir = std::filesystem::temp_directory_path() / "piper_cpp_test_arms";
  const auto arm_file = tmp_dir / "arm_2.yaml";
  std::filesystem::remove_all(tmp_dir);
  std::filesystem::create_directories(tmp_dir);
  std::filesystem::copy_file(std::filesystem::path(default_config_path()) / "arm_2.yaml", arm_file);
  const YAML::Node original = YAML::LoadFile(arm_file.string());
  const FleetConfig copied_fleet(tmp_dir.string());
  const auto & copied_arm = copied_fleet.arm("arm_2");
  copied_fleet.save_arm(copied_arm, copied_arm.end_effector, 0.5);
  const YAML::Node saved = YAML::LoadFile(arm_file.string());
  EXPECT_DOUBLE_EQ(saved["gravity_scale"].as<double>(), 0.5);
  for (const auto * field : {"friction_config", "gravity_config"}) {
    EXPECT_EQ(saved[field].as<std::string>(), original[field].as<std::string>());
  }

  auto mock = std::make_unique<MockArm>("can1");
  MockArm * raw_mock = mock.get();

  rclcpp::NodeOptions opts;
  opts.arguments({"--ros-args", "-r", "__ns:=/arm_2"});
  opts.append_parameter_override("config_file", tmp_dir.string());
  auto driver = std::make_shared<DriverNode>(opts, std::move(mock), true);
  auto client_node = std::make_shared<rclcpp::Node>("cpp_calib_client");

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(driver);
  exec.add_node(client_node);

  auto cal_cli = client_node->create_client<piper_x_interfaces::srv::CalibrateEffector>(
    "/arm_2/calibrate_effector");
  auto power_cli = client_node->create_client<piper_x_interfaces::srv::Enable>(
    "/arm_2/enable_srv");
  auto cfg_cli = client_node->create_client<piper_x_interfaces::srv::ConfigureArm>(
    "/arm_2/configure_arm");

  auto spin_until = [&](auto pred, double timeout_s = 2.0) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(timeout_s);
    while (!pred() && std::chrono::steady_clock::now() < deadline) {
      exec.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    return pred();
  };
  ASSERT_TRUE(spin_until([&] {
    return cal_cli->service_is_ready() && power_cli->service_is_ready() && cfg_cli->service_is_ready();
  }));

  // Temporary calibration override friction_scale=-2.0 zeroes friction & s_a without touching YAML
  auto cfg_req = std::make_shared<piper_x_interfaces::srv::ConfigureArm::Request>();
  cfg_req->end_effector = driver->arm_config().end_effector;
  cfg_req->gravity_scale = 1.0;
  cfg_req->friction_scale = -2.0;
  auto cfg_fut = cfg_cli->async_send_request(cfg_req).future.share();
  ASSERT_TRUE(spin_until([&] {
    return cfg_fut.wait_for(std::chrono::seconds(0)) == std::future_status::ready;
  }));
  EXPECT_TRUE(cfg_fut.get()->success);
  EXPECT_DOUBLE_EQ(driver->controller().friction_scale, 0.0);
  EXPECT_DOUBLE_EQ(driver->controller().adaptive_stiffness_scale_val, 0.0);

  // Reject effector calibration while enabled/MIT
  auto cal_req = std::make_shared<piper_x_interfaces::srv::CalibrateEffector::Request>();
  cal_req->confirm_closed = true;
  auto cal_bad = cal_cli->async_send_request(cal_req).future.share();
  ASSERT_TRUE(spin_until([&] {
    return cal_bad.wait_for(std::chrono::seconds(0)) == std::future_status::ready;
  }));
  EXPECT_FALSE(cal_bad.get()->success);

  // Disable -> standby -> calibrate succeeds and leaves axes disabled
  auto p_off = std::make_shared<piper_x_interfaces::srv::Enable::Request>();
  p_off->enable_request = false;
  auto p_fut = power_cli->async_send_request(p_off).future.share();
  ASSERT_TRUE(spin_until([&] {
    return p_fut.wait_for(std::chrono::seconds(0)) == std::future_status::ready;
  }));
  ASSERT_TRUE(p_fut.get()->enable_response);
  raw_mock->pos_[6] = -0.0108;
  raw_mock->status_.mode_feedback = 1;

  auto cal_ok = cal_cli->async_send_request(cal_req).future.share();
  ASSERT_TRUE(spin_until([&] {
    return cal_ok.wait_for(std::chrono::seconds(0)) == std::future_status::ready;
  }));
  EXPECT_TRUE(cal_ok.get()->success);
  EXPECT_DOUBLE_EQ(raw_mock->pos_[6], 0.0);
  EXPECT_FALSE(raw_mock->is_powered());

  exec.remove_node(driver);
  exec.remove_node(client_node);
  driver->shutdown_driver();
  std::filesystem::remove_all(tmp_dir);
}

}  // namespace
}  // namespace piper_x_driver

int main(int argc, char ** argv) {
  ::testing::InitGoogleTest(&argc, argv);
  const int ret = RUN_ALL_TESTS();
  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
  return ret;
}

namespace piper_x_driver { namespace {
TEST(PiperXDriverCppTest, CpvWirePositionsMatchPiperXUnitsSignsAndEchoAccounting) {
  const Vec6 q{{.1,.5,-.5,.2,.3,-.4}};
  const auto frames=encode_cpv_position(q);
  const std::array<int32_t,6> expected{{5730,28648,-28648,-11459,-17189,-22918}};
  detail::CanTxConfirmation confirm;
  confirm.accepted(frames.data(),frames.size());
  EXPECT_EQ(confirm.pending(),6u);
  for(size_t i=0;i<6;++i) {
    EXPECT_EQ(frames[i].can_id,0x181u+i); EXPECT_EQ(frames[i].dlc,7u);
    EXPECT_EQ(frames[i].data[0],'w'); EXPECT_EQ(frames[i].data[1],'p'); EXPECT_EQ(frames[i].data[2],'o');
    const auto & b=frames[i].data;
    int32_t value=static_cast<int32_t>((uint32_t(b[3])<<24)|(uint32_t(b[4])<<16)|(uint32_t(b[5])<<8)|b[6]);
    EXPECT_EQ(value,expected[i]);
    EXPECT_FALSE(confirm.observe(frames[i],false));
    EXPECT_TRUE(confirm.observe(frames[i],true));
  }
  EXPECT_TRUE(confirm.complete());
  // Every duplicate initial reference requires its own driver echo.
  confirm.accepted(frames.data(),frames.size()); confirm.accepted(frames.data(),frames.size());
  for(const auto & f:frames) confirm.observe(f,true);
  EXPECT_EQ(confirm.pending(),6u);
  for(const auto & f:frames) confirm.observe(f,true);
  EXPECT_TRUE(confirm.complete());
  auto bad=q; bad[2]=NAN; EXPECT_THROW(encode_cpv_position(bad),std::invalid_argument);
  bad=q; bad[3]=2.; EXPECT_THROW(encode_cpv_position(bad),std::invalid_argument);
}

TEST(PiperXDriverCppTest, CpvUsesDistinctAcknowledgementAndRetainedStopWithOptInJRecovery) {
  MockArm arm; arm.stream_mode_=5;
  arm.motor_position_=Vec6{{.1,.5,-.5,.2,.2,.2}}; arm.motor_ages_.fill(.005);
  arm.pos_={{.102,.516,-.493,.197,.201,.199,.02}}; arm.power(true,.02);
  double now=0.;
  const Vec6 kp{{17,16,15,4,3,3}},kd{{6,6,3,.6,.4,.1}};
  Controller ctrl(arm,[&]{return now;},std::nullopt,1,std::nullopt,
                  0,std::nullopt,.05,.02,5,0,.08,3,0,kp,kd);
  detail::JointHoldObservation observation;
  EXPECT_THROW(ctrl.adopt_bounded_joint_hold(observation),std::invalid_argument);
  ctrl.set_mode("joint_stream");
  const auto held=*ctrl.joint_stream_target;
  EXPECT_EQ(held,*arm.motor_position_);
  EXPECT_NEAR(arm.pos_[1]-held[1],.016,1e-12);
  arm.status_.mode_feedback=1; ctrl.watchdog(false);
  EXPECT_FALSE(ctrl.joint_stream_ready);
  arm.status_.mode_feedback=5; ctrl.watchdog(false);
  EXPECT_TRUE(ctrl.joint_stream_ready);
  auto target=held; target[2]+=.001; ctrl.joints(target,1);
  EXPECT_EQ(*arm.motor_position_,target);
  EXPECT_NEAR(arm.pos_[1]-target[1],.016,1e-12);
  ctrl.set_mode("joint_stream_hold"); arm.calls.clear(); ctrl.watchdog(false);
  EXPECT_TRUE(arm.calls.empty()); EXPECT_EQ(*ctrl.joint_stream_target,target);
  EXPECT_THROW(ctrl.joints(target,1),std::invalid_argument);
  ctrl.set_mode("joint_stream"); ctrl.watchdog(false);
  arm.status_.mode_feedback=1; arm.calls.clear(); ctrl.watchdog(false);
  EXPECT_TRUE(ctrl.joint_stream_latched); EXPECT_FALSE(ctrl.joint_stream_ready);
  EXPECT_TRUE(arm.calls.empty());
  // A separately configured J controller may recover only with explicit opt-in.
  arm.stream_mode_=1; arm.status_.mode_feedback=5;
  Controller recover(arm,[&]{return now;},std::nullopt,1,std::nullopt,
                  0,std::nullopt,.05,.02,5,0,.08,3,0,kp,kd);
  EXPECT_THROW(recover.set_mode("joint_stream"),std::invalid_argument);
  recover.joint_stream_recover_cpv_mode=true;
  arm.velocity_[3]=.02; EXPECT_THROW(recover.set_mode("joint_stream"),std::invalid_argument);
  arm.velocity_[3]=0.; arm.status_.ctrl_mode=2;
  EXPECT_THROW(recover.set_mode("joint_stream"),std::invalid_argument);
  arm.status_.ctrl_mode=1; recover.set_mode("joint_stream"); recover.watchdog(false);
  EXPECT_TRUE(recover.joint_stream_ready); EXPECT_EQ(arm.status_.mode_feedback,1);
}

TEST(PiperXDriverCppTest, CpvExtendedLeadStillLatchesOutOfBoundTargetWithoutWrite) {
  for (double configured : {.035, .035001}) {
    MockArm arm; arm.stream_mode_=5;
    arm.motor_position_=Vec6{{.1,.5,-.5,.2,.2,.2}}; arm.motor_ages_.fill(.005);
    arm.pos_={{.102,.516,-.493,.197,.201,.199,.02}}; arm.power(true,.02);
    const Vec6 kp{{17,16,15,4,3,3}},kd{{6,6,3,.6,.4,.1}};
    Controller ctrl(arm,[]{return 0.;},std::nullopt,1,std::nullopt,
                    0,std::nullopt,.05,.02,5,0,.08,3,0,kp,kd);
    ctrl.set_mode("joint_stream"); ctrl.watchdog(false);
    ctrl.joint_stream_max_lead=configured;
    const auto seed=*arm.motor_position_;
    auto target=seed; target[2]+=.034;
    arm.calls.clear();
    if (configured>.035) {
      EXPECT_THROW(ctrl.joints(target,1),std::invalid_argument);
    } else {
      ctrl.joints(target,1);
      EXPECT_EQ(*ctrl.joint_stream_target,target);
      arm.motor_position_=seed; // Stalled actuator: next target must fail.
      target[2]=seed[2]+.036;
      arm.calls.clear();
      try { ctrl.joints(target,1); FAIL() << "overrun accepted"; }
      catch (const std::invalid_argument & error) {
        const std::string detail=error.what();
        EXPECT_NE(detail.find("snapshot={\"candidate\":"),std::string::npos);
        EXPECT_NE(detail.find("\"measured\":[0.10000000000000001,0.5,-0.5"),std::string::npos);
        EXPECT_NE(detail.find("\"motor_kernel_stamp\":"),std::string::npos);
        EXPECT_NE(detail.find("\"motor_age_s\":[0.005"),std::string::npos);
        EXPECT_NE(detail.find("\"motor_coordinate\":true"),std::string::npos);
      }
    }
    EXPECT_TRUE(ctrl.joint_stream_latched);
    EXPECT_TRUE(arm.calls.empty());
  }
}

TEST(PiperXDriverCppTest, CpvLeadBoundaryAcceptsOnlyFloatingPointRoundoff) {
  for (bool retained : {false, true}) for (double extra : {0., 1e-12, .000001}) {
    SCOPED_TRACE(::testing::Message() << "retained=" << retained << " extra=" << extra);
    MockArm arm; arm.stream_mode_=5; arm.motor_ages_.fill(.005);
    arm.motor_position_=Vec6{{-.069,1.237,-1.056,1.321,.085,-.131}};
    std::copy_n(arm.motor_position_->begin(),6,arm.pos_.begin()); arm.power(true,.02);
    double now=0.;
    const Vec6 kp{{17,16,15,4,3,3}},kd{{6,6,3,.6,.4,.1}};
    Controller ctrl(arm,[&]{return now;},std::nullopt,1,std::nullopt,
                    0,std::nullopt,.05,.02,5,0,.08,3,0,kp,kd);
    ctrl.set_mode("joint_stream"); ctrl.watchdog(false);
    const auto target=*ctrl.joint_stream_target;
    ctrl.joint_stream_max_lead=.005;
    (*arm.motor_position_)[3]=1.3260000000000001+extra;
    ASSERT_GT(std::abs(target[3]-(*arm.motor_position_)[3]),.005);
    if (retained) {
      ctrl.set_mode("joint_stream_hold");
      auto geometry=std::make_shared<const detail::JointHoldGeometry>(
        load_arm_chain_model(),Vec3{{-.0022,-.034,.155}});
      detail::JointHoldObservation proof(5,geometry);
      for(int n=0;n<=13;++n) {
        now=1.+n*.01; arm.motor_stamps_.fill(100.+n*.01);
        proof.observe(arm.snapshot(),now);
      }
      ASSERT_TRUE(proof.complete()); now+=.005; arm.calls.clear();
      if(extra==0.) {
        EXPECT_NO_THROW(ctrl.adopt_bounded_joint_hold(proof));
        EXPECT_TRUE(ctrl.joint_stream_ready); EXPECT_FALSE(ctrl.joint_stream_latched);
      } else {
        EXPECT_THROW(ctrl.adopt_bounded_joint_hold(proof),std::invalid_argument);
        EXPECT_TRUE(ctrl.joint_stream_latched);
      }
      EXPECT_TRUE(arm.calls.empty());
    } else {
      arm.calls.clear();
      if(extra==0.) {
        EXPECT_NO_THROW(ctrl.joints(target,1));
        EXPECT_FALSE(ctrl.joint_stream_latched); EXPECT_FALSE(arm.calls.empty());
      } else {
        EXPECT_THROW(ctrl.joints(target,1),std::invalid_argument);
        EXPECT_TRUE(ctrl.joint_stream_latched); EXPECT_TRUE(arm.calls.empty());
      }
    }
    EXPECT_EQ(*ctrl.joint_stream_target,target);
  }
}

TEST(PiperXDriverCppTest, CpvPartialSeedDoesNotSelectModeOrRetrySuffix) {
  DatagramPair pair;
  ASSERT_EQ(::socketpair(AF_UNIX,SOCK_DGRAM|SOCK_NONBLOCK,0,pair.fd),0);
  int bytes=4096;
  ASSERT_EQ(::setsockopt(pair.fd[0],SOL_SOCKET,SO_SNDBUF,&bytes,sizeof(bytes)),0);
  struct can_frame filler{}; filler.can_id=0x700;
  size_t count=0;
  while(::send(pair.fd[0],&filler,sizeof(filler),MSG_DONTWAIT)>=0) ASSERT_LT(++count,1000u);
  ASSERT_GT(count,0u);
  ASSERT_EQ(::recv(pair.fd[1],&filler,sizeof(filler),MSG_DONTWAIT),sizeof(filler));
  const auto seed=encode_cpv_position(Vec6{{.1,.5,-.5,.2,.2,.2}});
  const auto selector=encode_mode_ctrl(1,5,1,0);
  detail::CanTxConfirmation confirm;
  size_t accepted=0;
  auto recorded=[&](const RawCanFrame *frames,size_t n) {
    accepted+=n; confirm.accepted(frames,n);
    // Force the unsent suffix to become writable: it still must not retry.
    while(::recv(pair.fd[1],&filler,sizeof(filler),MSG_DONTWAIT)>=0) {}
  };
  EXPECT_THROW({
    detail::send_can_batch(pair.fd[0],seed.data(),seed.size(),true,recorded,false);
    detail::send_can_batch(pair.fd[0],&selector,1,true);
  },std::runtime_error);
  EXPECT_GT(accepted,0u); EXPECT_LT(accepted,6u);
  EXPECT_EQ(confirm.pending(),accepted);
  EXPECT_EQ(::recv(pair.fd[1],&filler,sizeof(filler),MSG_DONTWAIT),-1);
}

TEST(PiperXDriverCppTest, BoundedCpvAllowsJointBoxWithinTcpBudgetAndRetainsTargetOnResume) {
  MockArm arm; arm.stream_mode_=5; arm.motor_ages_.fill(.005);
  arm.motor_position_=Vec6{{.1,.5,-.5,.2,.2,.2}};
  arm.pos_={{.102,.516,-.493,.197,.201,.199,.02}}; arm.power(true,.02);
  double now=1.; const Vec6 kp{{17,16,15,4,3,3}},kd{{6,6,3,.6,.4,.1}};
  Controller ctrl(arm,[&]{return now;},std::nullopt,1,std::nullopt,
                  0,std::nullopt,.05,.02,5,0,.08,3,0,kp,kd);
  ctrl.set_mode("joint_stream"); ctrl.watchdog(false); ctrl.set_mode("joint_stream_hold");
  const auto held=*ctrl.joint_stream_target;
  auto geometry=std::make_shared<const detail::JointHoldGeometry>(load_arm_chain_model(), Vec3{{-.0022,-.034,.155}});
  detail::JointHoldObservation observation(5,geometry);
  for(int i=0;i<=13;++i) {
    now=1.+i*.01; arm.motor_stamps_.fill(100.+i*.01);
    (*arm.motor_position_)[0]=.1+(i%2)*.001;
    arm.velocity_[0]=i%2?.048:-.047;
    observation.observe(arm.snapshot(),now);
  }
  ASSERT_TRUE(observation.complete()); now+=.005;
  arm.calls.clear(); ctrl.adopt_bounded_joint_hold(observation);
  EXPECT_TRUE(arm.calls.empty()); EXPECT_EQ(*ctrl.joint_stream_target,held);
  EXPECT_TRUE(ctrl.joint_stream_ready); EXPECT_FALSE(ctrl.joint_stream_latched);
  (*arm.motor_position_)[0]=.098;
  EXPECT_THROW(observation.require_current(arm.snapshot(),now),std::invalid_argument);
  (*arm.motor_position_)[0]=.1; (*arm.motor_position_)[3]+=.003;
  EXPECT_THROW(observation.require_current(arm.snapshot(),now),std::invalid_argument);
  (*arm.motor_position_)[3]-=.003; arm.velocity_[0]=.251;
  EXPECT_THROW(observation.require_current(arm.snapshot(),now),std::invalid_argument);
  arm.velocity_[0]=0.; arm.status_.mode_feedback=1;
  EXPECT_THROW(observation.require_current(arm.snapshot(),now),std::invalid_argument);
}

TEST(PiperXDriverCppTest, CpvHoldingBoxRejectsCombinedDisplacementAndIntermediateViolation) {
  auto geometry=std::make_shared<const detail::JointHoldGeometry>(load_arm_chain_model(), Vec3{{-.0022,-.034,.155}});
  EXPECT_THROW(detail::JointHoldObservation(5),std::invalid_argument);
  MockArm arm; arm.stream_mode_=5; arm.motor_ages_.fill(.005); arm.power(true,.02);
  arm.motor_position_=Vec6{{-.070,1.244,-1.031,1.303,.089,-.135}};
  for(size_t i=0;i<6;++i) arm.pos_[i]=(*arm.motor_position_)[i]+.002;
  arm.status_.mode_feedback=5;
  const auto initial=*arm.motor_position_;
  detail::JointHoldObservation observation(5,geometry);
  for(int n=0;n<=13;++n) {
    arm.motor_stamps_.fill(100.+n*.01);
    for(auto i : {0,3,5}) (*arm.motor_position_)[i]=initial[i]+(n%2)*.001;
    observation.observe(arm.snapshot(),1.+n*.01);
  }
  ASSERT_TRUE(observation.complete());
  // Individually legal one-step ranges can exceed the aggregate budget.
  for(size_t i=0;i<6;++i) (*arm.motor_position_)[i]=initial[i]+.001;
  EXPECT_THROW(observation.observe(arm.snapshot(),1.14),std::invalid_argument);
  *arm.motor_position_=initial;
  EXPECT_THROW(observation.observe(arm.snapshot(),1.15),std::invalid_argument);
  EXPECT_FALSE(observation.complete());
}

TEST(PiperXDriverCppTest, HoldingGeometryBoundsAllBoxCornersAcrossPostures) {
  const auto model=load_arm_chain_model(); const Vec3 tool{{-.0022,-.034,.155}};
  detail::JointHoldGeometry geometry(model,tool);
  // Include larger boxes to exercise the nonlinear margin, not just local FK.
  for(int pose=0;pose<12;++pose) for(double width : {.001,.03,.2}) {
    Vec6 lo{},hi{};
    for(size_t i=0;i<6;++i) {
      lo[i]=model.joint_lower[i]+(.15+.05*pose)*(model.joint_upper[i]-model.joint_lower[i]);
      hi[i]=lo[i]+width;
    }
    const double bound=geometry.span_bound(lo,hi);
    std::array<Vec3,64> points;
    for(int mask=0;mask<64;++mask) {
      Vec6 q; for(size_t i=0;i<6;++i) q[i]=(mask&(1<<i))?hi[i]:lo[i];
      points[mask]=fast_fk_with_model(model,q,tool).centers[6];
    }
    for(const auto & a:points) for(const auto & b:points)
      EXPECT_LE(std::hypot(a[0]-b[0],a[1]-b[1],a[2]-b[2]),bound+1e-12);
  }
}

TEST(PiperXDriverCppTest, CpvTwoStepWristHoldStillRequiresCombinedBudgetAndVelocityBound) {
  auto geometry=std::make_shared<const detail::JointHoldGeometry>(load_arm_chain_model(), Vec3{{-.0022,-.034,.155}});
  MockArm arm; arm.stream_mode_=5; arm.motor_ages_.fill(.005); arm.power(true,.02);
  arm.motor_position_=Vec6{{-.068,1.241,-1.054,1.324,.087,-.131}};
  for(size_t i=0;i<6;++i) arm.pos_[i]=(*arm.motor_position_)[i]+.002;
  arm.status_.mode_feedback=5;
  const auto initial=*arm.motor_position_;
  detail::JointHoldObservation observation(5,geometry);
  for(int n=0;n<=13;++n) {
    arm.motor_stamps_.fill(100.+n*.01);
    (*arm.motor_position_)[4]=initial[4]+(n%2)*.002;
    arm.velocity_[4]=n%2?.243:-.243;
    observation.observe(arm.snapshot(),1.+n*.01);
  }
  ASSERT_TRUE(observation.complete());
  arm.velocity_[4]=.501;
  EXPECT_THROW(observation.require_current(arm.snapshot(),1.135),std::invalid_argument);
  arm.velocity_[4]=0.; (*arm.motor_position_)[2]+=.002;
  // Both axes separately fit two reporting steps; their TCP box does not.
  EXPECT_THROW(observation.require_current(arm.snapshot(),1.135),std::invalid_argument);
}

TEST(PiperXDriverCppTest, CpvHoldingSpeedMatchesIndependentFiniteDifference) {
  const auto chain=load_arm_chain_model(); const Vec3 tool{{-.0022,-.034,.155}};
  detail::JointHoldGeometry geometry(chain,tool);
  for(int pose=0;pose<12;++pose) {
    Vec6 q{},v{},next{};
    for(size_t i=0;i<6;++i) {
      q[i]=chain.joint_lower[i]+(.15+.05*pose)*(chain.joint_upper[i]-chain.joint_lower[i]);
      v[i]=.2*std::sin(double(pose+i)); next[i]=q[i]+v[i]*1e-7;
    }
    const auto a=fast_fk_with_model(chain,q,tool).centers[6];
    const auto b=fast_fk_with_model(chain,next,tool).centers[6];
    EXPECT_NEAR(geometry.tcp_speed(q,v),std::hypot(b[0]-a[0],b[1]-a[1],b[2]-a[2])/1e-7,1e-7);
  }
}

TEST(PiperXDriverCppTest, CpvHoldingRejectsCombinedTcpSpeedDespiteLegalAxes) {
  auto geometry=std::make_shared<const detail::JointHoldGeometry>(load_arm_chain_model(), Vec3{{-.0022,-.034,.155}});
  MockArm arm; arm.stream_mode_=5; arm.motor_ages_.fill(.005); arm.power(true,.02);
  arm.motor_position_=Vec6{{-.068,1.241,-1.054,1.324,.087,-.131}};
  for(size_t i=0;i<6;++i) arm.pos_[i]=(*arm.motor_position_)[i]+.002;
  arm.status_.mode_feedback=5;
  detail::JointHoldObservation observation(5,geometry);
  for(int n=0;n<=13;++n) {
    arm.motor_stamps_.fill(100.+n*.01);
    arm.velocity_[0]=.083;
    observation.observe(arm.snapshot(),1.+n*.01);
  }
  ASSERT_TRUE(observation.complete());
  double maximum=0.; Vec6 worst{};
  for(int mask=0;mask<64;++mask) {
    Vec6 v{}; for(size_t i=0;i<6;++i) v[i]=detail::JointHoldObservation::cpv_speed_bounds[i]*((mask&(1<<i))?1:-1);
    const double speed=geometry->tcp_speed(*arm.motor_position_,v);
    if(speed>maximum) { maximum=speed; worst=v; }
  }
  ASSERT_GT(maximum,.1); arm.velocity_=worst;
  EXPECT_THROW(observation.require_current(arm.snapshot(),1.135),std::invalid_argument);
}

} 
TEST(PiperXDriverCppTest, LinearZeroHoldRequiresActualFreshPosePartsAndExistingStationaryMit) {
  MockArm arm; arm.motor_ages_.fill(.005); arm.motor_stamps_.fill(100.);
  arm.motor_position_=Vec6{{.1,.5,-.5,.2,.2,.2}};arm.power(true,.02);arm.mode("mit");
  LinearHoldSample sample;sample.unix_time=100.005;sample.feedback=arm.snapshot();
  sample.pose_age.fill(.005);sample.pose_stamp.fill(100.);
  EXPECT_NO_THROW(detail::require_linear_hold_entry(sample));
  for(size_t part=0;part<3;++part) {
    auto bad=sample;bad.pose_age[part]=.051;
    EXPECT_THROW(detail::require_linear_hold_entry(bad),std::runtime_error);
    bad=sample;bad.pose_stamp[part]=-1.;
    EXPECT_THROW(detail::require_linear_hold_entry(bad),std::runtime_error);
  }
  auto bad=sample;bad.feedback.status->mode_feedback=2;
  EXPECT_THROW(detail::require_linear_hold_entry(bad),std::runtime_error);
  bad=sample;bad.feedback.status->ctrl_mode=2;
  EXPECT_THROW(detail::require_linear_hold_entry(bad),std::runtime_error);
  bad=sample;bad.feedback.physical_teach_pending=true;
  EXPECT_THROW(detail::require_linear_hold_entry(bad),std::runtime_error);
  bad=sample;bad.feedback.velocity[3]=.0201;
  EXPECT_THROW(detail::require_linear_hold_entry(bad),std::runtime_error);
  bad=sample;bad.feedback.pose.reset();
  EXPECT_THROW(detail::require_linear_hold_entry(bad),std::runtime_error);
  auto standby=sample;standby.feedback.status->ctrl_mode=0;standby.feedback.status->mode_feedback=0;
  EXPECT_NO_THROW(detail::require_linear_hold_entry(standby));
  standby.feedback.status->ctrl_mode=1;
  EXPECT_THROW(detail::require_linear_hold_entry(standby),std::runtime_error);
  auto cancelled_destination=sample;cancelled_destination.feedback.status->motion_status=1;
  EXPECT_NO_THROW(detail::require_linear_hold_entry(cancelled_destination));
  cancelled_destination.feedback.status->ctrl_mode=0;cancelled_destination.feedback.status->mode_feedback=0;
  EXPECT_NO_THROW(detail::require_linear_hold_entry(cancelled_destination));
  cancelled_destination.feedback.velocity[0]=.021;
  EXPECT_THROW(detail::require_linear_hold_entry(cancelled_destination),std::runtime_error);
}

TEST(PiperXDriverCppTest, LinearZeroHoldBoundsMotorGeometryAndVelocityWithoutCallingItAccuracy) {
  MockArm arm;arm.power(true,.02);arm.mode("mit");arm.motor_ages_.fill(.005);
  arm.motor_stamps_.fill(100.);arm.motor_position_=Vec6{{-.068,1.24,-1.057,1.322,.088,-.133}};
  LinearHoldSample origin;origin.unix_time=100.005;origin.feedback=arm.snapshot();
  origin.pose_age.fill(.005);origin.pose_stamp.fill(100.);
  detail::JointHoldGeometry geometry(load_arm_chain_model(),Vec3{{-.0022,-.034,.155}});
  auto current=origin;current.feedback.status->mode_feedback=2;
  EXPECT_NO_THROW(detail::require_linear_hold_envelope(origin,current,geometry));
  (*current.feedback.motor_position)[3]+=.001;
  EXPECT_NO_THROW(detail::require_linear_hold_envelope(origin,current,geometry));
  EXPECT_GT(detail::linear_hold_displacement(origin,current,geometry),0.);
  current=origin;(*current.feedback.motor_position)[2]+=.014;
  EXPECT_THROW(detail::require_linear_hold_envelope(origin,current,geometry),std::runtime_error);
  current=origin;(*current.feedback.motor_position)[5]+=.01501;
  EXPECT_THROW(detail::require_linear_hold_envelope(origin,current,geometry),std::runtime_error);
  current=origin;current.feedback.velocity[3]=.251;
  EXPECT_THROW(detail::require_linear_hold_envelope(origin,current,geometry),std::runtime_error);
  current=origin;current.feedback.motor_stamp[0]=99.99;
  EXPECT_THROW(detail::require_linear_hold_envelope(origin,current,geometry),std::runtime_error);
}

TEST(PiperXDriverCppTest, LinearShortStepObservationMarginDoesNotRelaxZeroHoldOrAxisBounds) {
  MockArm arm;arm.power(true,.02);arm.mode("mit");arm.motor_ages_.fill(.005);
  arm.motor_stamps_.fill(100.);arm.motor_position_=Vec6{{-.068,1.24,-1.057,1.322,.088,-.133}};
  LinearHoldSample origin;origin.unix_time=100.005;origin.feedback=arm.snapshot();
  origin.pose_age.fill(.005);origin.pose_stamp.fill(100.);
  detail::JointHoldGeometry geometry(load_arm_chain_model(),Vec3{{-.0022,-.034,.155}});
  auto current=origin;current.feedback.velocity[2]=.25;
  ASSERT_GT(geometry.tcp_speed(*current.feedback.motor_position,current.feedback.velocity),.08);
  ASSERT_LT(geometry.tcp_speed(*current.feedback.motor_position,current.feedback.velocity),.15);
  EXPECT_THROW(detail::require_linear_hold_envelope(origin,current,geometry),std::runtime_error);
  EXPECT_NO_THROW(detail::require_linear_hold_envelope(origin,current,geometry,true));
  current.feedback.velocity[2]=.251;
  EXPECT_THROW(detail::require_linear_hold_envelope(origin,current,geometry,true),std::runtime_error);
  current=origin;current.feedback.velocity={{0,.25,.25,.25,0,0}};
  ASSERT_GT(geometry.tcp_speed(*current.feedback.motor_position,current.feedback.velocity),.15);
  EXPECT_THROW(detail::require_linear_hold_envelope(origin,current,geometry,true),std::runtime_error);
}

TEST(PiperXDriverCppTest, LinearRecoveryFineBudgetDoesNotRelaxMotorOrCombinedBounds) {
  MockArm arm;arm.power(true,.02);arm.mode("mit");arm.motor_ages_.fill(.005);
  arm.motor_stamps_.fill(100.);arm.motor_position_=Vec6{{-.068,1.24,-1.057,1.322,.088,-.133}};
  LinearHoldSample origin;origin.unix_time=100.005;origin.feedback=arm.snapshot();
  origin.pose_age.fill(.005);origin.pose_stamp.fill(100.);origin.fine_stamp.fill(100.);
  origin.feedback.status->ctrl_mode=0;origin.feedback.status->mode_feedback=0;
  std::copy_n(origin.feedback.motor_position->begin(),6,origin.feedback.position->begin());
  detail::JointHoldGeometry geometry(load_arm_chain_model(),Vec3{{-.0022,-.034,.155}});
  auto changed=origin;changed.unix_time+=.01;changed.fine_stamp.fill(100.01);
  changed.feedback.motor_stamp.fill(100.01);
  (*changed.feedback.position)[2]+=.0018;
  detail::LinearRecoveryObservation fine_ok(geometry);fine_ok.observe(origin,0);
  EXPECT_NO_THROW(fine_ok.observe(changed,0));
  detail::LinearRecoveryObservation motor_bad(geometry);motor_bad.observe(origin,0);
  (*changed.feedback.motor_position)[2]+=.002;
  EXPECT_THROW(motor_bad.observe(changed,0),std::runtime_error);
  changed=origin;changed.unix_time+=.01;changed.fine_stamp.fill(100.01);
  changed.feedback.motor_stamp.fill(100.01);
  (*changed.feedback.position)[1]+=.0018;(*changed.feedback.position)[2]+=.0018;
  detail::LinearRecoveryObservation fine_bad(geometry);fine_bad.observe(origin,0);
  EXPECT_THROW(fine_bad.observe(changed,0),std::runtime_error);
}

TEST(PiperXDriverCppTest, ReviewedX5J4MarginDoesNotChangeOtherAxesOrZeroHold) {
  MockArm arm;arm.power(true,.02);arm.mode("mit");arm.motor_ages_.fill(.005);
  arm.motor_stamps_.fill(100.);arm.motor_position_=Vec6{{-.068,1.24,-1.057,1.322,.088,-.133}};
  LinearHoldSample origin;origin.unix_time=100.005;origin.feedback=arm.snapshot();
  origin.pose_age.fill(.005);origin.pose_stamp.fill(100.);
  detail::JointHoldGeometry geometry(load_arm_chain_model(),Vec3{{-.0022,-.034,.155}});
  auto current=origin;current.feedback.velocity[3]=-.4;
  EXPECT_NO_THROW(detail::require_linear_hold_envelope(origin,current,geometry,true,true));
  EXPECT_THROW(detail::require_linear_hold_envelope(origin,current,geometry,true,false),std::runtime_error);
  EXPECT_THROW(detail::require_linear_hold_envelope(origin,current,geometry,false,true),std::runtime_error);
  current.feedback.velocity[3]=-.501;
  EXPECT_THROW(detail::require_linear_hold_envelope(origin,current,geometry,true,true),std::runtime_error);
  current=origin;current.feedback.velocity[5]=.251;
  EXPECT_THROW(detail::require_linear_hold_envelope(origin,current,geometry,true,true),std::runtime_error);
}

TEST(PiperXDriverCppTest, TerminatedLinearRecoveryMarginKeepsActualOriginAndFineBudgets) {
  MockArm arm;arm.power(true,.02);arm.mode("mit");arm.motor_ages_.fill(.005);arm.motor_stamps_.fill(100.);
  arm.motor_position_=Vec6{{-.068,1.24,-1.057,1.322,.088,-.133}};
  LinearHoldSample origin;origin.unix_time=100.005;origin.feedback=arm.snapshot();
  origin.pose_age.fill(.005);origin.pose_stamp.fill(100.);origin.fine_stamp.fill(100.);
  origin.feedback.status->ctrl_mode=0;origin.feedback.status->mode_feedback=2;
  std::copy_n(origin.feedback.motor_position->begin(),6,origin.feedback.position->begin());
  detail::JointHoldGeometry geometry(load_arm_chain_model(),Vec3{{-.0022,-.034,.155}});
  auto shifted=[&](double t,double motor,double fine) {
    auto s=origin;s.unix_time+=t;s.fine_stamp.fill(100.+t);s.feedback.motor_stamp.fill(100.+t);
    (*s.feedback.motor_position)[3]+=motor;(*s.feedback.position)[3]+=fine;return s;
  };
  detail::LinearRecoveryObservation special(geometry,true);special.observe(origin);
  EXPECT_NO_THROW(special.observe(shifted(.01,.002,.0015)));
  EXPECT_NO_THROW(special.observe(shifted(.02,-.002,-.0015)));
  detail::LinearRecoveryObservation ordinary(geometry);ordinary.observe(origin);
  ordinary.observe(shifted(.01,.002,.0015));
  EXPECT_THROW(ordinary.observe(shifted(.02,-.002,-.0015)),std::runtime_error);
  detail::LinearRecoveryObservation origin_bad(geometry,true);origin_bad.observe(origin);
  EXPECT_THROW(origin_bad.observe(shifted(.01,.0045,.003)),std::runtime_error);
  detail::LinearRecoveryObservation fine_bad(geometry,true);fine_bad.observe(origin);
  EXPECT_THROW(fine_bad.observe(shifted(.01,0.,.004)),std::runtime_error);
  detail::LinearRecoveryObservation wider_origin(geometry,true,true);wider_origin.observe(origin);
  EXPECT_NO_THROW(wider_origin.observe(shifted(.01,.0045,.003)));
  auto outside_origin=shifted(.01,.0049,.003);
  (*outside_origin.feedback.motor_position)[2]+=.001;
  detail::LinearRecoveryObservation wider_bad(geometry,true,true);wider_bad.observe(origin);
  EXPECT_THROW(wider_bad.observe(outside_origin),std::runtime_error);
  detail::LinearRecoveryObservation dual_bad(geometry,true,true);dual_bad.observe(origin);
  EXPECT_THROW(dual_bad.observe(shifted(.01,.0045,0.)),std::runtime_error);
  EXPECT_THROW((detail::LinearRecoveryObservation(geometry,false,true)),std::invalid_argument);
  auto auxiliary_ok=shifted(.01,.001,.004);auxiliary_ok.feedback.velocity[4]=.245;
  detail::LinearRecoveryObservation auxiliary(geometry,true,true,true);auxiliary.observe(origin);
  EXPECT_NO_THROW(auxiliary.observe(auxiliary_ok));
  detail::LinearRecoveryObservation old_velocity(geometry,true,true);old_velocity.observe(origin);
  EXPECT_THROW(old_velocity.observe(auxiliary_ok),std::runtime_error);
  auto auxiliary_bad=shifted(.01,.001,.0048);
  detail::LinearRecoveryObservation excessive_fine(geometry,true,true,true);excessive_fine.observe(origin);
  EXPECT_THROW(excessive_fine.observe(auxiliary_bad),std::runtime_error);
  auto bad_speed=origin;bad_speed.feedback.velocity[4]=.301;
  detail::LinearRecoveryObservation excessive_velocity(geometry,true,true,true);
  EXPECT_THROW(excessive_velocity.observe(bad_speed),std::runtime_error);
  EXPECT_THROW((detail::LinearRecoveryObservation(geometry,true,false,true)),std::invalid_argument);


}

TEST(PiperXDriverCppTest, AnalyticVelocityEncodingPreservesDampingDemandWithinTorqueResolution) {
  for(double velocity : {-.5,-.35001,-.02198,-.001,0.,.001,.02198,.35001,.5})
    for(double damping : {0.,.277,1.15,2.5,24.5,27.95085}) {
      MitTarget cmd;cmd.position.fill(.123456);cmd.velocity.fill(velocity);
      cmd.kp.fill(240.);cmd.kd.fill(damping);cmd.torque.fill(.073);
      const auto old=encode_mit_command(cmd);cmd.direct_analytic_velocity=true;
      const auto frames=encode_mit_command(cmd);
      for(size_t j=0;j<6;++j) {
        const auto & f=frames[j].data;
        for(size_t k=0;k<6;++k) EXPECT_EQ(f[k],old[j].data[k]);
        EXPECT_EQ(f[6]&0xf0,old[j].data[6]&0xf0);
        const double v=((f[2]<<4)|(f[3]>>4))*90./4095.-45.;
        const double kd=(((f[5]<<4)|(f[6]>>4))*10./4095.-5.)*MIT_GAIN_SCALE[j];
        const double torque=(((f[6]&15)<<8)|f[7])*32./4095.-16.;
        const double wanted=.073+std::min(damping,5.*MIT_GAIN_SCALE[j])*velocity;
        EXPECT_NEAR(torque*JOINT_TORQUE_C[j]+kd*v,wanted,32.*JOINT_TORQUE_C[j]/4095.+1e-10);
      }
    }
}

TEST(PiperXDriverCppTest, AnalyticVelocityEncodingClampsAndDoesNotCompensateOutsideVelocityRange) {
  MitTarget cmd;cmd.direct_analytic_velocity=true;cmd.velocity.fill(60.);cmd.kd.fill(.02);
  auto high=encode_mit_command(cmd);cmd.velocity.fill(45.);auto edge=encode_mit_command(cmd);
  for(size_t j=0;j<6;++j) EXPECT_EQ(high[j].data,edge[j].data);
  cmd.velocity[3]=std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(encode_mit_command(cmd),std::invalid_argument);
}

TEST(PiperXDriverCppTest, AnalyticWireVelocityTimeoutAndShutdownResetToExistingPositionHold) {
  MockArm arm;double now=0.;
  arm.motor_position_=Vec6{{0.,.5,-.5,0.,0.,0.}};arm.motor_ages_.fill(0.);
  Controller ctrl(arm,[&]{return now;},std::nullopt,0.,std::nullopt,0.,std::nullopt,
    .05,.02,5.,0.,.08,3.,0.,Vec6{{500,500,500,240,45,36}},Vec6{{8,28,24.5,2.5,1.15,.277}});
  ctrl.position_hold_on_timeout=true;ctrl.mit_velocity_reference_only=true;ctrl.start_mit();
  auto cmd=*ctrl.mit_target;cmd.velocity.fill(.1);cmd.torque.fill(.073);
  ctrl.mit(cmd);ctrl.watchdog(false);EXPECT_EQ(arm.mit_out_->velocity,Vec6{});
  cmd.direct_analytic_velocity=true;now+=.01;ctrl.mit(cmd);ctrl.watchdog(false);
  ASSERT_TRUE(arm.mit_out_->direct_analytic_velocity);EXPECT_EQ(arm.mit_out_->velocity,cmd.velocity);
  const auto held=cmd.position;now+=.3;ctrl.watchdog(false);
  EXPECT_FALSE(ctrl.mit_target->direct_analytic_velocity);EXPECT_FALSE(arm.mit_out_->direct_analytic_velocity);
  EXPECT_EQ(arm.mit_out_->velocity,Vec6{});EXPECT_EQ(ctrl.mit_target->position,held);
  now+=.01;ctrl.mit(cmd);ctrl.watchdog(false);EXPECT_TRUE(ctrl.shutdown_hold());
  EXPECT_FALSE(ctrl.mit_target->direct_analytic_velocity);EXPECT_FALSE(arm.mit_out_->direct_analytic_velocity);
  EXPECT_EQ(arm.mit_out_->velocity,Vec6{});EXPECT_EQ(ctrl.mit_target->torque,Vec6{});
}

}  // namespace piper_x_driver

namespace piper_x_driver {

TEST(PiperXDriverCppTest, GravityPositionAllocationConservesSupportAndCommandTorque) {
  const Vec6 gains{{40.,40.,40.,96.,45.,36.}}, damping{{2.,2.,2.,1.5,1.15,.277}};
  for (const double fraction : {0., .25, 1.}) {
    MockArm arm; arm.pos_={{-.066,1.238,-1.055,1.322,.088,-.133,.02}};
    arm.motor_position_=Vec6{{-.066,1.238,-1.055,1.322,.088,-.133}};arm.motor_ages_.fill(0.);
    double now=0.; Vec6 allocation{{1.,1.,1.,fraction,1.,1.}};
    Controller ctrl(arm,[&]{return now;},std::nullopt,1.,std::nullopt,0.,std::nullopt,
      .05,.02,5.,0.,.08,3.,0.,gains,damping,DEFAULT_JOINT_STIFFNESS_LIMITS,allocation);
    EXPECT_TRUE(arm.calls.empty());
    EXPECT_EQ(ctrl.gravity_position_fraction(),allocation);
    ctrl.position_hold_on_timeout=true;
    ctrl.start_mit();
    MitTarget cmd; cmd.kp=gains;cmd.kd=damping;
    for (size_t j=0;j<6;++j) cmd.position[j]=arm.pos_[j];
    cmd.torque[3]=.3;
    now+=.005;ctrl.mit(cmd);ctrl.watchdog(false);
    ASSERT_TRUE(arm.mit_out_.has_value());
    auto check=[&](const MitTarget & output,const Vec6 & nominal,const Vec6 & torque) {
      for(size_t j=0;j<6;++j) {
        EXPECT_NEAR(output.position[j]-nominal[j],output.gravity_offset[j],1e-12);
        EXPECT_NEAR(output.gravity_offset[j]*output.kp[j]+output.torque[j],ctrl.gravity[j]+torque[j],1e-12);
      }
    };
    check(*arm.mit_out_,cmd.position,cmd.torque);
    EXPECT_GT(std::abs(ctrl.gravity[3]),.01);
    EXPECT_NEAR(arm.mit_out_->gravity_offset[3],fraction*ctrl.gravity[3]/gains[3],1e-12);
    if(fraction==0.) EXPECT_DOUBLE_EQ(arm.mit_out_->position[3],cmd.position[3]);
    // Explicit shutdown retains gravity support, clears the diagnostic force,
    // and does not silently revert allocation while holding.
    EXPECT_TRUE(ctrl.shutdown_hold());
    ASSERT_TRUE(arm.mit_out_.has_value());
    for(size_t j=0;j<6;++j)
      EXPECT_NEAR(arm.mit_out_->gravity_offset[j]*arm.mit_out_->kp[j]+arm.mit_out_->torque[j],ctrl.gravity[j],1e-12);
    EXPECT_EQ(ctrl.gravity_position_fraction(),allocation);
  }
}

TEST(PiperXDriverCppTest, GravityPositionAllocationFallbackAndOffsetClippingConserveTorque) {
  MockArm arm;double now=0.;Vec6 gains{{.1,.1,.1,.1,.1,.1}},damping{{1.,1.,1.,1.,1.,1.}};
  Vec6 allocation{{.5,.5,.5,.5,.5,.5}};
  Controller ctrl(arm,[&]{return now;},std::nullopt,1.,std::nullopt,0.,std::nullopt,
    .05,.02,5.,0.,.08,3.,0.,gains,damping,DEFAULT_JOINT_STIFFNESS_LIMITS,allocation);
  ctrl.start_mit();
  for(const double kp : {0.,2.}) {
    MitTarget cmd;cmd.kp.fill(kp);cmd.kd=damping;
    for(size_t j=0;j<6;++j)cmd.position[j]=arm.pos_[j];
    now+=.005;ctrl.mit(cmd);ctrl.watchdog(false);
    ASSERT_TRUE(arm.mit_out_.has_value());
    for(size_t j=0;j<6;++j) {
      const auto & out=*arm.mit_out_;
      EXPECT_LE(std::abs(out.gravity_offset[j]),1.);
      EXPECT_NEAR(out.gravity_offset[j]*out.kp[j]+out.torque[j],ctrl.gravity[j],1e-12);
      if(kp==0.) EXPECT_DOUBLE_EQ(out.gravity_offset[j],0.);
    }
  }
}

TEST(PiperXDriverCppTest, GravityPositionAllocationRejectsInvalidBeforeAnyBackendCall) {
  for(const double invalid : {-0.01,1.01,std::numeric_limits<double>::quiet_NaN(),
      std::numeric_limits<double>::infinity()}) {
    MockArm arm;Vec6 allocation{{1.,1.,1.,invalid,1.,1.}}, gains{{10.,10.,10.,10.,10.,10.}};
    EXPECT_THROW((Controller(arm,[]{return 0.;},std::nullopt,1.,std::nullopt,0.,std::nullopt,
      .05,.02,5.,0.,.08,3.,0.,gains,gains,DEFAULT_JOINT_STIFFNESS_LIMITS,allocation)),std::invalid_argument);
    EXPECT_TRUE(arm.calls.empty());
  }
}

}  // namespace piper_x_driver

TEST(PiperXDriverCppTest, LowKiFineRecoveryKeepsCombinedBudgetAndCannotAuthorizeAdoption) {
  using namespace piper_x_driver;
  auto geometry=std::make_shared<const detail::JointHoldGeometry>(load_arm_chain_model(),Vec3{{-.0022,-.034,.155}});
  EXPECT_THROW(detail::JointHoldObservation(1,geometry,true),std::invalid_argument);
  MockArm arm;arm.stream_mode_=5;arm.motor_ages_.fill(.005);arm.power(true,.02);
  arm.motor_position_=Vec6{{-.067,1.237,-1.054,1.320,.084,-.131}};
  for(size_t i=0;i<6;++i)arm.pos_[i]=(*arm.motor_position_)[i]+.002;
  arm.status_.mode_feedback=5;const auto initial=arm.pos_;
  detail::JointHoldObservation normal(5,geometry),recovery(5,geometry,true);
  for(int n=0;n<=13;++n) {
    arm.motor_stamps_.fill(100.+n*.01);arm.pos_[3]=initial[3]+(n%2)*.002094395;
    recovery.observe(arm.snapshot(),1.+n*.01);
    if(n==0)normal.observe(arm.snapshot(),1.);
    if(n==1)EXPECT_THROW(normal.observe(arm.snapshot(),1.01),std::invalid_argument);
  }
  ASSERT_TRUE(recovery.complete());double now=1.13;
  Controller ctrl(arm,[&]{return now;},std::nullopt,1.,std::nullopt,0.,std::nullopt,
    .05,.02,5.,0.,.08,3.,0.,Vec6{{17,16,15,4,3,3}},Vec6{{6,6,3,.6,.4,.1}});
  EXPECT_THROW(ctrl.adopt_bounded_joint_hold(recovery),std::invalid_argument);
  // J4 is under its 3mrad span, but its full fine TCP box exceeds .75mm.
  arm.pos_[3]=initial[3]+.00295;arm.motor_stamps_.fill(100.14);
  EXPECT_THROW(recovery.observe(arm.snapshot(),1.14),std::invalid_argument);
  EXPECT_FALSE(recovery.complete());
  arm.pos_=initial;
  EXPECT_THROW(recovery.observe(arm.snapshot(),1.15),std::invalid_argument);
  detail::JointHoldObservation other_axis(5,geometry,true);arm.motor_stamps_.fill(101.);
  other_axis.observe(arm.snapshot(),2.);arm.pos_[4]+=.00006;arm.motor_stamps_.fill(101.01);
  EXPECT_THROW(other_axis.observe(arm.snapshot(),2.01),std::invalid_argument);
}

TEST(PiperXDriverCppTest, Pp625MaintenanceProofCannotAuthorizeMotionAdoption) {
  using namespace piper_x_driver;
  auto geometry=std::make_shared<const detail::JointHoldGeometry>(load_arm_chain_model(),Vec3{{-.0022,-.034,.155}});
  EXPECT_THROW(detail::JointHoldObservation(1,geometry,false,true),std::invalid_argument);
  EXPECT_THROW(detail::JointHoldObservation(5,geometry,true,true),std::invalid_argument);
  MockArm arm;arm.stream_mode_=5;arm.motor_ages_.fill(.005);arm.power(true,.02);
  arm.motor_position_=Vec6{{-.052,1.452,-1.252,1.309,.086,-.117}};
  for(size_t i=0;i<6;++i)arm.pos_[i]=(*arm.motor_position_)[i]+.002;
  arm.status_.mode_feedback=5;
  detail::JointHoldObservation recovery(5,geometry,false,true);
  for(int n=0;n<=13;++n) {
    arm.motor_stamps_.fill(100.+n*.01);
    recovery.observe(arm.snapshot(),1.+n*.01);
  }
  ASSERT_TRUE(recovery.complete());ASSERT_TRUE(recovery.pp_restoration());double now=1.13;
  Controller ctrl(arm,[&]{return now;},std::nullopt,1.,std::nullopt,0.,std::nullopt,
    .05,.02,5.,0.,.08,3.,0.,Vec6{{17,16,15,4,3,3}},Vec6{{6,6,3,.6,.4,.1}});
  EXPECT_THROW(ctrl.adopt_bounded_joint_hold(recovery),std::invalid_argument);
}

TEST(PiperXDriverCppTest, Ki900RecoveryProofCannotAuthorizeMotionAndKeepsSpatialBudget) {
  using namespace piper_x_driver;
  auto geometry=std::make_shared<const detail::JointHoldGeometry>(load_arm_chain_model(),Vec3{{-.0022,-.034,.155}});
  EXPECT_THROW(detail::JointHoldObservation(5,geometry,false,false,true),std::invalid_argument);
  EXPECT_THROW(detail::JointHoldObservation(5,geometry,true,true,true),std::invalid_argument);
  MockArm arm;arm.stream_mode_=5;arm.motor_ages_.fill(.005);arm.power(true,.02);
  arm.motor_position_=Vec6{{-.062,1.235,-1.04,1.297,.08,-.127}};
  for(size_t i=0;i<6;++i)arm.pos_[i]=(*arm.motor_position_)[i]+.002;
  arm.status_.mode_feedback=5;const auto initial=arm.pos_;
  detail::JointHoldObservation recovery(5,geometry,true,false,true);
  for(int n=0;n<=13;++n) {
    arm.motor_stamps_.fill(100.+n*.01);arm.pos_[3]=initial[3]+(n%2)*.002;
    recovery.observe(arm.snapshot(),1.+n*.01);
  }
  ASSERT_TRUE(recovery.complete());ASSERT_TRUE(recovery.low_ki_restoration());double now=1.13;
  Controller ctrl(arm,[&]{return now;},std::nullopt,1.,std::nullopt,0.,std::nullopt,
    .05,.02,5.,0.,.08,3.,0.,Vec6{{17,16,15,4,3,3}},Vec6{{6,6,3,.6,.4,.1}});
  EXPECT_THROW(ctrl.adopt_bounded_joint_hold(recovery),std::invalid_argument);
  arm.pos_[3]=initial[3]+.00295;arm.motor_stamps_.fill(100.14);
  EXPECT_THROW(recovery.observe(arm.snapshot(),1.14),std::invalid_argument);
  EXPECT_FALSE(recovery.complete());
}
