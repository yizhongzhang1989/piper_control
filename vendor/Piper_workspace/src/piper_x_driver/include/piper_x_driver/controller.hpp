#pragma once

#include "piper_x_driver/joint_hold_observation.hpp"

#include <array>
#include <cstdint>
#include <deque>
#include <functional>
#include <optional>
#include <string>

#include "piper_x_driver/can_protocol.hpp"
#include "piper_x_driver/configuration.hpp"
#include "piper_x_driver/friction.hpp"
#include "piper_x_driver/gravity.hpp"
#include "piper_x_driver/socketcan_arm.hpp"

namespace piper_x_driver {

inline constexpr Vec6 SLIDER_LOWER = {{
  -150.0 * 3.14159265358979323846 / 180.0,
  0.0,
  -170.0 * 3.14159265358979323846 / 180.0,
  -89.0 * 3.14159265358979323846 / 180.0,
  -89.0 * 3.14159265358979323846 / 180.0,
  -170.0 * 3.14159265358979323846 / 180.0,
}};
inline constexpr Vec6 SLIDER_UPPER = {{
  150.0 * 3.14159265358979323846 / 180.0,
  180.0 * 3.14159265358979323846 / 180.0,
  0.0,
  89.0 * 3.14159265358979323846 / 180.0,
  89.0 * 3.14159265358979323846 / 180.0,
  170.0 * 3.14159265358979323846 / 180.0,
}};

inline constexpr double TARGET_STALE_SECONDS = 0.05;

double compute_adaptive_stiffness_scale(
  double position_error,
  double scale,
  double b = 0.08,
  double power = 3.0);

bool mit_feedback_ready(const Feedback & sample) noexcept;

class RateMeter {
public:
  explicit RateMeter(double window = 1.0) noexcept : window_(window) {}

  void mark(double now) noexcept {
    stamps_[(head_ + size_) & (kCapacity - 1)] = now;
    if (size_ < kCapacity) {
      ++size_;
    } else {
      head_ = (head_ + 1) & (kCapacity - 1);
    }
  }
  double hz(double now) noexcept;
  void clear() noexcept {
    head_ = 0;
    size_ = 0;
  }
  void pop_last() noexcept {
    if (size_ > 0) --size_;
  }

private:
  static constexpr size_t kCapacity = 1024;
  std::array<double, kCapacity> stamps_{};
  size_t head_{0};
  size_t size_{0};
  double window_{1.0};
};

struct ControllerReconfigureArgs {
  std::optional<Effector> effector;
  std::optional<double> gravity_scale;
  std::optional<ArmGravityModel> gravity_model;
  std::optional<double> friction_scale;
  std::optional<ArmFrictionModel> friction_model;
  std::optional<double> friction_error_epsilon;
  std::optional<double> friction_velocity_epsilon;
  std::optional<double> target_velocity_cutoff_hz;
  std::optional<double> s_a;
  std::optional<double> adaptive_stiffness_b;
  std::optional<double> adaptive_stiffness_power;
  std::optional<double> offset_ramp_s;
  bool update_models{false};
};

inline constexpr Vec6 DEFAULT_JOINT_STIFFNESS_LIMITS{{500., 500., 500., 500., 500., 500.}};
// Conservative opt-in experiment envelope in joint Nm/rad, not the CAN wire
// gain range. Wrist limits are unchanged; these are not motor-rated limits.
inline constexpr Vec6 EXPERIMENTAL_JOINT_STIFFNESS_CEILINGS{{750., 750., 750., 500., 500., 500.}};
void validate_joint_stiffness_limits(const Vec6 & limits);

class Controller {
public:
  Controller(
    ArmBackend & arm,
    std::function<double()> clock_fn,
    std::optional<Effector> effector,
    double gravity_scale,
    std::optional<ArmGravityModel> gravity_model,
    double friction_scale,
    std::optional<ArmFrictionModel> friction_model,
    double friction_error_epsilon,
    double friction_velocity_epsilon,
    double target_velocity_cutoff_hz,
    double s_a,
    double adaptive_stiffness_b,
    double adaptive_stiffness_power,
    double offset_ramp_s,
    const Vec6 & kp,
    const Vec6 & kd,
    const Vec6 & stiffness_limits = DEFAULT_JOINT_STIFFNESS_LIMITS,
    const Vec6 & gravity_position_fraction = Vec6{{1., 1., 1., 1., 1., 1.}});

  const Vec6 & stiffness_limits() const { return stiffness_limits_; }
  // Immutable allocation: remaining gravity is retained as feedforward torque.
  const Vec6 & gravity_position_fraction() const { return gravity_position_fraction_; }

  double clock() const { return clock_(); }

  Feedback feedback(std::optional<Feedback> sample = std::nullopt);
  Feedback healthy(bool require_enabled = true, std::optional<Feedback> sample = std::nullopt);
  void power(bool enabled);
  void clear_power_state();
  bool shutdown_hold();
  void start_mit();
  // Compute using the production compensation path without a power, mode,
  // target or gripper write. A subsequent native startup verifies this output.
  MitTarget prepare_startup_hold(bool reseed_existing_mit = false);
  // Initialize ordinary watchdog state before transport transfer; no send.
  // The node must keep watchdog dispatch blocked until transport transfer.
  void initialize_verified_startup_hold();
  bool startup_faulted() const noexcept { return startup_control_fault_; }
  bool observe_physical_teach(const Feedback & sample);
  void require_no_physical_teach();
  void resume_physical_teach(uint64_t generation);
  uint64_t physical_teach_generation{0};
  bool physical_teach_active{false}, physical_teach_pending{false};
  void set_mode(const std::string & next_mode, bool preload_mit = false);
  // Explicit opt-in for already confirmed J holding; no ROS string command
  // can manufacture this fixed, fresh dual-position observation.
  void adopt_bounded_joint_hold(const detail::JointHoldObservation & observation);
  Feedback require_mode(const std::string & m1, const std::string & m2 = "");

  void joints(const Vec6 & position, uint8_t speed_percent);
  void cartesian(const Vec6 & pose, uint8_t speed_percent);
  void mit(const MitTarget & command);
  void cartesian_mit(const CartesianMitTarget & command);
  void release_mit();
  void gripper(double width, double effort);

  void reconfigure(const ControllerReconfigureArgs & args);
  void reset_wrench_estimation();
  Feedback watchdog(bool compute_wrench = true);

  Vec3 end_force() const noexcept {
    return Vec3{{end_wrench[0], end_wrench[1], end_wrench[2]}};
  }
  Vec3 end_torque() const noexcept {
    return Vec3{{end_wrench[3], end_wrench[4], end_wrench[5]}};
  }

  // Public observable state
  std::string mode{"standby"};
  std::optional<MitTarget> mit_target;
  std::optional<CartesianMitTarget> cartesian_mit_target;
  std::optional<double> mit_received;
  uint64_t mit_revision{0};
  std::optional<Effector> effector;
  std::optional<ArmGravityModel> gravity_model;
  std::optional<ArmFrictionModel> friction_model;
  double gravity_scale{1.0};
  double gravity_scale_applied{1.0};
  double friction_scale{1.0};
  double friction_scale_applied{1.0};
  double friction_error_epsilon{0.05};
  double friction_velocity_epsilon{0.02};
  double target_velocity_cutoff_hz{5.0};
  double adaptive_stiffness_scale_val{0.0};
  double adaptive_stiffness_scale_applied{0.0};
  double adaptive_stiffness_b{0.08};
  double adaptive_stiffness_power{3.0};
  double offset_ramp_s{2.0};
  double gravity_updated{0.0};
  Vec6 kp{{17.0, 16.0, 15.0, 4.0, 3.0, 3.0}};
  Vec6 kd{{0.0, 0.0, 0.0, 0.0, 0.0, 0.0}};
  double mit_started{0.0};
  bool mit_ready{false};
  // Opt-in daemon behavior: retain a fixed position after client commands stop.
  bool position_hold_on_timeout{false};
  // The ros2_control MIT loop commands motor coordinates. Keep the legacy
  // firmware-angle reference by default for existing non-MIT applications.
  bool mit_motor_position_reference{false};
  // Optional motion feedforward: avoid amplifying measured velocity noise
  // through the steep near-zero friction model. Legacy clients remain unchanged.
  bool mit_target_velocity_friction{false};
  void set_reference_friction_velocity_margin(const Vec6 & margins);
  void set_reference_friction_velocity_attenuation(bool enabled);
  const Vec6 & reference_friction_velocity_gain() const { return reference_friction_velocity_gain_; }
  bool reference_friction_velocity_attenuation_active() const { return reference_friction_velocity_attenuation_; }
  // Use command.velocity as a precise reference for compensation, including
  // zero, while retaining zero MIT wire velocity. Host supplies damping torque.
  bool mit_velocity_reference_only{false};
  // Explicit experimental bounded position stream. Never selected at startup.
  std::optional<Vec6> joint_stream_target;
  std::optional<double> joint_stream_received;
  double joint_stream_started{0.0};
  uint64_t joint_stream_mit_revision_at_entry{0};
  bool joint_stream_ready{false};
  bool joint_stream_ever_ready{false};
  bool joint_stream_latched{false};
  static constexpr double JOINT_STREAM_MAX_LEAD = 0.005;
  double joint_stream_max_lead{JOINT_STREAM_MAX_LEAD};
  // Explicit recovery opt-in for a speed-only 0x151 sentinel after a partial
  // batch. Never treats 0xff as a confirmed mode or opens the streaming gate.
  bool joint_stream_recover_unchanged_mode{false};
  bool joint_stream_recover_cpv_mode{false};
  static constexpr double JOINT_STREAM_TIMEOUT = 0.2;
  Vec6 gravity{{0.0, 0.0, 0.0, 0.0, 0.0, 0.0}};
  Vec6 friction{{0.0, 0.0, 0.0, 0.0, 0.0, 0.0}};
  Vec6 output_torque{{0.0, 0.0, 0.0, 0.0, 0.0, 0.0}};
  Vec6 applied_kp{{0.0, 0.0, 0.0, 0.0, 0.0, 0.0}};
  Vec6 applied_kd{{0.0, 0.0, 0.0, 0.0, 0.0, 0.0}};
  Vec6 target_velocity{{0.0, 0.0, 0.0, 0.0, 0.0, 0.0}};
  Vec6 joint_acceleration{{0.0, 0.0, 0.0, 0.0, 0.0, 0.0}};
  Vec6 inertia_torque{{0.0, 0.0, 0.0, 0.0, 0.0, 0.0}};
  Vec6 external_torque{{0.0, 0.0, 0.0, 0.0, 0.0, 0.0}};
  Vec6 end_wrench{{0.0, 0.0, 0.0, 0.0, 0.0, 0.0}};
  double gripper_friction{0.0};
  std::string hold_reason;

  RateMeter comp_rate;
  RateMeter cmd_tx_rate;
  RateMeter mit_tx_rate;
  RateMeter grip_tx_rate;
  RateMeter ros_cmd_rate;

private:
  void reset_dynamics_state(bool clear_compensation);
  void set_mode_impl(const std::string &, bool, const detail::JointHoldObservation *);
  Vec6 resolve_kd(const Vec6 & kp_in, const Vec6 & kd_in) const;
  std::pair<Vec6, Vec6> resolve_command_gains(const MitTarget & cmd) const;
  std::pair<Vec6, Vec6> resolve_adaptive_gains(
    const Vec6 & base_kp, const Vec6 & base_kd, const Vec6 & position_errors) const;
  Vec6 update_acceleration(const Feedback & sample, const MitTarget & command, double now);
  Vec6 update_target_velocity(const Vec6 & target_position, double elapsed);
  MitTarget gravity_command(const Feedback & sample) const;
  MitTarget compute_cartesian_mit(
    const CartesianMitTarget & cart, const Feedback & sample) const;
  void update_wrench_estimate(
    const MitTarget & command,
    const Feedback & sample,
    const Vec6 & resolved_kp,
    const Vec6 & resolved_kd,
    const Vec6 & velocity,
    const std::optional<Vec6> & raw_gravity,
    const std::optional<Vec6> & applied_gravity,
    const std::optional<Vec6> & raw_friction,
    const std::optional<Vec6> & applied_friction);
  MitTarget send_mit(const MitTarget & command, const Feedback & sample,
                     bool compute_wrench = true, bool transmit = true);
  void apply_gripper(double width_cmd, double effort_cmd, const Feedback & sample, bool explicit_cmd);

  ArmBackend & arm_;
  std::optional<MitTarget> startup_nominal_, startup_output_;
  bool startup_initialized_{false}, startup_first_send_{false}, strict_startup_ownership_{false};
  bool startup_control_fault_{false};
  std::function<double()> clock_;
  Vec6 stiffness_limits_{DEFAULT_JOINT_STIFFNESS_LIMITS};
  Vec6 gravity_position_fraction_{{1., 1., 1., 1., 1., 1.}};
  Vec6 reference_friction_velocity_margin_{};
  Vec6 reference_friction_velocity_gain_{{1., 1., 1., 1., 1., 1.}};
  bool reference_friction_velocity_attenuation_{false};
  std::array<double, 6> target_hold_time_{{0.0, 0.0, 0.0, 0.0, 0.0, 0.0}};
  std::optional<Vec6> previous_target_;
  std::optional<MitTarget> last_mit_command_;
  std::optional<Vec6> prev_velocity_;
  std::optional<double> vel_updated_;
  bool gripper_assist_active_{false};
  std::optional<double> gripper_received_;
  mutable std::optional<Vec6> cached_auto_kd_kp_;
  mutable Vec6 cached_auto_kd_{{0.0, 0.0, 0.0, 0.0, 0.0, 0.0}};
};

}  // namespace piper_x_driver
