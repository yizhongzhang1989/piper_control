#pragma once

#include <array>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <hardware_interface/system_interface.hpp>
#include <rclcpp/rclcpp.hpp>
#include <controller_manager_msgs/srv/switch_controller.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <piper_x_driver/controller.hpp>
#include <piper_x_driver/socketcan_arm.hpp>
#include "piper_control/cartesian_position_feedback.hpp"
#include "piper_control/firmware_position_compensation.hpp"
#include "piper_control/motion_spatial_torque.hpp"
#include "piper_control/reference_torque_dither.hpp"
#include "piper_control/fixed_target_torque_probe.hpp"
#include "piper_control/reference_time_alignment.hpp"
#include "piper_control/joint_velocity_feedback.hpp"
#include "piper_control/reference_dynamics.hpp"
#include "piper_control/precision_mit.hpp"

namespace piper_control {

// controller_manager owns the only motion loop and all six position resources.
// The native library retains CAN decoding, compensation and button arbitration.
class PiperSystem final : public hardware_interface::SystemInterface {
public:
  ~PiperSystem() override;
  hardware_interface::CallbackReturn on_init(const hardware_interface::HardwareInfo &) override;
  hardware_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State &) override;
  hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State &) override;
  hardware_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override;
  hardware_interface::CallbackReturn on_cleanup(const rclcpp_lifecycle::State &) override;
  hardware_interface::CallbackReturn on_shutdown(const rclcpp_lifecycle::State &) override;
  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;
  hardware_interface::return_type read(const rclcpp::Time &, const rclcpp::Duration &) override;
  hardware_interface::return_type write(const rclcpp::Time &, const rclcpp::Duration &) override;
  hardware_interface::return_type prepare_command_mode_switch(
    const std::vector<std::string> &, const std::vector<std::string> &) override;
  hardware_interface::return_type perform_command_mode_switch(
    const std::vector<std::string> &, const std::vector<std::string> &) override;

private:
  using Vec = std::array<double, 6>;
  using Switch = controller_manager_msgs::srv::SwitchController;
  static double now();
  static double unix_now();
  void sample();
  void hold();
  void reset_motion_friction();
  void reset_motion_spatial_torque();
  void inhibit(const std::string &);
  void enable(bool);
  void enter_firmware_position();
  void write_firmware_position(double);
  void freedrive(bool);
  void teardown();
  void publish();
  void request_controller_stop();
  void declare_impedance_parameters();
  size_t own_interfaces(const std::vector<std::string> &, const std::string & kind = "position") const;
  std::string parameter(const std::string &, const std::string & fallback = "") const;

  std::recursive_mutex mutex_;
  Vec position_{}, velocity_{}, effort_{}, command_{}, held_{}, lower_{}, upper_{};
  Vec firmware_position_{}, motor_position_{};
  std::optional<piper_x_driver::ArmGravityModel> precision_gravity_;
  std::unique_ptr<PrecisionMit> precision_;
  std::optional<piper_x_driver::MitTarget> precision_hold_;
  // Retain receive times with the exact measured values; feedback is never
  // extrapolated. An explicit optional Cartesian feedback mode uses these
  // times to reconstruct its reference, without modifying nominal commands.
  Vec motor_receive_unix_{};
  double feedback_sample_unix_{0.};
  struct TrackingSnapshot {
    bool valid{false};
    uint64_t sequence{0};
    double reference_unix{0.}, reference_monotonic{0.}, sample_unix{0.};
    Vec motor_receive_unix{}, position{}, velocity{}, reference_position{}, reference_velocity{};
    Vec joint_velocity_feedback_torque{}, reference_dynamics_torque{}, reference_acceleration{};
    double control_period{0.};
    Vec integral_torque{}, lead_torque{}, spatial_torque{}, cartesian_torque{};
    uint64_t control_epoch_first_sequence{0};
    Vec fixed_target_probe_torque{};
    double fixed_target_probe_elapsed{0.};
    Vec firmware_feedback_reference{}, firmware_feedback_error{}, firmware_feedback_request{};
    bool firmware_feedback_alignment_ready{false};
    Vec firmware_feedback_reference_velocity{}, firmware_feedback_velocity_error{};
    double j4_spatial_phase_position{0.}, j4_spatial_calculation_unix{0.};
    bool j4_spatial_motor_ready{false};
    double j3_spatial_phase_position{0.}, j3_spatial_calculation_unix{0.};
    bool j3_spatial_motor_ready{false};
  } tracking_snapshot_;
  // Bounded history of successfully written analytic references. Publishing a
  // 20 Hz latest snapshot alone can miss the reference between motor samples.
  using TrackingReference = TimedReference;
  std::array<TrackingReference, 32> tracking_reference_history_{};
  size_t tracking_reference_count_{0}, tracking_reference_next_{0};
  void record_tracking_reference();
  void reset_cartesian_feedback();
  bool reference_at_motor_time_{false};
  uint64_t reference_alignment_first_sequence_{1};
  ReferenceAlignment reference_alignment_{};
  std::array<bool, 6> integral_reference_at_motor_time_{};
  ReferenceAlignment integral_reference_alignment_{};
  std::unique_ptr<ReferenceDynamics> reference_dynamics_;
  bool joint_velocity_feedback_enabled_{false};
  std::array<JointVelocityFeedback::Configuration, 6> joint_velocity_feedback_config_{};
  std::array<JointVelocityFeedback, 6> joint_velocity_feedback_{};
  Vec joint_velocity_feedback_torque_{};
  ReferenceAlignment joint_velocity_alignment_{};
  // Frozen at explicit stationary handoff; motor coordinates remain the public
  // state and trajectory reference. Never adapt this offset while tracking.
  Vec firmware_offset_{}, firmware_target_{};
  bool firmware_position_control_{false}, firmware_offset_valid_{false};
  int firmware_speed_percent_{5};
  bool firmware_direct_response_{false};
  bool firmware_cpv_response_{false}, firmware_recover_cpv_mode_{false};
  bool firmware_cpv_bounded_hold_adoption_{false};
  bool firmware_cpv_extended_diagnostics_{false};
  bool firmware_recover_unchanged_mode_{false};
  bool firmware_bounded_hold_adoption_{false};
  bool firmware_bounded_hold_adoption_used_{false};
  piper_x_driver::detail::RecentJointHoldObservation firmware_hold_history_;
  std::shared_ptr<const piper_x_driver::detail::JointHoldGeometry> firmware_hold_geometry_;
  double firmware_lead_limit_{.005};
  double firmware_minimum_write_interval_{.0045};
  Vec firmware_correction_{};
  Vec firmware_velocity_lead_{};
  Vec firmware_lead_axis_scale_{{1.,1.,1.,1.,1.,1.}};
  double firmware_lead_horizon_{0.}, firmware_velocity_lead_limit_{.01}, firmware_velocity_lead_rate_{.05};
  bool firmware_lead_scheduled_{false};
  Vec firmware_lead_low_horizons_{};
  double firmware_lead_low_speed_{.04}, firmware_lead_high_speed_{.1};
  bool firmware_fast_lead_{false};
  Vec firmware_fast_horizons_{};
  double firmware_fast_low_speed_{.2}, firmware_fast_high_speed_{.35};
  double firmware_acceleration_scale_{0.}, firmware_acceleration_filter_{.02}, firmware_acceleration_limit_{2.5};
  std::array<FirmwareReferenceAcceleration, 6> firmware_acceleration_history_{};
  Vec firmware_reference_acceleration_{};
  double firmware_feedback_gain_{0.}, firmware_feedback_filter_{.02}, firmware_feedback_limit_{.002};
  std::array<FirmwarePositionFeedback, 6> firmware_position_feedback_history_{};
  Vec firmware_position_feedback_request_{}, firmware_feedback_error_{};
  Vec firmware_feedback_velocity_gain_{}, firmware_feedback_velocity_error_{};
  bool firmware_feedback_at_motor_time_{false};
  ReferenceAlignment firmware_feedback_alignment_{};
  bool firmware_friction_position_enabled_{false};
  Vec firmware_friction_amplitudes_{}, firmware_friction_request_{};
  double firmware_friction_velocity_scale_{.005};
  bool firmware_spatial_enabled_{false}, firmware_spatial_reference_{false}, firmware_spatial_directional_{false};
  Vec firmware_spatial_amplitudes_{}, firmware_spatial_periods_{}, firmware_spatial_phases_{}, firmware_spatial_origins_{};
  Vec firmware_spatial_negative_amplitudes_{}, firmware_spatial_negative_phases_{};
  double firmware_spatial_velocity_scale_{.005}, firmware_spatial_filter_{.02};
  std::array<FirmwareSpatialPositionFeedforward,6> firmware_spatial_history_{};
  Vec firmware_spatial_request_{};
  bool firmware_dither_enabled_{false};
  Vec firmware_dither_amplitudes_{}, firmware_dither_request_{};
  double firmware_dither_frequency_{10.}, firmware_dither_velocity_scale_{.005};
  std::array<FirmwarePositionDither,6> firmware_dither_history_{};
  double firmware_integral_gain_{0.}, firmware_integral_limit_{.003};
  double firmware_integral_rate_{.003}, firmware_integral_deadband_{.00035};
  double firmware_last_write_{0.};
  Vec target_velocity_{};
  Vec velocity_command_{};
  bool velocity_interface_available_{false}, velocity_claimed_{false};
  double velocity_feedforward_scale_{0.};
  Vec velocity_feedforward_joint_scale_{{1., 1., 1., 1., 1., 1.}};
  double motion_friction_scale_{0.};
  Vec gravity_position_fraction_{{1., 1., 1., 1., 1., 1.}};
  bool motion_friction_target_velocity_{false};
  Vec motion_friction_velocity_margin_{};
  bool motion_friction_velocity_attenuation_{false};
  bool motion_spatial_torque_enabled_{false};
  Vec motion_spatial_amplitudes_{}, motion_spatial_periods_{}, motion_spatial_phases_{}, motion_spatial_origins_{};
  Vec motion_spatial_rates_{}, motion_spatial_torque_{};
  double motion_spatial_velocity_scale_{.005}, motion_spatial_filter_{.01};
  double motion_spatial_j3_filter_{.01};
  double motion_spatial_j3_full_below_{0.}, motion_spatial_j3_zero_above_{0.};
  double motion_spatial_j3_phase_lead_fraction_{0.};
  bool motion_spatial_j3_motor_phase_{false}, motion_spatial_j3_motor_ready_{false};
  double motion_spatial_j3_maximum_age_{.02};
  double motion_spatial_j3_phase_position_{0.}, motion_spatial_j3_calculation_unix_{0.};
  bool motion_spatial_j4_motor_phase_{false}, motion_spatial_j4_motor_ready_{false};
  double motion_spatial_j4_maximum_age_{.02};
  double motion_spatial_j4_phase_position_{0.}, motion_spatial_j4_calculation_unix_{0.};
  std::array<MotionSpatialTorque,6> motion_spatial_history_{};
  bool fixed_target_torque_probe_enabled_{false};
  bool fixed_target_torque_probe_position_route_{false};
  double fixed_target_torque_probe_amplitude_{.3};
  size_t fixed_target_torque_probe_joint_{3};
  FixedTargetTorqueProbe::Waveform fixed_target_torque_probe_waveform_{FixedTargetTorqueProbe::Waveform::SignedQuintic};
  FixedTargetTorqueProbe fixed_target_torque_probe_;
  std::string fixed_target_probe_rejection_json_{"null"};
  bool reference_torque_dither_enabled_{false};
  Vec reference_dither_amplitudes_{}, reference_dither_torque_{};
  double reference_dither_frequency_{40.}, reference_dither_velocity_scale_{.005};
  double reference_dither_onset_time_{.02}, reference_dither_rate_{20.};
  std::array<ReferenceTorqueDither,6> reference_dither_history_{};
  double zero_velocity_bias_scale_{0.};
  double position_quantization_compensation_scale_{0.};
  unsigned position_quantization_compensation_mask_{0x3f};
  double position_quantization_compensation_applied_scale_{0.};
  Vec zero_velocity_torque_{};
  bool direct_analytic_velocity_{false};
  Vec integral_gain_{}, integral_limit_{}, integral_rate_{}, integral_torque_{};
  Vec lead_horizon_{}, lead_limit_{}, lead_rate_{}, lead_torque_{};
  std::unique_ptr<CartesianPositionFeedback> cartesian_feedback_;
  Vec kp_{{51., 64., 60., 32., 3., 3.}}, kd_{{10.375, 12.12, 6.32, .53, .3, .08}};
  Vec freedrive_kd_{};
  Vec stiffness_limits_{piper_x_driver::DEFAULT_JOINT_STIFFNESS_LIMITS};
  uint64_t impedance_revision_{0}, applied_impedance_revision_{0};
  bool impedance_applied_{false};
  bool simulation_{true}, configured_{false}, enabled_{false}, armed_{false};
  bool claimed_{false}, freedrive_{false}, connected_{false}, active_{false};
  bool physical_active_{false}, physical_pending_{false}, stop_requested_{false};
  uint64_t generation_{0};
  uint64_t watchdog_generation_{0};
  bool watchdog_enabled_{false};
  double heartbeat_received_{0.};
  double max_velocity_{0.}, feedback_age_{0.}, last_read_{0.}, loop_rate_{0.};
  std::string fault_, namespace_;
  int identity_fd_{-1}, writer_fd_{-1};
  std::unique_ptr<piper_x_driver::FleetConfig> fleet_;
  std::unique_ptr<piper_x_driver::SocketCanArm> arm_;
  std::unique_ptr<piper_x_driver::Controller> native_;
  std::shared_ptr<rclcpp::Node> node_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr parameters_callback_;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  std::thread thread_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr enable_srv_, freedrive_srv_, simulate_button_srv_, watchdog_srv_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr heartbeat_sub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr stop_srv_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Client<Switch>::SharedPtr switch_client_;
  bool switch_pending_{false};
};

}  // namespace piper_control
