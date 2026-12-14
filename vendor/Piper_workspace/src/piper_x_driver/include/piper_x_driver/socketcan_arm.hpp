#pragma once

#include "piper_x_driver/firmware_linear_hold.hpp"
#include "piper_x_driver/cpv_velocity_zero.hpp"
#include "piper_x_driver/cpv_ack_window.hpp"

#include <array>
#include <atomic>
#include <condition_variable>
#include <chrono>
#include <cstdint>
#include <deque>
#include <functional>
#include <mutex>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "piper_x_driver/can_protocol.hpp"
#include "piper_x_driver/can_tx_confirmation.hpp"
#include "piper_x_driver/mit_handoff.hpp"
#include "piper_x_driver/controlled_startup.hpp"
#include "piper_x_driver/joint_hold_observation.hpp"

namespace piper_x_driver {

void validate_cpv_ki_change(int joint, double expected, double requested);
void validate_cpv_velocity_gain_change(const std::string & parameter, int joint,
  double expected, double requested);
void validate_cpv_gain_change(const std::string & parameter, int joint,
  double expected, double requested);
void validate_cpv_profile_velocity_change(int joint, double expected, double requested);
void validate_cpv_profile_acceleration_change(const std::string & parameter,
  int joint, double expected, double requested);

struct CpvKiTransactionResult {
  bool write_attempted{false}, tx_confirmed{false}, acknowledged{false};
  bool readback_confirmed{false}, post_hold_confirmed{false}, success{false};
  int32_t before_raw{-1}, requested_raw{-1}, after_raw{-1};
  int32_t context_pp_raw{-1}, context_kp_raw{-1};
  bool low_ki_restoration{false}, pp_restoration{false}, kp_restoration{false};
  int32_t context_ki_raw{-1};
  double write_time{0.}, initial_wait_s{0.};
  std::optional<Feedback> initial_feedback, last_feedback;
  double initial_snapshot_time{0.}, last_snapshot_time{0.};
  std::string phase{"validation"};
  std::string error;
};

namespace detail {
// Nonblocking datagram transport. Strict calls report partial acceptance too;
// socket acceptance is not a firmware acknowledgement or a wire-order proof.
using QueuedFrames = std::function<void(const RawCanFrame *, size_t)>;
bool send_can_batch(int socket, const RawCanFrame * frames, size_t count, bool require_all,
                   const QueuedFrames & queued = {}, bool finish_short_batch = true);
bool interface_supports_tx_echo(const std::string & channel);
}

struct TxConfirmationStatus {
  bool supported{false};
  bool failed{false};
  size_t pending{0};
  uint64_t confirmed{0};
};

struct MitStagingStatus {
  uint64_t steps{0};
  double elapsed_s{0.0};
  double matching_s{0.0};
  bool ready{false};
  std::optional<MitTarget> computed_output;
};

struct ControlledStartupStatus {
  detail::ControlledStartup::Phase phase{detail::ControlledStartup::Phase::Inactive};
  detail::StartupIdentity identity;
  std::string firmware;
  std::string failure;
  bool hold_confirmed{false};
  bool transferred{false};
  uint64_t batches{0};
  std::optional<MitTarget> frozen_output;
};

class ArmBackend {
public:
  virtual ~ArmBackend() = default;

  virtual std::string channel() const = 0;
  virtual bool is_real_hardware() const { return true; }
  virtual bool is_powered() const = 0;
  virtual uint64_t can_rx_updates() const = 0;
  virtual uint64_t can_tx_frames() const { return 0; }
  virtual TxConfirmationStatus tx_confirmation_status() const { return {}; }

  virtual Feedback snapshot() = 0;
  virtual void calibrate_effector() = 0;
  virtual void power(bool enabled, double width = 0.0) = 0;
  virtual void mode(const std::string & name) = 0;
  virtual void leave_drag() = 0;
  virtual void enter_drag() = 0;
  virtual void joints(const Vec6 & position, uint8_t speed_percent) = 0;
  virtual int joint_stream_mode() const { return 1; }
  virtual void enter_joint_hold(const Vec6 & position, uint8_t speed_percent) = 0;
  virtual void cartesian(const Vec6 & pose, uint8_t speed_percent, const std::string & move_mode) = 0;
  virtual void mit(const MitTarget & command) = 0;
  virtual void finish_mit_hold(const MitTarget & command) { mit(command); }
  virtual void retain_mit() = 0;
  virtual void grip(double width, double effort, bool interpolate = true) = 0;
  virtual void close() = 0;
  virtual void recover_physical_teach(uint64_t, const std::function<void()> & recovery) {
    recovery();  // Injected backends; physical SocketCAN overrides ownership checks.
  }
};

class SocketCanArm final : public ArmBackend {
public:
  enum class Access { Control, Observe, Prepared, ControlledStartup };
  enum class Adoption { None, Prepared, Holding, Committed, Failed };
  explicit SocketCanArm(const std::string & channel, Access access = Access::Control,
                        bool direct_joint_stream = false, bool cpv_joint_stream = false);
  ~SocketCanArm() override;

  SocketCanArm(const SocketCanArm &) = delete;
  SocketCanArm & operator=(const SocketCanArm &) = delete;

  std::string channel() const override { return channel_; }
  bool is_real_hardware() const override { return true; }
  bool is_powered() const override { return powered_.load(std::memory_order_relaxed); }
  uint64_t can_rx_updates() const override {
    return can_rx_updates_.load(std::memory_order_relaxed);
  }
  uint64_t can_tx_frames() const override { return tx_frames_.load(std::memory_order_relaxed); }
  bool read_only() const noexcept { return access_ == Access::Observe; }
  bool is_controlled_startup() const noexcept { return access_ == Access::ControlledStartup; }
  Adoption adoption() const noexcept { return adoption_.load(); }
  detail::MitHoldObservation observed_mit() const;
  MitStagingStatus staging_status();
  // Explicit static takeover only. Caller owns exclusive supervision and must
  // stop this writer before resuming the old one on rollback. No mode or power
  // messages are sent. Ordinary control remains blocked until commit.
  void adopt_static_mit(const MitTarget & computed_output, int stopped_writer_pidfd);
  void commit_mit_adoption();
  // Explicitly authorize completion when the supervised old writer exits.
  // Neither method signals a process or changes actuator targets/modes.
  void arm_mit_commit_on_exit();
  bool complete_armed_mit_commit();
  TxConfirmationStatus tx_confirmation_status() const override;

  // Distinct opt-in native lifecycle. Construction and pre-activation close
  // transmit nothing. prepare queries firmware once; only activate may issue
  // actuator frames. The internal worker retains the frozen hold during commit
  // and interface construction. The supervisor must arrange continuous normal
  // control before explicitly transferring it. An explicit stationary reseed
  // requires existing CAN MIT, never changes mode and never claims the old
  // target was inherited. Ordinary startup does not select this as a fallback.
  void prepare_controlled_startup(const detail::StartupIdentity & identity, bool reseed_existing_mit = false);
  void freeze_controlled_startup(const detail::StartupIdentity & identity, const MitTarget & output);
  void activate_controlled_startup(const detail::StartupIdentity & identity);
  void cancel_controlled_startup(const detail::StartupIdentity & identity);
  void commit_controlled_startup(const detail::StartupIdentity & identity);
  void transfer_controlled_startup(const detail::StartupIdentity & identity, const MitTarget & first_output);
  ControlledStartupStatus controlled_startup_status() const;

  Feedback snapshot() override;
  void calibrate_effector() override;
  void power(bool enabled, double width = 0.0) override;
  void mode(const std::string & name) override;
  void leave_drag() override;
  void enter_drag() override;
  void joints(const Vec6 & position, uint8_t speed_percent) override;
  int joint_stream_mode() const override { return cpv_joint_stream_ ? 5 : 1; }
  void enter_joint_hold(const Vec6 & position, uint8_t speed_percent) override;
  // Explicit maintenance operation for a standalone exclusive CAN owner.
  // No mode, power, position, persistence or automatic retry writes. Requires
  // existing CPV holding and frozen geometry; result preserves uncertain writes.
  CpvKiTransactionResult tune_cpv_ki_held(int joint, double expected, double requested,
    std::shared_ptr<const detail::JointHoldGeometry> geometry);
  CpvKiTransactionResult restore_cpv_j4_kp195_held(
    std::shared_ptr<const detail::JointHoldGeometry> geometry);
  // Fixed holding-stability reduction, not motion adoption: PP5/Ki20 unchanged,
  // J4 velocity Kp1.56 ->1.25 only, same bounded recovery observation.
  CpvKiTransactionResult reduce_cpv_j4_kp156_held(
    std::shared_ptr<const detail::JointHoldGeometry> geometry);
  CpvKiTransactionResult restore_cpv_j4_pp625_held(
    std::shared_ptr<const detail::JointHoldGeometry> geometry);
  CpvKiTransactionResult restore_cpv_j4_ki900_held(
    std::shared_ptr<const detail::JointHoldGeometry> geometry);
  CpvKiTransactionResult restore_cpv_j4_low_ki_held(
    std::shared_ptr<const detail::JointHoldGeometry> geometry);
  CpvKiTransactionResult tune_cpv_velocity_gain_held(int joint, const std::string & parameter,
    double expected, double requested, std::shared_ptr<const detail::JointHoldGeometry> geometry);
  CpvKiTransactionResult tune_cpv_gain_held(int joint, const std::string & parameter,
    double expected, double requested, std::shared_ptr<const detail::JointHoldGeometry> geometry);
  CpvKiTransactionResult set_cpv_profile_velocity_held(int joint, double expected, double requested,
    std::shared_ptr<const detail::JointHoldGeometry> geometry);
  CpvKiTransactionResult set_cpv_profile_acceleration_held(int joint,
    const std::string & parameter, double expected, double requested,
    std::shared_ptr<const detail::JointHoldGeometry> geometry);
  // Standalone, explicit J4 zero-velocity diagnostic; never called by startup
  // or ROS streaming. Fixed stationary MIT entry, motor-coordinate CPV seed,
  // one-second zero observation, then measured position hold and strict stop.
  // It neither implements nor establishes a watchdog for nonzero CPV speed.
  // Exact J1/J6 SP0 only, from verified existing CPV hold, fixed 5s
  // observation then original all-axis strict stop. Never writes PO or gains.
  CpvAuxiliaryZeroResult probe_cpv_j1_j4_j6_zero_from_hold(
    std::shared_ptr<const detail::JointHoldGeometry> geometry,
    const std::function<bool()> & cancelled = {});
  CpvAuxiliaryZeroResult probe_cpv_j1_j6_zero_from_hold(
      std::shared_ptr<const detail::JointHoldGeometry> geometry,
      const std::function<bool()> & cancelled = {});

  CpvVelocityZeroResult probe_cpv_j4_zero_velocity(
    std::shared_ptr<const detail::JointHoldGeometry> geometry,
    const std::function<bool()> & cancelled = {});
  // Explicit single +0.010 rad/s / 250 ms J4 pulse after a full zero baseline.
  // An independent host timer sends zero on deadline or cancellation; this is
  // not a firmware timeout or permission for arbitrary velocity streaming.
  CpvVelocityPulseResult probe_cpv_j4_finite_velocity_pulse(
    std::shared_ptr<const detail::JointHoldGeometry> geometry,
    const std::function<bool()> & cancelled = {});
  // Same finite pulse, but only from an existing verified CPV position hold.
  // Fixed native bounded hold proof, no position preload. A released ctrl0
  // hold requires one same-mode selector and fresh ctrl1 acknowledgement.
  CpvVelocityPulseResult probe_cpv_j4_finite_velocity_pulse_from_hold(
    std::shared_ptr<const detail::JointHoldGeometry> geometry,
    const std::function<bool()> & cancelled = {});
  // Separate +0.040 rad/s / 250ms finite diagnostic, held CPV entry only.
  CpvVelocityPulseResult probe_cpv_j4_finite_velocity_pulse040_from_hold(
    std::shared_ptr<const detail::JointHoldGeometry> geometry,
    const std::function<bool()> & cancelled = {});
  CpvVelocityPulseResult probe_cpv_j4_finite_velocity_pulse_negative040_from_hold(
    std::shared_ptr<const detail::JointHoldGeometry> geometry,
    const std::function<bool()> & cancelled = {});
  // Same negative pulse, then fixed 500ms zero-SP observation before PO hold.
  CpvVelocityPulseResult probe_cpv_j4_negative040_brake500_from_hold(
    std::shared_ptr<const detail::JointHoldGeometry> geometry,
    const std::function<bool()> & cancelled = {});
  // Fixed -10mrad quintic J4 identification, source-clock position-to-velocity
  // correction,1s independent zero deadline, then the same500ms braking.
  CpvVelocityPulseResult probe_cpv_j4_smooth010_from_hold(
    std::shared_ptr<const detail::JointHoldGeometry> geometry,
    const std::function<bool()> & cancelled = {});
  // Same smooth reference, fixed5s zero-SP endpoint observation before PO.
  CpvVelocityPulseResult probe_cpv_j4_smooth010_zero5000_from_hold(
    std::shared_ptr<const detail::JointHoldGeometry> geometry,
    const std::function<bool()> & cancelled = {});
  // Positive10mrad counterpart with the same five-second zero observation.
  CpvVelocityPulseResult probe_cpv_j4_smooth_positive010_zero5000_from_hold(
    std::shared_ptr<const detail::JointHoldGeometry> geometry,
    const std::function<bool()> & cancelled = {});
  // Fixed signed10mrad reference, full5s zero braking, then retain confirmed
  // SP0 on normal completion instead of a PO handoff. Faults before qualified
  // braking retain the original zero+measured-position restoration path.
  CpvVelocityPulseResult probe_cpv_j4_smooth010_retain_zero_from_hold(
    std::shared_ptr<const detail::JointHoldGeometry> geometry, bool positive,
    const std::function<bool()> & cancelled = {});
  // Explicit20mrad counterpart only; same finite timing and retained-zero stop.
  CpvVelocityPulseResult probe_cpv_j4_smooth020_retain_zero_from_hold(
    std::shared_ptr<const detail::JointHoldGeometry> geometry, bool positive,
    const std::function<bool()> & cancelled = {});
  // Explicit40ms velocity-feedforward advance; position reference clock unchanged.
  CpvVelocityPulseResult probe_cpv_j4_smooth020_lead040_retain_zero_from_hold(
    std::shared_ptr<const detail::JointHoldGeometry> geometry, bool positive,
    const std::function<bool()> & cancelled = {});
  // Explicit40mrad,40ms velocity FF lead; same one-second zero deadline.
  CpvVelocityPulseResult probe_cpv_j4_smooth040_lead040_retain_zero_from_hold(
    std::shared_ptr<const detail::JointHoldGeometry> geometry, bool positive,
    const std::function<bool()> & cancelled = {});
  // Same finite40mrad path with explicit60ms velocity-only FF advance.
  CpvVelocityPulseResult probe_cpv_j4_smooth040_lead060_retain_zero_from_hold(
    std::shared_ptr<const detail::JointHoldGeometry> geometry, bool positive,
    const std::function<bool()> & cancelled = {});
  // Exact40mrad/lead60 counterpart with source-time position correction15/s.
  CpvVelocityPulseResult probe_cpv_j4_smooth040_lead060_p15_retain_zero_from_hold(
    std::shared_ptr<const detail::JointHoldGeometry> geometry, bool positive,
    const std::function<bool()> & cancelled = {});
  // Exact40mrad/lead60 counterpart with source-time position correction20/s.
  CpvVelocityPulseResult probe_cpv_j4_smooth040_lead060_p20_retain_zero_from_hold(
    std::shared_ptr<const detail::JointHoldGeometry> geometry, bool positive,
    const std::function<bool()> & cancelled = {});
  // Exact60mrad/0.6s plus0.4s source correction, P20/FF1.15/lead60ms.
  CpvVelocityPulseResult probe_cpv_j4_smooth060_lead060_p20_ff115_retain_zero_from_hold(
      std::shared_ptr<const detail::JointHoldGeometry> geometry, bool positive,
      const std::function<bool()> & cancelled = {});
  // Same finite60mrad reference, only velocity lead changes to30ms.
  CpvVelocityPulseResult probe_cpv_j4_smooth060_lead030_retain_zero_from_hold(
      std::shared_ptr<const detail::JointHoldGeometry> geometry, bool positive,
      const std::function<bool()> & cancelled = {});
  CpvVelocityPulseResult probe_cpv_j4_smooth060_correction_filter20_from_hold(
      std::shared_ptr<const detail::JointHoldGeometry> geometry, bool positive,
      const std::function<bool()> & cancelled = {});
  CpvVelocityPulseResult probe_cpv_j4_smooth040_lead060_p20_ff115_retain_zero_from_hold(
    std::shared_ptr<const detail::JointHoldGeometry> geometry, bool positive,
    const std::function<bool()> & cancelled = {});
  void cartesian(const Vec6 & pose, uint8_t speed_percent, const std::string & move_mode) override;
  // Explicit standalone diagnostic, only at the measured firmware flange pose.
  // Existing stationary MIT or enabled ctrl0/mode0 standby only.
  // No displacement/enable/gain command. Own TX confirmation, fresh L feedback,
  // actual trajectory termination, strict stop and standby are separately reported.
  // Import/construction never invokes this operation. Ordinary ROS holds do not
  // call it. The caller must exclusively supervise the previous writer's exit.
  LinearHoldProbeResult probe_firmware_linear_hold(
    std::shared_ptr<const detail::JointHoldGeometry> geometry,
    const std::function<bool()> & cancelled = {});
  // Same current-pose handoff, then one relative translation <=5 mm at 1%.
  // Explicit bounded diagnostic, with a five-second endpoint deadline.
  LinearHoldProbeResult probe_firmware_linear_step(
    std::shared_ptr<const detail::JointHoldGeometry> geometry, const Vec3 & displacement,
    const std::function<bool()> & cancelled = {});
  LinearHoldProbeResult probe_firmware_linear_step_from_bounded_standby(
    std::shared_ptr<const detail::JointHoldGeometry> geometry, const Vec3 & displacement,
    const std::function<bool()> & cancelled = {});
  // Only for already ctrl0/mode2 holding. Fixed5s bounded-position proof,
  // then ctrl0/mode0 and another1s observation. No target/enable/abort replay.
  LinearHoldProbeResult recover_bounded_linear_standby(
    std::shared_ptr<const detail::JointHoldGeometry> geometry,
    const std::function<bool()> & cancelled = {}, bool close_terminated_control = false,
    bool terminated_linear_margin = false, bool terminated_origin_margin = false,
    bool terminated_auxiliary_margin = false);
  void mit(const MitTarget & command) override;
  void finish_mit_hold(const MitTarget & command) override;
  void retain_mit() override;
  void grip(double width, double effort, bool interpolate = true) override;
  void close() override;
  void recover_physical_teach(uint64_t generation, const std::function<void()> & recovery) override;

private:
  CpvAuxiliaryZeroResult probe_cpv_selected_zero_impl(
    std::shared_ptr<const detail::JointHoldGeometry> geometry,
    const std::function<bool()> & cancelled, bool include_j4);
  CpvVelocityPulseResult probe_cpv_j4_velocity_impl(
    std::shared_ptr<const detail::JointHoldGeometry> geometry,
    const std::function<bool()> & cancelled, bool pulse, bool existing_cpv = false, int32_t pulse_raw = 10, bool brake500 = false, bool smooth = false, bool zero5000 = false, bool positive = false, bool retain_zero = false, bool double_displacement = false, bool lead40 = false, bool forty_displacement = false, bool lead60 = false, double position_gain = 10., bool ff115 = false, bool sixty_displacement = false, bool correction_filter20 = false, bool lead30 = false);
  LinearHoldSample linear_sample();
  LinearHoldProbeResult probe_firmware_linear_impl(
    std::shared_ptr<const detail::JointHoldGeometry> geometry, const Vec3 & displacement,
    const std::function<bool()> & cancelled, bool bounded_standby_entry = false);
  CpvKiTransactionResult change_cpv_parameter_held(int joint, const std::string & parameter,
    double expected, double requested, std::shared_ptr<const detail::JointHoldGeometry> geometry,
    bool low_ki_restoration = false, bool pp_restoration = false);
  // Defined only in the isolated native test executable; no runtime override
  // can manufacture hardware ECHO capability in an installed driver.
  friend struct SocketCanArmTestPeer;
  void require_control() const;
  void send_adopted_hold(const std::array<RawCanFrame, 6> & frames);
  void stage_mit(const MitTarget & output);
  MitStagingStatus staging_status_locked();
  void open_and_configure_socket();
  void rx_loop();
  void grip_interp_loop();
  void parse_frame(uint32_t can_id, uint8_t dlc, const uint8_t * data, double rx_stamp);
  void send_frame(const RawCanFrame & frame);
  void send_frames_batch(const RawCanFrame * frames, size_t count, bool require_all = false);
  void wait_for_tx_confirmation(std::chrono::steady_clock::time_point deadline);
  void write_power_once(bool enabled);
  void disable_gripper();
  void set_motion_mode_code(const std::string & motion_mode);
  void write_mode_impl(const std::string & name);
  void disconnect_internal() noexcept;
  void require_startup_locked(const detail::StartupIdentity & identity, bool allow_preparing = false) const;
  void startup_loop();
  void startup_events_locked();
  void startup_send_locked(const detail::StartupAction & action);

  // Lock order: startup_mu_ -> tx_mu_ -> rx_mu_. RX only appends bounded events
  // under rx_mu_; it never calls the transaction or waits for startup_mu_.
  mutable std::mutex startup_mu_;
  std::condition_variable startup_cv_;
  std::thread startup_thread_;
  bool startup_stop_{false};
  bool startup_attempted_{false};
  bool startup_preparing_{false}, startup_cancel_pending_{false};
  detail::ControlledStartup startup_;
  detail::StartupIdentity startup_identity_;
  std::string startup_firmware_;
  std::optional<MitTarget> startup_output_;
  std::atomic<bool> startup_transferred_{false};
  std::atomic<bool> startup_control_fault_{false};
  std::atomic<uint64_t> physical_teach_generation_{0};
  std::atomic<bool> physical_teach_active_{false}, physical_teach_pending_{false};
  Vec6 motor_position_{};  // rx_mu_; same timestamps as motor velocity.
  struct StartupRxEvent { RawCanFrame frame; bool own; double monotonic_stamp; };
  std::deque<StartupRxEvent> startup_events_;  // rx_mu_
  bool startup_watch_{false}, startup_rx_fault_{false};  // rx_mu_
  double startup_clock_offset_{0};  // rx_mu_, fixed epoch estimate for clock-step detection
  double startup_tx_wall_start_{0}, startup_tx_mono_start_{0};  // rx_mu_, current batch anchor
  double startup_firmware_after_{0};  // rx_mu_, kernel realtime timestamp
  uint32_t rx_dropped_{0};  // rx_mu_, kernel cumulative receive overflows

  std::string channel_;
  const Access access_;
  std::atomic<Adoption> adoption_{Adoption::None};
  std::unique_ptr<detail::StoppedWriter> old_writer_;
  bool mit_commit_armed_{false};  // tx_mu_
  detail::MitHoldHistory mit_history_;  // rx_mu_
  std::optional<detail::CanTxConfirmation> adoption_confirmation_;  // rx_mu_
  double adoption_started_wall_{-1.0};  // rx_mu_
  std::optional<MitTarget> staged_output_;  // tx_mu_
  uint64_t staged_steps_{0};
  double staged_start_{-1.0}, staged_last_{-1.0}, staged_match_{-1.0};
  std::atomic<uint64_t> tx_frames_{0};
  int sock_{-1};
  int writer_reservation_{-1};
  std::atomic<bool> stop_rx_{false};
  std::thread rx_thread_;

  mutable std::mutex rx_mu_;
  std::condition_variable rx_cv_;
  uint64_t rx_frame_counter_{0};
  std::array<int32_t, 6> cpv_ki_raw_{}, cpv_kp_raw_{}, cpv_pp_raw_{}, cpv_vv_raw_{};
  Vec6 cpv_ki_stamp_{}, cpv_kp_stamp_{}, cpv_pp_stamp_{}, cpv_vv_stamp_{}, cpv_ack_stamp_{};
  std::array<detail::CpvAckWindow,6> cpv_ack_history_;
  std::array<int32_t, 6> cpv_sp_raw_{};
  Vec6 cpv_sp_stamp_{};
  std::array<int32_t, 6> cpv_ac_raw_{}, cpv_dc_raw_{};
  Vec6 cpv_ac_stamp_{}, cpv_dc_stamp_{};
  uint64_t foreign_actuator_revision_{0};
  bool tx_confirmation_supported_{false};
  detail::CanTxConfirmation tx_confirmation_;

  // Cached parsed feedback segments and kernel SO_TIMESTAMPNS wall-clock timestamps
  bool has_joint_pair_[3]{false, false, false};
  double joint_pair_stamp_[3]{-1.0, -1.0, -1.0};
  Vec6 joint_pos_{{0.0, 0.0, 0.0, 0.0, 0.0, 0.0}};

  bool has_leader_pair_[3]{false, false, false};
  double leader_pair_stamp_[3]{-1.0, -1.0, -1.0};
  Vec6 leader_pos_{{0.0, 0.0, 0.0, 0.0, 0.0, 0.0}};

  bool has_grip_{false};
  double grip_stamp_{-1.0};
  bool grip_angle_mode_{false};
  double grip_value_{0.0};
  double grip_force_{0.0};
  bool grip_enabled_{false};

  bool has_status_{false};
  double status_stamp_{-1.0};
  ArmStatusFields status_{};

  bool has_driver_[6]{false, false, false, false, false, false};
  double driver_stamp_[6]{-1.0, -1.0, -1.0, -1.0, -1.0, -1.0};
  bool driver_enabled_[6]{false, false, false, false, false, false};

  bool has_motor_[6]{false, false, false, false, false, false};
  double motor_stamp_[6]{-1.0, -1.0, -1.0, -1.0, -1.0, -1.0};
  Vec6 motor_vel_{{0.0, 0.0, 0.0, 0.0, 0.0, 0.0}};
  Vec6 motor_torque_{{0.0, 0.0, 0.0, 0.0, 0.0, 0.0}};

  bool has_pose_part_[3]{false, false, false};
  double pose_stamp_[3]{-1.0, -1.0, -1.0};
  Vec6 pose_{{0.0, 0.0, 0.0, 0.0, 0.0, 0.0}};

  // Low-frequency response caches (0x4AF firmware, 0x476 set_instruction ACK)
  std::vector<uint8_t> fw_buf_;
  bool has_resp_476_{false};
  uint8_t resp_476_index_{0};
  uint8_t resp_476_zero_ok_{0};

  // Gripper velocity sliding window & state tracked in snapshot()
  std::deque<std::pair<double, double>> grip_history_;
  double grip_vel_{0.0};
  double last_joint_rx_stamp_{-1.0};
  std::atomic<uint64_t> can_rx_updates_{0};

  // Mode / MIT / TX state
  std::mutex tx_mu_;
  std::mutex mode_tx_mu_;
  uint8_t cached_move_mode_{0};
  uint8_t cached_speed_percent_{50};
  uint8_t cached_mit_mode_{0};
  // Startup-only choice for bounded joint_stream: J with firmware planning,
  // or JS with direct position response. Never changes ordinary joint mode.
  bool direct_joint_stream_{false};
  bool cpv_joint_stream_{false};
  RawCanFrame last_0x151_{};
  double last_0x151_tx_mono_{-1.0};
  std::atomic<bool> in_drag_mode_{false};
  std::string current_mode_{"standby"};
  std::atomic<bool> powered_{false};
  std::optional<std::array<RawCanFrame, 6>> mit_output_;

  // Gripper 200Hz command interpolation worker
  std::mutex grip_mu_;
  std::condition_variable grip_cv_;
  bool grip_stop_{false};
  bool grip_interp_active_{false};
  std::thread grip_thread_;
  std::optional<double> grip_cmd_pos_;
  double grip_start_pos_{0.0};
  double grip_target_pos_{0.0};
  double grip_target_effort_{0.0};
  double grip_interp_t0_{0.0};
  double grip_last_tx_time_{0.0};
  double grip_last_cmd_time_{0.0};
  bool closed_{false};
};

}  // namespace piper_x_driver
