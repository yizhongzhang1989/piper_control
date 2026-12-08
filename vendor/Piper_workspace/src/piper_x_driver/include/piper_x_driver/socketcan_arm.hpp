#pragma once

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

namespace piper_x_driver {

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
  explicit SocketCanArm(const std::string & channel, Access access = Access::Control);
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
  void enter_joint_hold(const Vec6 & position, uint8_t speed_percent) override;
  void cartesian(const Vec6 & pose, uint8_t speed_percent, const std::string & move_mode) override;
  void mit(const MitTarget & command) override;
  void finish_mit_hold(const MitTarget & command) override;
  void retain_mit() override;
  void grip(double width, double effort, bool interpolate = true) override;
  void close() override;
  void recover_physical_teach(uint64_t generation, const std::function<void()> & recovery) override;

private:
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
