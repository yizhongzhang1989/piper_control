#include "piper_x_driver/socketcan_arm.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace piper_x_driver {
namespace {
double monotonic_time() {
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}
double realtime() {
  return std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
}
using Phase = detail::ControlledStartup::Phase;
bool terminal(Phase phase) {
  return phase == Phase::Inactive || phase == Phase::Cancelled || phase == Phase::Uncertain;
}
}

void SocketCanArm::require_startup_locked(const detail::StartupIdentity & identity, bool allow_preparing) const {
  if (access_ != Access::ControlledStartup || startup_stop_) {
    throw std::runtime_error("Explicit live controlled-startup backend required");
  }
  if (!(identity == startup_identity_)) {
    throw std::invalid_argument("Startup identity does not own this transaction");
  }
  if (startup_preparing_ && !allow_preparing) throw std::runtime_error("Firmware preparation is pending");
}

ControlledStartupStatus SocketCanArm::controlled_startup_status() const {
  std::lock_guard<std::mutex> lock(startup_mu_);
  const bool fault = startup_control_fault_.load();
  return {fault ? Phase::Uncertain : startup_.phase(), startup_identity_, startup_firmware_,
    fault ? "Controlled CAN ownership or receive evidence lost, or transport closed" : startup_.failure(),
    !fault && !startup_transferred_.load() && startup_.controlled_hold_confirmed(),
    startup_transferred_.load(), startup_.action_count(), startup_output_};
}

void SocketCanArm::prepare_controlled_startup(const detail::StartupIdentity & identity, bool reseed_existing_mit) {
  std::unique_lock<std::mutex> lock(startup_mu_);
  if (access_ != Access::ControlledStartup || startup_stop_ || startup_attempted_) {
    throw std::runtime_error("Preparation requires a new inactive controlled-startup backend");
  }
  if (identity.operation.empty() || identity.owner.empty() || identity.configuration.empty()) {
    throw std::invalid_argument("Explicit startup operation, owner and configuration required");
  }
  startup_attempted_ = true;
  startup_preparing_ = true;
  startup_identity_ = identity;
  try {
    std::string firmware;
    {
      std::unique_lock<std::mutex> receive(rx_mu_);
      if (physical_teach_pending_.load()) throw std::runtime_error("Physical teaching button owns control");
      if (!tx_confirmation_supported_) throw std::runtime_error("Startup requires driver-level transmit echo");
      fw_buf_.clear();
      startup_events_.clear();
      startup_rx_fault_ = false;
      startup_clock_offset_ = monotonic_time() - realtime();
      startup_firmware_after_ = realtime();
      startup_watch_ = true;
      const auto request = encode_req_firmware();
      // Exactly one diagnostic query. Firmware failure never retries or sends
      // Leader/Follower, enable, teaching, reset, mode or effector commands.
      detail::send_can_batch(sock_, &request, 1, true,
        [this](const RawCanFrame *, size_t count) { tx_frames_.fetch_add(count); });
      // Status and cancellation must remain responsive during this read-only
      // firmware wait. No other startup action is allowed while preparing.
      lock.unlock();
      const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
      if (!rx_cv_.wait_until(receive, deadline, [this] {
            return fw_buf_.size() == 88 || startup_rx_fault_ || stop_rx_.load();
          }) || stop_rx_.load() || startup_rx_fault_ || fw_buf_.size() != 88 ||
          fw_buf_[0] != 'H' || fw_buf_[1] != '-' || fw_buf_[2] != 'V') {
        throw std::runtime_error("Complete fresh firmware identity was not received");
      }
      firmware = std::string(fw_buf_.begin() + 60, fw_buf_.begin() + 68);
    }
    lock.lock(); // RX is released first: preserve startup -> RX lock order.
    startup_preparing_ = false;
    if (startup_stop_) throw std::runtime_error("Startup transport closed during preparation");
    startup_firmware_ = std::move(firmware);
    const auto sample = snapshot();
    startup_.prepare(identity, startup_firmware_, sample, monotonic_time(), true, reseed_existing_mit);
    startup_events_locked();
    if (startup_cancel_pending_) startup_.cancel(identity);
    if (startup_cancel_pending_ && startup_.phase() == Phase::Cancelled) return;
    if (terminal(startup_.phase())) throw std::runtime_error(startup_.failure());
  } catch (const std::exception & error) {
    if (!lock.owns_lock()) lock.lock();
    startup_preparing_ = false;
    startup_.abort(error.what());
    throw;
  }
  startup_cv_.notify_all();
}

void SocketCanArm::startup_events_locked() {
  std::lock_guard<std::mutex> receive(rx_mu_);
  if (startup_rx_fault_) startup_.abort("Startup kernel timestamps or bounded receive history became invalid");
  for (const auto & event : startup_events_) {
    if (terminal(startup_.phase())) break;
    startup_.echo(event.frame, event.own, event.monotonic_stamp);
  }
  startup_events_.clear();
}

void SocketCanArm::startup_send_locked(const detail::StartupAction & action) {
  size_t accepted = 0;
  std::lock_guard<std::mutex> receive(rx_mu_);
  if (physical_teach_pending_.load()) {
    startup_.abort("Physical teaching button interrupted startup; no control output");
    throw std::runtime_error(startup_.failure());
  }
  const double now = monotonic_time();
  if (now < action.issued_at || now - action.issued_at > .005) {
    startup_.abort("Startup action missed its transmit deadline; no send or retry");
  }
  if (startup_rx_fault_) startup_.abort("Startup receive history became invalid before transmit");
  for (const auto & event : startup_events_) {
    if (terminal(startup_.phase())) break;
    startup_.echo(event.frame, event.own, event.monotonic_stamp);
  }
  startup_events_.clear();
  if (terminal(startup_.phase())) throw std::runtime_error(startup_.failure());
  // Sample wall time BEFORE monotonic time, immediately before this batch.
  // A fixed epoch subtraction can put a fast first echo nanoseconds before
  // issue because of clock sampling/rounding. The ordered pair instead maps
  // echoes conservatively late, while raw wall time still rejects old frames.
  startup_tx_wall_start_ = realtime();
  startup_tx_mono_start_ = monotonic_time();
  if (startup_tx_mono_start_ < action.issued_at || startup_tx_mono_start_ - action.issued_at > .005) {
    startup_.abort("Startup action missed its transmit deadline; no send or retry");
    throw std::runtime_error(startup_.failure());
  }
  // RX cannot enqueue the own-socket echo before the exact partial/full
  // acceptance result has been registered. No other sender is allowed yet.
  try {
    detail::send_can_batch(sock_, action.frames.data(), action.frames.size(), true,
      [&](const RawCanFrame * frames, size_t count) {
        accepted += count;
        tx_frames_.fetch_add(count);
        tx_confirmation_.accepted(frames, count);
      }, false);
  } catch (...) {
    startup_.submitted(action.serial, accepted);
    startup_.abort("Startup transport failed; partial delivery is not retried");
    throw;
  }
  startup_.submitted(action.serial, accepted);
}

void SocketCanArm::startup_loop() {
  std::unique_lock<std::mutex> lock(startup_mu_);
  while (!startup_stop_) {
    if (terminal(startup_.phase()) || startup_transferred_.load()) {
      startup_cv_.wait(lock, [this] {
        return startup_stop_ || (!terminal(startup_.phase()) && !startup_transferred_.load());
      });
      continue;
    }
    const auto next = std::chrono::steady_clock::now() + std::chrono::milliseconds(5);
    try {
      startup_events_locked();
      const auto sample = snapshot();
      const auto action = startup_.observe(startup_identity_, sample, monotonic_time());
      if (action) startup_send_locked(*action);
    } catch (const std::exception & error) {
      startup_.abort(error.what());
    }
    startup_cv_.wait_until(lock, next);
  }
}

void SocketCanArm::freeze_controlled_startup(const detail::StartupIdentity & identity, const MitTarget & output) {
  std::lock_guard<std::mutex> lock(startup_mu_);
  require_startup_locked(identity);
  startup_events_locked();
  const auto sample = snapshot();
  startup_.freeze(identity, output, sample, monotonic_time());
  startup_output_ = output;
}

void SocketCanArm::activate_controlled_startup(const detail::StartupIdentity & identity) {
  std::lock_guard<std::mutex> lock(startup_mu_);
  require_startup_locked(identity);
  startup_events_locked();
  const auto sample = snapshot();
  const auto action = startup_.activate(identity, sample, monotonic_time());
  if (action) startup_send_locked(*action);
}

void SocketCanArm::cancel_controlled_startup(const detail::StartupIdentity & identity) {
  std::lock_guard<std::mutex> lock(startup_mu_);
  require_startup_locked(identity, true);
  if (startup_preparing_) { startup_cancel_pending_ = true; return; }
  if (startup_transferred_.load()) throw std::runtime_error("Control transferred; use the current controller stop");
  startup_events_locked();
  if (terminal(startup_.phase())) return;
  startup_.cancel(identity);
}

void SocketCanArm::commit_controlled_startup(const detail::StartupIdentity & identity) {
  std::lock_guard<std::mutex> lock(startup_mu_);
  require_startup_locked(identity);
  startup_events_locked();
  if (terminal(startup_.phase())) throw std::runtime_error(startup_.failure());
  const auto sample = snapshot();
  startup_.commit(identity, sample, monotonic_time());
  // Worker remains the sole writer until interface construction has completed
  // and transfer validates the first normal output against the frozen bytes.
}

void SocketCanArm::transfer_controlled_startup(const detail::StartupIdentity & identity, const MitTarget & output) {
  std::lock_guard<std::mutex> lock(startup_mu_);
  require_startup_locked(identity);
  detail::require_static_mit_output(output);
  const auto frames = encode_mit_command(output);
  if (!startup_output_ || !detail::same_mit_frames(frames, encode_mit_command(*startup_output_))) {
    throw std::invalid_argument("Controller must start with the exact frozen startup output");
  }
  if (startup_transferred_.load()) return;
  startup_events_locked();
  const auto sample = snapshot();
  startup_.transfer(identity, sample, monotonic_time());
  std::lock_guard<std::mutex> transmitter(tx_mu_);
  std::lock_guard<std::mutex> receive(rx_mu_);
  if (!tx_confirmation_.complete() || !startup_events_.empty() || startup_rx_fault_) {
    startup_.abort("Receive state changed during startup transfer");
    throw std::runtime_error(startup_.failure());
  }
  mit_output_ = frames;
  cached_move_mode_ = 6;
  cached_mit_mode_ = 0xAD;
  current_mode_ = "mit";
  powered_.store(true);
  // Keep checking foreign commands and RX integrity after ordinary control
  // starts; own echoes then go directly to the normal TX confirmation tracker.
  startup_transferred_.store(true);
}

}  // namespace piper_x_driver
