#include "piper_x_driver/controlled_startup.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "piper_x_driver/mit_handoff.hpp"

namespace piper_x_driver::detail {
namespace {
constexpr double static_window = .5;
constexpr double proposal_lifetime = 1.;
constexpr double feedback_timeout = .05;
constexpr double acknowledgement_timeout = .03;
constexpr double max_excursion = .002;
constexpr double max_speed = .005;
constexpr double transition_max_speed = .02;
constexpr double settling_deadline = .5;
constexpr double quiet_interval = .1;

bool allowed_teaching(const Feedback & sample) {
  return sample.status && (sample.status->teach_status == 0 ||
    sample.status->teach_status == 2 || sample.status->teach_status == 6);
}
bool mit_ready(const Feedback & sample) {
  return sample.status && sample.status->ctrl_mode == 1 && sample.status->mode_feedback == 6 &&
    allowed_teaching(sample);
}
void require_sample(const Feedback & sample, double speed_limit = max_speed) {
  if (!sample.position || !sample.status || !sample.has_velocity_torque ||
      !fresh(sample.age, .2) || !fresh(sample.motor_age, feedback_timeout) ||
      sample.age[4] > .025 || sample.status->arm_status != 0 || sample.status->err_code != 0 ||
      !allowed_teaching(sample)) {
    throw std::runtime_error("Startup requires complete fresh fault-free stationary feedback");
  }
  for (size_t i = 0; i < 6; ++i) {
    if (!sample.enabled[i] || !std::isfinite((*sample.position)[i]) ||
        (sample.motor_position && !std::isfinite((*sample.motor_position)[i])) ||
        !std::isfinite(sample.velocity[i]) || std::abs(sample.velocity[i]) > speed_limit ||
        !std::isfinite(sample.torque[i])) {
      throw std::runtime_error("Startup requires six already-enabled stationary joints");
    }
  }
}
}

bool ControlledStartup::actuator_command(uint32_t id) noexcept {
  return (id >= 0x150 && id <= 0x15f) || id == 0x191 || id == 0x470 ||
    id == 0x471 || id == 0x477;
}

void ControlledStartup::require_identity(const StartupIdentity & identity) const {
  if (!(identity == identity_)) throw std::invalid_argument("Startup operation, owner or configuration differs");
}
void ControlledStartup::fail(const std::string & reason) {
  phase_ = serial_ == 0 ? Phase::Cancelled : Phase::Uncertain;
  failure_ = reason;
  clear_pending();
}
void ControlledStartup::clear_pending() {
  pending_.reset(); echoed_.clear(); submitted_ = false;
}
bool ControlledStartup::confirmed() const {
  return pending_ && submitted_ && std::all_of(echoed_.begin(), echoed_.end(), [](bool b) { return b; });
}
bool ControlledStartup::fresh_status(const Feedback & sample, double now) const {
  return sample.age[4] < now - issued_at_;
}
void ControlledStartup::check(const Feedback & sample, double now) {
  try {
    const bool transitioning = phase_ == Phase::AwaitCan || phase_ == Phase::Settling ||
      (reseed_existing_mit_ && phase_ == Phase::AwaitSeed);
    require_sample(sample, transitioning ? transition_max_speed : max_speed);
    if (!std::isfinite(now) || now < last_observed_ || now - last_observed_ > feedback_timeout) {
      throw std::runtime_error("Startup observation clock stalled, changed or skipped its deadline");
    }
    for (size_t i = 0; i < 6; ++i) {
      if (std::abs((*sample.position)[i] - origin_[i]) > max_excursion) {
        throw std::runtime_error("Startup joint displacement exceeds the frozen interval");
      }
      if (motor_origin_ && (!sample.motor_position ||
          std::abs((*sample.motor_position)[i] - (*motor_origin_)[i]) > max_excursion)) {
        throw std::runtime_error("Startup motor displacement exceeds the frozen interval");
      }
    }
    double observed_speed = 0.;
    for (double speed : sample.velocity) observed_speed = std::max(observed_speed, std::abs(speed));
    if (transitioning) {
      // Joint-angle feedback may have a zero band. Also bound travel estimated
      // from independent motor velocity, using the larger endpoint speed.
      transition_travel_ += std::max(previous_max_speed_, observed_speed) * (now - last_observed_);
      if (transition_travel_ > max_excursion) {
        throw std::runtime_error("Startup transient velocity integral exceeds its travel interval");
      }
    }
    previous_max_speed_ = observed_speed;
    last_observed_ = now;
  } catch (const std::exception & error) {
    fail(error.what()); throw;
  }
}

void ControlledStartup::prepare(const StartupIdentity & identity, const std::string & firmware,
                                const Feedback & sample, double now, bool echo_supported,
                                bool reseed_existing_mit) {
  if (phase_ != Phase::Inactive) throw std::runtime_error("Use a new transaction; startup is never restarted");
  if (identity.operation.empty() || identity.owner.empty() || identity.configuration.empty() ||
      !std::isfinite(now) || now < 0 || !echo_supported ||
      (firmware != "S-V1.9-0" && firmware != "S-V1.9-1")) {
    throw std::invalid_argument("Explicit startup identity, supported firmware and transmit echo required");
  }
  require_sample(sample);
  if (reseed_existing_mit ? !mit_ready(sample) :
      (sample.status->ctrl_mode != 0 && sample.status->ctrl_mode != 2)) {
    throw std::runtime_error(reseed_existing_mit
      ? "Explicit stationary reseed requires existing CAN MIT mode"
      : "No-writer startup cannot replace existing CAN or other control");
  }
  reseed_existing_mit_ = reseed_existing_mit;
  identity_ = identity;
  for (size_t i = 0; i < 6; ++i) origin_[i] = (*sample.position)[i];
  motor_origin_ = sample.motor_position;
  started_ = last_observed_ = now;
  phase_ = Phase::Observing;
}

void ControlledStartup::freeze(const StartupIdentity & identity, const MitTarget & output,
                               const Feedback & sample, double now) {
  require_identity(identity);
  if (phase_ != Phase::Prepared || frozen_) throw std::runtime_error("A prepared target can only be frozen once");
  check(sample, now);
  require_static_mit_output(output);
  for (size_t i = 0; i < 6; ++i) {
    const double nominal = output.position[i] - output.gravity_offset[i];
    const double measured = sample.motor_position ? (*sample.motor_position)[i] : (*sample.position)[i];
    if (std::abs(nominal - measured) > .00005) {
      throw std::invalid_argument("First nominal hold must match measured motor coordinates after bounded gravity compensation");
    }
  }
  const auto frames = encode_mit_command(output);
  hold_.assign(frames.begin(), frames.end());
  frozen_ = true;
}

StartupAction ControlledStartup::issue(StartupAction::Kind kind, std::vector<RawCanFrame> frames, double now) {
  if (pending_) throw std::logic_error("Previous startup batch is not confirmed");
  pending_ = StartupAction{++serial_, kind, std::move(frames), now};
  submitted_ = false;
  echoed_.assign(pending_->frames.size(), false);
  ignored_echo_.clear();
  issued_at_ = now;
  return *pending_;
}

std::optional<StartupAction> ControlledStartup::activate(const StartupIdentity & identity,
                                                        const Feedback & sample, double now) {
  require_identity(identity);
  // A repeated request resolves to the current phase; it never resends commands.
  if (serial_ != 0) return std::nullopt;
  if (phase_ != Phase::Prepared || !frozen_) throw std::runtime_error("Explicit prepared and frozen target required");
  check(sample, now);
  if (now - prepared_at_ > proposal_lifetime || (reseed_existing_mit_ ? !mit_ready(sample) :
      (sample.status->ctrl_mode != 0 && sample.status->ctrl_mode != 2))) {
    fail("Startup proposal expired or firmware control changed");
    throw std::runtime_error(failure_);
  }
  if (reseed_existing_mit_) {
    phase_ = Phase::AwaitSeed;
    return issue(StartupAction::Kind::Seed, hold_, now);
  }
  phase_ = Phase::AwaitStandby;
  return issue(StartupAction::Kind::Standby, {encode_mode_ctrl(0, 0, 50, 0)}, now);
}

void ControlledStartup::submitted(uint64_t serial, size_t accepted) {
  if (!pending_ || serial != pending_->serial || submitted_) {
    throw std::invalid_argument("Unknown or repeated startup submission result");
  }
  if (accepted != pending_->frames.size()) {
    fail("Startup batch partially accepted or failed; no retry");
    return;
  }
  submitted_ = true;
}
void ControlledStartup::echo(const RawCanFrame & frame, bool own_socket, double received_at) {
  if (!own_socket) { if (actuator_command(frame.can_id)) competing_command(); return; }
  if (!std::isfinite(received_at) || received_at < issued_at_) {
    ignored_echo_ = ", ignored_early_echo_id=" + std::to_string(frame.can_id) +
      ", early_us=" + std::to_string((issued_at_ - received_at) * 1e6);
    return;
  }
  if (received_at > issued_at_ + acknowledgement_timeout) { fail("Startup echo outside its acknowledgement interval"); return; }
  if (!pending_ || !submitted_) return;
  for (size_t i = 0; i < pending_->frames.size(); ++i) {
    const auto & expected = pending_->frames[i];
    if (expected.can_id == frame.can_id && expected.dlc == frame.dlc && expected.data == frame.data) {
      echoed_[i] = true; return;
    }
  }
  fail("Unexpected own-socket startup echo");
}
void ControlledStartup::competing_command() {
  if (phase_ != Phase::Inactive && phase_ != Phase::Cancelled && phase_ != Phase::Uncertain) {
    fail("Competing actuator writer invalidated startup");
  }
}

bool ControlledStartup::controlled_hold_confirmed() const noexcept {
  return phase_ == Phase::Holding || phase_ == Phase::Ready || phase_ == Phase::Committed || phase_ == Phase::HeldCancelled;
}

std::optional<StartupAction> ControlledStartup::observe(const StartupIdentity & identity,
                                                       const Feedback & sample, double now) {
  if (!(identity == identity_)) {
    fail("Observed startup ownership or configuration changed");
    throw std::invalid_argument(failure_);
  }
  if (phase_ == Phase::Inactive || phase_ == Phase::Cancelled || phase_ == Phase::Uncertain) return std::nullopt;
  check(sample, now);
  auto reject = [&](const char * reason) -> std::optional<StartupAction> { fail(reason); return std::nullopt; };
  if (phase_ == Phase::Observing || phase_ == Phase::Prepared) {
    if (reseed_existing_mit_ ? !mit_ready(sample) :
        (sample.status->ctrl_mode != 0 && sample.status->ctrl_mode != 2)) return reject("Firmware control changed during preparation");
    const double observation_window = reseed_existing_mit_ ? 1. : static_window;
    if (phase_ == Phase::Observing && now - started_ >= observation_window) {
      phase_ = Phase::Prepared; prepared_at_ = now;
    }
    if (phase_ == Phase::Prepared && now - prepared_at_ > proposal_lifetime) return reject("Startup proposal expired");
    return std::nullopt;
  }
  if (pending_ && now - issued_at_ > acknowledgement_timeout) {
    const auto reason = "Startup acknowledgement/retention interval exceeded; phase=" +
      std::to_string(static_cast<int>(phase_)) + ", elapsed_s=" + std::to_string(now - issued_at_) +
      ", echoes=" + std::to_string(std::count(echoed_.begin(), echoed_.end(), true)) + "/" +
      std::to_string(echoed_.size()) + ignored_echo_ + "; no retry";
    return reject(reason.c_str());
  }
  if (phase_ == Phase::AwaitStandby) {
    if (confirmed() && sample.status->ctrl_mode == 0 && fresh_status(sample, now)) {
      clear_pending(); phase_ = Phase::AwaitSeed;
      return issue(StartupAction::Kind::Seed, hold_, now);
    }
    return std::nullopt;
  }
  if (phase_ == Phase::AwaitSeed) {
    if (reseed_existing_mit_) {
      if (!mit_ready(sample)) return reject("Existing MIT mode changed during explicit reseed");
      if (confirmed() && fresh_status(sample, now)) {
        clear_pending(); phase_ = Phase::Settling; settling_since_ = now;
        return issue(StartupAction::Kind::Retain, hold_, now);
      }
      return std::nullopt;
    }
    if (sample.status->ctrl_mode != 0) return reject("Standby changed before seed confirmation");
    if (confirmed()) {
      clear_pending(); phase_ = Phase::AwaitCan;
      return issue(StartupAction::Kind::SelectCan, {encode_mode_ctrl(1, 6, 50, 0xAD)}, now);
    }
    return std::nullopt;
  }
  if (phase_ == Phase::AwaitCan) {
    if (confirmed() && mit_ready(sample) && fresh_status(sample, now)) {
      clear_pending(); phase_ = Phase::Settling; settling_since_ = now;
      return issue(StartupAction::Kind::Retain, hold_, now);
    }
    return std::nullopt;
  }
  if (!mit_ready(sample)) return reject("Owned startup hold lost its firmware mode");
  if (phase_ == Phase::Settling) {
    if (now - settling_since_ > settling_deadline) return reject("Startup did not settle within its finite interval");
    const bool quiet = std::all_of(sample.velocity.begin(), sample.velocity.end(),
      [](double speed) { return std::abs(speed) <= max_speed; });
    if (!quiet) quiet_since_.reset();
    else if (!quiet_since_) quiet_since_ = now;
    if (quiet_since_ && now - *quiet_since_ >= quiet_interval) {
      phase_ = cancel_while_settling_ ? Phase::HeldCancelled : Phase::Holding;
      holding_since_ = now;
    }
  }
  if (pending_ && !confirmed()) return std::nullopt;
  clear_pending();
  if (phase_ == Phase::Holding && now - holding_since_ >= static_window) phase_ = Phase::Ready;
  return issue(StartupAction::Kind::Retain, hold_, now);
}

void ControlledStartup::cancel(const StartupIdentity & identity) {
  require_identity(identity);
  if (phase_ == Phase::Cancelled || phase_ == Phase::Uncertain) return;
  if (phase_ == Phase::Settling) {
    // Keep the accepted zero-velocity output within the same finite settling
    // bounds; do not claim a stationary hold until quiet has been observed.
    cancel_while_settling_ = true;
    return;
  }
  if (controlled_hold_confirmed()) { phase_ = Phase::HeldCancelled; return; }
  fail("Startup cancelled before a controlled hold was confirmed");
}
void ControlledStartup::commit(const StartupIdentity & identity, const Feedback & sample, double now) {
  require_identity(identity);
  if (phase_ == Phase::Committed) return;
  if (phase_ != Phase::Ready || !confirmed()) throw std::runtime_error("Commit requires verified stationary hold and all current echoes");
  check(sample, now);
  if (!mit_ready(sample)) { fail("Firmware changed before startup commit"); throw std::runtime_error(failure_); }
  phase_ = Phase::Committed;
}

void ControlledStartup::transfer(const StartupIdentity & identity, const Feedback & sample, double now) {
  require_identity(identity);
  if (phase_ != Phase::Committed || !confirmed()) {
    throw std::runtime_error("Transfer requires committed hold and all current echoes");
  }
  check(sample, now);
  if (!mit_ready(sample)) { fail("Firmware changed before control transfer"); throw std::runtime_error(failure_); }
  clear_pending();
}

}  // namespace piper_x_driver::detail
