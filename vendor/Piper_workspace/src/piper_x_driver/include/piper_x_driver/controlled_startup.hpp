#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "piper_x_driver/can_protocol.hpp"

namespace piper_x_driver::detail {

// Deterministic transaction core only. It opens no sockets, calls no services,
// and cannot certify the provenance of evidence supplied by its native adapter.
// That adapter must enforce exclusive ownership, kernel receive/echo identity,
// monotonic time and the immutable configuration revision before every call.
struct StartupIdentity {
  std::string operation;
  std::string owner;
  std::string configuration;
  bool operator==(const StartupIdentity & other) const {
    return operation == other.operation && owner == other.owner && configuration == other.configuration;
  }
};

struct StartupAction {
  enum class Kind { Standby, Seed, SelectCan, Retain };
  uint64_t serial{0};
  Kind kind;
  std::vector<RawCanFrame> frames;
  double issued_at{0};
};

class ControlledStartup {
public:
  enum class Phase {
    Inactive, Observing, Prepared, AwaitStandby, AwaitSeed, AwaitCan,
    Settling, Holding, Ready, Committed, HeldCancelled, Cancelled, Uncertain
  };
  // Already-enabled stationary activation; never auto-enable, disable or reset.
  void prepare(const StartupIdentity & identity, const std::string & firmware,
               const Feedback & sample, double now, bool tx_echo_supported,
               bool reseed_existing_mit = false);
  void freeze(const StartupIdentity & identity, const MitTarget & computed_output,
              const Feedback & sample, double now);
  std::optional<StartupAction> activate(const StartupIdentity & identity,
                                       const Feedback & sample, double now);
  std::optional<StartupAction> observe(const StartupIdentity & identity,
                                      const Feedback & sample, double now);
  // The adapter must report partial/failed socket acceptance explicitly. It
  // must not retry a returned batch. Only own-socket echoes can confirm it.
  void submitted(uint64_t serial, size_t accepted_frames);
  void echo(const RawCanFrame & frame, bool own_socket, double received_at);
  void competing_command();
  // Transport/worker faults cannot be converted into a confirmed stop.
  void abort(const std::string & reason) { fail(reason); }
  void cancel(const StartupIdentity & identity);
  void commit(const StartupIdentity & identity, const Feedback & sample, double now);
  void transfer(const StartupIdentity & identity, const Feedback & sample, double now);

  Phase phase() const noexcept { return phase_; }
  const std::string & failure() const noexcept { return failure_; }
  bool controlled_hold_confirmed() const noexcept;
  uint64_t action_count() const noexcept { return serial_; }
  static bool actuator_command(uint32_t can_id) noexcept;

private:
  void require_identity(const StartupIdentity & identity) const;
  void check(const Feedback & sample, double now);
  void fail(const std::string & reason);
  StartupAction issue(StartupAction::Kind kind, std::vector<RawCanFrame> frames, double now);
  bool confirmed() const;
  bool fresh_status(const Feedback & sample, double now) const;
  void clear_pending();

  Phase phase_{Phase::Inactive};
  StartupIdentity identity_;
  std::string failure_;
  std::string ignored_echo_;
  Vec6 origin_{};
  std::optional<Vec6> motor_origin_;
  double started_{0}, last_observed_{0}, prepared_at_{0}, holding_since_{0}, issued_at_{0};
  double settling_since_{0};
  double previous_max_speed_{0}, transition_travel_{0};
  std::optional<double> quiet_since_;
  uint64_t serial_{0};
  std::optional<StartupAction> pending_;
  bool submitted_{false};
  std::vector<bool> echoed_;
  std::vector<RawCanFrame> hold_;
  bool frozen_{false};
  bool reseed_existing_mit_{false}, cancel_while_settling_{false};
};

}  // namespace piper_x_driver::detail
