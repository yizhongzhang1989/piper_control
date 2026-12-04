#pragma once

#include <array>
#include <cstdint>
#include <functional>

#include "piper_x_driver/can_protocol.hpp"

namespace piper_x_driver::detail {

struct MitHoldObservation {
  std::array<RawCanFrame, 6> frames{};
  std::array<double, 6> age{};
  std::array<double, 6> unchanged_s{};
  std::array<uint64_t, 6> count{};
  std::array<bool, 6> local_sender{};
};

// Kernel receive timestamps, not the age of an exported file or ROS message.
// The caller holds its receive mutex. Own socket echoes must not enter this history.
class MitHoldHistory {
public:
  void observe(const RawCanFrame & frame, double stamp, bool local_sender);
  MitHoldObservation snapshot(double now) const;
  void require_match(const std::array<RawCanFrame, 6> & expected, double now,
                     bool require_quiet) const;
private:
  std::array<RawCanFrame, 6> frames_{};
  std::array<double, 6> last_{{-1, -1, -1, -1, -1, -1}};
  std::array<double, 6> since_{{-1, -1, -1, -1, -1, -1}};
  std::array<uint64_t, 6> count_{};
  std::array<bool, 6> local_{};
};

bool same_mit_frames(const std::array<RawCanFrame, 6> & a,
                     const std::array<RawCanFrame, 6> & b) noexcept;
void require_static_mit_feedback(const Feedback & sample);
void require_static_mit_output(const MitTarget & output);

// Run a potentially blocking interface operation while a temporary worker
// repeats an already verified hold every 5 ms. Caller owns exclusive control;
// hold must validate feedback and may only retain that same output. Joins on
// every exit and propagates both operation and hold failures; no retry/restart.
void with_periodic_static_hold(const std::function<void()> & hold,
                               const std::function<void()> & operation);

// Owns a duplicate pidfd, so later PID reuse cannot authorize a different writer.
// Only reads process state; it never pauses, resumes, kills, or starts a process.
class StoppedWriter {
public:
  explicit StoppedWriter(int pidfd);
  ~StoppedWriter();
  StoppedWriter(const StoppedWriter &) = delete;
  StoppedWriter & operator=(const StoppedWriter &) = delete;
  bool stopped() const;
  bool exited() const;
private:
  int fd_{-1};
  int pid_{-1};
};

}  // namespace piper_x_driver::detail
