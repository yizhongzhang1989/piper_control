#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <deque>

#include "piper_x_driver/can_protocol.hpp"

namespace piper_x_driver::detail {

// Caller serializes registration and RX observations with the same mutex.
// Register only datagrams accepted by the socket, before releasing that mutex.
// Matching is independent of arrival order; duplicate frames each need an echo.
class CanTxConfirmation {
public:
  explicit CanTxConfirmation(bool include_mit = false) noexcept : include_mit_(include_mit) {}
  static bool tracked(uint32_t id) noexcept {
    return id == 0x151 || (id >= 0x155 && id <= 0x157) || (id >= 0x181 && id <= 0x186);
  }

  void accepted(const RawCanFrame * frames, size_t count) {
    for (size_t i = 0; i < count; ++i) {
      if (!tracks(frames[i].can_id)) continue;
      if (pending_.size() == 512) {
        failed_ = true;
        return;
      }
      pending_.push_back(frames[i]);
    }
  }

  // All own-socket echoes are consumed, including untracked IDs. They must
  // never refresh position/enable feedback or the sensor receive counter.
  bool observe(const RawCanFrame & frame, bool own_echo) {
    if (!own_echo) return false;
    if (!tracks(frame.can_id)) return true;
    const auto found = std::find_if(pending_.begin(), pending_.end(), [&](const auto & queued) {
      return queued.can_id == frame.can_id && queued.dlc == frame.dlc && frame.dlc <= 8 &&
        std::equal(queued.data.begin(), queued.data.begin() + queued.dlc, frame.data.begin());
    });
    if (found == pending_.end()) {
      failed_ = true;  // Unexpected echo: never infer a complete handoff.
    } else {
      pending_.erase(found);
      ++confirmed_;
    }
    return true;
  }

  bool complete() const noexcept { return !failed_ && pending_.empty(); }
  bool failed() const noexcept { return failed_; }
  size_t pending() const noexcept { return pending_.size(); }
  uint64_t confirmed() const noexcept { return confirmed_; }

private:
  bool tracks(uint32_t id) const noexcept {
    return tracked(id) || (include_mit_ && id >= 0x15a && id <= 0x15f);
  }
  bool include_mit_{false};
  std::deque<RawCanFrame> pending_;
  uint64_t confirmed_{0};
  bool failed_{false};
};

}  // namespace piper_x_driver::detail
