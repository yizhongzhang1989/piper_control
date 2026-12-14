#pragma once
#include <cmath>
#include <deque>
#include <optional>
namespace piper_x_driver::detail {
struct CpvAckSample { double kernel_unix{},received_monotonic{}; };
// Bounded receive history prevents a timer-zero ACK from overwriting the last
// reference ACK before a slower observer takes its final snapshot.
class CpvAckWindow {
 public:
  void observe(double kernel_unix,double received_monotonic) {
    if(!std::isfinite(kernel_unix) || !std::isfinite(received_monotonic) || kernel_unix<=0. || received_monotonic<=0.)return;
    entries_.push_back({kernel_unix,received_monotonic});
    if(entries_.size()>32)entries_.pop_front();
  }
  std::optional<CpvAckSample> before_stop(double write_unix,double deadline_unix,double zero_write_unix) const {
    if(!std::isfinite(write_unix) || !std::isfinite(deadline_unix) || !std::isfinite(zero_write_unix) || write_unix<=0. || deadline_unix<=write_unix || zero_write_unix<=write_unix)return std::nullopt;
    for(auto i=entries_.rbegin();i!=entries_.rend();++i)
      if(i->kernel_unix>=write_unix && i->kernel_unix<deadline_unix && i->kernel_unix<zero_write_unix)return *i;
    return std::nullopt;
  }
 private:
  std::deque<CpvAckSample> entries_;
};
} // namespace piper_x_driver::detail
