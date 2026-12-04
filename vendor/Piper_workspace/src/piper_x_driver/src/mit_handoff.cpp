#include "piper_x_driver/mit_handoff.hpp"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <future>
#include <condition_variable>
#include <mutex>
#include <thread>
#include <sstream>
#include <stdexcept>
#include <string>
#include <fcntl.h>
#include <poll.h>
#include <sys/stat.h>
#include <unistd.h>

#include "piper_x_driver/controller.hpp"

namespace piper_x_driver::detail {
void with_periodic_static_hold(const std::function<void()> & hold,
                               const std::function<void()> & operation) {
  std::mutex mutex;
  std::condition_variable changed;
  bool stop=false;
  std::exception_ptr hold_error, operation_error;
  std::promise<void> initial;
  auto ready=initial.get_future();
  std::thread worker([&] {
    bool first=true;
    try {
      for (;;) {
        hold();
        if (first) { initial.set_value(); first=false; }
        std::unique_lock<std::mutex> lock(mutex);
        if (changed.wait_for(lock,std::chrono::milliseconds(5),[&] {return stop;})) break;
      }
    } catch (...) {
      hold_error=std::current_exception();
      if (first) initial.set_exception(hold_error);
    }
  });
  try { ready.get(); operation(); }
  catch (...) { operation_error=std::current_exception(); }
  { std::lock_guard<std::mutex> lock(mutex);stop=true; }
  changed.notify_all();worker.join();
  if (hold_error) std::rethrow_exception(hold_error);
  if (operation_error) std::rethrow_exception(operation_error);
}

namespace {
bool equal_frame(const RawCanFrame & a, const RawCanFrame & b) noexcept {
  return a.can_id == b.can_id && a.dlc == 8 && b.dlc == 8 && a.data == b.data;
}
}

bool same_mit_frames(const std::array<RawCanFrame, 6> & a,
                     const std::array<RawCanFrame, 6> & b) noexcept {
  for (size_t i = 0; i < 6; ++i) if (!equal_frame(a[i], b[i])) return false;
  return true;
}

void MitHoldHistory::observe(const RawCanFrame & frame, double stamp, bool local_sender) {
  if (frame.can_id < 0x15a || frame.can_id > 0x15f) return;
  const size_t i = frame.can_id - 0x15a;
  if (!std::isfinite(stamp) || stamp <= 0 || frame.dlc != 8) {
    last_[i] = since_[i] = -1;
    count_[i] = 0;
    local_[i] = false;
    return;
  }
  const bool continuous = last_[i] > 0 && stamp > last_[i] && stamp-last_[i] <= .015 &&
                          equal_frame(frame, frames_[i]) && local_sender == local_[i];
  if (!continuous) { since_[i] = stamp; count_[i] = 0; }
  frames_[i] = frame;
  last_[i] = stamp;
  local_[i] = local_sender;
  ++count_[i];
}

MitHoldObservation MitHoldHistory::snapshot(double now) const {
  MitHoldObservation result;
  result.frames = frames_;
  result.count = count_;
  result.local_sender = local_;
  for (size_t i = 0; i < 6; ++i) {
    result.age[i] = last_[i] > 0 ? now-last_[i] : -1.;
    result.unchanged_s[i] = since_[i] > 0 ? last_[i]-since_[i] : 0.;
  }
  return result;
}

void MitHoldHistory::require_match(const std::array<RawCanFrame, 6> & expected,
                                   double now, bool require_quiet) const {
  if (!std::isfinite(now)) throw std::invalid_argument("Invalid handoff observation time");
  const auto current = snapshot(now);
  for (size_t i = 0; i < 6; ++i) {
    if (expected[i].can_id != 0x15a+i || !equal_frame(current.frames[i], expected[i]) ||
        !current.local_sender[i] || current.count[i] < 80 || current.unchanged_s[i] < .5 ||
        !std::isfinite(current.age[i]) || current.age[i] < (require_quiet ? .006 : 0.) ||
        current.age[i] > (require_quiet ? .030 : .015)) {
      throw std::runtime_error("Static MIT handoff evidence incomplete, changed, stale or not quiet at joint " +
                               std::to_string(i+1));
    }
  }
}

void require_static_mit_feedback(const Feedback & sample) {
  if (!sample.position || !sample.has_velocity_torque || !fresh(sample.age, .2) || !fresh(sample.motor_age, .05) ||
      !mit_feedback_ready(sample) || sample.status->arm_status != 0 || sample.status->err_code != 0) {
    throw std::runtime_error("Static MIT adoption requires complete healthy fresh feedback");
  }
  for (size_t i = 0; i < 6; ++i) {
    if (!sample.enabled[i] || !std::isfinite((*sample.position)[i]) ||
        !std::isfinite(sample.velocity[i]) || std::abs(sample.velocity[i]) > .005 ||
        !std::isfinite(sample.torque[i])) {
      throw std::runtime_error("Static MIT adoption requires six stationary enabled joints");
    }
  }
}

void require_static_mit_output(const MitTarget & output) {
  for (size_t i = 0; i < 6; ++i) {
    if (!std::isfinite(output.position[i]) || !std::isfinite(output.velocity[i]) ||
        !std::isfinite(output.kp[i]) || !std::isfinite(output.kd[i]) ||
        !std::isfinite(output.torque[i]) || !std::isfinite(output.gravity_offset[i]) ||
        output.velocity[i] != 0 || std::abs(output.position[i]) > 12.5 ||
        output.kp[i] <= 0 || output.kp[i] > 500 || output.kd[i] < 0 || output.kd[i] > 100 ||
        std::abs(output.gravity_offset[i]) > MAX_GRAVITY_OFFSET ||
        std::abs(output.torque[i]) > 8.0*JOINT_TORQUE_B[i]*JOINT_TORQUE_C[i]) {
      throw std::invalid_argument("MIT adoption requires a finite bounded static computed output with positive stiffness");
    }
  }
}

StoppedWriter::StoppedWriter(int pidfd) {
  fd_ = ::fcntl(pidfd, F_DUPFD_CLOEXEC, 3);
  if (fd_ < 0) throw std::runtime_error("Cannot duplicate prepared writer pidfd");
  try {
    std::ifstream info("/proc/self/fdinfo/" + std::to_string(fd_));
    std::string line;
    while (std::getline(info, line)) {
      if (line.rfind("Pid:", 0) == 0) { std::istringstream(line.substr(4)) >> pid_; break; }
    }
    struct stat identity{};
    if (pid_ <= 1 || pid_ == ::getpid() || pid_ == ::getppid() ||
        ::stat(("/proc/" + std::to_string(pid_)).c_str(), &identity) != 0 ||
        identity.st_uid != ::getuid() || !stopped()) {
      throw std::runtime_error("Prepared writer must be a live, same-user, fully stopped distinct process");
    }
  } catch (...) {
    ::close(fd_); fd_ = -1; throw;
  }
}

StoppedWriter::~StoppedWriter() { if (fd_ >= 0) ::close(fd_); }

bool StoppedWriter::exited() const {
  pollfd descriptor{fd_, POLLIN, 0};
  const int result = ::poll(&descriptor, 1, 0);
  if (result < 0 || (descriptor.revents & (POLLERR | POLLNVAL))) {
    throw std::runtime_error("Prepared writer pidfd state unavailable");
  }
  return (descriptor.revents & POLLIN) != 0;
}

bool StoppedWriter::stopped() const {
  if (exited()) return false;
  size_t threads = 0;
  try {
    for (const auto & entry : std::filesystem::directory_iterator("/proc/" + std::to_string(pid_) + "/task")) {
      std::ifstream stat(entry.path()/"stat");
      std::string line;
      std::getline(stat, line);
      const auto end = line.rfind(')');
      if (end == std::string::npos || end+2 >= line.size() || line[end+2] != 'T') return false;
      ++threads;
    }
  } catch (const std::filesystem::filesystem_error &) { return false; }
  return threads > 0 && !exited();
}

}  // namespace piper_x_driver::detail
