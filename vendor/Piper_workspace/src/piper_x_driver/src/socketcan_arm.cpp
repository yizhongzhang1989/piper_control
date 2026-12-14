#include "piper_x_driver/socketcan_arm.hpp"

#include <linux/can.h>
#include <linux/can/raw.h>
#include <linux/net_tstamp.h>
#include <net/if.h>
#include <linux/if.h>
#include <ifaddrs.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstring>
#include <stdexcept>

namespace piper_x_driver {
namespace {
thread_local const SocketCanArm * physical_recovery_owner = nullptr;
thread_local uint64_t physical_recovery_generation = 0;
}
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg2Rad = kPi / 180.0;

#ifndef SO_TIMESTAMPNS
#define SO_TIMESTAMPNS 35
#endif

double wall_now() noexcept {
  struct timespec ts{};
  ::clock_gettime(CLOCK_REALTIME, &ts);
  return static_cast<double>(ts.tv_sec) + static_cast<double>(ts.tv_nsec) * 1e-9;
}

double mono_now() noexcept {
  struct timespec ts{};
  ::clock_gettime(CLOCK_MONOTONIC, &ts);
  return static_cast<double>(ts.tv_sec) + static_cast<double>(ts.tv_nsec) * 1e-9;
}

int16_t get_be_i16(const uint8_t * p) noexcept {
  return static_cast<int16_t>((static_cast<uint16_t>(p[0]) << 8) | static_cast<uint16_t>(p[1]));
}

int32_t get_be_i32(const uint8_t * p) noexcept {
  return static_cast<int32_t>(
    (static_cast<uint32_t>(p[0]) << 24) |
    (static_cast<uint32_t>(p[1]) << 16) |
    (static_cast<uint32_t>(p[2]) << 8) |
    static_cast<uint32_t>(p[3]));
}

std::string trim_fw(const uint8_t * p, size_t n) {
  size_t b = 0;
  while (b < n && (p[b] == 0 || p[b] == ' ')) {
    ++b;
  }
  size_t e = n;
  while (e > b && (p[e - 1] == 0 || p[e - 1] == ' ')) {
    --e;
  }
  return std::string(reinterpret_cast<const char *>(p + b), e - b);
}

bool supported_firmware(const std::string & sw) {
  return sw == "S-V1.9-0" || sw == "S-V1.9-1";
}

}  // namespace

bool detail::interface_supports_tx_echo(const std::string & channel) {
  struct ifaddrs * interfaces = nullptr;
  if (::getifaddrs(&interfaces) != 0) return false;
  bool supported = false;
  for (auto * current = interfaces; current != nullptr; current = current->ifa_next) {
    if (current->ifa_name && channel == current->ifa_name && (current->ifa_flags & IFF_ECHO)) {
      supported = true;
      break;
    }
  }
  ::freeifaddrs(interfaces);
  return supported;
}

SocketCanArm::SocketCanArm(const std::string & channel, Access access, bool direct_joint_stream, bool cpv_joint_stream)
: channel_(channel), access_(access)
{
  if (cpv_joint_stream && (direct_joint_stream || access != Access::Control))
    throw std::invalid_argument("CPV stream requires exclusive ordinary control access");
  direct_joint_stream_ = direct_joint_stream;
  cpv_joint_stream_ = cpv_joint_stream;
  if (access_ == Access::Prepared) adoption_.store(Adoption::Prepared);
  if (access_ == Access::ControlledStartup) tx_confirmation_ = detail::CanTxConfirmation(true);
  try {
    open_and_configure_socket();
    rx_thread_ = std::thread(&SocketCanArm::rx_loop, this);

    // Passive/adoption access must never configure the arm to obtain feedback.
    // Control startup can encounter a silent Leader after firmware dragging.
    if (access_ != Access::Control) {
      const double stream_deadline = mono_now() + 2.0;
      std::unique_lock<std::mutex> lock(rx_mu_);
      while (rx_frame_counter_ == 0) {
        if (mono_now() >= stream_deadline) {
          throw std::runtime_error(channel_ + ": CAN receive stream did not become ready");
        }
        rx_cv_.wait_for(lock, std::chrono::milliseconds(20));
      }
    }

    // Observation never queries firmware or changes a mode to obtain feedback.
    // Its immutable access cannot later become control without a new instance.
    if (read_only()) return;
    if (access_ == Access::Prepared || access_ == Access::ControlledStartup) {
      // This worker only waits; every command entry remains blocked. Starting
      // it now avoids allocation/thread creation during the short takeover.
      grip_thread_ = std::thread(&SocketCanArm::grip_interp_loop, this);
      if (access_ == Access::ControlledStartup) {
        startup_thread_ = std::thread(&SocketCanArm::startup_loop, this);
      }
      return;
    }

    // Let an existing status stream declare physical ownership before writing.
    // Silence is not permission to enable/move: first identify the firmware,
    // restore its Follower reporting role, then require fresh measured feedback.
    const double status_deadline = mono_now() + 0.2;
    while (!snapshot().status.has_value() && mono_now() < status_deadline) {
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    require_control();

    // Query and verify firmware (S-V1.9-0 / S-V1.9-1), up to 4 attempts.
    std::string sw_version;
    for (int attempt = 0; attempt < 4; ++attempt) {
      {
        std::lock_guard<std::mutex> lock(rx_mu_);
        fw_buf_.clear();
      }
      send_frame(encode_req_firmware());
      const double timeout_s = (attempt == 0) ? 2.0 : 0.5;
      const double fw_deadline = mono_now() + timeout_s;
      std::unique_lock<std::mutex> lock(rx_mu_);
      while (mono_now() < fw_deadline) {
        if (fw_buf_.size() >= 3 &&
            !(fw_buf_[0] == 'H' && fw_buf_[1] == '-' && fw_buf_[2] == 'V'))
        {
          fw_buf_.clear();
        }
        if (fw_buf_.size() >= 88) {
          sw_version = trim_fw(fw_buf_.data() + 60, 8);
          break;
        }
        rx_cv_.wait_for(lock, std::chrono::milliseconds(5));
      }
      lock.unlock();
      if (supported_firmware(sw_version)) {
        break;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    if (!supported_firmware(sw_version)) {
      throw std::runtime_error(
        channel_ + ": expected ('S-V1.9-0', 'S-V1.9-1'), received '" + sw_version + "'");
    }

    if (cpv_joint_stream_ && sw_version != "S-V1.9-1")
      throw std::runtime_error("Experimental CPV position requires verified S-V1.9-1 firmware");

    // Leader/Follower is the reporting/linkage role, distinct from 0x150
    // teaching and 0x151 motion mode. Do not send enable, target, reset, or
    // end-teaching commands before the recovered status has been checked.
    send_frame(encode_leader_follower_config(0xFC));

    // Wait up to 1.5 s for complete fresh feedback, without reclaiming teaching.
    const double wait_until = mono_now() + 1.5;
    while (true) {
      require_control();
      const Feedback sample = snapshot();
      if (sample.status.has_value() && sample.position.has_value() && fresh(sample.age)) {
        require_control();
        break;
      }
      if (mono_now() >= wait_until) {
        throw std::runtime_error(channel_ + ": fresh CAN status and joint feedback required after Follower configuration");
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }

    grip_thread_ = std::thread(&SocketCanArm::grip_interp_loop, this);
  } catch (...) {
    disconnect_internal();
    throw;
  }
}

SocketCanArm::~SocketCanArm() {
  try {
    close();
  } catch (...) {
  }
}

void SocketCanArm::open_and_configure_socket() {
  sock_ = ::socket(PF_CAN, SOCK_RAW | SOCK_CLOEXEC, CAN_RAW);
  if (sock_ < 0) {
    throw std::runtime_error(
      channel_ + ": socket(PF_CAN) failed: " + std::string(std::strerror(errno)));
  }

  struct ifreq ifr{};
  std::strncpy(ifr.ifr_name, channel_.c_str(), IFNAMSIZ - 1);
  if (::ioctl(sock_, SIOCGIFINDEX, &ifr) < 0) {
    const int err = errno;
    ::close(sock_);
    sock_ = -1;
    throw std::runtime_error(
      "Device '" + channel_ + "' does not exist: " + std::string(std::strerror(err)));
  }
  const int ifindex = ifr.ifr_ifindex;

  if (access_ == Access::Control || access_ == Access::ControlledStartup) {
    // Kernel-owned reservation, scoped to this network namespace and released
    // on process death. It excludes other participating native writers; foreign
    // software is still detected independently from actuator frames on CAN.
    writer_reservation_ = ::socket(AF_UNIX, SOCK_DGRAM | SOCK_CLOEXEC, 0);
    sockaddr_un reservation{};
    reservation.sun_family = AF_UNIX;
    const auto name = std::string("piper-x-writer-") + std::to_string(ifindex);
    std::copy(name.begin(), name.end(), reservation.sun_path + 1);
    const auto length = static_cast<socklen_t>(offsetof(sockaddr_un, sun_path) + 1 + name.size());
    if (writer_reservation_ < 0 ||
        ::bind(writer_reservation_, reinterpret_cast<sockaddr *>(&reservation), length) != 0) {
      throw std::runtime_error("CAN interface already reserved or writer reservation unavailable");
    }
  }

  // Enable kernel nanosecond receive timestamps (matches python-can SO_TIMESTAMPNS).
  int ts_enable = 1;
  const bool timestamps_ok = ::setsockopt(sock_, SOL_SOCKET, SO_TIMESTAMPNS, &ts_enable, sizeof(ts_enable)) == 0;
  const bool overflow_ok = ::setsockopt(sock_, SOL_SOCKET, SO_RXQ_OVFL, &ts_enable, sizeof(ts_enable)) == 0;

  int loopback = 1;
  const bool loopback_ok = ::setsockopt(sock_, SOL_CAN_RAW, CAN_RAW_LOOPBACK, &loopback, sizeof(loopback)) == 0;
  int recv_own = 1;
  const bool own_echo_ok = ::setsockopt(sock_, SOL_CAN_RAW, CAN_RAW_RECV_OWN_MSGS, &recv_own, sizeof(recv_own)) == 0;
  tx_confirmation_supported_ = timestamps_ok && overflow_ok && loopback_ok && own_echo_ok && detail::interface_supports_tx_echo(channel_);

  // Kernel-level whitelist filter for all arm + gripper RX CAN IDs.
  static constexpr uint32_t kAllowedIds[] = {
    0x150, 0x151, 0x152, 0x153, 0x154, 0x155, 0x156, 0x157, 0x158, 0x159,
    0x191, 0x470, 0x471, 0x477,
    0x15A, 0x15B, 0x15C, 0x15D, 0x15E, 0x15F,
    0x181, 0x182, 0x183, 0x184, 0x185, 0x186,
    0x251, 0x252, 0x253, 0x254, 0x255, 0x256,
    0x261, 0x262, 0x263, 0x264, 0x265, 0x266,
    0x2A1, 0x2A2, 0x2A3, 0x2A4, 0x2A5, 0x2A6, 0x2A7, 0x2A8,
    0x476, 0x4AF,
  };
  struct can_filter filters[sizeof(kAllowedIds) / sizeof(kAllowedIds[0])];
  for (size_t i = 0; i < sizeof(kAllowedIds) / sizeof(kAllowedIds[0]); ++i) {
    filters[i].can_id = kAllowedIds[i];
    filters[i].can_mask = CAN_SFF_MASK | CAN_EFF_FLAG | CAN_RTR_FLAG;
  }
  if (::setsockopt(sock_, SOL_CAN_RAW, CAN_RAW_FILTER, filters, sizeof(filters)) != 0) {
    throw std::runtime_error("Cannot install complete CAN feedback and command filters");
  }

  int rcvbuf = SOCKETCAN_RCVBUF_REQUEST;
  (void)::setsockopt(sock_, SOL_SOCKET, SO_RCVBUF, &rcvbuf, sizeof(rcvbuf));

  struct sockaddr_can addr{};
  addr.can_family = AF_CAN;
  addr.can_ifindex = ifindex;
  if (::bind(sock_, reinterpret_cast<struct sockaddr *>(&addr), sizeof(addr)) < 0) {
    const int err = errno;
    ::close(sock_);
    sock_ = -1;
    throw std::runtime_error(
      channel_ + ": bind failed: " + std::string(std::strerror(err)));
  }

  // Drain any stale queued frames and immediately detect ENETDOWN if interface is DOWN.
  struct can_frame drain_frame{};
  while (true) {
    const ssize_t n = ::recv(sock_, &drain_frame, sizeof(drain_frame), MSG_DONTWAIT);
    if (n < 0) {
      if (errno == EAGAIN || errno == EWOULDBLOCK) {
        break;
      }
      const int err = errno;
      ::close(sock_);
      sock_ = -1;
      throw std::runtime_error(
        "Error receiving on " + channel_ + ": " + std::string(std::strerror(err)) +
        " [Error Code " + std::to_string(err) + "]");
    }
    if (n == 0) {
      break;
    }
  }
}

void SocketCanArm::rx_loop() {
  constexpr size_t kBatchSize = 32;
  struct can_frame frames[kBatchSize];
  struct iovec iovs[kBatchSize];
  alignas(struct cmsghdr) char ctrl_bufs[kBatchSize][CMSG_SPACE(sizeof(struct timespec)) + CMSG_SPACE(sizeof(uint32_t))];
  struct mmsghdr msgs[kBatchSize];
  std::memset(msgs, 0, sizeof(msgs));
  for (size_t i = 0; i < kBatchSize; ++i) {
    iovs[i].iov_base = &frames[i];
    iovs[i].iov_len = sizeof(struct can_frame);
    msgs[i].msg_hdr.msg_iov = &iovs[i];
    msgs[i].msg_hdr.msg_iovlen = 1;
    msgs[i].msg_hdr.msg_control = ctrl_bufs[i];
    msgs[i].msg_hdr.msg_controllen = sizeof(ctrl_bufs[i]);
  }

  struct pollfd pfd{};
  pfd.fd = sock_;
  pfd.events = POLLIN;

  while (!stop_rx_.load(std::memory_order_relaxed)) {
    const int pr = ::poll(&pfd, 1, 50);
    if (pr <= 0) {
      continue;
    }
    for (size_t i = 0; i < kBatchSize; ++i) {
      msgs[i].msg_hdr.msg_controllen = sizeof(ctrl_bufs[i]);
      msgs[i].msg_hdr.msg_flags = 0;
    }
    const int nmsgs = ::recvmmsg(sock_, msgs, kBatchSize, MSG_DONTWAIT, nullptr);
    if (nmsgs < 0) {
      if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR ||
          errno == ENETDOWN || errno == ENOBUFS)
      {
        continue;
      }
      break;
    }
    if (nmsgs == 0) {
      continue;
    }
    const double fallback_ts = wall_now();
    bool wake_waiters = false;
    {
      std::lock_guard<std::mutex> lock(rx_mu_);
      const bool was_zero = (rx_frame_counter_ == 0);
      for (int i = 0; i < nmsgs; ++i) {
        if (msgs[i].msg_len < sizeof(struct can_frame)) {
          continue;
        }
        const struct can_frame & cf = frames[i];
        if ((cf.can_id & (CAN_ERR_FLAG | CAN_RTR_FLAG | CAN_EFF_FLAG)) != 0) {
          continue;
        }
        double stamp = fallback_ts;
        bool kernel_stamp = false;
        for (struct cmsghdr * cmsg = CMSG_FIRSTHDR(&msgs[i].msg_hdr);
             cmsg != nullptr;
             cmsg = CMSG_NXTHDR(&msgs[i].msg_hdr, cmsg))
        {
          if (cmsg->cmsg_level == SOL_SOCKET && cmsg->cmsg_type == SO_TIMESTAMPNS &&
              cmsg->cmsg_len >= CMSG_LEN(sizeof(struct timespec))) {
            struct timespec ts{};
            std::memcpy(&ts, CMSG_DATA(cmsg), sizeof(ts));
            stamp = static_cast<double>(ts.tv_sec) + static_cast<double>(ts.tv_nsec) * 1e-9;
            kernel_stamp = true;
          }
          if (cmsg->cmsg_level == SOL_SOCKET && cmsg->cmsg_type == SO_RXQ_OVFL &&
              cmsg->cmsg_len >= CMSG_LEN(sizeof(uint32_t))) {
            uint32_t dropped = 0;
            std::memcpy(&dropped, CMSG_DATA(cmsg), sizeof(dropped));
            if (startup_watch_ && dropped != rx_dropped_) startup_rx_fault_ = true;
            rx_dropped_ = dropped;
          }
        }
        const uint32_t cid = cf.can_id & CAN_SFF_MASK;
        const bool actuator_command = detail::ControlledStartup::actuator_command(cid) ||
          (cid >= 0x181 && cid <= 0x186 && cf.can_dlc >= 1 && cf.data[0] == 'w');
        const bool own = (msgs[i].msg_hdr.msg_flags & MSG_CONFIRM) != 0;
        RawCanFrame raw;
        raw.can_id = cid; raw.dlc = cf.can_dlc;
        std::copy_n(cf.data, 8, raw.data.begin());
        if (startup_watch_) {
          // A clock step, missing timestamps, or lost event history invalidates
          // activation; none may turn a delayed echo into fresh evidence.
          if (!kernel_stamp || (msgs[i].msg_hdr.msg_flags & (MSG_CTRUNC | MSG_TRUNC)) ||
              std::abs((mono_now() - wall_now()) - startup_clock_offset_) > .005 ||
              stamp > fallback_ts + .001) startup_rx_fault_ = true;
          if (actuator_command) {
            if (startup_transferred_.load()) {
              if (!own) startup_control_fault_.store(true);
            } else if (startup_events_.size() >= 512) startup_rx_fault_ = true;
            else {
              const double event_time = own
                ? (stamp < startup_tx_wall_start_ ? -1. :
                  startup_tx_mono_start_ + (stamp - startup_tx_wall_start_))
                : stamp + startup_clock_offset_;
              startup_events_.push_back({raw, own, event_time});
            }
          }
          if (startup_rx_fault_ && startup_transferred_.load()) startup_control_fault_.store(true);
        }
        if (own) {
          if (tx_confirmation_supported_) {
            tx_confirmation_.observe(raw, true);
            if (adoption_confirmation_) adoption_confirmation_->observe(raw, true);
          }
          wake_waiters = true;
          continue;  // A local TX echo is never a measured robot state.
        }
        if (actuator_command) ++foreign_actuator_revision_;
        if (actuator_command && access_ == Access::Prepared && adoption_started_wall_ > 0 &&
            (!kernel_stamp || stamp >= adoption_started_wall_)) {
          adoption_.store(Adoption::Failed);  // Any competing actuator writer.
          wake_waiters = true;
        }
        if (cid >= 0x15a && cid <= 0x15f) {
          RawCanFrame command;
          command.can_id = cid;
          command.dlc = cf.can_dlc;
          std::copy_n(cf.data, 8, command.data.begin());
          mit_history_.observe(command, kernel_stamp ? stamp : -1.,
                               (msgs[i].msg_hdr.msg_flags & MSG_DONTROUTE) != 0);
          continue;  // Commands never refresh measured feedback or its counter.
        }
        if (cid == 0x4AF || cid == 0x476) {
          wake_waiters = true;
        }
        if (cid == 0x4AF && startup_watch_ && stamp < startup_firmware_after_) continue;
        if (cid >= 0x181 && cid <= 0x186 && (!kernel_stamp || stamp > fallback_ts+.001)) continue;
        parse_frame(cid, cf.can_dlc, cf.data, stamp);
        ++rx_frame_counter_;
      }
      if (was_zero && rx_frame_counter_ > 0) {
        wake_waiters = true;
      }
    }
    if (wake_waiters) {
      rx_cv_.notify_all();
    }
  }
}

void SocketCanArm::parse_frame(
  uint32_t can_id, uint8_t dlc, const uint8_t * d, double rx_stamp)
{
  if (can_id >= 0x181 && can_id <= 0x186) {
    const size_t joint = can_id-0x181;
    if (dlc == 1 && d[0] == 0xAC) {cpv_ack_stamp_[joint] = rx_stamp;cpv_ack_history_[joint].observe(rx_stamp,mono_now());}
    if (dlc == 7 && d[0] == 'a' && d[1] == 'k' && d[2] == 'i') {
      cpv_ki_raw_[joint] = get_be_i32(d+3); cpv_ki_stamp_[joint] = rx_stamp;
    }
    if (dlc == 7 && d[0] == 'a' && d[1] == 'k' && d[2] == 'p') {
      cpv_kp_raw_[joint] = get_be_i32(d+3); cpv_kp_stamp_[joint] = rx_stamp;
    }
    if (dlc == 7 && d[0] == 'a' && d[1] == 'p' && d[2] == 'p') {
      cpv_pp_raw_[joint] = get_be_i32(d+3); cpv_pp_stamp_[joint] = rx_stamp;
    }
    if (dlc == 7 && d[0] == 'a' && d[1] == 'v' && d[2] == 'v') {
      cpv_vv_raw_[joint] = get_be_i32(d+3); cpv_vv_stamp_[joint] = rx_stamp;
    }
    if (dlc == 7 && d[0] == 'a' && d[1] == 's' && d[2] == 'p') {
      cpv_sp_raw_[joint] = get_be_i32(d+3); cpv_sp_stamp_[joint] = rx_stamp;
    }
    if (dlc == 7 && d[0] == 'a' && d[1] == 'a' && d[2] == 'c') {
      cpv_ac_raw_[joint] = get_be_i32(d+3); cpv_ac_stamp_[joint] = rx_stamp;
    }
    if (dlc == 7 && d[0] == 'a' && d[1] == 'd' && d[2] == 'c') {
      cpv_dc_raw_[joint] = get_be_i32(d+3); cpv_dc_stamp_[joint] = rx_stamp;
    }
    return;
  }
  switch (can_id) {
    case 0x2A5:
    case 0x2A6:
    case 0x2A7: {
      if (dlc < 8) return;
      const int p = static_cast<int>(can_id - 0x2A5);
      joint_pos_[2 * p] = static_cast<double>(get_be_i32(d)) * 1e-3 * kDeg2Rad;
      joint_pos_[2 * p + 1] = static_cast<double>(get_be_i32(d + 4)) * 1e-3 * kDeg2Rad;
      joint_pair_stamp_[p] = rx_stamp;
      has_joint_pair_[p] = true;
      break;
    }
    case 0x2A8: {
      if (dlc < 8) return;
      const int32_t raw_val = get_be_i32(d);
      grip_force_ = static_cast<double>(get_be_i16(d + 4)) * 1e-3;
      const uint8_t status_code = d[6];
      const uint8_t g_mode = d[7];
      grip_angle_mode_ = (g_mode == 0x01);
      grip_value_ = grip_angle_mode_
        ? (static_cast<double>(raw_val) * 1e-3)
        : (static_cast<double>(raw_val) * 1e-6);
      grip_enabled_ = ((status_code & (1u << 6)) != 0);
      grip_stamp_ = rx_stamp;
      has_grip_ = true;
      break;
    }
    case 0x2A1: {
      if (dlc < 8) return;
      status_.ctrl_mode = d[0];
      status_.arm_status = d[1];
      status_.mode_feedback = d[2];
      status_.teach_status = d[3];
      const bool teaching = d[3] == 1 || d[3] == 3 || d[3] == 4 || d[3] == 5;
      if (teaching && !physical_teach_active_.exchange(true)) {
        physical_teach_generation_.fetch_add(1);
        physical_teach_pending_.store(true);
      } else if (!teaching) {
        physical_teach_active_.store(false);
      }
      status_.motion_status = d[4];
      status_.trajectory_num = d[5];
      status_.err_code = static_cast<int>((static_cast<uint16_t>(d[6]) << 8) | d[7]);
      status_stamp_ = rx_stamp;
      has_status_ = true;
      break;
    }
    case 0x2A2: {
      if (dlc < 8) return;
      pose_[0] = static_cast<double>(get_be_i32(d)) * 1e-6;
      pose_[1] = static_cast<double>(get_be_i32(d + 4)) * 1e-6;
      pose_stamp_[0] = rx_stamp;
      has_pose_part_[0] = true;
      break;
    }
    case 0x2A3: {
      if (dlc < 8) return;
      pose_[2] = static_cast<double>(get_be_i32(d)) * 1e-6;
      pose_[3] = static_cast<double>(get_be_i32(d + 4)) * 1e-3 * kDeg2Rad;
      pose_stamp_[1] = rx_stamp;
      has_pose_part_[1] = true;
      break;
    }
    case 0x2A4: {
      if (dlc < 8) return;
      pose_[4] = static_cast<double>(get_be_i32(d)) * 1e-3 * kDeg2Rad;
      pose_[5] = static_cast<double>(get_be_i32(d + 4)) * 1e-3 * kDeg2Rad;
      pose_stamp_[2] = rx_stamp;
      has_pose_part_[2] = true;
      break;
    }
    case 0x251:
    case 0x252:
    case 0x253:
    case 0x254:
    case 0x255:
    case 0x256: {
      if (dlc < 8) return;
      const int j = static_cast<int>(can_id - 0x251);
      motor_position_[j] = static_cast<double>(get_be_i32(d + 4)) * 1e-3;
      motor_vel_[j] = static_cast<double>(get_be_i16(d)) * 1e-3;
      const double current = static_cast<double>(get_be_i16(d + 2)) * 1e-3;
      motor_torque_[j] = current * HIGH_SPD_TORQUE_SCALE[j];
      motor_stamp_[j] = rx_stamp;
      has_motor_[j] = true;
      break;
    }
    case 0x261:
    case 0x262:
    case 0x263:
    case 0x264:
    case 0x265:
    case 0x266: {
      if (dlc < 8) return;
      const int j = static_cast<int>(can_id - 0x261);
      driver_enabled_[j] = ((d[5] & (1u << 6)) != 0);
      driver_stamp_[j] = rx_stamp;
      has_driver_[j] = true;
      break;
    }
    case 0x155:
    case 0x156:
    case 0x157: {
      if (dlc < 8) return;
      const int p = static_cast<int>(can_id - 0x155);
      leader_pos_[2 * p] = static_cast<double>(get_be_i32(d)) * 1e-3 * kDeg2Rad;
      leader_pos_[2 * p + 1] = static_cast<double>(get_be_i32(d + 4)) * 1e-3 * kDeg2Rad;
      leader_pair_stamp_[p] = rx_stamp;
      has_leader_pair_[p] = true;
      break;
    }
    case 0x476: {
      if (dlc < 2) return;
      has_resp_476_ = true;
      resp_476_index_ = d[0];
      resp_476_zero_ok_ = d[1];
      break;
    }
    case 0x4AF: {
      if (dlc != 8) return;
      if (d[0] == 0x01 && d[1] == 0 && d[2] == 0 && d[3] == 0 &&
          d[4] == 0 && d[5] == 0 && d[6] == 0 && d[7] == 0)
      {
        return;
      }
      if (fw_buf_.size() + 8 > 88) {
        fw_buf_.clear();
      }
      fw_buf_.insert(fw_buf_.end(), d, d + 8);
      break;
    }
    default:
      break;
  }
}

Feedback SocketCanArm::snapshot() {
  const bool drag_active = in_drag_mode_.load(std::memory_order_relaxed);

  std::lock_guard<std::mutex> lock(rx_mu_);
  // Sample CLOCK_REALTIME *after* acquiring rx_mu_ so frames committed just before
  // rx_mu_ was released never appear in the future; clamp small kernel/NTP skew (<0) to 0.
  const double now = wall_now();
  auto compute_age = [now](double stamp) noexcept -> double {
    return normalize_feedback_age(now, stamp);
  };
  Feedback out;
  out.physical_teach_generation = physical_teach_generation_.load();
  out.physical_teach_active = physical_teach_active_.load();
  out.physical_teach_pending = physical_teach_pending_.load();
  double stamps[11] = {
    has_joint_pair_[0] ? joint_pair_stamp_[0] : -1.0,
    has_joint_pair_[1] ? joint_pair_stamp_[1] : -1.0,
    has_joint_pair_[2] ? joint_pair_stamp_[2] : -1.0,
    has_grip_ ? grip_stamp_ : -1.0,
    has_status_ ? status_stamp_ : -1.0,
    has_driver_[0] ? driver_stamp_[0] : -1.0,
    has_driver_[1] ? driver_stamp_[1] : -1.0,
    has_driver_[2] ? driver_stamp_[2] : -1.0,
    has_driver_[3] ? driver_stamp_[3] : -1.0,
    has_driver_[4] ? driver_stamp_[4] : -1.0,
    has_driver_[5] ? driver_stamp_[5] : -1.0,
  };
  if (stamps[0] >= 0.0 && stamps[0] != last_joint_rx_stamp_) {
    last_joint_rx_stamp_ = stamps[0];
    can_rx_updates_.fetch_add(1, std::memory_order_relaxed);
  }
  for (int i = 0; i < 11; ++i) {
    out.age[i] = compute_age(stamps[i]);
  }

  if (has_joint_pair_[0] && has_joint_pair_[1] && has_joint_pair_[2] && has_grip_) {
    if (grip_angle_mode_) {
      throw std::invalid_argument("This workspace requires width-mode gripper feedback");
    }
    out.position = std::array<double, 7>{{
      joint_pos_[0], joint_pos_[1], joint_pos_[2],
      joint_pos_[3], joint_pos_[4], joint_pos_[5],
      grip_value_
    }};
  } else if (drag_active &&
             has_leader_pair_[0] && has_leader_pair_[1] && has_leader_pair_[2])
  {
    const double la0 = compute_age(leader_pair_stamp_[0]);
    const double la1 = compute_age(leader_pair_stamp_[1]);
    const double la2 = compute_age(leader_pair_stamp_[2]);
    if (0.0 <= la0 && la0 <= 1.0 && 0.0 <= la1 && la1 <= 1.0 && 0.0 <= la2 && la2 <= 1.0) {
      bool in_bounds = true;
      for (int i = 0; i < 6; ++i) {
        if (std::abs(leader_pos_[i]) > 2.0 * kPi) {
          in_bounds = false;
          break;
        }
      }
      if (in_bounds) {
        const double w = has_grip_ ? grip_value_ : 0.0;
        out.position = std::array<double, 7>{{
          leader_pos_[0], leader_pos_[1], leader_pos_[2],
          leader_pos_[3], leader_pos_[4], leader_pos_[5], w
        }};
        out.age[0] = la0;
        out.age[1] = la1;
        out.age[2] = la2;
        out.age[3] = 0.0;
      }
    }
  }

  for (int i = 0; i < 6; ++i) {
    out.enabled[i] = has_driver_[i] && driver_enabled_[i];
  }
  out.enabled[6] = has_grip_ && grip_enabled_;

  if (has_status_) {
    out.status = status_;
  }

  bool motors_fresh = true;
  for (int i = 0; i < 6; ++i) {
    const double ma = compute_age(has_motor_[i] ? motor_stamp_[i] : -1.0);
    out.motor_age[i] = ma;
    out.motor_stamp[i] = has_motor_[i] ? motor_stamp_[i] : -1.;
    if (ma < 0.0 || ma > 1.0) {
      motors_fresh = false;
      break;
    }
  }
  if (motors_fresh) {
    out.motor_position = motor_position_;
    out.has_velocity_torque = true;
    out.velocity = motor_vel_;
    out.torque = motor_torque_;
  }

  bool pose_fresh = true;
  for (int i = 0; i < 3; ++i) {
    const double pa = compute_age(has_pose_part_[i] ? pose_stamp_[i] : -1.0);
    if (pa < 0.0 || pa > 1.0) {
      pose_fresh = false;
      break;
    }
  }
  if (pose_fresh) {
    out.pose = pose_;
  }

  if (has_grip_ && 0.0 <= out.age[3] && out.age[3] <= 1.0) {
    if (std::isfinite(grip_force_)) {
      out.gripper_force = grip_force_;
    }
    const double g_stamp = grip_stamp_;
    if (grip_history_.empty() || g_stamp > grip_history_.back().first) {
      if (!grip_history_.empty() && g_stamp - grip_history_.back().first > 0.5) {
        grip_history_.clear();
      }
      grip_history_.emplace_back(g_stamp, grip_value_);
      while (grip_history_.size() > 2 && g_stamp - grip_history_.front().first > 0.030) {
        grip_history_.pop_front();
      }
    }
    if (grip_history_.size() >= 4 &&
        std::abs(grip_history_.back().second - grip_history_[grip_history_.size() - 4].second) < 5e-5)
    {
      grip_vel_ = 0.0;
    } else if (grip_history_.size() >= 2) {
      const double dt = grip_history_.back().first - grip_history_.front().first;
      grip_vel_ = (dt >= 1e-4)
        ? ((grip_history_.back().second - grip_history_.front().second) / dt)
        : 0.0;
    } else {
      grip_vel_ = 0.0;
    }
    out.gripper_velocity = grip_vel_;
  }
  return out;
}

void SocketCanArm::require_control() const {
  if (physical_teach_active_.load() ||
      (physical_teach_pending_.load() && (physical_recovery_owner != this ||
        physical_recovery_generation != physical_teach_generation_.load()))) {
    throw std::runtime_error("Physical teaching button owns control; a new post-button command is required");
  }
  if (read_only()) throw std::runtime_error("Read-only CAN observer cannot send commands");
  if (access_ == Access::Prepared && adoption_.load() != Adoption::Committed) {
    throw std::runtime_error("Prepared CAN control has not completed exclusive MIT adoption");
  }
  if (access_ == Access::ControlledStartup && !startup_transferred_.load()) {
    throw std::runtime_error("Controlled startup has not transferred its verified hold");
  }
  if (access_ == Access::ControlledStartup && startup_control_fault_.load()) {
    throw std::runtime_error("Controlled CAN ownership or receive evidence lost; explicit recovery required");
  }
}

detail::MitHoldObservation SocketCanArm::observed_mit() const {
  std::lock_guard<std::mutex> lock(rx_mu_);
  return mit_history_.snapshot(wall_now());
}

void SocketCanArm::stage_mit(const MitTarget & output) {
  // Called with tx_mu_. Production Controller computations reach this same
  // method during warmup; no computed output is transmitted in Prepared state.
  try {
    detail::require_static_mit_output(output);
    detail::require_static_mit_feedback(snapshot());
    const double now = mono_now();
    if (staged_last_ < 0 || now-staged_last_ > .025) {
      staged_start_ = now; staged_steps_ = 0; staged_match_ = -1.;
    }
    staged_last_ = now;
    staged_output_ = output;
    ++staged_steps_;
    bool matches = false;
    {
      std::lock_guard<std::mutex> lock(rx_mu_);
      try { mit_history_.require_match(encode_mit_command(output), wall_now(), false); matches = true; }
      catch (const std::runtime_error &) {}
    }
    if (!matches) staged_match_ = -1.;
    else if (staged_match_ < 0) staged_match_ = now;
  } catch (...) {
    staged_steps_ = 0;
    staged_start_ = staged_last_ = staged_match_ = -1.;
    staged_output_.reset();
    throw;
  }
}

MitStagingStatus SocketCanArm::staging_status_locked() {
  const double now = mono_now();
  MitStagingStatus status;
  status.steps = staged_steps_;
  status.elapsed_s = staged_start_ >= 0 ? now-staged_start_ : 0.;
  status.matching_s = staged_match_ >= 0 ? staged_last_-staged_match_ : 0.;
  status.computed_output = staged_output_;
  status.ready = adoption_.load() == Adoption::Prepared && staged_output_ &&
    staged_steps_ >= 500 && status.elapsed_s >= 3. && status.matching_s >= .5 &&
    staged_last_ >= 0 && now-staged_last_ <= .015;
  if (status.ready) {
    std::lock_guard<std::mutex> lock(rx_mu_);
    try { mit_history_.require_match(encode_mit_command(*staged_output_), wall_now(), false); }
    catch (const std::runtime_error &) { status.ready = false; }
  }
  return status;
}

MitStagingStatus SocketCanArm::staging_status() {
  std::lock_guard<std::mutex> tlock(tx_mu_);
  return staging_status_locked();
}

void SocketCanArm::adopt_static_mit(const MitTarget & computed_output, int stopped_writer_pidfd) {
  std::lock_guard<std::mutex> tlock(tx_mu_);
  if (access_ != Access::Prepared || adoption_.load() != Adoption::Prepared || closed_) {
    throw std::runtime_error("Static MIT adoption requires a fresh prepared-control instance");
  }
  // Failures before the first send leave this instance passive. Once any frame
  // may have been accepted, failure is latched and the supervisor must retire it.
  if (!tx_confirmation_supported_) throw std::runtime_error("MIT adoption requires driver-level CAN TX echo");
  detail::require_static_mit_output(computed_output);
  if (!staging_status_locked().ready ||
      !detail::same_mit_frames(encode_mit_command(computed_output), encode_mit_command(*staged_output_))) {
    throw std::runtime_error("MIT adoption requires a current warmed and continuously matching staged output");
  }
  auto writer = std::make_unique<detail::StoppedWriter>(stopped_writer_pidfd);
  detail::require_static_mit_feedback(snapshot());
  const auto frames = encode_mit_command(computed_output);
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(10);
  {
    std::lock_guard<std::mutex> lock(rx_mu_);
    mit_history_.require_match(frames, wall_now(), true);
    if (!tx_confirmation_.complete()) throw std::runtime_error("Prior CAN transmission is unresolved");
    adoption_confirmation_.emplace(true);
    adoption_started_wall_ = wall_now();
    old_writer_ = std::move(writer);
    adoption_.store(Adoption::Holding);
    mit_output_ = frames;
  }
  try {
    send_adopted_hold(frames);
    std::unique_lock<std::mutex> lock(rx_mu_);
    if (!rx_cv_.wait_until(lock, deadline, [this] {
        return adoption_.load() == Adoption::Failed || adoption_confirmation_->complete() ||
               adoption_confirmation_->failed() || stop_rx_.load();
      }) || std::chrono::steady_clock::now() >= deadline ||
        adoption_.load() != Adoption::Holding || !adoption_confirmation_->complete() || stop_rx_.load()) {
      throw std::runtime_error("Initial MIT hold transmission was not confirmed within its deadline");
    }
    cached_move_mode_ = 6;
    cached_mit_mode_ = 0xAD;
    current_mode_ = "mit";
    powered_.store(true);
  } catch (...) {
    adoption_.store(Adoption::Failed);
    throw;
  }
}

void SocketCanArm::send_adopted_hold(const std::array<RawCanFrame, 6> & frames) {
  // Caller owns tx_mu_. This private path permits ONLY the verified six-frame
  // hold while ordinary power/mode/motion/gripper methods remain unavailable.
  try {
    if (!old_writer_ || (!old_writer_->exited() && !old_writer_->stopped())) {
      throw std::runtime_error("Original writer is no longer quiescent");
    }
    detail::require_static_mit_feedback(snapshot());
    std::lock_guard<std::mutex> lock(rx_mu_);
    if (physical_teach_pending_.load()) throw std::runtime_error("Physical teaching button interrupted adoption");
    if (adoption_.load() != Adoption::Holding || !mit_output_ ||
        !detail::same_mit_frames(frames, *mit_output_) || !adoption_confirmation_ ||
        adoption_confirmation_->failed() || sock_ < 0) {
      throw std::runtime_error("MIT adoption hold changed or became unavailable");
    }
    (void)detail::send_can_batch(sock_, frames.data(), frames.size(), true,
      [this](const RawCanFrame * queued, size_t count) {
        tx_frames_.fetch_add(count);
        adoption_confirmation_->accepted(queued, count);
      });
  } catch (...) {
    adoption_.store(Adoption::Failed);
    throw;
  }
}

void SocketCanArm::arm_mit_commit_on_exit() {
  std::lock_guard<std::mutex> tlock(tx_mu_);
  if (closed_ || access_ != Access::Prepared || adoption_.load() != Adoption::Holding ||
      !old_writer_ || !old_writer_->stopped()) {
    throw std::runtime_error("Arming commit requires confirmed hold and a stopped original writer");
  }
  detail::require_static_mit_feedback(snapshot());
  std::unique_lock<std::mutex> lock(rx_mu_);
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(10);
  if (!adoption_confirmation_ ||
      !rx_cv_.wait_until(lock, deadline, [this] {
        return adoption_.load() != Adoption::Holding || adoption_confirmation_->complete() ||
               adoption_confirmation_->failed() || stop_rx_.load();
      }) || adoption_.load() != Adoption::Holding || !adoption_confirmation_->complete() || stop_rx_.load()) {
    throw std::runtime_error("Arming commit requires every adopted hold transmission to be confirmed");
  }
  mit_commit_armed_ = true;
}

bool SocketCanArm::complete_armed_mit_commit() {
  {
    std::lock_guard<std::mutex> tlock(tx_mu_);
    if (!mit_commit_armed_) return false;
    if (adoption_.load() == Adoption::Committed) return true;
    if (!old_writer_ || !old_writer_->exited()) return false;
  }
  commit_mit_adoption();  // Revalidates phase, feedback and all acknowledgements.
  return true;
}

void SocketCanArm::commit_mit_adoption() {
  std::lock_guard<std::mutex> tlock(tx_mu_);
  if (closed_ || access_ != Access::Prepared || adoption_.load() != Adoption::Holding ||
      !old_writer_ || !old_writer_->exited()) {
    throw std::runtime_error("Commit requires confirmed hold and an exited original writer");
  }
  detail::require_static_mit_feedback(snapshot());
  std::lock_guard<std::mutex> lock(rx_mu_);
  if (adoption_.load() != Adoption::Holding || !adoption_confirmation_ ||
      !adoption_confirmation_->complete()) {
    throw std::runtime_error("Commit requires every adopted hold transmission to be confirmed");
  }
  adoption_confirmation_.reset();
  adoption_.store(Adoption::Committed);
}

void SocketCanArm::send_frame(const RawCanFrame & frame) {
  require_control();
  if (sock_ < 0) {
    throw std::runtime_error("CAN bus is not connected");
  }
  if (frame.can_id == 0x151) {
    std::lock_guard<std::mutex> lock(mode_tx_mu_);
    const double now = mono_now();
    if (last_0x151_tx_mono_ >= 0.0 &&
        frame.dlc == last_0x151_.dlc &&
        frame.data == last_0x151_.data &&
        (now - last_0x151_tx_mono_) < 0.10)
    {
      return;
    }
    last_0x151_ = frame;
    last_0x151_tx_mono_ = now;
  }
  struct can_frame cf{};
  cf.can_id = frame.can_id & CAN_SFF_MASK;
  cf.can_dlc = frame.dlc;
  std::memcpy(cf.data, frame.data.data(), frame.dlc);
  std::unique_lock<std::mutex> confirmation_lock(rx_mu_, std::defer_lock);
  confirmation_lock.lock();
  require_control();
  const ssize_t sent = ::send(sock_, &cf, sizeof(cf), MSG_DONTWAIT);
  if (sent < 0) {
    const int err = errno;
    if (err == ENOBUFS || err == EAGAIN || err == EWOULDBLOCK || err == ENETDOWN) {
      return;
    }
    throw std::runtime_error(
      "Failed to send CAN frame on '" + channel_ + "': " + std::string(std::strerror(err)));
  }
  if (sent == sizeof(cf)) {
    tx_frames_.fetch_add(1, std::memory_order_relaxed);
    if (tx_confirmation_supported_) tx_confirmation_.accepted(&frame, 1);
  }
}

void SocketCanArm::send_frames_batch(const RawCanFrame * frames, size_t count, bool require_all) {
  require_control();
  if (sock_ < 0) {
    throw std::runtime_error("CAN bus is not connected");
  }
  if (count == 0 || count > 8) {
    if (require_all) {
      throw std::invalid_argument("Strict CAN batch requires 1..8 frames");
    }
    for (size_t i = 0; i < count; ++i) {
      send_frame(frames[i]);
    }
    return;
  }
  if (tx_confirmation_supported_) {
    std::lock_guard<std::mutex> lock(rx_mu_);
    require_control();
    (void)detail::send_can_batch(sock_, frames, count, require_all,
      [this](const RawCanFrame * queued, size_t n) {
        tx_frames_.fetch_add(n, std::memory_order_relaxed);
        tx_confirmation_.accepted(queued, n);
      }, !cpv_joint_stream_);
  } else {
    std::lock_guard<std::mutex> lock(rx_mu_);
    require_control();
    (void)detail::send_can_batch(sock_, frames, count, require_all,
      [this](const RawCanFrame *, size_t n) { tx_frames_.fetch_add(n, std::memory_order_relaxed); },
      !cpv_joint_stream_);
  }
}

bool detail::send_can_batch(int socket, const RawCanFrame * frames, size_t count, bool require_all,
                           const QueuedFrames & queued, bool finish_short_batch) {
  if (count == 0 || count > 8 || frames == nullptr) {
    throw std::invalid_argument("CAN batch requires 1..8 frames");
  }
  struct can_frame cfs[8]{};
  struct iovec iovs[8]{};
  struct mmsghdr msgs[8]{};
  for (size_t i = 0; i < count; ++i) {
    if (frames[i].dlc > CAN_MAX_DLEN) {
      throw std::invalid_argument("Invalid classic CAN frame length");
    }
    cfs[i].can_id = frames[i].can_id & CAN_SFF_MASK;
    cfs[i].can_dlc = frames[i].dlc;
    std::memcpy(cfs[i].data, frames[i].data.data(), frames[i].dlc);
    iovs[i].iov_base = &cfs[i];
    iovs[i].iov_len = sizeof(struct can_frame);
    msgs[i].msg_hdr.msg_iov = &iovs[i];
    msgs[i].msg_hdr.msg_iovlen = 1;
  }
  size_t sent_count = 0;
  while (sent_count < count) {
    const int sent = ::sendmmsg(
      socket, msgs + sent_count, static_cast<unsigned int>(count - sent_count), MSG_DONTWAIT);
    if (sent < 0) {
      const int err = errno;
      if (!require_all && (err == ENOBUFS || err == EAGAIN || err == EWOULDBLOCK || err == ENETDOWN)) {
        return false;
      }
      throw std::runtime_error(
        "CAN batch accepted " + std::to_string(sent_count) + "/" + std::to_string(count) +
        " frames: " + std::string(std::strerror(err)));
    }
    if (sent == 0) {
      if (require_all) throw std::runtime_error("CAN batch made no progress; target delivery unconfirmed");
      return false;
    }
    if (queued) queued(frames + sent_count, static_cast<size_t>(sent));
    sent_count += static_cast<size_t>(sent);
    if (!finish_short_batch && sent_count < count) {
      if (require_all) {
        throw std::runtime_error("CAN batch partially accepted; unsent suffix is not retried");
      }
      return false;
    }
  }
  return true;
}

TxConfirmationStatus SocketCanArm::tx_confirmation_status() const {
  std::lock_guard<std::mutex> lock(rx_mu_);
  return {tx_confirmation_supported_, tx_confirmation_.failed() ||
            (adoption_confirmation_ && adoption_confirmation_->failed()) || adoption_.load() == Adoption::Failed,
          tx_confirmation_.pending() + (adoption_confirmation_ ? adoption_confirmation_->pending() : 0),
          tx_confirmation_.confirmed() + (adoption_confirmation_ ? adoption_confirmation_->confirmed() : 0)};
}

void SocketCanArm::wait_for_tx_confirmation(std::chrono::steady_clock::time_point deadline) {
  if (!tx_confirmation_supported_) {
    throw std::runtime_error("Driver-level CAN TX echo is required for joint-stream handoff");
  }
  std::unique_lock<std::mutex> lock(rx_mu_);
  if (std::chrono::steady_clock::now() >= deadline ||
      !rx_cv_.wait_until(lock, deadline, [this] {
      return tx_confirmation_.complete() || tx_confirmation_.failed() || stop_rx_.load();
    }) || std::chrono::steady_clock::now() >= deadline || stop_rx_.load() ||
      !tx_confirmation_.complete()) {
    throw std::runtime_error("CAN transmission confirmation incomplete; no further handoff frames sent");
  }
}

void SocketCanArm::disable_gripper() {
  uint8_t status_code = 0;
  {
    std::lock_guard<std::mutex> rlock(rx_mu_);
    if (has_grip_ && grip_angle_mode_) {
      status_code = 4;
    }
  }
  std::lock_guard<std::mutex> glock(grip_mu_);
  grip_interp_active_ = false;
  grip_cmd_pos_.reset();
  send_frame(encode_gripper_ctrl(0, 0, status_code, 0));
}

void SocketCanArm::calibrate_effector() {
  require_control();
  {
    std::lock_guard<std::mutex> lock(rx_mu_);
    has_resp_476_ = false;
    resp_476_index_ = 0;
    resp_476_zero_ok_ = 0;
  }
  send_frame(encode_gripper_ctrl(0, 0, 0, 0xAE));
  const double deadline = mono_now() + 1.0;
  std::unique_lock<std::mutex> lock(rx_mu_);
  while (mono_now() < deadline) {
    if (has_resp_476_ && resp_476_index_ == 0x75) {
      if (resp_476_zero_ok_ == 1) {
        has_resp_476_ = false;
        return;
      }
      break;
    }
    rx_cv_.wait_for(lock, std::chrono::milliseconds(5));
  }
  throw std::runtime_error(
    "Device did not acknowledge effector zero calibration; "
    "result unknown, inspect feedback before any further operation");
}

void SocketCanArm::write_power_once(bool enabled) {
  RawCanFrame batch[6];
  for (int i = 0; i < 6; ++i) {
    batch[i] = encode_motor_enable(static_cast<uint8_t>(i + 1), enabled);
  }
  send_frames_batch(batch, 6);
  disable_gripper();
}

void SocketCanArm::power(bool enabled, double /*width*/) {
  require_control();
  leave_drag();
  write_power_once(enabled);
  const double deadline = mono_now() + 1.5;
  double next_retry = mono_now() + 0.12;
  while (true) {
    const Feedback s = snapshot();
    bool done = false;
    if (enabled) {
      done = s.enabled[0] && s.enabled[1] && s.enabled[2] &&
             s.enabled[3] && s.enabled[4] && s.enabled[5];
    } else {
      done = !(s.enabled[0] || s.enabled[1] || s.enabled[2] ||
               s.enabled[3] || s.enabled[4] || s.enabled[5] || s.enabled[6]);
    }
    if (done) {
      break;
    }
    const double now = mono_now();
    if (now >= deadline) {
      break;
    }
    if (now >= next_retry) {
      write_power_once(enabled);
      next_retry = now + 0.12;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  powered_.store(enabled, std::memory_order_relaxed);
  if (!enabled) {
    std::lock_guard<std::mutex> tlock(tx_mu_);
    current_mode_ = "standby";
    in_drag_mode_.store(false, std::memory_order_relaxed);
    mit_output_.reset();
  }
}

void SocketCanArm::enter_drag() {
  require_control();
  mode("drag");
  powered_.store(false, std::memory_order_relaxed);
  std::lock_guard<std::mutex> tlock(tx_mu_);
  mit_output_.reset();
}

void SocketCanArm::leave_drag() {
  require_control();
  {
    std::lock_guard<std::mutex> tlock(tx_mu_);
    if (current_mode_ != "drag") {
      return;
    }
    send_frame(encode_leader_follower_config(0xFC));
    current_mode_ = "standby";
    in_drag_mode_.store(false, std::memory_order_relaxed);
  }
  const double deadline = mono_now() + 1.0;
  while (!fresh(snapshot().age)) {
    if (mono_now() >= deadline) {
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
}

void SocketCanArm::set_motion_mode_code(const std::string & motion_mode) {
  if (motion_mode == "p") {
    cached_move_mode_ = 0;
    cached_mit_mode_ = 0x00;
  } else if (motion_mode == "j") {
    cached_move_mode_ = 1;
    cached_mit_mode_ = 0x00;
  } else if (motion_mode == "l") {
    cached_move_mode_ = 2;
    cached_mit_mode_ = 0x00;
  } else if (motion_mode == "mit") {
    cached_move_mode_ = 6;
    cached_mit_mode_ = 0xAD;
  } else {
    throw std::invalid_argument("Unsupported motion mode: " + motion_mode);
  }
  send_frame(encode_mode_ctrl(1, cached_move_mode_, cached_speed_percent_, cached_mit_mode_));
}

void SocketCanArm::write_mode_impl(const std::string & name) {
  if (name == "drag") {
    send_frame(encode_param_enquiry_and_config(0, 0, 0, 0xAE, 0x02));
    disable_gripper();
    for (int retry = 0; retry < 3; ++retry) {
      send_frame(encode_leader_follower_config(0xFA, 0, 0, 0x10));
      send_frame(encode_leader_move_to_home(0));
      const double wait_until = mono_now() + 0.04;
      bool exited_can_ctrl = false;
      while (mono_now() < wait_until) {
        const Feedback s = snapshot();
        if (!s.status.has_value() || s.age[4] > 0.025 || s.status->ctrl_mode == 2) {
          exited_can_ctrl = true;
          break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
      }
      if (exited_can_ctrl) {
        break;
      }
    }
    disable_gripper();
    return;
  }
  leave_drag();
  std::unique_lock<std::mutex> tlock(tx_mu_);
  if (name == "hold") {
    send_frame(encode_motion_ctrl(0, 0, 2));
  } else if (name == "standby") {
    send_frame(encode_mode_ctrl(0, 0, 50, 0));
  } else {
    std::string code;
    if (name == "joint") code = "j";
    else if (name == "point") code = "p";
    else if (name == "linear") code = "l";
    else if (name == "mit") code = "mit";
    else throw std::invalid_argument("Unknown mode: " + name);
    set_motion_mode_code(code);
    if (current_mode_ == "mit" && name != "mit") {
      tlock.unlock();
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
      tlock.lock();
      {
        std::lock_guard<std::mutex> mlock(mode_tx_mu_);
        last_0x151_tx_mono_ = -1.0;
      }
      set_motion_mode_code(code);
    }
  }
}

void SocketCanArm::mode(const std::string & name) {
  require_control();
  write_mode_impl(name);
  std::lock_guard<std::mutex> tlock(tx_mu_);
  current_mode_ = name;
  in_drag_mode_.store(name == "drag", std::memory_order_relaxed);
}

void SocketCanArm::joints(const Vec6 & position, uint8_t speed_percent) {
  require_control();
  if (speed_percent > 100) {
    throw std::invalid_argument("Percent should be between 0 and 100");
  }
  std::lock_guard<std::mutex> tlock(tx_mu_);
  const bool direct = current_mode_ == "joint_stream" && direct_joint_stream_;
  if (current_mode_ == "joint_stream") {
    if (cpv_joint_stream_) {
      if (speed_percent != 1)
        throw std::invalid_argument("CPV position does not use a firmware speed percentage; require placeholder 1");
      const auto target = encode_cpv_position(position);
      send_frames_batch(target.data(), target.size(), true);
      return;
    }
    if (speed_percent < 1 || speed_percent > (direct ? 5 : 20))
      throw std::invalid_argument("Joint stream speed requires 1..20 for planned J, 1..5 for direct JS");
    // Entry already selected and confirmed J/JS. Repeating speed-only 0xff
    // selectors can be echoed as mode feedback between the two selectors and
    // legitimately trip the controller's ownership check. Stream targets only;
    // when the speed changes, send one explicit J/JS selector carrying it.
    const auto target = encode_joint_ctrl(position);
    if (speed_percent != cached_speed_percent_) {
      const std::array<RawCanFrame, 4> frames{{
        encode_mode_ctrl(1, 1, speed_percent, direct ? 0xAD : 0),
        target[0], target[1], target[2]}};
      send_frames_batch(frames.data(), frames.size(), true);
    } else {
      send_frames_batch(target.data(), target.size(), true);
    }
    // Cache only completely accepted transactions; partial batches still throw
    // and latch in Controller, with no suffix retry or implicit mode recovery.
    cached_speed_percent_ = speed_percent;
    return;
  }
  const auto frames = encode_joint_move_batch(position, speed_percent, cached_mit_mode_, direct);
  cached_speed_percent_ = speed_percent;
  cached_move_mode_ = 1;
  cached_mit_mode_ = direct ? 0xAD : 0x00;
  send_frames_batch(frames.data(), frames.size(), current_mode_ == "joint_stream");
}

void SocketCanArm::enter_joint_hold(const Vec6 & position, uint8_t speed_percent) {
  require_control();
  if (speed_percent < 1 || speed_percent > 5) {
    throw std::invalid_argument("Joint stream entry speed must be in 1..5");
  }
  // Keep the entire preload/mode/target transaction under the same CAN writer.
  // Firmware acknowledgement is checked by Controller, not inferred from TX.
  std::lock_guard<std::mutex> tlock(tx_mu_);
  if (cpv_joint_stream_) {
    if (speed_percent != 1) throw std::invalid_argument("CPV entry requires speed placeholder 1");
    const auto target = encode_cpv_position(position);
    const auto selector = encode_mode_ctrl(1, 5, 1, 0);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(100);
    // Four drained stages, never a 19-frame queue burst. Preload the measured
    // seed, select CPV, then repeat twice as required by the V189 SDK's first
    // position transaction. TX echo is not firmware mode/position confirmation.
    wait_for_tx_confirmation(deadline);
    send_frames_batch(target.data(), target.size(), true);
    wait_for_tx_confirmation(deadline);
    send_frames_batch(&selector, 1, true);
    wait_for_tx_confirmation(deadline);
    for (int repeat = 0; repeat < 2; ++repeat) {
      send_frames_batch(target.data(), target.size(), true);
      wait_for_tx_confirmation(deadline);
    }
    cached_speed_percent_ = 1; cached_move_mode_ = 5; cached_mit_mode_ = 0;
    current_mode_ = "joint_stream";
    return;
  }
  const auto frames = encode_joint_hold_entry_batch(position, speed_percent, cached_mit_mode_, direct_joint_stream_);
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(100);
  // Drain earlier tracked TX before starting a new transaction. Every stage
  // requires driver-level own-socket echoes; no mode is queued behind merely
  // accepted target frames. Firmware target-cache adoption still needs testing.
  wait_for_tx_confirmation(deadline);
  send_frames_batch(frames.data(), 3, true);
  wait_for_tx_confirmation(deadline);
  // Select mode and speed together; never expose a speed-only 0xff sentinel.
  send_frames_batch(frames.data() + 3, 1, true);
  wait_for_tx_confirmation(deadline);
  send_frames_batch(frames.data() + 4, frames.size() - 4, true);
  wait_for_tx_confirmation(deadline);
  cached_speed_percent_ = speed_percent;
  cached_move_mode_ = 1;
  cached_mit_mode_ = direct_joint_stream_ ? 0xAD : 0;
  current_mode_ = "joint_stream";
}

void SocketCanArm::cartesian(
  const Vec6 & pose, uint8_t speed_percent, const std::string & move_mode)
{
  require_control();
  if (speed_percent > 100) {
    throw std::invalid_argument("Percent should be between 0 and 100");
  }
  const bool linear = (move_mode != "point");
  std::lock_guard<std::mutex> tlock(tx_mu_);
  const auto frames = encode_cartesian_move_batch(
    pose, speed_percent, linear, cached_mit_mode_);
  cached_speed_percent_ = speed_percent;
  cached_move_mode_ = linear ? 2 : 0;
  cached_mit_mode_ = 0x00;
  send_frames_batch(frames.data(), frames.size());
}

void SocketCanArm::mit(const MitTarget & command) {
  std::lock_guard<std::mutex> tlock(tx_mu_);
  if (access_ == Access::Prepared && adoption_.load() == Adoption::Prepared && !closed_) {
    stage_mit(command);
    return;
  }
  if (access_ != Access::Prepared || adoption_.load() != Adoption::Holding) require_control();
  const auto frames = encode_mit_command(command);
  if (access_ == Access::Prepared && adoption_.load() == Adoption::Holding) {
    send_adopted_hold(frames);
    return;
  }
  require_control();
  send_frames_batch(frames.data(), frames.size());
  mit_output_ = frames;
}

void SocketCanArm::retain_mit() {
  std::lock_guard<std::mutex> tlock(tx_mu_);
  if (!mit_output_.has_value()) {
    throw std::runtime_error("No transmitted MIT output available to retain");
  }
  if (access_ == Access::Prepared && adoption_.load() == Adoption::Holding) {
    send_adopted_hold(*mit_output_);
    return;
  }
  require_control();
  send_frames_batch(mit_output_->data(), mit_output_->size());
}

void SocketCanArm::finish_mit_hold(const MitTarget & command) {
  std::lock_guard<std::mutex> tlock(tx_mu_);
  require_control();
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(100);
  if (tx_confirmation_supported_) wait_for_tx_confirmation(deadline);
  const auto frames = encode_mit_command(command);
  send_frames_batch(frames.data(), frames.size(), true);
  if (tx_confirmation_supported_) wait_for_tx_confirmation(deadline);
  mit_output_ = frames;
}

void SocketCanArm::grip_interp_loop() {
  while (true) {
    std::unique_lock<std::mutex> lock(grip_mu_);
    while (!grip_stop_ && !grip_interp_active_) {
      grip_cv_.wait(lock);
    }
    if (grip_stop_) {
      return;
    }
    double now = mono_now();
    while (!grip_stop_ && grip_interp_active_) {
      const double wait_sec = 0.005 - (now - grip_last_tx_time_);
      if (wait_sec <= 0.0005) {
        break;
      }
      grip_cv_.wait_for(lock, std::chrono::duration<double>(wait_sec));
      now = mono_now();
    }
    if (grip_stop_ || !grip_interp_active_) {
      continue;
    }
    const double alpha = std::min(1.0, (std::max(0.0, now - grip_interp_t0_) + 0.005) / 0.020);
    const double w_sub = grip_start_pos_ + alpha * (grip_target_pos_ - grip_start_pos_);
    grip_cmd_pos_ = w_sub;
    grip_last_tx_time_ = now;
    if (alpha >= 1.0) {
      grip_interp_active_ = false;
    }
    const int32_t value_um = static_cast<int32_t>(std::lrint(w_sub * 1e6));
    const uint16_t force_mn = static_cast<uint16_t>(
      std::clamp<long>(std::lrint(grip_target_effort_ * 1e3), 0, 65535));
    try {
      send_frame(encode_gripper_ctrl(value_um, force_mn, 1, 0));
    } catch (...) {
    }
  }
}

void SocketCanArm::grip(double width, double effort, bool interpolate) {
  require_control();
  if (effort <= 0.0) {
    disable_gripper();
    return;
  }
  double hist_last = width;
  bool has_hist = false;
  {
    std::lock_guard<std::mutex> rlock(rx_mu_);
    if (!grip_history_.empty()) {
      hist_last = grip_history_.back().second;
      has_hist = true;
    }
  }
  std::lock_guard<std::mutex> lock(grip_mu_);
  const auto send_grip = [this](double w, double eff) {
    const int32_t value_um = static_cast<int32_t>(std::lrint(w * 1e6));
    const uint16_t force_mn = static_cast<uint16_t>(
      std::clamp<long>(std::lrint(eff * 1e3), 0, 65535));
    send_frame(encode_gripper_ctrl(value_um, force_mn, 1, 0));
  };
  if (!interpolate) {
    grip_interp_active_ = false;
    grip_cmd_pos_.reset();
    send_grip(width, effort);
    return;
  }
  const double now = mono_now();
  const double dt = now - grip_last_cmd_time_;
  grip_last_cmd_time_ = now;
  const double start_w = (!grip_cmd_pos_.has_value() || dt > 0.080)
    ? (has_hist ? hist_last : width)
    : *grip_cmd_pos_;
  grip_target_pos_ = width;
  grip_target_effort_ = effort;
  if (std::abs(width - start_w) <= 0.0002 || (0.0 < dt && dt <= 0.007)) {
    grip_cmd_pos_ = width;
    grip_interp_active_ = false;
    grip_last_tx_time_ = now;
    send_grip(width, effort);
  } else {
    grip_start_pos_ = start_w;
    grip_interp_t0_ = now;
    grip_interp_active_ = true;
    if (now - grip_last_tx_time_ >= 0.004) {
      const double w_step = start_w + 0.25 * (width - start_w);
      grip_cmd_pos_ = w_step;
      grip_last_tx_time_ = now;
      send_grip(w_step, effort);
    }
    grip_cv_.notify_one();
  }
}

void SocketCanArm::recover_physical_teach(uint64_t generation, const std::function<void()> & recovery) {
  if (read_only() || (access_ == Access::Prepared && adoption_.load() != Adoption::Committed) ||
      (access_ == Access::ControlledStartup && (!startup_transferred_.load() || startup_control_fault_.load()))) {
    throw std::runtime_error("Physical teaching recovery cannot clear an unrelated ownership fault");
  }
  {
    std::lock_guard<std::mutex> lock(rx_mu_);
    if (!physical_teach_pending_.load() || physical_teach_active_.load() ||
        generation != physical_teach_generation_.load() || !has_status_ ||
        normalize_feedback_age(wall_now(), status_stamp_) > .025 ||
        (status_.teach_status != 0 && status_.teach_status != 2 && status_.teach_status != 6)) {
      throw std::runtime_error("Physical teaching has not ended with fresh matching feedback");
    }
  }
  // Stop interpolation before allowing this thread alone to establish the new hold.
  { std::lock_guard<std::mutex> lock(grip_mu_); grip_interp_active_ = false; grip_cmd_pos_.reset(); }
  { std::lock_guard<std::mutex> lock(tx_mu_); mit_output_.reset(); }
  physical_recovery_owner = this;
  physical_recovery_generation = generation;
  try {
    recovery();
    std::lock_guard<std::mutex> lock(rx_mu_);
    if (physical_teach_active_.load() || generation != physical_teach_generation_.load()) {
      throw std::runtime_error("Physical button interrupted control recovery");
    }
    physical_teach_pending_.store(false);
    physical_recovery_owner = nullptr;
  } catch (...) {
    physical_recovery_owner = nullptr;
    throw;
  }
}

void SocketCanArm::close() {
  if (closed_) {
    return;
  }
  closed_ = true;
  if (access_ == Access::ControlledStartup && startup_transferred_.load()) startup_control_fault_.store(true);
  // Closing a transport must not alter motor power or firmware mode. The
  // controller has already latched its terminal hold before releasing CAN.
  disconnect_internal();
}

void SocketCanArm::disconnect_internal() noexcept {
  {
    std::lock_guard<std::mutex> lock(startup_mu_);
    startup_stop_ = true;
    if (access_ == Access::ControlledStartup &&
        startup_.phase() != detail::ControlledStartup::Phase::Inactive) {
      startup_.abort("Native startup transport closed; no continuing hold is claimed");
    }
  }
  startup_cv_.notify_all();
  if (startup_thread_.joinable()) startup_thread_.join();
  {
    std::lock_guard<std::mutex> glock(grip_mu_);
    grip_stop_ = true;
    grip_interp_active_ = false;
  }
  grip_cv_.notify_all();
  if (grip_thread_.joinable()) {
    grip_thread_.join();
  }

  stop_rx_.store(true, std::memory_order_relaxed);
  if (rx_thread_.joinable()) {
    rx_thread_.join();
  }
  if (sock_ >= 0) {
    ::close(sock_);
    sock_ = -1;
  }
  if (writer_reservation_ >= 0) {
    ::close(writer_reservation_);
    writer_reservation_ = -1;
  }
}

}  // namespace piper_x_driver
