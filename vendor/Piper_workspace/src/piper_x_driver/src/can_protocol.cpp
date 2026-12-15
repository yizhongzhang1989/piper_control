#include "piper_x_driver/can_protocol.hpp"
#include "piper_x_driver/controller.hpp"

#include <stdexcept>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <sstream>

namespace piper_x_driver {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kRad2Deg = 180.0 / kPi;

void put_be16(uint8_t * dst, uint16_t v) noexcept {
  dst[0] = static_cast<uint8_t>((v >> 8) & 0xFF);
  dst[1] = static_cast<uint8_t>(v & 0xFF);
}

void put_be32(uint8_t * dst, int32_t v) noexcept {
  const uint32_t u = static_cast<uint32_t>(v);
  dst[0] = static_cast<uint8_t>((u >> 24) & 0xFF);
  dst[1] = static_cast<uint8_t>((u >> 16) & 0xFF);
  dst[2] = static_cast<uint8_t>((u >> 8) & 0xFF);
  dst[3] = static_cast<uint8_t>(u & 0xFF);
}

long round_ties_to_even(double x) noexcept {
  return std::lrint(x);
}

}  // namespace

bool fresh_ages(const double * ages, size_t count, double timeout) noexcept {
  for (size_t i = 0; i < count; ++i) {
    if (!std::isfinite(ages[i]) || ages[i] < 0.0 || ages[i] > timeout) {
      return false;
    }
  }
  return true;
}

std::string feedback_problem(const std::array<double, 11> & ages, double timeout) {
  std::ostringstream oss;
  bool first = true;
  for (size_t i = 0; i < 11; ++i) {
    const double age = ages[i];
    if (age == -1.0) {
      if (!first) oss << "; ";
      first = false;
      oss << FEEDBACK_FIELDS[i] << "=missing";
    } else if (!std::isfinite(age) || age < 0.0 || age > timeout) {
      if (!first) oss << "; ";
      first = false;
      char buf[128];
      std::snprintf(
        buf, sizeof(buf), "%s age=%.3f ms (required 0..%g ms)",
        FEEDBACK_FIELDS[i], age * 1000.0, timeout * 1000.0);
      oss << buf;
    }
  }
  return oss.str();
}

uint32_t float_to_uint(double x, double x_min, double x_max, int bits) noexcept {
  const double clamped = std::clamp(x, x_min, x_max);
  const double span = x_max - x_min;
  const double scaled = (clamped - x_min) * static_cast<double>((1u << bits) - 1u) / span;
  const int64_t val = static_cast<int64_t>(scaled);
  const int64_t hi = static_cast<int64_t>((1u << bits) - 1u);
  return static_cast<uint32_t>(std::clamp<int64_t>(val, 0, hi));
}

RawCanFrame encode_mit_joint_wire(
  int joint_index,
  double p_des,
  double v_des,
  double kp_wire,
  double kd_wire,
  double t_ff_joint) noexcept
{
  const int idx = std::clamp(joint_index - 1, 0, 5);
  const double c = JOINT_TORQUE_C[idx];
  const double t_limit = 16.0 * c;
  const double p_clamped = std::clamp(p_des, -12.5, 12.5);
  const double v_clamped = std::clamp(v_des, -45.0, 45.0);
  const double kp_clamped = std::clamp(kp_wire, 0.0, 500.0);
  const double kd_clamped = std::clamp(kd_wire, -5.0, 5.0);
  const double t_scaled = std::clamp(t_ff_joint, -t_limit, t_limit) / c;

  const uint32_t pu = float_to_uint(p_clamped, -12.5, 12.5, 16);
  const uint32_t vu = float_to_uint(v_clamped, -45.0, 45.0, 12);
  const uint32_t kpu = float_to_uint(kp_clamped, 0.0, 500.0, 12);
  const uint32_t kdu = float_to_uint(kd_clamped, -5.0, 5.0, 12);
  const uint32_t tu = float_to_uint(t_scaled, -16.0, 16.0, 12);

  RawCanFrame f;
  f.can_id = static_cast<uint32_t>(0x15A + idx);
  f.dlc = 8;
  f.data[0] = static_cast<uint8_t>((pu >> 8) & 0xFF);
  f.data[1] = static_cast<uint8_t>(pu & 0xFF);
  f.data[2] = static_cast<uint8_t>((vu >> 4) & 0xFF);
  f.data[3] = static_cast<uint8_t>(((vu & 0xF) << 4) | ((kpu >> 8) & 0xF));
  f.data[4] = static_cast<uint8_t>(kpu & 0xFF);
  f.data[5] = static_cast<uint8_t>((kdu >> 4) & 0xFF);
  f.data[6] = static_cast<uint8_t>(((kdu & 0xF) << 4) | ((tu >> 8) & 0xF));
  f.data[7] = static_cast<uint8_t>(tu & 0xFF);
  return f;
}

std::array<RawCanFrame, 6> encode_mit_command(const MitTarget & command) {
  if (command.position_quantization_compensation_mask > 0x3f)
    throw std::invalid_argument("Position quantization compensation mask exceeds six axes");
  std::array<RawCanFrame, 6> frames{};
  for (int i = 0; i < 6; ++i) {
    const double scale = MIT_GAIN_SCALE[i];
    const double kp = command.kp[i];
    const double kd = command.kd[i];
    double position = command.position[i];
    const double offset = command.gravity_offset[i];
    const double base_pos = position - offset;
    double torque = command.torque[i];
    if (command.native_gains) {
      const int k = command.kp_codes[i], d = command.kd_codes[i];
      if (!command.precision_encoding || !command.direct_analytic_velocity || offset != 0. ||
          k < 1 || k >= 4095 || d <= 2048 || d >= 4095 ||
          !std::isfinite(kp) || !std::isfinite(kd) || !std::isfinite(position) ||
          std::abs(position) > 12.5 || std::abs(kp-k*MIT_KP_LSB[i]) > 1e-9 ||
          std::abs(kd-(d*10./4095.-5.)*scale) > 1e-9)
        throw std::invalid_argument("Native MIT fields disagree with applied gains");
    }
    const long raw_uint = command.native_gains ? command.kp_codes[i] : (kp > 0.0) ? round_ties_to_even(kp / MIT_KP_LSB[i]) : 0;
    double kp_wire = 0.0;
    if (raw_uint <= 0 || kd < MIT_KD_LSB[i]) {
      kp_wire = (raw_uint <= 0)
        ? 0.0
        : ((std::min<long>(MIT_KP_STEPS, raw_uint) + 0.25) * MIT_KP_MAX / MIT_KP_STEPS);
      position = std::clamp(base_pos, -12.5, 12.5);
      torque += offset * kp;
    } else {
      const long kp_uint = std::min<long>(MIT_KP_STEPS, raw_uint);
      kp_wire = (kp_uint + 0.25) * MIT_KP_MAX / MIT_KP_STEPS;
      const double kp_realized = scale * (kp_uint * MIT_KP_MAX / MIT_KP_STEPS);
      if (offset != 0.0) {
        const double lo = std::max(-MAX_GRAVITY_OFFSET, -12.5 - base_pos);
        const double hi = std::min(MAX_GRAVITY_OFFSET, -base_pos + 12.5);
        const double wire_offset = std::clamp(offset * (kp / kp_realized), lo, hi);
        position = base_pos + wire_offset;
        torque += offset * kp - wire_offset * kp_realized;
      } else {
        position = std::clamp(position, -12.5, 12.5);
      }
    }
    // A quarter-code interior value prevents the floor encoder from drifting
    // down one code when the decoded damping lies on a floating point edge.
    const double kd_wire = command.native_gains ? (command.kd_codes[i]+.25)*10./4095.-5. :
      std::clamp(kd / scale, 0.0, 5.0);
    const double compensation = (command.position_quantization_compensation_mask & (1u << i))
      ? command.position_quantization_compensation_scale : 0.;
    if (std::isfinite(compensation) && compensation > 0.0 && compensation <= 1.0) {
      // Compensate only encoding loss inside the existing position range. Never
      // turn a clamped, out-of-range position request into extra torque.
      const double bounded_position = std::clamp(position, -12.5, 12.5);
      const double encoded_position =
        float_to_uint(bounded_position, -12.5, 12.5, 16) * 25.0 / 65535.0 - 12.5;
      const double realized_kp = scale *
        float_to_uint(std::clamp(kp_wire, 0.0, 500.0), 0.0, 500.0, 12) * 500.0 / 4095.0;
      const double loss = std::clamp(bounded_position - encoded_position, 0.0, 25.0 / 65535.0);
      torque += compensation * realized_kp * loss;
    }
    if (command.direct_analytic_velocity) {
      if (!std::isfinite(command.velocity[i]) || !std::isfinite(kd))
        throw std::invalid_argument("Nonfinite analytic MIT velocity encoding");
      const double bounded_velocity = std::clamp(command.velocity[i], -45., 45.);
      const double decoded_velocity = float_to_uint(bounded_velocity, -45., 45., 12) * 90. / 4095. - 45.;
      const double decoded_kd = (float_to_uint(kd_wire, -5., 5., 12) * 10. / 4095. - 5.) * scale;
      // Keep the requested joint damping feedforward, compensating both wire
      // quantizers. Do not turn an out-of-range velocity into extra force.
      torque += command.precision_encoding ? decoded_kd * (bounded_velocity - decoded_velocity) :
        std::clamp(kd, 0., 5.*scale) * bounded_velocity - decoded_kd * decoded_velocity;
    }
    if (command.precision_encoding) {
      const double c = JOINT_TORQUE_C[i];
      if (!std::isfinite(torque) || std::abs(torque) >= 16.*c || (!command.native_gains && kd_wire != kd/scale) ||
          raw_uint <= 0 || raw_uint > MIT_KP_STEPS || std::abs(command.velocity[i]) > 3.)
        throw std::invalid_argument("Unrepresentable precision MIT command");
      const long code = round_ties_to_even((torque/c + 16.)*4095./32.);
      if (code < 0 || code >= 4095) throw std::invalid_argument("Precision MIT torque saturation");
      torque = ((code+.25)*32./4095. - 16.)*c;
    }
    frames[i] = encode_mit_joint_wire(
      i + 1, position, command.velocity[i], kp_wire, kd_wire, torque);
  }
  return frames;
}

RawCanFrame encode_mode_ctrl(
  uint8_t ctrl_mode,
  uint8_t move_mode,
  uint8_t speed_percent,
  uint8_t mit_mode,
  uint8_t residence_time,
  uint8_t installation_pos) noexcept
{
  RawCanFrame f;
  f.can_id = 0x151;
  f.dlc = 8;
  f.data = {{ctrl_mode, move_mode, speed_percent, mit_mode, residence_time, installation_pos, 0, 0}};
  return f;
}

RawCanFrame encode_motion_ctrl(
  uint8_t emergency_stop,
  uint8_t track_ctrl,
  uint8_t grag_teach_ctrl) noexcept
{
  RawCanFrame f;
  f.can_id = 0x150;
  f.dlc = 8;
  f.data = {{emergency_stop, track_ctrl, grag_teach_ctrl, 0, 0, 0, 0, 0}};
  return f;
}

RawCanFrame encode_leader_follower_config(
  uint8_t linkage_config,
  uint8_t feedback_offset,
  uint8_t ctrl_offset,
  uint8_t linkage_offset) noexcept
{
  RawCanFrame f;
  f.can_id = 0x470;
  f.dlc = 8;
  f.data = {{linkage_config, feedback_offset, ctrl_offset, linkage_offset, 0, 0, 0, 0}};
  return f;
}

RawCanFrame encode_leader_move_to_home(uint8_t mode) noexcept {
  RawCanFrame f;
  f.can_id = 0x191;
  f.dlc = 8;
  if (mode == 1) {
    f.data = {{0x01, 0x01, 0x01, 0, 0, 0, 0, 0}};
  } else if (mode == 2) {
    f.data = {{0x01, 0x00, 0x01, 0, 0, 0, 0, 0}};
  } else {
    f.data = {{0x01, 0x00, 0x00, 0, 0, 0, 0, 0}};
  }
  return f;
}

RawCanFrame encode_motor_enable(uint8_t joint_index, bool enable) noexcept {
  RawCanFrame f;
  f.can_id = 0x471;
  f.dlc = 8;
  f.data = {{joint_index, static_cast<uint8_t>(enable ? 0x02 : 0x01), 0, 0, 0, 0, 0, 0}};
  return f;
}

RawCanFrame encode_param_enquiry_and_config(
  uint8_t param_enquiry,
  uint8_t param_setting,
  uint8_t data_feedback_0x48x,
  uint8_t end_load_effective,
  uint8_t set_end_load) noexcept
{
  RawCanFrame f;
  f.can_id = 0x477;
  f.dlc = 8;
  f.data = {{
    param_enquiry, param_setting, data_feedback_0x48x,
    end_load_effective, set_end_load, 0, 0, 0
  }};
  return f;
}

RawCanFrame encode_req_firmware() noexcept {
  RawCanFrame f;
  f.can_id = 0x4AF;
  f.dlc = 1;
  f.data = {{0x01, 0, 0, 0, 0, 0, 0, 0}};
  return f;
}

RawCanFrame encode_gripper_ctrl(
  int32_t value_um_or_mdeg,
  uint16_t force_mn,
  uint8_t status_code,
  uint8_t set_zero) noexcept
{
  RawCanFrame f;
  f.can_id = 0x159;
  f.dlc = 8;
  put_be32(f.data.data(), value_um_or_mdeg);
  put_be16(f.data.data() + 4, force_mn);
  f.data[6] = status_code;
  f.data[7] = set_zero;
  return f;
}

std::array<RawCanFrame, 3> encode_joint_ctrl(const Vec6 & joints_rad) noexcept {
  constexpr double kMax = 2.0 * kPi;
  int32_t mdeg[6];
  for (int i = 0; i < 6; ++i) {
    const double clamped = std::clamp(joints_rad[i], -kMax, kMax);
    mdeg[i] = static_cast<int32_t>(round_ties_to_even(clamped * kRad2Deg * 1e3));
  }
  std::array<RawCanFrame, 3> out{};
  for (int p = 0; p < 3; ++p) {
    out[p].can_id = static_cast<uint32_t>(0x155 + p);
    out[p].dlc = 8;
    put_be32(out[p].data.data(), mdeg[2 * p]);
    put_be32(out[p].data.data() + 4, mdeg[2 * p + 1]);
  }
  return out;
}

std::array<RawCanFrame, 3> encode_end_pose_ctrl(const Vec6 & pose_xyz_rpy) noexcept {
  const int32_t x = static_cast<int32_t>(round_ties_to_even(pose_xyz_rpy[0] * 1e6));
  const int32_t y = static_cast<int32_t>(round_ties_to_even(pose_xyz_rpy[1] * 1e6));
  const int32_t z = static_cast<int32_t>(round_ties_to_even(pose_xyz_rpy[2] * 1e6));
  const double r = std::clamp(pose_xyz_rpy[3], -kPi, kPi);
  const double p = std::clamp(pose_xyz_rpy[4], -0.5 * kPi, 0.5 * kPi);
  const double yw = std::clamp(pose_xyz_rpy[5], -kPi, kPi);
  const int32_t roll = static_cast<int32_t>(round_ties_to_even(r * kRad2Deg * 1e3));
  const int32_t pitch = static_cast<int32_t>(round_ties_to_even(p * kRad2Deg * 1e3));
  const int32_t yaw = static_cast<int32_t>(round_ties_to_even(yw * kRad2Deg * 1e3));

  std::array<RawCanFrame, 3> out{};
  out[0].can_id = 0x152;
  out[0].dlc = 8;
  put_be32(out[0].data.data(), x);
  put_be32(out[0].data.data() + 4, y);
  out[1].can_id = 0x153;
  out[1].dlc = 8;
  put_be32(out[1].data.data(), z);
  put_be32(out[1].data.data() + 4, roll);
  out[2].can_id = 0x154;
  out[2].dlc = 8;
  put_be32(out[2].data.data(), pitch);
  put_be32(out[2].data.data() + 4, yaw);
  return out;
}

std::array<RawCanFrame, 6> encode_cpv_position(const Vec6 & joints_rad) {
  std::array<RawCanFrame, 6> result{};
  for (size_t i = 0; i < 6; ++i) {
    const double q = joints_rad[i];
    if (!std::isfinite(q) || q < SLIDER_LOWER[i] || q > SLIDER_UPPER[i])
      throw std::invalid_argument("CPV position must be finite and within joint limits");
    auto & frame = result[i];
    frame.can_id = 0x181 + i; frame.dlc = 7;
    frame.data[0] = 'w'; frame.data[1] = 'p'; frame.data[2] = 'o';
    const double sign = (i == 3 || i == 4) ? -1. : 1.;
    put_be32(frame.data.data() + 3,
      static_cast<int32_t>(round_ties_to_even(sign * q * kRad2Deg * 1e3)));
  }
  return result;
}

std::array<RawCanFrame, 5> encode_joint_move_batch(
  const Vec6 & joints_rad, uint8_t speed_percent, uint8_t cached_mit_mode, bool direct_response) noexcept
{
  std::array<RawCanFrame, 5> batch{};
  batch[0] = encode_mode_ctrl(1, 255, speed_percent, cached_mit_mode);
  batch[1] = encode_mode_ctrl(1, 1, speed_percent, direct_response ? 0xAD : 0x00);
  const auto target = encode_joint_ctrl(joints_rad);
  batch[2] = target[0];
  batch[3] = target[1];
  batch[4] = target[2];
  return batch;
}

std::array<RawCanFrame, 7> encode_joint_hold_entry_batch(
  const Vec6 & joints_rad, uint8_t speed_percent, uint8_t /*cached_mit_mode*/, bool direct_response) noexcept
{
  const auto target = encode_joint_ctrl(joints_rad);
  const auto selector = encode_mode_ctrl(1, 1, speed_percent, direct_response ? 0xAD : 0);
  return {{target[0], target[1], target[2], selector,
           target[0], target[1], target[2]}};
}

std::array<RawCanFrame, 5> encode_cartesian_move_batch(
  const Vec6 & pose_xyz_rpy, uint8_t speed_percent, bool linear, uint8_t cached_mit_mode) noexcept
{
  std::array<RawCanFrame, 5> batch{};
  batch[0] = encode_mode_ctrl(1, 255, speed_percent, cached_mit_mode);
  batch[1] = encode_mode_ctrl(1, linear ? 2 : 0, speed_percent, 0x00);
  const auto target = encode_end_pose_ctrl(pose_xyz_rpy);
  batch[2] = target[0];
  batch[3] = target[1];
  batch[4] = target[2];
  return batch;
}


}  // namespace piper_x_driver
