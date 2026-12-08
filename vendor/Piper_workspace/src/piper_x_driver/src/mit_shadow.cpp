#include "piper_x_driver/mit_shadow.hpp"

#include <cmath>
#include <stdexcept>

#include "piper_x_driver/configuration.hpp"
#include "piper_x_driver/controller.hpp"

namespace piper_x_driver {
namespace {

class MemoryArm final : public ArmBackend {
public:
  std::string channel() const override { return "memory-only"; }
  bool is_real_hardware() const override { return false; }
  bool is_powered() const override { return false; }
  uint64_t can_rx_updates() const override { return 0; }
  Feedback snapshot() override { return input; }
  void calibrate_effector() override { reject(); }
  void power(bool, double) override { reject(); }
  void mode(const std::string &) override { reject(); }
  void leave_drag() override { reject(); }
  void enter_drag() override { reject(); }
  void joints(const Vec6 &, uint8_t) override { reject(); }
  void enter_joint_hold(const Vec6 &, uint8_t) override { reject(); }
  void cartesian(const Vec6 &, uint8_t, const std::string &) override { reject(); }
  void grip(double, double, bool) override { reject(); }
  void close() override {}  // Owns no connection or actuator.
  void mit(const MitTarget & command) override { output = command; ++computed; }
  void retain_mit() override { reject(); }  // Never disguise a failed step as a new calculation.
  Feedback input;
  std::optional<MitTarget> output;
  uint64_t computed{0};
private:
  [[noreturn]] static void reject() { throw std::runtime_error("Shadow computation cannot perform an actuator operation"); }
};

template<size_t N>
bool finite(const std::array<double, N> & values) {
  for (const double value : values) if (!std::isfinite(value)) return false;
  return true;
}

}  // namespace

struct MitShadow::Impl {
  MemoryArm arm;
  double now{0.0};
  std::unique_ptr<Controller> control;

  Impl(const std::string & config_path, const std::string & arm_id,
       const std::map<std::string, double> & overrides) {
    FleetConfig fleet(config_path);
    ArmConfig cfg = fleet.arm(arm_id);
    const std::map<std::string, double *> options = {
      {"gravity_scale", &cfg.gravity_scale}, {"friction_scale", &cfg.friction_scale},
      {"friction_error_epsilon", &cfg.friction_error_epsilon},
      {"friction_velocity_epsilon", &cfg.friction_velocity_epsilon},
      {"target_velocity_cutoff_hz", &cfg.target_velocity_cutoff_hz},
      {"s_a", &cfg.s_a}, {"adaptive_stiffness_b", &cfg.adaptive_stiffness_b},
      {"adaptive_stiffness_power", &cfg.adaptive_stiffness_power}, {"offset_ramp_s", &cfg.offset_ramp_s}
    };
    for (const auto & [key, value] : overrides) {
      const auto option = options.find(key);
      if (option == options.end()) throw std::invalid_argument("Unknown shadow setting: " + key);
      *option->second = value;  // Controller applies the same bounds as the live driver.
    }
    std::optional<ArmGravityModel> gravity;
    std::optional<ArmFrictionModel> friction;
    if (const auto * model = fleet.gravity_model(arm_id)) gravity = *model;
    if (const auto * model = fleet.friction_model(arm_id)) friction = *model;
    control = std::make_unique<Controller>(arm, [this] { return now; },
      fleet.effectors.at(cfg.end_effector), cfg.gravity_scale, gravity,
      cfg.friction_scale, friction, cfg.friction_error_epsilon, cfg.friction_velocity_epsilon,
      cfg.target_velocity_cutoff_hz, cfg.s_a, cfg.adaptive_stiffness_b,
      cfg.adaptive_stiffness_power, cfg.offset_ramp_s, cfg.kp, cfg.kd);
    // Software state only: start_mit() would request power/mode and is forbidden
    // by MemoryArm. Every replay step independently requires actual MIT feedback.
    control->mode = "mit";
    control->mit_ready = true;
    control->position_hold_on_timeout = true;
  }
};

MitShadow::MitShadow(const std::string & config_path, const std::string & arm_id,
                     const std::map<std::string, double> & overrides)
: impl_(std::make_unique<Impl>(config_path, arm_id, overrides)) {}

MitShadow::~MitShadow() = default;

MitShadowResult MitShadow::step(const Feedback & feedback, const MitTarget & command, double dt) {
  return advance(feedback, &command, dt);
}

MitShadowResult MitShadow::elapse(const Feedback & feedback, double dt) {
  if (!impl_->control->mit_target.has_value() || !impl_->control->mit_received.has_value()) {
    throw std::invalid_argument("Shadow elapse requires a previously supplied command");
  }
  return advance(feedback, nullptr, dt);
}

MitShadowResult MitShadow::advance(const Feedback & feedback, const MitTarget * next, double dt) {
  if (!std::isfinite(dt) || dt <= 0.0 || dt > .05) {
    throw std::invalid_argument("Shadow timestep must be finite and in (0, 0.05] seconds");
  }
  if (!feedback.position.has_value() || !finite(*feedback.position) ||
      !feedback.has_velocity_torque || !finite(feedback.velocity) || !finite(feedback.torque) ||
      !finite(feedback.age) || !fresh(feedback.age, .2) || !mit_feedback_ready(feedback) ||
      feedback.status->arm_status != 0 || feedback.status->err_code != 0) {
    throw std::invalid_argument("Shadow requires complete finite fresh MIT feedback");
  }
  for (size_t i = 0; i < 6; ++i) {
    if (!feedback.enabled[i]) throw std::invalid_argument("Shadow requires six enabled joint feedback flags");
  }
  if (next != nullptr) {
    const auto & command = *next;
    if (!finite(command.position) || !finite(command.velocity) || !finite(command.kp) ||
        !finite(command.kd) || !finite(command.torque) || !finite(command.gravity_offset)) {
      throw std::invalid_argument("Shadow command must be finite");
    }
    for (size_t i = 0; i < 6; ++i) {
      if (std::abs(command.position[i]) > 12.5 || std::abs(command.velocity[i]) > 45.0 ||
          command.kp[i] < 0 || command.kp[i] > 500 || command.kd[i] < 0 || command.kd[i] > 100 ||
          std::abs(command.torque[i]) > 8.0 * JOINT_TORQUE_B[i] * JOINT_TORQUE_C[i] ||
          command.gravity_offset[i] != 0) {
        throw std::invalid_argument("Shadow command must use explicit bounded logical gains/targets without precompensation");
      }
    }
  }
  auto & s = *impl_;
  s.arm.input = feedback;
  s.now += dt;
  const auto before = s.arm.computed;
  if (next != nullptr) s.control->mit(*next);
  s.control->watchdog(false);
  if (s.arm.computed != before + 1 || !s.arm.output.has_value()) {
    throw std::runtime_error("Shadow did not compute exactly one new output");
  }
  const auto & output = *s.arm.output;
  return {encode_mit_command(output), output, s.control->gravity, s.control->friction,
          s.control->adaptive_stiffness_scale_applied, s.now, s.arm.computed,
          *s.control->mit_target, s.now - *s.control->mit_received};
}

}  // namespace piper_x_driver
