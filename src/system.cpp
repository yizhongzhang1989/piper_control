#include "piper_control/system.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <fcntl.h>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <sys/file.h>
#include <unistd.h>
#include <yaml-cpp/yaml.h>
#include <pluginlib/class_list_macros.hpp>
#include <hardware_interface/types/hardware_interface_type_values.hpp>

namespace piper_control {
using hardware_interface::CallbackReturn;
using hardware_interface::return_type;
namespace {
template<class T> void array(std::ostream & out, const T & values) {
  out << '[';
  for (size_t i = 0; i < values.size(); ++i) { if (i) out << ','; out << values[i]; }
  out << ']';
}
std::string json_quote(const std::string & value) {
  return "\"" + piper_x_driver::json_escape(value) + "\"";
}
}

double PiperSystem::now() {
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

std::string PiperSystem::parameter(const std::string & name, const std::string & fallback) const {
  auto found = info_.hardware_parameters.find(name);
  return found == info_.hardware_parameters.end() ? fallback : found->second;
}

PiperSystem::~PiperSystem() { teardown(); }

CallbackReturn PiperSystem::on_init(const hardware_interface::HardwareInfo & info) {
  if (SystemInterface::on_init(info) != CallbackReturn::SUCCESS) return CallbackReturn::ERROR;
  try {
    if (info_.joints.size() != 6) throw std::invalid_argument("Piper requires six joints");
    for (size_t i = 0; i < 6; ++i) {
      const auto & joint = info_.joints[i];
      if (joint.name != "joint" + std::to_string(i + 1) || joint.command_interfaces.size() != 1 ||
          joint.command_interfaces.front().name != "position") {
        throw std::invalid_argument("Piper requires joint1..joint6 with position command interfaces");
      }
      for (const auto & name : {"position", "velocity", "effort"}) {
        if (std::none_of(joint.state_interfaces.begin(), joint.state_interfaces.end(),
            [&](const auto & item) { return item.name == name; })) {
          throw std::invalid_argument("Piper requires position, velocity and effort state interfaces");
        }
      }
      lower_[i] = std::stod(joint.command_interfaces.front().min);
      upper_[i] = std::stod(joint.command_interfaces.front().max);
      if (!std::isfinite(lower_[i]) || !std::isfinite(upper_[i]) || lower_[i] >= upper_[i]) {
        throw std::invalid_argument("Invalid joint limits");
      }
    }
    const auto backend = parameter("backend", "sim");
    if (backend != "sim" && backend != "hardware") throw std::invalid_argument("Invalid backend");
    simulation_ = backend == "sim";
    namespace_ = parameter("namespace", "/piper");
    if (namespace_.empty() || namespace_[0] != '/') throw std::invalid_argument("Absolute namespace required");
    max_velocity_ = std::stod(parameter("max_velocity", "0"));
    if (!std::isfinite(max_velocity_) || max_velocity_ < 0.) throw std::invalid_argument("Invalid max_velocity");
    return CallbackReturn::SUCCESS;
  } catch (const std::exception & e) {
    RCLCPP_ERROR(rclcpp::get_logger("piper_hardware"), "%s", e.what());
    return CallbackReturn::ERROR;
  }
}

CallbackReturn PiperSystem::on_configure(const rclcpp_lifecycle::State &) {
  try {
    impedance_revision_ = applied_impedance_revision_ = 0;
    impedance_applied_ = false;
    const char * domain = std::getenv("ROS_DOMAIN_ID");
    std::string identity = namespace_;
    std::replace(identity.begin(), identity.end(), '/', '_');
    const auto lockfile = "/tmp/piper_ros2_control_" + std::string(domain ? domain : "0") + identity + ".lock";
    identity_fd_ = ::open(lockfile.c_str(), O_CREAT | O_RDWR | O_CLOEXEC, 0600);
    if (identity_fd_ < 0 || ::flock(identity_fd_, LOCK_EX | LOCK_NB) != 0) {
      throw std::runtime_error("Another ros2_control instance owns this Piper namespace");
    }
    fleet_ = std::make_unique<piper_x_driver::FleetConfig>(parameter("config_file"));
    const auto & config = fleet_->arm(parameter("arm_id"));
    if (!simulation_ && config.namespace_str != namespace_) throw std::invalid_argument("Hardware namespace/config mismatch");
    kp_ = config.kp; kd_ = config.kd;
    std::optional<Vec> freedrive_damping;
    double friction = config.friction_scale, gravity = config.gravity_scale;
    const auto profile_path = parameter("control_profile");
    if (!profile_path.empty() && profile_path != "source") {
      const auto profile = YAML::LoadFile(profile_path);
      for (const auto & pair : {std::pair<const char *, Vec *>{"kp", &kp_}, {"kd", &kd_}}) {
        if (profile[pair.first]) {
          auto values = profile[pair.first].as<std::vector<double>>();
          if (values.size() != 6) throw std::invalid_argument("Control gains require six values");
          std::copy(values.begin(), values.end(), pair.second->begin());
        }
      }
      if (profile["tracking"]) throw std::invalid_argument("Legacy tracking profiles are not ros2_control hardware profiles");
      if (profile["friction_scale"]) friction = profile["friction_scale"].as<double>();
      if (profile["gravity_scale"]) gravity = profile["gravity_scale"].as<double>();
      if (profile["freedrive_damping"]) {
        const auto values = profile["freedrive_damping"].as<std::vector<double>>();
        if (values.size() != 6) throw std::invalid_argument("Freedrive damping requires six values");
        Vec damping;
        std::copy(values.begin(), values.end(), damping.begin());
        freedrive_damping = damping;
      }
    }
    freedrive_kd_ = freedrive_damping.value_or(kd_);
    for (size_t i = 0; i < 6; ++i) {
      if (!std::isfinite(kp_[i]) || kp_[i] <= 0. || kp_[i] > 500. ||
          !std::isfinite(kd_[i]) || kd_[i] <= 0. || kd_[i] > 100. ||
          !std::isfinite(freedrive_kd_[i]) || freedrive_kd_[i] <= 0. || freedrive_kd_[i] > 100.) {
        throw std::invalid_argument("Position holding requires finite positive gains within native bounds");
      }
    }
    if (!std::isfinite(friction) || friction < 0. || friction > 1. ||
        !std::isfinite(gravity) || gravity < 0. || gravity > 1.) throw std::invalid_argument("Invalid compensation scale");
    if (simulation_) {
      position_ = {{0., .5, -.5, 0., 0., 0.}};
      firmware_position_ = position_;
      connected_ = true;
    } else {
      // Socket construction identifies firmware and obtains feedback, but never
      // enables motors. MIT is entered only by an explicit enable request.
      arm_ = std::make_unique<piper_x_driver::SocketCanArm>(config.can_port);
      std::optional<piper_x_driver::ArmGravityModel> gm;
      std::optional<piper_x_driver::ArmFrictionModel> fm;
      if (const auto * model = fleet_->gravity_model(config.id)) gm = *model;
      if (const auto * model = fleet_->friction_model(config.id)) fm = *model;
      native_ = std::make_unique<piper_x_driver::Controller>(*arm_, &PiperSystem::now,
        fleet_->effectors.at(config.end_effector), gravity, gm, friction, fm,
        config.friction_error_epsilon, config.friction_velocity_epsilon,
        config.target_velocity_cutoff_hz, config.s_a, config.adaptive_stiffness_b,
        config.adaptive_stiffness_power, config.offset_ramp_s, kp_, kd_);
      native_->position_hold_on_timeout = true;
      // Position/status frames can precede one of the six motor frames during
      // construction. Wait for one complete fresh snapshot, without enabling.
      const double deadline = now() + 1.;
      do {
        sample();
        if (connected_) break;
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
      } while (now() < deadline);
      if (!connected_) throw std::runtime_error("Fresh complete joint, status, enable and motor feedback required");
    }
    command_ = held_ = position_;
    velocity_.fill(0.); effort_.fill(0.);
    rclcpp::NodeOptions options;
    options.use_global_arguments(false);
    node_ = std::make_shared<rclcpp::Node>("hardware", namespace_, options);
    declare_impedance_parameters();
    state_pub_ = node_->create_publisher<std_msgs::msg::String>("hardware/state", 1);
    enable_srv_ = node_->create_service<std_srvs::srv::SetBool>("hardware/enable",
      [this](const std::shared_ptr<std_srvs::srv::SetBool::Request> req,
             std::shared_ptr<std_srvs::srv::SetBool::Response> res) {
        std::lock_guard<std::recursive_mutex> lock(mutex_);
        try { enable(req->data); res->success = true; res->message = req->data ? "Position hold enabled" : "Motors disabled"; }
        catch (const std::exception & e) { res->success = false; res->message = e.what(); }
      });
    freedrive_srv_ = node_->create_service<std_srvs::srv::SetBool>("hardware/freedrive",
      [this](const std::shared_ptr<std_srvs::srv::SetBool::Request> req,
             std::shared_ptr<std_srvs::srv::SetBool::Response> res) {
        std::lock_guard<std::recursive_mutex> lock(mutex_);
        try { freedrive(req->data); res->success = true; }
        catch (const std::exception & e) { res->success = false; res->message = e.what(); }
      });
    stop_srv_ = node_->create_service<std_srvs::srv::Trigger>("hardware/stop",
      [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
             std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
        std::lock_guard<std::recursive_mutex> lock(mutex_);
        try { inhibit(""); res->success = true; res->message = "Command gate closed; controllers stopping"; }
        catch (const std::exception & e) { res->success = false; res->message = e.what(); }
      });
    watchdog_srv_ = node_->create_service<std_srvs::srv::SetBool>("hardware/application_watchdog",
      [this](const std::shared_ptr<std_srvs::srv::SetBool::Request> req,
             std::shared_ptr<std_srvs::srv::SetBool::Response> res) {
        std::lock_guard<std::recursive_mutex> lock(mutex_);
        if (claimed_ || physical_active_) { res->success = false; res->message = "Stop motion before changing application ownership"; return; }
        watchdog_enabled_ = req->data;
        ++watchdog_generation_;
        heartbeat_received_ = now();
        res->success = true; res->message = std::to_string(watchdog_generation_);
      });
    heartbeat_sub_ = node_->create_subscription<std_msgs::msg::String>("hardware/application_heartbeat", 1,
      [this](const std_msgs::msg::String::SharedPtr msg) {
        std::lock_guard<std::recursive_mutex> lock(mutex_);
        if (watchdog_enabled_ && msg->data == std::to_string(watchdog_generation_)) heartbeat_received_ = now();
      });
    if (simulation_) {
      simulate_button_srv_ = node_->create_service<std_srvs::srv::SetBool>("hardware/simulate_physical_teach",
        [this](const std::shared_ptr<std_srvs::srv::SetBool::Request> req,
               std::shared_ptr<std_srvs::srv::SetBool::Response> res) {
          std::lock_guard<std::recursive_mutex> lock(mutex_);
          if (req->data && !physical_active_) { ++generation_; physical_pending_ = true; }
          physical_active_ = req->data;
          if (physical_pending_) inhibit("");
          res->success = true;
        });
    }
    switch_client_ = node_->create_client<Switch>("controller_manager/switch_controller");
    timer_ = node_->create_wall_timer(std::chrono::milliseconds(50), [this] {
      std::lock_guard<std::recursive_mutex> lock(mutex_);
      publish(); request_controller_stop();
    });
    executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
    executor_->add_node(node_);
    configured_ = true;
    thread_ = std::thread([this] { executor_->spin(); });
    return CallbackReturn::SUCCESS;
  } catch (const std::exception & e) {
    RCLCPP_ERROR(rclcpp::get_logger("piper_hardware"), "Configure failed: %s", e.what());
    teardown();
    return CallbackReturn::ERROR;
  }
}

void PiperSystem::declare_impedance_parameters() {
  for (const auto & item : {
      std::pair<const char *, const Vec *>{"impedance.stiffness", &kp_},
      {"impedance.damping", &kd_}, {"freedrive.damping", &freedrive_kd_}}) {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    const bool stiffness = std::string(item.first) == "impedance.stiffness";
    descriptor.description = stiffness ? "Joint stiffness in Nm/rad, joint_names order" :
      "Joint damping in Nm/(rad/s), joint_names order";
    descriptor.additional_constraints = stiffness ? "Exactly 6 finite values, 0 < value <= 500" :
      "Exactly 6 finite values, 0 < value <= 100";
    node_->declare_parameter<std::vector<double>>(item.first,
      std::vector<double>(item.second->begin(), item.second->end()), descriptor);
  }
  parameters_callback_ = node_->add_on_set_parameters_callback(
    [this](const std::vector<rclcpp::Parameter> & parameters) {
      std::lock_guard<std::recursive_mutex> lock(mutex_);
      rcl_interfaces::msg::SetParametersResult result;
      Vec stiffness = kp_, damping = kd_, free_damping = freedrive_kd_;
      try {
        // Validate the entire transaction before changing any control value.
        // No firmware/Flash writes, targets, mode switches, enables or CAN output
        // happen in this callback. The normal write cycle consumes the snapshot.
        for (const auto & param : parameters) {
          Vec * target = nullptr;
          const auto & name = param.get_name();
          if (name == "impedance.stiffness") target = &stiffness;
          else if (name == "impedance.damping") target = &damping;
          else if (name == "freedrive.damping") target = &free_damping;
          else throw std::invalid_argument("Unsupported runtime parameter: " + name);
          const auto & values = param.as_double_array();
          if (values.size() != 6) throw std::invalid_argument("Expected one value for every joint");
          const double maximum = name == "impedance.stiffness" ? 500. : 100.;
          if (std::any_of(values.begin(), values.end(), [maximum](double value) {
              return !std::isfinite(value) || value <= 0. || value > maximum;
          })) throw std::invalid_argument("Gain outside finite positive hardware bounds");
          std::copy(values.begin(), values.end(), target->begin());
        }
        if (!parameters.empty()) {
          if (physical_pending_) throw std::runtime_error("Physical teaching owns control; recover before tuning");
          if (!connected_ || !fault_.empty()) throw std::runtime_error("Healthy feedback required before tuning");
          if (stiffness != kp_ || damping != kd_ || free_damping != freedrive_kd_) {
            kp_ = stiffness; kd_ = damping; freedrive_kd_ = free_damping;
            if (native_) { native_->kp = kp_; native_->kd = kd_; }
            ++impedance_revision_;
          }
        }
        result.successful = true;
      } catch (const std::exception & e) { result.successful = false; result.reason = e.what(); }
      return result;
    });
}

CallbackReturn PiperSystem::on_activate(const rclcpp_lifecycle::State &) {
  std::lock_guard<std::recursive_mutex> lock(mutex_);
  command_ = held_ = position_;
  active_ = true;  // Lifecycle activation exposes interfaces; it does not enable motors.
  return CallbackReturn::SUCCESS;
}

CallbackReturn PiperSystem::on_deactivate(const rclcpp_lifecycle::State &) {
  std::lock_guard<std::recursive_mutex> lock(mutex_);
  try { inhibit(""); active_ = false; return CallbackReturn::SUCCESS; }
  catch (const std::exception & e) { fault_ = e.what(); return CallbackReturn::ERROR; }
}
CallbackReturn PiperSystem::on_cleanup(const rclcpp_lifecycle::State &) { teardown(); return CallbackReturn::SUCCESS; }
CallbackReturn PiperSystem::on_shutdown(const rclcpp_lifecycle::State &) { teardown(); return CallbackReturn::SUCCESS; }

std::vector<hardware_interface::StateInterface> PiperSystem::export_state_interfaces() {
  std::vector<hardware_interface::StateInterface> result;
  for (size_t i = 0; i < 6; ++i) {
    result.emplace_back(info_.joints[i].name, "position", &position_[i]);
    result.emplace_back(info_.joints[i].name, "velocity", &velocity_[i]);
    result.emplace_back(info_.joints[i].name, "effort", &effort_[i]);
  }
  return result;
}
std::vector<hardware_interface::CommandInterface> PiperSystem::export_command_interfaces() {
  std::vector<hardware_interface::CommandInterface> result;
  for (size_t i = 0; i < 6; ++i) result.emplace_back(info_.joints[i].name, "position", &command_[i]);
  return result;
}

void PiperSystem::sample() {
  if (!native_) return;
  auto s = arm_->snapshot();
  native_->observe_physical_teach(s);
  physical_active_ = native_->physical_teach_active;
  physical_pending_ = native_->physical_teach_pending;
  generation_ = native_->physical_teach_generation;
  connected_ = s.position.has_value() && s.motor_position.has_value() && s.status.has_value() && piper_x_driver::fresh(s.age, .2) &&
               s.has_velocity_torque && piper_x_driver::fresh(s.motor_age, .2);
  feedback_age_ = std::max(*std::max_element(s.age.begin(), s.age.end()),
                         *std::max_element(s.motor_age.begin(), s.motor_age.end()));
  enabled_ = std::all_of(s.enabled.begin(), s.enabled.begin() + 6, [](bool x) { return x; });
  if (s.position) std::copy_n(s.position->begin(), 6, firmware_position_.begin());
  // MIT position commands close the loop against 0x251..0x256 motor position.
  // Firmware 0x2A5..0x2A7 angles have a distinct reporting/filtering path and
  // must not be mixed with the MIT command reference in trajectory tolerances.
  if (s.motor_position) position_ = *s.motor_position;
  if (s.has_velocity_torque) { velocity_ = s.velocity; effort_ = s.torque; }
  if (physical_pending_ && (armed_ || freedrive_)) inhibit("");
  if (armed_ && (!connected_ || !enabled_ || (s.status && (s.status->err_code || s.status->arm_status)))) {
    inhibit("Hardware feedback lost, disabled, or firmware faulted; explicit enable required");
  }
}

hardware_interface::return_type PiperSystem::read(const rclcpp::Time &, const rclcpp::Duration & period) {
  std::lock_guard<std::recursive_mutex> lock(mutex_);
  if (!configured_) return return_type::ERROR;
  const double current = now();
  if (last_read_ > 0. && current > last_read_) loop_rate_ = .95 * loop_rate_ + .05 / (current - last_read_);
  last_read_ = current;
  try {
    if (watchdog_enabled_ && armed_ && current - heartbeat_received_ > .75) {
      watchdog_enabled_ = false;
      ++watchdog_generation_;
      inhibit("Application heartbeat expired; explicit recovery required");
    }
    if (simulation_) {
      // Deterministic servo plant for interface tests, not a physical digital twin.
      // Integrate small substeps; retain measured position when disabled/dragged.
      double remaining = std::clamp(period.seconds(), 0., .05);
      while (remaining > 0.) {
        const double dt = std::min(.001, remaining); remaining -= dt;
        for (size_t i = 0; i < 6; ++i) {
          if (enabled_ && !freedrive_ && !physical_active_) {
            effort_[i] = 900. * (held_[i] - position_[i]) - 60. * velocity_[i];
            velocity_[i] += effort_[i] * dt;
            position_[i] += velocity_[i] * dt;
          } else { velocity_[i] = 0.; effort_[i] = 0.; }
        }
      }
      firmware_position_ = position_;
    } else { sample(); }
    return return_type::OK;
  } catch (const std::exception & e) {
    armed_ = false; freedrive_ = false; stop_requested_ = true; fault_ = e.what();
    return return_type::OK;  // Keep diagnostics alive; the gate closes independently of DDS.
  }
}

return_type PiperSystem::write(const rclcpp::Time &, const rclcpp::Duration & period) {
  std::lock_guard<std::recursive_mutex> lock(mutex_);
  try {
    if (!configured_ || !active_) return return_type::OK;
    if (physical_pending_) return return_type::OK;  // No CAN writes, even hold, while the button owns it.
    if (armed_ && claimed_ && !freedrive_) {
      for (size_t i = 0; i < 6; ++i) {
        // A measured pose slightly outside URDF limits may hold or return inward.
        // It must never be driven farther outward by a new target.
        if (!std::isfinite(command_[i]) || command_[i] < std::min(lower_[i], held_[i]) - 1e-8 ||
            command_[i] > std::max(upper_[i], held_[i]) + 1e-8) {
          throw std::runtime_error("Nonfinite or out-of-range ros2_control joint command");
        }
      }
      for (size_t i = 0; i < 6; ++i) {
        const double limit = max_velocity_ * std::clamp(period.seconds(), 0., .05);
        held_[i] = max_velocity_ > 0. ? held_[i] + std::clamp(command_[i] - held_[i], -limit, limit) : command_[i];
      }
    }
    if (native_ && enabled_ && native_->mode == "mit" && fault_.empty()) {
      piper_x_driver::MitTarget target;
      target.position = freedrive_ ? position_ : held_;
      target.kp = kp_; target.kd = kd_;
      if (freedrive_) { target.kp.fill(0.); target.kd = freedrive_kd_; }
      native_->mit(target);
      native_->watchdog(false);
      applied_impedance_revision_ = impedance_revision_;
      impedance_applied_ = true;
    } else if (simulation_ && enabled_ && !physical_pending_) {
      applied_impedance_revision_ = impedance_revision_;
      impedance_applied_ = true;
    }
    return return_type::OK;
  } catch (const std::exception & e) {
    try { inhibit(e.what()); } catch (...) { armed_ = false; fault_ = e.what(); stop_requested_ = true; }
    return return_type::OK;
  }
}

void PiperSystem::hold() {
  // Capture a stop at feedback, never re-send a target from the canceled motion.
  held_ = position_;
  freedrive_ = false;
  if (native_ && enabled_ && !physical_pending_ && connected_ && native_->mode == "mit") {
    piper_x_driver::MitTarget target;
    target.position = held_; target.kp = kp_; target.kd = kd_;
    native_->mit(target);
    native_->watchdog(false);
  }
}
void PiperSystem::inhibit(const std::string & error) {
  armed_ = false; stop_requested_ = true;
  if (!error.empty()) fault_ = error;
  if (physical_pending_) { freedrive_ = false; held_ = position_; return; }
  hold();
}

void PiperSystem::enable(bool value) {
  if (physical_active_) throw std::runtime_error("Physical teaching button owns control");
  if (claimed_ || switch_pending_) throw std::runtime_error("Deactivate motion controllers before changing enable state");
  if (!connected_) throw std::runtime_error("Fresh feedback required");
  if (value) {
    if (native_) {
      if (physical_pending_) native_->resume_physical_teach(generation_);
      else if (!enabled_ || native_->mode != "mit" || !native_->mit_ready) {
        if (!enabled_) native_->power(true);
        const auto snapshot = native_->healthy();
        if (!snapshot.motor_position || !piper_x_driver::fresh(snapshot.motor_age, .2)) {
          throw std::runtime_error("Fresh motor position required before enabling MIT control");
        }
        piper_x_driver::MitTarget seed;
        seed.position = *snapshot.motor_position; seed.kp = kp_; seed.kd = kd_;
        native_->mit(seed);
        native_->set_mode("mit");
      }
      enabled_ = arm_->is_powered();
      physical_pending_ = native_->physical_teach_pending;
    } else { enabled_ = true; physical_pending_ = false; }
    fault_.clear(); freedrive_ = false; held_ = position_; stop_requested_ = false;
    heartbeat_received_ = now();
    armed_ = true;
  } else {
    if (physical_pending_) throw std::runtime_error("Released physical teaching requires explicit recovery before software disable");
    armed_ = false; freedrive_ = false; stop_requested_ = false;
    if (native_) native_->power(false);
    enabled_ = false;
  }
}

void PiperSystem::freedrive(bool value) {
  if (physical_pending_) throw std::runtime_error("Physical button session must be recovered first");
  if (claimed_ || !enabled_ || !connected_ || !armed_ || !fault_.empty()) {
    throw std::runtime_error("Freedrive requires enabled, healthy hardware and inactive motion controllers");
  }
  if (value) freedrive_ = true;
  else { hold(); }
}

size_t PiperSystem::own_interfaces(const std::vector<std::string> & keys) const {
  size_t count = 0;
  for (const auto & key : keys) for (const auto & joint : info_.joints) {
    if (key == joint.name + "/position") ++count;
  }
  return count;
}
return_type PiperSystem::prepare_command_mode_switch(const std::vector<std::string> & start, const std::vector<std::string> & stop) {
  std::lock_guard<std::recursive_mutex> lock(mutex_);
  const auto incoming = own_interfaces(start), outgoing = own_interfaces(stop);
  if ((incoming && incoming != 6) || (outgoing && outgoing != 6)) return return_type::ERROR;
  if (incoming && (!armed_ || !enabled_ || !connected_ || freedrive_ || physical_pending_ ||
      !fault_.empty() || stop_requested_ || (claimed_ && outgoing != 6))) return return_type::ERROR;
  return return_type::OK;
}
return_type PiperSystem::perform_command_mode_switch(const std::vector<std::string> & start, const std::vector<std::string> & stop) {
  std::lock_guard<std::recursive_mutex> lock(mutex_);
  try {
    if (own_interfaces(stop)) { claimed_ = false; hold(); }
    if (own_interfaces(start)) {
      if (prepare_command_mode_switch(start, {}) != return_type::OK) return return_type::ERROR;
      command_ = held_ = position_; claimed_ = true;
    }
    return return_type::OK;
  } catch (const std::exception & e) { armed_ = false; fault_ = e.what(); return return_type::ERROR; }
}

void PiperSystem::request_controller_stop() {
  if (!stop_requested_ || switch_pending_ || !switch_client_->service_is_ready()) return;
  if (!claimed_) { stop_requested_ = false; return; }
  auto req = std::make_shared<Switch::Request>();
  req->deactivate_controllers = {"joint_trajectory_controller", "forward_position_controller"};
  req->strictness = Switch::Request::BEST_EFFORT;
  req->timeout.sec = 2;
  switch_pending_ = true;
  switch_client_->async_send_request(req, [this](rclcpp::Client<Switch>::SharedFuture future) {
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    switch_pending_ = false;
    if (future.get()->ok && !claimed_) stop_requested_ = false;
  });
}

void PiperSystem::publish() {
  std::ostringstream out;
  out << std::setprecision(16) << std::boolalpha;
  const double age = std::max(0., feedback_age_) + (last_read_ > 0. ? std::max(0., now() - last_read_) : 0.);
  const bool fresh = connected_ && age < .2;
  out << "{\"backend\":" << json_quote(simulation_ ? "ros2_control_sim" : "ros2_control_hardware")
      << ",\"enabled\":" << enabled_ << ",\"connected\":" << fresh
      << ",\"command_ready\":" << (armed_ && fresh && enabled_ && !physical_pending_ && fault_.empty() && (!native_ || native_->mit_ready))
      << ",\"feedback_age\":" << age << ",\"positions\":";
  array(out, position_); out << ",\"velocities\":"; array(out, velocity_);
  out << ",\"position_source\":" << json_quote(simulation_ ? "simulated_motor" : "motor_0x251_0x256");
  out << ",\"firmware_joint_positions\":"; array(out, firmware_position_);
  out << ",\"efforts\":"; array(out, effort_); out << ",\"target_positions\":"; array(out, held_);
  out << ",\"impedance\":{\"stiffness\":"; array(out, kp_);
  out << ",\"damping\":"; array(out, kd_);
  out << ",\"freedrive_damping\":"; array(out, freedrive_kd_);
  out << ",\"revision\":" << impedance_revision_ << ",\"applied_revision\":";
  if (impedance_applied_) out << applied_impedance_revision_; else out << "null";
  out << '}';
  out << ",\"joint_names\":[\"joint1\",\"joint2\",\"joint3\",\"joint4\",\"joint5\",\"joint6\"]"
      << ",\"errors\":[" << (fault_.empty() ? "" : json_quote(fault_)) << ']'
      << ",\"mode\":" << json_quote(physical_pending_ ? (physical_active_ ? "physical_teach" : "physical_teach_released") :
          (!fault_.empty() ? "fault" : (freedrive_ ? "freedrive" : (claimed_ ? "ros2_control" : "idle"))))
      << ",\"physical_teach\":{\"active\":" << physical_active_ << ",\"pending\":" << physical_pending_
      << ",\"generation\":" << generation_ << '}'
      << ",\"freedrive\":{\"available\":true,\"active\":" << freedrive_ << ",\"confirmed\":" << freedrive_ << '}'
      << ",\"control_rate_hz\":" << loop_rate_
      << ",\"ros2_control\":{\"claimed\":" << claimed_ << ",\"armed\":" << armed_
      << ",\"application_watchdog\":" << watchdog_enabled_
      << ",\"stopping\":" << (stop_requested_ || switch_pending_) << "}}";
  std_msgs::msg::String msg; msg.data = out.str(); state_pub_->publish(msg);
}

void PiperSystem::teardown() {
  if (executor_) executor_->cancel();
  if (thread_.joinable()) thread_.join();
  std::lock_guard<std::recursive_mutex> lock(mutex_);
  armed_ = false; configured_ = false; active_ = false; claimed_ = false;
  if (native_) {
    try { native_->shutdown_hold(); }
    catch (const std::exception & e) { RCLCPP_ERROR(rclcpp::get_logger("piper_hardware"), "Shutdown hold: %s", e.what()); }
  }
  // Native close retains a confirmed MIT hold; it never enters firmware drag.
  native_.reset(); arm_.reset(); fleet_.reset();
  timer_.reset(); enable_srv_.reset(); freedrive_srv_.reset(); stop_srv_.reset(); simulate_button_srv_.reset();
  watchdog_srv_.reset(); heartbeat_sub_.reset();
  switch_client_.reset(); state_pub_.reset(); parameters_callback_.reset(); executor_.reset(); node_.reset();
  if (identity_fd_ >= 0) { ::close(identity_fd_); identity_fd_ = -1; }
}
}  // namespace piper_control

PLUGINLIB_EXPORT_CLASS(piper_control::PiperSystem, hardware_interface::SystemInterface)
