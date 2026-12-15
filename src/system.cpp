#include "piper_x_driver/reference_friction.hpp"
#include "piper_control/system.hpp"
#include "piper_control/position_feedforward.hpp"
#include "piper_control/position_integral.hpp"
#include "piper_control/firmware_position_compensation.hpp"
#include "piper_control/velocity_lead.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <fcntl.h>
#include <iomanip>
#include <limits>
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

double PiperSystem::unix_now() {
  return std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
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
    velocity_interface_available_ = info_.joints.front().command_interfaces.size() == 2;
    for (size_t i = 0; i < 6; ++i) {
      const auto & joint = info_.joints[i];
      if (joint.name != "joint" + std::to_string(i + 1) ||
          joint.command_interfaces.size() != (velocity_interface_available_ ? 2u : 1u) ||
          joint.command_interfaces.front().name != "position" ||
          (velocity_interface_available_ && joint.command_interfaces[1].name != "velocity")) {
        throw std::invalid_argument("Piper requires joint1..joint6 with position and optional velocity references");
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
    motor_receive_unix_.fill(0.);
    feedback_sample_unix_ = 0.;
    tracking_snapshot_ = TrackingSnapshot{};
    tracking_reference_count_ = tracking_reference_next_ = 0;
    reference_at_motor_time_ = false;
    reference_alignment_first_sequence_ = 1;
    reference_alignment_ = ReferenceAlignment{};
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
    stiffness_limits_ = piper_x_driver::DEFAULT_JOINT_STIFFNESS_LIMITS;
    firmware_position_control_ = firmware_offset_valid_ = false;
    firmware_speed_percent_ = 5;
    firmware_direct_response_ = false;
    firmware_cpv_response_ = firmware_recover_cpv_mode_ = false;
    firmware_cpv_bounded_hold_adoption_ = false;
    firmware_cpv_extended_diagnostics_ = false;
    firmware_recover_unchanged_mode_ = false;
    firmware_bounded_hold_adoption_ = false;
    firmware_bounded_hold_adoption_used_ = false;
    firmware_hold_history_.clear();
    firmware_hold_geometry_.reset();
    firmware_lead_limit_ = .005;
    firmware_minimum_write_interval_ = .0045;
    firmware_correction_.fill(0.); firmware_velocity_lead_.fill(0.);
    firmware_lead_axis_scale_.fill(1.);
    firmware_lead_horizon_ = 0.; firmware_velocity_lead_limit_ = .01; firmware_velocity_lead_rate_ = .05;
    firmware_lead_scheduled_ = false; firmware_lead_low_horizons_.fill(0.);
    firmware_lead_low_speed_ = .04; firmware_lead_high_speed_ = .1;
    firmware_fast_lead_=false; firmware_fast_horizons_.fill(0.);
    firmware_fast_low_speed_=.2; firmware_fast_high_speed_=.35;
    firmware_acceleration_scale_ = 0.; firmware_acceleration_filter_ = .02; firmware_acceleration_limit_ = 2.5;
    for (auto & history : firmware_acceleration_history_) history.reset();
    firmware_reference_acceleration_.fill(0.);
    firmware_dither_enabled_=false; firmware_dither_amplitudes_.fill(0.);
    firmware_dither_frequency_=10.; firmware_dither_velocity_scale_=.005;
    firmware_spatial_enabled_=false; firmware_spatial_reference_=false; firmware_spatial_directional_=false; firmware_spatial_amplitudes_.fill(0.);
    firmware_spatial_negative_amplitudes_.fill(-1.);firmware_spatial_negative_phases_.fill(0.);
    firmware_spatial_periods_.fill(.01);firmware_spatial_phases_.fill(0.);firmware_spatial_origins_.fill(0.);
    firmware_spatial_velocity_scale_=.005;firmware_spatial_filter_=.02;
    firmware_friction_position_enabled_=false; firmware_friction_amplitudes_.fill(0.);
    firmware_friction_velocity_scale_=.005;
    firmware_feedback_gain_=0.; firmware_feedback_filter_=.02; firmware_feedback_limit_=.002;
    firmware_feedback_at_motor_time_=false; firmware_feedback_velocity_gain_.fill(0.);
    for (auto & history : firmware_position_feedback_history_) history.reset();
    firmware_position_feedback_request_.fill(0.);
  firmware_feedback_error_.fill(0.); firmware_feedback_velocity_error_.fill(0.); firmware_feedback_alignment_=ReferenceAlignment{};
    firmware_friction_request_.fill(0.);
    for(auto & history : firmware_spatial_history_) history.reset();
    firmware_spatial_request_.fill(0.);
    for(auto & history : firmware_dither_history_) history.reset();
    firmware_dither_request_.fill(0.);
    firmware_integral_gain_ = 0.; firmware_integral_limit_ = .003;
    firmware_integral_rate_ = .003; firmware_integral_deadband_ = .00035;
    firmware_offset_.fill(0.); firmware_target_.fill(0.);
    std::optional<Vec> freedrive_damping;
    double friction = config.friction_scale, gravity = config.gravity_scale;
    velocity_feedforward_scale_ = 0.;
    velocity_feedforward_joint_scale_.fill(1.);
    motion_friction_scale_ = 0.;
    gravity_position_fraction_.fill(1.);
    motion_friction_target_velocity_ = false;
    motion_friction_velocity_margin_.fill(0.);
    motion_friction_velocity_attenuation_ = false;
    motion_spatial_torque_enabled_ = false;
    motion_spatial_amplitudes_.fill(0.); motion_spatial_periods_.fill(.01);
    motion_spatial_phases_.fill(0.); motion_spatial_origins_.fill(0.); motion_spatial_rates_.fill(0.);
    motion_spatial_velocity_scale_ = .005; motion_spatial_filter_ = .01;
    motion_spatial_j3_filter_ = .01;
    motion_spatial_j3_full_below_ = motion_spatial_j3_zero_above_ = 0.;
    motion_spatial_j3_phase_lead_fraction_ = 0.;
    motion_spatial_j3_motor_phase_ = false;
    motion_spatial_j3_maximum_age_ = .02;
    motion_spatial_j4_motor_phase_ = false;
    motion_spatial_j4_maximum_age_ = .02;
    fixed_target_torque_probe_enabled_ = false;
    fixed_target_torque_probe_position_route_ = false;
    fixed_target_torque_probe_amplitude_ = .3;
    fixed_target_torque_probe_joint_ = 3;
    fixed_target_torque_probe_waveform_ = FixedTargetTorqueProbe::Waveform::SignedQuintic;
    reference_torque_dither_enabled_ = false;
    reference_dither_amplitudes_.fill(0.);
    reference_dither_frequency_=40.; reference_dither_velocity_scale_=.005;
    reference_dither_onset_time_=.02; reference_dither_rate_=20.;
    reset_motion_spatial_torque();
    zero_velocity_bias_scale_ = 0.; zero_velocity_torque_.fill(0.);
    position_quantization_compensation_scale_ = 0.;
    position_quantization_compensation_mask_ = 0x3f;
    position_quantization_compensation_applied_scale_ = 0.;
    integral_gain_.fill(0.); integral_limit_.fill(0.);
    integral_rate_.fill(0.); integral_torque_.fill(0.);
    direct_analytic_velocity_ = false;
    integral_reference_at_motor_time_.fill(false);
    integral_reference_alignment_ = ReferenceAlignment{};
    reference_dynamics_.reset();
    joint_velocity_feedback_enabled_ = false;
    joint_velocity_feedback_config_ = {};
    joint_velocity_feedback_ = {};
    joint_velocity_feedback_torque_.fill(0.);
    joint_velocity_alignment_ = ReferenceAlignment{};
    lead_horizon_.fill(0.); lead_limit_.fill(0.); lead_rate_.fill(0.); lead_torque_.fill(0.);
    cartesian_feedback_.reset();
    precision_.reset();
    precision_gravity_.reset();
    precision_hold_.reset();
    const auto profile_path = parameter("control_profile");
    if (!profile_path.empty() && profile_path != "source") {
      const auto profile = YAML::LoadFile(profile_path);
      if (profile["native_mit"] && !profile["precision_mit"])
        throw std::invalid_argument("Native gains require a precision MIT configuration");
      if (profile["precision_mit"]) {
        if (!fleet_->gravity_model(config.id) || !velocity_interface_available_ ||
            max_velocity_ <= 0. || max_velocity_ > 3.)
          throw std::invalid_argument("Precision MIT requires calibrated gravity and max_velocity in (0,3]");
        const auto binding = profile["precision_mit"]["gravity_sha256"];
        if (!simulation_ && (!binding || binding.as<std::string>() != parameter("gravity_sha256") ||
                             parameter("gravity_sha256").size() != 64))
          throw std::invalid_argument("Precision MIT requires the verified gravity model digest");
        precision_ = std::make_unique<PrecisionMit>(profile, config.id, config.end_effector);
        // FleetConfig substitutes the selected terminal into its model.
        // Precision calibration binds the complete fitted load instead: use
        // the very same model for both feedforward and the inertia schedule.
        precision_gravity_ = piper_x_driver::load_gravity_model(config.gravity_config);
        precision_->configure_native(&*precision_gravity_, kp_, kd_, stiffness_limits_);
        gravity = 1.;
        friction = 0.;
        gravity_position_fraction_.fill(0.);
      }
      if (profile["actuation_mode"]) {
        const auto mode = profile["actuation_mode"].as<std::string>();
        if (mode != "mit" && mode != "firmware_position")
          throw std::invalid_argument("actuation_mode must be mit or firmware_position");
        firmware_position_control_ = mode == "firmware_position";
      }
      if (profile["firmware_speed_percent"])
        firmware_speed_percent_ = profile["firmware_speed_percent"].as<int>();
      if (profile["firmware_position_recover_unchanged_mode"])
        firmware_recover_unchanged_mode_ = profile["firmware_position_recover_unchanged_mode"].as<bool>();
      if (profile["firmware_position_recover_cpv_mode"])
        firmware_recover_cpv_mode_ = profile["firmware_position_recover_cpv_mode"].as<bool>();
      if (profile["firmware_cpv_extended_diagnostics"])
        firmware_cpv_extended_diagnostics_ = profile["firmware_cpv_extended_diagnostics"].as<bool>();
      if (profile["firmware_cpv_bounded_hold_adoption"])
        firmware_cpv_bounded_hold_adoption_ = profile["firmware_cpv_bounded_hold_adoption"].as<bool>();
      if (profile["firmware_cpv_hold_geometry"]) {
        const auto geometry = profile["firmware_cpv_hold_geometry"];
        const auto model_path = geometry["model_urdf"].as<std::string>();
        const auto offset = geometry["tool_offset"].as<std::vector<double>>();
        if (model_path.empty() || offset.size() != 3)
          throw std::invalid_argument("Explicit holding model and three tool coordinates required");
        firmware_hold_geometry_ = std::make_shared<const piper_x_driver::detail::JointHoldGeometry>(
          piper_x_driver::load_arm_chain_model(model_path), piper_x_driver::Vec3{{offset[0],offset[1],offset[2]}});
      }
      if (profile["firmware_position_bounded_hold_adoption"])
        firmware_bounded_hold_adoption_ = profile["firmware_position_bounded_hold_adoption"].as<bool>();
      if (profile["firmware_position_minimum_write_interval"])
        firmware_minimum_write_interval_ = profile["firmware_position_minimum_write_interval"].as<double>();
      if (profile["firmware_position_lead_limit"])
        firmware_lead_limit_ = profile["firmware_position_lead_limit"].as<double>();
      if (profile["firmware_position_integral"]) {
        const auto integral = profile["firmware_position_integral"];
        for (const auto & pair : {std::pair<const char *, double *>{"gain", &firmware_integral_gain_},
             {"limit", &firmware_integral_limit_}, {"rate", &firmware_integral_rate_},
             {"deadband", &firmware_integral_deadband_}})
          if (integral[pair.first]) *pair.second = integral[pair.first].as<double>();
      }
      if (profile["firmware_position_velocity_lead"]) {
        const auto lead = profile["firmware_position_velocity_lead"];
        for (const auto & pair : {std::pair<const char *, double *>{"horizon", &firmware_lead_horizon_},
             {"limit", &firmware_velocity_lead_limit_}, {"rate", &firmware_velocity_lead_rate_}})
          if (lead[pair.first]) *pair.second = lead[pair.first].as<double>();
        if (lead["axis_scale"]) {
          const auto scales=lead["axis_scale"].as<std::vector<double>>();
          if (scales.size()!=6) throw std::invalid_argument("Firmware lead axis scale requires six values");
          std::copy(scales.begin(),scales.end(),firmware_lead_axis_scale_.begin());
        }
        if (lead["low_speed_horizons"] || lead["low_speed"] || lead["high_speed"]) {
          if (!lead["low_speed_horizons"] || !lead["low_speed"] || !lead["high_speed"])
            throw std::invalid_argument("Firmware lead schedule requires six low horizons and both speed thresholds");
          const auto low = lead["low_speed_horizons"].as<std::vector<double>>();
          if (low.size() != 6) throw std::invalid_argument("Firmware lead schedule requires six low horizons");
          std::copy(low.begin(), low.end(), firmware_lead_low_horizons_.begin());
          firmware_lead_low_speed_ = lead["low_speed"].as<double>();
          firmware_lead_high_speed_ = lead["high_speed"].as<double>();
          firmware_lead_scheduled_ = true;
        }
        if (lead["acceleration_scale"] || lead["acceleration_filter"] || lead["acceleration_limit"]) {
          if (!lead["acceleration_scale"] || !lead["acceleration_filter"] || !lead["acceleration_limit"])
            throw std::invalid_argument("Firmware acceleration requires scale, filter and limit");
          firmware_acceleration_scale_ = lead["acceleration_scale"].as<double>();
          firmware_acceleration_filter_ = lead["acceleration_filter"].as<double>();
          firmware_acceleration_limit_ = lead["acceleration_limit"].as<double>();
        }
        if (lead["fast_horizons"] || lead["fast_low_speed"] || lead["fast_high_speed"]) {
          if (!lead["fast_horizons"] || !lead["fast_low_speed"] || !lead["fast_high_speed"])
            throw std::invalid_argument("Fast lead extension requires six horizons and both thresholds");
          const auto horizons=lead["fast_horizons"].as<std::vector<double>>();
          if (horizons.size()!=6) throw std::invalid_argument("Fast lead extension requires six horizons");
          std::copy(horizons.begin(),horizons.end(),firmware_fast_horizons_.begin());
          firmware_fast_low_speed_=lead["fast_low_speed"].as<double>();
          firmware_fast_high_speed_=lead["fast_high_speed"].as<double>();
          firmware_fast_lead_=true;
        }
      }
      if(profile["firmware_position_dither"]) {
        const auto dither=profile["firmware_position_dither"];
        if(!dither["amplitudes"] || !dither["frequency"] || !dither["velocity_scale"])
          throw std::invalid_argument("Firmware position dither requires amplitudes, frequency and velocity_scale");
        const auto amplitudes=dither["amplitudes"].as<std::vector<double>>();
        if(amplitudes.size()!=6) throw std::invalid_argument("Firmware position dither requires six amplitudes");
        std::copy(amplitudes.begin(),amplitudes.end(),firmware_dither_amplitudes_.begin());
        firmware_dither_frequency_=dither["frequency"].as<double>();
        firmware_dither_velocity_scale_=dither["velocity_scale"].as<double>();
        firmware_dither_enabled_=true;
      }
      if(profile["firmware_position_spatial"]) {
        const auto spatial=profile["firmware_position_spatial"];
        const auto source=spatial["phase_source"] ? spatial["phase_source"].as<std::string>() : "motor";
        if(source!="motor" && source!="reference")
          throw std::invalid_argument("Firmware spatial phase_source must be motor or reference");
        firmware_spatial_reference_=source=="reference";
        for(const auto & pair : {std::pair<const char *,Vec *>{"amplitudes",&firmware_spatial_amplitudes_},
            {"periods",&firmware_spatial_periods_},{"phases",&firmware_spatial_phases_},{"origins",&firmware_spatial_origins_}}) {
          if(!spatial[pair.first]) throw std::invalid_argument("Firmware spatial requires all six-axis arrays");
          const auto values=spatial[pair.first].as<std::vector<double>>();
          if(values.size()!=6) throw std::invalid_argument("Firmware spatial requires six-axis arrays");
          std::copy(values.begin(),values.end(),pair.second->begin());
        }
        if(spatial["negative_amplitudes"] || spatial["negative_phases"]) {
          if(!firmware_spatial_reference_ || !spatial["negative_amplitudes"] || !spatial["negative_phases"])
            throw std::invalid_argument("Directional spatial requires reference phase and both negative arrays");
          for(const auto & pair : {std::pair<const char *,Vec *>{"negative_amplitudes",&firmware_spatial_negative_amplitudes_},
              {"negative_phases",&firmware_spatial_negative_phases_}}) {
            const auto values=spatial[pair.first].as<std::vector<double>>();
            if(values.size()!=6) throw std::invalid_argument("Directional spatial requires six-axis arrays");
            std::copy(values.begin(),values.end(),pair.second->begin());
          }
          for(double amplitude : firmware_spatial_negative_amplitudes_)
            if(!std::isfinite(amplitude) || amplitude<0.) throw std::invalid_argument("Invalid directional spatial amplitude");
          firmware_spatial_directional_=true;
        }
        if(!spatial["velocity_scale"] || !spatial["filter"])
          throw std::invalid_argument("Firmware spatial requires velocity_scale and filter");
        firmware_spatial_velocity_scale_=spatial["velocity_scale"].as<double>();
        firmware_spatial_filter_=spatial["filter"].as<double>();
        firmware_spatial_enabled_=true;
      }
      if (profile["firmware_position_friction"]) {
        const auto friction = profile["firmware_position_friction"];
        if (!friction["amplitudes"] || !friction["velocity_scale"])
          throw std::invalid_argument("Firmware friction requires six amplitudes and velocity_scale");
        const auto amplitudes=friction["amplitudes"].as<std::vector<double>>();
        if (amplitudes.size()!=6) throw std::invalid_argument("Firmware friction requires six amplitudes");
        std::copy(amplitudes.begin(),amplitudes.end(),firmware_friction_amplitudes_.begin());
        firmware_friction_velocity_scale_=friction["velocity_scale"].as<double>();
        firmware_friction_position_enabled_=true;
      }
      if (profile["firmware_position_feedback"]) {
        const auto feedback=profile["firmware_position_feedback"];
        if (!feedback["gain"] || !feedback["filter"] || !feedback["limit"])
          throw std::invalid_argument("Firmware position feedback requires gain, filter and limit");
        firmware_feedback_gain_=feedback["gain"].as<double>();
        firmware_feedback_filter_=feedback["filter"].as<double>();
        firmware_feedback_limit_=feedback["limit"].as<double>();
        if (feedback["reference_at_motor_time"])
          firmware_feedback_at_motor_time_=feedback["reference_at_motor_time"].as<bool>();
        if (feedback["velocity_gain_s"]) {
          const auto values=feedback["velocity_gain_s"].as<std::vector<double>>();
          if (values.size()!=6) throw std::invalid_argument("Firmware velocity feedback requires six gains");
          std::copy(values.begin(),values.end(),firmware_feedback_velocity_gain_.begin());
        }
      }
      if (profile["firmware_position_response"]) {
        const auto response = profile["firmware_position_response"].as<std::string>();
        if (response != "planned" && response != "direct" && response != "cpv")
          throw std::invalid_argument("firmware_position_response must be planned, direct or cpv");
        firmware_direct_response_ = response == "direct";
        firmware_cpv_response_ = response == "cpv";
      }
      for (const auto & pair : {std::pair<const char *, Vec *>{"kp", &kp_}, {"kd", &kd_},
          {"stiffness_limits", &stiffness_limits_}}) {
        if (profile[pair.first]) {
          auto values = profile[pair.first].as<std::vector<double>>();
          if (values.size() != 6) throw std::invalid_argument("Control gains require six values");
          std::copy(values.begin(), values.end(), pair.second->begin());
        }
      }
      if (profile["tracking"]) throw std::invalid_argument("Legacy tracking profiles are not ros2_control hardware profiles");
      if (profile["friction_scale"]) friction = profile["friction_scale"].as<double>();
      if (profile["gravity_scale"]) gravity = profile["gravity_scale"].as<double>();
      if (profile["gravity_position_fraction"]) {
        const auto values = profile["gravity_position_fraction"].as<std::vector<double>>();
        if (values.size() != 6 || std::any_of(values.begin(), values.end(), [](double v) {
            return !std::isfinite(v) || v < 0. || v > 1.; }))
          throw std::invalid_argument("Gravity position allocation requires six finite fractions in [0, 1]");
        std::copy(values.begin(), values.end(), gravity_position_fraction_.begin());
      }
      if (profile["velocity_feedforward_scale"]) {
        velocity_feedforward_scale_ = profile["velocity_feedforward_scale"].as<double>();
      }
      if (profile["velocity_feedforward_joint_scale"]) {
        const auto values = profile["velocity_feedforward_joint_scale"].as<std::vector<double>>();
        if (values.size() != 6) throw std::invalid_argument("Velocity feedforward joint scale requires six values in [0, 1]");
        for (size_t i = 0; i < 6; ++i) {
          if (!std::isfinite(values[i]) || values[i] < 0. || values[i] > 1.)
            throw std::invalid_argument("Velocity feedforward joint scale requires six values in [0, 1]");
          velocity_feedforward_joint_scale_[i] = values[i];
        }
      }
      if (profile["motion_friction_scale"]) {
        motion_friction_scale_ = profile["motion_friction_scale"].as<double>();
      }
      if (profile["motion_friction_target_velocity"]) {
        motion_friction_target_velocity_ = profile["motion_friction_target_velocity"].as<bool>();
      }
      if (profile["motion_spatial_torque"]) {
        const auto spatial = profile["motion_spatial_torque"];
        if (!spatial["phase_source"] || spatial["phase_source"].as<std::string>() != "reference")
          throw std::invalid_argument("Spatial torque requires explicit nominal reference phase");
        for (const auto & pair : {std::pair<const char *, Vec *>{"amplitudes", &motion_spatial_amplitudes_},
             {"periods", &motion_spatial_periods_}, {"phases", &motion_spatial_phases_},
             {"origins", &motion_spatial_origins_}, {"torque_rates", &motion_spatial_rates_}}) {
          const auto values = spatial[pair.first].as<std::vector<double>>();
          if (values.size() != 6) throw std::invalid_argument("Spatial torque requires six axes");
          std::copy(values.begin(), values.end(), pair.second->begin());
        }
        motion_spatial_velocity_scale_ = spatial["velocity_scale"].as<double>();
        motion_spatial_filter_ = spatial["filter"].as<double>();
        if (spatial["j3_motor_phase"]) {
          const auto motor = spatial["j3_motor_phase"];
          if (!motor.IsMap() || motor.size() != 1 || !motor["maximum_source_age"] ||
              motion_spatial_amplitudes_[2] <= 0.)
            throw std::invalid_argument("J3 motor spatial phase requires age and nonzero J3 amplitude");
          motion_spatial_j3_maximum_age_ = motor["maximum_source_age"].as<double>();
          MotionSpatialTorque::validate_motor_phase(motion_spatial_j3_maximum_age_, 2);
          motion_spatial_j3_motor_phase_ = true;
        }
        if (spatial["j4_motor_phase"]) {
          const auto motor = spatial["j4_motor_phase"];
          if (!motor.IsMap() || motor.size() != 1 || !motor["maximum_source_age"] ||
              motion_spatial_amplitudes_[3] <= 0.)
            throw std::invalid_argument("J4 motor spatial phase requires age and nonzero J4 amplitude");
          motion_spatial_j4_maximum_age_ = motor["maximum_source_age"].as<double>();
          MotionSpatialTorque::validate_motor_phase(motion_spatial_j4_maximum_age_, 3);
          motion_spatial_j4_motor_phase_ = true;
        }
        motion_spatial_j3_filter_ = spatial["j3_filter"] ? spatial["j3_filter"].as<double>() : motion_spatial_filter_;
        if (spatial["j3_filter"] && motion_spatial_amplitudes_[2] == 0.)
          throw std::invalid_argument("J3 spatial filter override requires nonzero J3 amplitude");
        if (spatial["j3_phase_lead_filter_fraction"]) {
          motion_spatial_j3_phase_lead_fraction_ = spatial["j3_phase_lead_filter_fraction"].as<double>();
          MotionSpatialTorque::validate_phase_lead(motion_spatial_j3_phase_lead_fraction_, 2);
          if (motion_spatial_amplitudes_[2] == 0.)
            throw std::invalid_argument("J3 spatial phase lead requires nonzero J3 amplitude");
        }
        if (motion_spatial_j3_motor_phase_ && motion_spatial_j3_phase_lead_fraction_ != 0.)
          throw std::invalid_argument("Measured J3 spatial phase cannot combine nominal filter phase lead");
        if (spatial["j3_velocity_taper"]) {
          const auto taper = spatial["j3_velocity_taper"];
          if (!taper.IsMap() || taper.size() != 2 || !taper["full_below"] || !taper["zero_above"])
            throw std::invalid_argument("J3 spatial taper requires full_below and zero_above");
          motion_spatial_j3_full_below_ = taper["full_below"].as<double>();
          motion_spatial_j3_zero_above_ = taper["zero_above"].as<double>();
          MotionSpatialTorque::validate_velocity_taper(motion_spatial_j3_full_below_, motion_spatial_j3_zero_above_);
          if (motion_spatial_j3_zero_above_ == 0. || motion_spatial_amplitudes_[2] == 0.)
            throw std::invalid_argument("J3 spatial taper requires a nonzero J3 amplitude and thresholds");
        }
        for (size_t i=0;i<6;++i) MotionSpatialTorque::validate(motion_spatial_amplitudes_[i],
          motion_spatial_periods_[i],motion_spatial_phases_[i],motion_spatial_origins_[i],
          motion_spatial_velocity_scale_,i == 2 ? motion_spatial_j3_filter_ : motion_spatial_filter_,motion_spatial_rates_[i],i);
        motion_spatial_torque_enabled_ = true;
      }
      if (profile["fixed_target_torque_probe"]) {
        const auto probe=profile["fixed_target_torque_probe"];
        const bool legacy = probe.IsMap() && static_cast<bool>(probe["j4_amplitude_nm"]);
        const bool selected = probe.IsMap() && probe["joint"] && probe["amplitude_nm"];
        if (legacy == selected || probe.size() !=
            (legacy ? 1u : 2u) + (probe["waveform"] ? 1u : 0u) + (probe["input_route"] ? 1u : 0u))
          throw std::invalid_argument("Fixed target torque probe requires legacy j4_amplitude_nm or joint/amplitude_nm, plus optional waveform/input_route");
        if (selected) {
          const int joint = probe["joint"].as<int>();
          if (joint != 3 && joint != 4) throw std::invalid_argument("Fixed target torque probe joint must be 3 or 4");
          fixed_target_torque_probe_joint_ = static_cast<size_t>(joint - 1);
        }
        const auto waveform=probe["waveform"] ? probe["waveform"].as<std::string>() : "signed_quintic";
        if (waveform=="sine_3_5_7") fixed_target_torque_probe_waveform_=FixedTargetTorqueProbe::Waveform::Sine357;
        else if (waveform=="sine_7_10_12") fixed_target_torque_probe_waveform_=FixedTargetTorqueProbe::Waveform::Sine71012;
        else if (waveform=="sine3_amplitude_ladder") fixed_target_torque_probe_waveform_=FixedTargetTorqueProbe::Waveform::Sine3AmplitudeLadder;
        else if (waveform=="sine_1_2_4") fixed_target_torque_probe_waveform_=FixedTargetTorqueProbe::Waveform::Sine124;
        else if (waveform=="signed_quintic_carrier40") fixed_target_torque_probe_waveform_=FixedTargetTorqueProbe::Waveform::SignedQuinticCarrier40;
        else if (waveform=="signed_quintic_carrier40_strong") fixed_target_torque_probe_waveform_=FixedTargetTorqueProbe::Waveform::SignedQuinticCarrier40Strong;
        else if (waveform=="signed_quintic_carrier20") fixed_target_torque_probe_waveform_=FixedTargetTorqueProbe::Waveform::SignedQuinticCarrier20;
        else if (waveform!="signed_quintic") throw std::invalid_argument("Unknown fixed target torque probe waveform");
        fixed_target_torque_probe_amplitude_=probe[legacy ? "j4_amplitude_nm" : "amplitude_nm"].as<double>();
        FixedTargetTorqueProbe::validate(fixed_target_torque_probe_amplitude_,
          fixed_target_torque_probe_joint_, fixed_target_torque_probe_waveform_);
        const auto route=probe["input_route"] ? probe["input_route"].as<std::string>() : "torque";
        if (route != "torque" && route != "position")
          throw std::invalid_argument("Unknown fixed target probe input route");
        fixed_target_torque_probe_position_route_=route == "position";
        if (fixed_target_torque_probe_position_route_) {
          if (fixed_target_torque_probe_joint_ != 3 ||
              fixed_target_torque_probe_waveform_ != FixedTargetTorqueProbe::Waveform::Sine71012)
            throw std::invalid_argument("Fixed position route requires J4 finite7/10/12Hz waveform");
          Vec force{};force[3]=fixed_target_torque_probe_amplitude_;
          FixedTargetTorqueProbe::equivalent_position_offset(force,kp_);
        }
        fixed_target_torque_probe_enabled_=true;
      }
      if (profile["reference_torque_dither"]) {
        const auto dither=profile["reference_torque_dither"];
        if (!dither.IsMap() || dither.size()!=5 || !dither["amplitudes"] ||
            !dither["frequency"] || !dither["velocity_scale"] ||
            !dither["onset_time"] || !dither["torque_rate"])
          throw std::invalid_argument("Reference torque dither requires five explicit configuration fields");
        const auto values=dither["amplitudes"].as<std::vector<double>>();
        if (values.size()!=6) throw std::invalid_argument("Reference torque dither requires six amplitudes");
        std::copy(values.begin(),values.end(),reference_dither_amplitudes_.begin());
        reference_dither_frequency_=dither["frequency"].as<double>();
        reference_dither_velocity_scale_=dither["velocity_scale"].as<double>();
        reference_dither_onset_time_=dither["onset_time"].as<double>();
        reference_dither_rate_=dither["torque_rate"].as<double>();
        for (double amplitude : reference_dither_amplitudes_)
          ReferenceTorqueDither::validate(amplitude,reference_dither_frequency_,
            reference_dither_velocity_scale_,reference_dither_onset_time_,reference_dither_rate_);
        reference_torque_dither_enabled_=true;
      }
      if (profile["zero_velocity_bias_scale"]) {
        zero_velocity_bias_scale_ = profile["zero_velocity_bias_scale"].as<double>();
      }
      if (profile["motion_friction_velocity_margin"]) {
        const auto values = profile["motion_friction_velocity_margin"].as<std::vector<double>>();
        if (values.size() != 6) throw std::invalid_argument("Motion friction velocity margins require six values");
        std::copy(values.begin(), values.end(), motion_friction_velocity_margin_.begin());
        piper_x_driver::validate_reference_friction_velocity_margin(motion_friction_velocity_margin_);
        motion_friction_velocity_attenuation_ = std::any_of(values.begin(), values.end(), [](double v) { return v > 0.; });
      }
      if (profile["position_quantization_compensation_scale"]) {
        position_quantization_compensation_scale_ =
          profile["position_quantization_compensation_scale"].as<double>();
      }
      if (profile["position_quantization_compensation_axes"]) {
        const auto axes = profile["position_quantization_compensation_axes"];
        if (!axes.IsSequence() || axes.size() != 6 || position_quantization_compensation_scale_ <= 0.)
          throw std::invalid_argument("Position quantization axes require six booleans and positive scale");
        position_quantization_compensation_mask_ = 0;
        for (unsigned i = 0; i < 6; ++i)
          if (axes[i].as<bool>()) position_quantization_compensation_mask_ |= 1u << i;
        if (position_quantization_compensation_mask_ == 0)
          throw std::invalid_argument("Position quantization axes require at least one selected joint");
      }
      if (profile["direct_analytic_velocity"])
        direct_analytic_velocity_ = profile["direct_analytic_velocity"].as<bool>();
      if (profile["position_integral"]) {
        const auto integral = profile["position_integral"];
        for (const auto & pair : {std::pair<const char *, Vec *>{"gain", &integral_gain_},
             {"torque_limit", &integral_limit_}, {"torque_rate", &integral_rate_}}) {
          const auto values = integral[pair.first].as<std::vector<double>>();
          if (values.size() != 6) throw std::invalid_argument("Integral settings require six axes");
          std::copy(values.begin(), values.end(), pair.second->begin());
        }
        if (integral["reference_at_motor_time"]) {
          const auto axes = integral["reference_at_motor_time"];
          if (!axes.IsSequence() || axes.size() != 6)
            throw std::invalid_argument("Integral reference alignment requires six booleans");
          for (size_t i=0; i<6; ++i) {
            integral_reference_at_motor_time_[i] = axes[i].as<bool>();
            if (integral_reference_at_motor_time_[i] &&
                (integral_gain_[i] <= 0. || !velocity_interface_available_ || firmware_position_control_))
              throw std::invalid_argument("Integral reference alignment requires positive gain and analytic MIT interface");
          }
        }
        for (size_t i = 0; i < 6; ++i) {
          if (!std::isfinite(integral_gain_[i]) || integral_gain_[i] < 0. || integral_gain_[i] > 500. ||
              !std::isfinite(integral_limit_[i]) || integral_limit_[i] < 0. || integral_limit_[i] > 5. ||
              !std::isfinite(integral_rate_[i]) || integral_rate_[i] < 0. || integral_rate_[i] > 10. ||
              (integral_gain_[i] > 0. && (integral_limit_[i] <= 0. || integral_rate_[i] <= 0. || max_velocity_ <= 0.))) {
            throw std::invalid_argument("Invalid bounded position integral configuration");
          }
        }
      }
      if (profile["reference_dynamics"]) {
        const auto dynamics = profile["reference_dynamics"];
        if (firmware_position_control_ || direct_analytic_velocity_ || !velocity_interface_available_ ||
            max_velocity_<=0. || max_velocity_>3.)
          throw std::invalid_argument("Reference dynamics requires bounded analytic MIT torque interface");
        ReferenceDynamics::Configuration cfg;
        cfg.scale=dynamics["scale"].as<double>();
        cfg.filter_time=dynamics["acceleration_filter_time"].as<double>();
        cfg.acceleration_limit=dynamics["acceleration_limit"].as<double>();
        if(dynamics["additional_joint_inertia"]) {
          const auto x=dynamics["additional_joint_inertia"].as<std::vector<double>>();
          if(x.size()!=6)throw std::invalid_argument("Reference dynamics requires six additional joint inertias");
          std::copy(x.begin(),x.end(),cfg.additional_joint_inertia.begin());
        }
        for(const auto & item:{std::pair<const char *,Vec *>{"torque_limit",&cfg.torque_limit},
                              {"torque_rate",&cfg.torque_rate}}) {
          const auto x=dynamics[item.first].as<std::vector<double>>();
          if(x.size()!=6)throw std::invalid_argument("Reference dynamics requires six-axis limits");
          std::copy(x.begin(),x.end(),item.second->begin());
        }
        piper_x_driver::RigidBody payload;
        payload.mass_kg=dynamics["payload_mass"].as<double>();
        const auto center=dynamics["payload_com"].as<std::vector<double>>();
        const auto inertia=dynamics["payload_inertia"].as<std::vector<double>>();
        if(center.size()!=3 || inertia.size()!=6)
          throw std::invalid_argument("Reference dynamics requires COM xyz and inertia xx,xy,xz,yy,yz,zz");
        std::copy(center.begin(),center.end(),payload.com_m.begin());
        payload.inertia={{{inertia[0],inertia[1],inertia[2]},
                          {inertia[1],inertia[3],inertia[4]},
                          {inertia[2],inertia[4],inertia[5]}}};
        reference_dynamics_=std::make_unique<ReferenceDynamics>(
          piper_x_driver::load_arm_chain_model(dynamics["model_urdf"].as<std::string>()),payload,cfg);
      }
      if (profile["joint_velocity_feedback"]) {
        const auto feedback = profile["joint_velocity_feedback"];
        if (firmware_position_control_ || direct_analytic_velocity_ || !velocity_interface_available_ ||
            max_velocity_ <= 0. || max_velocity_ > 3.)
          throw std::invalid_argument("Joint velocity feedback requires bounded analytic MIT torque interface");
        const auto gains = feedback["gain"].as<std::vector<double>>();
        const auto limits = feedback["torque_limit"].as<std::vector<double>>();
        const auto rates = feedback["torque_rate"].as<std::vector<double>>();
        if (gains.size()!=6 || limits.size()!=6 || rates.size()!=6)
          throw std::invalid_argument("Joint velocity feedback requires six axes");
        const double filter = feedback["filter_time"].as<double>();
        const double age = feedback["maximum_source_age"].as<double>();
        for (size_t i=0; i<6; ++i) {
          joint_velocity_feedback_config_[i] = {gains[i], limits[i], rates[i], filter, age};
          if (i==3 && feedback["j4_phase_lead"]) {
            const auto lead=feedback["j4_phase_lead"];
            if (!lead.IsMap() || lead.size()!=2 || !lead["zero_time"] || !lead["pole_time"])
              throw std::invalid_argument("Joint velocity feedback phase lead requires zero_time and pole_time");
            joint_velocity_feedback_config_[i].lead_zero_time=lead["zero_time"].as<double>();
            joint_velocity_feedback_config_[i].lead_pole_time=lead["pole_time"].as<double>();
          }
          JointVelocityFeedback::validate(joint_velocity_feedback_config_[i]);
          joint_velocity_feedback_enabled_ |= gains[i]>0.;
        }
      }
      if (profile["velocity_lead"]) {
        const auto lead = profile["velocity_lead"];
        for (const auto & pair : {std::pair<const char *, Vec *>{"horizon", &lead_horizon_},
             {"torque_limit", &lead_limit_}, {"torque_rate", &lead_rate_}}) {
          const auto values = lead[pair.first].as<std::vector<double>>();
          if (values.size() != 6) throw std::invalid_argument("Velocity lead requires six axes");
          std::copy(values.begin(), values.end(), pair.second->begin());
        }
        for (size_t i = 0; i < 6; ++i) {
          if (!std::isfinite(lead_horizon_[i]) || lead_horizon_[i] < 0. || lead_horizon_[i] > .02 ||
              !std::isfinite(lead_limit_[i]) || lead_limit_[i] < 0. || lead_limit_[i] > 2. ||
              !std::isfinite(lead_rate_[i]) || lead_rate_[i] < 0. || lead_rate_[i] > 10. ||
              (lead_horizon_[i] > 0. && (lead_limit_[i] <= 0. || lead_rate_[i] <= 0. ||
                max_velocity_ <= 0. || max_velocity_ > 3. || !velocity_interface_available_))) {
            throw std::invalid_argument("Invalid bounded analytic velocity lead configuration");
          }
        }
      }
      if (profile["cartesian_position_feedback"]) {
        const auto feedback = profile["cartesian_position_feedback"];
        CartesianPositionFeedback::Configuration cfg;
        cfg.stiffness = feedback["stiffness"].as<double>();
        if (feedback["damping_source"]) {
          const auto source = feedback["damping_source"].as<std::string>();
          if (source != "motor_velocity" && source != "filtered_error")
            throw std::invalid_argument("Cartesian damping source must be motor_velocity or filtered_error");
          cfg.damping_from_error = source == "filtered_error";
        }
        if (feedback["reference_at_motor_time"])
          reference_at_motor_time_ = feedback["reference_at_motor_time"].as<bool>();
        if (reference_at_motor_time_ && (cfg.stiffness <= 0. || cfg.damping_from_error))
          throw std::invalid_argument("Source-time Cartesian reference requires positive stiffness and motor_velocity damping");
        const auto tool = feedback["tool_offset"].as<std::vector<double>>();
        if (tool.size() != 3) throw std::invalid_argument("Cartesian feedback tool offset requires three values");
        std::copy(tool.begin(), tool.end(), cfg.tool_offset.begin());
        for (const auto & pair : {std::pair<const char *, double *>{"damping", &cfg.damping}, {"deadband", &cfg.deadband},
             {"force_limit", &cfg.force_limit}, {"filter_time", &cfg.filter_time},
             {"velocity_filter_time", &cfg.velocity_filter_time}, {"error_limit", &cfg.error_limit},
             {"reference_hold_delay", &cfg.reference_hold_delay}}) {
          if (feedback[pair.first]) *pair.second = feedback[pair.first].as<double>();
        }
        for (const auto & pair : {std::pair<const char *, Vec *>{"torque_limit", &cfg.torque_limit},
             {"torque_rate", &cfg.torque_rate}}) {
          if (!feedback[pair.first]) continue;
          const auto values = feedback[pair.first].as<std::vector<double>>();
          if (values.size() != 6) throw std::invalid_argument("Cartesian feedback torque settings require six axes");
          std::copy(values.begin(), values.end(), pair.second->begin());
        }
        if (cfg.stiffness > 0. && (max_velocity_ <= 0. || max_velocity_ > 3. || !velocity_interface_available_))
          throw std::invalid_argument("Cartesian feedback requires analytic velocity interfaces and max_velocity in (0, 3]");
        const auto model_path = feedback["model_urdf"].as<std::string>();
        if (model_path.empty()) throw std::invalid_argument("Explicit Cartesian feedback model URDF required");
        cartesian_feedback_ = std::make_unique<CartesianPositionFeedback>(
          piper_x_driver::load_arm_chain_model(model_path), cfg);
      }
      if (profile["freedrive_damping"]) {
        const auto values = profile["freedrive_damping"].as<std::vector<double>>();
        if (values.size() != 6) throw std::invalid_argument("Freedrive damping requires six values");
        Vec damping;
        std::copy(values.begin(), values.end(), damping.begin());
        freedrive_damping = damping;
      }
    }
    freedrive_kd_ = freedrive_damping.value_or(kd_);
    if (firmware_position_control_ && std::any_of(gravity_position_fraction_.begin(),
        gravity_position_fraction_.end(), [](double v) { return v != 1.; }))
      throw std::invalid_argument("Gravity position allocation requires MIT control");
    if (fixed_target_torque_probe_enabled_) {
      const auto nonzero=[](const Vec & v) { return std::any_of(v.begin(),v.end(),[](double x){return x!=0.;}); };
      // Narrow, finite closed-loop identification counterpart. All other
      // correction prohibitions remain; this does not enable a waveform on
      // startup or claim general motion accuracy.
      bool bounded_probe_feedback=joint_velocity_feedback_enabled_ &&
        fixed_target_torque_probe_joint_==3 && !fixed_target_torque_probe_position_route_ &&
        fixed_target_torque_probe_waveform_==FixedTargetTorqueProbe::Waveform::Sine71012 &&
        fixed_target_torque_probe_amplitude_==.2 && kp_[3]==96. && kd_[3]==1.5;
      for (size_t i=0; i<6; ++i) {
        const auto & c=joint_velocity_feedback_config_[i];
        bounded_probe_feedback &= i==3 ?
          c.gain==.2 && c.limit==.08 && c.rate==10. && c.filter_time==.003 &&
          c.maximum_age==.012 && c.lead_zero_time==.03 && c.lead_pole_time==.005 :
          c.gain==0. && c.limit==0. && c.rate==0. && c.lead_zero_time==0. && c.lead_pole_time==0.;
      }
      if (firmware_position_control_ || !velocity_interface_available_ || max_velocity_<=0. || max_velocity_>.5 ||
          friction!=0. || motion_friction_scale_!=0. || motion_spatial_torque_enabled_ ||
          reference_torque_dither_enabled_ || cartesian_feedback_ || reference_dynamics_ ||
          (joint_velocity_feedback_enabled_ && !bounded_probe_feedback) || nonzero(integral_gain_) || nonzero(lead_horizon_) ||
          velocity_feedforward_scale_!=0. || zero_velocity_bias_scale_!=0. ||
          position_quantization_compensation_scale_!=0. || direct_analytic_velocity_)
        throw std::invalid_argument("Fixed target torque probe requires isolated MIT analytic profile without motion corrections");
    }

    if (reference_torque_dither_enabled_ && (firmware_position_control_ || !velocity_interface_available_ ||
        max_velocity_ <= 0. || max_velocity_ > 3.))
      throw std::invalid_argument("Reference torque dither requires MIT and bounded analytic velocity interface");
    if (motion_spatial_torque_enabled_ && (firmware_position_control_ || !velocity_interface_available_ ||
        max_velocity_ <= 0. || max_velocity_ > 3.))
      throw std::invalid_argument("Spatial torque requires MIT and bounded analytic velocity interface");
    if (firmware_recover_unchanged_mode_ && (!firmware_position_control_ || firmware_direct_response_ || firmware_cpv_response_))
      throw std::invalid_argument("Unchanged-mode recovery requires planned firmware position control");
    if (firmware_bounded_hold_adoption_ && (!firmware_position_control_ || firmware_direct_response_ || firmware_cpv_response_))
      throw std::invalid_argument("Bounded J adoption requires planned firmware position control");
    if (firmware_cpv_bounded_hold_adoption_ && (!firmware_position_control_ || !firmware_cpv_response_))
      throw std::invalid_argument("Bounded CPV adoption requires CPV position control");
    if (firmware_cpv_bounded_hold_adoption_ != static_cast<bool>(firmware_hold_geometry_))
      throw std::invalid_argument("Bounded CPV adoption requires explicit holding geometry and matching opt-in");
    if (firmware_recover_cpv_mode_ && (!firmware_position_control_ || firmware_direct_response_ || firmware_cpv_response_))
      throw std::invalid_argument("CPV recovery requires planned firmware position control");
    if (firmware_cpv_extended_diagnostics_ && (!firmware_position_control_ || !firmware_cpv_response_ ||
        !firmware_cpv_bounded_hold_adoption_ || !firmware_hold_geometry_))
      throw std::invalid_argument("Extended CPV diagnostics requires explicit CPV holding geometry and bounded adoption");
    validate_firmware_write_interval(firmware_minimum_write_interval_, firmware_cpv_extended_diagnostics_);
    if (firmware_lead_scheduled_) {
      if (!firmware_cpv_extended_diagnostics_)
        throw std::invalid_argument("Firmware lead schedule requires explicit extended CPV diagnostics");
      for (double low : firmware_lead_low_horizons_)
        scheduled_firmware_lead_horizon(0., firmware_lead_horizon_, low,
          firmware_lead_low_speed_, firmware_lead_high_speed_);
    }
    for (double scale : firmware_lead_axis_scale_) {
      scaled_firmware_lead_horizon(.075,scale);
      if (scale!=1. && !firmware_cpv_extended_diagnostics_)
        throw std::invalid_argument("Firmware lead axis attenuation requires extended CPV diagnostics");
    }
    if (firmware_fast_lead_) {
      if (!firmware_cpv_extended_diagnostics_ || !firmware_lead_scheduled_ ||
          firmware_fast_low_speed_<firmware_lead_high_speed_ || max_velocity_>.4)
        throw std::invalid_argument("Fast lead extension requires extended CPV, separated schedule bands and velocity <= 0.4");
      for (double high : firmware_fast_horizons_)
        scheduled_firmware_lead_horizon(0.,high,firmware_lead_horizon_,
          firmware_fast_low_speed_,firmware_fast_high_speed_,.075);
    }
    if (!std::isfinite(firmware_acceleration_scale_) || firmware_acceleration_scale_ < 0. ||
        firmware_acceleration_scale_ > 1. || !std::isfinite(firmware_acceleration_filter_) ||
        firmware_acceleration_filter_ < .005 || firmware_acceleration_filter_ > .1 ||
        !std::isfinite(firmware_acceleration_limit_) || firmware_acceleration_limit_ <= 0. ||
        firmware_acceleration_limit_ > 2.5 || (firmware_acceleration_scale_ > 0. &&
          (!firmware_cpv_extended_diagnostics_ || firmware_lead_horizon_ <= 0.)))
      throw std::invalid_argument("Invalid bounded firmware acceleration configuration");
    const double cpv_velocity_cap = firmware_cpv_extended_diagnostics_ ? .6 : .1;
    FirmwarePositionFeedback feedback_validator;
    for (double velocity_gain : firmware_feedback_velocity_gain_)
      feedback_validator.update(0.,.005,firmware_feedback_gain_,firmware_feedback_filter_,firmware_feedback_limit_,firmware_feedback_at_motor_time_,0.,velocity_gain);
    if (firmware_feedback_gain_ > 0. &&
        (!firmware_cpv_response_ || !firmware_cpv_extended_diagnostics_ || firmware_lead_horizon_ <= 0.))
      throw std::invalid_argument("Position feedback requires explicit extended CPV and a bounded position offset budget");
    if (firmware_feedback_at_motor_time_ && (!firmware_cpv_response_ ||
        !firmware_cpv_extended_diagnostics_ || !velocity_interface_available_ || firmware_feedback_gain_<=0.))
      throw std::invalid_argument("Source-time position feedback requires extended CPV, analytic velocity and positive feedback gain");
    if(firmware_dither_enabled_) {
      if(!firmware_cpv_extended_diagnostics_ || !firmware_cpv_response_ ||
          firmware_lead_horizon_<=0. || !velocity_interface_available_)
        throw std::invalid_argument("Firmware position dither requires extended CPV, analytic velocity and bounded offset budget");
      for(double amplitude : firmware_dither_amplitudes_) {
        FirmwarePositionDither validator;
        validator.update(0.,.005,amplitude,firmware_dither_frequency_,firmware_dither_velocity_scale_);
      }
    }
    if(firmware_spatial_enabled_) {
      if(!firmware_cpv_extended_diagnostics_ || !firmware_cpv_response_ ||
          firmware_lead_horizon_<=0. || !velocity_interface_available_)
        throw std::invalid_argument("Firmware spatial requires extended CPV, analytic velocity and bounded offset budget");
      for(size_t i=0;i<6;++i) {
        FirmwareSpatialPositionFeedforward validator;
        validator.update(0.,0.,.005,firmware_spatial_amplitudes_[i],firmware_spatial_periods_[i],
          firmware_spatial_phases_[i],firmware_spatial_origins_[i],firmware_spatial_velocity_scale_,firmware_spatial_filter_,
          firmware_spatial_negative_amplitudes_[i],firmware_spatial_negative_phases_[i]);
      }
    }
    if (firmware_friction_position_enabled_) {
      if (!firmware_cpv_extended_diagnostics_ || !firmware_cpv_response_ ||
          firmware_lead_horizon_<=0. || !velocity_interface_available_)
        throw std::invalid_argument("Firmware friction requires extended CPV, analytic velocity and bounded offset budget");
      for (double amplitude : firmware_friction_amplitudes_)
        firmware_friction_position_request(0.,amplitude,firmware_friction_velocity_scale_);
    }
    const double cpv_motor_lead_cap = firmware_cpv_extended_diagnostics_ ? .035 : .005;
    const double cpv_velocity_lead_cap = firmware_fast_lead_ ? .03 : firmware_cpv_extended_diagnostics_ ? .023 : .003;
    const double cpv_velocity_lead_horizon_cap = firmware_cpv_extended_diagnostics_ ? .05 : .02;
    const double cpv_velocity_lead_rate_cap = firmware_cpv_extended_diagnostics_ ? .1 : .05;
    if (firmware_cpv_response_ && (!firmware_position_control_ || max_velocity_ > cpv_velocity_cap ||
        firmware_speed_percent_ != 1 || firmware_lead_limit_ > cpv_motor_lead_cap ||
        firmware_integral_gain_ != 0. || (firmware_lead_horizon_ > 0. &&
          (firmware_lead_horizon_ > cpv_velocity_lead_horizon_cap || firmware_velocity_lead_limit_ > cpv_velocity_lead_cap ||
           firmware_velocity_lead_rate_ > cpv_velocity_lead_rate_cap))))
      throw std::invalid_argument("Experimental CPV requires firmware position, speed placeholder 1, no outer integral, velocity lead horizon <= 0.02 s locally or <= 0.05 s with explicit extended diagnostics, and bounded velocity/lead");
    if (firmware_speed_percent_ < 1 || firmware_speed_percent_ > (firmware_direct_response_ ? 5 : 20))
      throw std::invalid_argument("firmware_speed_percent must be in 1..20 for planned J, 1..5 for direct JS");
    const double motor_lead_cap = firmware_cpv_extended_diagnostics_ ? .035 : .02;
    if (!std::isfinite(firmware_lead_limit_) || firmware_lead_limit_ <= 0. || firmware_lead_limit_ > motor_lead_cap)
      throw std::invalid_argument("firmware_position_lead_limit exceeds the selected mode's finite positive bound");
    if (!std::isfinite(firmware_integral_gain_) || firmware_integral_gain_ < 0. || firmware_integral_gain_ > 5. ||
        !std::isfinite(firmware_integral_limit_) || firmware_integral_limit_ <= 0. || firmware_integral_limit_ > .003 ||
        !std::isfinite(firmware_integral_rate_) || firmware_integral_rate_ <= 0. || firmware_integral_rate_ > .005 ||
        !std::isfinite(firmware_integral_deadband_) || firmware_integral_deadband_ < 0. || firmware_integral_deadband_ > .001 ||
        (firmware_integral_gain_ > 0. && !firmware_position_control_))
      throw std::invalid_argument("Invalid bounded firmware position integral configuration");
    if (!std::isfinite(firmware_lead_horizon_) || firmware_lead_horizon_ < 0. || firmware_lead_horizon_ > .05 ||
        !std::isfinite(firmware_velocity_lead_limit_) || firmware_velocity_lead_limit_ <= 0. ||
        firmware_velocity_lead_limit_ > (firmware_fast_lead_ ? .03 : firmware_cpv_extended_diagnostics_ ? .023 : .015) ||
        !std::isfinite(firmware_velocity_lead_rate_) || firmware_velocity_lead_rate_ <= 0. || firmware_velocity_lead_rate_ > .1 ||
        (firmware_lead_horizon_ > 0. && (!firmware_position_control_ || firmware_direct_response_)))
      throw std::invalid_argument("Invalid bounded firmware position velocity lead configuration");
    if (direct_analytic_velocity_ && (firmware_position_control_ || !velocity_interface_available_ ||
        max_velocity_ <= 0. || max_velocity_ > 3. || velocity_feedforward_scale_ != 1. ||
        std::any_of(velocity_feedforward_joint_scale_.begin(), velocity_feedforward_joint_scale_.end(), [](double v) { return v != 1.; }) ||
        zero_velocity_bias_scale_ != 1.))
      throw std::invalid_argument("Direct analytic velocity requires MIT analytic velocity, unit feedforward/bias scale and bounded joint velocity");
    if (firmware_position_control_ && (max_velocity_ <= 0. || max_velocity_ > (firmware_direct_response_ ? .3 : .6) ||
        velocity_feedforward_scale_ != 0. || motion_friction_scale_ != 0. ||
        std::any_of(velocity_feedforward_joint_scale_.begin(), velocity_feedforward_joint_scale_.end(), [](double v) { return v != 1.; }) ||
        motion_friction_target_velocity_ || zero_velocity_bias_scale_ != 0. ||
        position_quantization_compensation_scale_ != 0. || cartesian_feedback_ ||
        std::any_of(integral_gain_.begin(), integral_gain_.end(), [](double v) { return v != 0.; }) ||
        std::any_of(lead_horizon_.begin(), lead_horizon_.end(), [](double v) { return v != 0.; })))
      throw std::invalid_argument("Firmware position requires max_velocity in (0, 0.6] for J, (0, 0.3] for JS, and no MIT tracking compensation");
    if (!std::isfinite(position_quantization_compensation_scale_) ||
        position_quantization_compensation_scale_ < 0. || position_quantization_compensation_scale_ > 1. ||
        (position_quantization_compensation_scale_ > 0. && (max_velocity_ <= 0. || max_velocity_ > 3.)))
      throw std::invalid_argument("Position quantization compensation requires scale in [0, 1] and max_velocity in (0, 3]");
    if (!std::isfinite(zero_velocity_bias_scale_) || zero_velocity_bias_scale_ < 0. ||
        zero_velocity_bias_scale_ > 1.) throw std::invalid_argument("Invalid zero velocity bias scale");
    if (!std::isfinite(motion_friction_scale_) || motion_friction_scale_ < 0. ||
        motion_friction_scale_ > 1. || (motion_friction_scale_ > 0. && friction != 0.)) {
      throw std::invalid_argument("Motion friction requires scale in [0, 1] and zero base friction_scale");
    }
    if (!std::isfinite(velocity_feedforward_scale_) || velocity_feedforward_scale_ < 0. ||
        velocity_feedforward_scale_ > 1. ||
        (velocity_feedforward_scale_ > 0. && (max_velocity_ <= 0. || max_velocity_ > 3.))) {
      throw std::invalid_argument("Velocity feedforward requires scale in [0, 1] and max_velocity in (0, 3]");
    }
    if (motion_friction_velocity_attenuation_ && (firmware_position_control_ ||
        !motion_friction_target_velocity_ || motion_friction_scale_ <= 0. ||
        max_velocity_ <= 0. || max_velocity_ > 1.))
      throw std::invalid_argument("Reference friction attenuation requires MIT motion target-velocity friction and max_velocity in (0,1]");
    piper_x_driver::validate_joint_stiffness_limits(stiffness_limits_);
    for (size_t i = 0; i < 6; ++i) {
      if (!std::isfinite(kp_[i]) || kp_[i] <= 0. || kp_[i] > stiffness_limits_[i] ||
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
      // Match the service/experimental writer lock as well as the native
      // network-namespace reservation. Acquire before the firmware query.
      const auto path = "/tmp/piper_control_" + config.can_port + ".lock";
      writer_fd_ = ::open(path.c_str(), O_CREAT | O_RDWR | O_CLOEXEC | O_NOFOLLOW, 0600);
      if (writer_fd_ < 0 || ::flock(writer_fd_, LOCK_EX | LOCK_NB) != 0)
        throw std::runtime_error("CAN port is owned by another Piper controller");
      // Socket construction identifies firmware and obtains feedback, but never
      // enables motors. MIT is entered only by an explicit enable request.
      arm_ = std::make_unique<piper_x_driver::SocketCanArm>(config.can_port,
        piper_x_driver::SocketCanArm::Access::Control, firmware_position_control_ && firmware_direct_response_,
        firmware_position_control_ && firmware_cpv_response_);
      std::optional<piper_x_driver::ArmGravityModel> gm;
      std::optional<piper_x_driver::ArmFrictionModel> fm;
      if (precision_gravity_) gm = *precision_gravity_;
      else if (const auto * model = fleet_->gravity_model(config.id)) gm = *model;
      if (const auto * model = fleet_->friction_model(config.id)) fm = *model;
      native_ = std::make_unique<piper_x_driver::Controller>(*arm_, &PiperSystem::now,
        fleet_->effectors.at(config.end_effector), gravity, gm, friction, fm,
        config.friction_error_epsilon, config.friction_velocity_epsilon,
        config.target_velocity_cutoff_hz, precision_ ? 0. : config.s_a, config.adaptive_stiffness_b,
        config.adaptive_stiffness_power, config.offset_ramp_s, kp_, kd_, stiffness_limits_,
        gravity_position_fraction_);
      native_->position_hold_on_timeout = true;
      native_->joint_stream_max_lead = firmware_lead_limit_;
      native_->joint_stream_recover_unchanged_mode = firmware_recover_unchanged_mode_;
      native_->joint_stream_recover_cpv_mode = firmware_recover_cpv_mode_;
      native_->mit_motor_position_reference = true;
      native_->mit_target_velocity_friction = motion_friction_target_velocity_;
      native_->set_reference_friction_velocity_margin(motion_friction_velocity_margin_);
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
      publish();
      std::lock_guard<std::recursive_mutex> lock(mutex_);
      request_controller_stop();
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
    descriptor.additional_constraints = stiffness ? "Exactly 6 finite positive values within impedance.stiffness_limits reported in hardware state; default 500 Nm/rad per joint" :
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
          for (size_t i = 0; i < values.size(); ++i) {
            const double maximum = name == "impedance.stiffness" ? stiffness_limits_[i] : 100.;
            if (!std::isfinite(values[i]) || values[i] <= 0. || values[i] > maximum)
              throw std::invalid_argument("Gain outside finite positive configured joint bounds");
          }
          std::copy(values.begin(), values.end(), target->begin());
        }
        if (!parameters.empty()) {
          if (precision_) throw std::runtime_error("Precision gains are frozen; load a new validated profile");
          if (firmware_position_control_) throw std::runtime_error("MIT gains are unavailable in firmware position control");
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
  velocity_command_.fill(0.); velocity_claimed_ = false;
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
  for (size_t i = 0; i < 6; ++i) {
    result.emplace_back(info_.joints[i].name, "position", &command_[i]);
    if (velocity_interface_available_)
      result.emplace_back(info_.joints[i].name, "velocity", &velocity_command_[i]);
  }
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
  if (precision_ && (!piper_x_driver::fresh(s.motor_age, .06) ||
                     !piper_x_driver::fresh_ages(s.age.data(), 3, .06))) connected_ = false;
  enabled_ = std::all_of(s.enabled.begin(), s.enabled.begin() + 6, [](bool x) { return x; });
  if (s.position) std::copy_n(s.position->begin(), 6, firmware_position_.begin());
  // MIT position commands close the loop against 0x251..0x256 motor position.
  // Firmware 0x2A5..0x2A7 angles have a distinct reporting/filtering path and
  // must not be mixed with the MIT command reference in trajectory tolerances.
  if (s.motor_position) {
    motor_position_ = *s.motor_position;
    position_ = precision_ ? firmware_position_ : motor_position_;
    motor_receive_unix_ = s.motor_stamp;
    feedback_sample_unix_ = unix_now();
  }
  if (s.has_velocity_torque) { velocity_ = s.velocity; effort_ = s.torque; }
  if (physical_pending_ && (armed_ || freedrive_)) inhibit("");
  if (armed_ && (!connected_ || !enabled_ || (s.status && (s.status->err_code || s.status->arm_status)))) {
    inhibit("Hardware feedback lost, disabled, or firmware faulted; explicit enable required");
  }
  firmware_hold_history_.record(s, now(), (firmware_bounded_hold_adoption_ || firmware_cpv_bounded_hold_adoption_) &&
    enabled_ && !armed_ && !claimed_ && !freedrive_ && !physical_pending_ &&
    (native_->mode == "standby" || (native_->mode == "joint_stream" &&
      native_->joint_stream_latched && native_->joint_stream_ever_ready)));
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
      motor_position_ = firmware_position_ = position_;
      feedback_sample_unix_ = unix_now();
      motor_receive_unix_.fill(feedback_sample_unix_);
    } else { sample(); }
    return return_type::OK;
  } catch (const std::exception & e) {
    armed_ = false; freedrive_ = false; stop_requested_ = true; fault_ = e.what();
    return return_type::OK;  // Keep diagnostics alive; the gate closes independently of DDS.
  }
}

return_type PiperSystem::write(const rclcpp::Time &, const rclcpp::Duration & period) {
  std::lock_guard<std::recursive_mutex> lock(mutex_);
  tracking_snapshot_.valid = false;
  try {
    if (firmware_position_control_) {
      write_firmware_position(period.seconds());
      return return_type::OK;
    }
    target_velocity_.fill(0.);
    zero_velocity_torque_.fill(0.);
    position_quantization_compensation_applied_scale_ = 0.;
    const bool tracking = configured_ && active_ && armed_ && claimed_ && !freedrive_ &&
      !physical_pending_ && enabled_ && connected_ && fault_.empty();
    if (tracking && velocity_claimed_)
      position_quantization_compensation_applied_scale_ = position_quantization_compensation_scale_;
    if (!tracking) integral_torque_.fill(0.);
    if (!tracking || !velocity_claimed_) lead_torque_.fill(0.);
    if (!tracking || !velocity_claimed_) reset_motion_spatial_torque();
    if (!tracking || !velocity_claimed_) reset_cartesian_feedback();
    // The existing MIT encoder floors zero to 2047/4095 over [-45,45].
    // Explicit experimental compensation cancels its nominal damping bias;
    // keep the wire velocity and all nontracking hold behavior unchanged.
    // Use the last native applied damping, including adaptive stiffness and
    // its gain caps. Its sample is one write cycle old; base profile Kd may
    // differ substantially and cannot represent the actual damping torque.
    const Vec applied_kd = native_ ? native_->applied_kd : kd_;
    if (tracking && !(velocity_claimed_ && direct_analytic_velocity_)) for (size_t i = 0; i < 6; ++i)
      zero_velocity_torque_[i] = zero_velocity_bias_scale_ * applied_kd[i] * (45. / 4095.);
    if (native_ && motion_friction_scale_ > 0.) {
      if (armed_ && claimed_ && !freedrive_ && !physical_pending_ &&
          enabled_ && connected_ && fault_.empty()) native_->friction_scale = motion_friction_scale_;
      else reset_motion_friction();
    }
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
        if (velocity_claimed_ && !std::isfinite(velocity_command_[i]))
          throw std::runtime_error("Nonfinite ros2_control velocity reference");
      }
      for (size_t i = 0; i < 6; ++i) {
        if (tracking && velocity_claimed_ && fixed_target_torque_probe_enabled_ &&
            std::abs(command_[i]-held_[i])>1e-9)
          throw std::runtime_error("Fixed target torque probe requires unchanged position command");
        const double previous = held_[i];
        const double limit = max_velocity_ * std::clamp(period.seconds(), 0., .05);
        held_[i] = max_velocity_ > 0. ? held_[i] + std::clamp(command_[i] - held_[i], -limit, limit) : command_[i];
        if (velocity_claimed_) {
          if (max_velocity_ > 0. && period.seconds() >= .0001 && period.seconds() <= .02)
            target_velocity_[i] = velocity_feedforward_scale_ *
              std::clamp(velocity_command_[i], -max_velocity_, max_velocity_);
        } else {
          target_velocity_[i] = position_feedforward(
            previous, held_[i], period.seconds(), max_velocity_, velocity_feedforward_scale_);
        }
        // Attenuate only the velocity-equivalent torque feedforward. The
        // analytic reference used for friction, lead and history stays intact.
        target_velocity_[i] *= velocity_feedforward_joint_scale_[i];
        if (tracking && !integral_reference_at_motor_time_[i]) integral_torque_[i] = position_integral(
          integral_torque_[i], held_[i] - position_[i], period.seconds(),
          integral_gain_[i], integral_limit_[i], integral_rate_[i]);
        if (tracking && velocity_claimed_) lead_torque_[i] = velocity_lead(
          lead_torque_[i], std::clamp(velocity_command_[i], -max_velocity_, max_velocity_),
          native_ ? native_->applied_kp[i] : kp_[i], lead_horizon_[i],
          lead_limit_[i], lead_rate_[i], period.seconds());
        if (tracking && velocity_claimed_ && motion_spatial_torque_enabled_) {
          double phase_position = held_[i];
          bool phase_ready = true;
          if (i == 2 && motion_spatial_j3_motor_phase_) {
            motion_spatial_j3_calculation_unix_ = unix_now();
            phase_position = position_[i];
            phase_ready = MotionSpatialTorque::motor_phase_ready(phase_position,
              motor_receive_unix_[i], motion_spatial_j3_calculation_unix_, motion_spatial_j3_maximum_age_);
            motion_spatial_j3_motor_ready_ = phase_ready;
            motion_spatial_j3_phase_position_ = phase_position;
          }
          if (i == 3 && motion_spatial_j4_motor_phase_) {
            motion_spatial_j4_calculation_unix_ = unix_now();
            phase_position = position_[i];
            phase_ready = MotionSpatialTorque::motor_phase_ready(phase_position,
              motor_receive_unix_[i], motion_spatial_j4_calculation_unix_, motion_spatial_j4_maximum_age_);
            motion_spatial_j4_motor_ready_ = phase_ready;
            motion_spatial_j4_phase_position_ = phase_position;
          }
          if (!phase_ready) {
            // Retire only this experimental term on stale/future input. The
            // base control and its independent health/ownership guards remain.
            motion_spatial_history_[i].reset();
            motion_spatial_torque_[i] = 0.;
          } else motion_spatial_torque_[i] = motion_spatial_history_[i].update(phase_position,
            std::clamp(velocity_command_[i], -max_velocity_, max_velocity_), period.seconds(),
            motion_spatial_amplitudes_[i], motion_spatial_periods_[i], motion_spatial_phases_[i],
            motion_spatial_origins_[i], motion_spatial_velocity_scale_, i == 2 ? motion_spatial_j3_filter_ : motion_spatial_filter_, motion_spatial_rates_[i], i,
            i == 2 ? motion_spatial_j3_full_below_ : 0., i == 2 ? motion_spatial_j3_zero_above_ : 0.,
            i == 2 ? motion_spatial_j3_phase_lead_fraction_ : 0.);
        }
        if (tracking && velocity_claimed_ && reference_torque_dither_enabled_)
          reference_dither_torque_[i]=reference_dither_history_[i].update(
            std::clamp(velocity_command_[i],-max_velocity_,max_velocity_),period.seconds(),
            reference_dither_amplitudes_[i],reference_dither_frequency_,
            reference_dither_velocity_scale_,reference_dither_onset_time_,reference_dither_rate_);
      }
    }
    // Capture the values actually used by this write, before a later read or
    // DDS publish can replace position_ while leaving held_ from this cycle.
    TrackingSnapshot pending_snapshot;
    if (tracking && velocity_claimed_) {
      pending_snapshot.sequence = tracking_snapshot_.sequence + 1;
      pending_snapshot.reference_unix = unix_now();
      pending_snapshot.reference_monotonic = now();
      pending_snapshot.sample_unix = feedback_sample_unix_;
      pending_snapshot.motor_receive_unix = motor_receive_unix_;
      pending_snapshot.position = position_;
      pending_snapshot.velocity = velocity_;
      pending_snapshot.reference_position = held_;
      pending_snapshot.reference_velocity = velocity_command_;
      pending_snapshot.control_period = period.seconds();
      pending_snapshot.control_epoch_first_sequence = reference_alignment_first_sequence_;
    }
    const bool aligned_integral = std::any_of(integral_reference_at_motor_time_.begin(),
      integral_reference_at_motor_time_.end(), [](bool v) { return v; });
    if (tracking && aligned_integral) {
      integral_reference_alignment_ = ReferenceAlignment{};
      if (velocity_claimed_) {
        const TimedReference current{pending_snapshot.sequence, pending_snapshot.reference_unix,
          pending_snapshot.reference_monotonic, held_, velocity_command_};
        integral_reference_alignment_ = align_reference_at_motor_time(tracking_reference_history_,
          tracking_reference_count_, tracking_reference_next_, reference_alignment_first_sequence_,
          current, motor_receive_unix_);
      }
      for (size_t i=0; i<6; ++i) if (integral_reference_at_motor_time_[i])
        integral_torque_[i] = position_integral_at_source_time(integral_torque_[i],
          held_[i]-position_[i], integral_reference_alignment_.position[i]-position_[i],
          integral_reference_alignment_.ready, period.seconds(),
          integral_gain_[i], integral_limit_[i], integral_rate_[i]);
    }
    if (tracking && velocity_claimed_ && joint_velocity_feedback_enabled_) {
      const TimedReference current{pending_snapshot.sequence, pending_snapshot.reference_unix,
        pending_snapshot.reference_monotonic, held_, velocity_command_};
      joint_velocity_alignment_ = align_reference_at_motor_time(tracking_reference_history_,
        tracking_reference_count_, tracking_reference_next_, reference_alignment_first_sequence_,
        current, motor_receive_unix_, true);
      for (size_t i=0; i<6; ++i)
        joint_velocity_feedback_torque_[i] = joint_velocity_feedback_[i].advance(
          joint_velocity_alignment_.velocity[i], velocity_[i], held_[i]-position_[i],
          joint_velocity_alignment_.age[i], joint_velocity_alignment_.ready,
          period.seconds(), joint_velocity_feedback_config_[i]);
    }
    if (tracking && velocity_claimed_ && reference_dynamics_) {
      // valid is cleared at this write's entry. Sequence/time still identify
      // the previous successful write; the epoch rejects all pre-stop history.
      const double dt = tracking_reference_count_>0 && tracking_snapshot_.sequence>=reference_alignment_first_sequence_ ?
        pending_snapshot.reference_monotonic-tracking_snapshot_.reference_monotonic : 0.;
      reference_dynamics_->advance(held_,velocity_command_,position_,dt);
      pending_snapshot.reference_dynamics_torque=reference_dynamics_->torque();
      pending_snapshot.reference_acceleration=reference_dynamics_->acceleration();
    }
    pending_snapshot.joint_velocity_feedback_torque = joint_velocity_feedback_torque_;
    if (tracking && velocity_claimed_ && cartesian_feedback_) {
      if (reference_at_motor_time_) {
        const TimedReference current{pending_snapshot.sequence, pending_snapshot.reference_unix,
          pending_snapshot.reference_monotonic, held_, velocity_command_};
        reference_alignment_ = align_reference_at_motor_time(tracking_reference_history_,
          tracking_reference_count_, tracking_reference_next_, reference_alignment_first_sequence_,
          current, motor_receive_unix_);
        if (reference_alignment_.ready && cartesian_feedback_->within_envelope(position_, held_))
          cartesian_feedback_->advance(position_, reference_alignment_.position, period.seconds(),
            velocity_, reference_alignment_.velocity);
        else {
          if (reference_alignment_.ready) {
            reference_alignment_ = ReferenceAlignment{};
            reference_alignment_.reason = "current_reference_outside_envelope";
          }
          cartesian_feedback_->reset();
        }
      } else {
        cartesian_feedback_->advance(position_, held_, period.seconds(), velocity_, velocity_command_);
      }
    }
    if (tracking && velocity_claimed_ && fixed_target_torque_probe_enabled_) {
      Vec source_age;
      for (size_t i=0;i<6;++i) source_age[i]=pending_snapshot.reference_unix-motor_receive_unix_[i];
      try {
        fixed_target_torque_probe_.advance(held_,velocity_command_,position_,velocity_,source_age,
          pending_snapshot.reference_monotonic,period.seconds(),fixed_target_torque_probe_amplitude_,
          fixed_target_torque_probe_waveform_,fixed_target_torque_probe_joint_);
      } catch (const std::exception & e) {
        // Preserve the rejected cycle separately from successful write history.
        // inhibit() clears waveform state; it must not erase the timing evidence.
        std::ostringstream rejected;
        rejected << std::setprecision(17) << "{\"reason\":" << json_quote(e.what());
        auto number = [&](const char * key, double value) {
          rejected << "," << json_quote(key) << ':';
          if (std::isfinite(value)) rejected << value; else rejected << "null";
        };
        number("control_period_s",period.seconds());
        number("reference_unix_s",pending_snapshot.reference_unix);
        number("reference_monotonic_s",pending_snapshot.reference_monotonic);
        number("last_success_monotonic_s",tracking_snapshot_.reference_monotonic);
        number("last_success_elapsed_s",tracking_snapshot_.fixed_target_probe_elapsed);
        rejected << ",\"last_success_sequence\":" << tracking_snapshot_.sequence << '}';
        fixed_target_probe_rejection_json_=rejected.str();
        throw;
      }
      pending_snapshot.fixed_target_probe_torque=fixed_target_torque_probe_.torque();
      pending_snapshot.fixed_target_probe_elapsed=fixed_target_torque_probe_.elapsed();
    }
    std::optional<PrecisionMit::Target> precision_command;
    if (precision_ && tracking) {
      Vec velocity{};
      for (size_t i = 0; i < 6; ++i) {
        // A forward target is a set point, not an analytic velocity sample.
        // Never differentiate a discontinuous step into a velocity impulse.
        if (velocity_claimed_ && held_[i] == command_[i])
          velocity[i] = std::clamp(velocity_command_[i], -max_velocity_, max_velocity_);
      }
      precision_command = precision_->advance(held_, velocity, position_, motor_position_,
                                             velocity_, lower_, upper_, period.seconds());
      pending_snapshot.integral_torque = precision_->bias();
    }
    Vec fixed_probe_position_offset{};
    if (tracking && velocity_claimed_ && fixed_target_torque_probe_position_route_) {
      fixed_probe_position_offset=FixedTargetTorqueProbe::equivalent_position_offset(
        fixed_target_torque_probe_.torque(),kp_);
      // Check the whole finite input-offset envelope, independently of the
      // measured-motion guard and before any position-route CAN write.
      const double amplitude=fixed_target_torque_probe_amplitude_/96.;
      if (held_[3]-amplitude < lower_[3] || held_[3]+amplitude > upper_[3])
        throw std::runtime_error("Fixed position-route input exceeds joint limits");
    }
    if (!precision_) pending_snapshot.integral_torque = integral_torque_;
    pending_snapshot.lead_torque = lead_torque_;
    pending_snapshot.spatial_torque = motion_spatial_torque_;
    pending_snapshot.j4_spatial_phase_position = motion_spatial_j4_phase_position_;
    pending_snapshot.j4_spatial_calculation_unix = motion_spatial_j4_calculation_unix_;
    pending_snapshot.j4_spatial_motor_ready = motion_spatial_j4_motor_ready_;
    pending_snapshot.j3_spatial_phase_position = motion_spatial_j3_phase_position_;
    pending_snapshot.j3_spatial_calculation_unix = motion_spatial_j3_calculation_unix_;
    pending_snapshot.j3_spatial_motor_ready = motion_spatial_j3_motor_ready_;
    pending_snapshot.cartesian_torque = cartesian_feedback_ ? cartesian_feedback_->torque() : Vec{};
    if (native_ && enabled_ && native_->mode == "mit" && fault_.empty()) {
      piper_x_driver::MitTarget target;
      target.position = freedrive_ ? position_ : held_;
      target.kp = kp_; target.kd = kd_;
      target.direct_analytic_velocity = tracking && velocity_claimed_ && direct_analytic_velocity_;
      target.position_quantization_compensation_scale = position_quantization_compensation_applied_scale_;
      target.position_quantization_compensation_mask = position_quantization_compensation_mask_;
      // JTC's analytic velocity describes motion, whereas a new trajectory's
      // position rebase must not become a spurious differentiated velocity.
      native_->mit_velocity_reference_only = velocity_claimed_;
      native_->set_reference_friction_velocity_attenuation(
        tracking && velocity_claimed_ && motion_friction_velocity_attenuation_);
      if (tracking && velocity_claimed_ && max_velocity_ > 0.)
        for (size_t i = 0; i < 6; ++i)
          target.velocity[i] = std::clamp(velocity_command_[i], -max_velocity_, max_velocity_);
      // The MIT velocity field has 90/4095 rad/s resolution, too coarse for
      // slow Cartesian motion. Apply the equivalent Kd * qdot_des feedforward
      // in joint torque; preserve the existing zero-velocity hold encoding.
      for (size_t i = 0; i < 6; ++i) target.torque[i] =
        (target.direct_analytic_velocity ? 0. : applied_kd[i] * target_velocity_[i]) + integral_torque_[i] + zero_velocity_torque_[i] + lead_torque_[i] +
        (cartesian_feedback_ ? cartesian_feedback_->torque()[i] : 0.) + motion_spatial_torque_[i] +
        reference_dither_torque_[i] + (fixed_target_torque_probe_position_route_ ? 0. : fixed_target_torque_probe_.torque()[i]) + joint_velocity_feedback_torque_[i] +
        (reference_dynamics_ ? reference_dynamics_->torque()[i] : 0.);
      for (size_t i=0;i<6;++i) target.position[i]+=fixed_probe_position_offset[i];
      if (precision_) {
        if (!precision_hold_) return return_type::OK;
        target = precision_command.value_or(*precision_hold_);
      }
      if (freedrive_) {
        target = piper_x_driver::MitTarget{};
        target.position = motor_position_;
        target.kd = freedrive_kd_;
      }
      native_->mit(target);
      native_->watchdog(false);
      if (precision_command) precision_hold_ = precision_command;
      applied_impedance_revision_ = impedance_revision_;
      impedance_applied_ = true;
      if (tracking && velocity_claimed_) {
        pending_snapshot.valid = true;
        tracking_snapshot_ = pending_snapshot;
        record_tracking_reference();
      }
    } else if (simulation_ && enabled_ && !physical_pending_) {
      if (precision_command) precision_hold_ = precision_command;
      applied_impedance_revision_ = impedance_revision_;
      impedance_applied_ = true;
      if (tracking && velocity_claimed_) {
        pending_snapshot.valid = true;
        tracking_snapshot_ = pending_snapshot;
        record_tracking_reference();
      }
    }
    return return_type::OK;
  } catch (const std::exception & e) {
    try { inhibit(e.what()); } catch (...) { armed_ = false; fault_ = e.what(); stop_requested_ = true; }
    return return_type::OK;
  }
}

void PiperSystem::enter_firmware_position() {
  // Called only by explicit enable, with no controller resources claimed.
  // Check stationary feedback before any handoff. No retry of unknown writes.
  auto snapshot = arm_->snapshot();
  firmware_bounded_hold_adoption_used_ = false;
  const int expected_hold_mode = firmware_cpv_response_ ? 5 : 1;
  const bool bounded_adoption = (firmware_bounded_hold_adoption_ || firmware_cpv_bounded_hold_adoption_) && enabled_ &&
    !physical_pending_ && snapshot.status && snapshot.status->mode_feedback == expected_hold_mode &&
    (snapshot.status->ctrl_mode == 0 || snapshot.status->ctrl_mode == 1) &&
    (native_->mode == "standby" || (native_->mode == "joint_stream" &&
      native_->joint_stream_latched && native_->joint_stream_ever_ready));
  piper_x_driver::detail::JointHoldObservation bounded_observation;
  if (bounded_adoption) {
    // Read-loop history avoids blocking feedback publication for 120 ms.
    // Validate the entire most recent fixed interval and the current snapshot
    // before any mode/target writes. A failed interval is not retried here.
    bounded_observation = firmware_hold_history_.proof(snapshot, now(), expected_hold_mode, firmware_hold_geometry_);
    firmware_hold_history_.clear();
  }
  firmware_correction_.fill(0.); firmware_velocity_lead_.fill(0.);
  // A single asynchronous velocity pulse must not turn a bounded hold into
  // an immediate rejection. Wait only before sending anything, with the same
  // 0.01 rad/s threshold and fresh feedback throughout a 20 ms window.
  const double stationary_deadline = now() + .18;
  double quiet_since = -1.; size_t last_moving_joint = 0; double last_moving_speed = 0.;
  while (!bounded_adoption) {
    snapshot = arm_->snapshot();
    if (!connected_ || !snapshot.motor_position || !snapshot.position ||
        !piper_x_driver::fresh(snapshot.motor_age, .05) || !snapshot.status)
      throw std::runtime_error("Fresh complete motor feedback required for firmware handoff");
    if (snapshot.physical_teach_active)
      throw std::runtime_error("Physical teaching interrupted firmware handoff observation");
    bool quiet = true;
    for (size_t i = 0; i < 6; ++i) {
      const double q = (*snapshot.position)[i], offset = q - (*snapshot.motor_position)[i];
      if (!std::isfinite(q) || !std::isfinite(offset) || std::abs(q) < .006 || std::abs(offset) > .05)
        throw std::runtime_error("Firmware handoff coordinate bound: joint=" + std::to_string(i + 1) +
          " firmware_position=" + std::to_string(q) + " motor_offset=" + std::to_string(offset));
      if (!std::isfinite(snapshot.velocity[i]) || std::abs(snapshot.velocity[i]) > .01) {
        quiet = false; last_moving_joint = i; last_moving_speed = snapshot.velocity[i];
      }
    }
    const double observed = now();
    if (!quiet) quiet_since = -1.;
    else if (quiet_since < 0.) quiet_since = observed;
    if (quiet_since >= 0. && observed - quiet_since >= .02) break;
    if (observed >= stationary_deadline)
      throw std::runtime_error("Firmware handoff stationary window missing: joint=" + std::to_string(last_moving_joint + 1) +
        " last_velocity=" + std::to_string(last_moving_speed) + " limit=0.010000 window=0.020000");
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  if (physical_pending_) native_->resume_physical_teach(generation_);
  else if (snapshot.status->ctrl_mode != 1 && enabled_ &&
           !(snapshot.status->ctrl_mode == 0 && native_->mode == "standby"))
    throw std::runtime_error("Firmware handoff cannot override foreign control");
  if (!enabled_) native_->power(true);
  const bool failed_entry_in_mit = native_->mode == "joint_stream" &&
    native_->joint_stream_latched && !native_->joint_stream_ever_ready &&
    snapshot.status->ctrl_mode == 1 && snapshot.status->mode_feedback == 6;
  const bool adopt_confirmed_joint_hold = native_->mode == "standby" && enabled_ &&
    (snapshot.status->ctrl_mode == 0 || snapshot.status->ctrl_mode == 1) && (snapshot.status->mode_feedback == 1 ||
      (snapshot.status->mode_feedback == 5 && (firmware_cpv_response_ || firmware_recover_cpv_mode_)));
  const bool recover_unchanged_hold = firmware_recover_unchanged_mode_ && native_->mode == "standby" && enabled_ &&
    (snapshot.status->ctrl_mode == 0 || snapshot.status->ctrl_mode == 1) && snapshot.status->mode_feedback == 0xff;
  if (native_->mode == "standby" && snapshot.status->mode_feedback == 5 &&
      !firmware_cpv_response_ && !firmware_recover_cpv_mode_)
    throw std::runtime_error("Existing CPV mode requires explicit planned J recovery opt-in");
  if ((!adopt_confirmed_joint_hold && !recover_unchanged_hold && native_->mode != "joint_stream") || failed_entry_in_mit) {
    snapshot = native_->healthy();
    piper_x_driver::MitTarget seed;
    seed.position = *snapshot.motor_position; seed.kp = kp_; seed.kd = kd_;
    native_->mit(seed);
    if (native_->mode != "mit" || !native_->mit_ready) native_->set_mode("mit");
    const double deadline = now() + .18;
    do {
      native_->watchdog(false);
      if (native_->mit_ready) break;
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    } while (now() < deadline);
    if (!native_->mit_ready) throw std::runtime_error("MIT hold acknowledgement missing before firmware handoff");
  }
  // Native entry preloads the current firmware angles before changing mode.
  snapshot = native_->healthy();
  const Vec motor_at_entry = *snapshot.motor_position;
  if (bounded_adoption) native_->adopt_bounded_joint_hold(bounded_observation);
  else native_->set_mode("joint_stream");
  firmware_target_ = *native_->joint_stream_target;
  // CPV S-V1.9-1 position references use motor coordinates. Reusing the
  // J fine-position offset physically shifts the arm by that offset on entry.
  for (size_t i = 0; i < 6; ++i)
    firmware_offset_[i] = firmware_cpv_response_ ? 0. : firmware_target_[i] - motor_at_entry[i];
  firmware_offset_valid_ = true;
  const double deadline = now() + .18;
  do {
    native_->watchdog(false);
    if (native_->joint_stream_ready) break;
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  } while (now() < deadline);
  if (!native_->joint_stream_ready || native_->joint_stream_latched)
    throw std::runtime_error("Firmware position handoff acknowledgement missing; explicit recovery required");
  firmware_bounded_hold_adoption_used_ = bounded_adoption;
  sample();
  // Preserve the entry target even if the feedback has changed during the
  // acknowledgement interval. The caller adopts this motor-coordinate target.
  for (size_t i = 0; i < 6; ++i) held_[i] = firmware_target_[i] - firmware_offset_[i];
}

void PiperSystem::write_firmware_position(double dt) {
  // Coalesced writes retain the last applied reference, including its velocity.
  // Clearing it before the cadence check would publish a fictitious zero.
  if (!claimed_ || !armed_ || !enabled_ || !connected_ || !fault_.empty()) target_velocity_.fill(0.);
  if (!claimed_ || !armed_ || !enabled_ || !connected_ || !fault_.empty()) {
    for (auto & history : firmware_acceleration_history_) history.reset();
    firmware_reference_acceleration_.fill(0.);
    for (auto & history : firmware_position_feedback_history_) history.reset();
    firmware_position_feedback_request_.fill(0.);
  firmware_feedback_error_.fill(0.); firmware_feedback_velocity_error_.fill(0.); firmware_feedback_alignment_=ReferenceAlignment{};
    firmware_friction_request_.fill(0.);
    for(auto & history : firmware_spatial_history_) history.reset();
    firmware_spatial_request_.fill(0.);
    for(auto & history : firmware_dither_history_) history.reset();
    firmware_dither_request_.fill(0.);
  }
  impedance_applied_ = false;  // MIT parameters do not describe firmware gains.
  if (!configured_ || !active_ || physical_pending_) return;
  if (native_ && native_->mode == "joint_stream") {
    native_->watchdog(false);
    if (armed_ && (!native_->joint_stream_ready || native_->joint_stream_latched))
      throw std::runtime_error("Firmware position stream not ready: " + native_->hold_reason);
  }
  if (!armed_ || !enabled_ || !connected_ || !fault_.empty()) return;
  if (native_ && (native_->mode != "joint_stream" || !firmware_offset_valid_))
    throw std::runtime_error("Explicit firmware position handoff required");
  // An enable/mode transaction can block the controller manager. Its overdue
  // updates must not replay a burst of five-frame CAN batches on return.
  // Interlocks/watchdog above run on every update; coalesce only target writes.
  // The default4.5ms guard remains unchanged. An explicit extended CPV
  // profile may allow down to3.5ms to avoid dropping jittered200Hz updates;
  // catch-up iterations still cannot consume successive command budgets.
  const double current = now();
  if (firmware_last_write_ > 0.) {
    dt = current - firmware_last_write_;
    if (!firmware_target_write_due(dt,firmware_minimum_write_interval_)) return;
  }
  const Vec previous_held=held_;
  if (claimed_) for (size_t i = 0; i < 6; ++i) {
    if (!std::isfinite(command_[i]) || command_[i] < lower_[i] || command_[i] > upper_[i] ||
        (velocity_claimed_ && !std::isfinite(velocity_command_[i])))
      throw std::runtime_error("Invalid firmware position trajectory command");
    const double previous = held_[i];
    const double increment = max_velocity_ * std::clamp(dt, 0., .05);
    held_[i] += std::clamp(command_[i] - held_[i], -increment, increment);
    target_velocity_[i] = velocity_claimed_ ? std::clamp(velocity_command_[i], -max_velocity_, max_velocity_) :
      position_feedforward(previous, held_[i], dt, max_velocity_, 1.);
  }
  TrackingSnapshot pending_snapshot;
  if (claimed_ && velocity_claimed_) {
    pending_snapshot.sequence = tracking_snapshot_.sequence + 1;
    pending_snapshot.reference_unix = unix_now();
    pending_snapshot.reference_monotonic = now();
    pending_snapshot.sample_unix = feedback_sample_unix_;
    pending_snapshot.motor_receive_unix = motor_receive_unix_;
    pending_snapshot.position = position_;
    pending_snapshot.velocity = velocity_;
    pending_snapshot.reference_position = held_;
    pending_snapshot.reference_velocity = target_velocity_;
    pending_snapshot.control_period = dt;
    pending_snapshot.control_epoch_first_sequence = reference_alignment_first_sequence_;
  }
  firmware_feedback_alignment_=ReferenceAlignment{};
  if (claimed_ && velocity_claimed_ && firmware_feedback_at_motor_time_) {
    const TimedReference current_reference{pending_snapshot.sequence,pending_snapshot.reference_unix,
      pending_snapshot.reference_monotonic,held_,target_velocity_};
    firmware_feedback_alignment_=align_reference_at_motor_time(tracking_reference_history_,
      tracking_reference_count_,tracking_reference_next_,reference_alignment_first_sequence_,
      current_reference,motor_receive_unix_);
  }
  if (claimed_) for (size_t i=0;i<6;++i) {
    const double previous=previous_held[i];
    double horizon = firmware_lead_scheduled_ ? scheduled_firmware_lead_horizon(
      target_velocity_[i], firmware_lead_horizon_, firmware_lead_low_horizons_[i],
      firmware_lead_low_speed_, firmware_lead_high_speed_) : firmware_lead_horizon_;
    if (firmware_fast_lead_ && std::abs(target_velocity_[i])>=firmware_fast_low_speed_)
      horizon=scheduled_firmware_lead_horizon(target_velocity_[i],firmware_fast_horizons_[i],
        firmware_lead_horizon_,firmware_fast_low_speed_,firmware_fast_high_speed_,.075);
    horizon=scaled_firmware_lead_horizon(horizon,firmware_lead_axis_scale_[i]);
    firmware_reference_acceleration_[i] = firmware_acceleration_scale_ > 0. ?
      firmware_acceleration_history_[i].update(target_velocity_[i], dt,
        firmware_acceleration_filter_, firmware_acceleration_limit_) : 0.;
    // Only reconstruct the control reference; measurements and acceptance
    // references retain their original values and clocks. Missing history,
    // stale sources, or a new ownership epoch reset this optional component.
    const bool feedback_ready=!firmware_feedback_at_motor_time_ || firmware_feedback_alignment_.ready;
    firmware_feedback_error_[i]=feedback_ready ?
      (firmware_feedback_at_motor_time_ ? firmware_feedback_alignment_.position[i] : held_[i])-position_[i] : 0.;
    firmware_feedback_velocity_error_[i]=feedback_ready && firmware_feedback_at_motor_time_ ?
      firmware_feedback_alignment_.velocity[i]-velocity_[i] : 0.;
    firmware_position_feedback_request_[i]=firmware_position_feedback_history_[i].update_at_source_time(
      firmware_feedback_error_[i],feedback_ready,dt,firmware_feedback_gain_,firmware_feedback_filter_,firmware_feedback_limit_,firmware_feedback_at_motor_time_,firmware_feedback_velocity_error_[i],firmware_feedback_velocity_gain_[i]);
    firmware_friction_request_[i] = firmware_friction_position_enabled_ && dt>=.0001 && dt<=.02
      ? firmware_friction_position_request(target_velocity_[i],firmware_friction_amplitudes_[i],
          firmware_friction_velocity_scale_) : 0.;
    firmware_spatial_request_[i] = firmware_spatial_enabled_ ? firmware_spatial_history_[i].update(
      firmware_spatial_reference_ ? held_[i] : position_[i],target_velocity_[i],dt,firmware_spatial_amplitudes_[i],firmware_spatial_periods_[i],
      firmware_spatial_phases_[i],firmware_spatial_origins_[i],firmware_spatial_velocity_scale_,firmware_spatial_filter_,
      firmware_spatial_negative_amplitudes_[i],firmware_spatial_negative_phases_[i]) : 0.;
    firmware_dither_request_[i] = firmware_dither_enabled_ ? firmware_dither_history_[i].update(
      target_velocity_[i],dt,firmware_dither_amplitudes_[i],firmware_dither_frequency_,firmware_dither_velocity_scale_) : 0.;
    const auto correction = firmware_position_compensation(
      {firmware_velocity_lead_[i], firmware_correction_[i]}, previous, held_[i],
      target_velocity_[i], position_[i], dt, max_velocity_, lower_[i], upper_[i],
      horizon, firmware_velocity_lead_limit_, firmware_velocity_lead_rate_,
      firmware_integral_gain_, firmware_integral_limit_, firmware_integral_rate_, firmware_integral_deadband_,
      firmware_reference_acceleration_[i], firmware_acceleration_scale_,firmware_position_feedback_request_[i],
      firmware_friction_request_[i],firmware_spatial_request_[i],firmware_dither_request_[i]);
    firmware_velocity_lead_[i] = correction.lead;
    firmware_correction_[i] = correction.integral;
  }
  for (size_t i = 0; i < 6; ++i) {
    firmware_target_[i] = held_[i] + firmware_offset_[i] + firmware_correction_[i] + firmware_velocity_lead_[i];
  }
  // Record the nominal reference actually consumed by this accepted firmware
  // write. Coalesced updates above and rejected CAN batches must not invent
  // reference samples. The actuator position, including compensation, remains
  // independently observable on CAN; this history describes the requested path.
  pending_snapshot.firmware_feedback_reference=firmware_feedback_at_motor_time_ ? firmware_feedback_alignment_.position : held_;
  pending_snapshot.firmware_feedback_error=firmware_feedback_error_;
  pending_snapshot.firmware_feedback_request=firmware_position_feedback_request_;
  pending_snapshot.firmware_feedback_alignment_ready=firmware_feedback_alignment_.ready;
  pending_snapshot.firmware_feedback_reference_velocity=firmware_feedback_at_motor_time_ ? firmware_feedback_alignment_.velocity : Vec{};
  pending_snapshot.firmware_feedback_velocity_error=firmware_feedback_velocity_error_;
  if (native_) native_->joints(firmware_target_, static_cast<uint8_t>(firmware_speed_percent_));
  firmware_last_write_ = now();
  if (claimed_ && velocity_claimed_ && (native_ || simulation_)) {
    pending_snapshot.valid = true;
    tracking_snapshot_ = pending_snapshot;
    record_tracking_reference();
  }
}

void PiperSystem::reset_motion_friction() {
  if (native_) native_->set_reference_friction_velocity_attenuation(false);
  if (native_ && motion_friction_scale_ > 0.) {
    native_->friction_scale = 0.;
    native_->friction_scale_applied = 0.;
  }
}

void PiperSystem::reset_motion_spatial_torque() {
  fixed_target_torque_probe_.reset();
  for (auto & history : motion_spatial_history_) history.reset();
  motion_spatial_torque_.fill(0.);
  motion_spatial_j3_motor_ready_ = false;
  motion_spatial_j3_phase_position_ = motion_spatial_j3_calculation_unix_ = 0.;
  motion_spatial_j4_motor_ready_ = false;
  motion_spatial_j4_phase_position_ = motion_spatial_j4_calculation_unix_ = 0.;
  // Both optional reference torques share the complete stop/ownership lifecycle.
  for (auto & history : reference_dither_history_) history.reset();
  reference_dither_torque_.fill(0.);
}

void PiperSystem::hold() {
  reset_motion_spatial_torque();
  for (auto & history : firmware_acceleration_history_) history.reset();
  firmware_reference_acceleration_.fill(0.);
  for (auto & history : firmware_position_feedback_history_) history.reset();
  firmware_position_feedback_request_.fill(0.);
  firmware_feedback_error_.fill(0.); firmware_feedback_velocity_error_.fill(0.); firmware_feedback_alignment_=ReferenceAlignment{};
  firmware_friction_request_.fill(0.);
  for(auto & history : firmware_spatial_history_) history.reset();
  firmware_spatial_request_.fill(0.);
  for(auto & history : firmware_dither_history_) history.reset();
  firmware_dither_request_.fill(0.);
  // Capture a stop at feedback, never re-send a target from the canceled motion.
  held_ = position_;
  target_velocity_.fill(0.);
  velocity_command_.fill(0.);
  zero_velocity_torque_.fill(0.);
  position_quantization_compensation_applied_scale_ = 0.;
  integral_torque_.fill(0.);
  lead_torque_.fill(0.);
  reset_cartesian_feedback();
  reset_motion_friction();
  if (precision_ && precision_hold_) {
    if (freedrive_ && connected_ && !physical_pending_) {
      precision_->seed(position_, motor_position_, kp_, kd_);
      precision_hold_ = precision_->target();
    }
    precision_->freeze();
    precision_hold_->velocity.fill(0.);
  }
  freedrive_ = false;
  if (native_ && native_->mode == "joint_stream" && !physical_pending_) {
    // Firmware already owns a target within its configured lead bound. Retain that
    // exact bounded target; delayed firmware feedback must not rebase a stop.
    native_->set_mode("joint_stream_hold");
    if (native_->joint_stream_target && firmware_offset_valid_) {
      firmware_target_ = *native_->joint_stream_target;
      for (size_t i = 0; i < 6; ++i) held_[i] = firmware_target_[i] - firmware_offset_[i];
    }
    firmware_correction_.fill(0.); firmware_velocity_lead_.fill(0.);
    return;
  }
  firmware_correction_.fill(0.); firmware_velocity_lead_.fill(0.);
  if (native_ && enabled_ && !physical_pending_ && connected_ && native_->mode == "mit") {
    piper_x_driver::MitTarget target;
    target.position = held_; target.kp = kp_; target.kd = kd_;
    if (precision_) {
      if (!precision_hold_) return;
      target = *precision_hold_;
    }
    native_->mit(target);
    native_->watchdog(false);
  }
}
void PiperSystem::inhibit(const std::string & error) {
  reset_motion_spatial_torque();
  armed_ = false; stop_requested_ = true;
  velocity_command_.fill(0.);
  lead_torque_.fill(0.);
  reset_cartesian_feedback();
  position_quantization_compensation_applied_scale_ = 0.;
  if (!error.empty()) fault_ = error;
  if (physical_pending_) { freedrive_ = false; held_ = position_; firmware_correction_.fill(0.); firmware_velocity_lead_.fill(0.); return; }
  hold();
}

void PiperSystem::enable(bool value) {
  if (physical_active_) throw std::runtime_error("Physical teaching button owns control");
  if (claimed_ || switch_pending_) throw std::runtime_error("Deactivate motion controllers before changing enable state");
  if (!connected_) throw std::runtime_error("Fresh feedback required");
  if (value) {
    if (precision_ && !simulation_ &&
        std::any_of(velocity_.begin(), velocity_.end(), [](double v) { return !std::isfinite(v) || std::abs(v) > .005; }))
      throw std::runtime_error("Stationary feedback required before enabling precision MIT");
    if (precision_ && (!precision_hold_ || physical_pending_ || !enabled_)) {
      precision_->seed(position_, motor_position_, kp_, kd_);
      precision_hold_ = precision_->target();
    }
    reset_motion_spatial_torque();
    firmware_correction_.fill(0.); firmware_velocity_lead_.fill(0.);
    reset_motion_friction();
    integral_torque_.fill(0.);
    reset_cartesian_feedback();
    zero_velocity_torque_.fill(0.);
    position_quantization_compensation_applied_scale_ = 0.;
    if (native_) {
      if (firmware_position_control_) {
        try { enter_firmware_position(); }
        catch (const std::exception & e) { inhibit(e.what()); throw; }
      } else {
      if (physical_pending_) native_->resume_physical_teach(generation_);
      else if (!enabled_ || native_->mode != "mit" || !native_->mit_ready) {
        if (!enabled_) native_->power(true);
        const auto snapshot = native_->healthy();
        if (!snapshot.motor_position || !piper_x_driver::fresh(snapshot.motor_age, .2)) {
          throw std::runtime_error("Fresh motor position required before enabling MIT control");
        }
        piper_x_driver::MitTarget seed;
        seed.position = *snapshot.motor_position; seed.kp = kp_; seed.kd = kd_;
        if (precision_) {
          Vec q{};
          std::copy_n(snapshot.position->begin(), 6, q.begin());
          precision_->seed(q, *snapshot.motor_position, kp_, kd_);
          seed = *precision_hold_ = precision_->target();
        }
        native_->mit(seed);
        native_->set_mode("mit");
      }
      }
      // is_powered() records local power requests, not actual enable feedback.
      // Attaching to an already powered arm need not send a power request.
      // Use the same fresh hardware evidence as read() before reopening the gate.
      native_->healthy();
      sample();
      if (!connected_ || !enabled_ || physical_pending_) {
        throw std::runtime_error("Fresh enabled feedback required before arming MIT control");
      }
    } else { enabled_ = true; physical_pending_ = false; }
    fault_.clear(); freedrive_ = false;
    if (!firmware_position_control_ || !native_) held_ = position_;
    command_ = held_; stop_requested_ = false;
    heartbeat_received_ = now();
    // Entry has already confirmed its bounded target. Start a new real-time
    // cadence here, including when enabling the simulation implementation.
    if (firmware_position_control_) firmware_last_write_ = heartbeat_received_;
    armed_ = true;
  } else {
    if (physical_pending_) throw std::runtime_error("Released physical teaching requires explicit recovery before software disable");
    firmware_correction_.fill(0.); firmware_velocity_lead_.fill(0.);
    armed_ = false; freedrive_ = false; stop_requested_ = false;
    if (native_) native_->power(false);
    precision_hold_.reset();
    enabled_ = false;
  }
}

void PiperSystem::freedrive(bool value) {
  if (firmware_position_control_) throw std::runtime_error("Freedrive is unavailable in firmware position control");
  if (physical_pending_) throw std::runtime_error("Physical button session must be recovered first");
  if (claimed_ || !enabled_ || !connected_ || !armed_ || !fault_.empty()) {
    throw std::runtime_error("Freedrive requires enabled, healthy hardware and inactive motion controllers");
  }
  if (value) freedrive_ = true;
  else { hold(); }
}

size_t PiperSystem::own_interfaces(const std::vector<std::string> & keys, const std::string & kind) const {
  size_t count = 0;
  for (const auto & key : keys) for (const auto & joint : info_.joints) {
    if (key == joint.name + "/" + kind) ++count;
  }
  return count;
}
return_type PiperSystem::prepare_command_mode_switch(const std::vector<std::string> & start, const std::vector<std::string> & stop) {
  std::lock_guard<std::recursive_mutex> lock(mutex_);
  const auto incoming = own_interfaces(start), outgoing = own_interfaces(stop);
  const auto incoming_velocity = own_interfaces(start, "velocity"), outgoing_velocity = own_interfaces(stop, "velocity");
  if ((incoming && incoming != 6) || (outgoing && outgoing != 6)) return return_type::ERROR;
  // Velocity references may only be claimed/released with all six positions.
  if ((incoming_velocity && (incoming_velocity != 6 || incoming != 6 || !velocity_interface_available_)) ||
      (outgoing_velocity && (outgoing_velocity != 6 || outgoing != 6)) ||
      (outgoing && velocity_claimed_ && outgoing_velocity != 6)) return return_type::ERROR;
  if (incoming && (!armed_ || !enabled_ || !connected_ || freedrive_ || physical_pending_ ||
      !fault_.empty() || stop_requested_ || (claimed_ && outgoing != 6) ||
      (firmware_position_control_ && (outgoing || (native_ && native_->joint_stream_latched))))) {
    RCLCPP_WARN(rclcpp::get_logger("piper_hardware"),
      "Motion interface activation rejected: armed=%d enabled=%d connected=%d freedrive=%d physical_pending=%d stop_requested=%d claimed=%d outgoing=%zu fault=%s",
      armed_, enabled_, connected_, freedrive_, physical_pending_, stop_requested_, claimed_, outgoing, fault_.c_str());
    return return_type::ERROR;
  }
  return return_type::OK;
}
return_type PiperSystem::perform_command_mode_switch(const std::vector<std::string> & start, const std::vector<std::string> & stop) {
  std::lock_guard<std::recursive_mutex> lock(mutex_);
  try {
    if (own_interfaces(stop)) { claimed_ = false; velocity_claimed_ = false; hold(); }
    if (own_interfaces(start)) {
      if (prepare_command_mode_switch(start, {}) != return_type::OK) return return_type::ERROR;
      command_ = held_ = position_; claimed_ = true;
      reset_motion_spatial_torque();
      velocity_command_.fill(0.); velocity_claimed_ = own_interfaces(start, "velocity") == 6;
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

void PiperSystem::reset_cartesian_feedback() {
  if (cartesian_feedback_) cartesian_feedback_->reset();
  if (reference_dynamics_) reference_dynamics_->reset();
  for (auto & feedback : joint_velocity_feedback_) feedback.reset();
  joint_velocity_feedback_torque_.fill(0.);
  joint_velocity_alignment_ = ReferenceAlignment{};
  reference_alignment_ = ReferenceAlignment{};
  integral_reference_alignment_ = ReferenceAlignment{};
  reference_alignment_first_sequence_ = tracking_snapshot_.sequence + 1;
}

void PiperSystem::record_tracking_reference() {
  const auto & s = tracking_snapshot_;
  if (!s.valid) return;
  tracking_reference_history_[tracking_reference_next_] =
    {s.sequence, s.reference_unix, s.reference_monotonic,
     s.reference_position, s.reference_velocity, s.joint_velocity_feedback_torque,
     s.reference_dynamics_torque, s.reference_acceleration,
     s.sample_unix, s.control_period, s.motor_receive_unix, s.position, s.velocity,
     s.integral_torque, s.lead_torque, s.spatial_torque, s.cartesian_torque,
     s.control_epoch_first_sequence, s.fixed_target_probe_torque, s.fixed_target_probe_elapsed,
     s.firmware_feedback_reference,s.firmware_feedback_error,s.firmware_feedback_request,
     s.firmware_feedback_alignment_ready,s.firmware_feedback_reference_velocity,s.firmware_feedback_velocity_error,
     s.j4_spatial_phase_position,s.j4_spatial_calculation_unix,s.j4_spatial_motor_ready,
     s.j3_spatial_phase_position,s.j3_spatial_calculation_unix,s.j3_spatial_motor_ready,
     motor_position_,firmware_position_,native_ ? native_->gravity : Vec{},effort_};
  tracking_reference_next_ = (tracking_reference_next_ + 1) % tracking_reference_history_.size();
  tracking_reference_count_ = std::min(tracking_reference_count_ + 1, tracking_reference_history_.size());
}

void PiperSystem::publish() {
  std::unique_lock<std::recursive_mutex> lock(mutex_);
  const double lock_acquired=now();
  // Capture the history and its schema flags at the same instant as the
  // remaining state below. Formatting the32 records and DDS publication do
  // not need to block control reads/writes or emergency service callbacks.
  const auto history=tracking_reference_history_;
  const auto history_next=tracking_reference_next_, history_count=tracking_reference_count_;
  const bool history_firmware=firmware_position_control_, history_source_time=firmware_feedback_at_motor_time_;
  const bool history_probe=fixed_target_torque_probe_enabled_, history_position_route=fixed_target_torque_probe_position_route_;
  const bool history_j4_motor_phase=motion_spatial_j4_motor_phase_;
  const bool history_j3_motor_phase=motion_spatial_j3_motor_phase_;
  const bool history_dynamics=static_cast<bool>(reference_dynamics_), history_joint_feedback=joint_velocity_feedback_enabled_;
  const auto publisher=state_pub_;
  std::ostringstream out;
  // Source-time interpolation must survive a JSON round trip at Unix-second
  // magnitudes; 16 significant digits can discard multiple double ULPs.
  out << std::setprecision(std::numeric_limits<double>::max_digits10) << std::boolalpha;
  const double age = std::max(0., feedback_age_) + (last_read_ > 0. ? std::max(0., now() - last_read_) : 0.);
  const bool fresh = connected_ && age < .2;
  const double published_unix = unix_now();
  out << "{\"arm_id\":" << json_quote(parameter("arm_id"))
      << ",\"gravity_sha256\":" << json_quote(parameter("gravity_sha256", "none"))
      << ",\"backend\":" << json_quote(simulation_ ? "ros2_control_sim" : "ros2_control_hardware")
      << ",\"enabled\":" << enabled_ << ",\"connected\":" << fresh
      << ",\"command_ready\":" << (armed_ && fresh && enabled_ && !physical_pending_ && fault_.empty() &&
          (!native_ || (firmware_position_control_ ?
            native_->joint_stream_ready && !native_->joint_stream_latched : native_->mit_ready)))
      << ",\"feedback_age\":" << age << ",\"positions\":";
  array(out, position_); out << ",\"velocities\":"; array(out, velocity_);
  out << ",\"feedback_timing\":{\"clock\":\"unix\",\"source\":"
      << json_quote(simulation_ ? "simulated_sample" : "driver_CAN_receive")
      << ",\"published_unix_s\":" << published_unix
      << ",\"sample_unix_s\":" << feedback_sample_unix_
      << ",\"motor_receive_unix_s\":";
  array(out, motor_receive_unix_); out << '}';
  const bool snapshot_active = tracking_snapshot_.valid && configured_ && active_ &&
    connected_ && enabled_ && armed_ && claimed_ &&
    velocity_claimed_ && !freedrive_ && !physical_pending_ && fault_.empty();
  out << ",\"tracking_snapshot\":{\"schema_version\":1,\"active\":" << snapshot_active
      << ",\"sequence\":" << tracking_snapshot_.sequence
      << ",\"reference_unix_s\":" << tracking_snapshot_.reference_unix
      << ",\"reference_monotonic_s\":" << tracking_snapshot_.reference_monotonic
      << ",\"sample_unix_s\":" << tracking_snapshot_.sample_unix
      << ",\"motor_receive_unix_s\":";
  array(out, tracking_snapshot_.motor_receive_unix);
  out << ",\"positions\":"; array(out, tracking_snapshot_.position);
  out << ",\"velocities\":"; array(out, tracking_snapshot_.velocity);
  out << ",\"target_positions\":"; array(out, tracking_snapshot_.reference_position);
  out << ",\"target_velocities\":"; array(out, tracking_snapshot_.reference_velocity);
  out << '}';
  out << ",\"position_source\":" << json_quote(precision_ ?
    (simulation_ ? "simulated_output" : "firmware_0x2a5_0x2a7") :
    (simulation_ ? "simulated_motor" : "motor_0x251_0x256"));
  if (precision_) {
    out << ",\"precision_mit\":{\"version\":1,\"motor_position_rad\":";
    array(out, motor_position_);
    out << ",\"map_offset_rad\":"; array(out, precision_->offset());
    out << ",\"integral_nm\":"; array(out, precision_->bias());
    out << ",\"outer_nm\":"; array(out, precision_->outer());
    out << ",\"seeded\":" << precision_hold_.has_value();
    if (precision_->native()) {
      out << ",\"native_mit\":{\"stiffness_scale\":" << precision_->scale()
          << ",\"kp_delta\":" << precision_->delta() << ",\"kp_span\":" << precision_->span()
          << ",\"inertia_trim\":" << precision_->trim() << ",\"inertia_kg_m2\":";
      array(out, precision_->inertias());
      out << ",\"scale_before_quantization\":"; array(out, precision_->factors());
      if (precision_hold_) {
        out << ",\"kp_codes\":"; array(out, precision_hold_->kp_codes);
        out << ",\"kd_codes\":"; array(out, precision_hold_->kd_codes);
      }
      out << '}';
    }
    if (precision_hold_) {
      out << ",\"motor_target_rad\":"; array(out, precision_hold_->position);
      out << ",\"velocity_rad_s\":"; array(out, precision_hold_->velocity);
      out << ",\"support_nm\":"; array(out, precision_hold_->torque);
    }
    out << '}';
  }
  out << ",\"firmware_joint_positions\":"; array(out, firmware_position_);
  out << ",\"actuation_mode\":" << json_quote(firmware_position_control_ ? "firmware_position" : "mit");
  out << ",\"firmware_position_control\":{\"offset_valid\":" << firmware_offset_valid_
      << ",\"response\":" << json_quote(firmware_cpv_response_ ? "cpv" : (firmware_direct_response_ ? "direct" : "planned"))
      << ",\"target_coordinate\":" << json_quote(firmware_cpv_response_ ? "motor" : "firmware_joint")
      << ",\"recover_cpv_mode\":" << firmware_recover_cpv_mode_
      << ",\"lead_limit_rad\":" << firmware_lead_limit_
      << ",\"recover_unchanged_mode\":" << firmware_recover_unchanged_mode_
      << ",\"cpv_extended_diagnostics\":" << firmware_cpv_extended_diagnostics_
      << ",\"cpv_bounded_hold_adoption\":" << firmware_cpv_bounded_hold_adoption_
      << ",\"holding_tcp_span_limit_m\":" << (firmware_hold_geometry_ ? piper_x_driver::detail::JointHoldGeometry::tcp_span_limit : 0.)
      << ",\"holding_tcp_speed_limit_m_s\":" << (firmware_hold_geometry_ ? piper_x_driver::detail::JointHoldGeometry::tcp_speed_limit : 0.)
      << ",\"holding_joint_span_rad\":" << (firmware_hold_geometry_ ? piper_x_driver::detail::JointHoldObservation::cpv_motor_span : 0.)
      << ",\"holding_model_urdf\":" << json_quote(firmware_hold_geometry_ ? firmware_hold_geometry_->model.urdf_path : "")
      << ",\"holding_tool_offset\":";
  array(out, firmware_hold_geometry_ ? firmware_hold_geometry_->tool : piper_x_driver::Vec3{});
  out
      << ",\"bounded_hold_adoption\":" << firmware_bounded_hold_adoption_
      << ",\"bounded_hold_adoption_used\":" << firmware_bounded_hold_adoption_used_
      << ",\"velocity_lead_horizon_s\":" << firmware_lead_horizon_
      << ",\"minimum_write_interval_s\":" << firmware_minimum_write_interval_
      << ",\"velocity_lead_limit_rad\":" << firmware_velocity_lead_limit_
      << ",\"velocity_lead_rate_rad_s\":" << firmware_velocity_lead_rate_
      << ",\"integral_gain_s_inv\":" << firmware_integral_gain_
      << ",\"integral_limit_rad\":" << firmware_integral_limit_
      << ",\"integral_rate_rad_s\":" << firmware_integral_rate_
      << ",\"integral_deadband_rad\":" << firmware_integral_deadband_
      << ",\"speed_percent\":" << firmware_speed_percent_ << ",\"coordinate_offset\":";
  array(out, firmware_offset_); out << ",\"target_positions\":"; array(out, firmware_target_);
  out << ",\"position_correction_rad\":"; array(out, firmware_correction_);
  out << ",\"velocity_lead_rad\":"; array(out, firmware_velocity_lead_);
  out << ",\"velocity_lead_axis_scale\":"; array(out,firmware_lead_axis_scale_);
  out << ",\"velocity_lead_schedule\":{\"enabled\":" << firmware_lead_scheduled_
      << ",\"low_speed_rad_s\":" << firmware_lead_low_speed_
      << ",\"high_speed_rad_s\":" << firmware_lead_high_speed_
      << ",\"low_horizons_s\":";
  array(out, firmware_lead_low_horizons_); out << '}';
  out << ",\"velocity_lead_extension\":{\"enabled\":" << firmware_fast_lead_
      << ",\"low_speed_rad_s\":" << firmware_fast_low_speed_
      << ",\"high_speed_rad_s\":" << firmware_fast_high_speed_ << ",\"horizons_s\":";
  array(out,firmware_fast_horizons_); out << '}';
  out << ",\"acceleration_feedforward\":{\"scale\":" << firmware_acceleration_scale_
      << ",\"filter_s\":" << firmware_acceleration_filter_
      << ",\"limit_rad_s2\":" << firmware_acceleration_limit_ << '}';
  out << ",\"reference_acceleration_rad_s2\":"; array(out, firmware_reference_acceleration_);
  out << ",\"position_feedback\":{\"gain\":" << firmware_feedback_gain_
      << ",\"filter_s\":" << firmware_feedback_filter_ << ",\"limit_rad\":" << firmware_feedback_limit_ << '}';
  out << ",\"position_feedback_velocity_gain_s\":"; array(out,firmware_feedback_velocity_gain_);
  out << ",\"position_feedback_reference_at_motor_time\":" << firmware_feedback_at_motor_time_;
  out << ",\"position_feedback_alignment\":{\"ready\":" << firmware_feedback_alignment_.ready
      << ",\"reason\":" << json_quote(firmware_feedback_alignment_.reason)
      << ",\"maximum_bracket_s\":" << firmware_feedback_alignment_.maximum_bracket << '}';
  out << ",\"position_feedback_request_rad\":"; array(out, firmware_position_feedback_request_);
  out << ",\"position_friction\":{\"enabled\":" << firmware_friction_position_enabled_
      << ",\"velocity_scale_rad_s\":" << firmware_friction_velocity_scale_ << ",\"amplitudes_rad\":";
  array(out,firmware_friction_amplitudes_); out << '}';
  out << ",\"position_friction_request_rad\":"; array(out,firmware_friction_request_);
  out << ",\"position_spatial\":{\"enabled\":" << firmware_spatial_enabled_
      << ",\"phase_source\":" << json_quote(firmware_spatial_reference_ ? "reference" : "motor")
      << ",\"velocity_scale_rad_s\":" << firmware_spatial_velocity_scale_
      << ",\"filter_s\":" << firmware_spatial_filter_ << ",\"amplitudes_rad\":";
  array(out,firmware_spatial_amplitudes_); out << ",\"periods_rad\":"; array(out,firmware_spatial_periods_);
  out << ",\"phases_rad\":";array(out,firmware_spatial_phases_);
  out << ",\"origins_rad\":";array(out,firmware_spatial_origins_);
  if(firmware_spatial_directional_) {
    out << ",\"directional_reference\":{\"negative_amplitudes_rad\":";array(out,firmware_spatial_negative_amplitudes_);
    out << ",\"negative_phases_rad\":";array(out,firmware_spatial_negative_phases_);out << '}';
  }
  out << '}';
  out << ",\"position_spatial_request_rad\":";array(out,firmware_spatial_request_);
  out << ",\"position_dither\":{\"enabled\":" << firmware_dither_enabled_
      << ",\"frequency_hz\":" << firmware_dither_frequency_
      << ",\"velocity_scale_rad_s\":" << firmware_dither_velocity_scale_ << ",\"amplitudes_rad\":";
  array(out,firmware_dither_amplitudes_);out << '}';
  out << ",\"position_dither_request_rad\":";array(out,firmware_dither_request_);
  out << ",\"native_mode\":" << json_quote(native_ ? native_->mode : "simulation")
      << ",\"ready\":" << (native_ ? native_->joint_stream_ready : armed_)
      << ",\"ever_ready\":" << (native_ ? native_->joint_stream_ever_ready : armed_)
      << ",\"latched\":" << (native_ ? native_->joint_stream_latched : !armed_) << '}';
  out << ",\"efforts\":"; array(out, effort_); out << ",\"target_positions\":"; array(out, held_);
  out << ",\"target_velocities\":"; array(out, target_velocity_);
  out << ",\"velocity_reference_source\":\"" << (velocity_claimed_ ? "controller" : "position_difference") << "\"";
  out << ",\"velocity_feedforward_scale\":" << velocity_feedforward_scale_;
  out << ",\"velocity_feedforward_joint_scale\":"; array(out, velocity_feedforward_joint_scale_);
  out << ",\"motion_friction_scale\":" << motion_friction_scale_;
  out << ",\"motion_friction_target_velocity\":" << (motion_friction_target_velocity_ ? "true" : "false");
  if (motion_friction_velocity_attenuation_) {
    out << ",\"motion_friction_velocity_attenuation\":{\"margins_rad_s\":";
    array(out, motion_friction_velocity_margin_);
    out << ",\"active\":" << (native_ && native_->reference_friction_velocity_attenuation_active());
    out << ",\"gains\":";
    array(out, native_ ? native_->reference_friction_velocity_gain() : Vec{{1.,1.,1.,1.,1.,1.}});
    out << ",\"maximum_motor_age_s\":0.03}";
  }
  if (motion_spatial_torque_enabled_) {
    out << ",\"motion_spatial_torque\":{\"enabled\":true,\"phase_source\":\"reference\",\"amplitudes_nm\":";
    array(out,motion_spatial_amplitudes_); out << ",\"periods_rad\":"; array(out,motion_spatial_periods_);
    out << ",\"phases_rad\":"; array(out,motion_spatial_phases_); out << ",\"origins_rad\":"; array(out,motion_spatial_origins_);
    out << ",\"torque_rates_nm_s\":"; array(out,motion_spatial_rates_);
    out << ",\"velocity_scale_rad_s\":" << motion_spatial_velocity_scale_ << ",\"filter_s\":" << motion_spatial_filter_;
    if (motion_spatial_j3_motor_phase_)
      out << ",\"j3_motor_phase\":{\"maximum_source_age_s\":" << motion_spatial_j3_maximum_age_
          << ",\"ready\":" << motion_spatial_j3_motor_ready_
          << ",\"position_rad\":" << motion_spatial_j3_phase_position_
          << ",\"calculation_unix_s\":" << motion_spatial_j3_calculation_unix_ << '}';
    if (motion_spatial_j4_motor_phase_)
      out << ",\"j4_motor_phase\":{\"maximum_source_age_s\":" << motion_spatial_j4_maximum_age_
          << ",\"ready\":" << motion_spatial_j4_motor_ready_
          << ",\"position_rad\":" << motion_spatial_j4_phase_position_
          << ",\"calculation_unix_s\":" << motion_spatial_j4_calculation_unix_ << '}';
    if (motion_spatial_j3_filter_ != motion_spatial_filter_)
      out << ",\"j3_filter_s\":" << motion_spatial_j3_filter_;
    if (motion_spatial_j3_phase_lead_fraction_ > 0.)
      out << ",\"j3_phase_lead_filter_fraction\":" << motion_spatial_j3_phase_lead_fraction_
          << ",\"j3_applied_phase_lead_rad\":" << motion_spatial_history_[2].phase_lead();
    if (motion_spatial_j3_zero_above_ > 0.)
      out << ",\"j3_velocity_taper\":{\"full_below_rad_s\":" << motion_spatial_j3_full_below_
          << ",\"zero_above_rad_s\":" << motion_spatial_j3_zero_above_ << '}';
    out << ",\"request_nm\":"; array(out,motion_spatial_torque_); out << '}';
  }
  if (native_) {
    out << ",\"native_applied_stiffness\":"; array(out, native_->applied_kp);
    out << ",\"native_applied_damping\":"; array(out, native_->applied_kd);
  }
  if (fixed_target_torque_probe_enabled_) {
    out << ",\"fixed_target_torque_probe\":{\"configured\":true";
    if (fixed_target_torque_probe_joint_ == 3)
      out << ",\"j4_amplitude_nm\":" << fixed_target_torque_probe_amplitude_;
    out << ",\"joint\":" << fixed_target_torque_probe_joint_ + 1
        << ",\"amplitude_nm\":" << fixed_target_torque_probe_amplitude_
        << ",\"duration_s\":" << FixedTargetTorqueProbe::duration
        << ",\"waveform\":" << json_quote(FixedTargetTorqueProbe::name(fixed_target_torque_probe_waveform_))
        << ",\"input_route\":" << json_quote(fixed_target_torque_probe_position_route_ ? "position" : "torque")
        << ",\"active\":" << fixed_target_torque_probe_.active()
        << ",\"complete\":" << fixed_target_torque_probe_.complete()
        << ",\"phase\":" << json_quote(fixed_target_torque_probe_.phase())
        << ",\"started_monotonic_s\":" << fixed_target_torque_probe_.started()
        << ",\"elapsed_s\":" << fixed_target_torque_probe_.elapsed()
        << ",\"reference_positions\":"; array(out,fixed_target_torque_probe_.reference());
    if (FixedTargetTorqueProbe::carrier_frequency(fixed_target_torque_probe_waveform_) > 0.)
      out << ",\"carrier_amplitude_nm\":" << FixedTargetTorqueProbe::carrier_amplitude(fixed_target_torque_probe_waveform_)
          << ",\"carrier_frequency_hz\":"
          << FixedTargetTorqueProbe::carrier_frequency(fixed_target_torque_probe_waveform_) << ",\"maximum_control_interval_s\":"
          << FixedTargetTorqueProbe::maximum_control_interval(fixed_target_torque_probe_waveform_)
          << ",\"base_request_nm\":" << fixed_target_torque_probe_.base_torque()
          << ",\"carrier_request_nm\":" << fixed_target_torque_probe_.carrier_torque();
    out << ",\"measured_origin\":"; array(out,fixed_target_torque_probe_.origin());
    out << ",\"request_nm\":"; array(out,fixed_target_torque_probe_.torque());
    Vec offset{};
    if (fixed_target_torque_probe_position_route_) offset[3]=fixed_target_torque_probe_.torque()[3]/96.;
    out << ",\"position_offset_rad\":";array(out,offset);
    out << ",\"last_rejection\":" << fixed_target_probe_rejection_json_ << '}';
  }
  if (reference_torque_dither_enabled_) {
    out << ",\"reference_torque_dither\":{\"enabled\":true,\"amplitudes_nm\":";
    array(out,reference_dither_amplitudes_);
    out << ",\"frequency_hz\":" << reference_dither_frequency_
        << ",\"velocity_scale_rad_s\":" << reference_dither_velocity_scale_
        << ",\"onset_time_s\":" << reference_dither_onset_time_
        << ",\"torque_rate_nm_s\":" << reference_dither_rate_ << ",\"request_nm\":";
    array(out,reference_dither_torque_);
    out << '}';
  }
  out << ",\"direct_analytic_velocity\":{\"configured\":" << direct_analytic_velocity_
      << ",\"active\":" << (direct_analytic_velocity_ && configured_ && active_ && armed_ && claimed_ && velocity_claimed_ &&
          !freedrive_ && !physical_pending_ && connected_ && enabled_ && fault_.empty())
      << ",\"encoding\":\"target_velocity_plus_joint_torque_residual\"}";
  out << ",\"position_integral_torque\":"; array(out, integral_torque_);
  if (reference_dynamics_) {
    const auto & cfg=reference_dynamics_->configuration();
    const auto & body=reference_dynamics_->payload();
    out << ",\"reference_dynamics\":{\"configured\":true,\"model_urdf\":"
        << json_quote(reference_dynamics_->model_path()) << ",\"scale\":" << cfg.scale
        << ",\"acceleration_filter_time_s\":" << cfg.filter_time
        << ",\"acceleration_limit_rad_s2\":" << cfg.acceleration_limit
        << ",\"payload_mass_kg\":" << body.mass_kg << ",\"payload_com_m\":"; array(out,body.com_m);
    out << ",\"payload_inertia_kg_m2\":[" << body.inertia[0][0] << ',' << body.inertia[0][1] << ','
        << body.inertia[0][2] << ',' << body.inertia[1][1] << ',' << body.inertia[1][2] << ',' << body.inertia[2][2] << ']';
    out << ",\"torque_limits_nm\":"; array(out,cfg.torque_limit);
    out << ",\"torque_rates_nm_s\":"; array(out,cfg.torque_rate);
    out << ",\"additional_joint_inertia_kg_m2\":"; array(out,cfg.additional_joint_inertia);
    out << ",\"request_nm\":"; array(out,reference_dynamics_->torque());
    out << ",\"unscaled_effort_nm\":"; array(out,reference_dynamics_->raw_effort());
    out << ",\"reference_acceleration_rad_s2\":"; array(out,reference_dynamics_->acceleration());
    out << ",\"active\":" << reference_dynamics_->active() << '}';
  }

  if (joint_velocity_feedback_enabled_) {
    out << ",\"joint_velocity_feedback\":{\"configured\":true,\"gain_nm_s_rad\":[";
    for (size_t i=0; i<6; ++i) { if(i)out<<','; out<<joint_velocity_feedback_config_[i].gain; }
    out << "],\"torque_limits_nm\":[";
    for (size_t i=0; i<6; ++i) { if(i)out<<','; out<<joint_velocity_feedback_config_[i].limit; }
    out << "],\"torque_rates_nm_s\":[";
    for (size_t i=0; i<6; ++i) { if(i)out<<','; out<<joint_velocity_feedback_config_[i].rate; }
    out << "],\"lead_zero_time_s\":[";
    for (size_t i=0; i<6; ++i) { if(i)out<<','; out<<joint_velocity_feedback_config_[i].lead_zero_time; }
    out << "],\"lead_pole_time_s\":[";
    for (size_t i=0; i<6; ++i) { if(i)out<<','; out<<joint_velocity_feedback_config_[i].lead_pole_time; }
    out << "],\"active_axes\":[";
    for (size_t i=0; i<6; ++i) { if(i)out<<','; out<<joint_velocity_feedback_[i].active(); }
    out << "],\"reasons\":[";
    for (size_t i=0; i<6; ++i) { if(i)out<<','; out<<json_quote(joint_velocity_feedback_[i].reason()); }
    out << "],\"filter_time_s\":" << joint_velocity_feedback_config_[0].filter_time
        << ",\"maximum_source_age_s\":" << joint_velocity_feedback_config_[0].maximum_age
        << ",\"request_nm\":"; array(out, joint_velocity_feedback_torque_);
    out << ",\"alignment_ready\":" << joint_velocity_alignment_.ready
        << ",\"alignment_reason\":" << json_quote(joint_velocity_alignment_.reason)
        << ",\"source_age_s\":"; array(out, joint_velocity_alignment_.age);
    out << ",\"reference_velocities\":"; array(out, joint_velocity_alignment_.velocity);
    out << '}';
  }
  out << ",\"position_integral_reference_at_motor_time\":[";
  for (size_t i=0; i<6; ++i) { if (i) out << ','; out << integral_reference_at_motor_time_[i]; }
  out << "],\"position_integral_reference_alignment\":{\"ready\":" << integral_reference_alignment_.ready
      << ",\"reason\":" << json_quote(integral_reference_alignment_.reason)
      << ",\"maximum_bracket_s\":" << integral_reference_alignment_.maximum_bracket;
  out << ",\"source_age_s\":"; array(out, integral_reference_alignment_.age);
  out << ",\"target_positions\":"; array(out, integral_reference_alignment_.position);
  out << '}';
  out << ",\"velocity_lead_horizon_s\":"; array(out, lead_horizon_);
  out << ",\"velocity_lead_torque\":"; array(out, lead_torque_);
  out << ",\"zero_velocity_bias_scale\":" << zero_velocity_bias_scale_;
  out << ",\"zero_velocity_bias_torque\":"; array(out, zero_velocity_torque_);
  out << ",\"position_quantization_compensation_scale\":" << position_quantization_compensation_scale_;
  if (position_quantization_compensation_mask_ != 0x3f) {
    out << ",\"position_quantization_compensation_axes\":[";
    for (unsigned i = 0; i < 6; ++i) {
      if (i) out << ',';
      out << bool(position_quantization_compensation_mask_ & (1u << i));
    }
    out << ']';
  }
  out << ",\"position_quantization_compensation_applied_scale\":" << position_quantization_compensation_applied_scale_;
  out << ",\"cartesian_position_feedback\":{\"configured\":" << (cartesian_feedback_ ? "true" : "false")
      << ",\"active\":" << (cartesian_feedback_ && cartesian_feedback_->active() ? "true" : "false")
      << ",\"stiffness_n_m\":" << (cartesian_feedback_ ? cartesian_feedback_->configuration().stiffness : 0.);
  if (cartesian_feedback_) {
    const auto & config = cartesian_feedback_->configuration();
    out << ",\"filter_time_s\":" << config.filter_time
        << ",\"deadband_m\":" << config.deadband << ",\"force_limit_n\":" << config.force_limit;
    out << ",\"torque_limits_nm\":"; array(out, config.torque_limit);
    out << ",\"torque_rates_nm_s\":"; array(out, config.torque_rate);
    if (config.reference_hold_delay > 0.)
      out << ",\"reference_hold\":{\"delay_s\":" << config.reference_hold_delay
          << ",\"quiet_elapsed_s\":" << cartesian_feedback_->reference_quiet_elapsed()
          << ",\"retiring_correction\":" << cartesian_feedback_->reference_holding() << '}';
  }
  out << ",\"damping_n_s_m\":" << (cartesian_feedback_ ? cartesian_feedback_->configuration().damping : 0.);
  out << ",\"damping_source\":\"" << (cartesian_feedback_ && cartesian_feedback_->configuration().damping_from_error ? "filtered_error" : "motor_velocity") << "\"";
  out << ",\"reference_at_motor_time\":" << reference_at_motor_time_;
  out << ",\"reference_alignment\":{\"ready\":" << reference_alignment_.ready
      << ",\"reason\":" << json_quote(reference_alignment_.reason)
      << ",\"maximum_bracket_s\":" << reference_alignment_.maximum_bracket;
  out << ",\"source_age_s\":"; array(out, reference_alignment_.age);
  out << ",\"target_positions\":"; array(out, reference_alignment_.position);
  out << ",\"target_velocities\":"; array(out, reference_alignment_.velocity);
  out << '}';
  out << ",\"damping_velocity_error_m_s\":";
  array(out, cartesian_feedback_ ? cartesian_feedback_->damping_velocity_error() : piper_x_driver::Vec3{});
  out << ",\"error_m\":";
  array(out, cartesian_feedback_ ? cartesian_feedback_->error() : piper_x_driver::Vec3{});
  out << ",\"torque_nm\":"; array(out, cartesian_feedback_ ? cartesian_feedback_->torque() : Vec{});
  out << '}';
  out << ",\"friction_scale_applied\":" << (native_ ? native_->friction_scale_applied : 0.);
  if (std::any_of(gravity_position_fraction_.begin(), gravity_position_fraction_.end(),
      [](double v) { return v != 1.; })) {
    out << ",\"gravity_position_fraction\":"; array(out, gravity_position_fraction_);
    out << ",\"gravity_torque_nm\":"; array(out, native_ ? native_->gravity : Vec{});
  }
  out << ",\"impedance\":{\"stiffness\":"; array(out, kp_);
  out << ",\"stiffness_limits\":"; array(out, stiffness_limits_);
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
      << ",\"freedrive\":{\"available\":" << !firmware_position_control_ << ",\"active\":" << freedrive_ << ",\"confirmed\":" << freedrive_ << '}'
      << ",\"control_rate_hz\":" << loop_rate_
      << ",\"ros2_control\":{\"claimed\":" << claimed_ << ",\"armed\":" << armed_
      << ",\"application_watchdog\":" << watchdog_enabled_
      << ",\"stopping\":" << (stop_requested_ || switch_pending_) << "}";
  const double lock_duration=now()-lock_acquired;
  lock.unlock();
  const double history_started=now();
  out << ",\"tracking_reference_history\":{\"schema_version\":1,\"capacity\":32,\"reference_space\":\"nominal_before_actuator_compensation\",\"actuation_mode\":"
      << json_quote(history_firmware ? "firmware_position" : "mit") << ",\"records\":[";
  for (size_t k = 0; k < history_count; ++k) {
    const size_t index = (history_next + history.size() -
                         history_count + k) % history.size();
    const auto & reference = history[index];
    if (k) out << ',';
    out << "{\"sequence\":" << reference.sequence
        << ",\"reference_unix_s\":" << reference.unix_time
        << ",\"reference_monotonic_s\":" << reference.monotonic_time
        << ",\"target_positions\":"; array(out, reference.position);
    out << ",\"target_velocities\":"; array(out, reference.velocity);
    out << ",\"control_cycle\":{\"schema_version\":1,\"sample_unix_s\":"
        << reference.sample_unix_time << ",\"period_s\":" << reference.control_period
        << ",\"epoch_first_sequence\":" << reference.control_epoch_first_sequence
        << ",\"motor_receive_unix_s\":"; array(out, reference.motor_receive_unix);
    out << ",\"positions\":"; array(out, reference.measured_position);
    out << ",\"velocities\":"; array(out, reference.measured_velocity);
    out << ",\"motor_rad\":"; array(out, reference.motor);
    out << ",\"output_rad\":"; array(out, reference.output);
    out << ",\"gravity_nm\":"; array(out, reference.gravity);
    out << ",\"effort_nm\":"; array(out, reference.effort);
    out << ",\"position_integral_torque_nm\":"; array(out, reference.integral_torque);
    out << ",\"velocity_lead_torque_nm\":"; array(out, reference.lead_torque);
    out << ",\"motion_spatial_torque_nm\":"; array(out, reference.spatial_torque);
    if (history_j3_motor_phase)
      out << ",\"j3_spatial_motor_phase\":{\"ready\":" << reference.j3_spatial_motor_ready
          << ",\"position_rad\":" << reference.j3_spatial_phase_position
          << ",\"calculation_unix_s\":" << reference.j3_spatial_calculation_unix << '}';
    if (history_j4_motor_phase)
      out << ",\"j4_spatial_motor_phase\":{\"ready\":" << reference.j4_spatial_motor_ready
          << ",\"position_rad\":" << reference.j4_spatial_phase_position
          << ",\"calculation_unix_s\":" << reference.j4_spatial_calculation_unix << '}';
    out << ",\"cartesian_torque_nm\":"; array(out, reference.cartesian_torque);
    if (history_firmware) {
      out << ",\"firmware_position_feedback\":{\"source_time_enabled\":" << history_source_time
          << ",\"alignment_ready\":" << reference.firmware_feedback_alignment_ready
          << ",\"reference_positions\":";
      array(out,reference.firmware_feedback_reference);
      out << ",\"reference_velocities\":"; array(out,reference.firmware_feedback_reference_velocity);
      out << ",\"velocity_error_rad_s\":"; array(out,reference.firmware_feedback_velocity_error);
      out << ",\"error_rad\":"; array(out,reference.firmware_feedback_error);
      out << ",\"request_rad\":"; array(out,reference.firmware_feedback_request); out << '}';
    }
    if (history_probe) {
      out << ",\"fixed_target_probe_torque_nm\":"; array(out,reference.fixed_target_probe_torque);
      out << ",\"fixed_target_probe_elapsed_s\":" << reference.fixed_target_probe_elapsed;
      out << ",\"fixed_target_probe_input_route\":" << json_quote(history_position_route ? "position" : "torque");
      Vec offset{};
      if (history_position_route) offset[3]=reference.fixed_target_probe_torque[3]/96.;
      out << ",\"fixed_target_probe_position_offset_rad\":";array(out,offset);
    }
    out << '}';
    if (history_dynamics) {
      out << ",\"reference_dynamics_torque_nm\":"; array(out, reference.reference_dynamics_torque);
      out << ",\"reference_acceleration_rad_s2\":"; array(out, reference.reference_acceleration);
    }
    if (history_joint_feedback) {
      out << ",\"joint_velocity_feedback_torque_nm\":";
      array(out, reference.joint_velocity_feedback_torque);
    }
    out << '}';
  }
  out << "]}";
  out << ",\"publication_timing\":{\"lock_duration_s\":" << lock_duration
      << ",\"history_serialization_duration_s\":" << now()-history_started << "}}";
  std_msgs::msg::String msg; msg.data = out.str(); publisher->publish(msg);
}

void PiperSystem::teardown() {
  if (executor_) executor_->cancel();
  if (thread_.joinable()) thread_.join();
  std::lock_guard<std::recursive_mutex> lock(mutex_);
  armed_ = false; configured_ = false; active_ = false; claimed_ = false;
  velocity_claimed_ = false; velocity_command_.fill(0.);
  reset_motion_spatial_torque();
  if (native_) {
    reset_motion_friction();
    try {
      if (native_->mode == "joint_stream" && !physical_pending_) native_->set_mode("joint_stream_hold");
      else native_->shutdown_hold();
    }
    catch (const std::exception & e) { RCLCPP_ERROR(rclcpp::get_logger("piper_hardware"), "Shutdown hold: %s", e.what()); }
  }
  // Native close retains a confirmed MIT hold; it never enters firmware drag.
  native_.reset(); arm_.reset(); fleet_.reset();
  timer_.reset(); enable_srv_.reset(); freedrive_srv_.reset(); stop_srv_.reset(); simulate_button_srv_.reset();
  watchdog_srv_.reset(); heartbeat_sub_.reset();
  switch_client_.reset(); state_pub_.reset(); parameters_callback_.reset(); executor_.reset(); node_.reset();
  if (writer_fd_ >= 0) { ::close(writer_fd_); writer_fd_ = -1; }
  if (identity_fd_ >= 0) { ::close(identity_fd_); identity_fd_ = -1; }
}
}  // namespace piper_control

PLUGINLIB_EXPORT_CLASS(piper_control::PiperSystem, hardware_interface::SystemInterface)
