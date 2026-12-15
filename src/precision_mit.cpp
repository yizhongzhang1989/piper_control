#include "piper_control/precision_mit.hpp"
#include <piper_x_driver/controller.hpp>

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace piper_control {
namespace {
void require(bool ok, const char *message) {
  if (!ok) throw std::invalid_argument(message);
}

double checked(double x, double lo, double hi) {
  require(std::isfinite(x) && lo <= x && x <= hi, "MIT precision value outside envelope");
  return x;
}

PrecisionMit::Vec field(const YAML::Node &node, const char *key, double lo, double hi) {
  const auto values = node[key].as<std::vector<double>>();
  require(values.size() == 6, "MIT precision field requires six axes");
  PrecisionMit::Vec result{};
  for (size_t i = 0; i < 6; ++i) result[i] = checked(values[i], lo, hi);
  return result;
}

double deadzone(double x, double width) {
  return std::copysign(std::max(0., std::abs(x) - width), x);
}
}  // namespace

PrecisionMit::PrecisionMit(const YAML::Node &profile, const std::string &arm, const std::string &tool) {
  const auto p = profile["precision_mit"];
  require(p["version"].as<int>() == 1 && p["arm_id"].as<std::string>() == arm &&
          p["end_effector"].as<std::string>() == tool, "MIT precision instance/tool mismatch");
  for (const auto &item : profile) {
    const auto key = item.first.as<std::string>();
    require(key == "precision_mit" || key == "kp" || key == "kd" || key == "native_mit" || key == "actuation_mode",
            "MIT precision cannot be mixed with other compensation profiles");
  }
  require(profile["actuation_mode"].as<std::string>() == "mit", "MIT precision requires MIT");
  if (const auto native = profile["native_mit"]) {
    require(!profile["kp"] && !profile["kd"], "Cannot mix native and equivalent MIT gains");
    const auto optional = static_cast<size_t>(native["kp_delta"].IsDefined()) +
                          static_cast<size_t>(native["kp_span"].IsDefined());
    require(native.IsMap() && native.size() == 7 + optional, "Expected exact native MIT schedule");
    const auto kp = native["kp_codes"].as<std::vector<int>>();
    const auto kd = native["kd_codes"].as<std::vector<int>>();
    require(kp.size() == 6 && kd.size() == 6, "Expected six native MIT gain codes");
    for (size_t i=0; i<6; ++i) {
      require(kp[i] >= 1 && kp[i] < 4095 && kd[i] > 2048 && kd[i] < 4095,
              "Invalid native MIT gains");
      kp_codes_[i] = kp[i];
      kd_codes_[i] = kd[i];
    }
    inertia_ref_ = field(native, "inertia_ref", 1e-6, 10.);
    outer_stiffness_ = field(native, "outer_stiffness", .01, 500.);
    stiffness_ = checked(native["stiffness_scale"].as<double>(), .75, 1.25);
    trim_ = checked(native["inertia_trim"].as<double>(), 0., .02);
    slew_ = checked(native["slew_per_s"].as<double>(), .001, .02);
    if (native["kp_delta"]) delta_ = checked(native["kp_delta"].as<double>(), -5., 5.);
    if (native["kp_span"]) span_ = checked(native["kp_span"].as<double>(), 0., 5.);
    require(std::abs(delta_) + span_ <= 5. &&
            ((delta_ == 0. && span_ == 0.) || (stiffness_ == 1. && trim_ == 0.)),
            "Native Kp offset/span cannot stack with scale or trim");
    native_ = true;
  } else {
    field(profile, "kp", .01, 500.);
    field(profile, "kd", .01, 100.);
  }
  lead_ = field(p, "dynamic_position_lead_s", -.02, .02);
  delay_ = checked(p["integral_reference_delay_s"].as<double>(), 0., .025);
  ki_ = field(p, "integral_gain", 0., 500.);
  irate_ = field(p, "integral_rate_nm_s", 0., 1.5);
  ilimit_ = field(p, "integral_limit_nm", 0., 2.);
  const auto outer = p["outer_correction"];
  gain_ = field(outer, "gain", 0., 1.75);
  cutoff_ = field(outer, "cutoff_hz", 1., 5.);
  bound_ = field(outer, "max_position_rad", 0., .004);
  rate_ = field(outer, "max_torque_rate_nm_s", .001, 15.);
  limit_ = field(outer, "total_torque_limit_nm", .001, 2.5);
  friction_ = field(outer, "friction_position_rad", -.003, .003);
  acceleration_ = field(outer, "acceleration_position_s2", -.003, .003);
  deadband_ = field(outer, "position_deadband_rad", 0., .00035);
  scale_ = checked(outer["friction_velocity_scale_rad_s"].as<double>(), .02, .1);
  for (size_t i = 0; i < 6; ++i) {
    checked(gain_[i], 0., i < 3 ? 1. : 1.75);
    checked(bound_[i], 1e-9, i < 3 ? .0025 : .004);
    checked(limit_[i], 0., Vec{2.5,2.5,2.5,.6,.3,.2}[i]);
    checked(ilimit_[i], 0., Vec{1.,2.,2.,.6,.4,.3}[i]);
    checked(irate_[i], 0., Vec{.5,1.5,1.5,.3,.15,.08}[i]);
  }
  const auto m = p["j2_static_encoder_map"];
  knots_ = m["knots"].as<std::vector<double>>();
  coefficients_ = m["coefficients"].as<std::vector<double>>();
  cv_ = checked(m["velocity_coefficient_s"].as<double>(), -.02, .02);
  const size_t n = coefficients_.size();
  require(m["degree"].as<int>() == 3 && n >= 4 && n <= 128 && knots_.size() == n + 4,
          "Expected a clamped cubic J2 map");
  for (double x : knots_) checked(x, -3.2, 3.2);
  require(std::is_sorted(knots_.begin(), knots_.end()) && knots_[0] == knots_[3] &&
          knots_[n] == knots_.back(), "Invalid J2 knots");
  for (size_t i = 0; i < n; ++i) {
    checked(coefficients_[i], -.03, .03);
    if (i) {
      require(knots_[i+3] > knots_[i], "Degenerate J2 knot interval");
      checked(3. * (coefficients_[i] - coefficients_[i-1]) / (knots_[i+3] - knots_[i]), -.2, .2);
    }
  }
}

double PrecisionMit::map(double q) const {
  checked(q, knots_.front(), knots_.back());
  const size_t k = std::min<size_t>(coefficients_.size()-1,
    std::upper_bound(knots_.begin(), knots_.end(), q) - knots_.begin() - 1);
  double d[4];
  for (size_t j = 0; j <= 3; ++j) d[j] = coefficients_[k-3+j];
  for (size_t r = 1; r <= 3; ++r) {
    for (size_t j = 3; j >= r; --j) {
      const size_t i = k-3+j;
      const double a = (q-knots_[i]) / (knots_[i+4-r]-knots_[i]);
      d[j] += (1.-a)*(d[j-1]-d[j]);
    }
  }
  return d[3];
}

// The absolute knobs use protocol units, not equivalent Nm/rad. At ±20%
// of reference inertia the bilateral schedule reaches its requested ends.
double PrecisionMit::factor(size_t axis, double ratio) const {
  if (delta_ != 0. || span_ != 0.) {
    const double shift = delta_ + span_ * std::clamp((ratio-1.)/.20, -1., 1.);
    return 1. + shift * 4095. / (500. * kp_codes_[axis]);
  }
  return std::max(.75, stiffness_ - trim_*std::clamp((1.-ratio)/.30, 0., 1.));
}

int PrecisionMit::code(size_t axis, double factor) const {
  const int result = static_cast<int>(std::floor(kp_codes_[axis]*factor+.5));
  require(result >= 1 && result < 4095, "Scheduled Kp outside native code range");
  return result;
}

void PrecisionMit::configure_native(const piper_x_driver::ArmGravityModel *model,
                                    Vec &kp, Vec &kd, Vec &limits) {
  if (!native_) return;
  require(model != nullptr, "Native MIT requires an instance inertia model");
  model_ = model;
  factors_.fill(1.);
  for (size_t i=0; i<6; ++i) {
    kp[i] = checked(kp_codes_[i]*piper_x_driver::MIT_KP_LSB[i], .01, 500.);
    kd[i] = checked((kd_codes_[i]*10./4095.-5.)*piper_x_driver::MIT_GAIN_SCALE[i], .001, 100.);
    // Check both ends before opening CAN. Reserve only the required peak
    // for this profile: a downstream clamp would invalidate the raw codes.
    code(i, factor(i, .5));
    const int peak = std::max(kp_codes_[i], code(i, factor(i, 1.8)));
    const double required = peak*piper_x_driver::MIT_KP_LSB[i];
    checked(required, .01, piper_x_driver::EXPERIMENTAL_JOINT_STIFFNESS_CEILINGS[i]);
    limits[i] = std::max(limits[i], required);
  }
}

void PrecisionMit::seed(const Vec &output, const Vec &motor, const Vec &kp, const Vec &kd) {
  Vec offset{};
  for (size_t i = 0; i < 6; ++i) {
    checked(kp[i], piper_x_driver::MIT_KP_LSB[i], 500.);
    checked(kd[i], piper_x_driver::MIT_KD_LSB[i], 5.*piper_x_driver::MIT_GAIN_SCALE[i]);
    offset[i] = checked(motor[i]-output[i], -.05, .05);
  }
  const double correction = map(output[1]);
  offset_ = residual_ = offset;
  residual_[1] -= correction;
  last_ = Target{};
  last_.position = motor;
  last_.kp = kp;
  last_.kd = kd;
  if (native_) {
    require(model_ != nullptr, "Native MIT is not configured");
    factors_.fill(1.);
    inertia_ = model_->inertias(output);
    last_.native_gains = true;
    last_.kp_codes = kp_codes_;
    last_.kd_codes = kd_codes_;
  }
  last_.precision_encoding = true;
  last_.direct_analytic_velocity = true;
  last_.position_quantization_compensation_scale = 1.;
  bias_ = outer_ = filtered_ = {};
  seeded_ = true;
  freeze();
}

PrecisionMit::Target PrecisionMit::freeze() {
  last_.velocity.fill(0.);
  previous_v_.fill(0.);
  count_ = next_ = 0;
  clock_ = 0.;
  return last_;
}

PrecisionMit::Target PrecisionMit::advance(
    const Vec &q, const Vec &v, const Vec &output, const Vec &motor,
    const Vec &speed, const Vec &lower, const Vec &upper, double dt) {
  require(seeded_, "MIT precision needs explicit measured seed");
  checked(dt, .0005, .02);
  const double now = clock_ + dt, at = now - delay_;
  Point right{now, q}, left = right;
  for (size_t j = 0; j < count_; ++j) {
    left = history_[(next_ + history_.size() - 1 - j) % history_.size()];
    if (left.t <= at) break;
    right = left;
  }
  const double blend = right.t > left.t ? std::clamp((at-left.t)/(right.t-left.t), 0., 1.) : 0.;
  Target command = last_;
  Vec factors = factors_, inertia = inertia_;
  if (native_) {
    inertia = model_->inertias(output);
    for (size_t i=0; i<6; ++i) {
      const double ratio = checked(inertia[i]/inertia_ref_[i], .5, 1.8);
      const double goal = factor(i, ratio);
      factors[i] += std::clamp(goal-factors[i], -slew_*dt, slew_*dt);
      command.kp_codes[i] = code(i, factors[i]);
      command.kp[i] = command.kp_codes[i]*piper_x_driver::MIT_KP_LSB[i];
    }
  }
  Vec bias{}, outer{}, filtered{}, offset{}, residual = residual_;
  for (size_t i = 0; i < 6; ++i) {
    const double ref = left.q[i] + blend*(right.q[i]-left.q[i]);
    const double error = ref - output[i];
    const double a = count_ ? std::clamp((v[i]-previous_v_[i])/dt, -2.5, 2.5) : 0.;
    const double requested = q[i] + lead_[i]*v[i];
    checked(requested, lower[i], upper[i]);
    checked(requested-output[i], -.035, .035);
    const double model = i == 1 ? map(output[i]) + cv_*speed[i] : 0.;
    const double measured = checked(motor[i]-output[i]-model, -.05, .05);
    if (output[i] != 0.) {
      residual[i] += std::clamp(-std::expm1(-2.*M_PI*dt)*(measured-residual[i]), -.005*dt, .005*dt);
    } else {
      checked(motor[i]-offset_[i], -.00732-std::abs(speed[i])*.025, .00732+std::abs(speed[i])*.025);
    }
    offset[i] = checked(residual[i] + (i == 1 ? map(requested) : 0.), -.05, .05);
    command.position[i] = checked(requested + offset[i], lower[i], upper[i]);
    checked(command.position[i]-motor[i], -.045, .045);
    command.velocity[i] = checked(v[i] + lead_[i]*a, -3., 3.);
    const double change = std::clamp(ki_[i]*deadzone(error, .0002), -irate_[i], irate_[i]);
    bias[i] = std::clamp(bias_[i]+dt*change, -ilimit_[i], ilimit_[i]);
    const double bounded = std::clamp(gain_[i]*deadzone(error, deadband_[i]), -bound_[i], bound_[i]);
    filtered[i] = filtered_[i] - std::expm1(-2.*M_PI*cutoff_[i]*dt)*(bounded-filtered_[i]);
    const double ff = checked(friction_[i]*std::tanh(v[i]/scale_) + acceleration_[i]*a, -.003, .003);
    const double demand = checked((native_ ? outer_stiffness_[i] : command.kp[i])*(filtered[i]+ff), -limit_[i], limit_[i]);
    outer[i] = outer_[i] + std::clamp(demand-outer_[i], -rate_[i]*dt, rate_[i]*dt);
    command.torque[i] = bias[i]+outer[i];
  }
  history_[next_] = {now, q};
  next_ = (next_+1) % history_.size();
  count_ = std::min(count_+1, history_.size());
  clock_ = now;
  previous_v_ = v;
  bias_ = bias;
  filtered_ = filtered;
  outer_ = outer;
  residual_ = residual;
  factors_ = factors;
  inertia_ = inertia;
  offset_ = offset;
  return last_ = command;
}
}  // namespace piper_control
