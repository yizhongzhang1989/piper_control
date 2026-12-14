#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
#include <piper_x_driver/gravity.hpp>

namespace piper_control {

// Experimental bounded Cartesian position/velocity feedback at a fixed tool
// point. Nominal joint references are never modified. The hardware owner gates
// and resets this law on every stop, ownership loss, fault and teaching path.
class CartesianPositionFeedback {
public:
  using Vec = piper_x_driver::Vec6;
  using Point = piper_x_driver::Vec3;
  struct Configuration {
    double stiffness{0.};              // N/m; zero disables the feature.
    double damping{0.};                // Ns/m, desired minus measured TCP velocity.
    bool damping_from_error{false};     // Optional filtered derivative of TCP error.
    double velocity_filter_time{.02};   // s, only used for error-derived damping.
    double deadband{.00025};           // m, radial encoder deadband.
    double force_limit{2.};            // N, radial force saturation.
    double filter_time{.02};           // s, torque low-pass time constant.
    double error_limit{.01};           // m, local tracking error envelope.
    double reference_hold_delay{0.};   // s; zero keeps legacy constant-reference feedback.
    Point tool_offset{{0., 0., 0.}};
    Vec torque_limit{{.6, .8, .8, .3, .2, .08}};
    Vec torque_rate{{10., 10., 10., 3., 2., 1.}};
  };

  CartesianPositionFeedback(const piper_x_driver::ArmChainModel & model,
                            const Configuration & config) : model_(model), config_(config)
  {
    bounded(config_.stiffness, 0., 3000.);
    bounded(config_.damping, 0., 50.);
    bounded(config_.velocity_filter_time, .005, .1);
    bounded(config_.deadband, 0., .001);
    bounded(config_.force_limit, .001, 5.);
    bounded(config_.filter_time, .005, .1);
    bounded(config_.error_limit, .002, .02);
    if (config_.reference_hold_delay != 0.) bounded(config_.reference_hold_delay, .05, 1.);
    for (double v : config_.tool_offset) bounded(v, -.5, .5);
    for (size_t j = 0; j < 6; ++j) {
      bounded(config_.torque_limit[j], 0., 1.);
      bounded(config_.torque_rate[j], .001, 20.);
      for (double v : model_.joint_xyz[j]) bounded(v, -2., 2.);
      for (const auto & row : model_.joint_rot[j]) for (double v : row) bounded(v, -1.000001, 1.000001);
      for (size_t a = 0; a < 3; ++a) for (size_t b = 0; b < 3; ++b) {
        double dot = 0.;
        for (size_t k = 0; k < 3; ++k) dot += model_.joint_rot[j][k][a] * model_.joint_rot[j][k][b];
        if (std::abs(dot - (a == b ? 1. : 0.)) > 1e-6)
          throw std::invalid_argument("Cartesian feedback model rotation is not orthonormal");
      }
      const auto & r = model_.joint_rot[j];
      const double determinant = r[0][0]*(r[1][1]*r[2][2]-r[1][2]*r[2][1]) -
        r[0][1]*(r[1][0]*r[2][2]-r[1][2]*r[2][0]) + r[0][2]*(r[1][0]*r[2][1]-r[1][1]*r[2][0]);
      if (std::abs(determinant-1.) > 1e-6)
        throw std::invalid_argument("Cartesian feedback model rotation must be proper");
    }
  }

  void reset() {
    torque_.fill(0.); error_.fill(0.); previous_error_.fill(0.);
    damping_velocity_error_.fill(0.); previous_error_valid_ = false; active_ = false;
    quiet_reference_.fill(0.); quiet_reference_valid_=false;
    reference_quiet_elapsed_=0.; reference_holding_=false;
  }
  const Vec & torque() const { return torque_; }
  const Point & error() const { return error_; }
  const Point & damping_velocity_error() const { return damping_velocity_error_; }
  bool active() const { return active_; }
  bool reference_holding() const { return reference_holding_; }
  double reference_quiet_elapsed() const { return reference_quiet_elapsed_; }
  const Configuration & configuration() const { return config_; }

  // Apply the original current-reference envelope even when a caller uses
  // a historical reference for the force computation. Alignment must not
  // hide a present target jump or an excessive tracking error.
  bool within_envelope(const Vec & actual, const Vec & target) const {
    for (size_t j=0; j<6; ++j)
      if (!std::isfinite(actual[j]) || !std::isfinite(target[j]) ||
          std::abs(target[j]-actual[j])>.03) return false;
    const auto a=piper_x_driver::fast_fk_with_model(model_,actual,config_.tool_offset);
    const auto b=piper_x_driver::fast_fk_with_model(model_,target,config_.tool_offset);
    double error2=0.;
    for (size_t k=0;k<3;++k) error2+=std::pow(b.centers[6][k]-a.centers[6][k],2);
    return std::isfinite(error2) && error2<=config_.error_limit*config_.error_limit;
  }

  const Vec & advance(const Vec & actual, const Vec & target, double period,
                     const Vec & actual_velocity = Vec{}, const Vec & target_velocity = Vec{}) {
    for (double v : actual) if (!std::isfinite(v)) throw std::invalid_argument("Nonfinite Cartesian feedback position");
    for (double v : target) if (!std::isfinite(v)) throw std::invalid_argument("Nonfinite Cartesian feedback target");
    for (double v : actual_velocity) if (!std::isfinite(v)) throw std::invalid_argument("Nonfinite Cartesian feedback velocity");
    for (double v : target_velocity) if (!std::isfinite(v)) throw std::invalid_argument("Nonfinite Cartesian feedback reference velocity");
    if (!std::isfinite(period)) throw std::invalid_argument("Nonfinite Cartesian feedback period");
    if (config_.stiffness == 0. || period < .0001 || period > .02) { reset(); return torque_; }
    for (size_t j = 0; j < 6; ++j) if (std::abs(target[j]-actual[j]) > .03) { reset(); return torque_; }
    const auto fk = piper_x_driver::fast_fk_with_model(model_, actual, config_.tool_offset);
    const auto desired = piper_x_driver::fast_fk_with_model(model_, target, config_.tool_offset);
    double norm2 = 0.;
    for (size_t k = 0; k < 3; ++k) {
      error_[k] = desired.centers[6][k] - fk.centers[6][k];
      norm2 += error_[k]*error_[k];
    }
    const double norm = std::sqrt(norm2);
    if (!std::isfinite(norm) || norm > config_.error_limit) { reset(); return torque_; }
    if (config_.reference_hold_delay > 0.) {
      bool quiet=true, same=quiet_reference_valid_;
      for (size_t j=0;j<6;++j) {
        quiet=quiet && std::abs(target_velocity[j])<=1e-6;
        same=same && std::abs(target[j]-quiet_reference_[j])<=1e-9;
      }
      if (!quiet || !same) {
        reference_quiet_elapsed_=quiet ? period : 0.;
        quiet_reference_=target; quiet_reference_valid_=quiet;
      } else reference_quiet_elapsed_=std::min(1.,reference_quiet_elapsed_+period);
      reference_holding_=reference_quiet_elapsed_>=config_.reference_hold_delay;
      if (reference_holding_) {
        // Reference is fixed, not a claim that the arm is stationary. Retire
        // only this outer correction at the original per-axis slew limit.
        // Joint impedance, target, gravity and completion checks are unchanged.
        damping_velocity_error_.fill(0.); previous_error_valid_=false;
        active_=false;
        for (size_t j=0;j<6;++j) {
          const double step=config_.torque_rate[j]*period;
          torque_[j]+=std::clamp(-torque_[j],-step,step);
          active_=active_ || torque_[j]!=0.;
        }
        return torque_;
      }
    }
    active_ = true;
    const double magnitude = config_.stiffness * std::max(0., norm-config_.deadband);
    Point force{};
    if (norm > 0.) for (size_t k = 0; k < 3; ++k) force[k] = error_[k]*magnitude/norm;
    if (config_.damping > 0.) {
      if (config_.damping_from_error) {
        const double velocity_alpha = period/(config_.velocity_filter_time+period);
        for (size_t k = 0; k < 3; ++k) {
          const double difference = previous_error_valid_ ? (error_[k]-previous_error_[k])/period : 0.;
          damping_velocity_error_[k] += velocity_alpha*(difference-damping_velocity_error_[k]);
        }
      } else {
        const auto measured_velocity = point_velocity(fk, actual_velocity);
        const auto desired_velocity = point_velocity(desired, target_velocity);
        for (size_t k = 0; k < 3; ++k)
          damping_velocity_error_[k] = desired_velocity[k]-measured_velocity[k];
      }
      for (size_t k = 0; k < 3; ++k)
        force[k] += config_.damping*damping_velocity_error_[k];
    }
    previous_error_ = error_; previous_error_valid_ = true;
    double force_norm = 0.;
    for (double v : force) force_norm += v*v;
    force_norm = std::sqrt(force_norm);
    if (force_norm > config_.force_limit)
      for (double & v : force) v *= config_.force_limit/force_norm;
    const double alpha = period/(config_.filter_time+period);
    for (size_t j = 0; j < 6; ++j) {
      Point r{}, column{};
      for (size_t k = 0; k < 3; ++k) r[k] = fk.centers[6][k]-fk.origins[j][k];
      const auto & z = fk.axes[j];
      column = {{z[1]*r[2]-z[2]*r[1], z[2]*r[0]-z[0]*r[2], z[0]*r[1]-z[1]*r[0]}};
      double desired_torque = 0.;
      for (size_t k = 0; k < 3; ++k) desired_torque += column[k]*force[k];
      desired_torque = std::clamp(desired_torque, -config_.torque_limit[j], config_.torque_limit[j]);
      const double step = config_.torque_rate[j]*period;
      torque_[j] += std::clamp(alpha*(desired_torque-torque_[j]), -step, step);
      torque_[j] = std::clamp(torque_[j], -config_.torque_limit[j], config_.torque_limit[j]);
    }
    return torque_;
  }

private:
  static Point point_velocity(const piper_x_driver::FkResult & fk, const Vec & velocity) {
    Point out{};
    for (size_t j = 0; j < 6; ++j) {
      const auto & z = fk.axes[j];
      Point r{};
      for (size_t k = 0; k < 3; ++k) r[k] = fk.centers[6][k]-fk.origins[j][k];
      out[0] += velocity[j]*(z[1]*r[2]-z[2]*r[1]);
      out[1] += velocity[j]*(z[2]*r[0]-z[0]*r[2]);
      out[2] += velocity[j]*(z[0]*r[1]-z[1]*r[0]);
    }
    return out;
  }
  static void bounded(double value, double lower, double upper) {
    if (!std::isfinite(value) || value < lower || value > upper)
      throw std::invalid_argument("Invalid bounded Cartesian position feedback configuration");
  }
  piper_x_driver::ArmChainModel model_;
  Configuration config_;
  Vec torque_{};
  Point error_{};
  Point previous_error_{};
  Point damping_velocity_error_{};
  bool previous_error_valid_{false};
  bool active_{false};
  Vec quiet_reference_{};
  bool quiet_reference_valid_{false};
  double reference_quiet_elapsed_{0.};
  bool reference_holding_{false};
};

}  // namespace piper_control
