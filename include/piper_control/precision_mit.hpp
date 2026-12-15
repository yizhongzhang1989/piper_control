#pragma once

#include <array>
#include <vector>
#include <yaml-cpp/yaml.h>
#include <piper_x_driver/can_protocol.hpp>
#include <piper_x_driver/gravity.hpp>

namespace piper_control {

// All public positions are output angles. Only the final actuator command is
// translated into motor coordinates. No allocation or I/O in advance().
class PrecisionMit {
 public:
  using Vec = std::array<double, 6>;
  using Target = piper_x_driver::MitTarget;
  PrecisionMit(const YAML::Node &profile, const std::string &arm, const std::string &tool);
  void configure_native(const piper_x_driver::ArmGravityModel *model, Vec &kp, Vec &kd, Vec &limits);
  bool native() const { return native_; }
  const Vec &inertias() const { return inertia_; }
  const Vec &factors() const { return factors_; }
  double scale() const { return stiffness_; }
  double trim() const { return trim_; }
  double delta() const { return delta_; }
  double span() const { return span_; }
  void seed(const Vec &output, const Vec &motor, const Vec &kp, const Vec &kd);
  Target advance(const Vec &q, const Vec &v, const Vec &output, const Vec &motor,
                 const Vec &speed, const Vec &lower, const Vec &upper, double dt);
  Target freeze();
  const Target &target() const { return last_; }
  const Vec &bias() const { return bias_; }
  const Vec &outer() const { return outer_; }
  const Vec &offset() const { return offset_; }
  double map(double q) const;

 private:
  double factor(size_t axis, double ratio) const;
  int code(size_t axis, double factor) const;
  struct Point { double t{}; Vec q{}; };
  std::array<Point, 64> history_{};
  size_t next_{}, count_{};
  double clock_{}, delay_, scale_, cv_;
  std::vector<double> knots_, coefficients_;
  Vec lead_, gain_, cutoff_, bound_, rate_, limit_, friction_, acceleration_, deadband_;
  Vec ki_, irate_, ilimit_;
  Vec residual_{}, offset_{}, previous_v_{}, filtered_{}, outer_{}, bias_{};
  Target last_{};
  bool seeded_{}, native_{};
  const piper_x_driver::ArmGravityModel *model_{};
  std::array<int, 6> kp_codes_{}, kd_codes_{};
  Vec inertia_ref_{}, inertia_{}, factors_{}, outer_stiffness_{};
  double stiffness_{1.}, trim_{}, slew_{.02}, delta_{}, span_{};
};
}  // namespace piper_control
