#pragma once

#include "piper_x_driver/can_protocol.hpp"
#include "piper_x_driver/gravity.hpp"
#include <algorithm>
#include <cmath>
#include <deque>
#include <iterator>
#include <memory>
#include <optional>
#include <stdexcept>

namespace piper_x_driver::detail {

// Frozen geometry used only to bound a holding observation; no actuator output.
struct JointHoldGeometry {
  ArmChainModel model;
  Vec3 tool;
  static constexpr double tcp_span_limit = .00075;
  static constexpr double tcp_speed_limit = .1;

  JointHoldGeometry(const ArmChainModel & chain, const Vec3 & offset) : model(chain), tool(offset) {
    for (double v : tool) if (!std::isfinite(v))
      throw std::invalid_argument("Holding geometry requires finite tool offset");
    for (const auto & xyz : model.joint_xyz) for (double v : xyz)
      if (!std::isfinite(v)) throw std::invalid_argument("Holding geometry requires finite chain");
    for (const auto & rot : model.joint_rot) for (const auto & row : rot) for (double v : row)
      if (!std::isfinite(v)) throw std::invalid_argument("Holding geometry requires finite rotations");
  }

  double tcp_speed(const Vec6 & q, const Vec6 & velocity) const {
    for (size_t i=0; i<6; ++i)
      if (!std::isfinite(q[i]) || !std::isfinite(velocity[i]))
        throw std::invalid_argument("Holding velocity requires finite joint feedback");
    const auto fk = fast_fk_with_model(model, q, tool);
    Vec3 v{};
    for (size_t i=0; i<6; ++i) {
      const Vec3 r{{fk.centers[6][0]-fk.origins[i][0], fk.centers[6][1]-fk.origins[i][1],
                    fk.centers[6][2]-fk.origins[i][2]}};
      const auto & a = fk.axes[i];
      v[0] += (a[1]*r[2]-a[2]*r[1])*velocity[i];
      v[1] += (a[2]*r[0]-a[0]*r[2])*velocity[i];
      v[2] += (a[0]*r[1]-a[1]*r[0])*velocity[i];
    }
    const double result=std::hypot(v[0],v[1],v[2]);
    if (!std::isfinite(result)) throw std::invalid_argument("Holding TCP speed is not finite");
    return result;
  }

  double span_bound(const Vec6 & lo, const Vec6 & hi) const {
    auto norm = [](const Vec3 & v) { return std::hypot(v[0], v[1], v[2]); };
    Vec6 center{}; double total_span = 0., reach = norm(tool);
    for (size_t i=0; i<6; ++i) {
      if (!std::isfinite(lo[i]) || !std::isfinite(hi[i]) || hi[i] < lo[i])
        throw std::invalid_argument("Holding geometry requires finite ordered joint bounds");
      center[i] = (lo[i]+hi[i])*.5;
      total_span += hi[i]-lo[i]; reach += norm(model.joint_xyz[i]);
    }
    const auto fk = fast_fk_with_model(model, center, tool);
    double bound = 0.;
    // Every downstream radius is <= reach. For any revolute coordinate,
    // ||d J_i / d q_j|| <= 2*reach (axis rotation plus relative-tip rotation).
    // The box is at most total_span/2 from its center in joint L1 distance.
    // Thus ||J_i(q)|| <= ||J_i(center)|| + reach*total_span everywhere in it.
    // Integrating along the segment between ANY two points in the box gives
    // a conservative TCP diameter, including asynchronous joint combinations.
    for (size_t i=0; i<6; ++i) {
      const Vec3 r{{fk.centers[6][0]-fk.origins[i][0], fk.centers[6][1]-fk.origins[i][1],
                    fk.centers[6][2]-fk.origins[i][2]}};
      const auto & a = fk.axes[i];
      const Vec3 j{{a[1]*r[2]-a[2]*r[1], a[2]*r[0]-a[0]*r[2], a[0]*r[1]-a[1]*r[0]}};
      bound += (norm(j)+reach*total_span)*(hi[i]-lo[i]);
    }
    if (!std::isfinite(bound)) throw std::invalid_argument("Holding geometry bound is not finite");
    return bound;
  }
};

// Fixed observation of an already enabled J or CPV hold. This does not classify
// velocity pulses as noise or establish mechanical stillness. It is not a
// substitute for the ordinary stationary gate when changing control modes.
class JointHoldObservation {
public:
  explicit JointHoldObservation(int expected_mode = 1,
      std::shared_ptr<const JointHoldGeometry> geometry = {}, bool low_ki_restoration = false, bool pp_restoration = false, bool ki900_restoration = false)
    : expected_mode_(expected_mode), geometry_(std::move(geometry)), low_ki_restoration_(low_ki_restoration), pp_restoration_(pp_restoration), ki900_restoration_(ki900_restoration) {
    if (expected_mode != 1 && expected_mode != 5)
      throw std::invalid_argument("Bounded adoption requires J or CPV position mode");
    if (expected_mode == 5 && !geometry_)
      throw std::invalid_argument("Bounded CPV adoption requires explicit holding geometry");
    if (pp_restoration && (expected_mode != 5 || low_ki_restoration))
      throw std::invalid_argument("PP restoration requires separate CPV holding policy");
    if (ki900_restoration && (!low_ki_restoration || pp_restoration || expected_mode != 5))
      throw std::invalid_argument("Ki900 recovery requires separate low-Ki CPV proof");
    if (low_ki_restoration && expected_mode != 5)
      throw std::invalid_argument("Low Ki restoration requires CPV holding");
  }
  int expected_mode() const noexcept { return expected_mode_; }
  bool low_ki_restoration() const noexcept { return low_ki_restoration_; }
  bool pp_restoration() const noexcept { return pp_restoration_; }
  std::string label() const { return expected_mode_ == 5 ? "Bounded CPV adoption " : "Bounded J adoption "; }
  static constexpr double duration = .12;
  static constexpr Vec6 speed_bounds{{.06, .08, .08, .23, .20, .20}};
  static constexpr Vec6 cpv_speed_bounds{{.25, .25, .25, .35, .50, .50}};
  static constexpr Vec6 pp_restore_speed_bounds{{.25, .25, .25, .70, .50, .50}};
  static constexpr Vec6 ki900_restore_speed_bounds{{.1, .1, .1, .70, .30, .50}};
  static constexpr double ki900_restore_tcp_speed = .2;
  static constexpr double pp_restore_tcp_speed = .2;
  static constexpr double pp_restore_tcp_span = .0015;
  static constexpr double cpv_motor_span = .002;
  // Only J4 may cross one 1 mrad motor reporting step. Its finer firmware
  // position must still remain within 0.05 mrad. This is a bounded-motion
  // adoption criterion, not a declaration that the motor changes are noise.
  static constexpr Vec6 motor_span_bounds{{1e-9,1e-9,1e-9,.001+1e-9,1e-9,1e-9}};

  void observe(const Feedback & sample, double now) {
    if (invalid_) throw std::invalid_argument(label()+"observation was already rejected");
    invalid_ = true;  // A rejected sample poisons this fixed window; never skip it.
    validate(sample);
    if (!std::isfinite(now) || (first_ && (now < last_time_ || now-last_time_ > .025)))
      throw std::invalid_argument(label()+"observation clock/gap invalid");
    if (!first_) {
      first_ = sample; start_ = now;
      last_stamp_.fill(-1.);
      motor_min_ = motor_max_ = *sample.motor_position;
      for (size_t i=0;i<6;++i) fine_min_[i]=fine_max_[i]=(*sample.position)[i];
    }
    same_hold(sample);
    for (size_t i=0; i<6; ++i) {
      const double stamp = sample.motor_stamp[i];
      if (!std::isfinite(stamp) || stamp <= 0. || stamp < last_stamp_[i])
        throw std::invalid_argument(label()+"requires ordered kernel motor timestamps");
      if (stamp > last_stamp_[i]) { ++counts_[i]; last_stamp_[i] = stamp; }
      motor_min_[i] = std::min(motor_min_[i], (*sample.motor_position)[i]);
      motor_max_[i] = std::max(motor_max_[i], (*sample.motor_position)[i]);
      fine_min_[i] = std::min(fine_min_[i], (*sample.position)[i]);
      fine_max_[i] = std::max(fine_max_[i], (*sample.position)[i]);
    }
    last_time_ = now;
    invalid_ = false;
  }

  bool complete() const noexcept {
    return !invalid_ && first_ && last_time_-start_ >= duration &&
      *std::min_element(counts_.begin(), counts_.end()) >= 10;
  }

  void require_current(const Feedback & sample, double now) const {
    if (!complete() || !std::isfinite(now) || now < last_time_ || now-last_time_ > .025)
      throw std::invalid_argument(label()+"observation incomplete or expired");
    validate(sample); same_hold(sample);
    for (size_t i=0; i<6; ++i)
      if (!std::isfinite(sample.motor_stamp[i]) || sample.motor_stamp[i] < last_stamp_[i])
        throw std::invalid_argument(label()+"feedback moved backwards");
  }

private:
  void validate(const Feedback & s) const {
    if (!s.motor_position || !s.position || !s.status || !s.has_velocity_torque ||
        !fresh(s.motor_age,.025) || !fresh(s.age,.2) || s.age[4] > .025 ||
        s.physical_teach_active || s.physical_teach_pending ||
        (s.status->ctrl_mode != 0 && s.status->ctrl_mode != 1) ||
        s.status->mode_feedback != expected_mode_ || s.status->arm_status != 0 ||
        s.status->err_code != 0 || s.status->teach_status == 1 || s.status->motion_status != 0)
      throw std::invalid_argument(label()+"requires fresh healthy existing configured position holding");
    for (size_t i=0; i<6; ++i) {
      const double q=(*s.position)[i], motor=(*s.motor_position)[i];
      if (!s.enabled[i] || !std::isfinite(q) || !std::isfinite(motor) ||
          !std::isfinite(s.velocity[i]) || std::abs(s.velocity[i]) >
            (ki900_restoration_ ? ki900_restore_speed_bounds[i] : pp_restoration_ ? pp_restore_speed_bounds[i] : expected_mode_ == 5 ? cpv_speed_bounds[i] : speed_bounds[i]) ||
          std::abs(q) < .006 || std::abs(q-motor) > .05 || s.age[i/2] > .025)
        throw std::invalid_argument(label()+"joint/coordinate/speed bound: joint="+std::to_string(i+1));
    }
  }

  void same_hold(const Feedback & s) const {
    if (expected_mode_ == 5 && geometry_->tcp_speed(*s.motor_position,s.velocity) > (ki900_restoration_ ? ki900_restore_tcp_speed : pp_restoration_ ? pp_restore_tcp_speed : JointHoldGeometry::tcp_speed_limit))
      throw std::invalid_argument(label()+"model TCP holding speed exceeds selected bound");
    if (s.status->ctrl_mode != first_->status->ctrl_mode ||
        s.physical_teach_generation != first_->physical_teach_generation)
      throw std::invalid_argument(label()+"ownership changed during observation");
    Vec6 lo{}, hi{}, fine_lo{}, fine_hi{};
    for (size_t i=0; i<6; ++i) {
      lo[i] = std::min(motor_min_[i],(*s.motor_position)[i]);
      hi[i] = std::max(motor_max_[i],(*s.motor_position)[i]);
      fine_lo[i]=std::min(fine_min_[i],(*s.position)[i]);
      fine_hi[i]=std::max(fine_max_[i],(*s.position)[i]);
      const double fine_span=low_ki_restoration_ ? fine_hi[i]-fine_lo[i] :
        std::abs((*s.position)[i]-(*first_->position)[i]);
      const double fine_limit=low_ki_restoration_ && i==3 ? .003 : .00005;
      if (hi[i]-lo[i] > (pp_restoration_ ? (i==3 ? .0031 : .0021) : expected_mode_ == 5 ? cpv_motor_span+1e-9 : motor_span_bounds[i]) ||
          fine_span > fine_limit)
        throw std::invalid_argument(label()+"position changed: joint="+std::to_string(i+1));
    }
    if (expected_mode_ == 5 && geometry_->span_bound(lo,hi) > (pp_restoration_ ? pp_restore_tcp_span : JointHoldGeometry::tcp_span_limit))
      throw std::invalid_argument(label()+"combined TCP holding span exceeds selected bound");
    if (low_ki_restoration_ && geometry_->span_bound(fine_lo,fine_hi) > JointHoldGeometry::tcp_span_limit)
      throw std::invalid_argument(label()+"fine combined TCP holding span exceeds 0.000750 m");
  }

  int expected_mode_{1};
  std::shared_ptr<const JointHoldGeometry> geometry_;
  bool low_ki_restoration_{false};
  bool pp_restoration_{false};
  bool ki900_restoration_{false};
  std::optional<Feedback> first_;
  bool invalid_{false};
  double start_{0.}, last_time_{0.};
  Vec6 last_stamp_{};
  Vec6 motor_min_{}, motor_max_{};
  Vec6 fine_min_{}, fine_max_{};
  std::array<unsigned,6> counts_{};
};

// Passive history from the ordinary read loop. An explicit request examines
// one fixed interval ending now, including every sample in it. It never waits
// inside a service callback or searches the history for a passing subwindow.
class RecentJointHoldObservation {
public:
  void clear() noexcept { samples_.clear(); }

  void record(const Feedback & sample, double now, bool eligible) {
    if (!eligible || !std::isfinite(now) ||
        (!samples_.empty() && now <= samples_.back().first)) {
      clear();
      return;
    }
    samples_.emplace_back(now, sample);
    // Keep the sample immediately before the fixed-window boundary as well.
    const double cutoff = now - JointHoldObservation::duration - .025;
    while (samples_.size() > 1 && samples_[1].first < cutoff) samples_.pop_front();
    if (samples_.size() > 256) clear();  // A catch-up burst is not an observation.
  }

  JointHoldObservation proof(const Feedback & current, double now, int expected_mode = 1,
      std::shared_ptr<const JointHoldGeometry> geometry = {}) const {
    JointHoldObservation result(expected_mode, std::move(geometry));
    if (!std::isfinite(now) || samples_.empty() || now < samples_.back().first ||
        now - samples_.back().first > .025)
      throw std::invalid_argument(result.label()+"recent observation missing or expired");
    const double cutoff = now - JointHoldObservation::duration;
    auto first = samples_.begin();
    if (first->first > cutoff)
      throw std::invalid_argument(result.label()+"recent fixed window incomplete");
    for (auto next = std::next(first); next != samples_.end() && next->first <= cutoff; ++next)
      first = next;
    if (cutoff - first->first > .025)
      throw std::invalid_argument(result.label()+"recent fixed window gap");
    for (auto it = first; it != samples_.end(); ++it) result.observe(it->second, it->first);
    result.observe(current, now);
    result.require_current(current, now);
    return result;
  }

private:
  std::deque<std::pair<double, Feedback>> samples_;
};
}  // namespace piper_x_driver::detail
