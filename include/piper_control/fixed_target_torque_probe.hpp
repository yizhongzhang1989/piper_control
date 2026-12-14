#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace piper_control {

// Explicit identification profile only. Analytic trajectory ownership starts
// one finite waveform at an immutable nominal position. Reset on loss of that
// ownership; enable/startup alone must never call advance(). Not a motion law.
class FixedTargetTorqueProbe {
public:
  using Vec = std::array<double, 6>;
  enum class Waveform { SignedQuintic, Sine357, SignedQuinticCarrier40, SignedQuinticCarrier20, Sine3AmplitudeLadder, Sine71012, SignedQuinticCarrier40Strong, Sine124 };
  static double carrier_frequency(Waveform waveform) {
    return (waveform == Waveform::SignedQuinticCarrier40 || waveform == Waveform::SignedQuinticCarrier40Strong) ? 40. :
      waveform == Waveform::SignedQuinticCarrier20 ? 20. : 0.;
  }
  static double carrier_amplitude(Waveform waveform) {
    return waveform == Waveform::SignedQuinticCarrier40Strong ? .4 :
      carrier_frequency(waveform) > 0. ? .2 : 0.;
  }
  static double maximum_control_interval(Waveform waveform) {
    // The finite strong-carrier experiment retains at least2.5 updates/cycle.
    // Its analytic slope is <103.719Nm/s and its independent bound is110.
    // Other waveforms retain their existing three-sample and20ms bounds.
    if (waveform == Waveform::SignedQuinticCarrier40Strong) return .01;
    const double frequency=carrier_frequency(waveform);
    return frequency > 0. ? std::min(.02,1./(3.*frequency)) : .02;
  }
  static const char * name(Waveform waveform) {
    if (waveform == Waveform::Sine124) return "sine_1_2_4";
    if (waveform == Waveform::SignedQuinticCarrier40Strong) return "signed_quintic_carrier40_strong";
    if (waveform == Waveform::Sine71012) return "sine_7_10_12";
    if (waveform == Waveform::Sine3AmplitudeLadder) return "sine3_amplitude_ladder";
    if (waveform == Waveform::SignedQuinticCarrier20) return "signed_quintic_carrier20";
    if (waveform == Waveform::SignedQuinticCarrier40) return "signed_quintic_carrier40";
    return waveform == Waveform::Sine357 ? "sine_3_5_7" : "signed_quintic";
  }
  static constexpr double duration = 15.;
  static void validate(double amplitude, size_t joint = 3,
      Waveform waveform = Waveform::SignedQuintic) {
    if (joint != 2 && joint != 3)
      throw std::invalid_argument("Fixed target torque probe supports J3 or J4 only");
    if (waveform != Waveform::SignedQuintic && waveform != Waveform::Sine357 &&
        waveform != Waveform::SignedQuinticCarrier40 && waveform != Waveform::SignedQuinticCarrier20 &&
        waveform != Waveform::Sine3AmplitudeLadder && waveform != Waveform::Sine71012 &&
        waveform != Waveform::SignedQuinticCarrier40Strong && waveform != Waveform::Sine124)
      throw std::invalid_argument("Unknown fixed target torque probe waveform");
    if (joint == 2 && waveform != Waveform::SignedQuintic)
      throw std::invalid_argument("Fixed target J3 probe requires signed quintic waveform");
    if (!std::isfinite(amplitude) || amplitude < .05 || amplitude > (joint == 2 ? 1. : .3))
      throw std::invalid_argument("Fixed target probe amplitude exceeds joint-specific range");
    if (waveform == Waveform::SignedQuinticCarrier40Strong && amplitude > .1)
      throw std::invalid_argument("Strong carrier requires base at most0.1Nm; total remains0.5Nm");
  }
  // Deliberately narrow finite identification route, not general compensation.
  // At Kp96 the same nominal force uses at most 2.084 mrad of position offset.
  static Vec equivalent_position_offset(const Vec & force, const Vec & stiffness) {
    Vec offset{};
    for (size_t j=0;j<6;++j) {
      if (!std::isfinite(force[j]) || !std::isfinite(stiffness[j]) ||
          (j != 3 && force[j] != 0.))
        throw std::invalid_argument("Fixed position route requires finite J4-only force");
    }
    if (stiffness[3] != 96. || std::abs(force[3]) > .2)
      throw std::invalid_argument("Fixed position route requires Kp96 and force at most0.2Nm");
    offset[3]=force[3]/96.;
    return offset;
  }
  void reset() { *this = FixedTargetTorqueProbe{}; }
  bool active() const { return seeded_ && !complete_ && !failed_; }
  bool complete() const { return complete_; }
  bool failed() const { return failed_; }
  double elapsed() const { return elapsed_; }
  double started() const { return start_; }
  double base_torque() const { return base_torque_; }
  double carrier_torque() const { return carrier_torque_; }
  const Vec & torque() const { return torque_; }
  const Vec & reference() const { return reference_; }
  const Vec & origin() const { return origin_; }
  const char * phase() const {
    if (failed_) return "failed";
    if (!seeded_) return "inactive";
    if (complete_) return "complete";
    if (waveform_ == Waveform::Sine124) {
      if (elapsed_ < 1.) return "baseline";
      if (elapsed_ < 7.) return "sine_1_hz";
      if (elapsed_ < 7.5) return "dwell";
      if (elapsed_ < 10.5) return "sine_2_hz";
      if (elapsed_ < 11.) return "dwell";
      if (elapsed_ < 12.5) return "sine_4_hz";
      return "final_baseline";
    }
    if (waveform_ == Waveform::Sine3AmplitudeLadder) {
      if (elapsed_ < 1.) return "baseline";
      if (elapsed_ >= 13.) return "final_baseline";
      const double local = std::fmod(elapsed_-1., 2.5);
      return local < 2. ? "sine3_amplitude_ladder" : "dwell";
    }
    if (waveform_ == Waveform::Sine71012) {
      if (elapsed_ < 2.) return "baseline";
      if (elapsed_ < 2.+12./7.) return "sine_7_hz";
      if (elapsed_ < 3.+12./7.) return "dwell";
      if (elapsed_ < 4.2+12./7.) return "sine_10_hz";
      if (elapsed_ < 5.2+12./7.) return "dwell";
      if (elapsed_ < 6.2+12./7.) return "sine_12_hz";
      return "final_baseline";
    }
    if (waveform_ == Waveform::Sine357) {
      if (elapsed_ < 2.) return "baseline";
      if (elapsed_ < 6.) return "sine_3_hz";
      if (elapsed_ < 7.) return "dwell";
      if (elapsed_ < 9.4) return "sine_5_hz";
      if (elapsed_ < 10.4) return "dwell";
      if (elapsed_ < 10.4+12./7.) return "sine_7_hz";
      return "final_baseline";
    }
    if (elapsed_ < 2.) return "baseline";
    if (elapsed_ < 3.) return "positive_ramp";
    if (elapsed_ < 5.) return "positive_plateau";
    if (elapsed_ < 6.) return "positive_withdrawal";
    if (elapsed_ < 8.) return "middle_baseline";
    if (elapsed_ < 9.) return "negative_ramp";
    if (elapsed_ < 11.) return "negative_plateau";
    if (elapsed_ < 12.) return "negative_withdrawal";
    return "final_baseline";
  }
  const Vec & advance(const Vec & reference, const Vec & reference_velocity,
      const Vec & measured, const Vec & measured_velocity, const Vec & source_age,
      double monotonic, double period, double amplitude,
      Waveform waveform = Waveform::SignedQuintic, size_t joint = 3) {
    try { validate(amplitude, joint, waveform); }
    catch (const std::invalid_argument & error) { fail(error.what()); }
    if (failed_) fail("Fixed target torque probe is latched failed");
    if (seeded_ && (waveform != waveform_ || amplitude != amplitude_ || joint != joint_))
      fail("Fixed target torque probe configuration changed during ownership");
    if (!std::isfinite(monotonic) || monotonic <= 0. || !std::isfinite(period) ||
        period < .0001 || period > maximum_control_interval(waveform) + 1e-12)
      fail("Fixed target torque probe invalid control period");
    const Vec speed{{.1, .1, .1, waveform != Waveform::SignedQuintic ? .35 : .25, .2, .2}};
    for (size_t j=0; j<6; ++j) {
      for (double x : {reference[j], reference_velocity[j], measured[j], measured_velocity[j], source_age[j]})
        if (!std::isfinite(x)) fail("Fixed target torque probe nonfinite input");
      if (source_age[j] < 0. || source_age[j] > .03)
        fail("Fixed target torque probe stale motor source");
      if (std::abs(reference_velocity[j]) > 1e-9 ||
          (seeded_ && std::abs(reference[j]-reference_[j]) > 1e-9))
        fail("Fixed target torque probe nominal target changed");
      if (std::abs(measured_velocity[j]) > speed[j] ||
          std::abs(measured[j]-reference[j]) > .01 ||
          (seeded_ && std::abs(measured[j]-origin_[j]) > .01))
        fail("Fixed target torque probe measured joint envelope exceeded");
    }
    if (!seeded_) {
      reference_=reference; origin_=measured; start_=previous_=monotonic;
      waveform_=waveform; amplitude_=amplitude; joint_=joint;
      seeded_=true; return torque_;
    }
    const double dt=monotonic-previous_;
    // Subtracting absolute steady-clock doubles loses up to one ulp per
    // operand. Keep strong-carrier10ms and finite low-sine20ms budgets; compensate only
    // representation error (two ulps, capped at1ns), never scheduling delay.
    const auto ulp=[](double x) { return std::nextafter(x,
      std::numeric_limits<double>::infinity())-x; };
    const double clock_tolerance = (waveform_ == Waveform::SignedQuinticCarrier40Strong ||
      waveform_ == Waveform::Sine124) ?
      std::min(1e-9,2.*std::max(ulp(monotonic),ulp(previous_))) : 1e-12;
    if (dt <= 0. || dt > maximum_control_interval(waveform_) + clock_tolerance)
      fail("Fixed target torque probe write clock gap");
    previous_=monotonic; elapsed_=monotonic-start_;
    if (elapsed_ >= duration) {
      complete_=true; torque_.fill(0.); base_torque_=carrier_torque_=0.; return torque_;
    }
    double desired=0.;
    if (waveform_ == Waveform::Sine3AmplitudeLadder) {
      // One ownership epoch, unchanged nominal target. Five six-cycle 3 Hz
      // bursts, with one-cycle fades and 0.5 s dwells. The two repeated lower
      // amplitudes expose history dependence without restarting the controller.
      constexpr std::array<double,5> scale{{1./3.,2./3.,1.,2./3.,1./3.}};
      for (size_t k=0;k<scale.size();++k) {
        const double cycles=(elapsed_-(1.+2.5*k))*3.;
        if (cycles > 0. && cycles < 6.) {
          desired=amplitude*scale[k]*smooth(std::min({cycles,6.-cycles,1.})) *
            std::sin(2.*std::acos(-1.)*cycles);
        }
      }
    }
    else if (waveform_ == Waveform::Sine124) {
      // Six cycles per frequency, one-cycle quintic fades, fixed half-second
      // dwells. The original fifteen-second ownership deadline is unchanged.
      constexpr std::array<double,3> starts{{1.,7.5,11.}}, frequencies{{1.,2.,4.}};
      for (size_t k=0;k<starts.size();++k) {
        const double cycles=(elapsed_-starts[k])*frequencies[k];
        if (cycles > 0. && cycles < 6.)
          desired=amplitude*smooth(std::min({cycles,6.-cycles,1.}))*
            std::sin(2.*std::acos(-1.)*cycles);
      }
    }
    else if (waveform_ == Waveform::Sine357 || waveform_ == Waveform::Sine71012) {
      const bool higher=waveform_ == Waveform::Sine71012;
      const std::array<double,3> starts=higher ? std::array<double,3>{{2.,3.+12./7.,5.2+12./7.}} : std::array<double,3>{{2.,7.,10.4}};
      const std::array<double,3> frequencies=higher ? std::array<double,3>{{7.,10.,12.}} : std::array<double,3>{{3.,5.,7.}};
      for (size_t k=0;k<starts.size();++k) {
        const double cycles=(elapsed_-starts[k])*frequencies[k];
        if (cycles > 0. && cycles < 12.) {
          const double envelope=smooth(std::min({cycles,12.-cycles,1.}));
          desired=amplitude*envelope*std::sin(2.*std::acos(-1.)*cycles);
        }
      }
    }
    else if (elapsed_ >= 2. && elapsed_ < 3.) desired=amplitude*smooth(elapsed_-2.);
    else if (elapsed_ >= 3. && elapsed_ < 5.) desired=amplitude;
    else if (elapsed_ >= 5. && elapsed_ < 6.) desired=amplitude*(1.-smooth(elapsed_-5.));
    else if (elapsed_ >= 8. && elapsed_ < 9.) desired=-amplitude*smooth(elapsed_-8.);
    else if (elapsed_ >= 9. && elapsed_ < 11.) desired=-amplitude;
    else if (elapsed_ >= 11. && elapsed_ < 12.) desired=-amplitude*(1.-smooth(elapsed_-11.));
    base_torque_=desired; carrier_torque_=0.;
    if (carrier_frequency(waveform_) > 0. && elapsed_ > .5 && elapsed_ < 12.75) {
      // J4-only finite carrier, with 250 ms quintic fades. The stronger option
      // reduces the base budget so total amplitude stays <=0.5 Nm.
      const double u=std::min({(elapsed_-.5)/.25,(12.75-elapsed_)/.25,1.});
      carrier_torque_=carrier_amplitude(waveform_)*smooth(u)*std::sin(2.*std::acos(-1.)*carrier_frequency(waveform_)*(elapsed_-.5));
      desired+=carrier_torque_;
    }
    // Quintic maximum .5625 Nm/s for J4, 1.875 Nm/s for J3. Sine is J4 only.
    // Sine envelope derivative is bounded by
    // .3 * 7 * (2*pi + 1.875) < 18 Nm/s. Both start/end at zero with
    // zero derivative; one cycle fade at each end, exactly twelve cycles.
    // The 7/10/12 Hz option has the same twelve cycles and fade;
    // .3 * 12 * (2*pi + 1.875) < 30 Nm/s.
    // Independent bound rejects scheduling/configuration errors, not slew them.
    // Carrier bound: .5625 + .2*(2*pi*f + 1.875/.25), <55 at40Hz/<30 at20Hz.
    // Strong option: .1875+.4*(2*pi*40+1.875/.25) < 110 Nm/s.
    const double rate = waveform_ == Waveform::SignedQuinticCarrier40Strong ? 110. :
      waveform_ == Waveform::Sine124 ? 10. : // .3*4*(2*pi+1.875) < 10
      waveform_ == Waveform::SignedQuinticCarrier40 ? 55. :
      waveform_ == Waveform::SignedQuinticCarrier20 ? 30. :
      waveform_ == Waveform::Sine71012 ? 30. :
      waveform_ == Waveform::Sine3AmplitudeLadder ? 8. :
      waveform_ == Waveform::Sine357 ? 18. : (joint_ == 2 ? 2. : 1.);
    if (std::abs(desired-torque_[joint_]) > rate*dt + 1e-12)
      fail("Fixed target torque probe rate envelope exceeded");
    torque_[joint_]=desired;
    return torque_;
  }
private:
  [[noreturn]] void fail(const char * message) {
    failed_=true; torque_.fill(0.); base_torque_=carrier_torque_=0.; throw std::runtime_error(message);
  }
  static double smooth(double t) { return t*t*t*(10.+t*(-15.+6.*t)); }
  Vec torque_{}, reference_{}, origin_{};
  double start_{0.}, previous_{0.}, elapsed_{0.};
  double amplitude_{0.};
  double base_torque_{0.}, carrier_torque_{0.};
  size_t joint_{3};
  Waveform waveform_{Waveform::SignedQuintic};
  bool seeded_{false}, complete_{false}, failed_{false};
};

}  // namespace piper_control
