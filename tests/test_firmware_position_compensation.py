"""Exercise the compiled actuator law against bounds and a separate lag plant."""

from pathlib import Path
import subprocess


def test_firmware_position_compensation(tmp_path):
    source = tmp_path / 'check.cpp'
    source.write_text(r'''
#include "piper_control/firmware_position_compensation.hpp"
#include <cassert>
#include <limits>
#include <random>
using namespace piper_control;
int main() {
  for(double interval : {.0035,.004,.0045}) validate_firmware_write_interval(interval,true);
  validate_firmware_write_interval(.0045,false);
  for(double interval : {.00349,.00451,std::numeric_limits<double>::quiet_NaN()}) {
    try {validate_firmware_write_interval(interval,true);assert(false);}
    catch(const std::invalid_argument &) {}
  }
  try {validate_firmware_write_interval(.0035,false);assert(false);}
  catch(const std::invalid_argument &) {}
  // A jittered200Hz update is retained; the following catch-up burst is not.
  double last=0.;int writes=0;
  for(double t : {.0044,.0094,.0095,.0097,.0099,.0144}) {
    if(firmware_target_write_due(t-last,.0035)) {last=t;++writes;}
  }
  assert(writes==3 && last==.0144);
  assert(!firmware_target_write_due(.0044,.0045));
  for(double bad : {-0.001,1.001,std::numeric_limits<double>::quiet_NaN()}) {
    try {scaled_firmware_lead_horizon(.07,bad);assert(false);}
    catch(const std::invalid_argument &) {}
  }
  for(double scale : {0.,.4,1.}) {
    // Independent actuator-law result with velocity and acceleration terms;
    // scaling one axis does not change shared schedule/caps or nominal q.
    const double h=scaled_firmware_lead_horizon(.05,scale);
    const auto x=firmware_position_compensation({},.2,.2,.02,.2,.01,.4,-1.,1.,
      h,.03,10.,0.,.003,.003,.00035,.2,.5);
    const double expected=.05*scale*.02+.25*.05*.05*scale*scale*.2;
    assert(std::abs(x.lead-expected)<1e-12 && x.integral==0.);
  }
  // Source-aligned higher P remains behind the original shared2mrad cap.
  FirmwarePositionFeedback high_p;
  assert(high_p.update_at_source_time(.01,true,.005,.8,.02,.002,true)==0.);
  for(int i=0;i<300;++i) {
    const auto value=high_p.update_at_source_time(.01,true,.005,.8,.02,.002,true);
    assert(value>=0. && value<=.002);
  }
  assert(high_p.request>.00199);
  assert(high_p.update_at_source_time(.01,false,.005,.8,.02,.002,true)==0.);
  assert(high_p.update_at_source_time(-.01,true,.005,.8,.02,.002,true)==0.);
  assert(high_p.update_at_source_time(-.01,true,.03,.8,.02,.002,true)==0.);
  for(bool aligned : {false,true}) {
    try {high_p.update(0.,.005,aligned?.800001:.600001,.02,.002,aligned);assert(false);}
    catch(const std::invalid_argument &) {}
  }
  FirmwarePositionDither dither;
  assert(dither.update(.02,.005,.00025,10.,.005)==0.);
  double carrier_sum=0.,carrier_peak=0.;
  for(int i=0;i<200;++i) {
    const double request=dither.update(.02,.005,.00025,10.,.005);
    carrier_sum+=request;carrier_peak=std::max(carrier_peak,std::abs(request));
    assert(std::abs(request)<=.00025);
  }
  assert(std::abs(carrier_sum)<1e-12 && carrier_peak>.00024);
  assert(dither.update(0.,.005,.00025,10.,.005)==0.);
  assert(dither.update(.02,.005,.00025,10.,.005)==0.);
  assert(dither.update(.02,.03,.00025,10.,.005)==0.);
  assert(dither.update(.02,.005,.00025,10.,.005)==0.);
  dither.reset();assert(dither.update(-.02,.005,.00025,10.,.005)==0.);
  for(double bad : {-1.,.000501,std::numeric_limits<double>::quiet_NaN()}) {
    try {dither.update(.02,.005,bad,10.,.005);assert(false);}
    catch(const std::invalid_argument &) {}
  }
  for(double bad : {4.99,15.01,std::numeric_limits<double>::infinity()}) {
    try {dither.update(.02,.005,.0001,bad,.005);assert(false);}
    catch(const std::invalid_argument &) {}
  }
  try {dither.update(.02,.005,.0005,10.,.005);assert(false);}
  catch(const std::invalid_argument &) {} // Carrier acceleration exceeds1.
  FirmwarePositionCompensation dithering;
  double reference_before=0.,actuator_before=0.;
  for(int i=0;i<1200;++i) {
    const double reference=.02*std::sin(i*.005),velocity=.02*std::cos(i*.005);
    const double request=dither.update(velocity,.005,.00025,10.,.005);
    dithering=firmware_position_compensation(dithering,reference_before,reference,
      velocity,reference,.005,.1,-.04,.04,.03,.001,.02,0.,.003,.003,.00035,
      0.,0.,0.,0.,0.,request);
    const double actuator=reference+dithering.lead+dithering.integral;
    assert(std::abs(dithering.lead)<=.001 && std::abs(actuator-actuator_before)<=.1*.005+1e-12);
    assert(actuator>=-.04 && actuator<=.04);
    reference_before=reference;actuator_before=actuator;
  }
  FirmwareSpatialPositionFeedforward spatial;
  assert(spatial.update(0.,.02,.005,.00075,.00775,.24,0.,.005,.02)==0.);
  double old_spatial=0.;
  for(int i=1;i<=2000;++i) {
    // Quantized measured position, reversals and zero-speed dwells.
    const double position=.001*std::round(20.*std::sin(i*.005));
    const double velocity=i<1500 ? .02*std::cos(i*.005) : 0.;
    const double value=spatial.update(position,velocity,.005,.00075,.00775,.24,0.,.005,.02);
    assert(std::abs(value)<=.00075);
    assert(std::abs(value-old_spatial)<=.0015*(1.-std::exp(-.005/.02))+1e-14);
    old_spatial=value;
  }
  assert(std::abs(old_spatial)<1e-12);
  assert(spatial.update(0.,.02,.03,.00075,.00775,.24,0.,.005,.02)==0.);
  spatial.reset();assert(spatial.update(0.,.02,.005,.00075,.00775,.24,0.,.005,.02)==0.);
  for(double bad : {-.001,.002001,std::numeric_limits<double>::quiet_NaN()}) {
    try {spatial.update(0.,.02,.005,bad,.00775,0.,0.,.005,.02);assert(false);}
    catch(const std::invalid_argument &) {}
  }
  for(double bad : {.00499,.05001,std::numeric_limits<double>::infinity()}) {
    try {spatial.update(0.,.02,.005,.001,bad,0.,0.,.005,.02);assert(false);}
    catch(const std::invalid_argument &) {}
  }
  // The maximum position slope is below one, so this bounded map cannot
  // reverse the local restoring sign of the inner position error.
  try {spatial.update(0.,.02,.005,.001,.00775,0.,0.,.005,.02);assert(false);}
  catch(const std::invalid_argument &) {}
  assert(6.283185307179586*.00075/.00775<.8);
  // Directional reference-only map: exercise both asymptotes, the smooth
  // reversal, decay at zero speed, and the same combined actuator budgets.
  FirmwareSpatialPositionFeedforward directional;
  FirmwarePositionCompensation directional_combined;
  double previous_reference=0.,previous_actuator=0.,previous_request=0.;
  for(int i=0;i<6000;++i) {
    const double position=.02*std::sin(i*.005);
    const double velocity=i<5000 ? .02*std::cos(i*.005) : 0.;
    const double request=directional.update(position,velocity,.005,.00105,.007825,.1,0.,.005,.01,.0016,-.14);
    assert(std::abs(request)<=.0016);
    assert(std::abs(request-previous_request)<=.0032*(1.-std::exp(-.005/.01))+1e-14);
    directional_combined=firmware_position_compensation(directional_combined,previous_reference,position,
      velocity,position,.005,.1,-.04,.04,.03,.003,.02,0.,.003,.003,.00035,
      0.,0.,.002,0.,request);
    const double actuator=position+directional_combined.lead;
    assert(std::abs(actuator-previous_actuator)<=.0005+1e-12);
    assert(std::abs(directional_combined.lead)<=.003+1e-12 && std::abs(actuator)<=.04);
    previous_reference=position;previous_actuator=actuator;previous_request=request;
  }
  assert(std::abs(previous_request)<1e-12);
  directional.reset();
  assert(directional.update(.002,.02,.005,.00105,.007825,.1,0.,.005,.01,.0016,-.14)==0.);
  assert(directional.update(.002,.02,.03,.00105,.007825,.1,0.,.005,.01,.0016,-.14)==0.);
  for(double velocity : {-.1,.1}) {
    directional.reset();double request=0.;
    for(int i=0;i<100;++i)request=directional.update(.002,velocity,.005,.00105,.007825,.1,0.,.005,.01,.0016,-.14);
    const double expected=(velocity>0 ? .00105 : .0016)*std::sin(6.283185307179586*.002/.007825+(velocity>0 ? .1 : -.14));
    assert(std::abs(request-expected)<1e-12);
  }
  for(double bad : {-.0001,.002001,.0017,std::numeric_limits<double>::quiet_NaN()}) {
    try {directional.update(0.,-.02,.005,.00105,.007825,.1,0.,.005,.01,bad,-.14);assert(false);}
    catch(const std::invalid_argument &) {}
  }
  try {directional.update(0.,-.02,.005,.00105,.007825,.1,0.,.005,.01,.0016,3.15);assert(false);}
  catch(const std::invalid_argument &) {}
  // All three requests share the actuator rate and amplitude budgets, even
  // near joint limits and with persistent motor/nominal position disagreement.
  FirmwarePositionCompensation combined{};double cref=0.,ctarget=0.;
  for(int i=1;i<=6000;++i) {
    const double q=.099*std::sin(i*.005),v=.099*std::cos(i*.005);
    const double measured=.001*std::round(q*1000.);
    const auto request=spatial.update(measured,v,.005,.00075,.00775,.24,0.,.005,.02);
    const auto next=firmware_position_compensation(combined,cref,q,v,measured,.005,.1,-.1,.1,
      .03,.003,.02,0.,.003,.003,.00035,0.,0.,.002,.002,request);
    assert(std::abs(q+next.lead-ctarget)<=.0005+1e-12);
    assert(std::abs(q+next.lead)<=.1+1e-12 && std::abs(next.lead)<=.003+1e-12);
    combined=next;cref=q;ctarget=q+next.lead;
  }
  assert(firmware_friction_position_request(0.,.0008,.005)==0.);
  for(int i=-1000;i<=1000;++i) {
    const double v=i*.001, f=firmware_friction_position_request(v,.0008,.005);
    assert(std::abs(f)<=.0008 && f*v>=0.);
    assert(f==-firmware_friction_position_request(-v,.0008,.005));
    assert(firmware_friction_position_request(v,0.,.005)==0.);
  }
  for(double bad : {-.001,.002001,std::numeric_limits<double>::quiet_NaN()}) {
    try {firmware_friction_position_request(.01,bad,.005);assert(false);}
    catch(const std::invalid_argument &) {}
  }
  for(double bad : {0.,.00499,.05001,std::numeric_limits<double>::infinity()}) {
    try {firmware_friction_position_request(.01,.001,bad);assert(false);}
    catch(const std::invalid_argument &) {}
  }
  // Reversals and joint-limit projection must share, never add to, the old
  // actuator/offset rate budgets. Zero friction remains exactly the old law.
  FirmwarePositionCompensation fstate{}; double fref=0.,fold=0.;
  for(int i=1;i<5000;++i) {
    const double q=.099*std::sin(i*.005),v=.099*std::cos(i*.005);
    const double request=firmware_friction_position_request(v,.002,.005);
    auto next=firmware_position_compensation(fstate,fref,q,v,q,.005,.1,-.1,.1,
      .03,.003,.02,0.,.003,.003,.00035,0.,0.,.002,request);
    const double target=q+next.lead;
    assert(std::abs(target-fold)<=.0005+1e-12 && std::abs(target)<=.1+1e-12);
    assert(std::abs(next.lead)<=.003+1e-12);
    fstate=next;fref=q;fold=target;
  }
  auto before=firmware_position_compensation({},0.,0.,.02,0.,.005,.1,-1.,1.,.02,.003,.05,0.,.003,.003,.00035);
  auto disabled=firmware_position_compensation({},0.,0.,.02,0.,.005,.1,-1.,1.,.02,.003,.05,0.,.003,.003,.00035,0.,0.,0.,0.);
  assert(before.lead==disabled.lead && before.integral==disabled.integral);
  // An invalid-period update may retain an existing bounded target but cannot
  // inject a new friction offset.
  auto gap=firmware_position_compensation({},0.,0.,.02,0.,.03,.1,-1.,1.,.02,.003,.05,0.,.003,.003,.00035,0.,0.,0.,.002);
  assert(gap.lead==0.);
  // The schedule is continuous, symmetric and flat at both thresholds.
  for (int i=-400; i<=400; ++i) {
    const double v=i*.001;
    const double h=scheduled_firmware_lead_horizon(v,.05,.02,.04,.1);
    assert(h>=.02-1e-14 && h<=.05+1e-14);
    assert(std::abs(h-scheduled_firmware_lead_horizon(-v,.05,.02,.04,.1))<1e-14);
    if (std::abs(v)<=.04) assert(std::abs(h-.02)<1e-14);
    if (std::abs(v)>=.1) assert(std::abs(h-.05)<1e-14);
  }
  for (double boundary : {.04,.1}) {
    const double slope=(scheduled_firmware_lead_horizon(boundary+1e-7,.05,.02,.04,.1)-
      scheduled_firmware_lead_horizon(boundary-1e-7,.05,.02,.04,.1))/2e-7;
    assert(std::abs(slope)<1e-5);
  }
  for (double bad : {-.01,.051,std::numeric_limits<double>::quiet_NaN()}) {
    try { scheduled_firmware_lead_horizon(.1,.05,bad,.04,.1); assert(false); }
    catch (const std::invalid_argument &) {}
  }
  // The opt-in second band leaves the original low-speed schedule unchanged.
  for (int i=-400;i<=400;++i) {
    const double v=i*.001;
    const double base=scheduled_firmware_lead_horizon(v,.05,.03,.1,.2);
    const double h=std::abs(v)<.2 ? base : scheduled_firmware_lead_horizon(v,.07,.05,.2,.35,.075);
    if (std::abs(v)<.2) assert(h==base);
    if (std::abs(v)>=.35) assert(std::abs(h-.07)<1e-14);
    assert(h>=.03 && h<=.07+1e-14);
  }
  try { scheduled_firmware_lead_horizon(.3,.07,.05,.2,.35); assert(false); }
  catch (const std::invalid_argument &) {}
  try { scheduled_firmware_lead_horizon(.3,.076,.05,.2,.35,.075); assert(false); }
  catch (const std::invalid_argument &) {}
  FirmwarePositionCompensation fast{}; double fast_ref=0.,fast_target=0.;
  for (int i=1;i<=6000;++i) {
    const double t=i*.005,q=.12*std::sin(2.5*t),v=.3*std::cos(2.5*t);
    const double h=std::abs(v)<.2 ? scheduled_firmware_lead_horizon(v,.05,.03,.1,.2) :
      scheduled_firmware_lead_horizon(v,.07,.05,.2,.35,.075);
    const auto next=firmware_position_compensation(fast,fast_ref,q,v,q-.006,.005,.4,-1.,1.,
      h,.03,.1,0.,.003,.003,.00035,-.75*std::sin(2.5*t),.5,.002);
    assert(std::abs(next.lead)<=.03+1e-12 && next.integral==0.);
    assert(std::abs(next.lead-fast.lead)<=.0005+1e-12);
    assert(std::abs(q+next.lead-fast_target)<=.002+1e-12);
    fast=next;fast_ref=q;fast_target=q+next.lead;
  }
  // Reversing references repeatedly cross both thresholds. Scheduling cannot
  // bypass the actuator or offset-rate limits even when its slope is steep.
  FirmwarePositionCompensation scheduled{};
  double ref=0., target_before=0.;
  for (int i=1;i<=6000;++i) {
    const double t=i*.005, q=.03*std::sin(6.*t), v=.18*std::cos(6.*t);
    const auto next=firmware_position_compensation(scheduled,ref,q,v,q-.002,.005,.3,-1.,1.,
      scheduled_firmware_lead_horizon(v,.05,.02,.04,.1),.012,.05,0.,.003,.003,.00035);
    const double target=q+next.lead;
    assert(std::abs(target-target_before)<=.0015+1e-12);
    assert(std::abs(next.lead-scheduled.lead)<=.00025+1e-12);
    assert(std::abs(next.lead)<=.012+1e-12 && next.integral==0.);
    scheduled=next;ref=q;target_before=target;
  }
  FirmwareReferenceAcceleration derivative;
  assert(derivative.update(.2,.005,.02,2.5)==0.);
  for(int i=0;i<100;++i) {
    const double a=derivative.update(i%2 ? -.3 : .3,.005,.02,2.5);
    assert(std::abs(a)<=2.5);
  }
  assert(derivative.update(-.3,.03,.02,2.5)==0.);
  derivative.reset();
  assert(derivative.update(.3,.005,.02,2.5)==0.);
  try { derivative.update(.1,.005,.02,2.51); assert(false); }
  catch(const std::invalid_argument &) {}
  // A separate pure 50 ms delay plant exercises the acceleration term on a
  // curved reference. This synthetic plant does not identify real firmware.
  double delay_errors[2]{};
  for(int variant=0;variant<2;++variant) {
    FirmwarePositionCompensation state{};
    FirmwareReferenceAcceleration filter;
    double delayed_targets[11]{}, prior=0., prior_target=0.;
    for(int i=0;i<4000;++i) {
      const double t=(i+1)*.005, q=.03*std::sin(4*t), v=.12*std::cos(4*t);
      const double a=filter.update(v,.005,.02,2.5);
      const auto next=firmware_position_compensation(state,prior,q,v,q,.005,.3,-1.,1.,
        .05,.012,.05,0.,.003,.003,.00035,a,variant);
      const double target=q+next.lead;
      assert(std::abs(target-prior_target)<=.0015+1e-12);
      assert(std::abs(next.lead-state.lead)<=.00025+1e-12);
      assert(std::abs(next.lead)<=.012+1e-12);
      const double measured=delayed_targets[(i+1)%11];
      delayed_targets[i%11]=target;
      if(i>100) delay_errors[variant]+=std::pow(q-measured,2);
      state=next;prior=q;prior_target=target;
    }
  }
  assert(delay_errors[1]<delay_errors[0]*.2);
  FirmwarePositionFeedback feedback;
  assert(feedback.update(.01,.005,.3,.02,.002)==0.);
  for (int i=0;i<200;++i) {
    const double request=feedback.update(i<100 ? .02 : -.02,.005,.3,.02,.002);
    assert(std::abs(request)<=.002);
  }
  assert(feedback.update(.02,.03,.3,.02,.002)==0.);
  feedback.reset(); assert(feedback.update(.02,.005,.3,.02,.002)==0.);
  try { feedback.update(.01,.005,.601,.02,.002); assert(false); }
  catch(const std::invalid_argument &) {}
  try { feedback.update(.01,.005,.3,.02,.00201); assert(false); }
  catch(const std::invalid_argument &) {}
  // Independent biased first-order servo: bounded feedback reduces residual
  // error without fitting a time shift. This is a software check, not plant ID.
  double biased_error[3]{};
  for(int variant=0;variant<3;++variant) {
    FirmwarePositionFeedback fb; FirmwarePositionCompensation state{};
    double measured=0., prior_target=0.;
    for(int i=0;i<600;++i) {
      const double request=fb.update(-measured,.005,variant*.3,.02,.002);
      auto next=firmware_position_compensation(state,0.,0.,0.,measured,
        .005,.3,-1.,1.,.04,.012,.05,0.,.003,.003,.00035,0.,0.,request);
      assert(std::abs(next.lead-state.lead)<=.00025+1e-12);
      assert(std::abs(next.lead-prior_target)<=.0015+1e-12);
      measured+=(next.lead-.0015-measured)*(1.-std::exp(-.005/.035));
      prior_target=next.lead; state=next;
    }
    biased_error[variant]=std::abs(measured);
  }
  assert(biased_error[1]<biased_error[0]*.8);
  assert(biased_error[2]<biased_error[0]*.65);
  FirmwarePositionCompensation c;
  double reference = 0., old_target = 0.;
  std::mt19937 rng(173);
  std::uniform_real_distribution<double> command(-.2, .2);
  for (int i=0; i<30000; ++i) {
    const double next = std::clamp(reference + std::clamp(command(rng)-reference, -.0005, .0005), -.1, .1);
    c = firmware_position_compensation(c, reference, next, command(rng), reference-.01,
      .005, .1, -.1, .1, .02, .01, .05, 4., .003, .003, .00035,0.,0.,i%2 ? -.002 : .002);
    const double target = next + c.lead + c.integral;
    assert(std::abs(target-old_target) <= .0005 + 1e-12);
    assert(target >= -.1-1e-12 && target <= .1+1e-12);
    assert(std::abs(c.lead) <= .01+1e-12 && std::abs(c.integral) <= .003+1e-12);
    reference = next; old_target = target;
  }
  // At the nominal speed ceiling, compensation cannot add more command slew.
  c = firmware_position_compensation({}, 0., .0005, .1, -.002,
    .005, .1, -.1, .1, .02, .01, .05, 4., .003, .003, .00035);
  assert(std::abs(c.lead)+std::abs(c.integral) < 1e-12);
  // Limits and saturation stay valid when approaching and departing a bound.
  c = {.008, .002}; reference = .09; old_target = .1;
  for (int i=0; i<400; ++i) {
    const double velocity = i<100 ? .05 : -.05;
    const double next = std::clamp(reference + velocity*.005, -.1, .1);
    c = firmware_position_compensation(c, reference, next, velocity, reference-.01,
      .005, .1, -.1, .1, .02, .01, .05, 4., .003, .003, .00035);
    const double target = next+c.lead+c.integral;
    assert(std::abs(target-old_target) <= .0005+1e-12);
    assert(target <= .1+1e-12 && target >= -.1-1e-12);
    reference=next; old_target=target;
  }
  // A 35 ms first-order inner servo is independent of the 20 ms compensator.
  // Compare errors at the same reference/time: no alignment or fitted path.
  double errors[2]{};
  for (int variant=0; variant<2; ++variant) {
    c={}; reference=0.; double measured=0.;
    for (int i=0; i<2000; ++i) {
      const double time = (i+1)*.005;
      const double next = .02*std::sin(2.*time);
      c = firmware_position_compensation(c, reference, next, .04*std::cos(2.*time), measured,
        .005, .1, -.1, .1, variant*.02, .01, .05, 0., .003, .003, .00035);
      measured += (next+c.lead+c.integral-measured)*(1.-std::exp(-.005/.035));
      if (i>100) errors[variant] += std::pow(next-measured, 2);
      reference = next;
    }
  }
  assert(errors[1] < errors[0]*.3);
  c={.001,.001};
  auto delayed=firmware_position_compensation(c, 0., 0., -.1, -.01,
    .03,.1,-.1,.1,.02,.01,.05,4.,.003,.003,.00035);
  assert(delayed.lead==c.lead && delayed.integral==c.integral);
  try {
    firmware_position_compensation({}, 0., 0., std::numeric_limits<double>::quiet_NaN(),
      0.,.005,.1,-.1,.1,.02,.01,.05,4.,.003,.003,.00035);
    assert(false);
  } catch (const std::invalid_argument &) {}
}
''')
    executable = tmp_path / 'check'
    subprocess.run(['c++', '-std=c++17', '-Wall', '-Wextra', '-Werror',
                    '-I', str(Path(__file__).resolve().parents[1] / 'include'),
                    str(source), '-o', str(executable)], check=True)
    subprocess.run([str(executable)], check=True)
