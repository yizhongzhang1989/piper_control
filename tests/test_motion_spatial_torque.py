"""Compiled small torque law: filtering, slew, reset and input validity."""
from pathlib import Path
import subprocess

def test_motion_spatial_torque(tmp_path):
    p=tmp_path/'check.cpp'
    p.write_text(r'''
#include "piper_control/motion_spatial_torque.hpp"
#include <cassert>
#include <limits>
using namespace piper_control;
int main() {
  MotionSpatialTorque t;
  auto step=[&](double q,double v,double dt=.005){return t.update(q,v,dt,.06,.007825,.25,1.322,.005,.01,1.5);};
  assert(step(1.322,.02)==0.);
  double old=0.,max_seen=0.;
  for(int i=1;i<6000;++i) {
    const double q=1.322+.02*std::sin(i*.005),v=i<5000?.02*std::cos(i*.005):0.;
    const double out=step(q,v);assert(std::abs(out)<=.06);
    assert(std::abs(out-old)<=1.5*.005+1e-14);old=out;max_seen=std::max(max_seen,std::abs(out));
  }
  assert(max_seen>.05 && std::abs(old)<1e-12);
  t.reset();assert(step(1.5,.02)==0.);
  assert(step(1.5,.02,.03)==0.);assert(step(1.5,.02)==0.);
  t.reset();assert(step(1.5,0.)==0.);assert(step(1.4,0.)==0.);
  // At a fixed phase a steady input converges to the independent static law.
  for(int i=0;i<200;++i)old=step(1.323,.02);
  const double expected=.06*std::sin(6.283185307179586*(1.323-1.322)/.007825+.25)*std::tanh(4.);
  assert(std::abs(old-expected)<1e-12);
  for(double bad : {-1.,.10001,std::numeric_limits<double>::quiet_NaN()}) {
    try {MotionSpatialTorque::validate(bad,.01,0.,0.,.005,.01,1.);assert(false);}
    catch(const std::invalid_argument &) {}
  }
  for(double bad : {.00499,.05001,std::numeric_limits<double>::infinity()}) {
    try {MotionSpatialTorque::validate(.06,bad,0.,0.,.005,.01,1.);assert(false);}
    catch(const std::invalid_argument &) {}
  }
  for(double bad : {0.,2.001}) {
    try {MotionSpatialTorque::validate(.06,.01,0.,0.,.005,.01,bad);assert(false);}
    catch(const std::invalid_argument &) {}
  }
  try {step(std::numeric_limits<double>::quiet_NaN(),.02);assert(false);}
  catch(const std::invalid_argument &) {}
  // Only explicit J3 can use the extended budget. Verify a complete periodic
  // reference, slew, zero-velocity decay and reset, including a timing gap.
  for(unsigned axis : {0u,1u,3u,4u,5u,6u,7u}) {
    try {MotionSpatialTorque::validate(.3,.01155,-1.54,-1.05,.005,.01,6.,axis);assert(false);}
    catch(const std::invalid_argument &) {}
  }
  for(double amplitude : {.30001,-.001}) {
    try {MotionSpatialTorque::validate(amplitude,.01155,-1.54,-1.05,.005,.01,6.,2);assert(false);}
    catch(const std::invalid_argument &) {}
  }
  try {MotionSpatialTorque::validate(.3,.01155,-1.54,-1.05,.005,.01,60.001,2);assert(false);}
  catch(const std::invalid_argument &) {}
  t.reset();old=0.;max_seen=0.;
  auto shoulder=[&](double q,double v,double dt=.005){return t.update(q,v,dt,.3,.01155,-1.54,-1.05,.005,.01,6.,2);};
  for(int i=0;i<4000;++i) {
    double out=shoulder(-1.05+.02*std::sin(i*.005*2.5),.05*std::cos(i*.005*2.5));
    assert(std::abs(out)<=.3 && std::abs(out-old)<=6.*.005+1e-14);
    old=out;max_seen=std::max(max_seen,std::abs(out));
  }
  assert(max_seen>.25);
  for(int i=0;i<200;++i)old=shoulder(-1.05,0.);
  assert(std::abs(old)<1e-12);
  // Faster shoulder profile retains its amplitude and reset contracts, while
  // the existing 6 Nm/s profile above remains independently exercised.
  for(unsigned axis : {0u,1u,3u,4u,5u,6u,7u}) {
    try {MotionSpatialTorque::validate(.05,.01155,-1.82,-1.05,.005,.01,30.,axis);assert(false);}
    catch(const std::invalid_argument &) {}
  }
  MotionSpatialTorque faster;
  double previous=0.,fast_max=0.;
  for(int i=0;i<2000;++i) {
    const double velocity=i<1500?.15:0.;
    const double q=-1.05+.15*.005*std::min(i,1500);
    const double value=faster.update(q,velocity,.005,.3,.01155,-1.82,-1.05,.005,.01,30.,2);
    assert(std::abs(value)<=.3 && std::abs(value-previous)<=30.*.005+1e-14);
    previous=value;fast_max=std::max(fast_max,std::abs(value));
  }
  assert(fast_max>.2 && std::abs(previous)<1e-12);
  faster.reset();assert(faster.update(-1.,.15,.005,.3,.01155,-1.82,-1.05,.005,.01,30.,2)==0.);
  assert(faster.update(-1.,.15,.021,.3,.01155,-1.82,-1.05,.005,.01,30.,2)==0.);
  // J3-only 1ms filter / 60Nm/s finite bandwidth experiment. Other axes
  // retain their filter floor, even when a low amplitude would fit their cap.
  for(unsigned axis : {0u,1u,3u,4u,5u,6u,7u}) {
    try {MotionSpatialTorque::validate(.05,.01155,0.,-1.,.005,.001,1.,axis);assert(false);}
    catch(const std::invalid_argument &) {}
  }
  try {MotionSpatialTorque::validate(.3,.01155,0.,-1.,.005,.000999,60.,2);assert(false);}
  catch(const std::invalid_argument &) {}
  MotionSpatialTorque bandwidth;double last=0.;
  for(int i=0;i<1000;++i) {
    const double velocity=i<800?.37:0.;
    const double value=bandwidth.update(-1.05+.37*.005*std::min(i,800),velocity,.005,.3,.01155,-1.82,-1.05,.005,.001,60.,2);
    assert(std::abs(value)<=.3 && std::abs(value-last)<=60.*.005+1e-14);last=value;
  }
  assert(std::abs(last)<1e-12);
  bandwidth.reset();assert(bandwidth.update(-1.,.37,.005,.3,.01155,-1.82,-1.05,.005,.001,60.,2)==0.);
  assert(bandwidth.update(-1.,.37,.021,.3,.01155,-1.82,-1.05,.005,.001,60.,2)==0.);
  // Optional J3 taper is identical below its lower threshold, including
  // direction reversals. Transitioning to zero desired torque retains slew.
  MotionSpatialTorque untapered, tapered;
  double taper_previous=0.;
  for(int i=0;i<3000;++i) {
    const double v=.19*std::sin(i*.005),q=-1.05+.04*std::sin(i*.015);
    const double plain=untapered.update(q,v,.005,.3,.01155,-1.82,-1.05,.005,.01,30.,2);
    const double reduced=tapered.update(q,v,.005,.3,.01155,-1.82,-1.05,.005,.01,30.,2,.2,.3);
    assert(plain==reduced);taper_previous=reduced;
  }
  for(int i=0;i<200;++i) {
    const double reduced=tapered.update(-1.047,.4,.005,.3,.01155,-1.82,-1.05,.005,.01,30.,2,.2,.3);
    assert(std::abs(reduced-taper_previous)<=.15+1e-14);taper_previous=reduced;
  }
  assert(std::abs(taper_previous)<1e-12);
  for(double v : {-.25,.25}) {
    tapered.reset();
    for(int i=0;i<200;++i)taper_previous=tapered.update(-1.047,v,.005,.3,.01155,-1.82,-1.05,.005,.01,30.,2,.2,.3);
    const double expected=.15*std::sin(6.283185307179586*(.003)/.01155-1.82)*std::tanh(std::abs(v)/.005);
    assert(std::abs(taper_previous-expected)<1e-12);
  }
  for(double lower : {0.,.0499,.3,std::numeric_limits<double>::quiet_NaN()}) {
    try {MotionSpatialTorque::validate_velocity_taper(lower,.3);assert(false);}
    catch(const std::invalid_argument &) {}
  }
  for(double upper : {.1,1.001,std::numeric_limits<double>::infinity()}) {
    try {MotionSpatialTorque::validate_velocity_taper(.2,upper);assert(false);}
    catch(const std::invalid_argument &) {}
  }
  for(unsigned axis : {0u,1u,3u,4u,5u,6u}) {
    try {tapered.update(-1.,.2,.005,.05,.01155,-1.82,-1.05,.005,.01,1.,axis,.2,.3);assert(false);}
    catch(const std::invalid_argument &) {}
  }
  tapered.reset();assert(tapered.update(-1.,.25,.005,.3,.01155,-1.82,-1.05,.005,.01,30.,2,.2,.3)==0.);
  assert(tapered.update(-1.,.25,.021,.3,.01155,-1.82,-1.05,.005,.01,30.,2,.2,.3)==0.);
  t.reset();assert(shoulder(-1.04,.05)==0.);
  assert(shoulder(-1.04,.05,.03)==0.);assert(shoulder(-1.04,.05)==0.);
}
''')
    out=tmp_path/'check'
    subprocess.run(['c++','-std=c++17','-Wall','-Wextra','-Werror','-I',str(Path(__file__).resolve().parents[1]/'include'),str(p),'-o',str(out)],check=True)
    subprocess.run([str(out)],check=True)
