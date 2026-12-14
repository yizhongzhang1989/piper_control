"""Compiled reference-phase option: bounded output, direction, reset, default identity."""
import subprocess
from pathlib import Path


def test_reference_phase_lead_contract(tmp_path):
    source = tmp_path / 'phase.cpp'
    source.write_text(r'''
#include "piper_control/motion_spatial_torque.hpp"
#include <cassert>
#include <limits>
using piper_control::MotionSpatialTorque;
int main() {
  constexpr double pi=3.14159265358979323846;
  for(double bad:{-.0001,1.0001,std::numeric_limits<double>::quiet_NaN(),std::numeric_limits<double>::infinity()}) {
    try { MotionSpatialTorque::validate_phase_lead(bad,2);assert(false); }
    catch(const std::invalid_argument&) {}
  }
  for(unsigned axis:{0u,1u,3u,4u,5u,6u,7u}) {
    try {MotionSpatialTorque t;t.update(0.,.1,.005,.05,.01,0.,0.,.005,.01,1.,axis,0.,0.,1.);assert(false);}
    catch(const std::invalid_argument&) {}
  }
  MotionSpatialTorque legacy,disabled,enabled;
  double previous=0.;
  for(int i=0;i<3000;++i) {
    double v=.4*std::sin(i*.005),q=-1.05+.04*std::sin(i*.03);
    double a=legacy.update(q,v,.005,.3,.01155,-1.82,-1.05,.005,.01,30.,2);
    double b=disabled.update(q,v,.005,.3,.01155,-1.82,-1.05,.005,.01,30.,2,0.,0.,0.);
    assert(a==b && disabled.phase_lead()==0.);
    double c=enabled.update(q,v,.005,.3,.01155,-1.82,-1.05,.005,.01,30.,2,0.,0.,1.);
    assert(std::abs(c)<=.3 && std::abs(c-previous)<=.15+1e-14);previous=c;
    assert(std::abs(enabled.phase_lead())<pi/2 && enabled.phase_lead()*v>=0.);
  }
  // A constant-velocity sinusoidal reference: the finite filter phase
  // discrepancy decreases for either direction, without changing its period.
  for(double v:{-.15,.15}) {
    MotionSpatialTorque plain,lead;double ps=0.,pc=0.,ls=0.,lc=0.;
    for(int i=0;i<2200;++i) {
      double q=-1.05+v*i*.005,theta=2*pi*(q+1.05)/.01155-1.82;
      double a=plain.update(q,v,.005,.3,.01155,-1.82,-1.05,.005,.01,30.,2);
      double b=lead.update(q,v,.005,.3,.01155,-1.82,-1.05,.005,.01,30.,2,0.,0.,1.);
      if(i>200){ps+=a*std::sin(theta);pc+=a*std::cos(theta);ls+=b*std::sin(theta);lc+=b*std::cos(theta);}
    }
    assert(std::abs(std::atan2(lc,ls))<std::abs(std::atan2(pc,ps)));
  }
  for(int i=0;i<300;++i) previous=enabled.update(-1.04,0.,.005,.3,.01155,-1.82,-1.05,.005,.01,30.,2,0.,0.,1.);
  assert(std::abs(previous)<1e-12 && enabled.phase_lead()==0.);
  enabled.reset();assert(enabled.phase_lead()==0.);
  assert(enabled.update(-1.,.3,.005,.3,.01155,-1.82,-1.05,.005,.01,30.,2,0.,0.,1.)==0.);
  assert(enabled.update(-1.,.3,.021,.3,.01155,-1.82,-1.05,.005,.01,30.,2,0.,0.,1.)==0.);
  assert(enabled.phase_lead()==0.);
}
''')
    executable = tmp_path / 'phase'
    subprocess.run(['c++', '-std=c++17', '-Wall', '-Wextra', '-Werror', '-I',
                    str(Path(__file__).resolve().parents[1] / 'include'), str(source), '-o', str(executable)], check=True)
    subprocess.run([str(executable)], check=True)
