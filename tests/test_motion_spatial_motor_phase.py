"""The measured-phase option keeps explicit age, axis and torque budgets."""
from pathlib import Path
import subprocess


def test_motor_phase_age_and_nominal_velocity_gate(tmp_path):
    src = tmp_path / 'motor.cpp'
    src.write_text(r'''
#include "piper_control/motion_spatial_torque.hpp"
#include <cassert>
#include <limits>
using namespace piper_control;
int main() {
  MotionSpatialTorque::validate_motor_phase(.02,3);
  MotionSpatialTorque::validate_motor_phase(.02,2);
  for (unsigned axis : {0u,1u,4u,5u,6u}) {
    try {MotionSpatialTorque::validate_motor_phase(.02,axis);assert(false);}
    catch(const std::invalid_argument &) {}
  }
  for(double age : {.00499,.020001,std::numeric_limits<double>::quiet_NaN()}) {
    try {MotionSpatialTorque::validate_motor_phase(age,3);assert(false);}
    catch(const std::invalid_argument &) {}
  }
  const double now=1797170000.;
  assert(MotionSpatialTorque::motor_phase_ready(1.32,now-.019,now,.02));
  assert(MotionSpatialTorque::motor_phase_ready(1.32,1797169999.980008,1797170000.000008,.02));
  assert(!MotionSpatialTorque::motor_phase_ready(1.32,1797169999.980007,1797170000.000008,.02));
  assert(!MotionSpatialTorque::motor_phase_ready(1.32,
    std::nextafter(1797170000.000008,std::numeric_limits<double>::infinity()),1797170000.000008,.02));
  for(double stamp : {0.,now+.0001,now-.021,std::numeric_limits<double>::quiet_NaN()})
    assert(!MotionSpatialTorque::motor_phase_ready(1.32,stamp,now,.02));
  assert(!MotionSpatialTorque::motor_phase_ready(std::numeric_limits<double>::infinity(),now,now,.02));
  MotionSpatialTorque motor,reference;
  auto step=[](MotionSpatialTorque &t,double q,double v) {
    return t.update(q,v,.005,.06,.007825,.15,1.322,.005,.01,2.,3);
  };
  // Half a spatial period changes sign, independently of nominal direction.
  const double q=1.322+.007825/4.;double m=0.,r=0.,previous=0.;
  for(int i=0;i<100;++i) {
    m=step(motor,q,.02);r=step(reference,q+.007825/2.,.02);
    assert(std::abs(m)<=.06 && std::abs(m-previous)<=.01+1e-14);previous=m;
  }
  assert(m>.05 && r<-.05 && std::abs(m+r)<1e-12);
  // Explicit J4 rate6 does not raise amplitude/filter or other-axis budgets.
  for(unsigned axis : {0u,1u,4u,5u,6u}) {
    try {MotionSpatialTorque::validate(.09,.007825,.15,1.322,.005,.01,6.,axis);assert(false);}
    catch(const std::invalid_argument &) {}
  }
  for(double rate : {6.00001,std::numeric_limits<double>::quiet_NaN()}) {
    try {MotionSpatialTorque::validate(.09,.007825,.15,1.322,.005,.01,rate,3);assert(false);}
    catch(const std::invalid_argument &) {}
  }
  MotionSpatialTorque wrist_fast;double last=0.;
  for(int i=0;i<2000;++i) {
    const double value=wrist_fast.update(1.322+.001*std::round(20*std::sin(i*.01)),
      i<1600?.05:0.,.005,.09,.007825,.15,1.322,.005,.01,6.,3);
    assert(std::abs(value)<=.09 && std::abs(value-last)<=.03+1e-14);last=value;
  }
  assert(std::abs(last)<1e-12);
  wrist_fast.reset();assert(wrist_fast.update(1.323,.05,.005,.09,.007825,.15,1.322,.005,.01,6.,3)==0.);
  assert(wrist_fast.update(1.324,.05,.021,.09,.007825,.15,1.322,.005,.01,6.,3)==0.);
  // A stale input is explicitly retired by the owner. Reacquisition starts at
  // zero, and changing measured q at zero nominal velocity injects no torque.
  motor.reset();assert(step(motor,q,.02)==0.);
  for(int i=0;i<100;++i)m=step(motor,q+.001*std::sin(i),0.);
  assert(std::abs(m)<1e-12);
}
''')
    root = Path(__file__).resolve().parents[1]
    subprocess.run(['c++', '-std=c++17', '-O2', '-I'+str(root/'include'),
                    str(src), '-o', str(tmp_path/'motor')], check=True)
    subprocess.run([str(tmp_path/'motor')], check=True)
