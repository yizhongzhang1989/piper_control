"""Compiled carrier checks: bounds, zero mean, reset and undersampling rejection."""
from pathlib import Path
import subprocess
import pytest


@pytest.mark.parametrize("amplitude,rate",[(.05,20.),(.1,30.)])
def test_reference_torque_dither(tmp_path,amplitude,rate):
    source=tmp_path/'check.cpp'
    source.write_text(r'''
#include "piper_control/reference_torque_dither.hpp"
#include <cassert>
#include <limits>
using namespace piper_control;
int main() {
 ReferenceTorqueDither d;
 auto step=[&](double v,double dt=.005) { return d.update(v,dt,TEST_AMPLITUDE,40.,.005,.02,TEST_RATE); };
 assert(step(0.)==0. && step(.02)==0.);
 double old=0.,sum=0.,peak=0.;
 for(int i=0;i<2000;++i) {
   double x=step(.02);assert(std::abs(x)<=TEST_AMPLITUDE);
   assert(std::abs(x-old)<=TEST_RATE*.005+1e-14);old=x;
   if(i>=1000) {sum+=x;peak=std::max(peak,std::abs(x));}
 }
 assert(std::abs(sum)<1e-9 && peak>.9*TEST_AMPLITUDE);
 assert(step(0.)==0. && d.phase()==0. && d.gate()==0.);
 assert(step(-.02)==0.);
 assert(step(-.02)!=0.);
 assert(step(-.02,.009)==0.); // Fewer than three samples per 40 Hz cycle.
 assert(step(-.02)==0.);     // Re-entry seeds without a torque pulse.
 d.reset();assert(step(.03)==0.);
 for(double x : {-.01,.1001,std::numeric_limits<double>::quiet_NaN()}) {
  try {ReferenceTorqueDither::validate(x,40.,.005,.02,20.);assert(false);}
  catch(const std::invalid_argument &) {}
 }
 for(double f : {19.9,40.1,std::numeric_limits<double>::infinity()}) {
  try {ReferenceTorqueDither::validate(.05,f,.005,.02,20.);assert(false);}
  catch(const std::invalid_argument &) {}
 }
 try {step(std::numeric_limits<double>::quiet_NaN());assert(false);}
 catch(const std::invalid_argument &) {}
 for(int i=0;i<500;++i) {
  double x=d.update(.02,.005,0.,40.,.005,.02,20.);assert(x==0.);
 }
}
''')
    exe=tmp_path/'check'
    subprocess.run(['c++',f'-DTEST_AMPLITUDE={amplitude}',f'-DTEST_RATE={rate}','-std=c++17','-Wall','-Wextra','-Werror','-I',str(Path(__file__).resolve().parents[1]/'include'),str(source),'-o',str(exe)],check=True)
    subprocess.run([str(exe)],check=True)
