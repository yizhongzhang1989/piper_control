from pathlib import Path
import subprocess


def test_phase_lead_frequency_response_and_bounded_fault_reset(tmp_path):
    source=tmp_path/'check.cpp'
    source.write_text(r'''
#include "piper_control/joint_velocity_feedback.hpp"
#include <cassert>
#include <cmath>
#include <limits>
using namespace piper_control;
int main(){
  JointVelocityFeedback f;
  JointVelocityFeedback::Configuration c{.2,.08,10.,.003,.012,.03,.005};
  double low=0,filtered=0,torque=0;
  for(int i=0;i<3000;i++){
    const double dt=i%2?.004:.006;
    const double measured=.15*std::sin(i*.3);
    low+=dt/(.005+dt)*(-measured-low);
    const double lead=6*(-measured)-5*low;
    filtered+=dt/(.003+dt)*(lead-filtered);
    const double desired=std::clamp(.2*filtered,-.08,.08);
    const double last=torque;torque+=std::clamp(desired-torque,-10*dt,10*dt);
    const double actual=f.advance(0,measured,0,.007,true,dt,c);
    assert(std::abs(actual-torque)<1e-14);
    assert(std::abs(actual)<=.08 && std::abs(actual-last)<=10*dt+1e-14);
  }
  assert(f.lead_lowpass()!=0);
  assert(f.advance(0,.1,0,.012001,true,.005,c)==0);
  assert(f.lead_lowpass()==0 && f.filtered_error()==0 && !f.active());
  f.advance(0,.1,0,.006,true,.005,c);f.reset();assert(f.lead_lowpass()==0);
  for(int kind=0;kind<4;kind++){
    f.advance(0,.1,0,.006,true,.005,c);
    assert(f.advance(0,.1,kind==0?.031:0,kind==1?-.001:.006,kind!=2,kind==3?.021:.005,c)==0);
    assert(f.lead_lowpass()==0 && f.torque()==0);
  }
  for(int kind=0;kind<6;kind++){
    auto bad=c;
    if(kind==0)bad.lead_pole_time=0;
    if(kind==1)bad.lead_zero_time=.031;
    if(kind==2)bad.lead_pole_time=.0049;
    if(kind==3)bad.lead_zero_time=.004;
    if(kind==4)bad.gain=.501;
    if(kind==5)bad.lead_zero_time=std::numeric_limits<double>::quiet_NaN();
    bool rejected=false;try{JointVelocityFeedback::validate(bad);}catch(...){rejected=true;}assert(rejected);
  }
  // At a steady10Hz sine the declared lead must advance the output relative
  // to the unchanged plain feedback, while respecting the same small gain.
  JointVelocityFeedback a,b;auto plain=c;plain.lead_zero_time=plain.lead_pole_time=0;
  double as=0,ac=0,bs=0,bc=0;
  for(int i=0;i<1000;i++){
    const double phase=2*3.141592653589793*10*i*.005;
    const double x=.001*std::sin(phase);
    double av=a.advance(x,0,0,.005,true,.005,c),bv=b.advance(x,0,0,.005,true,.005,plain);
    if(i>=200){as+=av*std::sin(phase);ac+=av*std::cos(phase);bs+=bv*std::sin(phase);bc+=bv*std::cos(phase);}
  }
  const double advance=std::atan2(ac,as)-std::atan2(bc,bs);
  assert(advance>.4 && advance<1.);
}
''')
    exe=tmp_path/'check'
    subprocess.run(['g++','-std=c++17','-Wall','-Wextra','-Werror','-UNDEBUG','-I'+str(Path(__file__).resolve().parents[1]/'include'),str(source),'-o',str(exe)],check=True)
    subprocess.run([str(exe)],check=True)
