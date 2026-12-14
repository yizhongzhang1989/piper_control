from pathlib import Path
import subprocess

def test_position_route_equivalence_and_narrow_bounds(tmp_path):
    source=tmp_path/'route.cpp'
    source.write_text(r'''
#include "piper_control/fixed_target_torque_probe.hpp"
#include <cassert>
#include <limits>
using P=piper_control::FixedTargetTorqueProbe;
int main(){
 P::Vec kp{{500,500,750,96,45,36}},tau{};
 for(int i=-200;i<=200;++i){tau[3]=i*.001;auto q=P::equivalent_position_offset(tau,kp);
  assert(std::abs(kp[3]*q[3]-tau[3])<1e-15 && std::abs(q[3])<=.2/96);
  for(int j=0;j<6;++j)if(j!=3)assert(q[j]==0.);
 }
 for(int kind=0;kind<5;++kind){
  auto k=kp;P::Vec t{};
  if(kind==0)t[3]=.200001;if(kind==1)t[2]=.01;if(kind==2)k[3]=48.;
  if(kind==3)t[3]=std::numeric_limits<double>::quiet_NaN();if(kind==4)k[3]=0.;
  bool failed=false;try{P::equivalent_position_offset(t,k);}catch(...){failed=true;}assert(failed);
 }
 P p;P::Vec q{{0,.5,-.5,0,.1,-.1}},v{},age{};age.fill(.005);
 for(int i=0;i<650;++i){p.advance(q,v,q,v,age,10+i*.005,.005,.2,P::Waveform::Sine71012);}
 auto offset=P::equivalent_position_offset(p.torque(),kp);assert(std::abs(offset[3])>0.);
 p.reset();assert(P::equivalent_position_offset(p.torque(),kp)==P::Vec{});
}
''')
    root=Path(__file__).resolve().parents[1]
    subprocess.run(['g++','-std=c++17','-O2','-I'+str(root/'include'),str(source),'-o',str(tmp_path/'check')],check=True)
    subprocess.run([str(tmp_path/'check')],check=True)
