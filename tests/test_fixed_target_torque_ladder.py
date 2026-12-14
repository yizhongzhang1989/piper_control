"""Amplitude-history experiment and ownership/failure invariants; no hardware."""
from pathlib import Path
import subprocess

def test_finite_ladder_exact_waveform_and_failures(tmp_path):
    source=tmp_path/'ladder.cpp'
    source.write_text(r'''
#include "piper_control/fixed_target_torque_probe.hpp"
#include <cassert>
#include <cstring>
using P=piper_control::FixedTargetTorqueProbe;
int main(){
 P::Vec q{{.1,.9,-1.,1.3,.1,-.1}},v{},age{};age.fill(.005);
 auto wave=P::Waveform::Sine3AmplitudeLadder;
 assert(std::strcmp(P::name(wave),"sine3_amplitude_ladder")==0);
 P p;double clock=100.,elapsed=0.,last=0.;int n=0;
 std::array<double,5> maxima{},minima{};
 while(elapsed<16.){
  double dt=n++%3==0?.0025:.005;
  auto out=p.advance(q,v,q,v,age,clock,dt,.3,wave);
  double desired=0.;int k=0;
  for(double amplitude:{.1,.2,.3,.2,.1}){
   double cycles=3.*(elapsed-1.-2.5*k);
   if(cycles>0.&&cycles<6.){
    double u=std::min({cycles,6.-cycles,1.});
    desired=amplitude*u*u*u*(10.-15.*u+6.*u*u)*std::sin(2.*std::acos(-1.)*cycles);
    maxima[k]=std::max(maxima[k],out[3]);minima[k]=std::min(minima[k],out[3]);
   }++k;
  }
  assert(std::abs(out[3]-desired)<1e-10);
  assert(std::abs(out[3])<=.3&&std::abs(out[3]-last)<=8.*.005+1e-10);
  for(int j=0;j<6;++j)if(j!=3)assert(out[j]==0.);
  if(elapsed<1.||elapsed>=13.)assert(out==P::Vec{});
  last=out[3];clock+=dt;elapsed=clock-100.;
 }
 int k=0;for(double amplitude:{.1,.2,.3,.2,.1}){
  assert(maxima[k]>amplitude*.995&&minima[k]<-amplitude*.995);++k;
 }
 assert(p.complete()&&!p.active());p.reset();assert(!p.complete()&&p.torque()==P::Vec{});
 for(int kind=0;kind<8;++kind){
  P f;f.advance(q,v,q,v,age,300.,.005,.3,wave);
  auto ref=q,measured=q,mv=v,ages=age;double t=300.005,period=.005,amp=.3;auto w=wave;
  if(kind==0)ref[3]+=.001;
  if(kind==1)measured[3]+=.01001;
  if(kind==2)mv[3]=.351;
  if(kind==3)ages[3]=.031;
  if(kind==4)t+=.021;
  if(kind==5)period=.021;
  if(kind==6)amp=.2;
  if(kind==7)w=P::Waveform::Sine357;
  bool failed=false;try{f.advance(ref,v,measured,mv,ages,t,period,amp,w);}catch(...){failed=true;}
  assert(failed&&f.failed()&&f.torque()==P::Vec{});
 }
 bool bad=false;try{P::validate(.3,2,wave);}catch(...){bad=true;}assert(bad);
}
''')
    root=Path(__file__).resolve().parents[1]
    subprocess.run(['g++','-std=c++17','-O2','-I'+str(root/'include'),str(source),'-o',str(tmp_path/'check')],check=True)
    subprocess.run([str(tmp_path/'check')],check=True)
