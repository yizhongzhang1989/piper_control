"""Finite high-frequency response identification retains ownership/fault bounds."""
from pathlib import Path
import subprocess

def test_exact_high_sine_samples_and_failure_clear(tmp_path):
    source=tmp_path/'check.cpp'
    source.write_text(r'''
#include "piper_control/fixed_target_torque_probe.hpp"
#include <cassert>
#include <cstring>
using P=piper_control::FixedTargetTorqueProbe;
int main(){
 P::Vec q{{.1,.9,-1.,1.3,.1,-.1}},v{},age{};age.fill(.005);
 auto wave=P::Waveform::Sine71012;
 assert(std::strcmp(P::name(wave),"sine_7_10_12")==0);
 for(double amp:{.2,.3}){
 P p;double t=100.,last=0.;int count=0;
 std::array<double,3> starts{{2.,3.+12./7.,5.2+12./7.}},freq{{7.,10.,12.}},maxima{},minima{};
 while(t<116.){
  const double elapsed=t-100.,dt=count++%3==0?.0025:.005;
  auto out=p.advance(q,v,q,v,age,t,dt,amp,wave);double expected=0.;
  for(int k=0;k<3;++k){
   double c=(elapsed-starts[k])*freq[k];
   if(c>0.&&c<12.){
    double u=std::min({c,12.-c,1.});expected=amp*u*u*u*(10.-15.*u+6.*u*u)*std::sin(2.*std::acos(-1.)*c);
    maxima[k]=std::max(maxima[k],out[3]);minima[k]=std::min(minima[k],out[3]);
   }
  }
  assert(std::abs(out[3]-expected)<1e-10);
  assert(std::abs(out[3])<=amp && std::abs(out[3]-last)<=30.*.005+1e-10);
  for(int j=0;j<6;++j)if(j!=3)assert(out[j]==0.);
  if(elapsed<2.||elapsed>=6.2+12./7.)assert(out==P::Vec{});
  last=out[3];t+=dt;
 }
 for(int k=0;k<3;++k)assert(maxima[k]>.99*amp&&minima[k]<-.99*amp);
 assert(p.complete()&&!p.active());p.reset();assert(!p.complete()&&p.torque()==P::Vec{});
 }
 for(int kind=0;kind<8;++kind){
  P p;p.advance(q,v,q,v,age,200.,.005,.2,wave);
  auto ref=q,measured=q,mv=v,ages=age;double t=200.005,period=.005,amp=.2;auto w=wave;
  if(kind==0)ref[3]+=.001;
  if(kind==1)measured[3]+=.01001;
  if(kind==2)mv[3]=.351;
  if(kind==3)ages[3]=.031;
  if(kind==4)t+=.021;
  if(kind==5)period=.021;
  if(kind==6)amp=.3;
  if(kind==7)w=P::Waveform::Sine357;
  bool failed=false;try{p.advance(ref,v,measured,mv,ages,t,period,amp,w);}catch(...){failed=true;}
  assert(failed&&p.failed()&&p.torque()==P::Vec{});
 }
 bool bad=false;try{P::validate(.2,2,wave);}catch(...){bad=true;}assert(bad);
}
''')
    root=Path(__file__).resolve().parents[1]
    subprocess.run(['g++','-std=c++17','-O2','-I'+str(root/'include'),str(source),'-o',str(tmp_path/'check')],check=True)
    subprocess.run([str(tmp_path/'check')],check=True)
