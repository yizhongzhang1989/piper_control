"""Finite J4 identification waveform and failure/reset semantics; no hardware."""
from pathlib import Path
import subprocess


def test_fixed_target_torque_probe_envelope_and_lifecycle(tmp_path):
    source=tmp_path/'check.cpp'
    source.write_text(r'''
#include "piper_control/fixed_target_torque_probe.hpp"
#include <cassert>
#include <limits>
using P=piper_control::FixedTargetTorqueProbe;
int main() {
 P p; P::Vec q{{.1,.9,-1.,1.3,.1,-.1}},v{},age{};age.fill(.005);
 assert(!p.active() && p.torque()==P::Vec{});
 double positive=0.,negative=0.,previous=0.;
 for(int i=0;i<=3400;++i){double t=100.+i*.005;
  auto out=p.advance(q,v,q,v,age,t,.005,.3);
  for(int j=0;j<6;++j)if(j!=3)assert(out[j]==0.);
  assert(std::abs(out[3])<=.3 && std::abs(out[3]-previous)<=.005+1e-12);
  previous=out[3];positive=std::max(positive,out[3]);negative=std::min(negative,out[3]);
  if(i<=400 || i>=2400)assert(std::abs(out[3])<1e-12);
  if(i==800)assert(out[3]==.3);
  if(i==2000)assert(out[3]==-.3);
 }
 assert(positive==.3 && negative==-.3 && p.complete() && !p.active());
 assert(p.torque()==P::Vec{}); // No repeat on continuing ownership.
 p.reset();assert(!p.active() && !p.complete() && p.torque()==P::Vec{});
 // Interrupt while nonzero, then new explicit ownership starts from zero.
 for(int i=0;i<650;++i)p.advance(q,v,q,v,age,200.+i*.005,.005,.3);
 assert(p.torque()[3]>.29);p.reset();assert(p.torque()==P::Vec{});
 assert(p.advance(q,v,q,v,age,300.,.005,.3)==P::Vec{});
 for(int kind=0;kind<9;++kind){
  P f;f.advance(q,v,q,v,age,400.,.005,.3);
  auto ref=q,vel=v,measured=q,mv=v,ages=age;double t=400.005,period=.005;
  if(kind==0)ref[1]+=.00001;
  if(kind==1)vel[2]=.00001;
  if(kind==2)measured[3]+=.01001;
  if(kind==3)mv[3]=.251;
  if(kind==4)ages[0]=.030001;
  if(kind==5)period=.021;
  if(kind==6)t=400.021;
  if(kind==7)t=400.;
  if(kind==8)measured[5]=std::numeric_limits<double>::quiet_NaN();
  bool failed=false;try{f.advance(ref,vel,measured,mv,ages,t,period,.3);}catch(...){failed=true;}
  assert(failed && f.failed() && !f.active() && f.torque()==P::Vec{});
  failed=false;try{f.advance(q,v,q,v,age,400.01,.005,.3);}catch(...){failed=true;}
  assert(failed); // Fresh input cannot restart a failed pulse.
  f.reset();assert(f.advance(q,v,q,v,age,500.,.005,.3)==P::Vec{});
 }
 for(double x:{0.,.049,.30001,std::numeric_limits<double>::infinity()}){
  bool bad=false;try{P::validate(x);}catch(...){bad=true;}assert(bad);
 }
 // Independent analytic specification, nonuniform legal write intervals.
 P sine;double previous_sine=0.,clock=1000.,elapsed=0.;int step=0;
 while(elapsed<17.) {
  double dt=(step++%3==0)?.0025:.005;
  auto out=sine.advance(q,v,q,v,age,clock,dt,.3,P::Waveform::Sine357);
  double expected=0.;
  for(auto spec:std::array<std::array<double,2>,3>{{{{2.,3.}},{{7.,5.}},{{10.4,7.}}}}) {
   double cycles=(elapsed-spec[0])*spec[1];
   if(cycles>0. && cycles<12.) {
    double u=std::min({cycles,12.-cycles,1.});
    expected=.3*u*u*u*(10.+u*(-15.+6.*u))*std::sin(2.*std::acos(-1.)*cycles);
   }
  }
  assert(std::abs(out[3]-expected)<1e-9 && std::abs(out[3])<=.3);
  if(step>1)assert(std::abs(out[3]-previous_sine)<=18.*.005+1e-9);
  for(int j=0;j<6;++j)if(j!=3)assert(out[j]==0.);
  previous_sine=out[3];clock+=dt;elapsed=clock-1000.;
 }
 assert(sine.complete() && !sine.active() && sine.torque()==P::Vec{});
 for(int kind=0;kind<2;++kind) {
  P f;f.advance(q,v,q,v,age,100.,.005,.3,P::Waveform::Sine357);
  bool bad=false;try{f.advance(q,v,q,v,age,100.005,.005,kind==0?.2:.3,
    kind==0?P::Waveform::Sine357:P::Waveform::SignedQuintic);}catch(...){bad=true;}
  assert(bad && f.failed() && f.torque()==P::Vec{});
 }

 // J3 uses the same fixed reference and lifecycle, with a separate 1 Nm cap.
 P shoulder;double previous3=0.;
 for(int i=0;i<=3200;++i) {
  auto out=shoulder.advance(q,v,q,v,age,2000.+i*.005,.005,1.,P::Waveform::SignedQuintic,2);
  assert(std::abs(out[2])<=1. && std::abs(out[2]-previous3)<=2.*.005+1e-12);
  for(int j=0;j<6;++j)if(j!=2)assert(out[j]==0.);
  if(i==800)assert(out[2]==1.);
  if(i==2000)assert(out[2]==-1.);
  if(i<400 || i>=2400)assert(out[2]==0.);
  previous3=out[2];
 }
 assert(shoulder.complete() && shoulder.torque()==P::Vec{});
 // A changed axis, invalid amplitude/waveform, stale input, velocity overrun,
 // or moved reference must clear an already nonzero output and latch failure.
 for(int kind=0;kind<7;++kind) {
  P f;for(int i=0;i<=650;++i)f.advance(q,v,q,v,age,3000.+i*.005,.005,1.,P::Waveform::SignedQuintic,2);
  assert(f.torque()[2]==1.);
  auto ref=q,mv=v,ages=age;size_t joint=2;double amp=1.;auto wave=P::Waveform::SignedQuintic;
  if(kind==0){joint=3;amp=.3;}
  if(kind==1)amp=1.00001;
  if(kind==2)wave=P::Waveform::Sine357;
  if(kind==3)ages[2]=.031;
  if(kind==4)mv[2]=.100001;
  if(kind==5)ref[0]+=.001;
  if(kind==6)joint=6;
  bool bad=false;try{f.advance(ref,v,q,mv,ages,3003.255,.005,amp,wave,joint);}catch(...){bad=true;}
  assert(bad && f.failed() && f.torque()==P::Vec{});
  f.reset();assert(f.advance(q,v,q,v,age,4000.,.005,1.,P::Waveform::SignedQuintic,2)==P::Vec{});
 }
 for(size_t joint:{0u,1u,4u,5u,6u}){bool bad=false;try{P::validate(.3,joint);}catch(...){bad=true;}assert(bad);}
 P watch;auto measured_velocity=v;measured_velocity[3]=-.253;
 watch.advance(q,v,q,measured_velocity,age,200.,.005,.3,P::Waveform::Sine357);
 measured_velocity[3]=.350001;bool exceeded=false;
 try{watch.advance(q,v,q,measured_velocity,age,200.005,.005,.3,P::Waveform::Sine357);}catch(...){exceeded=true;}
 assert(exceeded && watch.failed() && watch.torque()==P::Vec{});
}
''')
    include=Path(__file__).resolve().parents[1]/'include'
    subprocess.run(['c++','-std=c++17','-O2','-Wall','-Wextra','-Werror','-I',str(include),str(source),'-o',str(tmp_path/'check')],check=True)
    subprocess.run([str(tmp_path/'check')],check=True)


def test_carrier_is_finite_axis_bound_and_clears_on_every_failure(tmp_path):
    source=tmp_path/'carrier.cpp'
    source.write_text(r'''
#include "piper_control/fixed_target_torque_probe.hpp"
#include <cassert>
using P=piper_control::FixedTargetTorqueProbe;

double h(double u){return u*u*u*(10.+u*(-15.+6.*u));}
int main(){
 P::Vec q{{.1,.9,-1.,1.3,.1,-.1}},v{},age{};age.fill(.005);
 for(double frequency:{20.,40.}) {
 const auto W=frequency==40.?P::Waveform::SignedQuinticCarrier40:P::Waveform::SignedQuinticCarrier20;
 const double limit=frequency==40.?55.:30.;
 assert(P::carrier_frequency(W)==frequency);
 for(double step:{.002,.005,.007,.01}){
  if(frequency==40. && step==.01)continue;
  P p;double prior=0.;
  for(int i=0;i*step<=16.;++i){
   double t=i*step;auto out=p.advance(q,v,q,v,age,100.+t,step,.3,W);
   double base=t<2?0.:t<3?.3*h(t-2):t<5?.3:t<6?.3*(1-h(t-5)):t<8?0.:t<9?-.3*h(t-8):t<11?-.3:t<12?-.3*(1-h(t-11)):0.;
   double carrier=t>.5 && t<12.75?.2*h(std::min({(t-.5)/.25,(12.75-t)/.25,1.}))*std::sin(2.*frequency*std::acos(-1.)*(t-.5)):0.;
   assert(std::abs(out[3]-base-carrier)<1e-10 && std::abs(out[3])<=.5);
   assert(std::abs(p.carrier_torque()-carrier)<1e-10 && std::abs(p.base_torque()-base)<1e-10);
   for(int j=0;j<6;++j)if(j!=3)assert(out[j]==0.);
   assert(std::abs(out[3]-prior)<=limit*step+1e-10);prior=out[3];
   if(t>=12.75)assert(out[3]==0.);
  }
  assert(p.complete() && p.torque()==P::Vec{});
 }
 for(int kind=0;kind<9;++kind){
  P p;for(int i=0;i<=651;++i)p.advance(q,v,q,v,age,100.+i*.005,.005,.3,W);
  assert(std::abs(p.carrier_torque())>.1 && p.base_torque()==.3);
  auto ref=q,mv=v,ages=age;double now=103.260,period=.005,amp=.3;auto wave=W;size_t joint=3;
  if(kind==0)now=frequency==40.?103.264:103.272; // 9 ms source clock gap, even if supplied period is 5 ms.
  if(kind==1)period=frequency==40.?.009:.017;
  if(kind==2)mv[3]=.351;
  if(kind==3)ages[0]=.031;
  if(kind==4)ref[0]+=.001;
  if(kind==5)joint=2;
  if(kind==6)wave=P::Waveform::SignedQuintic;
  if(kind==7)amp=.30001;
  if(kind==8)wave=static_cast<P::Waveform>(99);
  bool bad=false;try{p.advance(ref,v,q,mv,ages,now,period,amp,wave,joint);}catch(...){bad=true;}
  assert(bad && p.failed() && p.torque()==P::Vec{} && p.base_torque()==0. && p.carrier_torque()==0.);
  p.reset();assert(p.advance(q,v,q,v,age,200.,.005,.3,W)==P::Vec{});
 }
 }
}
''')
    include=Path(__file__).resolve().parents[1]/'include'
    subprocess.run(['c++','-std=c++17','-O2','-Wall','-Wextra','-Werror','-I',str(include),str(source),'-o',str(tmp_path/'carrier')],check=True)
    subprocess.run([str(tmp_path/'carrier')],check=True)


def test_strong_carrier_keeps_half_nm_total_and_original_failure_guards(tmp_path):
    source=tmp_path/'carrier.cpp'
    source.write_text(r'''
#include "piper_control/fixed_target_torque_probe.hpp"
#include <cassert>
using P=piper_control::FixedTargetTorqueProbe;

double h(double u){return u*u*u*(10.+u*(-15.+6.*u));}
int main(){
 P::Vec q{{.1,.9,-1.,1.3,.1,-.1}},v{},age{};age.fill(.005);
 for(double frequency:{40.}) {
 const auto W=P::Waveform::SignedQuinticCarrier40Strong;
 assert(P::carrier_amplitude(W)==.4 && P::maximum_control_interval(W)==.01);
 for(double amp:{.100001,.3}){bool bad=false;try{P::validate(amp,3,W);}catch(...){bad=true;}assert(bad);}
 P::validate(.1,3,W);
 for(double epoch:{100.,802536.}) {
  P p;
  for(int i=0;i<=1500;++i)p.advance(q,v,q,v,age,epoch+i*.01,.01,.1,W);
  assert(p.complete());
  for(bool period_failure:{false,true}) {
   P rejected;rejected.advance(q,v,q,v,age,epoch,.005,.1,W);
   bool bad=false;try{rejected.advance(q,v,q,v,age,epoch+.010001,
     period_failure?.010001:.005,.1,W);}catch(...){bad=true;}
   assert(bad && rejected.failed() && rejected.torque()==P::Vec{});
  }
 }

 const double limit=110.;
 assert(P::carrier_frequency(W)==frequency);
 for(double step:{.002,.005,.007,.00842,.0099,.01}){
  P p;double prior=0.;
  for(int i=0;i*step<=16.;++i){
   double t=i*step;auto out=p.advance(q,v,q,v,age,100.+t,step,.1,W);
   double base=t<2?0.:t<3?.1*h(t-2):t<5?.1:t<6?.1*(1-h(t-5)):t<8?0.:t<9?-.1*h(t-8):t<11?-.1:t<12?-.1*(1-h(t-11)):0.;
   double carrier=t>.5 && t<12.75?.4*h(std::min({(t-.5)/.25,(12.75-t)/.25,1.}))*std::sin(2.*frequency*std::acos(-1.)*(t-.5)):0.;
   assert(std::abs(out[3]-base-carrier)<1e-10 && std::abs(out[3])<=.5);
   assert(std::abs(p.carrier_torque()-carrier)<1e-10 && std::abs(p.base_torque()-base)<1e-10);
   for(int j=0;j<6;++j)if(j!=3)assert(out[j]==0.);
   assert(std::abs(out[3]-prior)<=limit*step+1e-10);prior=out[3];
   if(t>=12.75)assert(out[3]==0.);
  }
  assert(p.complete() && p.torque()==P::Vec{});
 }
 for(int kind=0;kind<9;++kind){
  P p;for(int i=0;i<=651;++i)p.advance(q,v,q,v,age,100.+i*.005,.005,.1,W);
  assert(std::abs(p.carrier_torque())>.1 && p.base_torque()==.1);
  auto ref=q,mv=v,ages=age;double now=103.260,period=.005,amp=.1;auto wave=W;size_t joint=3;
  if(kind==0)now=103.265001; // 10.001ms clock gap must clear even with period5ms.
  if(kind==1)period=.010001;
  if(kind==2)mv[3]=.351;
  if(kind==3)ages[0]=.031;
  if(kind==4)ref[0]+=.001;
  if(kind==5)joint=2;
  if(kind==6)wave=P::Waveform::SignedQuintic;
  if(kind==7)amp=.100001;
  if(kind==8)wave=static_cast<P::Waveform>(99);
  bool bad=false;try{p.advance(ref,v,q,mv,ages,now,period,amp,wave,joint);}catch(...){bad=true;}
  assert(bad && p.failed() && p.torque()==P::Vec{} && p.base_torque()==0. && p.carrier_torque()==0.);
  p.reset();assert(p.advance(q,v,q,v,age,200.,.005,.1,W)==P::Vec{});
 }
 }
}
''')
    include=Path(__file__).resolve().parents[1]/'include'
    subprocess.run(['c++','-std=c++17','-O2','-Wall','-Wextra','-Werror','-I',str(include),str(source),'-o',str(tmp_path/'carrier')],check=True)
    subprocess.run([str(tmp_path/'carrier')],check=True)


def test_low_frequency_probe_full_wave_and_faults(tmp_path):
    source=tmp_path/'low.cpp'
    source.write_text(r'''
#include "piper_control/fixed_target_torque_probe.hpp"
#include <cassert>
#include <string>
using P=piper_control::FixedTargetTorqueProbe;
int main(){
 const auto W=P::Waveform::Sine124;P::Vec q{{.1,.9,-1.,1.3,.1,-.1}},v{},age{};age.fill(.005);
 assert(std::string(P::name(W))=="sine_1_2_4");
 assert(P::maximum_control_interval(W)==.02);
 for(double epoch:{100.,802536.}) {
  P p;
  for(int i=0;i<=70;++i)p.advance(q,v,q,v,age,epoch+i*.02,.02,.3,W);
  assert(!p.failed() && std::abs(p.torque()[3])>.01);
  bool rejected=false;
  try{p.advance(q,v,q,v,age,epoch+70*.02+.020001,.005,.3,W);}catch(...){rejected=true;}
  assert(rejected && p.failed() && p.torque()==P::Vec{});
 }
 for(double dt:{.001,.005,.007,.019}) {
  P p;double previous=0.;
  for(int i=0;i*dt<=16.;++i) {
   const double t=i*dt;auto x=p.advance(q,v,q,v,age,100.+t,dt,.3,W);
   double expected=0.;const double starts[]={1.,7.5,11.},fs[]={1.,2.,4.};
   for(int k=0;k<3;++k){double c=(t-starts[k])*fs[k];if(c>0. && c<6.){
    double z=std::min({c,6.-c,1.});expected=.3*z*z*z*(10.-15.*z+6.*z*z)*std::sin(2.*std::acos(-1.)*c);}}
   assert(std::abs(x[3]-expected)<1e-10 && std::abs(x[3])<=.3);
   assert(std::abs(x[3]-previous)<=10.*dt+1e-10);previous=x[3];
   for(int j=0;j<6;++j)if(j!=3)assert(x[j]==0.);
   if(t>=12.5)assert(x==P::Vec{});
  }
  assert(p.complete());p.reset();assert(!p.active() && !p.complete());
 }
 for(int fault=0;fault<8;++fault) {
  P p;for(int i=0;i<=450;++i)p.advance(q,v,q,v,age,100.+i*.005,.005,.3,W);
  assert(std::abs(p.torque()[3])>.01);
  auto ref=q,measured=q,mv=v,rv=v,a=age;double period=.005,clock=102.255,amplitude=.3;
  if(fault==0)ref[3]+=.000001;
  if(fault==1)mv[3]=.351;
  if(fault==2)a[3]=.031;
  if(fault==3)measured[3]+=.010001;
  if(fault==4)clock=102.270001;
  if(fault==5)period=.020001;
  if(fault==6)rv[3]=.001;
  if(fault==7)amplitude=.300001;
  bool bad=false;try{p.advance(ref,rv,measured,mv,a,clock,period,amplitude,W);}catch(...){bad=true;}
  assert(bad && p.failed() && p.torque()==P::Vec{});
 }
 bool bad=false;try{P::validate(.3,2,W);}catch(...){bad=true;}assert(bad);
}
''')
    exe=tmp_path/'low'
    subprocess.run(['c++','-std=c++17','-Wall','-Wextra','-Werror','-I',str(Path(__file__).resolve().parents[1]/'include'),str(source),'-o',str(exe)],check=True)
    subprocess.run([str(exe)],check=True)
