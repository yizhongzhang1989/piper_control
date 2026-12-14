"""Source-clock control law, bounded output and discontinuity rejection."""
from pathlib import Path
import subprocess


def test_source_clock_velocity_feedback_limits_and_reset(tmp_path):
    source = tmp_path / 'check.cpp'
    source.write_text(r'''
#include "piper_control/joint_velocity_feedback.hpp"
#include "piper_control/reference_time_alignment.hpp"
#include <cassert>
#include <limits>
using namespace piper_control;
int main() {
  JointVelocityFeedback f; JointVelocityFeedback::Configuration c{.5,.08,10.,.003,.012};
  // Accelerating reference: match the old successful reference, not the new one.
  std::array<TimedReference,4> h{};
  for(size_t i=0;i<4;++i){h[i].sequence=i+1;h[i].unix_time=100.+i*.005;
    h[i].monotonic_time=10.+i*.005;h[i].velocity.fill(.02*i);}
  auto cur=h.back();cur.sequence++;cur.unix_time+=.005;cur.monotonic_time+=.005;cur.velocity.fill(.08);
  std::array<double,6> t;t.fill(100.012);
  auto a=align_reference_at_motor_time(h,4,0,1,cur,t,true);
  assert(a.ready && std::abs(a.velocity[3]-.04)<1e-12);
  assert(f.advance(a.velocity[3],.04,0.,a.age[3],a.ready,.005,c)==0.);
  // Use the new successful point at exact boundaries; never current/unwritten.
  t.fill(h[3].unix_time);a=align_reference_at_motor_time(h,4,0,1,cur,t,true);
  assert(a.ready && a.velocity[3]==.06);
  t.fill(cur.unix_time);assert(!align_reference_at_motor_time(h,4,0,1,cur,t,true).ready);
  double previous=0.;
  for(int i=0;i<50;++i){double x=f.advance(0.,.7,0.,.006,true,.005,c);
    assert(x<=0. && x>=-.08 && std::abs(x-previous)<=.05+1e-12);previous=x;}
  assert(f.torque()==-.08);
  for(int kind=0;kind<5;++kind){
    f.advance(.2,0.,0.,.005,true,.005,c);
    assert(f.advance(.2,0.,kind==0?.031:0.,kind==1?.012001:kind==2?-.001:.005,
      kind!=3,kind==4?.021:.005,c)==0.);
    assert(!f.active() && f.filtered_error()==0.);
  }
  f.advance(.2,0.,0.,.005,true,.005,c);f.reset();assert(f.torque()==0. && !f.active());
  bool threw=false;try{f.advance(0.,std::numeric_limits<double>::quiet_NaN(),0.,0.,true,.005,c);}
    catch(...){threw=true;}assert(threw && f.torque()==0.);
  auto bad=c;bad.gain=4.01;threw=false;try{JointVelocityFeedback::validate(bad);}catch(...){threw=true;}assert(threw);
  bad=c;bad.limit=.301;threw=false;try{JointVelocityFeedback::validate(bad);}catch(...){threw=true;}assert(threw);
  bad=c;bad.rate=40.01;threw=false;try{JointVelocityFeedback::validate(bad);}catch(...){threw=true;}assert(threw);
  // Larger bounded shoulder diagnostic: both signs saturate, reversal remains
  // rate-limited, and stale feedback immediately clears stored filter/output.
  JointVelocityFeedback shoulder;
  JointVelocityFeedback::Configuration larger{4.,.3,40.,.003,.012};
  previous=0.;
  for(int sign : {-1,1}) for(int i=0;i<50;++i) {
    const double x=shoulder.advance(0.,sign*.5,0.,.006,true,.005,larger);
    assert(std::abs(x)<=.3 && std::abs(x-previous)<=.2+1e-12);
    previous=x;
  }
  assert(shoulder.torque()==-.3);
  assert(shoulder.advance(0.,-.5,0.,.012001,true,.005,larger)==0.);
  assert(!shoulder.active() && shoulder.filtered_error()==0.);
  // Epoch changes and missing successful writes cannot produce a correction.
  t.fill(100.012);assert(!align_reference_at_motor_time(h,4,0,cur.sequence,cur,t,true).ready);
  h[3].sequence+=2;assert(!align_reference_at_motor_time(h,4,0,1,cur,t,true).ready);
}
''')
    exe = tmp_path / 'check'
    include = Path(__file__).resolve().parents[1] / 'include'
    subprocess.run(['g++', '-std=c++17', '-Wall', '-Wextra', '-Werror', '-UNDEBUG',
                    '-I'+str(include), str(source), '-o', str(exe)], check=True)
    subprocess.run([str(exe)], check=True)
