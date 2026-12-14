"""Control error timing, missing-history unwind and unchanged scalar limits."""
from pathlib import Path
import subprocess


def test_source_time_integral_ignores_sampling_lag_but_corrects_real_load(tmp_path):
    source = tmp_path / 'check.cpp'
    source.write_text(r'''
#include "piper_control/position_integral.hpp"
#include "piper_control/reference_time_alignment.hpp"
#include <cassert>
#include <limits>
using namespace piper_control;
int main() {
  std::array<TimedReference,32> history{};
  double old=0., aligned=0., loaded=0.;size_t count=0,next=0;
  for(unsigned n=0;n<300;++n) {
    TimedReference cur;cur.sequence=n+1;cur.unix_time=100.+.005*n;cur.monotonic_time=10.+.005*n;
    cur.position.fill(.3*.005*n);cur.velocity.fill(.3);
    std::array<double,6> src;src.fill(cur.unix_time-.01);
    const auto at=align_reference_at_motor_time(history,count,next,1,cur,src);
    const double actual=.3*(src[0]-100.);
    old=position_integral(old,cur.position[0]-actual,.005,500,1,1.5);
    aligned=position_integral_at_source_time(aligned,cur.position[0]-actual,at.position[0]-actual,at.ready,.005,500,1,1.5);
    loaded=position_integral_at_source_time(loaded,cur.position[0]-actual+.0015,at.position[0]-actual+.0015,at.ready,.005,500,1,1.5);
    assert(std::abs(aligned)<1e-12);assert(std::abs(loaded)<=1.);
    history[next]=cur;next=(next+1)%32;count=std::min(count+1,size_t(32));
  }
  assert(old>.99 && loaded>.5);
  // Missing/old-epoch history unwinds without a step or stale integration.
  auto x=position_integral_at_source_time(.3,.002,.002,false,.005,500,1,1.5);
  assert(std::abs(x-.2925)<1e-12);
  // A good historical error cannot hide a current target outside the envelope.
  assert(position_integral_at_source_time(.3,.031,0.,true,.005,500,1,1.5)==x);
  assert(position_integral_at_source_time(.3,.002,.002,true,.03,500,1,1.5)==.3);
  bool threw=false;try{position_integral_at_source_time(0.,0.,std::numeric_limits<double>::quiet_NaN(),false,.005,500,1,1.5);}catch(...){threw=true;}assert(threw);
}
''')
    include = Path(__file__).resolve().parents[1] / 'include'
    exe = tmp_path / 'check'
    subprocess.run(['g++', '-std=c++17', '-Wall', '-Wextra', '-Werror', '-UNDEBUG',
                    '-I'+str(include), str(source), '-o', str(exe)], check=True)
    subprocess.run([str(exe)], check=True)
