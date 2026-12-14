"""Compile the bounded reference reconstruction without ROS or hardware."""
from pathlib import Path
import subprocess


def test_asynchronous_reference_interpolation_and_rejection(tmp_path):
    source = tmp_path / 'check.cpp'
    source.write_text(r'''
#include "piper_control/reference_time_alignment.hpp"
#include <cassert>
#include <limits>
using namespace piper_control;
int main() {
  std::array<TimedReference,32> history{};
  for (size_t n=0;n<32;++n) {
    auto & r=history[n]; r.sequence=n+1;r.unix_time=100.+.005*n;r.monotonic_time=10.+.005*n;
    for(size_t j=0;j<6;++j){r.position[j]=.1*j+.2*(r.unix_time-100.);r.velocity[j]=.2;}
  }
  auto current=history.back();current.sequence++;current.unix_time+=.005;current.monotonic_time+=.005;
  for(double & x:current.position)x+=.001;
  std::array<double,6> times{};
  for(size_t j=0;j<6;++j)times[j]=current.unix_time-.001-.002*j;
  auto get=[&](){return align_reference_at_motor_time(history,32,0,1,current,times);};
  auto result=get();assert(result.ready);
  for(size_t j=0;j<6;++j){
    const double actual=.1*j+.2*(times[j]-100.);
    assert(std::abs(result.position[j]-actual)<1e-12);
    assert(std::abs(result.velocity[j]-.2)<1e-12);
    assert(current.position[j]-actual>0.);
  }
  // Ring wrap preserves chronological interpolation.
  const auto original=history;
  for(size_t n=0;n<32;++n)history[(n+7)%32]=original[n];
  auto wrapped=align_reference_at_motor_time(history,32,7,1,current,times);
  assert(wrapped.ready);assert(wrapped.position==result.position);history=original;
  const auto old_times=times;
  times[2]=current.unix_time+.0001;assert(!get().ready);
  times=old_times;times[3]=current.unix_time-.02001;assert(!get().ready);
  times=old_times;times[0]=std::numeric_limits<double>::quiet_NaN();assert(!get().ready);times=old_times;
  history.back().sequence--;assert(!get().ready);history=original;
  history.back().monotonic_time-=.002;assert(!get().ready);history=original;
  history.back().position[0]=std::numeric_limits<double>::infinity();assert(!get().ready);history=original;
  assert(!align_reference_at_motor_time(history,0,0,1,current,times).ready);
  // A stop/reclaim cannot reuse references from the previous motion epoch.
  assert(!align_reference_at_motor_time(history,32,0,current.sequence,current,times).ready);
  auto gap=current;gap.unix_time+=.03;gap.monotonic_time+=.03;
  auto gap_times=times;gap_times.fill(gap.unix_time-.001);
  assert(!align_reference_at_motor_time(history,32,0,1,gap,gap_times).ready);
  // No partial result is exposed if any axis cannot be reconstructed.
  times[5]=current.unix_time+.001;auto bad=get();assert(!bad.ready);
  for(double x:bad.position)assert(x==0.);
}
''')
    include = Path(__file__).resolve().parents[1] / 'include'
    exe = tmp_path / 'check'
    subprocess.run(['g++', '-std=c++17', '-Wall', '-Wextra', '-Werror',
                    '-UNDEBUG', '-I'+str(include), str(source), '-o', str(exe)], check=True)
    subprocess.run([str(exe)], check=True)
