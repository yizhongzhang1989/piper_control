"""Source-time feedback removes clock bias without carrying output across gaps."""
from pathlib import Path
import subprocess

def test_feedback_clock_bias_gap_and_epoch(tmp_path):
    source=tmp_path/'check.cpp'
    source.write_text(r'''
#include "piper_control/firmware_position_compensation.hpp"
#include "piper_control/reference_time_alignment.hpp"
#include <cassert>
using namespace piper_control;
int main(){
  std::array<TimedReference,32> history{};
  for(size_t i=0;i<32;++i){auto &r=history[i];r.sequence=i+1;r.unix_time=100.+i*.005;r.monotonic_time=10.+i*.005;for(size_t j=0;j<6;++j){r.position[j]=.3*(r.unix_time-100.);r.velocity[j]=.3;}}
  auto current=history.back();current.sequence++;current.unix_time+=.005;current.monotonic_time+=.005;for(auto &q:current.position)q+=.0015;
  std::array<double,6> times{};times.fill(current.unix_time-.007);
  auto aligned=align_reference_at_motor_time(history,32,0,1,current,times);assert(aligned.ready);
  FirmwarePositionFeedback modern,old;
  for(int i=0;i<100;++i){
    const double measured=.3*(times[0]-100.);
    assert(std::abs(modern.update_at_source_time(aligned.position[0]-measured,true,.005,.4,.02,.002))<1e-14);
    old.update_at_source_time(current.position[0]-measured,true,.005,.4,.02,.002);
  }
  assert(old.request>.00083 && old.request<.00085);
  // A changed epoch, missing source, or stale source must not reuse a correction.
  assert(!align_reference_at_motor_time(history,32,0,current.sequence,current,times).ready);
  assert(old.update_at_source_time(.01,false,.005,.4,.02,.002)==0. && !old.valid);
  assert(old.update_at_source_time(.01,true,.005,.4,.02,.002)==0.);
  assert(old.update_at_source_time(.01,true,.005,.4,.02,.002)>0.);
  times[3]=current.unix_time-.021;assert(!align_reference_at_motor_time(history,32,0,1,current,times).ready);
  old.update_at_source_time(.01,true,.03,.4,.02,.002);assert(old.request==0.);
  old.reset();assert(old.request==0. && !old.valid);
  // Faster filtering is explicit and cannot enlarge the offset/gain envelope.
  bool rejected=false;
  try { old.update(.01,.005,.4,.005,.002); } catch(const std::invalid_argument&) { rejected=true; }
  assert(rejected);
  for(double tau : {.00499,.10001}) {
    rejected=false;
    try { old.update(.01,.005,.4,tau,.002,true); } catch(const std::invalid_argument&) { rejected=true; }
    assert(rejected);
  }
  old.reset();assert(old.update_at_source_time(.01,true,.005,.4,.005,.002,true)==0.);
  assert(std::abs(old.update_at_source_time(.01,true,.005,.4,.005,.002,true)-.002*(1.-std::exp(-1.)))<1e-14);
  for(int i=0;i<100;++i) assert(std::abs(old.update_at_source_time(.1,true,.005,.4,.005,.002,true))<=.002);
  assert(old.update_at_source_time(.01,false,.005,.4,.005,.002,true)==0. && !old.valid);
  assert(old.update_at_source_time(.01,true,.005,.4,.005,.002,true)==0.);
  old.update_at_source_time(.01,true,.03,.4,.005,.002,true);assert(old.request==0.);
}
''')
    include=Path(__file__).resolve().parents[1]/'include';exe=tmp_path/'check'
    subprocess.run(['g++','-std=c++17','-Wall','-Wextra','-Werror','-UNDEBUG','-I'+str(include),str(source),'-o',str(exe)],check=True)
    subprocess.run([str(exe)],check=True)
