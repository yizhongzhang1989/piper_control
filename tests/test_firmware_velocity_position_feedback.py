"""The optional velocity term shares P's cap and resets on timing gaps."""
import subprocess
from pathlib import Path


def test_bounded_aligned_velocity_position_feedback(tmp_path):
    source = tmp_path / "velocity.cpp"
    source.write_text(r'''
#include "piper_control/firmware_position_compensation.hpp"
#include <cassert>
#include <limits>
using namespace piper_control;
int main() {
  FirmwarePositionFeedback base, pd;
  for (int i=0;i<30;++i) {
    const double a=base.update_at_source_time(.001,true,.005,.4,.02,.002,true);
    const double b=pd.update_at_source_time(.001,true,.005,.4,.02,.002,true,.2,0.);
    assert(a==b); // Default must be bit-identical.
  }
  pd.reset();
  assert(pd.update_at_source_time(.001,true,.005,.4,.02,.002,true,-.2,.003)==0.);
  const double actual=pd.update_at_source_time(.001,true,.005,.4,.02,.002,true,-.2,.003);
  assert(std::abs(actual-(-.0002)*(1.-std::exp(-.25)))<1e-15);
  for (int i=0;i<100;++i) assert(std::abs(pd.update_at_source_time(1.,true,.005,.4,.02,.002,true,100.,.01))<=.002);
  assert(pd.update_at_source_time(.1,false,.005,.4,.02,.002,true,.2,.003)==0. && !pd.valid);
  assert(pd.update_at_source_time(.1,true,.005,.4,.02,.002,true,.2,.003)==0.);
  assert(pd.update_at_source_time(.1,true,.03,.4,.02,.002,true,.2,.003)==0.);
  pd.reset();assert(!pd.valid && pd.request==0.);
  for (double gain : {-.0001,.01001,std::numeric_limits<double>::quiet_NaN()}) {
    bool rejected=false;
    try { pd.update(0.,.005,.4,.02,.002,true,.2,gain); }
    catch (const std::invalid_argument&) { rejected=true; }
    assert(rejected);
  }
  for (bool aligned : {false,true}) {
    bool rejected=false;
    try { pd.update(0.,.005,aligned ? 0. : .4,.02,.002,aligned,.2,.003); }
    catch (const std::invalid_argument&) { rejected=true; }
    assert(rejected); // No stale/unaligned derivative or hidden D-only mode.
  }
}
''')
    include = Path(__file__).resolve().parents[1] / "include"
    exe = tmp_path / "velocity"
    subprocess.run(["g++", "-std=c++17", "-Wall", "-Wextra", "-Werror", "-UNDEBUG",
                    "-I" + str(include), str(source), "-o", str(exe)], check=True)
    subprocess.run([str(exe)], check=True)
