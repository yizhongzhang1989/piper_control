"""Numerically validate the actual C++ force law against Python URDF kinematics."""
import os
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

import numpy as np
import pytest


@pytest.mark.skipif(os.environ.get("PIPER_TEST_NATIVE_HELPER") != "1",
                    reason="Requires the built native package underlay")
def test_cartesian_feedback_model_gradient_bounds_and_reset(tmp_path, monkeypatch):
    from ament_index_python.packages import get_package_prefix
    from piper_control.model import RobotModel

    nominal = RobotModel()
    root = ET.fromstring(nominal.description)
    root.find("joint[@name='joint2']/origin").set("xyz", ".004 .002 .123")
    root.find("joint[@name='joint3']/origin").set("rpy", ".003 -.002 1.57079632679")
    corrected_path = tmp_path / "gripper.urdf"
    corrected_path.write_bytes(ET.tostring(root))
    monkeypatch.setattr("piper_control.model.ASSET_DIR", tmp_path)
    corrected = RobotModel(tcp_offset=[.01, -.02, .15])
    corrected._native = None  # Independent URDF/SciPy reference, not the native FK under test.
    rng = np.random.default_rng(42)
    vectors = []
    for q in rng.uniform(nominal.lower, nominal.upper, (32, 6)):
        vectors.append(np.r_[q, corrected.forward(q)[:3, 3]])
    reference = tmp_path / "reference.txt"
    np.savetxt(reference, vectors, fmt="%.17g")
    source = tmp_path / "check.cpp"
    source.write_text(r'''
#include "piper_control/cartesian_position_feedback.hpp"
#include <cassert>
#include <fstream>
#include <limits>
using namespace piper_x_driver;
using Feedback = piper_control::CartesianPositionFeedback;
double norm(const Vec3 & p) { return std::sqrt(p[0]*p[0]+p[1]*p[1]+p[2]*p[2]); }
int main(int argc, char ** argv) {
  assert(argc==4);
  const auto nominal = load_arm_chain_model(argv[1]);
  const auto corrected = load_arm_chain_model(argv[2]);
  const Vec3 tool{{.01, -.02, .15}};
  std::ifstream input(argv[3]);
  for (int n=0; n<32; ++n) {
    Vec6 q{}; Vec3 expected{};
    for (double & v : q) input >> v;
    for (double & v : expected) input >> v;
    assert(input.good());
    const auto custom = fast_fk_with_model(corrected,q,tool);
    const auto original = fast_fk(q,tool);
    const auto explicit_nominal = fast_fk_with_model(nominal,q,tool);
    for (size_t k=0;k<3;++k) {
      assert(std::abs(custom.centers[6][k]-expected[k])<1e-10);
      assert(std::abs(original.centers[6][k]-explicit_nominal.centers[6][k])<1e-12);
    }
  }
  Feedback::Configuration config;
  config.stiffness=1000.; config.deadband=0.; config.force_limit=5.;
  config.tool_offset=tool; config.torque_limit.fill(1.); config.torque_rate.fill(20.);
  Vec6 q{{.1,1.2,-1.,1.2,.1,-.1}}, target=q;
  target[1]+=.001; target[2]-=.001; target[3]+=.0005;
  Feedback feedback(corrected,config);
  for (int n=0;n<300;++n) feedback.advance(q,target,.005);
  assert(feedback.active());
  auto energy=[&](const Vec6 & actual) {
    const auto a=fast_fk_with_model(corrected,actual,tool).centers[6];
    const auto b=fast_fk_with_model(corrected,target,tool).centers[6];
    double e=0.; for(size_t k=0;k<3;++k) e+=(a[k]-b[k])*(a[k]-b[k]);
    return .5*config.stiffness*e;
  };
  for (size_t j=0;j<6;++j) {
    auto plus=q,minus=q; plus[j]+=1e-7;minus[j]-=1e-7;
    const double gradient=(energy(plus)-energy(minus))/2e-7;
    assert(std::abs(feedback.torque()[j]+gradient)<1e-6);
  }
  // The explicitly higher spring gain preserves independent gradient scaling,
  // the existing force cap, and per-axis rate/amplitude bounds.
  auto high_config=config;high_config.stiffness=3000.;high_config.force_limit=2.;
  Feedback high(corrected,high_config);
  for(int n=0;n<300;++n)high.advance(q,target,.005);
  for(size_t j=0;j<6;++j)assert(std::abs(high.torque()[j]-3.*feedback.torque()[j])<1e-8);
  auto fast_config=high_config;fast_config.filter_time=.01;
  Feedback fast_filter(corrected,fast_config), slow_filter(corrected,high_config);
  double fast_magnitude=0., slow_magnitude=0.;
  for(int n=0;n<10;++n){fast_filter.advance(q,target,.005);slow_filter.advance(q,target,.005);}
  for(size_t j=0;j<6;++j){fast_magnitude+=std::abs(fast_filter.torque()[j]);slow_magnitude+=std::abs(slow_filter.torque()[j]);}
  assert(fast_magnitude>slow_magnitude);
  for(int n=0;n<300;++n){fast_filter.advance(q,target,.005);slow_filter.advance(q,target,.005);}
  for(size_t j=0;j<6;++j)assert(std::abs(fast_filter.torque()[j]-slow_filter.torque()[j])<1e-10);
  fast_filter.reset();for(double value:fast_filter.torque())assert(value==0.);
  Vec6 prior=high.torque(), distant=q;distant[2]+=.01;
  for(int n=0;n<500;++n) {
    const auto value=high.advance(q,n%100<50?distant:q,.005);
    for(size_t j=0;j<6;++j){assert(std::abs(value[j])<=high_config.torque_limit[j]);
      assert(std::abs(value[j]-prior[j])<=high_config.torque_rate[j]*.005+1e-12);}
    prior=value;
  }
  high.reset();for(double value:high.torque())assert(value==0.);
  // Optional fixed-reference retirement is independent of measured velocity.
  // It preserves the moving law exactly and ramps only its own correction.
  auto retiring_config=high_config;retiring_config.reference_hold_delay=.05;
  Feedback retiring(corrected,retiring_config), legacy(corrected,high_config);
  Vec6 reference_velocity{};reference_velocity[1]=.01;
  for(int n=0;n<30;++n) {
    auto reference=target;reference[1]+=.00001*n;
    retiring.advance(q,reference,.005,Vec6{},reference_velocity);
    legacy.advance(q,reference,.005,Vec6{},reference_velocity);
    assert(retiring.torque()==legacy.torque());assert(!retiring.reference_holding());
  }
  Vec6 velocity_pulse{};velocity_pulse[3]=.4;
  for(int n=0;n<9;++n) {
    retiring.advance(q,target,.005,velocity_pulse);
    assert(!retiring.reference_holding());
  }
  auto preceding=retiring.torque();
  for(int n=0;n<60;++n) {
    auto output=retiring.advance(q,target,.005,velocity_pulse);
    for(size_t j=0;j<6;++j) {
      assert(std::abs(output[j]-preceding[j])<=retiring_config.torque_rate[j]*.005+1e-12);
      if(retiring.reference_holding()) assert(std::abs(output[j])<=std::abs(preceding[j])+1e-12);
    }
    preceding=output;
  }
  assert(retiring.reference_holding());assert(!retiring.active());
  for(double v:retiring.torque())assert(v==0.);
  // Resume and a changing zero-velocity reference both reset the fixed window.
  retiring.advance(q,target,.005,Vec6{},reference_velocity);
  assert(!retiring.reference_holding() && retiring.reference_quiet_elapsed()==0.);
  for(int n=0;n<30;++n) {
    auto reference=target;reference[1]+=.00001*n;
    retiring.advance(q,reference,.005);
    assert(!retiring.reference_holding());
  }
  retiring.reset();assert(!retiring.reference_holding());
  assert(retiring.reference_quiet_elapsed()==0.);
  for(double invalid_delay:{-.1,.049,1.001,std::numeric_limits<double>::quiet_NaN()}) {
    auto bad_config=config;bad_config.reference_hold_delay=invalid_delay;
    try { Feedback bad(corrected,bad_config);assert(false); } catch(const std::invalid_argument &) {}
  }
  auto capped=config;capped.force_limit=.01;
  Feedback force_capped(corrected,capped);
  for(int n=0;n<300;++n)force_capped.advance(q,target,.005);
  const double force_scale=std::min(1.,capped.force_limit/(config.stiffness*norm(feedback.error())));
  assert(force_scale<1.);
  for(size_t j=0;j<6;++j)
    assert(std::abs(force_capped.torque()[j]-force_scale*feedback.torque()[j])<1e-8);
  // With zero position error, measured TCP motion must dissipate energy.
  // Matching analytic reference velocity removes this added damping drag.
  auto damped_config=config;damped_config.damping=10.;
  Feedback damped(corrected,damped_config);
  Vec6 velocity{{.03,-.02,.04,-.01,.02,0.}}, zero{};
  for(int n=0;n<300;++n)damped.advance(q,q,.005,velocity,zero);
  double power=0.;for(size_t j=0;j<6;++j)power+=damped.torque()[j]*velocity[j];
  assert(power < -1e-6);
  // Independently differentiate FK to verify both Jacobian mappings.
  std::array<Vec3,6> columns{};Vec3 linear{};
  for(size_t j=0;j<6;++j) {
    auto plus=q,minus=q;plus[j]+=1e-7;minus[j]-=1e-7;
    const auto a=fast_fk_with_model(corrected,plus,tool).centers[6];
    const auto b=fast_fk_with_model(corrected,minus,tool).centers[6];
    for(size_t k=0;k<3;++k){columns[j][k]=(a[k]-b[k])/2e-7;linear[k]+=columns[j][k]*velocity[j];}
  }
  for(size_t j=0;j<6;++j) {
    double expected=0.;for(size_t k=0;k<3;++k)expected-=10.*columns[j][k]*linear[k];
    assert(std::abs(damped.torque()[j]-expected)<1e-6);
  }
  damped.reset();damped.advance(q,q,.005,velocity,velocity);
  for(double v:damped.torque())assert(std::abs(v)<1e-12);
  // Error-derived damping follows a known slow circular FK motion despite
  // contradictory motor-velocity samples. Check against an independent FK
  // derivative, and ensure startup/reset cannot create a derivative kick.
  auto observer_config=damped_config;observer_config.damping_from_error=true;
  observer_config.stiffness=1.;
  Feedback observer(corrected,observer_config), observer_no_velocity(corrected,observer_config);
  Vec6 moving=q;
  for(int n=0;n<400;++n) {
    moving=q;moving[0]+=.0004*.005*n;
    observer.advance(q,moving,.005,velocity,zero);
    observer_no_velocity.advance(q,moving,.005);
    for(size_t j=0;j<6;++j)
      assert(std::abs(observer.torque()[j]-observer_no_velocity.torque()[j])<1e-12);
  }
  auto later=moving,earlier=moving;later[0]+=.0004*.0001;earlier[0]-=.0004*.0001;
  const auto p_later=fast_fk_with_model(corrected,later,tool).centers[6];
  const auto p_earlier=fast_fk_with_model(corrected,earlier,tool).centers[6];
  for(size_t k=0;k<3;++k)
    assert(std::abs(observer.damping_velocity_error()[k]-(p_later[k]-p_earlier[k])/.0002)<5e-8);
  for(int n=0;n<300;++n)observer.advance(q,moving,.005,velocity,zero);
  assert(norm(observer.damping_velocity_error())<1e-10);
  observer.reset();observer.advance(q,moving,.005,velocity,zero);
  assert(norm(observer.damping_velocity_error())==0.);
  auto p_only_config=observer_config;p_only_config.damping=0.;Feedback p_only(corrected,p_only_config);
  p_only.advance(q,moving,.005);
  for(size_t j=0;j<6;++j)assert(std::abs(observer.torque()[j]-p_only.torque()[j])<1e-12);
  observer.advance(q,moving,.03);assert(!observer.active());
  assert(norm(observer.damping_velocity_error())==0.);
  observer.advance(q,target,.005);assert(norm(observer.damping_velocity_error())==0.);
  // Default off, reset, invalid timing and out-of-envelope references cannot
  // retain a previous corrective torque.
  feedback.reset(); assert(!feedback.active());
  for(double v:feedback.torque()) assert(v==0.);
  for(int n=0;n<50;++n) feedback.advance(q,q,.005);
  for(double v:feedback.torque()) assert(v==0.);
  feedback.advance(q,target,.005); feedback.advance(q,target,.03);
  for(double v:feedback.torque()) assert(v==0.);
  auto far=target;far[0]+=.05;
  assert(feedback.within_envelope(q,target));
  assert(!feedback.within_envelope(q,far));
  feedback.advance(q,target,.005);feedback.advance(q,far,.005);
  assert(!feedback.active());for(double v:feedback.torque())assert(v==0.);
  auto local=config;local.error_limit=.002;Feedback local_only(corrected,local);
  auto outside=q;outside[2]+=.02;local_only.advance(q,outside,.005);
  assert(!local_only.active());for(double v:local_only.torque())assert(v==0.);
  auto disabled=config;disabled.stiffness=0.;Feedback off(corrected,disabled);
  off.advance(q,target,.005);for(double v:off.torque())assert(v==0.);
  // Explicit radial deadband, force/axis saturation, slew bounds and reversal.
  auto limited=config;limited.force_limit=.01;limited.torque_limit.fill(.001);
  limited.torque_rate.fill(.01);limited.deadband=.00001;
  Feedback bounded(corrected,limited);Vec6 previous{};
  for(int n=0;n<200;++n) {
    auto t=target;if(n>=100)for(size_t j=0;j<6;++j)t[j]=2*q[j]-target[j];
    const auto values=bounded.advance(q,t,.005);
    for(size_t j=0;j<6;++j) {
      assert(std::abs(values[j])<=.001+1e-12);
      assert(std::abs(values[j]-previous[j])<=.00005+1e-12);
    }
    previous=values;
  }
  assert(bounded.torque()[1]*feedback.advance(q,target,.005)[1]<=0.);
  auto dead=config;dead.deadband=.001;Feedback deadband(corrected,dead);
  auto near=q;near[0]+=.00001;deadband.advance(q,near,.005);
  for(double v:deadband.torque())assert(v==0.);
  const double nan=std::numeric_limits<double>::quiet_NaN();
  for(double gain:{-1.,3001.,nan}) {
    auto invalid=config;invalid.stiffness=gain;
    try { Feedback bad(corrected,invalid);assert(false); } catch(const std::invalid_argument &) {}
  }
  for(double damping:{-1.,51.,nan}) {
    auto invalid=config;invalid.damping=damping;
    try { Feedback bad(corrected,invalid);assert(false); } catch(const std::invalid_argument &) {}
  }
  for(double filter:{0.,.101,nan}) {
    auto invalid=config;invalid.velocity_filter_time=filter;
    try { Feedback bad(corrected,invalid);assert(false); } catch(const std::invalid_argument &) {}
  }
  for(double bound:{-1.,1.1,nan}) {
    auto invalid=config;invalid.torque_limit[0]=bound;
    try { Feedback bad(corrected,invalid);assert(false); } catch(const std::invalid_argument &) {}
  }
  auto invalid_model=corrected;invalid_model.joint_rot[0][0][0]+=1.;
  try { Feedback bad(invalid_model,config);assert(false); } catch(const std::invalid_argument &) {}
  auto invalid_q=q;invalid_q[0]=nan;
  try { feedback.advance(invalid_q,target,.005);assert(false); } catch(const std::invalid_argument &) {}
}
''')
    cmake = tmp_path / "CMakeLists.txt"
    cmake.write_text('''cmake_minimum_required(VERSION 3.16)
project(cartesian_feedback_check)
find_package(ament_cmake REQUIRED)
find_package(piper_x_driver REQUIRED)
add_executable(check check.cpp)
target_compile_features(check PRIVATE cxx_std_17)
target_compile_options(check PRIVATE -Wall -Wextra -Werror -UNDEBUG)
target_include_directories(check PRIVATE "${CONTROL_INCLUDE}")
ament_target_dependencies(check piper_x_driver)
''')
    # Build and run outside the repository against installed public headers.
    include = Path(get_package_prefix("piper_control")) / "include"
    subprocess.run(["cmake", "-S", str(tmp_path), "-B", str(tmp_path / "build"),
                    f"-DCONTROL_INCLUDE={include}"], check=True, capture_output=True)
    subprocess.run(["cmake", "--build", str(tmp_path / "build"), "-j2"],
                   check=True, capture_output=True)
    subprocess.run([str(tmp_path / "build/check"), str(nominal.urdf_path),
                    str(corrected_path), str(reference)], cwd=tmp_path, check=True)
