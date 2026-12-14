"""Compile the actual bounded derivative helper, including timing fault cases."""

from pathlib import Path
import subprocess


def test_bounded_position_feedforward(tmp_path):
    source = tmp_path / "check.cpp"
    source.write_text(r'''
#include "piper_control/position_feedforward.hpp"
#include "piper_control/position_integral.hpp"
#include "piper_control/velocity_lead.hpp"
#include <cassert>
#include <cmath>
#include <limits>
int main() {
  using piper_control::position_feedforward;
  auto equal = [](double a, double b) { assert(std::abs(a-b) < 1e-10); };
  equal(position_feedforward(1., 1.0005, .005, .1, 1.), .1);
  equal(position_feedforward(1., .9995, .005, .1, .5), -.05);
  equal(position_feedforward(0., 10., .005, .1, 1.), .1);
  equal(position_feedforward(1., 1., .005, .1, 1.), 0.);
  equal(position_feedforward(1., 1.0005, .005, .1, 0.), 0.);
  for (double dt : {0., -1., .00001, .021, 1., std::numeric_limits<double>::quiet_NaN()})
    equal(position_feedforward(1., 1.0005, dt, .1, 1.), 0.);
  equal(position_feedforward(0., 1., .005, 0., 1.), 0.);
  equal(position_feedforward(0., 1., .005, .1, 1.01), 0.);
  using piper_control::position_integral;
  equal(position_integral(.1, .0005, .005, 80., 1., .5), .1);
  equal(position_integral(0., .02, .005, 80., 1., .5), .0025);
  equal(position_integral(.999, .02, .005, 80., 1., .5), 1.);
  assert(position_integral(1., -.002, .005, 80., 1., .5) < 1.);
  equal(position_integral(.5, .1, .005, 80., 1., .5), .4975);
  equal(position_integral(.5, .02, .1, 80., 1., .5), .5);
  equal(position_integral(.5, .02, .005, 0., 1., .5), 0.);
  double value = 0.;
  for (int i=0; i<10000; ++i) value = position_integral(value, .02, .005, 80., 1., .5);
  equal(value, 1.);
  // The same bounded law can drive a position correction with a distinct
  // encoder deadband; quantify convergence under a persistent inner-servo bias.
  value = 0.;
  for (int i=0; i<1000; ++i) {
    const double previous = value;
    value = position_integral(value, .0015-value, .005, 4., .003, .003, .00035);
    assert(std::abs(value-previous) <= .003*.005+1e-12);
  }
  assert(std::abs(value-.00115)<1e-8);
  equal(position_integral(value, .0003, .005, 4., .003, .003, .00035), value);
  for (int i=0; i<1000; ++i) value = position_integral(value, .02, .005, 4., .003, .003, .00035);
  equal(value, .003);
  equal(position_integral(value, -.02, .1, 4., .003, .003, .00035), value);
  try {
    position_integral(0., std::numeric_limits<double>::quiet_NaN(), .005, 80., 1., .5);
    assert(false);
  } catch (const std::invalid_argument &) {}
  using piper_control::velocity_lead;
  // Finite bounded startup, saturation, reversal and zero-reference decay.
  equal(velocity_lead(0., .4, 350., .01, 2., 10., .005), .05);
  equal(velocity_lead(1.99, 2., 350., .02, 2., 10., .005), 2.);
  equal(velocity_lead(.2, -.4, 350., .01, 2., 10., .005), .15);
  equal(velocity_lead(.2, 0., 350., .01, 2., 10., .005), .15);
  equal(velocity_lead(.2, .4, 350., 0., 2., 10., .005), 0.);
  equal(velocity_lead(.2, .4, 350., .01, 2., 10., .03), 0.);
  try {
    velocity_lead(0., std::numeric_limits<double>::quiet_NaN(), 350., .01, 2., 10., .005);
    assert(false);
  } catch (const std::invalid_argument &) {}
}
''')
    executable = tmp_path / "check"
    subprocess.run([
        "c++", "-std=c++17", "-Wall", "-Wextra", "-Werror",
        "-I", str(Path(__file__).resolve().parents[1] / "include"),
        str(source), "-o", str(executable),
    ], check=True)
    subprocess.run([str(executable)], check=True)
