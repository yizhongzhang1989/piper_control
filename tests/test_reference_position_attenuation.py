"""Position-aware friction tests with pure computation or injected feedback."""
from dataclasses import replace
from pathlib import Path

import pytest

from piper_control.backends.reference_friction import attenuate_reference_friction_position
from piper_control.backends.simulation import SimulationBackend
from piper_control.backends.tracking import TrackingBackend
from test_tracking import MOTOR, Q, Raw, Receiver, make_feedforward


@pytest.mark.parametrize('bad', [[], [0.]*5, [0.]*7, [True]*6, ['0']*6,
                               [None]*6, [float('nan')]*6, [float('inf')]*6,
                               [-.001]*6, [.000099]*6, [.005001]*6])
def test_invalid_position_margins_rejected_before_backend_start(bad):
    with pytest.raises(ValueError):
        make_feedforward({'friction_position_margin': bad})
    with pytest.raises(ValueError):
        SimulationBackend(reference_friction_position_margin=bad)


@pytest.mark.parametrize('direction', [-1., 1.])
@pytest.mark.parametrize('lead,ratio', [(-.01, 1.), (0., 1.), (.00025, .5),
                                      (.0005, 0.), (.01, 0.)])
def test_output_lead_removes_only_selected_driving_effort_even_at_zero_velocity(direction, lead, ratio):
    raw = Raw()
    desired = [direction*.002]*6
    reference = list(Q)
    reference[2] -= direction*lead
    base = make_feedforward({'velocity_remainder': False})
    shaped = make_feedforward({'velocity_remainder': False,
                              'friction_position_margin': [0., 0., .0005, 0., 0., 0.]})
    sample = Receiver.value
    a = base.evaluate(MOTOR, desired, raw.read(), sample, raw.kp, raw.kd, reference=reference)
    b = shaped.evaluate(MOTOR, desired, raw.read(), sample, raw.kp, raw.kd, reference=reference)
    assert a[2]*direction > 0
    assert b[2] == pytest.approx(a[2]*ratio)
    assert shaped.last['friction_position_gain'][2] == pytest.approx(ratio)
    assert shaped.last['raw_friction_torque'] == a
    assert all(b[j] == a[j] for j in (0, 1, 3, 4, 5))
    assert sample.velocity == (0.,)*6 and sample.joints == Q
    assert desired == [direction*.002]*6


def test_opposing_effort_default_and_reference_direction_reversal():
    torque = [1., -1., 1., -1., 0., .4]
    desired = [.002, .002, -.002, -.002, .002, 0.]
    actual = [.01, .01, -.01, -.01, .01, .01]
    assert attenuate_reference_friction_position(torque, desired, None, actual, [0.]*6) == (torque, [1.]*6)
    effort, gains = attenuate_reference_friction_position(torque, desired, [0.]*6, actual, [.0005]*6)
    assert effort == [0., -1., 1., 0., 0., .4]
    assert gains == [0., 1., 1., 0., 1., 1.]
    # A new reference behind the actual position can request the opposite
    # direction; this stateless gate does not retain a stale sign or offset.
    back, _ = attenuate_reference_friction_position([-1.]*6, [-.002]*6, [0.]*6,
                                                   [.01]*6, [.0005]*6)
    assert back == [-1.]*6


def test_velocity_and_position_gates_compose_without_changing_wire_velocity_or_limits():
    raw = Raw()
    sample = replace(Receiver.value, velocity=(.0045,)*6)
    desired = [.002]*6
    reference = [q-.00025 for q in Q]
    base = make_feedforward({'velocity_remainder': False})
    gated = make_feedforward({'velocity_remainder': False, 'friction_velocity_margin': [.005]*6,
                             'friction_position_margin': [.0005]*6})
    a = base.evaluate(MOTOR, desired, raw.read(), sample, raw.kp, raw.kd, reference=reference)
    b = gated.evaluate(MOTOR, desired, raw.read(), sample, raw.kp, raw.kd, reference=reference)
    for original, reduced in zip(a, b):
        assert reduced == pytest.approx(original*.25 if original > 0 else original)
    gated.limits = (.001,)*6
    assert max(map(abs, gated.evaluate(MOTOR, desired, raw.read(), sample, raw.kp, raw.kd,
                                      reference=reference))) <= .001


def test_missing_reference_and_stale_output_fail_before_integral_gain_or_target_mutation(tmp_path):
    raw, receiver = Raw(), Receiver()
    ff = make_feedforward({'friction_position_margin': [0., 0., .0005, 0., 0., 0.]})
    b = TrackingBackend(raw, {'position_integral': {'gains': [.2]*6}},
                        receiver=receiver, feedforward=ff, state_path=tmp_path/'coordinates.json')
    try:
        b._freeze_until = 0
        b._moving_kd = [x+.1 for x in raw.kd]
        before = (b.integral.bias, raw.kd[:], b._actuator[:], b._nominal[:])
        desired = [0., 0., -.002, 0., 0., 0.]
        with pytest.raises(ValueError, match='Nominal output reference'):
            ff.evaluate(MOTOR, desired, raw.read(), receiver.value, raw.kp, raw.kd)
        receiver.value = replace(receiver.value, age=.030001, motor_age=(.001,)*6)
        with pytest.raises(RuntimeError, match='output position.*30 ms'):
            b.command([q-.01 for q in Q], desired)
        assert not raw.sent
        assert before == (b.integral.bias, raw.kd, b._actuator, b._nominal)
        # An independently fresh motor packet does not excuse old output data.
        with pytest.raises(RuntimeError, match='output position.*30 ms'):
            ff.evaluate(MOTOR, desired, raw.read(), receiver.value, raw.kp, raw.kd, reference=Q)
        # Zero reference and a nonselected axis preserve the legacy hold path.
        receiver.value = replace(receiver.value, age=.08)
        b.command(b._nominal)
        assert raw.sent[-1][1] == raw.sent[-1][2] == (0.,)*6
        ff.evaluate(MOTOR, [.002, 0., 0., 0., 0., 0.], raw.read(), receiver.value, raw.kp, raw.kd)
        receiver.value = replace(receiver.value, age=.03)
        b.command(b._nominal, desired)
        assert raw.sent[-1][1] == tuple(desired)
    finally:
        b.close()


@pytest.mark.parametrize('direction', [-1., 1.])
def test_simulation_uses_nominal_output_reference_and_same_gate_with_unchanged_plant(direction):
    config = Path('vendor/Piper_workspace/config/arms/arm_2.yaml')
    original = config.read_bytes()
    margins = [0., 0., .0005, 0., 0., 0.]
    sim = SimulationBackend(initial_positions=Q, arm_config=config, friction_scale=0.,
                            reference_friction_scale=.88, reference_friction_position_margin=margins)
    ff = make_feedforward({'velocity_remainder': False, 'friction_position_margin': margins})
    try:
        sim.enable()
        nominal = list(Q)
        nominal[2] -= direction*.00025
        desired = [0., 0., direction*.002, 0., 0., 0.]
        sim.command(nominal, desired)
        sim.step(.005)
        state = {'positions': list(Q), 'extra': {'driver': {'gravity_torque': sim._gravity_efforts.tolist()}}}
        expected = ff.evaluate(MOTOR, desired, state, Receiver.value, sim.kp, sim.kd, reference=nominal)
        telemetry = sim.read()['simulation']
        assert telemetry['friction_compensation'] == pytest.approx(expected)
        assert telemetry['reference_friction_position_gain'][2] == pytest.approx(.5)
        assert telemetry['reference_friction_position_margin'] == margins
        assert config.read_bytes() == original
        sim.command(nominal)
        sim.step(.005)
        assert sim.read()['simulation']['friction_compensation'] == [0.]*6
    finally:
        sim.close()
