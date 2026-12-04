"""Feedback attenuation of reference friction, with no hardware IO."""
from dataclasses import replace
from pathlib import Path

import pytest

from piper_control.backends.reference_friction import attenuate_reference_friction
from piper_control.backends.simulation import SimulationBackend
from piper_control.backends.tracking import TrackingBackend
from test_tracking import MOTOR, Q, Raw, Receiver, make_feedforward


@pytest.mark.parametrize('bad', [[], [0.]*5, [0.]*7, [True]*6, ['0']*6,
                               [None]*6, [float('nan')]*6, [float('inf')]*6,
                               [-.001]*6, [.000999]*6, [.100001]*6])
def test_invalid_margins_are_rejected_before_backend_start(bad):
    with pytest.raises(ValueError):
        make_feedforward({'friction_velocity_margin': bad})
    with pytest.raises(ValueError):
        SimulationBackend(reference_friction_velocity_margin=bad)


@pytest.mark.parametrize('direction', [-1., 1.])
@pytest.mark.parametrize('measured,ratio', [(-.1, 1.), (.001, 1.), (.002, 1.),
                                         (.0045, .5), (.007, 0.), (.1, 0.)])
def test_only_selected_driving_effort_is_reduced_without_changing_velocity(direction, measured, ratio):
    base = make_feedforward({'velocity_remainder': False})
    shaped = make_feedforward({'velocity_remainder': False,
                              'friction_velocity_margin': [0., 0., .005, 0., 0., 0.]})
    raw = Raw()
    desired = [direction*.002]*6
    sample = replace(Receiver.value, velocity=(direction*measured,)*6)
    original = desired[:]
    a = base.evaluate(MOTOR, desired, raw.read(), sample, raw.kp, raw.kd)
    b = shaped.evaluate(MOTOR, desired, raw.read(), sample, raw.kp, raw.kd)
    assert desired == original and sample.velocity == (direction*measured,)*6
    assert a[2]*direction > 0
    assert b[2] == pytest.approx(a[2]*ratio)
    for j in (0, 1, 3, 4, 5):
        assert b[j] == a[j]
    assert shaped.last['raw_friction_torque'] == a
    assert shaped.last['friction_velocity_gain'][2] == pytest.approx(ratio)
    assert shaped.evaluate(MOTOR, [0.]*6, raw.read(), sample, raw.kp, raw.kd) == [0.]*6


def test_opposing_effort_is_preserved_and_default_is_identical_at_any_speed():
    torque = [1., -1., 1., -1., 0., .4]
    desired = [.002, .002, -.002, -.002, .002, 0.]
    measured = [.1, .1, -.1, -.1, .1, .1]
    default, gains = attenuate_reference_friction(torque, desired, measured, [0.]*6)
    assert default == torque and gains == [1.]*6
    attenuated, gains = attenuate_reference_friction(torque, desired, measured, [.005]*6)
    assert attenuated == [0., -1., 1., 0., 0., .4]
    assert all(0 <= g <= 1 for g in gains)
    assert sum(a*v for a, v in zip(attenuated, measured)) <= sum(a*v for a, v in zip(torque, measured))


@pytest.mark.parametrize('bad_sample', [replace(Receiver.value, age=.030001),
                                      replace(Receiver.value, motor_age=(.001,)*5+(.031,)),
                                      replace(Receiver.value, velocity=(0.,)*5+(float('nan'),))])
def test_stale_or_invalid_velocity_cannot_change_target_integral_or_gains(tmp_path, bad_sample):
    ff = make_feedforward({'friction_velocity_margin': [0., 0., .005, 0., 0., 0.]})
    raw, receiver = Raw(), Receiver()
    b = TrackingBackend(raw, {'position_integral': {'gains': [.2]*6}},
                        receiver=receiver, feedforward=ff, state_path=tmp_path/'coordinates.json')
    try:
        b._freeze_until = 0
        b._moving_kd = [x+.1 for x in raw.kd]
        before = (b.integral.bias, raw.kd[:], b._actuator[:], b._nominal[:])
        receiver.value = bad_sample
        with pytest.raises(RuntimeError, match='[Ff]resh'):
            b.command([q+.01 for q in Q], [.002]*6)
        assert not raw.sent
        assert before == (b.integral.bias, raw.kd, b._actuator, b._nominal)
        with pytest.raises(RuntimeError, match='[Ff]resh'):
            ff.evaluate(MOTOR, [.002]*6, raw.read(), bad_sample, raw.kp, raw.kd)
    finally:
        b.close()


def test_disabled_attenuation_preserves_legacy_freshness_and_force_limits():
    raw = Raw()
    sample = replace(Receiver.value, age=.08)
    legacy = make_feedforward({'velocity_remainder': False})
    assert any(legacy.evaluate(MOTOR, [.002]*6, raw.read(), sample, raw.kp, raw.kd))
    ff = make_feedforward({'friction_velocity_margin': [.005]*6, 'torque_limits': [.001]*6})
    assert max(map(abs, ff.evaluate(MOTOR, [.002]*6, raw.read(), Receiver.value, raw.kp, raw.kd))) <= .001


def test_zero_reference_keeps_legacy_hold_and_velocity_uses_its_own_timestamps(tmp_path):
    ff = make_feedforward({'friction_velocity_margin': [0., 0., .005, 0., 0., 0.]})
    raw, receiver = Raw(), Receiver()
    b = TrackingBackend(raw, {}, receiver=receiver, feedforward=ff, state_path=tmp_path/'coordinates.json')
    try:
        receiver.value = replace(Receiver.value, age=.08, motor_age=(.08,)*6)
        held = b._actuator[:]
        b.command(b._nominal)
        assert b._actuator == held
        assert raw.sent[-1][1] == raw.sent[-1][2] == (0.,)*6
        # A nonselected moving axis does not consume velocity attenuation data.
        ff.evaluate(MOTOR, [.002, 0., 0., 0., 0., 0.], raw.read(), receiver.value, raw.kp, raw.kd)
        desired = [0., 0., .002, 0., 0., 0.]
        with pytest.raises(RuntimeError, match='30 ms'):
            b.command(b._nominal, desired)
        receiver.value = replace(receiver.value, motor_age=(.005,)*6)
        b.command(b._nominal, desired)
        assert raw.sent[-1][1] == tuple(desired)
        # Independently fresh velocity never excuses stale positions.
        receiver.value = replace(receiver.value, age=.101)
        before = len(raw.sent)
        with pytest.raises(RuntimeError, match='[Ff]resh'):
            b.command(b._nominal)
        assert len(raw.sent) == before
    finally:
        b.close()


@pytest.mark.parametrize('direction', [-1., 1.])
def test_simulation_uses_measured_velocity_and_preserves_physical_model(direction):
    config = Path('vendor/Piper_workspace/config/arms/arm_2.yaml')
    original = config.read_bytes()
    margins = [0., 0., .005, 0., 0., 0.]
    sim = SimulationBackend(initial_positions=Q, arm_config=config, friction_scale=0.,
                            reference_friction_scale=.88, reference_friction_velocity_margin=margins)
    ff = make_feedforward({'velocity_remainder': False, 'friction_velocity_margin': margins})
    try:
        sim.enable()
        velocity = [0., 0., direction*.0045, 0., 0., 0.]
        for joint, q, v in zip(sim._arm, Q, velocity):
            sim._p.resetJointState(sim._body, joint, q, targetVelocity=v, physicsClientId=sim._client)
        desired = [0., 0., direction*.002, 0., 0., 0.]
        sim.command(Q, desired)
        sim.step(.005)
        state = {'positions': list(Q), 'extra': {'driver': {'gravity_torque': sim._gravity_efforts.tolist()}}}
        sample = replace(Receiver.value, velocity=tuple(velocity))
        expected = ff.evaluate(MOTOR, desired, state, sample, sim.kp, sim.kd)
        telemetry = sim.read()['simulation']
        assert telemetry['friction_compensation'] == pytest.approx(expected)
        assert telemetry['reference_friction_velocity_gain'][2] == pytest.approx(.5)
        assert telemetry['reference_friction_velocity_margin'] == margins
        assert sim._velocity_epsilon == .02 and config.read_bytes() == original
        sim.command(Q)
        sim.step(.005)
        assert sim.read()['simulation']['friction_compensation'] == [0.]*6
    finally:
        sim.close()
