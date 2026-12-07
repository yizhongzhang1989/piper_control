"""Command shaping with injected encoder pulses, not a physical plant model."""
from dataclasses import replace
from pathlib import Path

import pytest

from piper_control.backends.friction_rise import FrictionRiseLimiter
from piper_control.backends.simulation import SimulationBackend
from piper_control.backends.tracking import TrackingBackend
from test_tracking import MOTOR, Q, Raw, Receiver, make_feedforward


@pytest.mark.parametrize('bad', [[], [0.]*5, [0.]*7, [True]*6, ['0']*6,
                               [None]*6, [float('nan')]*6, [float('inf')]*6,
                               [-.1]*6, [.009]*6, [4.001]*6])
def test_invalid_rates_rejected_before_backend_start(bad):
    with pytest.raises(ValueError):
        make_feedforward({'friction_rise_rate': bad})
    with pytest.raises(ValueError):
        SimulationBackend(reference_friction_rise_rate=bad)


@pytest.mark.parametrize('direction', [-1., 1.])
def test_encoder_pulse_cuts_immediately_but_zero_velocity_does_not_restore_full_effort(direction):
    raw = Raw()
    settings = {'velocity_remainder': False, 'friction_velocity_margin': [.005]*6,
                'friction_position_margin': [.0005]*6}
    original = make_feedforward(settings)
    shaped = make_feedforward(dict(settings, friction_rise_rate=[0., 0., .1, 0., 0., 0.]))
    desired = [direction*.002]*6
    last = 0.
    for speed in [0.]*100+[direction*.01, 0., 0., direction*.01, 0.]:
        sample = replace(Receiver.value, velocity=(speed,)*6)
        a = original.evaluate(MOTOR, desired, raw.read(), sample, raw.kp, raw.kd, reference=Q)
        b = shaped.evaluate(MOTOR, desired, raw.read(), sample, raw.kp, raw.kd, reference=Q)
        assert b[2]*direction >= 0
        assert abs(b[2]) <= abs(a[2])+1e-14
        assert abs(b[2]) <= abs(last)+.0005+1e-14
        assert b[:2]+b[3:] == a[:2]+a[3:]
        if speed:
            assert b[2] == 0.
        last = b[2]
    assert abs(last) == pytest.approx(.0005)
    # Position attenuation can remove the effort immediately, even at zero speed.
    reference = list(Q)
    reference[2] -= direction*.001
    assert shaped.evaluate(MOTOR, desired, raw.read(), Receiver.value, raw.kp, raw.kd,
                           reference=reference)[2] == 0.
    assert desired == [direction*.002]*6


def test_opposing_effort_rest_reversal_and_configuration_changes_do_not_retain_drive():
    limiter = FrictionRiseLimiter()
    rates = [.1]*6
    assert limiter.evaluate([1., -1., 1., -1., 0., 1.], [.01]*5+[0.], rates, .01) == [
        .001, -1., .001, -1., 0., 0.]
    assert limiter.evaluate([-1.]*6, [-.01]*6, rates, .01) == [-.001]*6
    assert limiter.evaluate([-1.]*6, [0.]*6, rates, .01) == [0.]*6
    assert limiter.evaluate([-1.]*6, [-.01]*6, rates, .01) == [-.001]*6
    # Disabling the optional limit is legacy behavior; re-enabling starts at zero.
    assert limiter.evaluate([-1.]*6, [-.01]*6, [0.]*6, .01) == [-1.]*6
    assert limiter.evaluate([-1.]*6, [-.01]*6, rates, .01) == [-.001]*6
    assert limiter.evaluate([-1.]*6, [-.01]*6, [.2]*6, .01) == [-.002]*6
    limiter.reset()
    assert limiter.evaluate([-1.]*6, [-.01]*6, rates, 2.) == [-.002]*6


@pytest.mark.parametrize('dt', [0., -.1, float('nan'), float('inf'), True])
def test_invalid_timestep_does_not_mutate_history(dt):
    limiter = FrictionRiseLimiter()
    with pytest.raises(ValueError):
        limiter.evaluate([1.]*6, [.01]*6, [.1]*6, dt)
    assert limiter.previous == (0.,)*6


def test_stale_feedback_is_rejected_and_stop_clears_rise_history(tmp_path):
    raw, receiver = Raw(), Receiver()
    ff = make_feedforward({'friction_rise_rate': [.1]*6, 'friction_velocity_margin': [.005]*6})
    b = TrackingBackend(raw, {}, receiver=receiver, feedforward=ff, state_path=tmp_path/'state.json')
    try:
        b._freeze_until = 0.
        for _ in range(10):
            b.command(Q, [.002]*6)
        previous = ff._friction_rise.previous
        assert previous[2] > 0
        receiver.value = replace(receiver.value, age=.031)
        sent = len(raw.sent)
        with pytest.raises(RuntimeError, match='30 ms'):
            b.command(Q, [.002]*6)
        assert ff._friction_rise.previous == previous and len(raw.sent) == sent
        b.set_tracking_active(False)
        assert ff._friction_rise.previous == (0.,)*6
        receiver.value = Receiver.value
        b.command(Q)
        assert raw.sent[-1][1] == raw.sent[-1][2] == (0.,)*6
        b.set_tracking_active(True)
        b.command(Q, [.002]*6)
        assert ff.last['friction_torque'][2] == pytest.approx(.0005)
    finally:
        receiver.value = Receiver.value
        b.close()


def test_simulation_uses_same_scaled_limiter_and_resets_on_stop():
    rates = [0., 0., .1, 0., 0., 0.]
    sim = SimulationBackend(initial_positions=Q, arm_config=Path('vendor/Piper_workspace/config/arms/arm_2.yaml'),
                            friction_scale=0., reference_friction_scale=.88,
                            reference_friction_rise_rate=rates)
    ff = make_feedforward({'velocity_remainder': False, 'friction_rise_rate': rates})
    try:
        sim.enable()
        desired = [0., 0., .002, 0., 0., 0.]
        sim.command(Q, desired)
        sim.step(.005)
        state = {'positions': list(Q), 'extra': {'driver': {'gravity_torque': sim._gravity_efforts.tolist()}}}
        expected = ff.evaluate(MOTOR, desired, state, Receiver.value, sim.kp, sim.kd)
        telemetry = sim.read()['simulation']
        assert telemetry['friction_compensation'] == pytest.approx(expected)
        assert telemetry['reference_friction_rise_rate'] == rates
        sim.set_tracking_active(False)
        assert sim._reference_friction_rise.previous == (0.,)*6
        sim.command(Q)
        sim.step(.005)
        assert sim.read()['simulation']['friction_compensation'] == [0.]*6
    finally:
        sim.close()
