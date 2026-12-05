"""Retained-support release on injected feedback; no physical stability claim."""
import copy
import random

import pytest
from robot_application_toolkit.control_lease import control_scope

from piper_control.backends.position_integral import PositionIntegral
from piper_control.settings import RuntimeSettings
from test_declared_holding_damping import witness
from test_hold_reference_controller import ReferenceRaw, acquire, capture, make


def integral(**kwargs):
    return PositionIntegral(gains=[.2]*6, limit=.03, rate=.0005,
                            unwind_gains=[1.]*6, unwind_rate=.1,
                            unwind_lead_time=.1, **kwargs)


@pytest.mark.parametrize('sign', [-1., 1.])
def test_transferred_support_can_be_released_from_zero_residual(sign):
    old = integral()
    new = integral(reference_unwind=True)
    support = [sign*.088]*6
    for value in (old, new):
        value.advance([0.]*6, [0.]*6, .01, [0.]*6,
                      motor_velocity=[sign*.011]*6, retained_support=support)
    assert old.bias == (0.,)*6
    assert new.bias == pytest.approx([-sign*.00011]*6)
    assert new.unwinding == (True,)*6
    assert support == [sign*.088]*6


def test_extra_release_reduces_total_support_without_exceeding_residual_or_rate_bounds():
    rng = random.Random(226)
    for _ in range(500):
        b = rng.uniform(-.03, .03)
        support = rng.uniform(-.2, .2)
        total = b+support
        direction = 1. if total > 0 else -1.
        dt = rng.choice([.001, .005, .01, 5.])
        value = integral(reference_unwind=True, bias=[b]*6)
        value.advance([0.]*6, [0.]*6, dt, [0.]*6,
                      motor_velocity=[direction*.2]*6,
                      retained_support=[support]*6, integrate=False)
        assert abs(value.bias[0]) <= .03
        assert abs(value.bias[0]-b) <= .1*min(dt, .02)+1e-15
        assert -1e-15 <= direction*(value.bias[0]+support) <= abs(total)+1e-15


def test_saturated_counter_bias_does_not_report_additional_release():
    value = integral(reference_unwind=True, bias=[-.03]*6)
    value.advance([0.]*6, [0.]*6, .01, [0.]*6,
                  motor_velocity=[.2]*6, retained_support=[.088]*6, integrate=False)
    assert value.bias == (-.03,)*6
    assert value.unwinding == (False,)*6
    assert value.unwind_updates == (0,)*6 and value.unwind_travel == (0.,)*6


def test_brief_release_remains_observable_after_instantaneous_flag_clears():
    value = integral(reference_unwind=True)
    value.advance([0.]*6, [0.]*6, .005, [0.]*6,
                  motor_velocity=[-.02]*6, retained_support=[-.088]*6)
    assert value.unwind_updates == (1,)*6
    assert value.unwind_travel == pytest.approx([.0001]*6)
    value.advance([0.]*6, [0.]*6, .005, [0.]*6,
                  motor_velocity=[0.]*6, retained_support=[-.088]*6)
    assert value.unwinding == (False,)*6
    assert value.unwind_updates == (1,)*6
    assert value.unwind_travel == pytest.approx([.0001]*6)
    # A reference recenter is not a new integrator observation lifetime.
    transferred = value.recentered([True]*6)
    assert transferred.unwind_updates == value.unwind_updates
    assert transferred.unwind_travel == value.unwind_travel
    value.reset()
    assert value.unwind_updates == (0,)*6 and value.unwind_travel == (0.,)*6


@pytest.mark.parametrize('case', ['stationary', 'returning', 'behind', 'matching', 'frozen', 'fast'])
def test_reference_support_does_not_bypass_original_release_conditions(case):
    value = integral(reference_unwind=True, max_velocity=.02)
    measured, velocity, reference = 0., .01, 0.
    if case == 'stationary': velocity = 0.
    if case == 'returning': velocity = -.01
    if case == 'behind': measured = -.01
    if case == 'matching': reference = velocity
    if case == 'frozen': value.gains = (0.,)*6
    if case == 'fast': reference = .03
    value.advance([0.]*6, [measured]*6, .01, [reference]*6,
                  motor_velocity=[velocity]*6, retained_support=[.088]*6, integrate=False)
    assert value.bias == (0.,)*6 and not any(value.unwinding)


@pytest.mark.parametrize('bad', [0, 1, None, 'true'])
def test_option_requires_explicit_boolean(bad):
    with pytest.raises(ValueError, match='boolean'):
        integral(reference_unwind=bad)


@pytest.mark.parametrize('bad', [[0.]*5, [float('nan')]*6, [.200001]*6])
def test_invalid_support_rejected_before_any_integrator_state_mutation(bad):
    value = integral(reference_unwind=True, motor_lead_limit=.002)
    before = copy.deepcopy(value.__dict__)
    with pytest.raises(ValueError):
        value.advance([0.]*6, [0.]*6, .005, [0.]*6, motor=[0.]*6,
                      motor_velocity=[.1]*6, retained_support=bad)
    assert value.__dict__ == before


def test_disabled_feature_ignores_support_and_zero_support_preserves_original_arithmetic():
    baseline, disabled, no_reference = integral(), integral(), integral(reference_unwind=True)
    for index in range(100):
        q = .004 if index < 50 else -.004
        for value, support in ((baseline, 0.), (disabled, .088), (no_reference, 0.)):
            value.advance([q]*6, [0.]*6, .005, [0.]*6,
                          motor_velocity=[.02]*6, retained_support=[support]*6)
        assert baseline.bias == disabled.bias == no_reference.bias
        assert baseline.unwinding == disabled.unwinding == no_reference.unwinding


@pytest.fixture
def rig(tmp_path, witness):
    raw = ReferenceRaw(); raw.q[1] -= .06
    e = make(tmp_path, raw)
    e.b._freeze_until = 0
    e.b.integral.gains = (0., .2, 0., 0., 0., 0.)
    e.b.integral.unwind_gains = (0., 1., 0., 0., 0., 0.)
    e.b.integral.unwind_lead_time = .1
    e.b.integral.reference_unwind = True
    e.b.integral.settling_unwind = True
    e.token = acquire(e)
    with control_scope(e.token):
        capture(e)
        e.reference = copy.deepcopy(e.b.hold_reference_status())
        goal = list(raw.q); goal[1] += .0002
        e.motion = e.c.movej(goal, duration=1.)
    raw.velocity[1] = .005
    e.now[0] = e.c._start+1.
    try: yield e
    finally: e.c.close()


def test_tracking_uses_retained_support_and_keeps_reference_and_measurements(rig):
    e = rig
    before = e.c.state()['positions']
    e.tick(3)
    assert e.b.integral.bias[1] < 0
    assert e.b.integral.bias[:1]+e.b.integral.bias[2:] == (0.,)*5
    assert e.b.hold_reference_status() == e.reference
    assert e.c.state()['positions'] == before
    assert e.b.read()['extra']['position_integral']['reference_unwind'] is True
    assert e.b.read()['extra']['position_integral']['unwind_updates'][1] > 0
    assert e.b.read()['extra']['position_integral']['unwind_travel_rad'][1] > 0
    assert e.c.motion(e.motion['id'])['status'] == 'running'
    assert e.raw.sent[-1]['q'][1] == pytest.approx(.5002+e.b.integral.bias[1])


@pytest.mark.parametrize('boundary', ['stop', 'release', 'expiry', 'feedback', 'success'])
def test_terminal_boundaries_preserve_last_counter_bias_and_actuator(rig, boundary):
    e = rig; e.tick(3)
    assert e.b.integral.bias[1] < 0
    if boundary == 'success':
        e.tick(100)
        assert e.c.motion(e.motion['id'])['status'] == 'succeeded'
    bias, target = e.b.integral.bias, e.raw.sent[-1]['q']
    with control_scope(e.token):
        if boundary == 'stop': e.c.stop()
        elif boundary == 'release': e.c.release_control()
        elif boundary == 'expiry': e.c.control_lease._deadline = e.now[0]
        elif boundary == 'feedback': e.raw.connected = False
    e.tick(20)
    assert e.b.integral.bias == bias and e.raw.sent[-1]['q'] == target
    assert e.b.hold_reference_status() == e.reference
    assert not any(e.b.read()['extra']['position_integral']['unwinding'])
    assert e.b.read()['extra']['position_integral']['unwind_updates'][1] > 0


def test_runtime_option_is_idle_only_boolean_atomic_and_keeps_hold(tmp_path):
    from piper_control.backends.simulation import SimulationBackend
    from piper_control.controller import RobotController
    from piper_control.model import RobotModel
    model = RobotModel(); b = SimulationBackend(model); c = RobotController(b, model)
    c._settings = RuntimeSettings(c, tmp_path)
    try:
        c.enable(); before = c.state()
        assert c.settings()['values']['integral.reference_unwind'] is False
        changed = c.configure_settings({'integral.reference_unwind': True}, revision=0)
        assert changed['revision'] == 1 and b._integral.reference_unwind is True
        assert c.state()['target_positions'] == before['target_positions']
        assert c.state()['positions'] == before['positions']
        assert c.state()['simulation']['position_integral_reference_unwind'] is True
        with pytest.raises(ValueError): c.configure_settings({'integral.reference_unwind': 1})
        assert c.settings()['values'] == changed['values']
        q = before['positions'][:]; q[0] += .001; c.movej(q, duration=1.)
        with pytest.raises(RuntimeError, match='Stop motion'):
            c.configure_settings({'integral.reference_unwind': False})
    finally: c.close()


def test_stale_motor_sample_cannot_mutate_reference_release(rig, monkeypatch):
    e = rig; e.tick(3)
    bias, target = e.b.integral.bias, e.raw.sent[-1]['q']
    e.raw.age = 1.
    with monkeypatch.context() as patch:
        patch.setattr(e.c._closed, 'wait', lambda delay: e.c._closed.set())
        try: e.c._run()
        finally: e.c._closed.clear()
    assert e.b.integral.bias == bias and e.raw.sent[-1]['q'] == target
    assert e.c.motion(e.motion['id'])['status'] == 'aborted'


def test_restart_preserves_released_target_without_resuming_release(tmp_path, witness):
    raw = ReferenceRaw(); raw.q[1] -= .06
    e = make(tmp_path, raw)
    e.b._freeze_until = 0
    e.b.integral.gains = (.2,)*6
    e.b.integral.unwind_gains = (1.,)*6
    e.b.integral.unwind_lead_time = .1
    e.b.integral.reference_unwind = True
    with control_scope(acquire(e)):
        capture(e)
        goal = raw.q[:]; goal[1] += .002
        e.c.movej(goal, duration=1.)
    raw.velocity[1] = .1
    e.tick(5)
    assert e.b.integral.bias[1] < 0
    with control_scope(e.c.control_lease._token): e.c.stop()
    bias, target, reference = e.b.integral.bias, raw.sent[-1]['q'], e.b.hold_reference_status()
    raw.velocity = [0.]*6
    e.c.close(); raw.initial_target = target[:]; raw.sent.clear()
    restored = make(tmp_path, raw)
    try:
        assert not raw.sent and restored.b.integral.bias == bias
        assert restored.b.hold_reference_status() == reference
        restored.tick(20)
        assert all(row['q'] == target for row in raw.sent)
        assert restored.b.integral.bias == bias
    finally: restored.c.close()
