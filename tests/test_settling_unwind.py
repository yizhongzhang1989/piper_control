"""Bounded arrival release with injected feedback; no physical accuracy claim."""
import pytest
from robot_application_toolkit.control_lease import control_scope

from piper_control.backends.position_integral import PositionIntegral
from test_declared_holding_damping import witness
from test_hold_reference_controller import ReferenceRaw, acquire, capture, make


@pytest.mark.parametrize('sign', [-1., 1.])
@pytest.mark.parametrize('bias', [.00001, .015])
def test_release_only_is_rate_bounded_and_never_grows_or_reverses_bias(sign, bias):
    value = PositionIntegral(gains=[1.]*6, bias=[sign*bias]*6, unwind_gains=[1.]*6,
                             unwind_lead_time=.1)
    for _ in range(100):
        before = value.bias
        value.advance([0.]*6, [0.]*6, .005, [0.]*6,
                      motor_velocity=[sign*.2]*6, integrate=False)
        assert all(0 <= sign*b <= sign*a for a, b in zip(before, value.bias))
        assert max(abs(a-b) for a, b in zip(before, value.bias)) <= .000250000001
    assert value.bias == (0.,)*6
    # A large new error cannot create compensation in this phase.
    value.advance([sign*.1]*6, [0.]*6, .005, [0.]*6,
                  motor_velocity=[0.]*6, integrate=False)
    assert value.bias == (0.,)*6


def test_release_only_does_not_unfreeze_an_axis_or_integrate_a_large_error():
    value = PositionIntegral(gains=[0.]*6, bias=[.015]*6, unwind_gains=[1.]*6,
                             unwind_lead_time=.1)
    value.advance([0.]*6, [0.]*6, .005, [0.]*6, motor_velocity=[.2]*6, integrate=False)
    assert value.bias == (.015,)*6
    value.gains = (1.,)*6
    value.advance([.1]*6, [0.]*6, .005, [0.]*6, motor_velocity=[0.]*6, integrate=False)
    assert value.bias == (.015,)*6


@pytest.mark.parametrize('bad', [0, 1, None, 'false'])
def test_phase_options_require_booleans(bad):
    with pytest.raises(ValueError, match='boolean'):
        PositionIntegral(settling_unwind=bad)
    value = PositionIntegral()
    with pytest.raises(ValueError, match='boolean'):
        value.advance([0.]*6, [0.]*6, .005, integrate=bad)


@pytest.fixture
def rig(tmp_path, witness):
    e = make(tmp_path, ReferenceRaw())
    e.b._freeze_until = 0
    e.b.integral.gains = (.5, 0., 0., 0., 0., 0.)
    e.b.integral.bias = (.015, 0., 0., 0., 0., 0.)
    e.b.integral.unwind_gains = (1., 0., 0., 0., 0., 0.)
    e.b.integral.unwind_lead_time = .1
    e.c.goal_velocity_tolerance = .01
    e.c.goal_settle_time = .2
    e.token = acquire(e)
    with control_scope(e.token):
        capture(e)
        goal = list(e.raw.q)
        goal[0] += .0002
        e.motion = e.c.movej(goal, duration=1.)
    e.raw.velocity[0] = .005  # Within speed limit, but the dwell is incomplete.
    e.now[0] = e.c._start + 1.
    try:
        yield e
    finally:
        e.c.close()


def test_opt_in_releases_through_dwell_and_updates_retained_reference_target(rig):
    e = rig
    e.b.integral.settling_unwind = True
    e.tick()
    assert not e.b._tracking_active and e.b._settling_integral_active
    assert e.c.motion(e.motion['id'])['status'] == 'running'
    bias, target = e.b.integral.bias, e.raw.sent[-1]['q']
    e.tick()
    assert e.b.integral.bias[0] < bias[0]
    assert e.raw.sent[-1]['q'][0] - target[0] == pytest.approx(e.b.integral.bias[0]-bias[0])
    assert e.raw.sent[-1]['q'][1:] == target[1:]
    assert e.c.state()['positions'] == e.raw.q
    assert e.b.read()['extra']['position_integral']['settling_unwind_active']
    e.tick(50)
    assert e.c.motion(e.motion['id'])['status'] == 'succeeded'
    assert not e.b._settling_integral_active
    bias, target = e.b.integral.bias, e.raw.sent[-1]['q']
    e.tick(10)
    assert e.b.integral.bias == bias and e.raw.sent[-1]['q'] == target


def test_default_preserves_frozen_bias_during_dwell(rig):
    e = rig
    assert e.b.integral.settling_unwind is False
    e.tick()
    bias, target = e.b.integral.bias, e.raw.sent[-1]['q']
    e.tick(10)
    assert e.b.integral.bias == bias and e.raw.sent[-1]['q'] == target
    assert not e.b.read()['extra']['position_integral']['settling_unwind_active']


@pytest.mark.parametrize('boundary', ['stop', 'release', 'expiry', 'feedback'])
def test_ownership_or_feedback_boundary_freezes_release_immediately(rig, boundary):
    e = rig
    e.b.integral.settling_unwind = True
    e.tick(2)
    bias, target = e.b.integral.bias, e.raw.sent[-1]['q']
    with control_scope(e.token):
        if boundary == 'stop': e.c.stop()
        elif boundary == 'release': e.c.release_control()
        elif boundary == 'expiry': e.c.control_lease._deadline = e.now[0]
        else: e.raw.connected = False
    e.tick(10)
    assert not e.b._settling_integral_active
    assert e.b.integral.bias == bias and e.raw.sent[-1]['q'] == target
    assert e.c.motion(e.motion['id'])['status'] != 'succeeded'


def test_simulation_uses_the_same_release_only_phase():
    from piper_control.backends.simulation import SimulationBackend
    b = SimulationBackend(position_integral=dict(gains=[.5]*6, bias=[.015]*6,
        unwind_gains=[1.]*6, unwind_lead_time=.1, settling_unwind=True))
    try:
        b.enable(True)
        b._integral.bias = (.015,)*6  # Enabling explicitly resets prior compensation.
        b.set_tracking_active(False)
        b.set_settling_integral_active(True)
        for joint in b._arm:
            state = b._p.getJointState(b._body, joint, physicsClientId=b._client)
            b._p.resetJointState(b._body, joint, state[0], targetVelocity=.005, physicsClientId=b._client)
        before = b._integral.bias
        b.step(.005)
        assert all(0 <= a < z for a, z in zip(b._integral.bias, before))
        b.set_tracking_active(False)
        before = b._integral.bias
        b.step(.005)
        assert b._integral.bias == before
    finally:
        b.close()


def test_stale_encoder_exception_in_scheduler_freezes_release(rig, monkeypatch):
    e = rig
    e.b.integral.settling_unwind = True
    e.tick(2)
    bias, target = e.b.integral.bias, e.raw.sent[-1]['q']
    e.raw.age = 1.
    # Execute one real scheduler iteration, including its exception handler.
    with monkeypatch.context() as patch:
        patch.setattr(e.c._closed, 'wait', lambda delay: e.c._closed.set())
        try:
            e.c._run()
        finally:
            e.c._closed.clear()
    assert not e.b._settling_integral_active
    assert e.b.integral.bias == bias and e.raw.sent[-1]['q'] == target
    assert e.c.motion(e.motion['id'])['status'] == 'aborted'
    assert e.c.state()['mode'] == 'fault'
