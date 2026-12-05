"""Reference shaping against the real friction model, with no hardware IO."""
import copy
from pathlib import Path

import pytest
from robot_application_toolkit.control_lease import control_scope

from piper_control.backends.reference_friction import reference_friction, velocity_epsilons
from piper_control.backends.simulation import SimulationBackend
from piper_control.settings import RuntimeSettings
from test_declared_holding_damping import witness
from test_hold_reference_controller import ReferenceRaw, acquire, capture, make
from test_tracking import MOTOR, Q, Raw, Receiver, make_feedforward


@pytest.mark.parametrize('bad', [[], [0.]*5, [0.]*7, [True]*6, ['0']*6,
                               [None]*6, [float('nan')]*6, [float('inf')]*6,
                               [-.001]*6, [.000099]*6, [.100001]*6])
def test_invalid_profile_scales_are_rejected_before_backend_start(bad):
    with pytest.raises(ValueError):
        make_feedforward({'stiction_velocity_epsilon': bad})
    with pytest.raises(ValueError):
        SimulationBackend(reference_stiction_velocity_epsilon=bad)


def test_zero_inherits_the_original_model_and_explicit_caller_scale():
    ff = make_feedforward({})
    assert ff.stiction_velocity_epsilon == (0.,)*6
    for speed in (-.03, -.0003, 0., .0003, .03):
        v = [speed]*6
        common = dict(velocity_epsilon=.031, gravity_torques=[0, -5, -4, -.1, 0, 0],
                      static_frictions=ff.static, active_impedances=[True]*6)
        expected = ff.friction.torques(Q, v, target_velocities=v, **common)
        assert reference_friction(ff.friction, Q, v, velocity_epsilons(), **common) == list(expected)


@pytest.mark.parametrize('speed', [-.0005, .0005])
def test_low_speed_stiction_changes_only_selected_axes_without_scaling_wire_velocity(speed):
    base = make_feedforward({'velocity_remainder': False})
    shaped = make_feedforward({'velocity_remainder': False,
                              'stiction_velocity_epsilon': [0., .0002, .0005, 0., 0., 0.]})
    raw = Raw()
    desired = [speed]*6
    original = copy.deepcopy(desired)
    a = base.evaluate(MOTOR, desired, raw.read(), Receiver.value, raw.kp, raw.kd)
    b = shaped.evaluate(MOTOR, desired, raw.read(), Receiver.value, raw.kp, raw.kd)
    assert desired == original
    for j in (0, 3, 4, 5):
        assert b[j] == a[j]
    for j in (1, 2):
        assert abs(b[j]) > 5*abs(a[j]) and b[j]*speed > 0
    assert shaped.last['stiction_velocity_epsilon'] == [0., .0002, .0005, 0., 0., 0.]
    # Force limits still apply with the steepest permitted scale; hold clears
    # all reference effort after a moving call, including at the noise cutoff.
    shaped.stiction_velocity_epsilon = velocity_epsilons([.0001]*6)
    shaped.limits = (.001,)*6
    for v in ([speed]*6, [3.]*6, [0.]*6, [1e-8]*6):
        effort = shaped.evaluate(MOTOR, v, raw.read(), Receiver.value, raw.kp, raw.kd)
        assert max(map(abs, effort)) <= .001
        if max(map(abs, v)) <= 1e-6:
            assert effort == [0.]*6


@pytest.fixture
def rig(tmp_path, witness):
    e = make(tmp_path, ReferenceRaw())
    e.b.feedforward = make_feedforward({})
    e.c._settings = RuntimeSettings(e.c, tmp_path/'settings')
    e.token = acquire(e)
    try:
        yield e
    finally:
        e.c.close()


@pytest.mark.parametrize('key', ['compensation.stiction_velocity_epsilon',
                                 'compensation.friction_velocity_margin',
                                 'compensation.friction_position_margin'])
def test_setting_requires_owner_idle_fresh_feedback_and_explicit_reference_clear(rig, key):
    e = rig
    changes = {key: [0., .002, .003, 0., 0., 0.]}
    before = (e.b.mapper.offset, e.b.integral.bias, tuple(e.b._actuator), tuple(e.b._nominal))
    with pytest.raises(RuntimeError):
        e.c.configure_settings(changes)
    with control_scope(e.token):
        for bad in ([True]*6, [.00001]*6, [float('nan')]*6, [0.]*5):
            with pytest.raises(ValueError):
                e.c.configure_settings({key: bad})
            assert e.c.settings()['values'][key] == [0.]*6
        capture(e)
        with pytest.raises(RuntimeError, match='reference'):
            e.c.configure_settings(changes)
        capture(e, 'clear')
        e.raw.connected = False
        with pytest.raises(RuntimeError, match='feedback'):
            e.c.configure_settings(changes)
        e.raw.connected = True
        result = e.c.configure_settings(changes, revision=0)
        assert result['values'][key] == changes[key]
        assert before == (e.b.mapper.offset, e.b.integral.bias, tuple(e.b._actuator), tuple(e.b._nominal))
        with pytest.raises(RuntimeError, match='refresh'):
            e.c.configure_settings({key: [0.]*6}, revision=0)
        e.c.servo_joints(e.raw.q)
        with pytest.raises(RuntimeError, match='Stop motion'):
            e.c.configure_settings({key: [0.]*6})
        e.c.stop()
        e.tick()
        assert e.raw.sent[-1]['dq'] == e.raw.sent[-1]['torque'] == [0.]*6


@pytest.mark.parametrize('boundary', ['stop', 'release', 'expiry'])
@pytest.mark.parametrize('margin', [0., .005])
@pytest.mark.parametrize('position_margin', [0., .0005])
def test_ownership_boundaries_remove_shaped_effort_and_keep_the_hold(rig, boundary, margin, position_margin):
    e = rig
    with control_scope(e.token):
        e.c.configure_settings({'compensation.stiction_velocity_epsilon': [0., 0., .001, 0., 0., 0.],
                                'compensation.friction_velocity_margin': [0., 0., margin, 0., 0., 0.],
                                'compensation.friction_position_margin': [0., 0., position_margin, 0., 0., 0.]})
        goal = list(e.raw.q)
        goal[2] += .005
        e.c.movej(goal, duration=1.)
    e.tick(60)
    assert e.raw.sent[-1]['torque'][2] > 0
    if boundary == 'expiry':
        e.now[0] += 31
        e.tick()
    else:
        with control_scope(e.token):
            e.c.stop() if boundary == 'stop' else e.c.release_control()
    held = list(e.b._actuator)
    e.tick(5)
    assert e.b._actuator == held
    assert e.raw.sent[-1]['dq'] == e.raw.sent[-1]['torque'] == [0.]*6


def test_simulation_uses_the_same_shaping_without_changing_the_physical_friction_model(tmp_path):
    config = Path('vendor/Piper_workspace/config/arms/arm_2.yaml')
    source = config.read_bytes()
    epsilon = [0., .002, .003, 0., 0., 0.]
    sim = SimulationBackend(initial_positions=Q, arm_config=config, friction_scale=0.,
                            reference_friction_scale=.88, reference_stiction_velocity_epsilon=epsilon)
    ff = make_feedforward({'velocity_remainder': False, 'stiction_velocity_epsilon': epsilon})
    try:
        sim.enable()
        desired = [0., .0005, .0005, 0., 0., 0.]
        sim.command(Q, desired)
        sim.step(.005)
        state = {'positions': list(Q), 'extra': {'driver': {'gravity_torque': sim._gravity_efforts.tolist()}}}
        expected = ff.evaluate(MOTOR, desired, state, Receiver.value, sim.kp, sim.kd)
        assert sim.read()['simulation']['friction_compensation'] == pytest.approx(expected)
        assert sim._velocity_epsilon == .02
        assert config.read_bytes() == source
        sim.command(Q)
        sim.step(.005)
        assert sim.read()['simulation']['friction_compensation'] == [0.]*6
        assert sim.read()['simulation']['reference_stiction_velocity_epsilon'] == epsilon
    finally:
        sim.close()
