"""Selected support transfer is atomic; simulated evidence never certifies motion."""
import copy
import json
from pathlib import Path

import numpy as np
import pytest
from fastapi.testclient import TestClient
from robot_application_toolkit.control_lease import control_scope

from piper_control.backends.position_integral import PositionIntegral
from piper_control.server import create_app
from piper_control.settings import RuntimeSettings
from test_declared_holding_damping import IDENTITY, witness as witness
from test_hold_reference_controller import ReferenceRaw, acquire, capture, make, rig as rig
from test_holding_damping import Q
from test_tracking import make_feedforward

AXES = [False, False, True, False, False, False]


def seed(e):
    e.b.integral = PositionIntegral(gains=[0., 0., .2, 0., 0., 0.],
                                   bias=[.01, -.02, .03, -.01, 0., 0.], limit=.03)
    e.b.integral.motor_lead = (.001,)*6
    e.b.integral._anchors = [(q, q) for q in e.raw.q]
    e.b._nominal = list(e.b.mapper.to_joints([a-b for a,b in zip(e.b._actuator, e.b.integral.bias)]))
    e.c._q = np.asarray(e.b._nominal)


def test_selected_support_transfer_preserves_exact_native_hold_and_unselected_state(rig):
    e = rig; seed(e)
    e.c._motion = dict(id='failed-before-capture', status='aborted', error='did not arrive')
    before = copy.deepcopy(e.c.state())
    integral = copy.deepcopy(e.b.integral.__dict__)
    with control_scope(acquire(e)):
        result = capture(e, recenter_integral=AXES)
    after = e.c.state()
    assert 'experimental_hold_reference_integral_recenter' in e.c.info()['capabilities']
    assert not e.raw.sent
    assert not result['motion_commands_sent'] and not result['motion_accuracy_verified']
    assert after['positions'] == before['positions'] and after['tcp_pose'] == before['tcp_pose']
    assert after['frames'] == before['frames'] and after['motion'] == before['motion']
    assert result['actuator_target'] == Q
    assert result['reference']['integral_origin'] == [.01, -.02, 0., -.01, 0., 0.]
    assert result['context']['integral_recenter']['before_bias'] == list(integral['bias'])
    for i in range(6):
        if i != 2:
            for key in ('bias', 'motor_lead', '_anchors', 'unwinding'):
                assert e.b.integral.__dict__[key][i] == integral[key][i]
    assert e.b.integral.motor_lead[2] == 0 and e.b.integral._anchors[2] is None
    assert e.b.integral.limit == .03
    e.tick(20)
    assert all(v['q'] == Q and v['dq'] == v['torque'] == [0.]*6 for v in e.raw.sent)
    saved = json.loads(e.b._path.read_text())
    assert saved['tracking_bias'] == result['reference']['integral_origin']
    assert saved['actuator_target'] == Q


@pytest.mark.parametrize('bad', [True, [], [False]*5, [False]*7, [0]*6, ['false']*6, [None]*6])
def test_non_boolean_masks_rejected_before_integral_or_checkpoint_mutation(rig, bad):
    e = rig; seed(e)
    before = copy.deepcopy(e.b.integral.__dict__)
    with control_scope(acquire(e)), pytest.raises(ValueError, match='six booleans'):
        capture(e, recenter_integral=bad)
    assert e.b.integral.__dict__ == before and not e.raw.sent
    assert e.b.hold_reference_status()['revision'] == 0


@pytest.mark.parametrize('fault', ['clear', 'active', 'support_bound', 'disk', 'stale', 'moving', 'identity', 'target'])
def test_failed_transfer_preserves_residual_bias_and_existing_reference(rig, monkeypatch, fault):
    e = rig; seed(e)
    token = acquire(e)
    if fault == 'active':
        with control_scope(token): capture(e)
    if fault == 'support_bound':
        # Ordinary compensation is .151, but transferring .03 leaves .181.
        # Reserving the full residual range would exceed the original .2 bound.
        e.raw.q[2] = Q[2]-.181
    if fault == 'stale': e.raw.age = .1
    if fault == 'moving': e.raw.velocity[2] = .006
    if fault == 'disk':
        replace = Path.replace
        def fail(path, destination):
            if destination == e.b._path: raise OSError('disk full')
            return replace(path, destination)
        monkeypatch.setattr(Path, 'replace', fail)
    original = copy.deepcopy(e.b.integral.__dict__)
    reference = e.b.hold_reference_status()
    nominal = list(e.b._nominal)
    identity, target = dict(IDENTITY), list(e.b._actuator)
    if fault == 'identity': identity['start_ticks'] += 1
    if fault == 'target': target[2] += .001
    with control_scope(token), pytest.raises((ValueError, RuntimeError, OSError)):
        e.c.hold_reference('clear' if fault == 'clear' else 'capture', identity, target,
                           recenter_integral=AXES)
    assert e.b.integral.__dict__ == original and e.b.hold_reference_status() == reference
    assert e.b._nominal == nominal and not e.raw.sent
    monkeypatch.undo()


@pytest.mark.parametrize('boundary', ['stop', 'release', 'expiry', 'clear'])
def test_transfer_keeps_actual_target_across_stop_and_ownership_boundaries(rig, boundary):
    e = rig; seed(e)
    with control_scope(acquire(e)):
        capture(e, recenter_integral=AXES)
        if boundary == 'stop': e.c.stop()
        elif boundary == 'release': e.c.release_control()
        elif boundary == 'expiry': e.now[0] += 31
        else: capture(e, 'clear')
    e.tick(20)
    assert all(v['q'] == Q and v['dq'] == v['torque'] == [0.]*6 for v in e.raw.sent)
    assert e.b.integral.bias[2] == 0


def test_reconnect_restores_transferred_support_without_replaying_or_inventing_arrival(tmp_path, witness):
    raw = ReferenceRaw(); raw.q[1] -= .06
    e = make(tmp_path, raw); seed(e)
    with control_scope(acquire(e)): capture(e, recenter_integral=AXES)
    e.c.close(); raw.sent.clear()
    restored = make(tmp_path, raw)
    try:
        assert not raw.sent and restored.b.integral.bias[2] == 0
        restored.tick(20)
        assert all(v['q'] == Q for v in raw.sent)
        assert restored.c.state()['positions'] == raw.q
        assert restored.b.hold_reference_status()['reference']['integral_origin'][2] == 0
    finally: restored.c.close()


def test_new_bounded_residual_can_grow_without_altering_arrival_measurements(rig):
    e = rig; seed(e)
    e.b._freeze_until = 0.
    e.c.joint_goal_tolerances = np.full(6, .001)
    e.c.tcp_position_tolerance = .0005
    with control_scope(acquire(e)):
        capture(e, recenter_integral=AXES)
        goal = list(e.raw.q); goal[2] += .004
        motion = e.c.movej(goal, duration=.2)
    e.tick(200)
    assert 0 < e.b.integral.bias[2] < .03
    assert e.c.state()['positions'] == e.raw.q
    assert e.c.motion(motion['id'])['status'] != 'succeeded'
    assert e.raw.sent[-1]['q'][2] > Q[2]+.004


def test_http_requires_explicit_strict_boolean_selection(rig):
    e = rig; seed(e)
    client = TestClient(create_app(e.c)); token = acquire(e)
    body = dict(action='capture', native_identity=IDENTITY, expected_actuator_target=list(Q),
                recenter_integral=[0]*6)
    assert client.post('/api/experimental/hold-reference', json=body,
                       headers={'X-Control-Token': token}).status_code == 422
    assert not e.raw.sent and e.b.integral.bias[2] == .03
    body['recenter_integral'] = AXES
    response = client.post('/api/experimental/hold-reference', json=body,
                           headers={'X-Control-Token': token})
    assert response.status_code == 200 and e.b.integral.bias[2] == 0 and not e.raw.sent


def test_existing_settings_still_control_the_live_integral_after_transfer(rig, tmp_path):
    e = rig; seed(e)
    e.b.feedforward = make_feedforward({})
    e.c._settings = RuntimeSettings(e.c, tmp_path/'settings')
    before = e.c.settings()
    with control_scope(acquire(e)):
        capture(e, recenter_integral=AXES)
        assert e.c.settings()['values'] == before['values']
        capture(e, 'clear')
        gains = [0., 0., .3, 0., 0., 0.]
        updated = e.c.configure_settings({'integral.gains': gains}, revision=before['revision'])
    assert updated['values']['integral.gains'] == gains
    assert list(e.c.state()['extra']['position_integral']['gains']) == gains
    assert e.b.integral.bias[2] == 0 and not e.raw.sent
