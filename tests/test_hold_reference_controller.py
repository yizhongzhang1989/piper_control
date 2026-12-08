"""Reference capture with real controller/tracking and injected hardware, no CAN IO."""
import copy
import json
from pathlib import Path

import numpy as np
import pytest
from fastapi.testclient import TestClient
from robot_application_toolkit.control_lease import control_scope

from piper_control.backends.motor_feedback import ZeroBandReconstructor
from piper_control.planning import Plan
from piper_control.server import create_app
from test_declared_holding_damping import IDENTITY, witness
from test_holding_damping import Raw, make as make_base, Q


def make(path, raw):
    return make_base(path, raw, tracking_settings={
        "coordinate_mapping": {"learning_enabled": False}})


class ReferenceRaw(Raw):
    def read(self):
        value = super().read()
        value['extra']['driver_pid'] = IDENTITY['pid']
        return value


@pytest.fixture
def rig(tmp_path, witness):
    raw = ReferenceRaw()
    raw.q[1] -= .06
    e = make(tmp_path, raw)
    e.b._mapping_learning_enabled = False
    try:
        yield e
    finally:
        e.c.close()


def capture(e, action='capture', **kwargs):
    return e.c.hold_reference(action, IDENTITY, list(e.b._actuator), **kwargs)


def acquire(e):
    return e.c.acquire_control('reference-test', 30)['token']


def test_capture_changes_only_nominal_reference_and_preserves_history_and_feedback(rig):
    e = rig
    e.c._motion = dict(id='old-failed', status='aborted', error='did not arrive')
    before = copy.deepcopy(e.c.state())
    original = (list(e.b.mapper.offset), list(e.b.integral.bias), list(e.raw.kp), list(e.raw.kd))
    with control_scope(acquire(e)):
        result = capture(e)
    after = e.c.state()
    assert result['active'] and result['revision'] == 1
    assert not result['motion_commands_sent'] and not result['motion_accuracy_verified']
    assert not e.raw.sent
    assert after['target_positions'] == after['positions'] == e.raw.q
    assert after['motion'] == before['motion']
    assert after['tcp_pose'] == before['tcp_pose'] and after['frames'] == before['frames']
    assert result['actuator_target'] == Q
    e.tick(20)
    assert all(v['q'] == Q and v['dq'] == v['torque'] == [0.]*6 for v in e.raw.sent)
    assert original == (list(e.b.mapper.offset), list(e.b.integral.bias), e.raw.kp, e.raw.kd)
    record = json.loads(e.b._path.read_text())
    assert record['nominal_target'] == e.raw.q and record['actuator_target'] == Q


def test_bounded_motion_keeps_actual_feedback_and_does_not_invent_arrival(rig):
    e = rig
    with control_scope(acquire(e)):
        capture(e)
        goal = list(e.raw.q)
        goal[1] += .02
        motion = e.c.movej(goal, duration=.2)
    e.tick(1200)
    status = e.c.motion(motion['id'])
    assert status['status'] == 'aborted'
    assert e.c.state()['positions'] == e.raw.q
    assert e.raw.sent[-1]['q'][1] == pytest.approx(Q[1] + .02)


@pytest.mark.parametrize('boundary', ['stop', 'release', 'expiry'])
def test_stop_and_ownership_boundaries_preserve_reference_and_exact_target(rig, boundary):
    e = rig
    with control_scope(acquire(e)):
        capture(e)
        if boundary == 'stop':
            e.c.stop()
        elif boundary == 'release':
            e.c.release_control()
        else:
            e.now[0] += 31
    e.tick(20)
    assert e.b.hold_reference_status()['active']
    assert all(v['q'] == Q for v in e.raw.sent)
    assert e.c.state()['target_positions'] == e.raw.q


def test_clear_preserves_actuator_and_invalidates_old_reference_revision(rig):
    e = rig
    with control_scope(acquire(e)):
        capture(e)
        result = capture(e, 'clear')
    assert result['revision'] == 2 and not result['active'] and not e.raw.sent
    assert result['nominal_target'] == Q
    e.tick(20)
    assert all(v['q'] == Q for v in e.raw.sent)


@pytest.mark.parametrize('action', ['freedrive', 'firmware', 'twist', 'calibration', 'damping'])
def test_other_modes_rejected_before_target_or_gain_mutation(rig, action):
    e = rig
    with control_scope(acquire(e)):
        capture(e)
        before = e.c.state()
        with pytest.raises(RuntimeError, match='Clear the local hold reference'):
            if action == 'freedrive': e.c.freedrive(True)
            elif action == 'firmware': e.c.firmware_mode('joint_stream')
            elif action == 'twist': e.c.servo_twist([0, 0, .001], [0, 0, 0])
            elif action == 'calibration': e.c.start_calibration(kind='gravity')
            else: e.c.holding_damping(list(e.raw.kd))
    assert not e.raw.sent and e.c.state()['target_positions'] == before['target_positions']


def test_confirmed_disable_always_works_and_discards_local_compensation(rig):
    e = rig
    with control_scope(acquire(e)):
        capture(e)
        e.c.disable()
    assert not e.raw.enabled and not e.b.hold_reference_status()['active']
    assert e.b.hold_reference_status()['revision'] == 2


@pytest.mark.parametrize('kind', ['move', 'servo', 'spline'])
def test_out_of_bounds_path_is_rejected_before_controller_or_actuator_target_changes(rig, kind):
    e = rig
    with control_scope(acquire(e)):
        capture(e, excursion_limit_rad=.01)
        before = e.c.state()['target_positions']
        q = np.array(e.raw.q)
        with pytest.raises(ValueError, match='excursion'):
            if kind == 'spline':
                # Identical legal endpoints, but Hermite's middle exceeds the local bound.
                v = np.zeros(6); v[1] = .08
                plan = Plan(np.array([0., 1.]), np.array([q, q]), np.array([v, -v]))
                e.c._submit(plan, 'trajectory', e.c._epoch)
            else:
                q[1] += .011
                (e.c.movej if kind == 'move' else e.c.servo_joints)(q)
    assert e.c.state()['target_positions'] == before and not e.raw.sent
    assert e.c._plan is None and e.c._stream_time is None


@pytest.mark.parametrize('fault', ['identity', 'target', 'moving', 'stale', 'disabled', 'competing',
    'mapping', 'reconstruction', 'pid', 'gains', 'can', 'torque', 'mode', 'disk'])
def test_capture_rejections_do_not_change_live_reference_or_target(rig, monkeypatch, fault):
    e = rig
    token = acquire(e)
    before = e.c.state()['target_positions']
    identity = dict(IDENTITY)
    target = list(e.b._actuator)
    if fault == 'identity': identity['start_ticks'] += 1
    elif fault == 'target': target[1] += .001
    elif fault == 'moving': e.raw.velocity[1] = .006
    elif fault == 'stale': e.raw.age = .1
    elif fault == 'disabled': e.raw.enabled = False
    elif fault == 'competing': e.raw.exclusive = False
    elif fault == 'mapping': e.b._mapping_learning_enabled = True
    elif fault == 'reconstruction': e.b._reconstruction = ZeroBandReconstructor(.005)
    elif fault == 'pid': identity['pid'] += 1
    elif fault == 'gains': e.raw.driver['mit_target_kp'][1] += 1
    elif fault == 'can': e.raw.driver['can_tx_confirmation']['failed'] = True
    elif fault == 'torque': e.raw.driver['mit_target_torque'][1] = .001
    elif fault == 'mode': e.raw.driver['mode'] = 'joint_stream'
    elif fault == 'disk':
        replace = Path.replace
        def fail(path, destination):
            if destination == e.b._path: raise OSError('disk full')
            return replace(path, destination)
        monkeypatch.setattr(Path, 'replace', fail)
    with control_scope(token), pytest.raises((RuntimeError, ValueError, OSError)):
        e.c.hold_reference('capture', identity, target)
    assert not e.raw.sent and e.c.state()['target_positions'] == before
    assert e.b.hold_reference_status()['revision'] == 0
    monkeypatch.undo()


def test_capture_requires_lease_and_idle(rig):
    e = rig
    with pytest.raises(RuntimeError, match='exclusive lease'):
        capture(e)
    with control_scope(acquire(e)):
        e.c.movej(Q, duration=.1)
        with pytest.raises(RuntimeError, match='Stop motion'):
            capture(e)
    assert not e.raw.sent


def test_restart_restores_exact_reference_without_command(tmp_path, witness):
    raw = ReferenceRaw(); raw.q[1] -= .06
    e = make(tmp_path, raw); e.b._mapping_learning_enabled = False
    with control_scope(acquire(e)): capture(e)
    e.c.close(); raw.sent.clear()
    restored = make(tmp_path, raw)
    try:
        assert not raw.sent
        assert restored.c.state()['target_positions'] == raw.q
        assert restored.b.hold_reference_status()['revision'] == 1
        restored.tick(20)
        assert all(v['q'] == Q for v in raw.sent)
    finally: restored.c.close()


@pytest.mark.parametrize('damage', ['anchor', 'revision', 'context', 'native_target', 'truncated'])
def test_corrupt_reference_cannot_silently_restore_as_ordinary_mapping(tmp_path, witness, damage):
    raw = ReferenceRaw(); raw.q[1] -= .06
    e = make(tmp_path, raw); e.b._mapping_learning_enabled = False
    with control_scope(acquire(e)): capture(e)
    e.c.close(); raw.sent.clear()
    path = tmp_path/'tracking.json'; value = json.loads(path.read_text())
    if damage == 'anchor': value['hold_reference']['actuator_origin'][1] += .01
    elif damage == 'revision': value['hold_reference_revision'] = True
    elif damage == 'context': value['hold_reference_context'] = None
    elif damage == 'native_target': raw.initial_target[1] += .01
    path.write_text('{broken' if damage == 'truncated' else json.dumps(value))
    with pytest.raises(RuntimeError): make(tmp_path, raw)
    assert not raw.sent


def test_http_capture_is_explicit_and_rejects_bool_coordinates(rig):
    e = rig
    client = TestClient(create_app(e.c))
    token = acquire(e)
    body = dict(action='capture', native_identity=IDENTITY, expected_actuator_target=list(Q))
    response = client.post('/api/experimental/hold-reference', json=body,
                           headers={'X-Control-Token': token})
    assert response.status_code == 200 and response.json()['revision'] == 1
    body['expected_actuator_target'][0] = True
    assert client.post('/api/experimental/hold-reference', json=body,
                       headers={'X-Control-Token': token}).status_code == 422
    assert not e.raw.sent


def test_attached_native_writer_is_witnessed_without_claiming_process_ownership(rig, monkeypatch):
    e = rig
    original = e.raw.read
    def attached():
        value = original()
        value['extra']['driver_pid'] = None
        return value
    monkeypatch.setattr(e.raw, 'read', attached)
    with control_scope(acquire(e)):
        result = capture(e)
    assert result['active'] and not e.raw.sent
    assert result['context']['native_identity'] == IDENTITY
    result['context']['native_identity']['pid'] = 1
    assert e.b.hold_reference_status()['context']['native_identity'] == IDENTITY


def test_restore_cannot_turn_mapping_learning_back_on(tmp_path, witness):
    raw = ReferenceRaw(); raw.q[1] -= .06
    e = make(tmp_path, raw)
    with control_scope(acquire(e)): capture(e)
    e.c.close(); raw.sent.clear()
    with pytest.raises(RuntimeError, match='fixed mapping'):
        make_base(tmp_path, raw)
    assert not raw.sent
