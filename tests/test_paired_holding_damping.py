"""Paired damping publication and restart evidence; no physical robot IO."""
import copy
import json

import pytest
from fastapi.testclient import TestClient
from robot_application_toolkit.control_lease import control_scope

from piper_control.backends.load_preserving_stiffness import encode_supported_hold
from piper_control.backends.paired_hold_checkpoint import identify_pair, validate_checkpoint_set
from piper_control.holding_damping import read_intent
from piper_control.server import create_app
from test_paired_holding_stiffness import (
    build, PairedRaw, EFFORT, IDENTITY, witness, original_witness,
)


class DampingRaw(PairedRaw):
    def __init__(self):
        super().__init__()
        self.kp[3] = 25.
        self.kd[3] = .3
        self.acknowledge()

    def command(self, q, dq=None, torque=None):
        if self.path and self.path.exists():
            record = json.loads(self.path.read_text())
            if record.get('schema_version') == 12 and record['requires_restore']:
                identify_pair(record['paired_checkpoints'], self.kp, self.kd, q)
        return super().command(q, dq, torque)


@pytest.fixture
def rig(tmp_path, witness):
    e = build(tmp_path, DampingRaw())
    try:
        yield e
    finally:
        e.raw.age = .001
        e.raw.driver['can_tx_confirmation']['failed'] = False
        e.c.close()


def begin(e):
    token = e.c.acquire_control('paired-damping-test', 30)['token']
    target = list(e.raw.kd); target[3] = .9
    frames = encode_supported_hold(e.raw.kp, e.raw.kd, e.b._actuator, e.raw.driver['gravity_torque'])
    with control_scope(token):
        result = e.c.paired_holding_damping(target, IDENTITY, EFFORT, frames)
    return token, result, target


def recover(e, result, target, restore=False):
    token = e.c.acquire_control('paired-damping-recovery', 30)['token']
    with control_scope(token):
        e.c.paired_holding_damping(target, IDENTITY, EFFORT, resume_id=result['id'], restore=restore)
    return token


def test_atomic_pairs_then_acceptance_preserve_coordinates_and_stiffness(rig):
    e = rig; before = e.b.paired_hold_checkpoint(); kp = list(e.raw.kp); q = list(e.raw.q)
    token, result, target = begin(e)
    assert result['kind'] == 'load_preserving_damping' and not e.raw.sent
    e.tick(95)
    assert not e.raw.sent
    e.tick(600)
    assert e.c._holding_damping.error is None
    assert e.c._holding_damping.locked and e.raw.kd == target and e.raw.kp == kp
    assert e.raw.q == q and e.b._actuator != before['actuator_target']
    for key in ('nominal_target', 'offset', 'tracking_bias'):
        assert e.b.paired_hold_checkpoint()[key] == before[key]
    assert e.b._hold_kd == target and len(e.raw.sent) == 200
    assert all(c['dq'] == c['torque'] == [0.] * 6 for c in e.raw.sent)
    record = read_intent(e.raw.path, e.c._holding_damping.identity())
    assert record['schema_version'] == 12
    assert validate_checkpoint_set(record['paired_checkpoints'])['version'] == 3
    with control_scope(token):
        e.c.holding_gains_accept(result['id'], kp, target, IDENTITY)
    e.tick(550)
    assert e.c.state()['holding_damping']['status'] == 'accepted'
    accepted = read_intent(e.raw.path, e.c._holding_damping.identity())
    assert accepted['accepted']['pair_index'] == 200 and not accepted['requires_restore']


@pytest.mark.parametrize('boundary', ['stop', 'release', 'expiry'])
def test_interruption_retains_pair_and_explicit_reverse_restores_gains_and_reference(rig, boundary):
    e = rig; before = e.b.paired_hold_checkpoint(); kd = list(e.raw.kd)
    token, result, target = begin(e); e.tick(200)
    assert kd[3] < e.raw.kd[3] < target[3]
    held = (list(e.raw.kd), list(e.b._actuator)); sent = len(e.raw.sent)
    if boundary == 'stop': e.c.stop()
    elif boundary == 'release':
        with control_scope(token): e.c.release_control()
    else: e.now[0] += 31
    e.tick(20)
    assert len(e.raw.sent) == sent and (e.raw.kd, e.b._actuator) == held
    recover(e, result, target, restore=True); e.tick(650)
    assert e.c._holding_damping.error is None
    assert e.raw.kd == kd and e.b._hold_kd == kd
    assert e.b.paired_hold_checkpoint() == before
    assert e.c.state()['holding_damping']['status'] == 'restored'
    assert not read_intent(e.raw.path, e.c._holding_damping.identity())['requires_restore']


@pytest.mark.parametrize('phase', ['before', 'after'])
def test_unknown_publication_closes_without_retry_and_reconciles_native_pair(tmp_path, witness, phase):
    e = build(tmp_path, DampingRaw()); token, result, target = begin(e); e.tick(220)
    e.raw.publication_failure = phase; e.tick(4)
    assert not e.c._holding_damping.active
    observed = copy.deepcopy(e.raw.driver); sent = len(e.raw.sent)
    e.c.close()
    assert len(e.raw.sent) == sent
    raw = e.raw; raw.publication_failure = None
    raw.initial_target = list(observed['mit_target'])
    raw.kp = list(observed['mit_target_kp']); raw.kd = list(observed['mit_target_kd'])
    restarted = build(tmp_path, raw, capture=False)
    try:
        assert len(raw.sent) == sent and restarted.b._actuator == observed['mit_target']
        assert list(restarted.b._hold_kd) == observed['mit_target_kd']
        recover(restarted, result, target); restarted.tick(650)
        assert restarted.raw.kd == target and restarted.c._holding_damping.error is None
    finally:
        restarted.c.close()


@pytest.mark.parametrize('fault', ['speed', 'effort', 'mapping', 'reference', 'stale', 'keeper'])
def test_runtime_fault_freezes_and_blocks_ordinary_motion(rig, witness, fault):
    e = rig; token, result, target = begin(e); e.tick(220); sent = len(e.raw.sent)
    if fault == 'speed': e.raw.velocity[3] = .021
    elif fault == 'effort': e.raw.efforts[3] += .31
    elif fault == 'mapping': e.b.mapper.offset = tuple([.001] * 6)
    elif fault == 'reference': e.b._hold_reference_revision += 1
    elif fault == 'stale': e.raw.age = .06
    else: witness.valid = False
    e.tick(10)
    assert not e.c._holding_damping.active and e.c._holding_damping.locked
    assert len(e.raw.sent) == sent
    with control_scope(token), pytest.raises(RuntimeError): e.c.movej(e.raw.q)


@pytest.mark.parametrize('fault', ['kind', 'target', 'pair', 'reference', 'endpoint'])
def test_edited_intent_and_cross_operation_recovery_are_rejected(rig, fault):
    e = rig; token, result, target = begin(e); e.tick(650)
    record = json.loads(e.raw.path.read_text())
    if fault == 'kind': record['schema_version'] = 7
    elif fault == 'target': record['gain_observation']['target_kd'][3] += .01
    elif fault == 'pair': record['paired_checkpoints']['candidates'][50]['kd'][3] += .01
    elif fault == 'reference': record['paired_checkpoints']['candidates'][50]['checkpoint']['actuator_target'][3] += .001
    else: record['completed_transition']['pair_index'] = 0
    e.raw.path.write_text(json.dumps(record))
    with pytest.raises((KeyError, ValueError)): read_intent(e.raw.path, e.c._holding_damping.identity())
    e.raw.path.write_text(json.dumps(e.c._holding_damping.record))
    e.c.stop(); token = e.c.acquire_control('wrong-operation', 30)['token']
    with control_scope(token), pytest.raises(RuntimeError):
        e.c.paired_holding_stiffness(e.raw.kp, IDENTITY, EFFORT, resume_id=result['id'])


def test_http_requires_lease_and_strict_native_frames(rig):
    e = rig; client = TestClient(create_app(e.c)); target = list(e.raw.kd); target[3] = .9
    body = dict(target_kd=target, native_identity=IDENTITY, effort_limits=EFFORT)
    assert client.post('/api/experimental/holding-damping/paired', json=body).status_code == 409
    body['target_kd'][3] = True
    assert client.post('/api/experimental/holding-damping/paired', json=body).status_code == 422
    body['target_kd'][3] = .9; body['restore'] = 1
    assert client.post('/api/experimental/holding-damping/paired', json=body).status_code == 422
    assert not e.raw.sent


def test_delayed_ack_holds_one_pending_pair_and_does_not_accumulate(rig):
    e = rig
    _, _, target = begin(e)
    e.tick(200)
    e.raw.auto_ack = False
    e.tick(4)
    sent = len(e.raw.sent)
    e.tick(5)
    assert e.c._holding_damping.active and len(e.raw.sent) == sent
    q, kp, kd = e.raw.last_command
    e.raw.driver.update(mit_target=q, mit_target_kp=kp, mit_target_kd=kd, applied_kp=kp, applied_kd=kd)
    e.raw.auto_ack = True
    e.tick(650)
    assert e.raw.kd == target and e.c._holding_damping.error is None


def test_failed_intent_fsync_prevents_publication(rig, monkeypatch):
    e = rig
    def fail(record):
        raise OSError('intent fsync failed')
    monkeypatch.setattr(e.c._holding_damping, '_persist', fail)
    with pytest.raises(OSError, match='fsync'):
        begin(e)
    assert not e.raw.sent and e.raw.kd[3] == .3


def test_failed_endpoint_fsync_retains_recovery_lock(rig, monkeypatch):
    e = rig
    token, result, target = begin(e)
    e.tick(200)
    original = e.b.flush_paired_checkpoint
    def fail():
        raise OSError('checkpoint fsync failed')
    monkeypatch.setattr(e.b, 'flush_paired_checkpoint', fail)
    e.tick(650)
    assert e.raw.kd == target and e.c._holding_damping.locked
    assert 'completed_transition' not in json.loads(e.raw.path.read_text())
    with control_scope(token), pytest.raises((OSError, RuntimeError)):
        e.c.holding_gains_accept(result['id'], e.raw.kp, target, IDENTITY)
    monkeypatch.setattr(e.b, 'flush_paired_checkpoint', original)
