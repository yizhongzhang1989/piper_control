"""Explicit adoption of a completed held-gain trial, using injected CAN telemetry."""
import copy
import json
import struct

import pytest
from fastapi.testclient import TestClient
from robot_application_toolkit.control_lease import control_scope

from piper_control.holding_damping import read_intent
from piper_control.server import create_app
from test_declared_holding_damping import IDENTITY, witness
from test_holding_damping import KP, KD, Q, WANTED, Raw
from test_holding_stiffness import build


@pytest.fixture
def completed(tmp_path, witness):
    e=build(tmp_path,Raw())
    token=e.c.acquire_control('gain-adoption-test',30)['token']
    with control_scope(token):e.c.holding_damping(WANTED)
    e.tick(1000)
    assert e.c._holding_damping.status=='held_requires_restore'
    assert e.c._holding_damping.record['completed_transition']['kd']==WANTED
    e.token=token
    try:yield e
    finally:e.c.close()


def accept(e, **overrides):
    arguments=dict(experiment_id=e.c._holding_damping.record['id'],target_kp=KP,
                   target_kd=WANTED,native_identity=IDENTITY)
    arguments.update(overrides)
    with control_scope(e.token):return e.c.holding_gains_accept(**arguments)


def test_completed_adoption_preserves_commands_and_retains_original_recovery_history(completed):
    e=completed
    before=copy.deepcopy((e.c.frames(),e.b.mapper.offset,e.b.integral.bias,e.raw.driver['mit_target']))
    count=len(e.raw.sent)
    accept(e)
    assert e.c._holding_damping.locked and e.c._holding_damping.active
    e.tick(990)
    assert e.c._holding_damping.locked
    e.tick(40)
    s=e.c.state()
    assert s['mode']=='idle' and s['holding_damping']['status']=='accepted'
    assert not s['holding_damping']['requires_restore'] and not s['motor_velocity_guard']['armed']
    r=read_intent(e.b.holding_damping_path(),e.c._holding_damping.identity())
    assert r['original_kd']==KD and r['accepted']['kd']==WANTED
    assert r['accepted']['observed_s']>=5 and r['accepted']['monitor']['event'] is None
    assert (e.c.frames(),e.b.mapper.offset,e.b.integral.bias,e.raw.driver['mit_target'])==before
    assert all(v['q']==Q and v['kp']==KP and v['kd']==WANTED and v['dq']==[0.]*6
               and v['torque']==[0.]*6 for v in e.raw.sent[count:])
    with control_scope(e.token):e.c.movej(Q,duration=.5)


@pytest.mark.parametrize('bad',[dict(experiment_id='different'),dict(target_kd=KD),
                               dict(observation_s=4),dict(observation_s=True)])
def test_unmatched_acceptance_is_rejected_without_gain_writes(completed,bad):
    e=completed;count=len(e.raw.sent)
    with pytest.raises((ValueError,RuntimeError)):accept(e,**bad)
    assert len(e.raw.sent)==count and e.c._holding_damping.locked
    assert not e.c.state()['motor_velocity_guard']['armed']


def test_incomplete_or_interrupted_trial_cannot_be_accepted(completed):
    e=completed
    e.c._holding_damping.record.pop('completed_transition')
    with pytest.raises(RuntimeError,match='completed'):accept(e)
    assert e.c._holding_damping.locked


@pytest.mark.parametrize('fault',['spike','silent','joint_drift','target','gain','writer','stop','lease'])
def test_interrupted_acceptance_keeps_recovery_lock(completed,witness,fault):
    e=completed;accept(e);e.tick(100)
    if fault=='spike':
        t=e.now[0]
        e.receiver.cache.update(0x255,struct.pack('>hhi',21,0,200),t+.001,t+.001)
        e.receiver.cache.update(0x255,struct.pack('>hhi',0,0,200),t+.002,t+.002)
    elif fault=='joint_drift':e.raw.q[1]+=.003
    elif fault=='target':e.b._nominal[1]+=.001
    elif fault=='gain':e.raw.driver['mit_target_kd'][4]+=.01
    elif fault=='writer':witness.valid=False
    elif fault=='stop':
        with control_scope(e.token):e.c.stop()
    elif fault=='lease':e.now[0]+=31
    e.tick(10 if fault=='silent' else 1200,refresh=fault!='silent')
    state=e.c.state()['holding_damping']
    assert state['requires_restore'] and not state['accepting'] and not state['active']
    record=json.loads(e.b.holding_damping_path().read_text())
    assert record['requires_restore'] and 'accepted' not in record
    assert e.raw.kd==WANTED


def test_acceptance_completion_persistence_failure_does_not_unlock(completed,monkeypatch):
    e=completed;accept(e)
    original=e.c._holding_damping._persist
    def persist(record):
        if 'accepted' in record:raise OSError('disk unavailable')
        return original(record)
    monkeypatch.setattr(e.c._holding_damping,'_persist',persist)
    e.tick(1200)
    assert e.c._holding_damping.locked and not e.c._holding_damping.active
    assert json.loads(e.b.holding_damping_path().read_text())['requires_restore']
    with control_scope(e.token),pytest.raises(RuntimeError,match='restore'):e.c.movej(Q)


def test_corrupt_accepted_evidence_is_not_loaded_as_clear(completed):
    e=completed;accept(e);e.tick(1200);path=e.b.holding_damping_path()
    record=json.loads(path.read_text());record['accepted']['kd'][4]+=.1;path.write_text(json.dumps(record))
    with pytest.raises(ValueError,match='accepted'):read_intent(path,e.c._holding_damping.identity())


def test_failed_acceptance_can_explicitly_restore_with_fresh_monitor(completed):
    e=completed;accept(e);e.tick(100)
    t=e.now[0]
    e.receiver.cache.update(0x255,struct.pack('>hhi',21,0,200),t+.001,t+.001)
    e.tick(10)
    assert e.c._holding_damping.locked and e.c.state()['motor_velocity_guard']['event']
    e.c.stop()
    token=e.c.acquire_control('acceptance-recovery',30)['token']
    with control_scope(token):e.c.holding_damping(restore=True)
    e.tick(1200)
    assert not e.c._holding_damping.locked and e.raw.kd==KD
    assert not e.c.state()['motor_velocity_guard']['armed']


@pytest.mark.parametrize('finished',[False,True])
def test_restart_preserves_completed_acceptance_or_requires_explicit_recovery(completed,finished):
    e=completed;accept(e);e.tick(1200 if finished else 20);e.c.close()
    restarted=build(e.b.holding_damping_path().parent,e.raw)
    try:
        assert restarted.c._holding_damping.locked is (not finished)
        assert not restarted.c._holding_damping.active
        assert restarted.c._holding_damping.status==('accepted' if finished else 'recovery_required')
        assert restarted.raw.kd==WANTED
    finally:restarted.c.close()


def test_acceptance_http_requires_lease_and_exact_request(completed):
    e=completed
    with TestClient(create_app(e.c)) as client:
        body=dict(experiment_id=e.c._holding_damping.record['id'],target_kp=KP,
                  target_kd=WANTED,native_identity=IDENTITY)
        path='/api/experimental/holding-gains/accept'
        assert client.post(path,json=body).status_code==409
        headers={'X-Control-Token':e.token}
        assert client.post(path,json=dict(body,target_kd=KD),headers=headers).status_code==409
        assert client.post(path,json=dict(body,unexpected=True),headers=headers).status_code==422
        assert client.post(path,json=body,headers=headers).status_code==200
        e.tick(1200)
        assert not e.c._holding_damping.locked


@pytest.mark.parametrize('kind',['declared_damping','stiffness','stiffness_reduction'])
def test_declared_gain_endpoints_can_be_accepted_without_logical_gain_fields(tmp_path,witness,kind):
    from test_holding_stiffness import StiffnessRaw
    e=build(tmp_path,StiffnessRaw())
    # This fixture checks candidate membership separately below, for all schemas.
    e.raw.path=None
    e.token=e.c.acquire_control('declared-acceptance',30)['token']
    kp=list(KP);kd=list(KD)
    try:
        with control_scope(e.token):
            if kind=='declared_damping':
                kd=list(WANTED)
                e.c.holding_damping(kd,native_identity=IDENTITY)
            elif kind=='stiffness':
                kp[4]+=.5
                e.c.holding_stiffness(kp,native_identity=IDENTITY)
            else:
                kp[4]-=.1
                e.c.holding_stiffness_reduction(kp,native_identity=IDENTITY)
        e.tick(1200)
        assert e.c._holding_damping.status=='held_requires_restore'
        accept(e,target_kp=kp,target_kd=kd)
        e.tick(1200)
        assert not e.c._holding_damping.locked
        record=read_intent(e.b.holding_damping_path(),e.c._holding_damping.identity())
        assert record['accepted']['kp']==kp and record['accepted']['kd']==kd
        assert all(dict(kp=v['kp'],kd=v['kd']) in record['gain_observation']['candidates'] for v in e.raw.sent)
    finally:e.c.close()
