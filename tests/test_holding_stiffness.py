"""Bounded native stiffness transactions; injected telemetry, never physical IO."""
import copy
import json
import math
import struct

import pytest
from fastapi.testclient import TestClient
from robot_application_toolkit.control_lease import control_scope

from piper_control.backends.motor_feedback import EncoderCache
from piper_control.backends.retained_gain_observation import stiffness_candidates
from piper_control.server import create_app
from test_declared_holding_damping import IDENTITY, LegacyRaw, witness
from test_holding_damping import Raw, make, KP, KD, Q

TARGET = KP[:4]+[4.5]+KP[5:]


class StiffnessRaw(LegacyRaw):
    def command(self,q,dq=None,torque=None):
        if self.path is not None:
            record=json.loads(self.path.read_text())
            if record['requires_restore']:
                assert record['schema_version'] in (3,4)
                assert dict(kp=self.kp,kd=self.kd) in record['gain_observation']['candidates']
        Raw.command(self,q,dq,torque)


class GuardedReceiver:
    def __init__(self,now,raw):
        self.now,self.raw=now,raw
        self.cache=EncoderCache()
        self.refresh()

    def refresh(self):
        t=self.now[0]
        for i in range(6):
            self.cache.update(0x251+i,struct.pack('>hhi',round(self.raw.velocity[i]*1000),0,
                                               round(self.raw.q[i]*1000)),t,t)
        for i in range(3):
            self.cache.update(0x2a5+i,struct.pack('>ii',*[round(math.degrees(q)*1000)
                                                       for q in self.raw.q[2*i:2*i+2]]),t,t)

    def sample(self):return self.cache.sample(self.now[0])
    def configure_velocity_guard(self,limit):
        if limit is not None:self.sample().validate(.03)
        self.cache.velocity_guard.configure(limit,self.now[0],self.cache.stamps[:6],self.cache.velocity)
    def velocity_guard_status(self):return self.cache.velocity_guard.snapshot(self.now[0])
    def close(self):pass


def build(tmp_path,raw=None):
    e=make(tmp_path,raw or StiffnessRaw())
    e.raw.path=e.b.holding_damping_path()
    e.receiver=GuardedReceiver(e.now,e.raw)
    e.b.receiver=e.receiver
    def tick(n=1,dt=.005,refresh=True):
        for _ in range(n):
            e.now[0]=math.nextafter(e.now[0]+dt, math.inf)
            if refresh:e.receiver.refresh()
            e.c._tick(e.now[0],dt)
    e.tick=tick
    return e


@pytest.fixture
def rig(tmp_path,witness):
    e=build(tmp_path)
    try:yield e
    finally:e.c.close()


def begin(e):
    token=e.c.acquire_control('stiffness-test',30)['token']
    with control_scope(token):e.c.holding_stiffness(TARGET,native_identity=IDENTITY)
    return token


def test_finite_out_return_uses_durable_pairs_and_preserves_every_hold_coordinate(rig):
    e=rig
    before=(copy.deepcopy(e.c.frames()),list(e.b.mapper.offset),list(e.b.integral.bias))
    token=begin(e)
    record=json.loads(e.raw.path.read_text())
    assert record['schema_version']==3 and record['motor_velocity_limit']==.02
    assert record['kp']==KP and record['original_kd']==KD and not e.raw.sent
    assert e.c.state()['motor_velocity_guard']['armed']
    e.tick(1200)
    assert e.raw.kp==TARGET and e.raw.kd==KD
    state=e.c.state()['holding_damping']
    assert not state['active'] and state['requires_restore'] and state['confirmed_kp']==TARGET
    with control_scope(token):e.c.holding_damping(restore=True)
    e.tick(1200)
    assert e.raw.kp==KP and e.raw.kd==KD and not e.c._holding_damping.locked
    assert not e.c.state()['motor_velocity_guard']['armed']
    assert (e.c.frames(),list(e.b.mapper.offset),list(e.b.integral.bias))==before
    assert not json.loads(e.raw.path.read_text())['requires_restore']
    assert all(v['q']==Q and v['kd']==KD and v['dq']==[0.]*6 and v['torque']==[0.]*6 for v in e.raw.sent)
    assert all(dict(kp=v['kp'],kd=v['kd']) in record['gain_observation']['candidates'] for v in e.raw.sent)


def test_short_between_tick_velocity_spike_freezes_gain_and_requires_explicit_restore(rig):
    e=rig;token=begin(e);e.tick(100);held=list(e.raw.kp)
    t=e.now[0]
    e.receiver.cache.update(0x255,struct.pack('>hhi',21,0,200),t+.001,t+.001)
    e.receiver.cache.update(0x255,struct.pack('>hhi',0,0,200),t+.002,t+.002)
    e.tick(20)
    state=e.c.state()
    assert state['mode']=='fault' and state['motor_velocity_guard']['event']['velocity_rad_s']==.021
    assert e.raw.kp==held and not e.c._holding_damping.active and e.c._holding_damping.locked
    assert all(x['q']==Q for x in e.raw.sent)
    e.c.stop()
    token=e.c.acquire_control('explicit-stiffness-recovery',30)['token']
    with control_scope(token):
        with pytest.raises(RuntimeError):e.c.movej(Q)
        e.c.holding_damping(restore=True)
    e.tick(1200)
    assert e.raw.kp==KP and not e.c._holding_damping.locked
    assert not e.c.state()['motor_velocity_guard']['armed']


def test_pending_ack_and_stop_do_not_advance_the_next_declared_gain(rig):
    e=rig;token=begin(e);e.tick(5)
    e.raw.auto_ack=False;e.tick(5)
    held=list(e.raw.kp)
    assert e.c._holding_damping.pending_since is not None
    e.tick(10)
    assert e.raw.kp==held and e.c._holding_damping.active
    e.c.stop();e.tick(30)
    assert e.raw.kp==held and e.c._holding_damping.locked
    token=e.c.acquire_control('recover-ack',30)['token']
    with control_scope(token),pytest.raises(RuntimeError,match='confirmed'):
        e.c.holding_damping(restore=True)
    e.raw.acknowledge();e.raw.auto_ack=True
    with control_scope(token):e.c.holding_damping(restore=True)
    e.tick(1200);assert e.raw.kp==KP and not e.c._holding_damping.locked


def test_restart_keeps_retained_stiffness_and_restores_saved_subset(tmp_path,witness):
    e=build(tmp_path);begin(e);e.tick(100);held=list(e.raw.kp)
    assert held not in (KP,TARGET)
    e.c.close()
    restarted=build(tmp_path,e.raw)
    try:
        assert restarted.c._holding_damping.locked and restarted.raw.kp==held
        assert not restarted.c.state()['motor_velocity_guard']['armed']
        restarted.tick(20);assert restarted.raw.kp==held
        token=restarted.c.acquire_control('restart-recovery',30)['token']
        with control_scope(token):restarted.c.holding_damping(restore=True)
        restarted.tick(1200)
        assert restarted.raw.kp==KP and not restarted.c._holding_damping.locked
    finally:restarted.c.close()


@pytest.mark.parametrize('bad', ['decrease','too_large','too_fast','nonfinite','unchanged'])
def test_unbounded_or_ambiguous_stiffness_commands_are_rejected(bad):
    target=list(TARGET);duration=4.
    if bad=='decrease':target[4]=2.
    if bad=='too_large':target[4]=6.
    if bad=='too_fast':duration=2.
    if bad=='nonfinite':target[4]=float('nan')
    if bad=='unchanged':target=list(KP)
    with pytest.raises(ValueError):stiffness_candidates(KP,KD,target,duration)


@pytest.mark.parametrize('damage',['schema','guard','candidate','target','original'])
def test_invalid_stiffness_intent_remains_locked_after_restart(tmp_path,witness,damage):
    e=build(tmp_path);begin(e);e.tick(10);e.c.close()
    path=e.b.holding_damping_path();record=json.loads(path.read_text())
    if damage=='schema':record['schema_version']=2
    if damage=='guard':record['motor_velocity_limit']=.2
    if damage=='candidate':record['gain_observation']['candidates'][5]['kp'][4]+=.001
    if damage=='target':record['gain_observation']['target_kp'][4]+=1.
    if damage=='original':record['kp'][4]+=.01
    path.write_text(json.dumps(record))
    e=build(tmp_path,e.raw)
    try:
        count=len(e.raw.sent);e.tick(5)
        assert e.c._holding_damping.locked and not e.c._holding_damping.active
        assert len(e.raw.sent)==count and e.c._error
    finally:e.c.close()


def test_disabled_reset_requires_hardware_confirmation_and_restores_original_gains(rig):
    e=rig;token=begin(e);e.tick(20);e.c.stop()
    token=e.c.acquire_control('disabled-recovery',30)['token']
    with control_scope(token),pytest.raises(RuntimeError,match='disabled'):
        e.c.holding_damping(restore=True,disabled_reset=True)
    e.raw.enabled=False
    with control_scope(token):e.c.holding_damping(restore=True,disabled_reset=True)
    assert e.raw.kp==KP and e.raw.kd==KD and not e.c._holding_damping.locked
    assert not e.c.state()['motor_velocity_guard']['armed']


def test_stiffness_http_requires_identity_and_lease_and_recovers_explicitly(rig):
    e=rig
    client=TestClient(create_app(e.c))
    try:
        body=dict(target_kp=TARGET,native_identity=IDENTITY)
        assert client.post('/api/experimental/holding-stiffness',json=body).status_code==409
        token=e.c.acquire_control('http-stiffness',30)['token']
        headers={'X-Control-Token':token}
        for invalid in (dict(target_kp=TARGET),dict(body,target_kp=TARGET[:5]),dict(body,kd=KD)):
            assert client.post('/api/experimental/holding-stiffness',json=invalid,headers=headers).status_code==422
        assert client.post('/api/experimental/holding-stiffness',json=body,headers=headers).status_code==200
        e.tick(50);held=list(e.raw.kp)
        assert client.post('/api/stop').status_code==200
        e.tick(20);assert e.raw.kp==held
        assert client.post('/api/experimental/holding-damping/restore',json={},headers=headers).status_code==409
        token=e.c.acquire_control('http-explicit-recovery',30)['token']
        assert client.post('/api/experimental/holding-damping/restore',json={},
                           headers={'X-Control-Token':token}).status_code==200
        e.tick(1200)
        assert e.raw.kp==KP and not e.c._holding_damping.locked
    finally:client.close()


def test_monitor_arming_failure_leaves_durable_recovery_without_gain_write(rig,monkeypatch):
    e=rig;original=e.receiver.configure_velocity_guard
    def fail(limit):raise OSError('injected arming failure')
    monkeypatch.setattr(e.receiver,'configure_velocity_guard',fail)
    with pytest.raises(OSError,match='arming'):begin(e)
    assert e.c._holding_damping.locked and not e.c._holding_damping.active
    assert json.loads(e.raw.path.read_text())['requires_restore']
    assert e.raw.kp==KP and not e.raw.sent
    monkeypatch.setattr(e.receiver,'configure_velocity_guard',original)
    e.c.stop()
    token=e.c.acquire_control('recover-arming',30)['token']
    with control_scope(token):e.c.holding_damping(restore=True)
    e.tick(10)
    assert not e.c._holding_damping.locked and e.raw.kp==KP


def test_missing_received_frames_freeze_stiffness_before_next_increment(rig):
    e=rig;begin(e);e.tick(100);held=list(e.raw.kp)
    e.tick(1,dt=.031,refresh=False)
    e.tick(12,refresh=False)
    assert e.raw.kp==held and not e.c._holding_damping.active and e.c._holding_damping.locked
    assert e.c.state()['motor_velocity_guard']['event'] is not None


def test_gain_pair_is_validated_before_any_local_replacement(rig):
    e=rig;begin(e);e.tick(5);before=(list(e.raw.kp),list(e.raw.kd),len(e.raw.sent))
    with pytest.raises(ValueError):e.b.command_holding_damping([0.]*6,kp_values=TARGET)
    assert (e.raw.kp,e.raw.kd,len(e.raw.sent))==before


def test_lease_expiry_keeps_stiffness_and_durable_recovery(rig):
    e=rig;begin(e);e.tick(40);held=list(e.raw.kp)
    e.c.control_lease._deadline=e.now[0]
    e.tick(30)
    assert e.raw.kp==held and not e.c._holding_damping.active and e.c._holding_damping.locked
    assert json.loads(e.raw.path.read_text())['requires_restore']
