"""Finite durable damping commands with a legacy native feedback fixture."""
import json

import pytest
from robot_application_toolkit.control_lease import control_scope

import piper_control.holding_damping as damping
import piper_control.backends.retained_gain_observation as observations
from piper_control.backends.motor_feedback import ZeroBandReconstructor
from test_holding_damping import Raw,make,KP,KD,Q,WANTED

IDENTITY=dict(pid=123456,start_ticks=987654,uid=1000,executable_sha256='a'*64)


class LegacyRaw(Raw):
    def __init__(self):
        super().__init__()
        self.driver['configuration'].update(adaptive_stiffness_b=.08,adaptive_stiffness_power=3.)
        self.driver['can_tx_frames']=100
        self.driver.pop('mit_target_kp');self.driver.pop('mit_target_kd')
        self.path=None

    def acknowledge(self):
        super().acknowledge()
        self.driver.pop('mit_target_kp');self.driver.pop('mit_target_kd')

    def observe_declared_gain_window(self,candidates,witness):
        matcher=observations.StaticGainMatcher(candidates);result=None
        for i in range(7):
            witness.check();self.driver['can_tx_frames']+=24
            result=matcher.feed(100.+i*.02,self.read())
        return result

    def command(self,q,dq=None,torque=None):
        if self.path is not None:
            record=json.loads(self.path.read_text())
            assert record['requires_restore'] and record['schema_version']==2
            assert any(v['kd']==self.kd for v in record['gain_observation']['candidates'])
        super().command(q,dq,torque)


@pytest.fixture
def witness(monkeypatch):
    class Witness:
        valid=True
        def __init__(self,identity):
            observations.validate_native_identity(identity)
            if identity!=IDENTITY:raise RuntimeError('Native writer identity mismatch')
            self.check()
        def check(self):
            if not self.valid:raise RuntimeError('Qualified native writer changed identity')
    monkeypatch.setattr(damping,'NativeGainWitness',Witness)
    monkeypatch.setattr(observations,'NativeGainWitness',Witness)
    return Witness


@pytest.fixture
def rig(tmp_path,witness):
    e=make(tmp_path,LegacyRaw());e.raw.path=e.b.holding_damping_path()
    try:yield e
    finally:e.c.close()


def begin(e):
    token=e.c.acquire_control('finite-damping',30)['token']
    with control_scope(token):e.c.holding_damping(WANTED,native_identity=IDENTITY)
    return token


def test_finite_out_and_return_publish_only_durably_declared_literal_commands(rig):
    e=rig;token=begin(e);record=json.loads(e.raw.path.read_text())
    assert len(record['gain_observation']['candidates'])==201 and not e.raw.sent
    e.tick(1200)
    assert e.raw.kd==WANTED and not e.c._holding_damping.active and e.c._holding_damping.locked
    assert e.c.state()['holding_damping']['gain_observation_source']=='declared_native_output'
    with control_scope(token):e.c.holding_damping(restore=True)
    e.raw.path=None  # Tick after confirmed restore legitimately sees completed metadata.
    e.tick(1200)
    assert e.raw.kd==KD and not e.c._holding_damping.locked
    assert not json.loads(e.b.holding_damping_path().read_text())['requires_restore']
    assert all(v['q']==Q and v['kp']==KP and v['dq']==[0.]*6 and v['torque']==[0.]*6 for v in e.raw.sent)
    declared=[v['kd'] for v in record['gain_observation']['candidates']]
    assert all(v['kd'] in declared for v in e.raw.sent)


def test_interrupted_return_reuses_saved_subset_after_restart(tmp_path,witness):
    e=make(tmp_path,LegacyRaw());begin(e);e.tick(160)
    held=list(e.raw.kd);record=json.loads(e.b.holding_damping_path().read_text());e.c.close()
    assert held not in (KD,WANTED)
    restarted=make(tmp_path,e.raw)
    try:
        assert restarted.c._holding_damping.locked and restarted.raw.kd==held
        restarted.tick(20);assert restarted.raw.kd==held
        token=restarted.c.acquire_control('recover-finite',30)['token']
        with control_scope(token):restarted.c.holding_damping(restore=True)
        restarted.tick(1200)
        assert restarted.raw.kd==KD and not restarted.c._holding_damping.locked
        assert all(v['kd'] in [g['kd'] for g in record['gain_observation']['candidates']] for v in restarted.raw.sent)
    finally:restarted.c.close()


@pytest.mark.parametrize('fault',['writer','unknown_gain','unknown_stiffness','configuration','missing_output','competing'])
def test_runtime_evidence_loss_freezes_before_the_next_increment(rig,witness,fault):
    e=rig;begin(e);e.tick(20);before=list(e.raw.kd);count=len(e.raw.sent)
    if fault=='writer':witness.valid=False
    elif fault=='unknown_gain':e.raw.driver['applied_kd'][4]+=.0003
    elif fault=='unknown_stiffness':e.raw.driver['applied_kp'][4]+=.01
    elif fault=='configuration':e.raw.driver['configuration']['adaptive_stiffness_b']=.1
    elif fault=='missing_output':e.raw.driver['applied_kd']=None
    elif fault=='competing':e.raw.exclusive=False
    e.tick(20)
    assert e.raw.kd==before and len(e.raw.sent)==count
    assert e.c._holding_damping.locked and not e.c._holding_damping.active and e.c._error


@pytest.mark.parametrize('damage',['candidate','truncated','original','identity','kind','schema'])
def test_corrupt_finite_intent_stays_locked_and_never_uses_an_inferred_fallback(tmp_path,witness,damage):
    e=make(tmp_path,LegacyRaw());begin(e);path=e.b.holding_damping_path();e.c.close()
    value=json.loads(path.read_text());book=value['gain_observation']
    if damage=='candidate':book['candidates'][5]['kd'][0]+=.001
    elif damage=='truncated':book['candidates'].pop()
    elif damage=='original':value['original_kd'][4]+=.001
    elif damage=='identity':book['native_identity'].pop('start_ticks')
    elif damage=='kind':book['kind']='unknown'
    elif damage=='schema':value['schema_version']=1
    path.write_text(json.dumps(value));e=make(tmp_path,LegacyRaw())
    try:
        assert e.c.state()['holding_damping']['requires_restore']
        e.tick();assert not e.raw.sent and e.c._error
    finally:e.c.close()


def test_native_identity_is_explicit_and_never_enables_automatic_legacy_fallback(rig):
    e=rig;token=e.c.acquire_control('inspect',30)['token']
    with control_scope(token),pytest.raises(RuntimeError,match='logical gain feedback'):
        e.c.holding_damping(WANTED)
    assert not e.raw.sent and not e.b.holding_damping_path().exists()


def test_inactive_reconstruction_uses_only_raw_feedback_with_full_envelope_clearance(tmp_path):
    e=make(tmp_path);e.b._reconstruction=ZeroBandReconstructor(.005)
    try:
        token=e.c.acquire_control('raw-hold',30)['token']
        with control_scope(token):e.c.holding_damping(WANTED)
        e.tick(10);assert e.raw.kd!=KD
        held=list(e.raw.kd);e.raw.q[0]=.015
        e.tick();assert e.raw.kd==held and not e.c._holding_damping.active
        assert 'reconstruction band' in e.c._error
    finally:e.c.close()


def test_failed_publication_recovers_only_a_literal_candidate(rig,monkeypatch):
    e=rig;begin(e);original=e.raw.command
    def fail(*args,**kwargs):
        if e.raw.kd!=KD:raise OSError('injected publish outcome unknown')
        return original(*args,**kwargs)
    monkeypatch.setattr(e.raw,'command',fail);e.tick(10);held=list(e.raw.kd)
    assert held!=KD and e.c.state()['holding_damping']['acknowledgement_pending']
    monkeypatch.setattr(e.raw,'command',original);e.tick(10)
    assert e.raw.kd==held and e.c.state()['holding_damping']['confirmed_kd']==held
