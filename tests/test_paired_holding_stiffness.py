"""Leased paired publication with injected native retention and failure points."""
import copy
import json
import math
import struct

import pytest
from fastapi.testclient import TestClient
from robot_application_toolkit.control_lease import control_scope

from piper_control.backends.load_preserving_stiffness import encode_supported_hold
from piper_control.backends.paired_hold_checkpoint import identify_pair
from piper_control.holding_damping import read_intent
from piper_control.server import create_app
from test_declared_holding_damping import IDENTITY, witness as original_witness
from test_holding_damping import Raw, make
from test_holding_stiffness import GuardedReceiver
from test_load_preserving_stiffness import basis

EFFORT = [2.,7.,7.,3.,1.,1.]


@pytest.fixture
def witness(original_witness,monkeypatch):
    import piper_control.backends.paired_hold_backend as backend
    monkeypatch.setattr(backend,'NativeGainWitness',original_witness)
    return original_witness


class PairedRaw(Raw):
    def __init__(self):
        super().__init__()
        values=basis()
        self.q=list(values['motor_positions']);self.kp=values['kp'];self.kd=values['kd']
        self.initial_target=list(values['actuator'])
        self.driver.update(mit_target=list(self.initial_target),gravity_torque=values['gravity'],
                           s_a_applied=0.,can_tx_frames=100)
        self.driver['configuration'].update(s_a=0.,adaptive_stiffness_b=.08,adaptive_stiffness_power=3.)
        self.path=None;self.publication_failure=None;self.last_command=None
        self.acknowledge()

    def acknowledge(self):
        self.driver.update(mit_target_kp=list(self.kp),mit_target_kd=list(self.kd),
                           applied_kp=list(self.kp),applied_kd=list(self.kd))

    def command(self,q,dq=None,torque=None):
        if self.path and self.path.exists():
            record=json.loads(self.path.read_text())
            if record.get('schema_version')==7 and record['requires_restore']:
                identify_pair(record['paired_checkpoints'],self.kp,self.kd,q)
        if self.publication_failure=='before':raise RuntimeError('injected before native publication')
        self.last_command=(list(q),list(self.kp),list(self.kd))
        super().command(q,dq,torque)
        if self.publication_failure=='after':raise RuntimeError('injected after native publication')


def build(tmp_path,raw=None,capture=True):
    e=make(tmp_path,raw or PairedRaw(),tracking_settings={'coordinate_mapping':{'learning_enabled':False}})
    e.raw.path=e.b.holding_damping_path()
    e.receiver=GuardedReceiver(e.now,e.raw);e.b.receiver=e.receiver
    def tick(n=1,dt=.01,refresh=True):
        for _ in range(n):
            e.now[0]=math.nextafter(e.now[0]+dt, math.inf)
            e.raw.driver['can_tx_frames']+=6
            if refresh:e.receiver.refresh()
            e.c._tick(e.now[0],dt)
    e.tick=tick
    if capture:
        token=e.c.acquire_control('capture',30)['token']
        with control_scope(token):
            e.c.hold_reference('capture',IDENTITY,e.b._actuator)
            e.c.release_control()
    return e


@pytest.fixture
def rig(tmp_path,witness):
    e=build(tmp_path)
    try:yield e
    finally:
        # Restore only injected telemetry faults for fixture shutdown.
        e.raw.age=.001;e.raw.driver['can_tx_confirmation']['failed']=False
        e.c.close()


def begin(e,**kwargs):
    token=e.c.acquire_control('paired-test',30)['token']
    target=list(e.raw.kp);target[2]=16.5
    frames=encode_supported_hold(e.raw.kp,e.raw.kd,e.b._actuator,e.raw.driver['gravity_torque'])
    with control_scope(token):result=e.c.paired_holding_stiffness(target,IDENTITY,EFFORT,frames,**kwargs)
    return token,result,target


def recover(e,result,target,restore=False):
    token=e.c.acquire_control('paired-recovery',30)['token']
    with control_scope(token):
        e.c.paired_holding_stiffness(target,IDENTITY,EFFORT,resume_id=result['id'],restore=restore)
    return token


def test_atomic_pairs_preserve_measurements_and_require_acceptance(rig):
    e=rig;before=e.b.paired_hold_checkpoint();positions=list(e.raw.q)
    token,result,target=begin(e)
    assert not e.raw.sent
    e.tick(95);assert e.raw.kp==basis()['kp'] and not e.raw.sent
    e.tick(600)
    state=e.c.state()['holding_damping']
    assert not state['active'] and state['requires_restore'] and state['error'] is None
    assert e.raw.kp==target and e.b._actuator!=before['actuator_target']
    assert e.raw.q==positions and e.c._q.tolist()==before['nominal_target']
    assert list(e.b.mapper.offset)==before['offset'] and list(e.b.integral.bias)==before['tracking_bias']
    assert all(c['dq']==c['torque']==[0.]*6 for c in e.raw.sent)
    assert len(e.raw.sent)==200
    with control_scope(token):e.c.holding_gains_accept(result['id'],target,e.raw.kd,IDENTITY)
    e.tick(550)
    assert e.c.state()['holding_damping']['status']=='accepted'
    assert not e.c.state()['motor_velocity_guard']['armed']
    assert not read_intent(e.raw.path,e.c._holding_damping.identity())['requires_restore']


@pytest.mark.parametrize('fault', [None, 'speed'])
def test_paired_hold_after_bounded_adoption_uses_its_own_monitor(rig, fault):
    from test_bounded_derating_adoption import window

    e = rig
    e.token = e.c.acquire_control('prior-bounded-adoption', 30)['token']
    kd = list(e.raw.kd)
    kd[3] -= .1
    with control_scope(e.token):
        previous = e.c.derate_holding_damping(kd, IDENTITY, EFFORT, duration_s=2.)
    e.tick(800)
    with control_scope(e.token):
        e.c.holding_derating_adopt(previous['id'], e.raw.kp, kd, IDENTITY)
    window(e, 301)
    assert e.c.state()['holding_damping']['status'] == 'adopted_bounded_hold'
    with control_scope(e.token):
        e.c.release_control()

    token, result, target = begin(e)
    assert e.c.state()['motor_velocity_guard']['limit_rad_s'] == .02
    e.tick(650)
    assert e.c.state()['holding_damping']['status'] == 'held_requires_restore'
    with control_scope(token):
        e.c.holding_gains_accept(result['id'], target, kd, IDENTITY)
    if fault == 'speed':
        e.raw.velocity[2] = .025  # Below the previous .18 bound, above this .02 bound.
        e.tick(2)
        state = e.c.state()
        assert state['holding_damping']['requires_restore']
        assert state['holding_damping']['status'] != 'accepted'
        assert state['motor_velocity_guard']['event'] is not None
    else:
        e.tick(550)
        assert e.c.state()['holding_damping']['status'] == 'accepted'
        assert not e.c.state()['motor_velocity_guard']['armed']


def test_explicit_reverse_returns_the_whole_pair_and_original_checkpoint(rig):
    e=rig;before=e.b.paired_hold_checkpoint()
    token,result,target=begin(e);e.tick(650);e.c.stop()
    recover(e,result,target,restore=True);e.tick(650)
    assert e.raw.kp==basis()['kp']
    assert e.b.paired_hold_checkpoint()==before
    assert e.c.state()['holding_damping']['status']=='restored'
    assert not e.c.state()['holding_damping']['requires_restore']


@pytest.mark.parametrize('boundary',['stop','release','expiry'])
def test_stop_never_advances_or_retries_and_only_explicit_recovery_resumes(rig,boundary):
    e=rig;token,result,target=begin(e);e.tick(180)
    assert basis()['kp'][2]<e.raw.kp[2]<16.5
    held=(list(e.raw.kp),list(e.b._actuator));sent=len(e.raw.sent)
    if boundary=='stop':e.c.stop()
    elif boundary=='release':
        with control_scope(token):e.c.release_control()
    else:e.now[0]+=31
    e.tick(20)
    assert not e.c._holding_damping.active and e.c._holding_damping.locked
    assert (e.raw.kp,e.b._actuator)==held and len(e.raw.sent)==sent
    recover(e,result,target);e.tick(650)
    assert e.raw.kp==target and not e.c._holding_damping.active


@pytest.mark.parametrize('fault',['position','speed','effort','mapping','integral','reference','frames','identity','configuration','can','stale','feedback_gap'])
def test_runtime_faults_freeze_before_next_pair(rig,witness,fault):
    e=rig;token,result,target=begin(e);e.tick(180);sent=len(e.raw.sent)
    if fault=='position':e.raw.q[2]+=.0025
    elif fault=='speed':e.raw.velocity[2]=.021
    elif fault=='effort':e.raw.efforts[2]+=.31
    elif fault=='mapping':e.b.mapper.offset=tuple([.001]*6)
    elif fault=='integral':e.b.integral.bias=tuple([.001]*6)
    elif fault=='reference':e.b._hold_reference_revision+=1
    elif fault=='frames':e.c._frame_revision+=1
    elif fault=='identity':witness.valid=False
    elif fault=='configuration':e.raw.driver['configuration']['s_a']=1.
    elif fault=='can':e.raw.driver['can_tx_confirmation']['failed']=True
    elif fault=='stale':e.raw.age=.06
    e.tick(8 if fault=='feedback_gap' else 20,refresh=fault!='feedback_gap')
    assert not e.c._holding_damping.active and e.c._holding_damping.locked
    if fault!='feedback_gap':assert len(e.raw.sent)==sent
    else:assert len(e.raw.sent)<=sent+1
    with control_scope(token),pytest.raises(RuntimeError):e.c.movej(e.raw.q)


@pytest.mark.parametrize('phase',['before','after'])
def test_ambiguous_publication_keeps_finite_intent_and_resume_adopts_actual_pair(rig,phase):
    e=rig;token,result,target=begin(e);e.tick(180)
    e.raw.publication_failure=phase;e.tick(4)
    assert not e.c._holding_damping.active
    retained=copy.deepcopy(e.raw.driver);sent=len(e.raw.sent)
    e.tick(10)
    assert len(e.raw.sent)==sent and e.raw.driver['mit_target']==retained['mit_target']
    e.c.stop();e.raw.publication_failure=None
    recover(e,result,target);e.tick(650)
    assert e.raw.kp==target and e.c._holding_damping.error is None


def test_delayed_native_ack_never_sends_a_mixed_pair_or_accumulates_candidates(rig):
    e=rig;token,result,target=begin(e);e.tick(170)
    e.raw.auto_ack=False;e.tick(4);sent=len(e.raw.sent)
    e.tick(5)
    assert len(e.raw.sent)==sent and e.c._holding_damping.active
    q,kp,kd=e.raw.last_command
    e.raw.driver.update(mit_target=q,mit_target_kp=kp,mit_target_kd=kd,applied_kp=kp,applied_kd=kd)
    e.raw.auto_ack=True;e.tick(650)
    assert e.raw.kp==target and e.c._holding_damping.error is None


@pytest.mark.parametrize('saved_index,native_index',[(0,170),(170,0),(100,170),(170,100)])
def test_tracking_constructor_reconciles_checkpoint_to_native_without_publication(tmp_path,witness,saved_index,native_index):
    e=build(tmp_path);token,result,target=begin(e);e.tick(180)
    record=json.loads(e.raw.path.read_text());pairs=record['paired_checkpoints']['candidates']
    e.c.close()
    (tmp_path/'tracking.json').write_text(json.dumps(pairs[saved_index]['checkpoint']))
    row=pairs[native_index];raw=e.raw
    raw.kp=list(row['kp']);raw.kd=list(row['kd']);raw.initial_target=row['checkpoint']['actuator_target']
    raw.driver.update(mit_target=list(raw.initial_target));raw.acknowledge()
    before=len(raw.sent)
    restarted=build(tmp_path,raw,capture=False)
    try:
        assert len(raw.sent)==before
        assert restarted.b.paired_hold_checkpoint()==row['checkpoint']
        assert restarted.c._holding_damping.locked and not restarted.c._holding_damping.active
        recover(restarted,result,target);restarted.tick(650)
        assert restarted.raw.kp==target and restarted.c._holding_damping.error is None
    finally:restarted.c.close()


@pytest.mark.parametrize('phase',['before','after'])
def test_closing_ambiguous_publication_sends_no_retry_and_restart_selects_native(tmp_path,witness,phase):
    e=build(tmp_path);token,result,target=begin(e);e.tick(180)
    e.raw.publication_failure=phase;e.tick(4)
    observed=copy.deepcopy(e.raw.driver);sent=len(e.raw.sent)
    e.c.close()
    assert len(e.raw.sent)==sent and e.raw.driver['mit_target']==observed['mit_target']
    raw=e.raw;raw.publication_failure=None;raw.initial_target=list(observed['mit_target'])
    raw.kp=list(observed['mit_target_kp']);raw.kd=list(observed['mit_target_kd'])
    restarted=build(tmp_path,raw,capture=False)
    try:
        assert len(raw.sent)==sent and restarted.b._actuator==observed['mit_target']
        recover(restarted,result,target);restarted.tick(650)
        assert restarted.raw.kp==target and restarted.c._holding_damping.error is None
    finally:restarted.c.close()


def test_intent_persistence_failure_prevents_all_pair_publication(rig,monkeypatch):
    e=rig
    monkeypatch.setattr(e.c._holding_damping,'_persist',lambda record:(_ for _ in ()).throw(OSError('disk full')))
    with pytest.raises(OSError,match='disk full'):begin(e)
    assert not e.raw.sent and e.raw.kp==basis()['kp']


def test_endpoint_checkpoint_flush_failure_keeps_lock_and_does_not_accept(rig,monkeypatch):
    e=rig;token,result,target=begin(e);e.tick(200)
    original=e.b.flush_paired_checkpoint
    monkeypatch.setattr(e.b,'flush_paired_checkpoint',lambda:(_ for _ in ()).throw(OSError('checkpoint fsync')))
    e.tick(650)
    assert e.raw.kp==target and e.c._holding_damping.locked and e.c._holding_damping.error
    assert 'completed_transition' not in json.loads(e.raw.path.read_text())
    with control_scope(token),pytest.raises((OSError,RuntimeError)):
        e.c.holding_gains_accept(result['id'],target,e.raw.kd,IDENTITY)
    monkeypatch.setattr(e.b,'flush_paired_checkpoint',original)


def test_http_pair_contract_requires_lease_and_strict_frames(rig):
    e=rig;client=TestClient(create_app(e.c))
    payload=dict(target_kp=basis()['target_kp'],native_identity=IDENTITY,effort_limits=EFFORT)
    assert client.post('/api/experimental/holding-stiffness/paired',json=payload).status_code==409
    payload['reference_frames']=[dict(can_id=0x15a+i,data=list(range(8))) for i in range(6)]
    payload['reference_frames'][0]['data'][0]=True
    assert client.post('/api/experimental/holding-stiffness/paired',json=payload).status_code==422
    payload['reference_frames'][0]['data'][0]=0;payload['restore']=1
    assert client.post('/api/experimental/holding-stiffness/paired',json=payload).status_code==422
    payload['restore']=False;payload['target_kp'][2]=True
    assert client.post('/api/experimental/holding-stiffness/paired',json=payload).status_code==422
    assert not e.raw.sent


def test_between_tick_speed_spike_latches_even_when_latest_velocity_is_zero(rig):
    e=rig;token,result,target=begin(e);e.tick(180);sent=len(e.raw.sent)
    stamp=e.now[0]
    e.receiver.cache.update(0x253,struct.pack('>hhi',21,0,-600),stamp+.001,stamp+.001)
    e.receiver.cache.update(0x253,struct.pack('>hhi',0,0,-600),stamp+.002,stamp+.002)
    e.tick(5)
    assert len(e.raw.sent)==sent and not e.c._holding_damping.active
    assert e.c.state()['motor_velocity_guard']['event']['velocity_rad_s']==.021


@pytest.mark.parametrize('fault',['missing_checkpoint','foreign_checkpoint','cross_pair'])
def test_startup_rejects_unreconcilable_pair_without_any_publication(tmp_path,witness,fault):
    e=build(tmp_path);token,result,target=begin(e);e.tick(180)
    record=json.loads(e.raw.path.read_text());pairs=record['paired_checkpoints']['candidates']
    e.c.close();raw=e.raw;row=pairs[170]
    raw.kp=list(row['kp']);raw.kd=list(row['kd']);raw.initial_target=row['checkpoint']['actuator_target']
    if fault=='cross_pair':raw.initial_target=list(pairs[0]['checkpoint']['actuator_target'])
    raw.driver.update(mit_target=list(raw.initial_target));raw.acknowledge()
    path=tmp_path/'tracking.json'
    if fault=='missing_checkpoint':path.unlink()
    elif fault=='foreign_checkpoint':
        saved=json.loads(path.read_text());saved['hold_reference_context']['unrelated']=True
        path.write_text(json.dumps(saved))
    sent=len(raw.sent)
    with pytest.raises(RuntimeError,match='recovery failed'):build(tmp_path,raw,capture=False)
    assert len(raw.sent)==sent


def test_planning_cannot_commit_intent_with_a_lease_that_has_become_too_short(rig,monkeypatch):
    import piper_control.paired_holding_stiffness as paired
    e=rig;original=paired.prepare_checkpoint_set
    def delayed(*args,**kwargs):
        value=original(*args,**kwargs)
        e.c.control_lease._deadline=e.now[0]+1.
        return value
    monkeypatch.setattr(paired,'prepare_checkpoint_set',delayed)
    with pytest.raises(RuntimeError,match='Renew the lease'):begin(e)
    assert not e.raw.sent and not e.raw.path.exists()


@pytest.mark.parametrize('action',['settings','reference','freedrive'])
def test_paired_lock_blocks_other_mutations_by_the_same_owner(rig,action):
    e=rig;token,result,target=begin(e)
    calls=dict(settings=lambda:e.c.configure_settings({'integral.rate':.001}),
               reference=lambda:e.c.hold_reference('clear',IDENTITY,e.b._actuator),
               freedrive=lambda:e.c.freedrive(True))
    with control_scope(token),pytest.raises(RuntimeError):calls[action]()
    assert not e.raw.sent and e.c._holding_damping.locked


def test_baseline_uses_time_after_planning_lock_instead_of_old_scheduler_time(rig):
    e=rig;begin(e)
    e.now[0]+=.01;e.receiver.refresh();e.raw.driver['can_tx_frames']+=6
    e.c._holding_damping.tick(e.now[0]-10.)
    assert e.c._holding_damping.baseline_started==e.now[0]
    assert e.c._holding_damping.status=='observing_paired_baseline' and not e.raw.sent
