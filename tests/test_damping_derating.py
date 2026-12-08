"""Oscillating frozen-hold recovery with injected telemetry, never hardware IO."""
import copy
import json

import pytest
from fastapi.testclient import TestClient
from robot_application_toolkit.control_lease import control_scope

from piper_control.damping_derating import derating_candidates
from piper_control.holding_damping import read_intent
from piper_control.server import create_app
from test_declared_holding_damping import IDENTITY, witness as witness
from test_holding_damping import Raw, Q
from test_holding_stiffness import build

KD=[4.,8.,10.,6.,.3,.01]
TARGET=KD[:3]+[.53]+KD[4:]
EFFORT=[2.,7.,7.,3.,1.,1.]


class DeratingRaw(Raw):
    def __init__(self):
        super().__init__()
        self.kd=list(KD)
        self.driver['configuration'].update(adaptive_stiffness_b=.08,adaptive_stiffness_power=3.)
        self.driver.update(s_a_applied=0.,can_tx_frames=100)
        self.path=None
        self.last_checked_gain=None
        self.acknowledge()

    def read(self):
        value=super().read()
        value['extra']['driver_pid']=IDENTITY['pid']
        return value

    def acknowledge(self):
        self.driver.update(mit_target_kp=list(self.kp),mit_target_kd=list(self.kd),
                           applied_kp=list(self.kp),applied_kd=list(self.kd))

    def command(self,q,dq=None,torque=None):
        if self.path is not None and self.path.exists() and self.kd!=self.last_checked_gain:
            record=json.loads(self.path.read_text())
            self.last_checked_gain=list(self.kd)
            if record['requires_restore'] and record['schema_version'] in (5,6,10):
                assert dict(kp=self.kp,kd=self.kd) in record['gain_observation']['candidates']
        super().command(q,dq,torque)
        self.driver['can_tx_frames']+=6


@pytest.fixture
def rig(tmp_path,witness):
    e=build(tmp_path,DeratingRaw())
    e.raw.velocity[3]=.4
    e.receiver.refresh()
    try:yield e
    finally:e.c.close()


def begin(e,**kwargs):
    token=e.c.acquire_control('derating-test',30)['token']
    with control_scope(token):
        result=e.c.derate_holding_damping(TARGET,IDENTITY,EFFORT,**kwargs)
    return token,result


def run(e,token,seconds):
    for _ in range(round(seconds/.01)):
        with control_scope(token):e.c.renew_control(30)
        e.tick(dt=.01)


def test_downward_only_durable_sequence_preserves_target_then_requires_stationary_acceptance(rig):
    e=rig;before=(e.c.frames(),list(e.b.mapper.offset),list(e.b.integral.bias))
    token,result=begin(e)
    assert result['status']=='observing_derating_baseline' and not e.raw.sent
    e.tick(190);assert e.raw.kd==KD
    run(e,token,35)
    state=e.c.state()['holding_damping']
    assert state['error'] is None and not state['active'] and state['requires_restore']
    assert e.raw.kd==TARGET
    assert all(v['q']==Q and v['kp']==e.raw.kp and v['dq']==v['torque']==[0.]*6 for v in e.raw.sent)
    assert all(a['kd'][3]>=b['kd'][3] for a,b in zip(e.raw.sent,e.raw.sent[1:]))
    assert (e.c.frames(),list(e.b.mapper.offset),list(e.b.integral.bias))==before
    with control_scope(token),pytest.raises(RuntimeError,match='stationary'):
        e.c.holding_gains_accept(result['id'],e.raw.kp,TARGET,IDENTITY)
    e.raw.velocity=[0.]*6;e.tick()
    with control_scope(token):e.c.holding_gains_accept(result['id'],e.raw.kp,TARGET,IDENTITY)
    e.tick(1100)
    assert e.c.state()['holding_damping']['status']=='accepted'
    record=read_intent(e.raw.path,e.c._holding_damping.identity())
    assert not record['requires_restore'] and record['accepted']['monitor']['limit_rad_s']==.02
    assert not e.c.state()['motor_velocity_guard']['armed']


@pytest.mark.parametrize('bad',["increase","two_axes","floor","rate","nan"])
def test_invalid_sequence_never_changes_gains_or_writes_intent(rig,bad):
    target=list(TARGET);duration=30.
    if bad=='increase':target[3]=6.1
    elif bad=='two_axes':target[4]=.2
    elif bad=='floor':target[3]=.05
    elif bad=='rate':duration=20.
    else:target[3]=float('nan')
    token=rig.c.acquire_control('invalid',30)['token']
    with control_scope(token),pytest.raises(ValueError):
        rig.c.derate_holding_damping(target,IDENTITY,EFFORT,duration)
    assert rig.raw.kd==KD and not rig.raw.sent and not rig.raw.path.exists()


@pytest.mark.parametrize('fault',["stale","legacy","adaptive","effort","other_speed","identity","native_target","disk"])
def test_start_rejects_unqualified_hold_without_gain_change(rig,monkeypatch,fault):
    e=rig
    if fault=='stale':e.raw.age=.06
    elif fault=='legacy':e.raw.driver.pop('mit_target_kd')
    elif fault=='adaptive':e.raw.driver['s_a_applied']=2.
    elif fault=='effort':e.raw.efforts[3]=3.1
    elif fault=='other_speed':e.raw.velocity[2]=.021;e.receiver.refresh()
    elif fault=='native_target':e.raw.driver['mit_target'][2]+=.01
    elif fault=='identity':monkeypatch.setattr(type(e.c._holding_damping),'_check_witness',lambda s:(_ for _ in ()).throw(RuntimeError('identity')))
    elif fault=='disk':monkeypatch.setattr(e.c._holding_damping,'_persist',lambda r:(_ for _ in ()).throw(OSError('disk')))
    with pytest.raises((ValueError,RuntimeError,KeyError,OSError)):begin(e)
    assert e.raw.kd==KD and not e.raw.sent


@pytest.mark.parametrize('fault',["speed","position","effort","other_speed","target","reference","ack","identity","gap"])
def test_fault_freezes_last_gain_and_cannot_restore_higher_damping(rig,witness,fault):
    e=rig;token,result=begin(e);run(e,token,2)
    assert TARGET[3]<e.raw.kd[3]<KD[3]
    held=list(e.raw.kd)
    if fault=='speed':e.raw.velocity[3]=.901
    elif fault=='position':e.raw.q[3]+=.006
    elif fault=='effort':e.raw.efforts[3]=3.1
    elif fault=='other_speed':e.raw.velocity[2]=.021
    elif fault=='target':e.raw.driver['mit_target'][3]+=.001
    elif fault=='reference':e.b._hold_reference_revision+=1
    elif fault=='ack':e.raw.auto_ack=False
    elif fault=='identity':witness.valid=False
    e.tick(10 if fault=='gap' else 60,refresh=fault!='gap')
    if fault in ('ack','gap'):held=list(e.raw.kd)
    assert not e.c._holding_damping.active and e.c._holding_damping.locked
    e.tick(20);assert e.raw.kd==held
    with control_scope(token),pytest.raises(RuntimeError):e.c.holding_damping(restore=True)
    with control_scope(token),pytest.raises(RuntimeError):e.c.movej(Q)


@pytest.mark.parametrize('boundary',['stop','release','expiry','restart'])
def test_interruption_keeps_last_gain_and_explicit_resume_only_continues_downward(rig,tmp_path,witness,boundary):
    e=rig;token,result=begin(e);run(e,token,2);held=list(e.raw.kd)
    if boundary=='stop':e.c.stop()
    elif boundary=='release':
        with control_scope(token):e.c.release_control()
    elif boundary=='expiry':e.now[0]+=31;e.receiver.refresh();e.tick()
    else:
        e.c.close()
        e=build(tmp_path,e.raw)
    try:
        e.tick(20);assert e.raw.kd==held and not e.c._holding_damping.active
        with pytest.raises(RuntimeError):e.c._holding_damping.restore(disabled_reset=True)
        token=e.c.acquire_control('explicit-resume',30)['token']
        with control_scope(token):e.c.derate_holding_damping(TARGET,IDENTITY,EFFORT,resume_id=result['id'])
        run(e,token,35)
        assert e.raw.kd==TARGET and not e.c._holding_damping.active
        assert e.c._holding_damping.locked
    finally:
        if boundary=='restart':e.c.close()


def test_resume_cannot_reanchor_or_expand_limits(rig):
    e=rig;token,result=begin(e);run(e,token,2);e.c.stop()
    token=e.c.acquire_control('resume-validation',30)['token']
    with control_scope(token),pytest.raises(RuntimeError,match='cannot change'):
        e.c.derate_holding_damping(TARGET,IDENTITY,[20.]*6,resume_id=result['id'])
    e.raw.q[3]+=.006;e.receiver.refresh()
    with control_scope(token),pytest.raises(RuntimeError,match='original'):
        e.c.derate_holding_damping(TARGET,IDENTITY,EFFORT,resume_id=result['id'])


def test_http_requires_lease_and_rejects_missing_limits(rig):
    e=rig;client=TestClient(create_app(e.c));payload=dict(target_kd=TARGET,native_identity=IDENTITY)
    assert client.post('/api/experimental/holding-damping/derate',json=payload).status_code==422
    payload['effort_limits']=EFFORT
    assert client.post('/api/experimental/holding-damping/derate',json=payload).status_code==409
    assert not e.raw.sent


def test_normal_stationary_contract_still_rejects_oscillation(rig):
    token=rig.c.acquire_control('normal',30)['token']
    with control_scope(token),pytest.raises(RuntimeError,match='0.02'):
        rig.c.holding_damping(KD[:3]+[5.5]+KD[4:])
    assert not rig.raw.sent


def test_saved_derating_limits_and_candidate_list_are_validated(rig):
    e=rig;begin(e);original=json.loads(e.raw.path.read_text())
    for mutate in (lambda r:r['derating_limits'].update(displacement_rad=.01),
                   lambda r:r['gain_observation']['candidates'].pop(),
                   lambda r:r.update(motor_velocity_limit=2)):
        record=copy.deepcopy(original);mutate(record);e.raw.path.write_text(json.dumps(record))
        with pytest.raises(ValueError):read_intent(e.raw.path,e.c._holding_damping.identity())
    e.raw.path.write_text(json.dumps(original))


def test_derating_candidates_have_exact_endpoints_and_bounded_spacing():
    values=derating_candidates([17.,16.,15.,4.,3.,3.],KD,TARGET,30)
    assert len(values)==751 and values[0]['kd']==KD and values[-1]['kd']==TARGET
    assert all(0<a['kd'][3]-b['kd'][3]<=.2*.04 for a,b in zip(values,values[1:]))


def test_existing_reference_is_pinned_and_cannot_be_cleared_during_recovery(rig):
    e=rig;e.raw.velocity=[0.]*6;e.raw.q[2]-=.05;e.tick()
    e.b._mapping_learning_enabled=False
    token=e.c.acquire_control('reference',30)['token']
    with control_scope(token):e.c.hold_reference('capture',IDENTITY,list(e.b._actuator))
    reference=copy.deepcopy(e.b.hold_reference_status())
    e.raw.velocity[3]=.4;e.receiver.refresh()
    with control_scope(token):e.c.derate_holding_damping(TARGET,IDENTITY,EFFORT)
    run(e,token,2)
    assert e.c._holding_damping.active and e.b.hold_reference_status()==reference
    with control_scope(token),pytest.raises(RuntimeError):
        e.c.hold_reference('clear',IDENTITY,list(e.b._actuator))
    assert all(v['q']==Q for v in e.raw.sent)


def test_interrupted_acceptance_can_be_explicitly_reobserved_without_raising_gains(rig):
    e=rig;token,result=begin(e);run(e,token,35)
    e.raw.velocity=[0.]*6;e.tick()
    with control_scope(token):e.c.holding_gains_accept(result['id'],e.raw.kp,TARGET,IDENTITY)
    e.tick(50);e.c.stop()
    token=e.c.acquire_control('acceptance-recovery',30)['token']
    with control_scope(token):e.c.derate_holding_damping(TARGET,IDENTITY,EFFORT,resume_id=result['id'])
    run(e,token,2)
    assert e.raw.kd==TARGET and not e.c._holding_damping.active
    with control_scope(token):e.c.holding_gains_accept(result['id'],e.raw.kp,TARGET,IDENTITY)
    run(e,token,6)
    assert e.c.state()['holding_damping']['status']=='accepted'


def test_declared_coupled_axis_envelope_is_frozen_and_still_stops_at_its_bound(rig):
    e=rig;e.raw.velocity[4]=.14;e.tick()
    with pytest.raises(RuntimeError,match='envelope'):begin(e)
    e.c.stop()
    limits=[.02,.02,.02,.9,.15,.02]
    token,result=begin(e,velocity_limits=limits)
    record=read_intent(e.raw.path,e.c._holding_damping.identity())
    assert record['schema_version']==6 and record['derating_limits']['velocity_rad_s']==limits
    run(e,token,2);held=list(e.raw.kd)
    e.raw.velocity[4]=.151;e.tick()
    assert not e.c._holding_damping.active and e.raw.kd==held
    larger=limits[:];larger[4]=.2
    with control_scope(token),pytest.raises(RuntimeError,match='cannot change'):
        e.c.derate_holding_damping(TARGET,IDENTITY,EFFORT,resume_id=result['id'],velocity_limits=larger)


@pytest.mark.parametrize('limits',[[.2]*6,[.02,.02,.02,.9,.201,.02],
                                 [.02,.02,.02,.9,0.,.02],[.02]*5,
                                 [.02,.02,.02,.9,float('nan'),.02]])
def test_velocity_envelope_bounds_reject_before_intent_or_command(rig,limits):
    with pytest.raises(ValueError):begin(rig,velocity_limits=limits)
    assert not rig.raw.sent and not rig.raw.path.exists()


def test_schema_five_keeps_its_original_nonselected_velocity_limit(rig):
    e=rig;begin(e);record=json.loads(e.raw.path.read_text())
    record['schema_version']=5
    record['derating_limits'].pop('velocity_rad_s')
    record['derating_limits']['other_velocity_rad_s']=.02
    e.raw.path.write_text(json.dumps(record))
    assert read_intent(e.raw.path,e.c._holding_damping.identity())['schema_version']==5
    record['derating_limits']['other_velocity_rad_s']=.15;e.raw.path.write_text(json.dumps(record))
    with pytest.raises(ValueError,match='Schema 5'):read_intent(e.raw.path,e.c._holding_damping.identity())


@pytest.mark.parametrize('pid',[None,IDENTITY['pid'],IDENTITY['pid']+1])
def test_attach_only_pid_metadata_keeps_the_explicit_process_witness(rig,monkeypatch,witness,pid):
    e=rig;original=e.raw.read
    def read():
        value=original();value['extra']['driver_pid']=pid;return value
    monkeypatch.setattr(e.raw,'read',read)
    if pid not in (None,IDENTITY['pid']):
        with pytest.raises(RuntimeError,match='retained native'):begin(e)
        assert not e.raw.sent and not e.raw.path.exists()
        return
    token,_=begin(e);run(e,token,2)
    assert e.c._holding_damping.active and e.raw.kd[3]<KD[3]
    held=list(e.raw.kd);witness.valid=False;e.tick()
    assert not e.c._holding_damping.active and e.c._holding_damping.locked and e.raw.kd==held


def finish_unaccepted(e):
    token,result=begin(e)
    run(e,token,35)
    assert e.c._holding_damping.locked and not e.c._holding_damping.active
    return token,result


def test_extension_retains_original_anchor_and_failed_parent_until_stationary_acceptance(rig):
    e=rig;token,previous=finish_unaccepted(e)
    parent=read_intent(e.raw.path,e.c._holding_damping.identity())
    lower=TARGET[:3]+[.3]+TARGET[4:]
    with control_scope(token):
        extended=e.c.derate_holding_damping(lower,IDENTITY,EFFORT,duration_s=4.,resume_id=previous['id'],extend=True)
    record=read_intent(e.raw.path,e.c._holding_damping.identity())
    assert record['schema_version']==10 and record['predecessor']==parent
    assert record['anchor']==parent['anchor'] and record['physical_anchor']==parent['physical_anchor']
    assert record['id']!=parent['id'] and record['requires_restore'] and e.raw.kd==TARGET
    run(e,token,7)
    assert e.raw.kd==lower and e.c._holding_damping.locked
    with control_scope(token),pytest.raises(RuntimeError):e.c.movej(Q)
    with control_scope(token),pytest.raises(RuntimeError):e.c.holding_damping(restore=True)
    e.raw.velocity=[0.]*6;e.tick()
    with control_scope(token):e.c.holding_gains_accept(extended['id'],e.raw.kp,lower,IDENTITY)
    run(e,token,6)
    accepted=read_intent(e.raw.path,e.c._holding_damping.identity())
    assert accepted['accepted']['kd']==lower and accepted['predecessor']==parent
    assert accepted['predecessor']['requires_restore'] and not accepted['requires_restore']
    assert all(v['q']==Q for v in e.raw.sent)


@pytest.mark.parametrize('invalid',['missing_id','active','id','increase','other_axis','effort','velocity','displacement','identity','not_completed','implicit'])
def test_extension_rejects_changed_or_unqualified_recovery_before_writes(rig,invalid):
    e=rig
    if invalid=='active':token,previous=begin(e);run(e,token,2)
    else:token,previous=finish_unaccepted(e)
    lower=TARGET[:3]+[.3]+TARGET[4:]
    kwargs=dict(target_kd=lower,native_identity=IDENTITY,effort_limits=EFFORT,duration_s=4.,resume_id=previous['id'],extend=True)
    if invalid=='missing_id':kwargs['resume_id']=None
    elif invalid=='id':kwargs['resume_id']='unrelated'
    elif invalid=='increase':kwargs['target_kd']=TARGET[:3]+[.7]+TARGET[4:]
    elif invalid=='other_axis':kwargs['target_kd']=TARGET[:4]+[.2]+TARGET[5:]
    elif invalid=='effort':kwargs['effort_limits']=[20.]*6
    elif invalid=='velocity':kwargs['velocity_limits']=[.02,.02,.02,.9,.15,.02]
    elif invalid=='displacement':e.raw.q[3]+=.006;e.receiver.refresh()
    elif invalid=='identity':kwargs['native_identity']=dict(IDENTITY,pid=999)
    elif invalid=='not_completed':e.c._holding_damping.record.pop('completed_transition')
    elif invalid=='implicit':kwargs['extend']=False
    held=list(e.raw.kd);sent=len(e.raw.sent);saved=e.raw.path.read_bytes()
    with control_scope(token),pytest.raises((ValueError,RuntimeError)):
        e.c.derate_holding_damping(**kwargs)
    assert e.raw.kd==held and len(e.raw.sent)==sent and e.raw.path.read_bytes()==saved


def test_extension_disk_failure_keeps_locked_endpoint_and_sends_no_gain(rig,monkeypatch):
    e=rig;token,previous=finish_unaccepted(e);sent=len(e.raw.sent)
    monkeypatch.setattr(e.c._holding_damping,'_persist',lambda r:(_ for _ in ()).throw(OSError('disk')))
    with control_scope(token),pytest.raises(OSError):
        e.c.derate_holding_damping(TARGET[:3]+[.3]+TARGET[4:],IDENTITY,EFFORT,4.,previous['id'],extend=True)
    assert e.raw.kd==TARGET and len(e.raw.sent)==sent and e.c._holding_damping.locked
    with control_scope(token),pytest.raises(RuntimeError):e.c.movej(Q)


def test_extension_restart_preserves_ancestry_and_original_displacement_bound(rig,tmp_path):
    e=rig;token,previous=finish_unaccepted(e);lower=TARGET[:3]+[.3]+TARGET[4:]
    with control_scope(token):extended=e.c.derate_holding_damping(lower,IDENTITY,EFFORT,4.,previous['id'],extend=True)
    run(e,token,2);held=list(e.raw.kd);e.c.close();restored=build(tmp_path,e.raw)
    try:
        assert restored.c._holding_damping.locked and restored.c._holding_damping.derating
        token=restored.c.acquire_control('restart',30)['token']
        with control_scope(token):restored.c.derate_holding_damping(lower,IDENTITY,EFFORT,4.,extended['id'])
        run(restored,token,7)
        assert restored.raw.kd==lower and lower[3]<held[3]<TARGET[3]
        restored.raw.q[3]+=.006;restored.receiver.refresh()
        with control_scope(token),pytest.raises(RuntimeError,match='original'):
            restored.c.derate_holding_damping(lower,IDENTITY,EFFORT,4.,extended['id'])
    finally:restored.c.close()


def test_tampered_extension_ancestry_cannot_be_loaded(rig):
    e=rig;token,previous=finish_unaccepted(e)
    with control_scope(token):e.c.derate_holding_damping(TARGET[:3]+[.3]+TARGET[4:],IDENTITY,EFFORT,4.,previous['id'],extend=True)
    original=json.loads(e.raw.path.read_text())
    for mutate in (lambda r:r['predecessor'].update(requires_restore=False),
                   lambda r:r['predecessor']['physical_anchor']['motor_positions'].__setitem__(3,1.),
                   lambda r:r['predecessor']['gain_observation']['candidates'].pop(),
                   lambda r:r['derating_limits']['effort_nm'].__setitem__(3,10.)):
        record=copy.deepcopy(original);mutate(record);e.raw.path.write_text(json.dumps(record))
        with pytest.raises(ValueError):read_intent(e.raw.path,e.c._holding_damping.identity())


def test_http_extension_requires_strict_flag_lease_and_matching_saved_id(rig):
    e=rig;token,previous=finish_unaccepted(e);client=TestClient(create_app(e.c))
    payload=dict(target_kd=TARGET[:3]+[.3]+TARGET[4:],native_identity=IDENTITY,
                 effort_limits=EFFORT,duration_s=4.,resume_id=previous['id'],extend=True)
    assert client.post('/api/experimental/holding-damping/derate',json=payload).status_code==409
    from test_holding_damping import KP
    assert e.raw.kp==KP and e.raw.kd==TARGET
    with control_scope(token):e.c.release_control()
    lease=client.post('/api/control/acquire',json=dict(owner='extension-http',ttl_s=30))
    assert lease.status_code==200
    headers={'X-Control-Token':lease.json()['token']}
    bad=dict(payload,extend=1)
    assert client.post('/api/experimental/holding-damping/derate',json=bad,headers=headers).status_code==422
    response=client.post('/api/experimental/holding-damping/derate',json=payload,headers=headers)
    assert response.status_code==200,response.text
    assert response.json()['requires_restore'] and response.json()['id']!=previous['id']
    assert e.raw.kd==TARGET


def test_extension_wire_intercept_remains_relative_to_first_trial(rig):
    from piper_control.backends.hold_gain_preflight import equivalent_effort
    from piper_control.backends.load_preserving_stiffness import encode_supported_hold
    e=rig;token,previous=finish_unaccepted(e);lower=TARGET[:3]+[.3]+TARGET[4:]
    with control_scope(token):e.c.derate_holding_damping(lower,IDENTITY,EFFORT,4.,previous['id'],extend=True)
    run(e,token,7)
    value=e.b.holding_damping_observation();gravity=value['state']['extra']['driver']['gravity_torque']
    original=encode_supported_hold(e.raw.kp,KD,value['actuator'],gravity)
    endpoint=encode_supported_hold(e.raw.kp,lower,value['actuator'],gravity)
    a,b=[equivalent_effort(f,value['motor_positions'],[0.]*6) for f in (original,endpoint)]
    expected=max(abs(x-y)for x,y in zip(a,b))
    assert e.c._holding_damping.guard_metrics['max_zero_velocity_intercept_nm']==pytest.approx(expected)
