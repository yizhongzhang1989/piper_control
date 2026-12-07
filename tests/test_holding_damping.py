"""Leased stationary damping with actual controller/tracking and injected hardware."""
import copy
import json
import math
from types import SimpleNamespace
import time

import pytest
from fastapi.testclient import TestClient
from robot_application_toolkit.control_lease import control_scope

from piper_control.backends.motor_feedback import EncoderSample
from piper_control.backends.tracking import TrackingBackend
from piper_control.controller import RobotController
from piper_control.model import RobotModel
from piper_control.server import create_app


Q = [.1,.5,-.5,.2,.2,.2]
KP = [51.,120.,120.,24.,3.,2.5]
KD = [4.,8.,10.,.53,.3,.01]
WANTED = [4.,8.,10.,.53,.6,.2]


class Raw:
    namespace = '/damping_test'
    config = {'can_port':'fake_damping'}
    name = 'hardware'

    def __init__(self):
        self.q,self.kp,self.kd = list(Q),list(KP),list(KD)
        self.initial_target = list(Q)
        self.velocity,self.efforts = [0.]*6,[0.]*6
        self.enabled = self.connected = self.exclusive = self.auto_ack = True
        self.age = .001
        self.sent,self.held = [],None
        self.driver = dict(mode='mit',mit_ready=True,position_hold_on_timeout=True,
            mit_target=list(Q),mit_target_kp=list(KP),mit_target_kd=list(KD),
            mit_target_velocity=[0.]*6,mit_target_torque=[0.]*6,friction_torque=[0.]*6,
            output_torque=[0.]*6,gravity_torque=[0.,-5.,-4.,-.3,-.2,0.],
            applied_kp=[k*3 for k in KP],applied_kd=[k*math.sqrt(3) for k in KD],
            configuration={'s_a':2},gravity_scale_applied=.89,friction_scale_applied=0.,s_a_applied=2.,
            can_tx_confirmation=dict(supported=True,failed=False))

    def read(self):
        return dict(positions=list(self.q),velocities=list(self.velocity),efforts=list(self.efforts),
                    enabled=self.enabled,connected=self.connected,feedback_age=self.age,
                    errors=[],command_ready=self.enabled,
                    extra=dict(driver=copy.deepcopy(self.driver),driver_age=self.age))

    def firmware_snapshot(self):return self.read()
    def step(self,dt):pass
    def close(self):pass
    def require_exclusive_mit_publisher(self):
        if not self.exclusive:raise RuntimeError('competing producer')
    def require_disabled_tuning(self):
        if self.enabled or not self.connected:raise RuntimeError('must be confirmed disabled')
    def enable(self,enabled,hold_target=None):self.enabled=enabled
    def hold(self):self.held=(list(self.driver['mit_target']),list(self.kp),list(self.kd))
    def acknowledge(self):
        self.driver.update(mit_target_kp=list(self.kp),mit_target_kd=list(self.kd),
                           applied_kp=[k*3 for k in self.kp],applied_kd=[k*math.sqrt(3) for k in self.kd])
    def command(self,q,dq=None,torque=None):
        self.sent.append(dict(q=list(q),dq=list(dq),torque=list(torque),kp=list(self.kp),kd=list(self.kd)))
        if self.auto_ack:
            self.driver['mit_target']=list(q)
            self.acknowledge()


def make(tmp_path,raw=None,tracking_settings=None):
    raw=raw or Raw()
    receiver=SimpleNamespace(sample=lambda: EncoderSample(tuple(raw.q),tuple(raw.q),tuple(raw.velocity),raw.age),close=lambda:None)
    backend=TrackingBackend(raw,tracking_settings or {},receiver=receiver,feedforward=SimpleNamespace(last={},evaluate=lambda *args:[0.]*6),state_path=tmp_path/'tracking.json')
    controller=RobotController(backend,RobotModel())
    now=[time.monotonic()]
    controller.control_lease._clock=lambda:now[0]
    controller._holding_damping.clock=lambda:now[0]
    def tick(n=1,dt=.005):
        for _ in range(n):
            # Round the injected clock forward: a nominal interval must not
            # lose a whole simulated tick when host uptime changes its ULP.
            now[0]=math.nextafter(now[0]+dt, math.inf)
            controller._tick(now[0],dt)
    return SimpleNamespace(c=controller,b=backend,raw=raw,tick=tick,now=now)


@pytest.fixture
def rig(tmp_path):
    e=make(tmp_path)
    try:yield e
    finally:e.c.close()


def start(e):
    token=e.c.acquire_control('damping-test',30)['token']
    with control_scope(token):e.c.holding_damping(WANTED)
    return token


def test_complete_acknowledged_out_and_restore_keeps_both_targets_and_bias(rig):
    e=rig;before=(list(e.b.mapper.offset),list(e.b.integral.bias));token=start(e)
    assert not e.raw.sent
    assert json.loads(e.b.holding_damping_path().read_text())['requires_restore']
    e.tick(900)
    state=e.c.state()['holding_damping']
    assert not state['active'] and state['requires_restore'] and state['requested_kd']==WANTED
    assert state['confirmed_kd']==WANTED
    with control_scope(token):e.c.holding_damping(restore=True)
    e.tick(900)
    assert e.c.state()['holding_damping']['status']=='restored'
    assert not e.c.state()['holding_damping']['requires_restore']
    assert e.raw.kd==KD and e.raw.kp==KP
    assert (list(e.b.mapper.offset),list(e.b.integral.bias))==before
    assert all(v['q']==Q and v['kp']==KP and v['dq']==[0.]*6 and v['torque']==[0.]*6 for v in e.raw.sent)
    assert not json.loads(e.b.holding_damping_path().read_text())['requires_restore']


def test_stop_pending_ack_keeps_last_published_damping_and_requires_explicit_restore(rig):
    e=rig;start(e);e.raw.auto_ack=False;e.tick();held=list(e.raw.kd)
    assert held!=KD and e.c.state()['holding_damping']['confirmed_kd']==KD
    e.c.stop();e.tick(100)
    assert e.raw.kd==held and not e.c.state()['holding_damping']['active']
    token=e.c.acquire_control('restore',30)['token']
    with control_scope(token),pytest.raises(RuntimeError,match='confirmed'):
        e.c.holding_damping(restore=True)
    e.raw.acknowledge();e.raw.auto_ack=True
    with control_scope(token):e.c.holding_damping(restore=True)
    e.tick(900);assert e.raw.kd==KD and not e.c.state()['holding_damping']['requires_restore']


def test_ack_deadline_starts_at_publication_after_controller_lock_wait(rig):
    e=rig;start(e);e.tick(4);e.raw.auto_ack=False
    scheduled=e.now[0]+.005
    e.now[0]=scheduled+.2
    e.c._tick(scheduled,.005)
    published=e.now[0];held=list(e.raw.kd)
    assert held!=KD and e.c._holding_damping.pending_since==published
    e.tick()
    assert e.c.state()['holding_damping']['active']
    e.now[0]=published+.151
    e.c._tick(e.now[0],.005)
    state=e.c.state()['holding_damping']
    assert state['error']=='Native damping acknowledgement missing'
    assert state['requires_restore'] and not state['active'] and e.raw.kd==held


def test_ack_deadline_excludes_computation_before_publication(rig,monkeypatch):
    e=rig;start(e);e.tick(4);e.raw.auto_ack=False
    damping=e.c._holding_damping;guard=damping._output_guard
    def delayed_guard(*args):
        guard(*args)
        e.now[0]+=.2
    monkeypatch.setattr(damping,'_output_guard',delayed_guard)
    e.tick()
    published=e.now[0];held=list(e.raw.kd)
    assert damping.pending_since==published
    e.tick()
    assert e.c.state()['holding_damping']['active']
    e.now[0]=published+.151
    e.c._tick(e.now[0],.005)
    assert e.c.state()['holding_damping']['error']=='Native damping acknowledgement missing'
    assert e.raw.kd==held


def test_stale_scheduler_time_cannot_extend_pending_ack_deadline(rig):
    e=rig;start(e);e.tick(4);e.raw.auto_ack=False;e.tick()
    published=e.now[0];held=list(e.raw.kd)
    scheduled=published+.02
    e.now[0]=published+.151
    e.c._tick(scheduled,.005)
    state=e.c.state()['holding_damping']
    assert state['error']=='Native damping acknowledgement missing'
    assert state['requires_restore'] and not state['active'] and e.raw.kd==held


def test_observation_processing_cannot_extend_pending_ack_deadline(rig,monkeypatch):
    e=rig;start(e);e.tick(4);e.raw.auto_ack=False;e.tick()
    held=list(e.raw.kd);damping=e.c._holding_damping;observe=damping._observe
    def delayed_observe():
        value=observe()
        e.now[0]+=.2
        return value
    monkeypatch.setattr(damping,'_observe',delayed_observe)
    e.tick()
    state=e.c.state()['holding_damping']
    assert state['error']=='Native damping acknowledgement missing'
    assert state['requires_restore'] and not state['active'] and e.raw.kd==held


@pytest.mark.parametrize('action',['move','servo','frames','settings','freedrive','enable','gripper','calibration','profile'])
def test_held_trial_blocks_other_mutations_even_for_the_owner(rig,action):
    e=rig;token=start(e);e.tick(10)
    methods={'move':lambda:e.c.movej(Q),'servo':lambda:e.c.servo_joints(Q),
             'frames':lambda:e.c.configure_frames(tool={'position':[0,0,.1],'orientation':[0,0,0,1]}),
             'settings':lambda:e.c.configure_settings({'integral.rate':.001}),
             'freedrive':lambda:e.c.freedrive(True),'enable':e.c.enable,
             'gripper':lambda:e.c.gripper(.01),'calibration':lambda:e.c.start_calibration(kind='gravity'),
             'profile':lambda:e.c.save_settings('temporary')}
    with control_scope(token),pytest.raises(RuntimeError,match='explicit restore'):methods[action]()
    e.c.stop()
    token=e.c.acquire_control('new-owner',30)['token']
    with control_scope(token),pytest.raises(RuntimeError,match='explicit restore'):e.c.movej(Q)


def test_lease_expiry_freezes_gain_without_unwinding_or_changing_target(rig):
    e=rig;start(e);e.tick(10);held=list(e.raw.kd)
    e.c.control_lease._deadline=e.now[0]
    e.tick(50)
    assert e.raw.kd==held and e.c._q.tolist()==Q
    assert e.c.state()['holding_damping']['requires_restore'] and not e.c.state()['holding_damping']['active']


@pytest.mark.parametrize('fault',['age','velocity','position','effort','target','bias','offset','producer','friction','kp','configuration','can','frame'])
def test_fault_freezes_before_the_next_increment(rig,fault):
    e=rig;start(e);e.tick(10);held=list(e.raw.kd)
    if fault=='age':e.raw.age=.06
    if fault=='velocity':e.raw.velocity[4]=.021
    if fault=='position':e.raw.q[4]+=.011
    if fault=='effort':e.raw.efforts[4]=.31
    if fault=='target':e.raw.driver['mit_target'][4]+=.01
    if fault=='bias':e.b.integral.bias=tuple([.001]*6)
    if fault=='offset':e.b.mapper.offset=tuple([.001]*6)
    if fault=='producer':e.raw.exclusive=False
    if fault=='friction':e.raw.driver['friction_scale_applied']=.1
    if fault=='kp':e.raw.driver['mit_target_kp'][4]+=1
    if fault=='configuration':e.raw.driver['configuration']['s_a']=1
    if fault=='can':e.raw.driver['can_tx_confirmation']['failed']=True
    if fault=='frame':e.c._frame_revision+=1
    e.tick()
    s=e.c.state()['holding_damping']
    assert e.raw.kd==held and not s['active'] and s['requires_restore'] and s['error']


def test_absent_native_gain_telemetry_and_short_or_absent_lease_never_start(rig):
    e=rig
    with pytest.raises(RuntimeError,match='exclusive lease'):e.c.holding_damping(WANTED)
    token=e.c.acquire_control('short',.5)['token']
    with control_scope(token),pytest.raises(RuntimeError,match='1.5 seconds'):e.c.holding_damping(WANTED)
    with control_scope(token):e.c.renew_control(30)
    del e.raw.driver['mit_target_kd']
    with control_scope(token),pytest.raises(RuntimeError,match='logical gain'):e.c.holding_damping(WANTED)
    assert not e.raw.sent and not e.b.holding_damping_path().exists()


def test_missing_ack_does_not_accumulate_new_increments(rig):
    e=rig;start(e);e.raw.auto_ack=False;e.tick();held=list(e.raw.kd);e.tick(40)
    assert e.raw.kd==held
    assert not e.c.state()['holding_damping']['active']
    assert 'acknowledgement' in e.c.state()['holding_damping']['error']


def test_publication_exception_keeps_outcome_uncertain_and_never_advances(rig,monkeypatch):
    e=rig;start(e);original=e.raw.command
    def fail(*args,**kwargs):raise RuntimeError('publisher outcome unknown')
    monkeypatch.setattr(e.raw,'command',fail)
    e.tick();requested=list(e.raw.kd)
    s=e.c.state()['holding_damping']
    assert not s['active'] and s['requires_restore'] and s['acknowledgement_pending']
    assert s['confirmed_kd']==KD and s['requested_kd']==requested
    monkeypatch.setattr(e.raw,'command',original)
    e.tick(50)
    s=e.c.state()['holding_damping']
    assert e.raw.kd==requested and s['confirmed_kd']==requested
    assert not s['acknowledgement_pending'] and not s['active']


def test_durable_intent_failure_prevents_any_local_gain_change(rig,monkeypatch):
    e=rig
    def fail(_):raise OSError('disk unavailable')
    monkeypatch.setattr(e.c._holding_damping,'_persist',fail)
    with pytest.raises(OSError,match='disk unavailable'):start(e)
    assert e.raw.kd==KD and not e.raw.sent and not e.c.state()['holding_damping']['active']


def test_post_rename_sync_failure_locks_current_process_as_well_as_restart(rig,monkeypatch):
    e=rig
    original=e.c._holding_damping._persist
    def fail_after_rename(record):
        original(record)
        raise OSError('directory fsync failed')
    monkeypatch.setattr(e.c._holding_damping,'_persist',fail_after_rename)
    with pytest.raises(OSError):start(e)
    assert e.raw.kd==KD and not e.raw.sent
    assert e.c.state()['holding_damping']['requires_restore']


def test_failed_restore_journal_write_keeps_recovery_lock(rig,monkeypatch):
    e=rig;token=start(e);e.tick(900)
    with control_scope(token):e.c.holding_damping(restore=True)
    def fail(_):raise OSError('cannot record completion')
    monkeypatch.setattr(e.c._holding_damping,'_persist',fail)
    e.tick(900)
    assert e.raw.kd==KD and e.c.state()['holding_damping']['requires_restore']
    assert not e.c.state()['holding_damping']['active']
    assert json.loads(e.b.holding_damping_path().read_text())['requires_restore']


def test_unexplained_native_stiffness_stops_before_gain_write(rig):
    e=rig;token=start(e)
    # A finite fresh field is insufficient if inconsistent with native settings.
    e.raw.driver['applied_kp']=[v*3000 for v in KP]
    e.raw.driver['applied_kd']=[v*math.sqrt(3000) for v in KD]
    held=list(e.raw.kd);e.tick(200)
    assert not e.c.state()['holding_damping']['active']
    assert e.c.state()['holding_damping']['error']
    assert e.raw.kd==held


@pytest.mark.parametrize('abrupt',[False,True])
def test_live_protocol_calculation_matches_full_native_controller(rig,monkeypatch,abrupt):
    from pathlib import Path
    from piper_x_driver import _core
    e=rig;start(e)
    config=Path(__file__).parents[1]/'vendor/Piper_workspace/config/examples/arms'
    native=_core.MitShadow(str(config),'arm_1',dict(gravity_scale=.89,friction_scale=0.,s_a=2.,offset_ramp_s=2.))
    feedback=dict(positions=Q+[.02],velocities=[0.]*6,efforts=[0.]*6,enabled=[True]*7,ages=[.001]*11,
                  status=dict(ctrl_mode=1,arm_status=0,mode_feedback=6,teach_status=2,motion_status=0,trajectory_num=0,err_code=0))
    command=dict(position=Q,velocity=[0.]*6,kp=KP,kd=KD,torque=[0.]*6)
    for _ in range(600):baseline=native.step(feedback,command,.005)
    e.raw.driver.update(applied_kp=list(baseline['computed_output']['kp']),
                        applied_kd=list(baseline['computed_output']['kd']),gravity_torque=list(baseline['gravity']))
    proposed=WANTED if abrupt else KD[:4]+[KD[4]+.001,KD[5]+.001]
    expected=native.step(feedback,dict(command,kd=proposed),.005)['frames']
    encoded=[];original=_core.encode_mit_command
    def observe(*args):
        result=original(*args);encoded.append(result);return result
    monkeypatch.setattr(_core,'encode_mit_command',observe)
    if abrupt:
        with pytest.raises(RuntimeError,match='protocol output'):
            e.c._holding_damping._output_guard(e.b.holding_damping_observation(),proposed)
    else:e.c._holding_damping._output_guard(e.b.holding_damping_observation(),proposed)
    assert [(f['can_id'],f['data']) for f in encoded[1]]==[(f['can_id'],f['data']) for f in expected]


def test_corrupt_pending_intent_blocks_motion_without_rewriting_it(tmp_path):
    e=make(tmp_path);path=e.b.holding_damping_path();e.c.close()
    path.write_text('{broken')
    e=make(tmp_path)
    try:
        assert e.c.state()['holding_damping']['requires_restore']
        token=e.c.acquire_control('inspect',30)['token']
        with control_scope(token),pytest.raises(RuntimeError,match='explicit restore'):e.c.movej(Q)
        assert path.read_text()=='{broken'
    finally:e.c.close()


@pytest.mark.parametrize('damage',['missing_id','invalid_id','missing_flag','invalid_flag',
                                  'false_without_id','negative_kd','zero_kp','invalid_schema','missing_anchor'])
def test_invalid_intent_keeps_status_readable_and_does_not_trust_completed_flag(tmp_path,damage):
    e=make(tmp_path);start(e);path=e.b.holding_damping_path()
    record=json.loads(path.read_text());e.c.close()
    if damage=='missing_id':record.pop('id')
    elif damage=='invalid_id':record['id']='invalid'
    elif damage=='missing_flag':record.pop('requires_restore')
    elif damage=='invalid_flag':record['requires_restore']=0
    elif damage=='false_without_id':record.update(requires_restore=False);record.pop('id')
    elif damage=='negative_kd':record['original_kd'][0]=-1
    elif damage=='zero_kp':record['kp'][0]=0
    elif damage=='invalid_schema':record['schema_version']=True
    elif damage=='missing_anchor':record.pop('anchor')
    payload=json.dumps(record);path.write_text(payload)
    e=make(tmp_path)
    try:
        status=e.c.state()['holding_damping']
        assert status['requires_restore'] and status['id'] is None and status['error']
        token=e.c.acquire_control('inspect-corrupt',30)['token']
        with control_scope(token),pytest.raises(RuntimeError,match='explicit restore'):e.c.movej(Q)
        assert path.read_text()==payload and not e.raw.sent
    finally:e.c.close()


def test_api_close_and_restart_hold_partial_damping_without_automatic_restore(tmp_path):
    e=make(tmp_path);start(e);e.tick(20);held=list(e.raw.kd);e.c.close()
    assert e.raw.held==(Q,KP,held)
    # Hardware reconnect has separately tested native gain adoption; inject its
    # already-adopted raw instance here to test tracking/controller restart.
    restarted=make(tmp_path,e.raw)
    try:
        assert restarted.c.state()['holding_damping']['status']=='recovery_required'
        restarted.tick(100)
        assert restarted.raw.kd==held
        token=restarted.c.acquire_control('recover',30)['token']
        with control_scope(token):restarted.c.holding_damping(restore=True)
        restarted.tick(900)
        assert restarted.raw.kd==KD and not restarted.c.state()['holding_damping']['requires_restore']
    finally:restarted.c.close()


def test_explicit_disabled_reset_sends_no_command_and_requires_confirmed_disable(rig):
    e=rig;start(e);e.tick(10);e.c.stop();token=e.c.acquire_control('recover-disabled',30)['token']
    with control_scope(token),pytest.raises(RuntimeError,match='confirmed disabled'):
        e.c.holding_damping(restore=True,disabled_reset=True)
    e.raw.enabled=False;before=len(e.raw.sent)
    with control_scope(token):e.c.holding_damping(restore=True,disabled_reset=True)
    assert len(e.raw.sent)==before and e.raw.kd==KD
    assert not e.c.state()['holding_damping']['requires_restore']


def test_http_schema_and_lease_apply_to_damping_and_restore(rig):
    e=rig;client=TestClient(create_app(e.c))
    assert client.post('/api/experimental/holding-damping',json={'target_kd':WANTED}).status_code==409
    token=e.c.acquire_control('http',30)['token'];headers={'X-Control-Token':token}
    assert client.post('/api/experimental/holding-damping',json={'target_kd':WANTED,'kp':KP},headers=headers).status_code==422
    assert client.post('/api/experimental/holding-damping',json={'target_kd':WANTED},headers=headers).status_code==200
    e.tick(10)
    assert client.post('/api/experimental/holding-damping/restore',json={},headers=headers).status_code==409
    assert client.post('/api/stop').status_code==200
    assert client.post('/api/experimental/holding-damping/restore',json={},headers=headers).status_code==409
    client.close()


def test_restart_without_tracking_profile_cannot_bypass_pending_recovery():
    raw=Raw();raw._pending_damping_recovery=True
    c=RobotController(raw,RobotModel())
    try:
        token=c.acquire_control('inspect',30)['token']
        assert c.state()['holding_damping']['requires_restore']
        with control_scope(token),pytest.raises(RuntimeError,match='tracking profile'):c.movej(Q)
        with control_scope(token),pytest.raises(RuntimeError,match='tracking profile'):c.enable()
        c.stop()
        assert not raw.sent and raw.kd==KD
    finally:c.close()
