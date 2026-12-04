"""Finite probe lifecycle through the actual controller/tracking; injected IO."""
import copy

import pytest
from fastapi.testclient import TestClient
from robot_application_toolkit.control_lease import control_scope

import piper_control.holding_probe as module
from piper_control.server import create_app
from test_holding_damping import Raw, make, Q, KP, KD
from test_holding_stiffness import GuardedReceiver
from test_declared_holding_damping import IDENTITY


class ProbeRaw(Raw):
    def __init__(self):
        super().__init__()
        self.driver['configuration'].update(adaptive_stiffness_b=.08,adaptive_stiffness_power=3.)
        self.driver['can_tx_frames']=100
        self.driver['can_tx_confirmation']['pending']=0

    def command(self,q,dq=None,torque=None):
        super().command(q,dq,torque)
        if self.auto_ack:
            self.driver.update(mit_target_velocity=list(dq),mit_target_torque=list(torque),
                               output_torque=list(torque))
            self.driver['can_tx_frames']+=6


@pytest.fixture
def rig(tmp_path,monkeypatch):
    class Witness:
        valid=True
        def __init__(self,identity):
            if identity!=IDENTITY:raise RuntimeError('Native writer identity mismatch')
        def check(self):
            if not self.valid:raise RuntimeError('Native writer lost')
    monkeypatch.setattr(module,'NativeGainWitness',Witness)
    e=make(tmp_path,ProbeRaw())
    e.receiver=GuardedReceiver(e.now,e.raw);e.b.receiver=e.receiver
    e.c._holding_probe.clock=lambda:e.now[0]
    def tick(n=1,dt=.005,refresh=True):
        for _ in range(n):
            e.now[0]+=dt
            if refresh:e.receiver.refresh()
            e.c._tick(e.now[0],dt)
    e.tick=tick
    yield e
    # Restore injected IO faults solely to close this in-memory fixture.
    e.raw.auto_ack=True;e.raw.connected=e.raw.exclusive=True;e.raw.age=.001
    e.raw.driver['can_tx_confirmation']['failed']=False
    e.raw.q=list(Q);e.raw.driver['mit_target']=list(Q);e.raw.acknowledge()
    e.tick()
    e.c.close()


def begin(e,**kwargs):
    token=e.c.acquire_control('finite-probe',30)['token']
    config=dict(joint=4,direction=1,baseline_s=5.,pulse_s=1.,recovery_s=3.,native_identity=IDENTITY)
    config.update(kwargs)
    with control_scope(token):e.c.holding_probe(**config)
    return token


def pulse(e):
    e.tick(1010)
    assert e.c._holding_probe.record['status']=='pulse'
    assert e.raw.driver['mit_target_torque'][3]>0


def test_complete_probe_retains_coordinates_gains_and_freezes_observers(rig):
    e=rig;before=copy.deepcopy((e.c.frames(),e.b.mapper.offset,e.b.integral.bias))
    begin(e);assert not e.raw.sent
    e.tick(1900)
    r=e.c.state()['holding_probe']
    assert r['status']=='completed' and r['withdrawal_confirmed'] and not r['active']
    assert not r['physical_precision_accepted']
    assert (e.c.frames(),e.b.mapper.offset,e.b.integral.bias)==before
    assert not e.c.state()['motor_velocity_guard']['armed']
    assert e.c._q.tolist()==Q
    torques={tuple(v['torque']) for v in e.raw.sent}
    assert torques=={(0.,)*6,tuple(r['additive_torque'])}
    assert max(map(abs,r['additive_torque']))<.01
    assert all(v['q']==Q and v['kp']==KP and v['kd']==KD and not any(v['dq']) for v in e.raw.sent)


@pytest.mark.parametrize('action',['move','servo','frames','settings','freedrive','enable','gripper','gain','profile','acquire'])
def test_same_owner_cannot_mutate_an_active_probe(rig,action):
    e=rig;token=begin(e)
    actions={'move':lambda:e.c.movej(Q),'servo':lambda:e.c.servo_joints(Q),
             'frames':lambda:e.c.configure_frames(tool={'position':[0,0,.1],'orientation':[0,0,0,1]}),
             'settings':lambda:e.c.configure_settings({'integral.rate':.001}),
             'freedrive':lambda:e.c.freedrive(True),'enable':e.c.enable,
             'gripper':lambda:e.c.gripper(.01),'gain':lambda:e.c.holding_damping(KD),
             'profile':lambda:e.c.save_settings('temporary'),
             'acquire':lambda:e.c.acquire_control('other',30)}
    with control_scope(token),pytest.raises(RuntimeError):actions[action]()
    assert not e.raw.sent


@pytest.mark.parametrize('how',['stop','lease','velocity','displacement','effort','scheduler','native_gain','can_failure'])
def test_fault_or_stop_never_refreshes_nonzero_effort(rig,how):
    e=rig;begin(e);pulse(e);before=len(e.raw.sent)
    if how=='stop':e.c.stop()
    elif how=='lease':e.c.control_lease._deadline=e.now[0]
    elif how=='velocity':e.raw.velocity[3]=.021
    elif how=='displacement':e.raw.q[3]+=.004
    elif how=='effort':e.raw.efforts[3]+=.31
    elif how=='native_gain':e.raw.driver['applied_kp'][3]+=.1
    elif how=='can_failure':e.raw.driver['can_tx_confirmation']['failed']=True
    e.tick(dt=.04 if how=='scheduler' else .005)
    assert all(not any(v['torque']) for v in e.raw.sent[before:])
    assert e.c.state()['holding_probe']['error']
    assert e.c._q.tolist()==Q and e.raw.kp==KP and e.raw.kd==KD


def test_stop_waits_for_native_zero_ack_and_does_not_restore_an_old_pulse(rig):
    e=rig;begin(e);pulse(e)
    e.raw.auto_ack=False;e.c.stop();e.tick(100)
    assert e.c.state()['holding_probe']['active']
    assert not e.c.state()['holding_probe']['withdrawal_confirmed']
    with pytest.raises(RuntimeError):e.c.acquire_control('new-owner',30)
    # Native timeout zeros stale effort while the publisher cannot get an ack.
    e.raw.driver['mit_target_torque']=[0.]*6;e.raw.driver['output_torque']=[0.]*6
    e.raw.driver['can_tx_frames']+=6
    e.tick(2)
    r=e.c.state()['holding_probe']
    assert not r['active'] and r['status']=='aborted' and r['withdrawal_confirmed']
    assert all(not any(v['torque']) for v in e.raw.sent[-100:])


def test_missing_feedback_waits_for_native_timeout_without_publishing(rig):
    e=rig;begin(e);pulse(e);before=len(e.raw.sent)
    e.raw.age=.06;e.tick(30)
    assert len(e.raw.sent)==before and e.c._holding_probe.locked
    e.raw.age=.001
    e.raw.driver['mit_target_torque']=[0.]*6;e.raw.driver['output_torque']=[0.]*6
    e.raw.driver['can_tx_frames']+=6
    e.tick(3)
    assert not e.c._holding_probe.locked
    assert not any(e.raw.driver['mit_target_torque'])


def test_explicit_disable_requires_confirmed_disabled_state(rig):
    e=rig;token=begin(e);pulse(e)
    with control_scope(token):e.c.disable()
    e.tick()
    r=e.c.state()['holding_probe']
    assert not r['active'] and r['disabled_confirmed']
    assert not r['withdrawal_confirmed'] and r['status']=='aborted'


def test_shutdown_withdraws_effort_before_checkpoint_and_hold(rig,monkeypatch):
    e=rig;begin(e);pulse(e)
    def checkpoint():assert not any(e.raw.driver['mit_target_torque'])
    monkeypatch.setattr(e.b,'_checkpoint',checkpoint)
    e.c.close()
    assert not any(e.raw.sent[-1]['torque']) and e.raw.held[0]==Q


def test_failed_pulse_ack_withdraws_without_retry(rig):
    e=rig;begin(e);e.tick(999);e.raw.auto_ack=False;e.tick(60)
    assert e.c.state()['holding_probe']['error']=='Native probe acknowledgement timed out'
    assert not any(e.raw.sent[-1]['torque'])


def test_one_fast_frame_during_baseline_latches_rejection_despite_later_quiet(rig):
    e=rig;begin(e);e.tick(200)
    e.raw.velocity[3]=.03;e.now[0]+=.001;e.receiver.refresh()
    e.raw.velocity[3]=0.;e.tick(1200)
    r=e.c.state()['holding_probe']
    assert r['status']=='aborted' and r['guard']['event']['velocity_rad_s']==.03
    assert not any(any(v['torque']) for v in e.raw.sent)
    assert e.b.velocity_guard_status()['armed']


def test_close_refuses_to_replace_a_foreign_target(rig):
    e=rig;begin(e);pulse(e)
    e.raw.driver['mit_target'][3]+=.001
    count=len(e.raw.sent)
    with pytest.raises(RuntimeError,match='ownership'):e.c.close()
    assert not e.c._closed.is_set() and len(e.raw.sent)==count
    assert e.raw.held is None


def test_transient_probe_does_not_change_static_gain_recognition_rules(rig):
    from piper_control.backends.retained_gain_observation import identify_retained_gains
    e=rig;begin(e);pulse(e)
    with pytest.raises(ValueError,match='static MIT hold'):
        identify_retained_gains(e.raw.driver,Q,[dict(kp=KP,kd=KD)])


def test_zero_target_echo_with_pending_can_does_not_complete_withdrawal(rig):
    e=rig;begin(e);pulse(e);e.c.stop()
    e.raw.driver['can_tx_confirmation']['pending']=1
    e.tick(50)
    assert not any(e.raw.driver['mit_target_torque'])
    assert e.c._holding_probe.locked and not e.c.state()['holding_probe']['withdrawal_confirmed']
    e.raw.driver['can_tx_confirmation']['pending']=0
    e.tick(2)
    assert not e.c._holding_probe.locked and e.c.state()['holding_probe']['withdrawal_confirmed']


def test_scheduled_timestamp_before_http_start_is_not_a_clock_reversal(rig):
    e=rig
    scheduled=e.now[0]-.01
    begin(e)
    # Model the control thread sampling time, then waiting behind the HTTP
    # start's controller lock. Its actual evaluation clock is still monotonic.
    e.c._tick(scheduled,.005)
    assert e.c._holding_probe.record['status']=='baseline'
    assert e.c._holding_probe.record['error'] is None
    assert all(not any(v['torque']) for v in e.raw.sent)
    e.tick(1900)
    r=e.c.state()['holding_probe']
    assert r['status']=='completed'
    times=[x['monotonic'] for x in r['transitions']]
    assert times==sorted(times)


@pytest.mark.parametrize('gain',['kp','kd'])
def test_positive_float_gain_that_quantizes_inactive_is_rejected(rig,gain):
    e=rig
    if gain=='kp':e.raw.kp[3]=.001
    else:
        values=KD[:];values[3]=.0001;e.b._set_holding_damping(values)
    e.raw.acknowledge()
    with pytest.raises(RuntimeError,match='positively quantized'):begin(e)
    assert not e.raw.sent and not e.b.velocity_guard_status()['armed']


@pytest.mark.parametrize('change',[{'joint':True},{'joint':7},{'direction':0},{'direction':True},
                                   {'baseline_s':4.9},{'pulse_s':float('nan')},{'recovery_s':31.}])
def test_invalid_requests_do_not_arm_guard_or_send_effort(rig,change):
    e=rig
    with pytest.raises(ValueError):begin(e,**change)
    assert not e.raw.sent and not e.b.velocity_guard_status()['armed']


def test_http_requires_lease_and_rejects_extra_unbounded_parameters(rig):
    e=rig;client=TestClient(create_app(e.c))
    assert 'experimental_holding_probe' in client.get('/api/info').json()['capabilities']
    body=dict(joint=4,direction=1,native_identity=IDENTITY)
    assert client.post('/api/experimental/holding-probe',json=body).status_code==409
    assert client.post('/api/experimental/holding-probe',json=dict(body,amplitude=1.)).status_code==422
    assert client.post('/api/experimental/holding-probe',json=dict(body,joint=True)).status_code==422
    assert not e.raw.sent
