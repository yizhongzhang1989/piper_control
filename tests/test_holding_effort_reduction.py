"""Injected native retention tests; no physical stopping claim is made."""
import copy
import json
import math
import os

import pytest
from fastapi.testclient import TestClient
from robot_application_toolkit.control_lease import control_scope

from piper_control.backends.hold_gain_preflight import equivalent_effort
from piper_control.backends.load_preserving_stiffness import encode_supported_hold
from piper_control.holding_damping import read_intent
from piper_control.server import create_app
from test_paired_holding_stiffness import PairedRaw, build, witness, original_witness, EFFORT, IDENTITY
from test_hold_effort_reduction import basis


class EffortRaw(PairedRaw):
    def __init__(self):
        super().__init__()
        values=basis()
        self.q=list(values['motor_positions']);self.kp=values['kp'];self.kd=values['kd']
        self.initial_target=list(values['actuator'])
        self.driver.update(mit_target=list(self.initial_target),gravity_torque=values['gravity'])
        self.acknowledge()


@pytest.fixture
def rig(tmp_path,witness):
    e=build(tmp_path,EffortRaw())
    try:yield e
    finally:e.c.close()


def begin(e, **kwargs):
    token=e.c.acquire_control('effort-test',30)['token']
    frames=encode_supported_hold(e.raw.kp,e.raw.kd,e.b._actuator,e.raw.driver['gravity_torque'])
    target=equivalent_effort(frames,e.raw.q,[0.]*6)[0]-.075
    with control_scope(token):
        result=e.c.holding_effort_reduction(1,target,IDENTITY,EFFORT,frames,**kwargs)
    return token,result,target


def recover(e,result,target,restore=False,**kwargs):
    token=e.c.acquire_control('effort-recovery',30)['token']
    with control_scope(token):
        e.c.holding_effort_reduction(1,target,IDENTITY,EFFORT,resume_id=result['id'],restore=restore,**kwargs)
    return token


def test_completed_endpoint_and_acceptance_identify_reference_not_just_gains(rig):
    e=rig;before=e.b.paired_hold_checkpoint();gains=(list(e.raw.kp),list(e.raw.kd))
    token,result,target=begin(e)
    assert not e.raw.sent
    e.tick(650)
    record=read_intent(e.raw.path,e.c._holding_damping.identity())
    rows=record['paired_checkpoints']['candidates']
    assert e.c.state()['holding_damping']['kind']=='fixed_gain_effort_reduction'
    assert record['completed_transition']['pair_index']==len(rows)-1
    assert e.b._actuator==rows[-1]['checkpoint']['actuator_target']!=before['actuator_target']
    assert (e.raw.kp,e.raw.kd)==gains and len(e.raw.sent)==len(rows)-1
    for key in ('nominal_target','tracking_bias','offset'):
        assert e.b.paired_hold_checkpoint()[key]==before[key]
    with control_scope(token):e.c.holding_gains_accept(result['id'],*gains,IDENTITY)
    e.tick(550)
    saved=read_intent(e.raw.path,e.c._holding_damping.identity())
    assert not saved['requires_restore'] and saved['accepted']['pair_index']==len(rows)-1
    assert saved['accepted']['actuator']==rows[-1]['checkpoint']['actuator_target']


@pytest.mark.parametrize('boundary',['stop','release','expiry'])
def test_interruption_freezes_reference_until_explicit_resume(rig,boundary):
    e=rig;token,result,target=begin(e);e.tick(260)
    retained=list(e.b._actuator);sent=len(e.raw.sent)
    assert sent>0 and e.c._holding_damping.active
    if boundary=='stop':e.c.stop()
    elif boundary=='release':
        with control_scope(token):e.c.release_control()
    else:e.now[0]+=31
    e.tick(10)
    assert not e.c._holding_damping.active and e.c._holding_damping.locked
    assert len(e.raw.sent)==sent and e.b._actuator==retained
    recover(e,result,target);e.tick(650)
    assert e.c._holding_damping.error is None and not e.c._holding_damping.active


@pytest.mark.parametrize('phase',['before','after'])
def test_ambiguous_publication_close_and_restart_reconcile_actual_native_reference(tmp_path,witness,phase):
    e=build(tmp_path,EffortRaw());token,result,target=begin(e);e.tick(250)
    e.raw.publication_failure=phase;e.tick(80)
    assert not e.c._holding_damping.active
    retained=copy.deepcopy(e.raw.driver);sent=len(e.raw.sent)
    e.c.close();assert len(e.raw.sent)==sent
    raw=e.raw;raw.publication_failure=None;raw.initial_target=list(retained['mit_target'])
    restarted=build(tmp_path,raw,capture=False)
    try:
        assert len(raw.sent)==sent and restarted.b._actuator==retained['mit_target']
        recover(restarted,result,target);restarted.tick(650)
        assert restarted.c._holding_damping.error is None
    finally:restarted.c.close()


@pytest.mark.parametrize('when',['before_accept','during_accept'])
def test_known_earlier_reference_cannot_be_accepted_with_identical_gains(rig,when):
    e=rig;token,result,target=begin(e);e.tick(650)
    if when=='during_accept':
        with control_scope(token):e.c.holding_gains_accept(result['id'],e.raw.kp,e.raw.kd,IDENTITY)
    row=e.c._holding_damping.record['paired_checkpoints']['candidates'][1]
    e.b._adopt_paired_checkpoint(row,durable=True)
    e.raw.driver['mit_target']=list(row['checkpoint']['actuator_target'])
    if when=='before_accept':
        with control_scope(token),pytest.raises(RuntimeError,match='final native pair'):
            e.c.holding_gains_accept(result['id'],e.raw.kp,e.raw.kd,IDENTITY)
    else:e.tick(550)
    assert e.c._holding_damping.locked
    assert not json.loads(e.raw.path.read_text()).get('accepted')


@pytest.mark.parametrize('field',['completed_transition','acceptance_requested','accepted'])
@pytest.mark.parametrize('fault',['missing','index','actuator'])
def test_durable_endpoint_forgery_is_rejected(rig,field,fault):
    e=rig;token,result,target=begin(e);e.tick(650)
    with control_scope(token):e.c.holding_gains_accept(result['id'],e.raw.kp,e.raw.kd,IDENTITY)
    e.tick(550)
    saved=json.loads(e.raw.path.read_text())
    if fault=='missing':saved[field].pop('actuator')
    elif fault=='index':saved[field]['pair_index']=0
    else:saved[field]['actuator']=saved['paired_checkpoints']['candidates'][0]['checkpoint']['actuator_target']
    e.raw.path.write_text(json.dumps(saved))
    with pytest.raises(ValueError,match='complete native pair'):
        read_intent(e.raw.path,e.c._holding_damping.identity())


def test_explicit_reverse_restores_original_pair_without_rebasing(rig):
    e=rig;before=e.b.paired_hold_checkpoint()
    token,result,target=begin(e);e.tick(650);e.c.stop()
    recover(e,result,target,restore=True);e.tick(650)
    assert e.b.paired_hold_checkpoint()==before
    assert not e.c._holding_damping.locked


@pytest.mark.parametrize('joint',[1,4])
def test_late_velocity_fault_requires_explicit_endpoint_recovery_without_replaying_pairs(rig,joint):
    e=rig;token=e.c.acquire_control('late-fault-test',30)['token']
    frames=encode_supported_hold(e.raw.kp,e.raw.kd,e.b._actuator,e.raw.driver['gravity_torque'])
    initial=equivalent_effort(frames,e.raw.q,[0.]*6)[joint-1]
    target=initial-math.copysign(.075,initial)
    with control_scope(token):
        result=e.c.holding_effort_reduction(joint,target,IDENTITY,EFFORT,frames)
    e.tick(650)
    operation=e.c._holding_damping
    assert not operation.active and operation.locked and operation.error is None
    held=e.b.paired_hold_checkpoint();sent=len(e.raw.sent)
    generation=e.c.state()['motor_velocity_guard']['generation']

    # A later pulse must still latch even though the transition has completed.
    e.raw.velocity[joint-1]=.067;e.tick()
    e.raw.velocity[joint-1]=0.;e.tick(20)
    assert e.c.state()['mode']=='fault'
    assert e.c.state()['motor_velocity_guard']['event']['velocity_rad_s']==.067
    assert e.b.paired_hold_checkpoint()==held and len(e.raw.sent)==sent
    with control_scope(token),pytest.raises(RuntimeError,match='faulted velocity monitor'):
        e.c.holding_gains_accept(result['id'],e.raw.kp,e.raw.kd,IDENTITY)
    with control_scope(token):e.c.release_control()
    e.tick(20)
    assert operation.locked and len(e.raw.sent)==sent

    token=e.c.acquire_control('explicit-endpoint-recovery',30)['token']
    with control_scope(token):
        resumed=e.c.holding_effort_reduction(joint,target,IDENTITY,EFFORT,resume_id=result['id'])
    assert resumed['status']=='observing_paired_baseline'
    assert e.c.state()['motor_velocity_guard']['generation']>generation
    e.tick(150)
    assert not operation.active and operation.error is None and operation.locked
    assert e.b.paired_hold_checkpoint()==held and len(e.raw.sent)==sent
    with control_scope(token):e.c.holding_gains_accept(result['id'],e.raw.kp,e.raw.kd,IDENTITY)
    e.tick(550)
    assert e.c.state()['holding_damping']['status']=='accepted'
    assert e.b.paired_hold_checkpoint()==held
    # Normal idle publication resumes only with the identical terminal hold.
    assert all(command['q']==held['actuator_target'] and command['dq']==command['torque']==[0.]*6
               and command['kp']==e.raw.kp and command['kd']==e.raw.kd for command in e.raw.sent[sent:])


def test_resume_cannot_change_operation_or_endpoint(rig):
    e=rig;token,result,target=begin(e);e.tick(250);e.c.stop()
    with pytest.raises(RuntimeError,match='operation or effort endpoint'):
        recover(e,result,target+.01)
    e.c.stop()
    token=e.c.acquire_control('wrong-kind',30)['token']
    with control_scope(token),pytest.raises(RuntimeError,match='operation or effort endpoint'):
        e.c.paired_holding_stiffness(e.raw.kp,IDENTITY,EFFORT,resume_id=result['id'])


def test_http_effort_contract_requires_lease_and_rejects_coercion_or_extra_fields(rig):
    e=rig;client=TestClient(create_app(e.c))
    payload=dict(joint=1,target_equivalent_nm=.4,native_identity=IDENTITY,effort_limits=EFFORT)
    endpoint='/api/experimental/holding-effort-reduction'
    assert client.post(endpoint,json=payload).status_code==409
    for key,value in [('joint',True),('joint',1.0),('target_equivalent_nm',True),
                      ('target_equivalent_nm','0.4'),('duration_s',3.0),('restore',1),('unknown',0)]:
        assert client.post(endpoint,json=dict(payload,**{key:value})).status_code==422
    assert not e.raw.sent


def test_physical_change_cannot_turn_reduction_into_increasing_effort(rig):
    e=rig;token,result,target=begin(e);e.tick(250)
    operation=e.c._holding_damping
    value=operation._observe()
    # A changed velocity would make this exact position-word reduction increase
    # equivalent effort. Exercise the publication guard independently of the
    # tighter whole-transaction velocity monitor.
    value['motor_velocity'][0]=1.
    with pytest.raises(RuntimeError,match='no longer reduces'):
        operation._paired_output_guard(value,operation.sequence_index+1)


@pytest.mark.skipif(os.environ.get('PIPER_TEST_ROS')!='1',reason='explicit isolated DDS opt-in required')
def test_real_dds_routes_the_leased_transaction_and_acceptance_without_http(rig,monkeypatch):
    import threading
    import rclpy
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from robot_application_toolkit.ros_control import RosControlServer
    from robot_application_toolkit.ros_state import RosRobotClient
    e=rig
    monkeypatch.setattr('robot_application_toolkit.client.urlopen',
                        lambda *a,**k:pytest.fail('ROS must never fall back to HTTP'))
    context=Context();rclpy.init(context=context)
    node=rclpy.create_node('effort_recovery_test',namespace='/test_effort_recovery',context=context)
    server=RosControlServer(node,e.c)
    executor=SingleThreadedExecutor(context=context);executor.add_node(node)
    thread=threading.Thread(target=executor.spin,daemon=True);thread.start()
    client=RosRobotClient(namespace='/test_effort_recovery',timeout=5)
    try:
        frames=encode_supported_hold(e.raw.kp,e.raw.kd,e.b._actuator,e.raw.driver['gravity_torque'])
        target=equivalent_effort(frames,e.raw.q,[0.]*6)[0]-.075
        assert 'experimental_holding_effort_reduction' in client.info()['capabilities']
        with pytest.raises(RuntimeError,match='CONTROL_REQUIRED'):
            client.holding_effort_reduction(1,target,IDENTITY,EFFORT,frames)
        assert not e.raw.sent
        client.acquire_control('dds-effort',30)
        result=client.holding_effort_reduction(1,target,IDENTITY,EFFORT,frames)
        e.tick(650)
        state=client.query_state()['holding_damping']
        assert state['kind']=='fixed_gain_effort_reduction' and state['requires_restore']
        assert not state['active'] and state['error'] is None
        held=e.b.paired_hold_checkpoint();sent=len(e.raw.sent)
        e.raw.velocity[0]=.067;e.tick();e.raw.velocity[0]=0.;e.tick(20)
        assert client.query_state()['mode']=='fault'
        with pytest.raises(RuntimeError,match='faulted velocity monitor'):
            client.holding_gains_accept(result['id'],e.raw.kp,e.raw.kd,IDENTITY)
        client.release_control();client.acquire_control('dds-explicit-endpoint-recovery',30)
        client.holding_effort_reduction(1,target,IDENTITY,EFFORT,resume_id=result['id'])
        e.tick(150)
        assert e.b.paired_hold_checkpoint()==held and len(e.raw.sent)==sent
        client.holding_gains_accept(result['id'],e.raw.kp,e.raw.kd,IDENTITY)
        e.tick(550)
        assert client.query_state()['holding_damping']['status']=='accepted'
        client.release_control()
    finally:
        client.close();executor.shutdown();thread.join(timeout=5)
        server.close();node.destroy_node();rclpy.shutdown(context=context)
