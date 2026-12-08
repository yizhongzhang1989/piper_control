"""Received-frame damping guards with injected CAN; no physical IO."""
import json
import os
import struct

import pytest
from robot_application_toolkit.control_lease import control_scope

from piper_control.holding_damping import read_intent
from test_declared_holding_damping import IDENTITY, LegacyRaw, witness
from test_holding_damping import KD, KP, Q, WANTED, Raw
from test_holding_stiffness import build


class MonitoredRaw(LegacyRaw):
    def command(self,q,dq=None,torque=None):
        if self.path is not None:
            record=json.loads(self.path.read_text())
            if record['requires_restore']:
                assert record['schema_version']==9 and record['motor_velocity_limit']==.02
                assert dict(kp=self.kp,kd=self.kd) in record['gain_observation']['candidates']
        Raw.command(self,q,dq,torque)


@pytest.fixture
def rig(tmp_path,witness):
    e=build(tmp_path,MonitoredRaw())
    try:yield e
    finally:e.c.close()


def begin(e):
    token=e.c.acquire_control('monitored-damping-test',30)['token']
    with control_scope(token):e.c.holding_damping(WANTED,native_identity=IDENTITY)
    return token


def spike(e):
    t=e.now[0]
    for delta,v in [(.001,21),(.002,0)]:
        e.receiver.cache.update(0x255,struct.pack('>hhi',v,0,200),t+delta,t+delta)


@pytest.mark.parametrize('stage',['ramping','held','restoring'])
def test_between_tick_pulse_freezes_and_explicit_restore_rearms(rig,stage):
    e=rig;token=begin(e)
    assert not e.raw.sent
    assert e.c.state()['holding_damping']['received_frame_monitoring']
    e.tick(100 if stage=='ramping' else 1200)
    if stage=='restoring':
        with control_scope(token):e.c.holding_damping(restore=True)
        e.tick(100)
    held=list(e.raw.kd);generation=e.c.state()['motor_velocity_guard']['generation']
    spike(e);e.tick(20)
    state=e.c.state()
    assert state['mode']=='fault' and state['motor_velocity_guard']['event']['velocity_rad_s']==.021
    assert e.raw.kd==held and e.c._holding_damping.locked and not e.c._holding_damping.active
    e.c.stop();token=e.c.acquire_control('explicit-monitored-restore',30)['token']
    with control_scope(token):e.c.holding_damping(restore=True)
    assert e.c.state()['motor_velocity_guard']['generation']>generation
    e.tick(1200)
    assert e.raw.kd==KD and not e.c._holding_damping.locked
    assert not e.c.state()['motor_velocity_guard']['armed']
    assert all(x['q']==Q and x['kp']==KP for x in e.raw.sent)


def test_monitor_start_failure_keeps_durable_recovery_lock_without_gain_command(rig,monkeypatch):
    e=rig
    def fail(limit):
        raise RuntimeError('Injected receiver cannot arm')
    monkeypatch.setattr(e.b,'configure_velocity_guard',fail)
    with pytest.raises(RuntimeError,match='cannot arm'):begin(e)
    assert not e.raw.sent and e.raw.kd==KD
    assert e.c._holding_damping.locked and not e.c._holding_damping.active
    r=read_intent(e.b.holding_damping_path(),e.c._holding_damping.identity())
    assert r['schema_version']==9 and r['requires_restore']


@pytest.mark.parametrize('failure',['silent','disarmed'])
@pytest.mark.parametrize('stage',['ramping','held'])
def test_monitor_loss_blocks_the_next_increment(rig,failure,stage):
    e=rig;begin(e);e.tick(100 if stage=='ramping' else 1200);held=list(e.raw.kd)
    if failure=='disarmed':e.b.configure_velocity_guard(None)
    e.tick(10,refresh=failure!='silent')
    assert e.c._holding_damping.locked and not e.c._holding_damping.active
    # Feedback silence permits at most the already valid interval before timeout.
    if failure=='disarmed':assert e.raw.kd==held
    assert e.c._error


def test_restart_does_not_arm_or_resume_but_restore_uses_new_monitor(tmp_path,witness):
    e=build(tmp_path,MonitoredRaw());begin(e);e.tick(100);held=list(e.raw.kd);e.c.close()
    resumed=build(tmp_path,e.raw)
    try:
        count=len(resumed.raw.sent);resumed.tick(20)
        assert resumed.raw.kd==held and not resumed.c._holding_damping.active
        assert all(x['q']==Q and x['kp']==KP and x['kd']==held for x in resumed.raw.sent[count:])
        assert not resumed.c.state()['motor_velocity_guard']['armed']
        token=resumed.c.acquire_control('restart-explicit-restore',30)['token']
        with control_scope(token):resumed.c.holding_damping(restore=True)
        assert resumed.c.state()['motor_velocity_guard']['armed']
        resumed.tick(1200)
        assert resumed.raw.kd==KD and not resumed.c._holding_damping.locked
    finally:resumed.c.close()


@pytest.mark.parametrize('damage',['limit','missing','downgrade','candidate'])
def test_corrupted_monitor_contract_cannot_be_loaded(rig,damage):
    e=rig;begin(e);path=e.b.holding_damping_path();record=json.loads(path.read_text())
    if damage=='limit':record['motor_velocity_limit']=.15
    elif damage=='missing':record.pop('motor_velocity_limit')
    elif damage=='downgrade':record['schema_version']=2
    else:record['gain_observation']['candidates'].pop()
    path.write_text(json.dumps(record))
    with pytest.raises(ValueError):read_intent(path,e.c._holding_damping.identity())


def test_acceptance_retains_monitor_until_fresh_window_finishes(rig):
    e=rig;token=begin(e);e.tick(1200)
    assert e.c.state()['motor_velocity_guard']['armed']
    with control_scope(token):
        e.c.holding_gains_accept(e.c._holding_damping.record['id'],KP,WANTED,IDENTITY)
    e.tick(1200)
    assert e.c._holding_damping.status=='accepted' and not e.c._holding_damping.locked
    assert e.raw.kd==WANTED and not e.c.state()['motor_velocity_guard']['armed']
    assert read_intent(e.b.holding_damping_path(),e.c._holding_damping.identity())['schema_version']==9


@pytest.mark.skipif(os.environ.get('PIPER_TEST_ROS')!='1',reason='explicit isolated DDS opt-in required')
def test_real_dds_pulse_stop_and_explicit_restore_without_http(rig,monkeypatch):
    import threading
    import rclpy
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from robot_application_toolkit.ros_control import RosControlServer
    from robot_application_toolkit.ros_state import RosRobotClient
    e=rig
    monkeypatch.setattr('robot_application_toolkit.client.urlopen',
                        lambda *a,**k:pytest.fail('ROS must not fall back to HTTP'))
    context=Context();rclpy.init(context=context)
    node=rclpy.create_node('monitored_damping_test',namespace='/test_monitored_damping',context=context)
    server=RosControlServer(node,e.c)
    executor=SingleThreadedExecutor(context=context);executor.add_node(node)
    thread=threading.Thread(target=executor.spin,daemon=True);thread.start()
    client=RosRobotClient(namespace='/test_monitored_damping',timeout=5)
    try:
        client.info()
        with pytest.raises(RuntimeError,match='CONTROL_REQUIRED'):
            client.holding_damping(WANTED,native_identity=IDENTITY)
        assert not e.raw.sent
        client.acquire_control('dds-monitored-damping',30)
        client.holding_damping(WANTED,native_identity=IDENTITY);e.tick(100)
        assert client.query_state()['holding_damping']['received_frame_monitoring']
        held=list(e.raw.kd);spike(e);e.tick(20)
        s=client.query_state()
        assert s['mode']=='fault' and s['motor_velocity_guard']['event']['velocity_rad_s']==.021
        assert e.raw.kd==held and s['holding_damping']['requires_restore']
        client.stop();client.release_control();client.acquire_control('dds-damping-recovery',30)
        client.restore_holding_gains();e.tick(1200)
        s=client.query_state()
        assert e.raw.kd==KD and s['holding_damping']['status']=='restored'
        assert not s['motor_velocity_guard']['armed']
        client.release_control()
    finally:
        client.close();executor.shutdown();thread.join(timeout=5)
        server.close();node.destroy_node();rclpy.shutdown(context=context)
