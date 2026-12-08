"""Opt-in real DDS boundary test with a fake driver; never opens CAN.

Native DriverNode/MockArm behavior is tested separately in test_cpp_driver.
This test exercises the actual Python HardwareBackend subscriptions, publishers
and asynchronous service future, not firmware behavior or mechanical motion.
"""
import gc
import json
import os
import threading
import time
from types import SimpleNamespace
import uuid

import pytest
import yaml

from piper_control.backends.firmware_joint import FirmwareJointTransport
from piper_control.backends.hardware import HardwareBackend
from test_firmware_joint import RawFirmware


pytestmark = pytest.mark.skipif(os.environ.get('PIPER_TEST_ROS') != '1',
                                reason='Opt-in isolated DDS test')


def wait_for(predicate, timeout=2.):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return
        time.sleep(.005)
    raise AssertionError('Isolated DDS condition did not arrive')


@pytest.fixture
def ros_driver(tmp_path):
    # Fixed isolated domain plus a random namespace and nonphysical lock name.
    # No subprocess/driver launch, CAN access, enable or gripper service exists.
    assert os.environ.get('ROS_DOMAIN_ID') == '187', 'Use isolated DDS domain 187'
    assert os.environ.get('ROS_LOCALHOST_ONLY') == '1'
    # Collect unrelated earlier test cycles before any live DDS/hold thread.
    # A full-suite generation-2 pause otherwise stalls this in-process fake
    # driver and controller together, correctly tripping their 50 ms guard.
    # Automatic GC and all production freshness/acknowledgement limits remain
    # enabled throughout the scenario; a later pause must still fail closed.
    gc.collect()
    import rclpy
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from rclpy.signals import SignalHandlerOptions
    from sensor_msgs.msg import JointState
    from std_msgs.msg import String
    from piper_x_interfaces.msg import ArmStatus, JointCommand, MitCommand
    from piper_x_interfaces.srv import SetMode

    identity = 'firmware_test_' + uuid.uuid4().hex
    namespace = '/' + identity
    config_dir = tmp_path / 'config'
    config_dir.mkdir(parents=True)
    fake = RawFirmware()
    fake.declared_gain_feedback = False
    retained_kp, retained_kd = [23., 24., 25., 4., 3., 2.], [3., 4., 5., .6, .4, .2]
    fake.native.update(mit_target_kp=retained_kp, mit_target_kd=retained_kd)
    gain_messages = []
    generations = []
    config_path = config_dir / 'test.yaml'
    config_path.write_text(yaml.safe_dump(dict(
        id='test', namespace=namespace, can_port=identity, kp=fake.kp, kd=fake.kd, end_effector='none')))
    context = Context()
    rclpy.init(context=context, signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node(identity, context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    lock, done = threading.RLock(), threading.Event()
    topic = lambda name: namespace + '/' + name
    joints = node.create_publisher(JointState, topic('joint_states_feedback'), 1)
    status = node.create_publisher(ArmStatus, topic('arm_status'), 1)
    control = node.create_publisher(String, topic('control_state'), 1)

    def publish():
        with lock:
            if fake.declared_gain_feedback:
                fake.native['can_tx_frames'] = fake.native.get('can_tx_frames', 0) + 12
            joint = JointState()
            joint.name = ['joint'+str(i) for i in range(1, 7)]
            joint.position, joint.velocity, joint.effort = list(fake.q), [0.]*6, [0.]*6
            firmware = ArmStatus()
            for key, value in fake.fw.items():
                setattr(firmware, key, value)
            firmware.motor_enabled, firmware.motor_enable_valid = [True]*6, [True]*6
            firmware.feedback_age = [0.]*11
            joints.publish(joint)
            status.publish(firmware)
            control.publish(String(data=json.dumps(fake.native)))

    def mit(message):
        with lock:
            generations.append(('mit', message.physical_teach_generation))
            gain_messages.append((list(message.kp), list(message.kd)))
            fake.command(list(message.position), list(message.velocity), list(message.torque))
            fake.native.update(mit_target_kp=list(message.kp),mit_target_kd=list(message.kd),
                               applied_kp=[v*3 for v in message.kp],
                               applied_kd=[v*3**.5 for v in message.kd])
            if fake.declared_gain_feedback:
                from piper_x_driver import _core
                multipliers=[_core.adaptive_stiffness_scale(t-q,2.,.08,3.)
                             for t,q in zip(message.position,fake.q)]
                fake.native.update(applied_kp=[k*m for k,m in zip(message.kp,multipliers)],
                                   applied_kd=[d*m**.5 for d,m in zip(message.kd,multipliers)])
                fake.native.pop('mit_target_kp');fake.native.pop('mit_target_kd')

    def joint(message):
        with lock:
            generations.append(('joints', message.physical_teach_generation))
            fake.firmware_send_joints(list(message.position), int(message.speed_percent))

    def mode(request, response):
        with lock:
            generations.append(('mode', request.physical_teach_generation))
            fake.modes.append(request.mode)
            if request.mode == 'resume_physical_teach':
                # Transport fixture only: native handshake is covered by vCAN/C++.
                assert request.physical_teach_generation == fake.native['physical_teach']['generation']
                fake.native['physical_teach']['pending'] = False
                fake.native.update(mode='mit', mit_ready=True, mit_target=fake.motor())
                fake.fw.update(ctrl_mode=1, mode_feedback=6, teach_status=2)
            else:
                fake._apply(request.mode)
        response.success, response.message = True, 'fake driver only'
        return response

    node.create_subscription(MitCommand, topic('command/mit'), mit,
                             QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
    node.create_subscription(JointCommand, topic('command/joints'), joint, 1)
    node.create_service(SetMode, topic('set_mode'), mode)
    timer = node.create_timer(.01, publish)

    def spin():
        while not done.is_set():
            executor.spin_once(timeout_sec=.02)
    thread = threading.Thread(target=spin, daemon=True)
    thread.start()
    raw = None
    try:
        raw = HardwareBackend(config_path, launch_driver=False, timeout=3.)
        assert fake.sent == [] and fake.modes == []  # Connecting has no command side effects.
        yield SimpleNamespace(raw=raw, config_path=config_path, transport=FirmwareJointTransport(raw), fake=fake,
                              node=node, topic=topic, lock=lock, timer=timer,
                              retained_gains=(retained_kp, retained_kd), gain_messages=gain_messages,
                              generations=generations)
    finally:
        if raw is not None:
            raw.close()
        done.set()
        thread.join(timeout=2.)
        executor.shutdown(timeout_sec=1.)
        node.destroy_node()
        context.shutdown()


def test_real_dds_prepares_revision_and_preserves_output_motor_coordinates(ros_driver):
    e = ros_driver
    revision = e.raw.firmware_snapshot()['extra']['driver']['mit_target_revision']
    assert e.transport.enter(e.raw.initial_target) == e.fake.q
    assert e.raw.firmware_snapshot()['extra']['driver']['mit_target_revision'] > revision
    assert e.fake.sent[-1][0] == e.fake.motor()
    target = list(e.fake.q)
    target[0] += .002
    e.transport.send(target, 2)
    wait_for(lambda: e.raw.firmware_snapshot()['extra']['driver']['joint_stream_target'] == target)
    assert e.fake.joint_sent[-1] == (target, 2)
    assert e.transport.hold() == target
    motor = e.fake.motor()
    assert e.transport.restore(motor) == motor
    assert e.raw.read()['command_ready']
    assert e.fake.modes == ['joint_stream', 'joint_stream_hold', 'mit']
    # A late completed return is adopted without a duplicate same-mode request.
    assert e.transport.restore(motor) == motor
    assert len(e.fake.modes) == 3


def test_real_dds_first_keepalive_preserves_retained_logical_gains(ros_driver):
    e = ros_driver
    assert (e.raw.kp, e.raw.kd) == e.retained_gains
    assert e.raw.kp != e.fake.kp
    e.raw.command(e.raw.initial_target)
    wait_for(lambda: bool(e.gain_messages))
    assert all(pair == e.retained_gains for pair in e.gain_messages)
    assert e.fake.sent[0][0] == e.raw.initial_target


def test_real_dds_competing_producer_and_stale_telemetry_refuse_handoff(ros_driver):
    from piper_x_interfaces.msg import JointCommand
    e = ros_driver
    extra = e.node.create_publisher(JointCommand, e.topic('command/joints'), 1)
    wait_for(lambda: e.raw._node.count_publishers(e.topic('command/joints')) == 2)
    with pytest.raises(RuntimeError, match='one discovered publisher'):
        e.raw.firmware_request_mode('joint_stream')
    assert e.fake.modes == []
    e.node.destroy_publisher(extra)
    e.timer.cancel()
    wait_for(lambda: e.raw.firmware_snapshot()['extra']['driver_age'] > .21)
    before = len(e.fake.sent)
    with pytest.raises(RuntimeError, match='Fresh driver feedback'):
        e.transport.enter(e.raw.initial_target)
    assert len(e.fake.sent) == before and e.fake.modes == []


def test_real_dds_holding_damping_ack_stop_and_restore(ros_driver,tmp_path):
    from piper_control.backends.motor_feedback import EncoderSample
    from piper_control.backends.tracking import TrackingBackend
    from piper_control.controller import RobotController
    from piper_control.model import RobotModel
    from robot_application_toolkit.control_lease import control_scope
    e=ros_driver
    with e.lock:
        e.fake.native.update(configuration={'s_a':2},gravity_scale_applied=0.,friction_scale_applied=0.,
            s_a_applied=2.,friction_torque=[0.]*6,output_torque=[0.]*6,
            applied_kp=[v*3 for v in e.raw.kp],applied_kd=[v*3**.5 for v in e.raw.kd])
    wait_for(lambda:'configuration' in e.raw.read()['extra']['driver'])
    receiver=SimpleNamespace(sample=lambda:EncoderSample(tuple(e.fake.motor()),tuple(e.fake.q),(0.,)*6,.001),close=lambda:None)
    b=TrackingBackend(e.raw,{},receiver=receiver,feedforward=SimpleNamespace(last={},evaluate=lambda *args:[0.]*6),state_path=tmp_path/'damping.json')
    c=RobotController(b,RobotModel());original=list(e.raw.kd);wanted=list(original);wanted[5]+=.02
    try:
        token=c.acquire_control('dds-damping',30)['token'];c.start()
        with control_scope(token):c.holding_damping(wanted,duration_s=2)
        wait_for(lambda:not c.state()['holding_damping']['active'],timeout=8)
        state=c.state()['holding_damping']
        assert state['requires_restore'] and state['confirmed_kd']==wanted and not state['error']
        c.stop();held=list(e.raw.kd)
        time.sleep(.1);assert e.raw.kd==held
        token=c.acquire_control('dds-restore',30)['token']
        with control_scope(token):c.holding_damping(restore=True,duration_s=2)
        wait_for(lambda:not c.state()['holding_damping']['active'],timeout=8)
        assert c.state()['holding_damping']['status']=='restored' and e.raw.kd==original
        assert e.fake.modes==[] and e.fake.joint_sent==[]
        assert all(q==e.fake.motor() for q,_,_ in e.fake.sent)
    finally:c.close()


@pytest.mark.parametrize('restart',[False,True])
def test_real_dds_declared_damping_keeps_literal_commands_through_reconnect(ros_driver,tmp_path,monkeypatch,restart):
    from piper_x_driver import _core
    from piper_control.backends.motor_feedback import EncoderSample
    from piper_control.backends.tracking import TrackingBackend
    from piper_control.controller import RobotController
    from piper_control.model import RobotModel
    from robot_application_toolkit.control_lease import control_scope
    import piper_control.holding_damping as damping
    import piper_control.backends.retained_gain_observation as observations
    from test_declared_holding_damping import IDENTITY
    # This fake writer has no OS process. Identity checks are separately exercised
    # on an owned dummy process; all command and feedback transport here is DDS.
    class Witness:
        def __init__(self,identity):assert identity==IDENTITY
        def check(self):pass
    monkeypatch.setattr(damping,'NativeGainWitness',Witness)
    monkeypatch.setattr(observations,'NativeGainWitness',Witness)
    monkeypatch.setenv('XDG_STATE_HOME',str(tmp_path/'state'))
    e=ros_driver;original=list(e.raw.kd);kp=list(e.raw.kp);wanted=original[:5]+[original[5]+.02]
    with e.lock:
        e.fake.declared_gain_feedback=True
        multipliers=[_core.adaptive_stiffness_scale(t-q,2.,.08,3.) for t,q in zip(e.fake.motor(),e.fake.q)]
        e.fake.native.update(configuration=dict(s_a=2.,adaptive_stiffness_b=.08,adaptive_stiffness_power=3.),
            gravity_scale_applied=0.,friction_scale_applied=0.,s_a_applied=2.,
            friction_torque=[0.]*6,output_torque=[0.]*6,
            applied_kp=[k*m for k,m in zip(kp,multipliers)],
            applied_kd=[d*m**.5 for d,m in zip(original,multipliers)])
        e.fake.native.pop('mit_target_kp');e.fake.native.pop('mit_target_kd')
    wait_for(lambda:'mit_target_kd' not in e.raw.read()['extra']['driver'])
    def controller(raw):
        receiver=SimpleNamespace(sample=lambda:EncoderSample(tuple(e.fake.motor()),tuple(e.fake.q),(0.,)*6,.001),close=lambda:None)
        backend=TrackingBackend(raw,{},receiver=receiver,feedforward=SimpleNamespace(last={},evaluate=lambda *args:[0.]*6))
        return RobotController(backend,RobotModel())
    c=controller(e.raw)
    try:
        token=c.acquire_control('dds-declared',30)['token'];c.start()
        with control_scope(token):c.holding_damping(wanted,duration_s=2,native_identity=IDENTITY)
        record=json.loads(c.backend.holding_damping_path().read_text())
        if restart:
            wait_for(lambda:e.raw.kd[5]>=original[5]+.004)
            c.stop();held=list(e.raw.kd)
            assert original[5]<held[5]<wanted[5]
            wait_for(lambda:c.state()['holding_damping']['confirmed_kd']==held)
            c.close()
            with e.lock:before=len(e.gain_messages)
            raw=HardwareBackend(e.config_path,launch_driver=False,timeout=3.)
            try:
                assert raw.kd==held and raw.kp==kp
                raw.command(raw.initial_target)
                wait_for(lambda:len(e.gain_messages)>before)
                assert e.gain_messages[before:]==[(kp,held)]
                c=controller(raw);assert c.state()['holding_damping']['requires_restore']
                c.start()
            except BaseException:
                raw.close();raise
        else:
            wait_for(lambda:not c.state()['holding_damping']['active'],timeout=8)
            assert c.state()['holding_damping']['confirmed_kd']==wanted
        state=c.state()['holding_damping']
        assert state['gain_observation_source']=='declared_native_output' and not state['error']
        if restart:token=c.acquire_control('dds-declared-restore',30)['token']
        with control_scope(token):c.holding_damping(restore=True,duration_s=2)
        wait_for(lambda:not c.state()['holding_damping']['active'],timeout=8)
        assert c.state()['holding_damping']['status']=='restored' and c.backend.raw.kd==original
        assert not json.loads(c.backend.holding_damping_path().read_text())['requires_restore']
        assert e.fake.modes==[] and e.fake.joint_sent==[]
        assert all(q==e.fake.motor() for q,_,_ in e.fake.sent)
        allowed=[(v['kp'],v['kd']) for v in record['gain_observation']['candidates']]
        assert all(pair in allowed for pair in e.gain_messages)
    finally:c.close()
