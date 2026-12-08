"""Opt-in isolated DDS against the real controller with a fake native keeper."""
import os
import threading
import uuid

import pytest

from piper_control.backends.load_preserving_stiffness import encode_supported_hold
from test_paired_holding_damping import rig, witness, original_witness, EFFORT, IDENTITY

pytestmark = pytest.mark.skipif(os.environ.get('PIPER_TEST_ROS') != '1',
                                reason='Opt-in isolated DDS test')


def test_paired_damping_requires_ros_lease_and_explicit_reverse(rig, monkeypatch):
    assert os.environ.get('ROS_DOMAIN_ID') == '187'
    assert os.environ.get('ROS_LOCALHOST_ONLY') == '1'
    import rclpy
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.signals import SignalHandlerOptions
    from robot_application_toolkit.ros_control import RosControlServer
    from robot_application_toolkit.ros_state import RosRobotClient

    def no_http(*args, **kwargs):
        raise AssertionError('ROS transaction must not fall back to HTTP')
    monkeypatch.setattr('robot_application_toolkit.client.urlopen', no_http)
    e = rig
    namespace = '/paired_damping_' + uuid.uuid4().hex
    context = Context()
    rclpy.init(context=context, signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('paired_damping_test', namespace=namespace, context=context)
    server = RosControlServer(node, e.c)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    client = RosRobotClient(namespace=namespace, timeout=3)
    try:
        before = e.b.paired_hold_checkpoint()
        kd = list(e.raw.kd)
        target = list(kd); target[3] = .9
        frames = encode_supported_hold(e.raw.kp, kd, e.b._actuator, e.raw.driver['gravity_torque'])
        with pytest.raises(RuntimeError, match='CONTROL_REQUIRED'):
            client.paired_holding_damping(target, IDENTITY, EFFORT, frames)
        assert not e.raw.sent
        assert 'experimental_paired_holding_damping' in client.info()['capabilities']
        client.acquire_control('dds-paired-damping', 30)
        result = client.paired_holding_damping(target, IDENTITY, EFFORT, frames)
        e.tick(220)
        client.stop()
        sent = len(e.raw.sent)
        e.tick(20)
        assert len(e.raw.sent) == sent and e.c._holding_damping.locked
        assert e.c.control_lease.snapshot()['active']
        client.release_control()
        client.acquire_control('dds-paired-return', 30)
        client.paired_holding_damping(target, IDENTITY, EFFORT, resume_id=result['id'], restore=True)
        e.tick(650)
        assert e.c.state()['holding_damping']['status'] == 'restored'
        assert e.raw.kd == kd and e.b.paired_hold_checkpoint() == before
        client.release_control()
    finally:
        client.close()
        executor.shutdown()
        thread.join(timeout=3)
        server.close()
        node.destroy_node()
        context.shutdown()
