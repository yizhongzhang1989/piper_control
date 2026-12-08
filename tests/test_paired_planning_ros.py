"""Isolated DDS state publication during deliberately paused pure planning."""
import json
import os
import threading
import time
import uuid

import pytest

from piper_control.backends.load_preserving_stiffness import encode_supported_hold
from test_paired_holding_stiffness import EFFORT, IDENTITY, original_witness, rig, witness  # noqa: F401

pytestmark = pytest.mark.skipif(os.environ.get('PIPER_TEST_ROS') != '1',
                                reason='Opt-in isolated DDS test')


def test_ros_state_remains_fresh_while_stiffness_planning_waits(rig, monkeypatch):
    assert os.environ.get('ROS_DOMAIN_ID') == '187'
    assert os.environ.get('ROS_LOCALHOST_ONLY') == '1'
    import rclpy
    from rclpy.callback_groups import ReentrantCallbackGroup
    from rclpy.context import Context
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.signals import SignalHandlerOptions
    from std_msgs.msg import String
    from robot_application_toolkit.ros_control import RosControlServer
    from robot_application_toolkit.ros_state import RosRobotClient
    import piper_control.paired_holding_stiffness as module

    def no_http(*args, **kwargs):
        raise AssertionError('No HTTP fallback in DDS test')

    monkeypatch.setattr('robot_application_toolkit.client.urlopen', no_http)
    original = module.prepare_checkpoint_set
    entered, release = threading.Event(), threading.Event()

    def delayed(*args, **kwargs):
        entered.set()
        if not release.wait(5):
            raise RuntimeError('test did not release planner')
        return original(*args, **kwargs)

    monkeypatch.setattr(module, 'prepare_checkpoint_set', delayed)
    e = rig
    context = Context()
    rclpy.init(context=context, signal_handler_options=SignalHandlerOptions.NO)
    namespace = '/paired_planning_' + uuid.uuid4().hex
    node = rclpy.create_node('paired_planning_test', namespace=namespace, context=context)
    server = RosControlServer(node, e.c, callback_group=ReentrantCallbackGroup())
    pub = node.create_publisher(String, 'state', 1)
    published = []

    def publish():
        msg = String()
        msg.data = json.dumps(e.c.state())
        pub.publish(msg)
        published.append(time.monotonic())

    node.create_timer(.02, publish)
    executor = MultiThreadedExecutor(context=context, num_threads=4)
    executor.add_node(node)
    spin = threading.Thread(target=executor.spin, daemon=True)
    spin.start()
    client = RosRobotClient(namespace=namespace, timeout=4)
    request = None
    result, errors = [], []
    try:
        client.info()
        client.acquire_control('dds-planning', 30)
        client.state()
        target = list(e.raw.kp)
        target[2] += 1.5
        frames = encode_supported_hold(e.raw.kp, e.raw.kd, e.b._actuator,
                                       e.raw.driver['gravity_torque'])

        def start():
            try:
                result.append(client.paired_holding_stiffness(target, IDENTITY, EFFORT, frames))
            except BaseException as exc:
                errors.append(exc)

        request = threading.Thread(target=start)
        request.start()
        assert entered.wait(2)
        start_time = time.monotonic()
        observed = []
        while time.monotonic() - start_time < .45:
            observed.append(client.state()['timestamp'])
            time.sleep(.025)
        assert len(set(observed)) >= 8
        assert sum(t >= start_time for t in published) >= 8
        assert not e.raw.path.exists(), 'pure calculation committed an intent'
        release.set()
        request.join(3)
        assert not request.is_alive() and not errors and len(result) == 1
        client.stop()
        client.paired_holding_stiffness(target, IDENTITY, EFFORT,
                                      resume_id=result[0]['id'], restore=True)
        e.tick(650)
        assert e.c.state()['holding_damping']['status'] == 'restored'
        client.release_control()
    finally:
        release.set()
        if request is not None:
            request.join(3)
        client.close()
        executor.shutdown(timeout_sec=3)
        spin.join(3)
        server.close()
        node.destroy_node()
        context.shutdown()
