"""Isolated real DDS transaction boundary with a stationary injected actuator."""
import os
import threading
import time
import uuid

import numpy as np
import pytest

from piper_control.controller import RobotController
from piper_control.model import RobotModel
from test_controller import StationaryFeedback

pytestmark = pytest.mark.skipif(os.environ.get('PIPER_TEST_ROS') != '1',
                                reason='Opt-in isolated DDS test')


def test_dds_default_direct_target_caps_and_stop(monkeypatch):
    assert os.environ.get('ROS_DOMAIN_ID') == '187'
    assert os.environ.get('ROS_LOCALHOST_ONLY') == '1'
    import rclpy
    from rclpy.context import Context
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.signals import SignalHandlerOptions
    from robot_application_toolkit.ros_control import RosControlServer
    from robot_application_toolkit.ros_state import RosRobotClient
    monkeypatch.setattr('robot_application_toolkit.client.urlopen',
                        lambda *a, **k: pytest.fail('No HTTP fallback'))
    b = StationaryFeedback(); b.name = 'test'
    c = RobotController(b, RobotModel()).start()
    context = Context(); rclpy.init(context=context, signal_handler_options=SignalHandlerOptions.NO)
    namespace = '/direct_target_'+uuid.uuid4().hex
    node = rclpy.create_node('direct_target_test', namespace=namespace, context=context)
    server = RosControlServer(node, c)
    executor = MultiThreadedExecutor(context=context, num_threads=2); executor.add_node(node)
    thread = threading.Thread(target=executor.spin, daemon=True); thread.start()
    client = RosRobotClient(namespace=namespace, timeout=3)
    try:
        assert client.info()['joint_velocity_limits'] == [None]*6
        client.acquire_control('direct-target-dds', 30)
        target = np.array(b.q)+[.4, 0., 0., 0., 0., 0.]
        motion = client.movej(target)  # Existing generic clients send duration=null.
        assert motion['direct_target'] and motion['duration'] == 0
        end = time.monotonic()+2
        while time.monotonic()<end and not np.allclose(b.commands[-1], target): time.sleep(.005)
        np.testing.assert_array_equal(b.commands[-1], target)
        np.testing.assert_array_equal(b.command_velocities[-1], [0.]*6)
        assert client.motion(motion['id'])['status'] == 'running'
        client.stop()
        np.testing.assert_array_equal(b.commands[-1], b.q)
        # An owner's stop retains that owner's lease for subsequent commands.
        client.configure_settings({'motion.joint_velocity': [.05]*6})
        limited = client.movej(target, duration=0)
        assert not limited['direct_target'] and limited['duration'] >= 15.
        client.stop()
    finally:
        client.close(); c.close()
        executor.shutdown(timeout_sec=2); thread.join(timeout=2)
        server.close(); node.destroy_node(); context.shutdown()
