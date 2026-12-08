import json
import os
from pathlib import Path
import subprocess
import sys
import time
from types import SimpleNamespace

import pytest
import yaml

from piper_control.ros_observation import FeedbackReader
from piper_control.configuration import default_config


def config():
    values = yaml.safe_load(default_config().read_text())
    values['namespace'] = '/arm_2'
    return values


def test_observation_preserves_teaching_fault_and_expires_measurements(monkeypatch):
    clock = [100.]
    monkeypatch.setattr(time, 'monotonic', lambda: clock[0])
    reader = FeedbackReader(config())
    reader._on_joints(SimpleNamespace(name=[f'joint{i}' for i in range(1, 7)],
        position=[.1]*6, velocity=[0.]*6, effort=[.2]*6))
    reader._on_status(SimpleNamespace(ctrl_mode=2, mode_feedback=6, teach_status=1,
        feedback_age=[.01]*11, motor_enabled=[True]*6, motor_enable_valid=[True]*6,
        err_code=0, arm_status=0, last_error=''))
    state = reader.read()
    assert state['connected'] and state['enabled']
    assert state['positions'] == [.1]*6
    assert not state['command_ready']
    assert 'teach_status=1' in state['errors'][0]
    assert 'command_gains' not in state['extra']
    for method in ('command', 'enable', 'hold', 'configure_driver_parameters'):
        assert not hasattr(reader, method)
    clock[0] += 1.
    assert not reader.read()['connected']
    assert reader.read()['feedback_age'] >= 1.


@pytest.mark.parametrize('age', [.01, .3])
def test_numpy_can_age_remains_serializable_over_http_and_websocket(age):
    import numpy as np
    from fastapi.testclient import TestClient
    from piper_control.controller import RobotController
    from piper_control.model import RobotModel
    from piper_control.server import create_app

    reader = FeedbackReader(config())
    reader._on_joints(SimpleNamespace(name=[f'joint{i}' for i in range(1, 7)],
        position=[.1]*6, velocity=[0.]*6, effort=[.2]*6))
    reader._on_status(SimpleNamespace(ctrl_mode=1, mode_feedback=6, teach_status=2,
        feedback_age=np.array([age]*11, dtype=np.float32),
        motor_enabled=[True]*6, motor_enable_valid=[True]*6,
        err_code=0, arm_status=0, last_error=''))
    controller = RobotController(reader, RobotModel())
    # No lifespan/control thread: only encode existing feedback, never command.
    client = TestClient(create_app(controller))
    response = client.get('/api/state')
    assert response.status_code == 200
    assert response.json()['connected'] is (age < .2)
    with client.websocket_connect('/ws/state') as websocket:
        assert websocket.receive_json()['connected'] is (age < .2)
    client.close()


def test_ros_observation_has_feedback_only_and_never_owns_commands(tmp_path, monkeypatch):
    rclpy = pytest.importorskip('rclpy')
    pytest.importorskip('piper_x_interfaces')
    from sensor_msgs.msg import JointState
    from std_msgs.msg import String
    from piper_x_interfaces.msg import ArmStatus
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor

    monkeypatch.setenv('ROS_DOMAIN_ID', '187')
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    folder = tmp_path / 'workspace/config/arms'
    folder.mkdir(parents=True)
    (folder / 'arm_2.yaml').write_text(yaml.safe_dump(config()))
    information = tmp_path / 'information.json'
    context = Context()
    rclpy.init(context=context)
    node = rclpy.create_node('observation_test_driver', namespace='/arm_2', context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    joints_pub = node.create_publisher(JointState, 'joint_states_feedback', 1)
    status_pub = node.create_publisher(ArmStatus, 'arm_status', 1)
    control_pub = node.create_publisher(String, 'control_state', 1)
    received = []
    node.create_subscription(String, '/robot/state', lambda msg: received.append(json.loads(msg.data)), 1)
    process = subprocess.Popen([sys.executable, '-m', 'piper_control.ros_observation',
        '--config', str(folder / 'arm_2.yaml'), '--namespace', '/robot', '--information-output', str(information)],
        env=os.environ.copy(), stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)
    try:
        deadline = time.monotonic()+15.
        # The observer may publish its initial disconnected state before all
        # independently delivered feedback topics arrive. Wait for readiness,
        # while continuing to publish fresh inputs, rather than for one message.
        while time.monotonic() < deadline and not (received and received[-1]['connected']):
            assert process.poll() is None
            joints = JointState()
            joints.name = [f'joint{i}' for i in range(1, 7)]
            joints.position, joints.velocity, joints.effort = [0., .5, -.5, .2, .2, 0.], [0.]*6, [0.]*6
            joints_pub.publish(joints)
            status = ArmStatus()
            status.motor_enabled, status.motor_enable_valid = [True]*6, [True]*6
            status.ctrl_mode, status.mode_feedback, status.teach_status = 2, 6, 1
            status.feedback_age = [.001]*11
            status_pub.publish(status)
            control_pub.publish(String(data=json.dumps({'mode':'observe', 'read_only':True})))
            executor.spin_once(timeout_sec=.02)
        assert received and received[-1]['connected']
        assert received[-1]['enabled'] and not received[-1]['command_ready']
        assert received[-1]['mode'] == 'fault'
        assert received[-1]['target_positions'] is None
        assert json.loads(information.read_text())['capabilities'] == []
        assert node.count_publishers('/robot/joint_states') == 1
        for topic in ('command/mit', 'command/joints', 'command/gripper'):
            assert node.count_publishers('/arm_2/'+topic) == 0
        assert not node.get_service_names_and_types_by_node('piper_feedback_observer', '/robot') or all(
            name.startswith('/robot/piper_feedback_observer/')
            for name, _ in node.get_service_names_and_types_by_node('piper_feedback_observer', '/robot'))
        time.sleep(.3)
        received.clear()
        deadline = time.monotonic()+3.
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=.02)
            if received and not received[-1]['connected']:
                break
        assert received and not received[-1]['connected'], (
            process.poll(), process.stderr.read().decode() if process.poll() is not None else 'observer still running')
    finally:
        process.terminate()
        process.communicate(timeout=10)
        executor.shutdown()
        node.destroy_node()
        context.shutdown()
