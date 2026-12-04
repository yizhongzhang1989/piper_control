"""Freedrive must remove position stiffness and capture a new hold, never the old pose."""
from types import SimpleNamespace
import time

import numpy as np
import pytest
from fastapi.testclient import TestClient

from piper_control.backends.hardware import HardwareBackend
from piper_control.backends.simulation import SimulationBackend
from piper_control.controller import RobotController
from piper_control.model import RobotModel
from piper_control.server import create_app
from test_tracking import backend as tracking_backend
from piper_control.backends.motor_feedback import EncoderSample


def test_manual_displacement_is_free_and_stop_captures_new_pose():
    model = RobotModel()
    backend = SimulationBackend(model)
    robot = RobotController(backend, model)
    try:
        robot.enable()
        old = np.array(robot.state()['positions'])
        assert 'freedrive' in robot.info()['capabilities']
        robot.freedrive(True)
        assert robot.state()['command_ready']
        moved = old.copy(); moved[0] += .2
        backend._p.resetJointState(backend._body, backend._arm[0], moved[0], 0,
                                  physicsClientId=backend._client)
        for _ in range(30):
            robot._tick(time.monotonic(), .005)
        state = robot.state()
        assert state['mode'] == 'freedrive' and state['freedrive']['confirmed']
        assert state['positions'][0] == pytest.approx(moved[0], abs=.002)
        assert backend._effective_kp.tolist() == [0.]*6
        assert np.max(np.abs(backend._gravity_efforts)) > 1
        with pytest.raises(RuntimeError, match='freedrive'):
            robot.movej(old)
        with pytest.raises(RuntimeError, match='freedrive'):
            robot.configure_frames(reference=model.pose(old))
        held = robot.stop()
        np.testing.assert_allclose(held['target_positions'], held['positions'], atol=1e-12)
        for _ in range(30): robot._tick(time.monotonic(), .005)
        assert robot.state()['positions'][0] == pytest.approx(moved[0], abs=.002)
        assert not robot.state()['freedrive']['active']
        assert min(backend._effective_kp) > 0
        robot.freedrive(True)
        robot.disable()
        assert not robot.state()['freedrive']['active']
        assert not backend._freedrive_active
    finally:
        robot.close()


def test_http_freedrive_requires_enabled_idle_robot_and_boolean():
    model = RobotModel(); robot = RobotController(SimulationBackend(model), model)
    with TestClient(create_app(robot)) as client:
        assert client.post('/api/freedrive', json={'enabled':'false'}).status_code == 422
        assert client.post('/api/freedrive', json={'enabled':True}).status_code == 409
        client.post('/api/enable')
        q = client.get('/api/state').json()['positions']; q[0] += .1
        client.post('/api/movej', json={'positions':q, 'duration':3})
        assert client.post('/api/freedrive', json={'enabled':True}).status_code == 409
        client.post('/api/stop')
        assert client.post('/api/freedrive', json={'enabled':True}).json()['freedrive']['active']
        assert not client.post('/api/freedrive', json={'enabled':False}).json()['freedrive']['active']
        client.post('/api/freedrive', json={'enabled':True})
        robot.stop()  # Same path used before persistent hold handoff on shutdown.
        assert robot.state()['mode'] == 'idle'


def test_hardware_zero_stiffness_does_not_modify_saved_gains_or_firmware_mode():
    raw = HardwareBackend.__new__(HardwareBackend)
    raw.kp, raw.kd = [51,120,120,24,3,2.5], [4,8,10,.53,.3,.01]
    raw._closed = False; raw._MitCommand = SimpleNamespace
    sent = []; raw._publisher = SimpleNamespace(publish=sent.append)
    data = dict(connected=True, enabled=True, command_ready=True, positions=[.1]*6)
    raw.read = lambda: data
    raw.command_freedrive([.2]*6)
    assert sent[-1].kp == [0.]*6
    assert sent[-1].kd == raw.kd and sent[-1].torque == [0.]*6
    assert raw.kp == [51,120,120,24,3,2.5]
    data['positions'] = [.3]*6
    raw.exit_freedrive()
    assert sent[-1].position == [.3]*6 and sent[-1].kp == raw.kp
    data['connected'] = False
    with pytest.raises(RuntimeError, match='Fresh'):
        raw.exit_freedrive()
    assert len(sent) == 2


def test_tracking_freedrive_reanchors_motor_coordinates_and_discards_old_integral(tmp_path):
    b = tracking_backend(tmp_path)
    zero_commands = []; exit_commands = []
    b.raw.command_freedrive = lambda q: zero_commands.append(list(q))
    b.raw.exit_freedrive = lambda q: exit_commands.append(list(q))
    try:
        b.integral.bias = (.001,)*6
        old = b.receiver.value
        motor = tuple(q+.2 for q in old.motor)
        joints = tuple(q+.19 for q in old.joints)
        b.receiver.value = EncoderSample(motor, joints, (0.,)*6, .001)
        assert b.command_freedrive() == list(joints)
        assert zero_commands[-1] == list(motor)
        assert b.integral.bias == (0.,)*6
        assert b.exit_freedrive() == list(joints)
        assert exit_commands[-1] == list(motor)
        b.command(joints)
        np.testing.assert_allclose(b.raw.sent[-1][0], motor, atol=1e-12)
    finally:
        b.close()
