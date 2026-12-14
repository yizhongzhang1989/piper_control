"""Direct position references, optional caps and interruptible motion semantics."""
import json
import time

import numpy as np
import pytest
from fastapi.testclient import TestClient

from piper_control.controller import RobotController
from piper_control.model import RobotModel
from piper_control.planning import Planner
from piper_control.server import create_app
from piper_control.settings import RuntimeSettings
from robot_application_toolkit.control_lease import control_scope
from test_controller import StationaryFeedback


@pytest.mark.parametrize('duration', [0., None])
def test_zero_duration_sets_target_without_interpolation_or_velocity_reference(duration):
    model = RobotModel(); planner = Planner(model)
    start = np.array([0., .5, -.5, 0., .2, 0.]); end = start+[.4, .2, -.3, 0., 0., 0.]
    plan = planner.movej(start, end, duration)
    assert plan.duration == 0
    for t in (0., .001, 10.):
        q, dq = plan.sample(t)
        np.testing.assert_array_equal(q, end)
        np.testing.assert_array_equal(dq, np.zeros(6))
    assert planner.velocity_limits == [None]*6
    assert planner.movej(start, end).duration == 0
    timed = planner.movej(start, end, .1)
    np.testing.assert_allclose(timed.sample(.05)[0], (start+end)/2)


def test_optional_per_joint_caps_bound_zero_time_requests_and_timed_paths():
    planner = Planner(RobotModel())
    q = np.array([0., .5, -.5, 0., .2, 0.]); target = q+[.1, 0., 0., 0., 0., 0.]
    planner.velocity_limits = [.05, None, None, None, None, None]
    plan = planner.movej(q, target)
    assert plan.duration == pytest.approx(3.75)
    assert max(abs(plan.sample(t)[1][0]) for t in np.linspace(0, plan.duration, 101)) <= .050001
    with pytest.raises(ValueError, match='velocity'):
        planner.movej(q, target, .1)
    # An uncapped axis can still receive a direct target when capped axes stay put.
    assert planner.movej(q, q+[0., .4, 0., 0., 0., 0.]).duration == 0
    planner.velocity_limits = None
    assert planner.movej(q, target).duration == 0
    with pytest.raises(ValueError, match='joint limits'):
        planner.movej(q, [99.]*6)


@pytest.mark.parametrize('duration', [-1., float('nan'), float('inf'), True])
def test_invalid_duration_has_no_command_side_effect(duration):
    backend = StationaryFeedback(); c = RobotController(backend, RobotModel())
    with pytest.raises(ValueError):
        c.movej(backend.q, duration)
    assert backend.commands == [] and c._plan is None
    c.close()


def test_direct_target_waits_for_measured_arrival_and_stop_captures_current_pose():
    b = StationaryFeedback(); c = RobotController(b, RobotModel(), goal_settle_time=.05)
    target = np.array(b.q)+[.4, 0, 0, 0, 0, 0]
    task = c.movej(target); start = c._start
    c._tick(start+.005, .005)
    np.testing.assert_array_equal(b.commands[-1], target)
    np.testing.assert_array_equal(b.command_velocities[-1], [0.]*6)
    assert c.motion(task['id'])['status'] == 'running'
    assert task['direct_target'] and task['duration'] == 0
    b.q[0] += .1
    c.stop()
    assert c.motion(task['id'])['status'] == 'cancelled'
    np.testing.assert_array_equal(b.commands[-1], b.q)
    c._tick(start+.02, .005)
    np.testing.assert_array_equal(b.commands[-1], b.q)
    second = c.movej(target)
    c._tick(c._start+.005, .005)
    b.q = target.tolist()
    c._tick(c._start+.01, .005)
    c._tick(c._start+.07, .005)
    assert c.motion(second['id'])['status'] == 'succeeded'
    c.close()


@pytest.mark.parametrize('event', ['lease_expiry', 'timeout', 'stream_expiry', 'close'])
def test_direct_motion_interruptions_do_not_keep_pursuing_old_target(event):
    b = StationaryFeedback(); c = RobotController(b, RobotModel(), goal_timeout=.1, goal_settle_time=.05)
    q = np.array(b.q)+[.4, 0., 0., 0., 0., 0.]
    if event == 'lease_expiry':
        token = c.acquire_control('direct-test', .5)['token']
        with control_scope(token): c.movej(q)
    elif event == 'stream_expiry': c.servo_joints(q)
    else: c.movej(q)
    c._tick(time.monotonic(), .005)
    np.testing.assert_array_equal(b.commands[-1], q)
    b.q[0] += .1
    if event == 'lease_expiry':
        c.control_lease._deadline = time.monotonic()-1
        c._tick(time.monotonic(), .005)
    elif event == 'timeout': c._tick(c._start+.2, .005)
    elif event == 'stream_expiry': c._tick(c._stream_time+c.stream_timeout+.01, .005)
    else: c.close()
    np.testing.assert_array_equal(b.commands[-1], b.q)
    np.testing.assert_array_equal(b.command_velocities[-1], [0.]*6)
    assert not c._direct_target_active
    c.close()


def test_lost_feedback_aborts_direct_motion_and_recovery_captures_new_hold():
    b = StationaryFeedback(); c = RobotController(b, RobotModel())
    task = c.movej(np.array(b.q)+[.4, 0., 0., 0., 0., 0.])
    c._tick(c._start+.005, .005)
    original = b.read
    b.read = lambda: dict(original(), connected=False)
    c._tick(c._start+.01, .005)
    assert c.motion(task['id'])['status'] == 'aborted'
    with pytest.raises(RuntimeError, match='hold is unconfirmed'): c.stop()
    b.q[0] += .1
    b.read = original
    c._tick(c._start+.02, .005)
    np.testing.assert_array_equal(b.commands[-1], b.q)
    assert c.motion(task['id'])['status'] == 'aborted'
    c.close()


def test_tracking_direct_stop_captures_motor_position_and_clears_old_compensation(tmp_path):
    from piper_control.backends.motor_feedback import EncoderSample
    from test_tracking import backend as tracking_backend
    b = tracking_backend(tmp_path)
    c = RobotController(b, RobotModel())
    try:
        target = np.array(b.read()['positions'])+[.4, 0., 0., 0., 0., 0.]
        c.movej(target); c._tick(c._start+.005, .005)
        b.integral.bias = (.002,)*6
        b.integral.motor_lead = (.001,)*6
        old = b.receiver.value
        joints = tuple(q+.1 for q in old.joints)
        motor = tuple(q+.003 for q in joints)
        b.receiver.value = EncoderSample(motor, joints, (0.,)*6, .001)
        c.stop()
        np.testing.assert_array_equal(b.raw.sent[-1][0], motor)
        assert b.integral.bias == b.integral.motor_lead == (0.,)*6
        np.testing.assert_array_equal(c._q, joints)
        c._tick(time.monotonic(), .005)
        np.testing.assert_allclose(b.raw.sent[-1][0], motor, atol=1e-12)
        np.testing.assert_array_equal(b.raw.sent[-1][1], [0.]*6)
    finally:
        c.close()


def test_http_defaults_optional_settings_profiles_and_invalid_inputs(tmp_path):
    b = StationaryFeedback(); b.name = 'test'
    c = RobotController(b, RobotModel()); c._settings = RuntimeSettings(c, tmp_path)
    with TestClient(create_app(c)) as client:
        info = client.get('/api/info').json()
        assert info['default_joint_duration'] == 0
        assert info['joint_velocity_limits'] == [None]*6
        assert all(j['velocity'] > 0 for j in info['joint_limits'])
        json.dumps(info, allow_nan=False)
        settings = client.get('/api/settings').json()
        key = 'motion.joint_velocity'
        assert settings['values'][key] == [None]*6
        for values in ([True]*6, [0.]*6, [-1.]*6, [1.]*5):
            with pytest.raises(ValueError):
                c.configure_settings({key: values})
        caps = [.05, None, .1, None, None, None]
        assert client.post('/api/settings', json={'changes': {key: caps}}).status_code == 409
        assert c.configure_settings({key: caps})['values'][key] == caps
        assert client.post('/api/settings/save', json={'name':'optional'}).status_code == 200
        assert c.configure_settings({key: None})['values'][key] == [None]*6
        assert client.post('/api/settings/restore', json={'name':'optional'}).status_code == 409
        assert c.restore_settings('optional')['values'][key] == caps
        c.configure_settings({key: None})
        result = client.post('/api/movej', json={'positions': list(b.q)})
        assert result.status_code == 200 and result.json()['duration'] == 0
        client.post('/api/stop')
        for duration in (-1, True):
            assert client.post('/api/movej', json={'positions':list(b.q), 'duration':duration}).status_code == 422
