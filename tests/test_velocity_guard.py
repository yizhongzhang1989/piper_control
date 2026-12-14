"""Received-frame latching and controller stop semantics, without hardware IO."""
import copy
import math
import struct
import threading
import time
from types import SimpleNamespace

import numpy as np
import pytest

from piper_control.backends import motor_feedback
from piper_control.backends.motor_feedback import EncoderCache, MotorFeedbackReceiver
from piper_control.backends.tracking import TrackingBackend
from piper_control.controller import RobotController
from piper_control.model import RobotModel
from piper_control.settings import RuntimeSettings
from robot_application_toolkit.control_lease import control_scope
from test_tracking import Raw, Feedforward, Q, MOTOR


class MemoryReceiver(MotorFeedbackReceiver):
    def __init__(self):
        self._cache = EncoderCache()
        self._lock = threading.Lock()
        self._error = None

    def feed(self, stamp, velocity=0., index=4, received_at=None):
        return self._cache.update(0x251+index,
            struct.pack('>hhi', round(velocity*1000), 0, round(MOTOR[index]*1000)),
            stamp, stamp if received_at is None else received_at)

    def refresh(self, stamp):
        for i in range(6):
            self.feed(stamp, index=i)
        for i in range(3):
            self._cache.update(0x2a5+i, struct.pack('>ii', *[
                round(math.degrees(q)*1000) for q in Q[2*i:2*i+2]]), stamp)

    def close(self):
        pass


@pytest.fixture
def receiver(monkeypatch):
    clock = SimpleNamespace(now=time.monotonic())
    monkeypatch.setattr(motor_feedback, 'time', SimpleNamespace(monotonic=lambda: clock.now))
    r = MemoryReceiver()
    r.refresh(clock.now-.001)
    return r, clock


def test_short_spike_remains_latched_after_latest_velocity_returns_to_zero(receiver):
    r, clock = receiver
    r.configure_velocity_guard(.15)
    origin = clock.now
    r.feed(origin+.002, .151)
    r.refresh(origin+.006)
    clock.now += .010
    assert r.sample().velocity == (0.,)*6
    status = r.velocity_guard_status()
    assert status['event']['velocity_rad_s'] == .151
    assert status['event']['motor_index'] == 4
    assert status['received_counts'][4] == 2
    status['event']['reason'] = 'edited copy'
    assert r.velocity_guard_status()['event']['reason'] == 'motor velocity exceeds configured limit'
    r.refresh(clock.now+.001)
    clock.now += .002
    assert r.velocity_guard_status()['event']['received_monotonic'] == origin+.002


def test_default_disabled_does_not_change_feedback_or_latch_events(receiver):
    r, clock = receiver
    r.feed(clock.now+.001, .5)
    clock.now += .002
    assert r.sample().velocity[4] == .5
    assert not r.velocity_guard_status()['armed']
    assert r.velocity_guard_status()['event'] is None


def test_invalid_duplicate_old_and_prearm_frames_cannot_trigger(receiver):
    r, clock = receiver
    r.configure_velocity_guard(.15)
    payload = struct.pack('>hhi', 500, 0, 0)
    assert not r._cache.update(0x255, payload, clock.now-.001)
    assert not r._cache.update(0x80000255, payload, clock.now+.001)
    assert not r._cache.update(0x255, payload[:7], clock.now+.001)
    assert not r._cache.update(0x255, payload, float('nan'))
    assert r._cache.update(0x255, payload, clock.now-.0005, clock.now)
    assert r.velocity_guard_status()['event'] is None
    assert not r.velocity_guard_status()['ready']


@pytest.mark.parametrize('limit', [0., -.1, .004, 3.1, True, float('nan'), float('inf'), [.15]*6])
def test_invalid_limit_rejected_without_arming(receiver, limit):
    r, _ = receiver
    with pytest.raises(ValueError):
        r.configure_velocity_guard(limit)
    assert not r.velocity_guard_status()['armed']


@pytest.mark.parametrize('case', ['queued', 'future', 'gap', 'silent', 'receiver_error'])
def test_timestamp_gap_and_receiver_failure_are_latched(receiver, case):
    r, clock = receiver
    r.configure_velocity_guard(.15)
    origin = clock.now
    if case == 'queued':
        r.feed(origin+.005, received_at=origin+.04)
        clock.now += .04
    elif case == 'future':
        r.feed(origin+.010, received_at=origin+.005)
        clock.now += .011
    elif case == 'gap':
        r.feed(origin+.035)
        clock.now += .035
    elif case == 'silent':
        clock.now += .031
    else:
        r._error = 'receiver closed unexpectedly'
    first = r.velocity_guard_status()['event']
    assert first is not None
    clock.now += .001
    r.refresh(clock.now)
    assert r.velocity_guard_status()['event'] == first


def test_enable_requires_fresh_below_limit_feedback_and_explicit_clear(receiver):
    r, clock = receiver
    r.feed(clock.now, .2)
    with pytest.raises(RuntimeError):
        r.configure_velocity_guard(.15)
    assert not r.velocity_guard_status()['armed']
    clock.now += .001
    r.refresh(clock.now)
    r.configure_velocity_guard(.15)
    with pytest.raises(RuntimeError, match='Clear'):
        r.configure_velocity_guard(.2)
    r.feed(clock.now+.001, .16)
    clock.now += .002
    event = r.velocity_guard_status()['event']
    r.configure_velocity_guard(None)
    assert not r.velocity_guard_status()['armed']
    assert r.velocity_guard_status()['event'] == event
    clock.now += .04
    with pytest.raises(RuntimeError, match='Fresh'):
        r.configure_velocity_guard(.15)
    r.refresh(clock.now)
    r.configure_velocity_guard(.15)
    assert r.velocity_guard_status()['event'] is None
    assert r.velocity_guard_status()['generation'] == 2


@pytest.fixture
def controller(receiver, tmp_path):
    r, clock = receiver
    raw = Raw()
    raw.name = 'in_memory'
    ff = Feedforward()
    ff.stiction_velocity_epsilon = (0.,)*6
    ff.friction_velocity_margin = (0.,)*6
    ff.friction_position_margin = (0.,)*6
    ff.friction_rise_rate = (0.,)*6
    for key, value in dict(scale=.88, friction_factors=(1.,)*6, limits=(1.,)*6,
                           prediction=0., decay=.1, remainder=False, phase=None, dynamics=None).items():
        setattr(ff, key, value)
    b = TrackingBackend(raw, {}, receiver=r, feedforward=ff,
                        state_path=tmp_path/'coordinates.json')
    try:
        b._freeze_until = 0
        c = RobotController(b, RobotModel())
        c._settings = RuntimeSettings(c, tmp_path/'settings')
        yield c, b, r, clock
    finally:
        b.close()


def refresh_tick(c, r, clock, when):
    clock.now = when
    r.refresh(when-.0001)
    c._tick(when, .005)


@pytest.mark.parametrize('kind', ['trajectory', 'settling', 'stream'])
def test_controller_stops_before_next_reference_and_preserves_hold(controller, kind):
    c, b, r, clock = controller
    c.configure_settings({'motion.joint_velocity': [.3]*6})
    c.configure_settings({'motion.motor_velocity_guard': .15})
    clock.now += .001
    r.refresh(clock.now)
    start = np.array(Q)
    if kind == 'stream':
        c.servo_joints((start+[.001,0,0,0,0,0]).tolist())
        t = c._stream_time+.005
        motion = None
    else:
        target = start if kind == 'settling' else start+[.002,0,0,0,0,0]
        motion = c.movej(target.tolist(), duration=.2)
        t = c._start+(.201 if kind == 'settling' else .005)
    # Advance the source in real-sized increments; settling intentionally freezes tracking.
    while clock.now+.005 < t:
        refresh_tick(c, r, clock, clock.now+.005)
    refresh_tick(c, r, clock, t)
    if kind == 'settling':
        assert not b._tracking_active and c._plan is not None
    nominal = c.state()['target_positions']
    actuator = copy.deepcopy(b._actuator)
    bias, offset = b.integral.bias, b.mapper.offset
    count = len(b.raw.sent)
    r.feed(t+.001, .16)
    r.refresh(t+.003)
    clock.now = t+.005
    c._tick(clock.now, .005)
    state = c.state()
    assert state['mode'] == 'fault'
    assert state['target_positions'] == nominal
    assert b._actuator == actuator and b.integral.bias == bias and b.mapper.offset == offset
    assert len(b.raw.sent) == count+1
    assert b.raw.sent[-1] == (tuple(actuator), (0.,)*6, (0.,)*6)
    if motion:
        result = c.motion(motion['id'])
        assert result['status'] == 'aborted' and result['velocity_guard']['velocity_rad_s'] == .16
    c.stop()
    with pytest.raises(RuntimeError, match='Motor velocity guard'):
        c.movej(start, duration=.2)
    c.configure_settings({'motion.motor_velocity_guard': None})
    assert not c.state()['motor_velocity_guard']['armed']
    assert c.state()['motor_velocity_guard']['event'] is not None
    c.movej(start, duration=.2)


@pytest.mark.parametrize('kind', ['movej', 'stream'])
def test_velocity_guard_captures_current_pose_for_direct_targets(controller, kind):
    c, b, r, clock = controller
    c.configure_settings({'motion.motor_velocity_guard': .15})
    clock.now += .001; r.refresh(clock.now)
    target = np.array(Q)+[.1, 0., 0., 0., 0., 0.]
    task = c.movej(target) if kind == 'movej' else c.servo_joints(target)
    refresh_tick(c, r, clock, clock.now+.005)
    np.testing.assert_array_equal(c.state()['target_positions'], target)
    r.feed(clock.now+.001, .16)
    refresh_tick(c, r, clock, clock.now+.005)
    state = c.state()
    assert state['mode'] == 'fault' and not c._direct_target_active
    np.testing.assert_allclose(state['target_positions'], r.sample().joints, atol=1e-12)
    np.testing.assert_allclose(b.raw.sent[-1][0], r.sample().motor, atol=1e-12)
    assert b.raw.sent[-1][1] == (0.,)*6
    assert b.integral.bias == b.integral.motor_lead == (0.,)*6
    if kind == 'movej': assert c.motion(task['id'])['status'] == 'aborted'
    refresh_tick(c, r, clock, clock.now+.005)
    np.testing.assert_allclose(b.raw.sent[-1][0], r.sample().motor, atol=1e-12)


def test_configuration_lease_idle_revision_and_mode_admission(controller):
    c, b, r, clock = controller
    lease = c.acquire_control('guard-test', 3.)
    initial = c.settings()
    with pytest.raises(RuntimeError):
        c.configure_settings({'motion.motor_velocity_guard': .15})
    with control_scope(lease['token']):
        changed = c.configure_settings({'motion.motor_velocity_guard': .15}, revision=initial['revision'])
        for action in (lambda: c.freedrive(True), lambda: c.firmware_mode('joint_stream'),
                       lambda: c.start_calibration(kind='friction'), lambda: c.holding_damping([1.]*6)):
            with pytest.raises(RuntimeError, match='Clear the velocity guard'):
                action()
        with pytest.raises(ValueError, match='alone'):
            c.configure_settings({'motion.motor_velocity_guard': None, 'motion.goal_timeout': 5.})
        with pytest.raises(ValueError, match='clear'):
            c.configure_settings({'motion.motor_velocity_guard': .2})
        with pytest.raises(RuntimeError, match='refresh'):
            c.configure_settings({'motion.motor_velocity_guard': None}, revision=initial['revision'])
        with pytest.raises(RuntimeError, match='new frame'):
            c.movej(Q, duration=.2)
        clock.now += .001
        r.refresh(clock.now)
        c.movej(Q, duration=.2)
        with pytest.raises(RuntimeError, match='Stop motion'):
            c.configure_settings({'motion.motor_velocity_guard': None})
        c.stop()
        assert c.settings()['revision'] == changed['revision']
        c.configure_settings({'motion.motor_velocity_guard': None})
        c.release_control()


def test_http_status_and_owned_explicit_clear_keep_failure_evidence(controller, monkeypatch):
    from fastapi.testclient import TestClient
    from piper_control.server import create_app
    c, b, r, clock = controller
    # Deterministically tick this in-memory backend; still exercise real HTTP routes.
    monkeypatch.setattr(c, 'start', lambda: c)
    monkeypatch.setattr(c, 'close', lambda: None)
    with TestClient(create_app(c)) as client:
        assert client.get('/api/state').json()['motor_velocity_guard']['available']
        assert client.get('/api/settings').json()['values']['motion.motor_velocity_guard'] is None
        lease = client.post('/api/control/acquire', json={'owner':'guard-http-test','ttl_s':3.}).json()
        headers = {'X-Control-Token': lease['token']}
        body = {'changes': {'motion.motor_velocity_guard': .15}, 'revision': 0}
        assert client.post('/api/settings', json=body).status_code == 409
        assert client.post('/api/settings', json=body, headers=headers).status_code == 409
        with control_scope(lease["token"]):
            c.configure_settings(**body)
        assert client.post('/api/movej', json={'positions':list(Q)}, headers=headers).status_code == 409
        clock.now += .001
        r.refresh(clock.now)
        motion = client.post('/api/movej', json={'positions':list(Q), 'duration':.2}, headers=headers)
        assert motion.status_code == 200
        refresh_tick(c, r, clock, clock.now+.005)
        r.feed(clock.now+.001, .16)
        clock.now += .002
        r.refresh(clock.now)
        c._tick(clock.now, .005)
        result = client.get('/api/motions/'+motion.json()['id']).json()
        assert result['status'] == 'aborted' and result['velocity_guard']['velocity_rad_s'] == .16
        assert client.post('/api/stop').status_code == 200
        assert client.post('/api/movej', json={'positions':list(Q)}, headers=headers).status_code == 409
        # An unowned external stop revokes the old lease, but keeps the guard event.
        assert client.post('/api/control/release', headers=headers).status_code == 409
        assert not client.get('/api/state').json()['control_lease']['active']
        lease = client.post('/api/control/acquire', json={'owner':'guard-http-recovery','ttl_s':3.}).json()
        headers = {'X-Control-Token':lease['token']}
        cleared = client.post('/api/settings', json={'changes':{'motion.motor_velocity_guard':None},'revision':1}, headers=headers)
        assert cleared.status_code == 409
        with control_scope(lease["token"]):
            c.configure_settings({'motion.motor_velocity_guard':None}, revision=1)
        state = client.get('/api/state').json()
        assert not state['motor_velocity_guard']['armed'] and state['motor_velocity_guard']['event'] is not None
        assert client.post('/api/control/release', headers=headers).status_code == 200


@pytest.mark.parametrize('fault', ['spike', 'silence'])
def test_plain_hardware_monitor_stops_trajectory_without_mapping_or_gain_changes(receiver, tmp_path, fault):
    from piper_control.backends.hardware import HardwareBackend

    class MonitoredRaw(Raw):
        name = 'hardware'
        velocity_guard_available = HardwareBackend.velocity_guard_available
        motor_velocity_guard_limit = HardwareBackend.motor_velocity_guard_limit
        configure_velocity_guard = HardwareBackend.configure_velocity_guard
        velocity_guard_status = HardwareBackend.velocity_guard_status

        def command(self, q, dq=None, torque=None):
            super().command(q, dq, [0.]*6 if torque is None else torque)

    r, clock = receiver
    b = MonitoredRaw()
    b._motor_monitor = r
    c = RobotController(b, RobotModel())
    c._settings = RuntimeSettings(c, tmp_path/'plain-settings')
    initial = c.state()['target_positions']
    gains = copy.deepcopy((b.kp, b.kd))
    lease = c.acquire_control('plain-monitor-test', 3.)
    with control_scope(lease['token']):
        c.configure_settings({'motion.motor_velocity_guard': .05})
        clock.now += .001
        r.refresh(clock.now)
        motion = c.movej((np.array(initial)+[.002,0,0,0,0,0]).tolist(), duration=.2)
        refresh_tick(c, r, clock, c._start+.005)
        held = b.sent[-1][0]
        if fault == 'spike':
            r.feed(clock.now+.001, .051)
            clock.now += .003
            r.refresh(clock.now)
        else:
            clock.now += .04
        c._tick(clock.now, .005)
        assert c.state()['mode'] == 'fault'
        assert b.sent[-1] == (held, (0.,)*6, (0.,)*6)
        assert (b.kp, b.kd) == gains
        assert c.motion(motion['id'])['status'] == 'aborted'
        c.stop()
        with pytest.raises(RuntimeError, match='Motor velocity guard'):
            c.movej(initial, duration=.2)
        assert c.state()['target_positions'] == list(held)
