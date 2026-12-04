"""Leased firmware-mode transactions with injected ROS/encoder responses; no hardware."""
import copy
from concurrent.futures import Future
from types import SimpleNamespace
import time

import pytest
from fastapi.testclient import TestClient

from piper_control.backends.motor_feedback import EncoderSample
from piper_control.backends.tracking import TrackingBackend
from piper_control.controller import RobotController
from piper_control.model import RobotModel
from piper_control.server import create_app
from robot_application_toolkit.control_lease import control_scope


class RawFirmware:
    config = {'can_port':'fake_firmware'}
    namespace = '/fake_firmware'
    kp, kd = [20.]*6, [2.]*6

    def __init__(self):
        self.q = [.1, .5, -.5, .2, .2, .2]
        self.offset = [.02, -.03, .01, -.02, .015, -.01]
        self.initial_target = self.motor()
        self.enabled, self.connected, self.age = True, True, .001
        self.errors, self.sent, self.modes, self.joint_sent = [], [], [], []
        self.delay = self.waiting = None
        self.native = dict(mode='mit', mit_ready=True, position_hold_on_timeout=True,
                           mit_target=self.motor(), mit_target_revision=1,
                           mit_target_velocity=[0.]*6, mit_target_torque=[0.]*6,
                           joint_stream_target=None, joint_stream_ready=False, joint_stream_latched=True,
                           joint_lower=[-3.]*6, joint_upper=[3.]*6,
                           applied_kp=self.kp, applied_kd=self.kd, gravity_torque=[0.]*6,
                           can_tx_confirmation=dict(supported=True, failed=False, pending=0, confirmed=10))
        self.fw = dict(ctrl_mode=1, mode_feedback=6, teach_status=2, err_code=0, arm_status=0)

    def motor(self):
        return [q+offset for q, offset in zip(self.q, self.offset)]

    def read(self):
        return dict(positions=list(self.q), velocities=[0.]*6, efforts=[0.]*6,
                    enabled=self.enabled, connected=self.connected, feedback_age=.001,
                    errors=list(self.errors), command_ready=self.enabled and self.fw['mode_feedback']==6,
                    extra=dict(driver=copy.deepcopy(self.native), firmware=copy.deepcopy(self.fw)))

    def firmware_snapshot(self):
        state = self.read()
        state['extra'].update(driver_age=self.age, driver_last_error=self.errors[-1] if self.errors else '')
        return state

    def command(self, q, dq=None, torque=None):
        q, dq, torque = list(q), list(dq or [0.]*6), list(torque or [0.]*6)
        self.sent.append((q, dq, torque))
        self.native.update(mit_target=q, mit_target_velocity=dq, mit_target_torque=torque)
        self.native['mit_target_revision'] += 1

    def firmware_request_mode(self, mode):
        self.modes.append(mode)
        future = Future()
        if mode == self.delay:
            self.waiting = mode, future
        else:
            self._apply(mode)
            future.set_result(SimpleNamespace(success=True, message='sent'))
        return future

    def _apply(self, mode):
        self.errors.clear()
        if mode == 'joint_stream':
            self.native.update(mode=mode, joint_stream_target=list(self.q), joint_stream_ready=True,
                               joint_stream_latched=False, mit_ready=False)
            self.fw['mode_feedback'] = 1
        elif mode == 'joint_stream_hold':
            self.native['joint_stream_latched'] = True
        else:
            assert self.native['mode'] != 'mit', 'Same-mode MIT request would release the target'
            self.native.update(mode='mit', mit_ready=True, joint_stream_ready=False)
            self.fw['mode_feedback'] = 6

    def complete_delayed(self):
        mode, future = self.waiting
        self._apply(mode)
        future.set_result(SimpleNamespace(success=True, message='late reply'))
        self.delay = self.waiting = None

    def firmware_send_joints(self, q, speed):
        self.joint_sent.append((list(q), speed))
        self.q = list(q)
        self.native['joint_stream_target'] = list(q)

    def step(self, dt): pass
    def close(self): pass
    def hold(self): pass
    def enable(self, enabled, hold_target=None): self.enabled = enabled


@pytest.fixture
def experiment(tmp_path):
    raw = RawFirmware()
    receiver = SimpleNamespace(sample=lambda: EncoderSample(tuple(raw.motor()), tuple(raw.q), (0.,)*6, .001),
                               close=lambda: None)
    feedforward = SimpleNamespace(last={}, evaluate=lambda *args: [0.]*6)
    backend = TrackingBackend(raw, {'position_integral':{'gains':[1.]*6}},
                              receiver=receiver, feedforward=feedforward, state_path=tmp_path/'mapping.json')
    controller = RobotController(backend, RobotModel())
    token = controller.acquire_control('mode-test', 3)['token']
    try:
        yield SimpleNamespace(raw=raw, backend=backend, controller=controller, token=token)
    finally:
        # Test-only teardown of injected devices, including a failed assertion.
        backend._firmware_phase = 'mit'
        raw.enabled = False
        controller.close()


def test_experiment_uses_output_targets_and_return_preserves_motor_hold(experiment):
    e = experiment
    original_actuator = list(e.backend._actuator)
    with control_scope(e.token):
        e.controller.firmware_mode('joint_stream')
        assert e.raw.sent[-1][0] == original_actuator
        assert e.controller.state()['target_positions'] == e.raw.q
        target = list(e.raw.q); target[0] += .002
        e.controller.firmware_joints(target)
        assert e.raw.joint_sent[-1][0] == target
        frozen_mit_count = len(e.raw.sent)
        for _ in range(10): e.controller._tick(time.monotonic(), .005)
        assert len(e.raw.sent) == frozen_mit_count
        e.controller.stop()
        held = copy.deepcopy(e.raw.joint_sent)
        e.controller._tick(time.monotonic(), .005)
        assert e.raw.joint_sent == held
        e.backend.integral.bias = (.01,)*6
        e.backend.integral.motor_lead = (.002,)*6
        expected_motor = e.raw.motor()
        e.controller.firmware_mode('mit')
        e.controller._tick(time.monotonic(), .005)
        assert e.raw.sent[-1][0] == pytest.approx(expected_motor, abs=1e-12)
        assert e.backend.integral.bias == (0.,)*6
        assert e.backend.integral.motor_lead == (0.,)*6
        assert e.raw.modes == ['joint_stream', 'joint_stream_hold', 'mit']


def test_lease_expiry_latches_native_hold_without_mit_and_requires_new_owner(experiment):
    e = experiment
    now = [time.monotonic()]
    e.controller.control_lease._clock = lambda: now[0]
    with control_scope(e.token): e.controller.firmware_mode('joint_stream')
    mit_before = list(e.raw.sent)
    now[0] += 4
    e.controller._tick(time.monotonic(), .005)
    assert e.raw.native['joint_stream_latched']
    assert e.raw.sent == mit_before
    assert e.controller.state()['control_lease']['expired']
    with control_scope(e.token), pytest.raises(RuntimeError):
        e.controller.firmware_joints(e.raw.q)
    token = e.controller.acquire_control('recovery', 3)['token']
    with control_scope(token): e.controller.firmware_mode('mit')


def test_external_stop_and_ordinary_inputs_cannot_restart_firmware_stream(experiment):
    e = experiment
    with control_scope(e.token):
        e.controller.firmware_mode('joint_stream')
        for call in (lambda: e.controller.movej(e.raw.q), lambda: e.controller.servo_joints(e.raw.q),
                     lambda: e.controller.configure_frames(), lambda: e.controller.enable(),
                     lambda: e.controller.configure_settings({})):
            with pytest.raises(RuntimeError, match='MIT'): call()
    before = len(e.raw.sent)
    e.controller.stop()  # No owner token: revoke lease and latch native hold.
    assert not e.controller.state()['control_lease']['active']
    for _ in range(5): e.controller._tick(time.monotonic(), .005)
    assert len(e.raw.sent) == before
    assert e.backend.firmware_session()['phase'] == 'held'


@pytest.mark.parametrize('bad', ['unsupported', 'stale', 'zero_band', 'moving_encoder'])
def test_entry_preflight_refuses_without_any_mode_or_target_write(experiment, bad):
    e = experiment
    if bad == 'unsupported': e.raw.native['can_tx_confirmation']['supported'] = False
    if bad == 'stale': e.raw.age = .21
    if bad == 'zero_band': e.raw.q[0] = 0
    if bad == 'moving_encoder':
        e.backend.receiver.sample = lambda: EncoderSample(tuple(e.raw.motor()), tuple(e.raw.q), (.02,)*6, .001)
    with control_scope(e.token), pytest.raises(RuntimeError): e.controller.firmware_mode('joint_stream')
    assert e.raw.sent == [] and e.raw.modes == []


def test_unresolved_entry_cannot_be_followed_by_mit_or_other_mode_request(experiment):
    e = experiment
    e.raw.delay = 'joint_stream'
    with control_scope(e.token):
        with pytest.raises(TimeoutError): e.controller.firmware_mode('joint_stream')
        sent = copy.deepcopy(e.raw.sent)
        e.controller._tick(time.monotonic(), .005)
        assert e.raw.sent == sent
        with pytest.raises(RuntimeError, match='unresolved'): e.controller.firmware_mode('mit')
        assert e.raw.modes == ['joint_stream']
        e.raw.complete_delayed()
        e.controller.stop()
        e.controller.firmware_mode('mit')


def test_late_mit_return_is_adopted_without_same_mode_release(experiment):
    e = experiment
    with control_scope(e.token):
        e.controller.firmware_mode('joint_stream')
        e.controller.stop()
        e.raw.delay = 'mit'
        with pytest.raises(TimeoutError): e.controller.firmware_mode('mit')
        e.raw.complete_delayed()
        held_motor = list(e.raw.native['mit_target'])
        modes = list(e.raw.modes)
        e.controller.firmware_mode('mit')
        e.controller._tick(time.monotonic(), .005)
        assert e.raw.modes == modes
        assert e.raw.sent[-1][0] == pytest.approx(held_motor, abs=1e-12)


def test_identical_old_target_without_new_revision_does_not_authorize_mode_change(experiment):
    e = experiment
    original = e.raw.command
    def lost_ack(*args, **kwargs):
        revision = e.raw.native['mit_target_revision']
        original(*args, **kwargs)
        e.raw.native['mit_target_revision'] = revision
    e.raw.command = lost_ack
    with control_scope(e.token):
        with pytest.raises(TimeoutError): e.controller.firmware_mode('joint_stream')
        assert e.raw.modes == []
        e.controller.firmware_mode('mit')  # Adopt the unchanged native hold without SetMode('mit').
        assert e.raw.modes == []


def test_active_motion_and_short_lease_cannot_begin_handoff(experiment):
    e = experiment
    with control_scope(e.token):
        e.controller.movej(e.raw.q, duration=1)
        with pytest.raises(RuntimeError, match='Stop motion'): e.controller.firmware_mode('joint_stream')
        e.controller.stop()
        e.controller.renew_control(.5)
        with pytest.raises(RuntimeError, match='1.5 seconds'): e.controller.firmware_mode('joint_stream')
        assert e.raw.sent == [] and e.raw.modes == []


def test_feedback_fault_stops_publication_and_stop_latches_even_with_tx_fault(experiment):
    e = experiment
    with control_scope(e.token):
        e.controller.firmware_mode('joint_stream')
        e.raw.connected = False
        before = len(e.raw.joint_sent)
        with pytest.raises(RuntimeError): e.controller._tick(time.monotonic(), .005)
        e.controller._tick(time.monotonic(), .005)
        assert len(e.raw.joint_sent) == before
        e.raw.native['can_tx_confirmation']['failed'] = True
        e.controller.stop()  # Native command latch does not require motor feedback/TX acknowledgement.
        assert e.raw.native['joint_stream_latched']


def test_stop_adopts_the_target_accepted_before_the_latch_not_old_telemetry(experiment):
    e = experiment
    with control_scope(e.token):
        e.controller.firmware_mode('joint_stream')
        late_target = list(e.raw.q); late_target[1] += .002
        original = e.raw._apply
        def mode_arrival(mode):
            if mode == 'joint_stream_hold':
                e.raw.native['joint_stream_target'] = list(late_target)
            original(mode)
        e.raw._apply = mode_arrival
        e.controller.stop()
        assert e.controller.state()['target_positions'] == late_target
        assert e.raw.q != late_target  # This is commanded hold, not measured position.


def test_foreign_mit_target_is_not_adopted_after_an_uncertain_return(experiment):
    e = experiment
    with control_scope(e.token):
        e.controller.firmware_mode('joint_stream')
        e.controller.stop()
        e.raw.delay = 'mit'
        with pytest.raises(TimeoutError): e.controller.firmware_mode('mit')
        e.raw.complete_delayed()
        e.raw.native['mit_target'][0] += .002
        before = len(e.raw.sent)
        with pytest.raises(RuntimeError, match='stationary hold'): e.controller.firmware_mode('mit')
        assert len(e.raw.sent) == before


def test_http_requires_lease_and_rejects_bad_target_without_changing_hold(experiment):
    e = experiment
    client = TestClient(create_app(e.controller))  # No lifespan/control thread; tick explicitly.
    headers = {'X-Control-Token':e.token}
    assert client.post('/api/experimental/firmware-mode', json={'mode':'joint_stream'}).status_code == 409
    client.post('/api/experimental/firmware-mode', json={'mode':'joint_stream'}, headers=headers).raise_for_status()
    target = list(e.raw.q); target[0] += .01
    before = list(e.raw.joint_sent)
    response = client.post('/api/experimental/firmware-joints', json={'positions':target}, headers=headers)
    assert response.status_code == 422
    assert e.raw.joint_sent == before
    response = client.post('/api/experimental/firmware-joints', json={'positions':e.raw.q,'speed_percent':True}, headers=headers)
    assert response.status_code == 422
    client.post('/api/stop', headers=headers).raise_for_status()
    client.post('/api/experimental/firmware-mode', json={'mode':'mit'}, headers=headers).raise_for_status()
    client.close()
