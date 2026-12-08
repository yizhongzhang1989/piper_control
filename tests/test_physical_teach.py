"""Physical-button ownership preempts software without issuing a compensating move."""
import copy
import time

import numpy as np
import pytest
from fastapi.testclient import TestClient

from piper_control.backends.simulation import SimulationBackend
from piper_control.backends.motor_feedback import EncoderSample
from piper_control.controller import RobotController
from piper_control.model import RobotModel
from piper_control.server import create_app
from test_tracking import backend as tracking_backend


class ButtonBackend(SimulationBackend):
    def __init__(self, model):
        super().__init__(model)
        self.physical = dict(generation=0, active=False, pending=False)
        self.writes = []
        self.recoveries = 0

    def read(self):
        state = super().read()
        state['physical_teach'] = dict(self.physical)
        if self.physical['pending']:
            state['command_ready'] = False
            # Firmware telemetry continues independently while the software
            # controller intentionally stops calling the simulated plant step.
            state['feedback_age'] = 0.
        return state

    def command(self, *args, **kwargs):
        self.writes.append('command')
        return super().command(*args, **kwargs)

    def press(self):
        self.physical.update(generation=self.physical['generation']+1, active=True, pending=True)

    def release(self):
        self.physical['active'] = False

    def resume_physical_teach(self):
        assert not self.physical['active']
        self.recoveries += 1
        self._last_feedback = time.monotonic()
        self._freedrive_active = False
        self.physical['pending'] = False
        # A separate native fixture verifies the real mode handshake.
        return self.read()['positions']


@pytest.mark.parametrize('operation', ['trajectory', 'direct', 'servo', 'freedrive', 'idle'])
def test_button_preempts_every_software_mode_and_old_motion_never_resumes(operation):
    model = RobotModel(); b = ButtonBackend(model); c = RobotController(b, model)
    try:
        c.enable()
        target = c.state()['positions']; target[0] += .1
        if operation == 'trajectory': c.movej(target, duration=2.)
        if operation == 'direct':
            c.movej(target)
            c._tick(time.monotonic(), .005)
        if operation == 'servo': c.servo_joints(target)
        if operation == 'freedrive': c.freedrive(True)
        b.press(); before = len(b.writes)
        c._tick(time.monotonic(), .005)
        assert len(b.writes) == before
        assert c.state()['mode'] == 'physical_teach'
        assert c._plan is None and c._stream_time is None and not c._freedrive
        assert not c._direct_target_active
        if operation in ('trajectory', 'direct'): assert c.state()['motion']['status'] == 'aborted'
        c.stop()
        with pytest.raises(RuntimeError, match='Physical|物理'):
            c.freedrive(True)
        assert len(b.writes) == before and not b.recoveries
        b.release(); c._tick(time.monotonic(), .005)
        assert c.state()['mode'] == 'physical_teach_released'
        assert len(b.writes) == before and not b.recoveries
        with pytest.raises(RuntimeError, match='new explicit'):
            c.servo_joints(target)
        c.enable()
        assert b.recoveries == 1 and c.state()['mode'] == 'idle'
        assert c._plan is None and c._stream_time is None
        c.freedrive(True)
        assert c.state()['freedrive']['active']
    finally:
        c.close()


def test_complete_button_cycle_between_ticks_still_cancels_the_old_plan():
    model = RobotModel(); b = ButtonBackend(model); c = RobotController(b, model)
    try:
        c.enable(); q=c.state()['positions'];q[0]+=.1;c.movej(q,duration=2.)
        b.press();b.release();c._tick(time.monotonic(),.005)
        assert c.state()['motion']['status']=='aborted'
        assert not b.recoveries
        c.close()  # Closing while the physical controller owns control adds no commands.
    finally:
        c.close()


def test_button_revokes_old_owner_and_requires_fresh_control_lease():
    from robot_application_toolkit.control_lease import control_scope
    model = RobotModel(); b = ButtonBackend(model); c = RobotController(b, model)
    try:
        c.enable()
        old = c.acquire_control('before-button', 30)['token']
        b.press(); c._tick(time.monotonic(), .005)
        b.release(); c._tick(time.monotonic(), .005)
        with control_scope(old), pytest.raises(RuntimeError):
            c.enable()
        assert b.recoveries == 0
        new = c.acquire_control('after-button', 30)['token']
        with control_scope(new):
            c.enable()
        assert b.recoveries == 1
    finally:
        c.close()


def test_dashboard_freedrive_after_physical_cycle_uses_new_request():
    model=RobotModel();b=ButtonBackend(model);c=RobotController(b,model)
    with TestClient(create_app(c)) as client:
        client.post('/api/enable')
        assert client.post('/api/freedrive',json={'enabled':True}).status_code==200
        b.press();c._tick(time.monotonic(),.005)
        assert client.post('/api/freedrive',json={'enabled':True}).status_code==409
        b.release();c._tick(time.monotonic(),.005)
        result=client.post('/api/freedrive',json={'enabled':True})
        assert result.status_code==200, result.text
        assert result.json()['freedrive']['active'] and b.recoveries==1


def test_tracking_rebases_new_pose_without_reusing_old_integral_or_hold_reference(tmp_path):
    b=tracking_backend(tmp_path)
    original_read=b.raw.read
    physical=dict(generation=1,active=True,pending=True)
    b.raw.read=lambda:dict(original_read(),physical_teach=physical.copy())
    try:
        b.integral.bias=(.01,)*6
        original=b.receiver.value
        moved_joints=tuple(q+.2 for q in original.joints)
        moved_motor=tuple(q+.003 for q in moved_joints)
        b.receiver.value=EncoderSample(moved_motor,moved_joints,(0.,)*6,.001)
        before=copy.deepcopy(b.raw.sent)
        b.physical_teach_interrupted(1)
        b.step(.005)
        assert b.raw.sent==before and b.integral.bias==(0.,)*6
        physical['active']=False
        def resume():
            physical['pending']=False
            b.raw.initial_target=list(moved_motor)
        b.raw.resume_physical_teach=resume
        q=b.resume_physical_teach()
        np.testing.assert_allclose(q,moved_joints,atol=1e-12)
        b.command(q)
        np.testing.assert_allclose(b.raw.sent[-1][0],moved_motor,atol=1e-12)
        assert b.hold_reference_status()['active'] is False
    finally:
        b.close()
