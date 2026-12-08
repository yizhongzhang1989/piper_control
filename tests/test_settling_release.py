"""Arrival at position must not remove damping from a still-moving arm."""
import copy
import math
import pytest
from piper_control.controller import RobotController
from piper_control.model import RobotModel
from test_controller import StationaryFeedback
from test_settling_damping import make_backend
from test_tracking import Q

class Feedback(StationaryFeedback):
    def __init__(self):
        super().__init__();self.velocity=[0.]*6;self.tracking=False;self.damping=False;self.confirmed=False;self.events=[]
    def read(self):return dict(super().read(),velocities=self.velocity.copy())
    def set_tracking_active(self,v):self.tracking=v
    def set_settling_damping_active(self,v):self.damping=v;self.events.append((self.tracking,v))
    def settling_damping_returned(self):return not self.damping and self.confirmed


def test_position_arrival_freezes_integral_but_preserves_damping_until_speed_and_native_return():
    b=Feedback();c=RobotController(b,RobotModel(),goal_velocity_tolerance=.01,goal_settle_time=.15)
    m=c.movej(b.q,duration=1);start=c._start
    b.velocity[4]=.08
    for t in (1.,1.1,1.2):
        c._tick(start+t,.005)
        assert not b.tracking and b.damping
        assert c.motion(m['id'])['status']=='running' and c._settled_since is None
    # Zero measured speed initiates ramp-down; local speed/position pass alone
    # cannot count any of the dwell while native output has not returned.
    b.velocity[4]=0
    for t in (1.21,1.3,1.4):
        c._tick(start+t,.005)
        assert not b.tracking and not b.damping and c._settled_since is None
        assert c.motion(m['id'])['status']=='running'
    b.confirmed=True
    c._tick(start+1.41,.005);c._tick(start+1.55,.005)
    assert c.motion(m['id'])['status']=='running'
    c._tick(start+1.57,.005)
    assert c.motion(m['id'])['status']=='succeeded'


def test_velocity_reversal_resumes_only_damping_then_restarts_entire_dwell():
    b=Feedback();c=RobotController(b,RobotModel(),goal_settle_time=.15)
    m=c.movej(b.q,duration=1);start=c._start;b.confirmed=True
    c._tick(start+1.,.005);c._tick(start+1.01,.005)
    b.velocity[4]=-.08;c._tick(start+1.1,.005)
    assert b.damping and not b.tracking and c._settled_since is None
    b.velocity[4]=0;c._tick(start+1.11,.005);c._tick(start+1.12,.005)
    c._tick(start+1.26,.005);assert c.motion(m['id'])['status']=='running'
    c._tick(start+1.28,.005);assert c.motion(m['id'])['status']=='succeeded'


def test_incomplete_rms_window_retains_damping_and_stop_clears_both_flags():
    b=Feedback();c=RobotController(b,RobotModel(),goal_velocity_window=.1,goal_settle_time=.05)
    c.movej(b.q,duration=1);start=c._start
    for t in (1.,1.02,1.04,1.06,1.08):
        c._tick(start+t,.005);assert not b.tracking and b.damping
    c.stop();assert not b.tracking and not b.damping


def test_unconfirmed_native_return_times_out_without_success():
    b=Feedback();c=RobotController(b,RobotModel(),goal_timeout=.3,goal_settle_time=.05)
    m=c.movej(b.q,duration=1);start=c._start
    for t in (1.,1.1,1.2,1.31):c._tick(start+t,.005)
    r=c.motion(m['id']);assert r['status']=='aborted' and 'damping' in r['error']
    assert not b.damping and not b.tracking


def test_backend_retains_damping_without_changing_frozen_bias_or_target(tmp_path):
    b=make_backend(tmp_path,settling_kd_increment=[0.,0.,0.,0.,.6,0.])
    try:
        for _ in range(80):b.command(Q)
        bias=copy.deepcopy(b.integral.bias);target=b.raw.sent[-1][0]
        b.set_tracking_active(False);b.set_settling_damping_active(True)
        for _ in range(100):b.command(Q)
        assert b.raw.kd[4]==pytest.approx(.9)
        assert b.integral.bias==bias and b.raw.sent[-1][0]==target
        assert not b.settling_damping_returned()
        b.set_settling_damping_active(False)
        for _ in range(80):b.command(Q)
        assert b.raw.kd[4]==pytest.approx(.3)
        assert not b.settling_damping_returned()  # Raw lacks confirmation telemetry.
        original=b.raw.read
        def read():
            value=original();value['extra']['driver'].update(applied_kp=list(b.raw.kp),applied_kd=list(b.raw.kd));return value
        b.raw.read=read
        assert b.settling_damping_returned()
        def stale():
            value=read();value['extra']['driver']['applied_kd'][4]=.9;return value
        b.raw.read=stale
        assert not b.settling_damping_returned()
        assert b.integral.bias==bias and b.raw.sent[-1][0]==target
    finally:b.close()


@pytest.mark.parametrize('bad',[float('nan'),float('inf'),0.,-1.])
def test_invalid_applied_stiffness_cannot_confirm_return(tmp_path,bad):
    b=make_backend(tmp_path,settling_kd_increment=[0.,0.,0.,0.,.6,0.])
    try:
        b.set_tracking_active(False);read=b.raw.read
        def invalid():
            s=read();s['extra']['driver']['applied_kp']=[bad]*6;return s
        b.raw.read=invalid
        assert not b.settling_damping_returned()
    finally:b.close()


def test_simulation_damping_and_integral_gates_are_independent():
    from piper_control.backends.simulation import SimulationBackend
    b=SimulationBackend(settling_kd_increment=[0.,0.,0.,0.,.6,0.])
    try:
        b.enable(True);b.set_tracking_active(False);bias=b._integral.bias
        b.set_settling_damping_active(True)
        for _ in range(90):b.step(.005)
        assert b.kd[4]==pytest.approx(b._hold_kd[4]+.6) and b._integral.bias==bias
        assert not b.settling_damping_returned()
        b.set_settling_damping_active(False)
        for _ in range(90):b.step(.005)
        assert b.settling_damping_returned() and b._integral.bias==bias
    finally:b.close()
