import copy
import threading
import time
from types import SimpleNamespace

import numpy as np
import pytest

from piper_control.fixed_probe_handoff import captured_fixed_target, requested_fixed_target
from piper_control.ros2_runtime import ManagedController


class Model:
    names = [f'joint{i}' for i in range(1, 7)]
    def forward(self, q):
        matrix = np.eye(4)
        matrix[0, 3] = .3 * sum(q)
        return matrix


def captured(q, wall=10., mono=20.):
    records = [dict(sequence=i, reference_unix_s=wall + d,
                    reference_monotonic_s=mono + d,
                    target_positions=list(q), target_velocities=[0.] * 6,
                    control_cycle=dict(epoch_first_sequence=1, fixed_target_probe_torque_nm=[0.] * 6))
               for i, d in [(1, 0.), (2, .005)]]
    return dict(connected=True, enabled=True, errors=[], feedback_age=.01,
                positions=list(q), ros2_control=dict(armed=True, claimed=True, stopping=False),
                fixed_target_torque_probe=dict(configured=True, active=True, last_rejection=None,
                    started_monotonic_s=mono, elapsed_s=.005, reference_positions=list(q),
                    request_nm=[0.] * 6, position_offset_rad=[0.] * 6),
                feedback_timing=dict(sample_unix_s=wall + .006, published_unix_s=wall + .007),
                tracking_reference_history=dict(records=records))


def test_exact_current_epoch_capture_one_code_and_unchanged_written_target():
    requested = np.zeros(6);q=requested.copy();q[3]=-.001
    result=captured_fixed_target(captured(q),requested,Model(),9.999,19.999,10.01)
    assert result['captured_positions']==q.tolist() and result['tcp_delta_m']==pytest.approx(.0003)
    assert requested.tolist()==[0.] * 6


@pytest.mark.parametrize('change',[
    lambda s:s['fixed_target_torque_probe'].__setitem__('started_monotonic_s',19.),
    lambda s:s['fixed_target_torque_probe'].__setitem__('elapsed_s',.5),
    lambda s:s['fixed_target_torque_probe']['request_nm'].__setitem__(3,.001),
    lambda s:s.__setitem__('errors',['CAN fault']),
    lambda s:s.__setitem__('feedback_age',.2),
    lambda s:s['ros2_control'].__setitem__('armed',False),
    lambda s:s['tracking_reference_history']['records'][1]['target_positions'].__setitem__(3,.001),
    lambda s:s['tracking_reference_history']['records'][1].__setitem__('sequence',3),
    lambda s:s['tracking_reference_history']['records'][1]['control_cycle'].__setitem__('epoch_first_sequence',2),
])
def test_invalid_capture_never_relaxes_immutable_target_or_health(change):
    s=captured([0.] * 6);change(s)
    with pytest.raises(RuntimeError):captured_fixed_target(s,np.zeros(6),Model(),9.999,19.999,10.01)


def test_combined_space_budget_and_more_than_one_code_rejected():
    for q in [[0,0,0,.002,0,0],[.001,.001,.001,0,0,0]]:
        with pytest.raises(RuntimeError):captured_fixed_target(captured(q),np.zeros(6),Model(),9.999,19.999,10.01)


def test_unclaimed_capture_waits_and_nonconstant_request_is_rejected():
    s=captured([0.] * 6);s['ros2_control']['claimed']=False
    assert captured_fixed_target(s,np.zeros(6),Model(),9.999,19.999,10.01) is None
    points=[dict(time_from_start=t,positions=[0.] * 6,velocities=[0.] * 6)for t in [0.,18.]]
    assert requested_fixed_target(points,None,Model.names).tolist()==[0.] * 6
    points[1]['positions'][3]=.001
    with pytest.raises(ValueError):requested_fixed_target(points,None,Model.names)


@pytest.mark.parametrize('planning_code',[0.,-.001])
def test_planning_and_activation_encoder_changes_use_actual_native_seed(planning_code):
    class TestController(ManagedController):
        def __init__(self):
            self._lock=threading.RLock();self._epoch=1;self.model=Model();self.cancelled=False
            self.backend=SimpleNamespace(read=self.read,select=self.select,hold=self.hold,trajectory_controller='jtc')
            self.current=dict(fixed_target_torque_probe=dict(configured=True))
            self.planner=SimpleNamespace(trajectory=lambda seed,points,names:copy.deepcopy(points))
        def read(self):return copy.deepcopy(self.current)
        def select(self,name):
            assert name=='jtc';time.sleep(.012)
            q=[0,0,0,-.001,0,0];self.current=captured(q,time.time()-.008,time.monotonic()-.008)
        def hold(self):self.held=True
        def _prepare(self):return np.array([0,0,0,planning_code,0,0]),self._epoch
        def _submit(self,plan,kind,epoch):
            assert kind=='trajectory' and epoch==self._epoch
            self.submitted=plan;self._motion=dict(id='sameownership');return self._motion.copy()
        def _cancel(self):self.cancelled=True
    controller=TestController()
    points=[dict(time_from_start=t,positions=[0.] * 6,velocities=[0.] * 6)for t in [0.,18.]]
    result=controller.trajectory(points)
    assert all(p['positions']==[0,0,0,-.001,0,0]for p in controller.submitted)
    assert result['fixed_target_probe_handoff']['requested_positions']==[0.] * 6
    assert points[0]['positions']==[0.] * 6 and not controller.cancelled
    controller.backend.select=lambda name:None
    controller.current['errors']=['fault afteractivation']
    with pytest.raises(RuntimeError):controller.trajectory(points)
    assert controller.cancelled and controller.held
