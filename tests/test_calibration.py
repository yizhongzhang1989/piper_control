import time
import numpy as np
import pytest
from fastapi.testclient import TestClient
from piper_control.model import RobotModel
from piper_control.controller import RobotController
from piper_control.backends.simulation import SimulationBackend
from piper_control.calibration import sweep_plan
from piper_control.server import create_app


@pytest.fixture
def robot(tmp_path,monkeypatch):
    monkeypatch.setenv('XDG_STATE_HOME',str(tmp_path))
    model=RobotModel();c=RobotController(SimulationBackend(model),model)
    c.enable()
    yield c
    c.close()


def test_sweep_preserves_other_axes_and_has_true_constant_speed(robot):
    q=np.asarray(robot.state()['positions'])
    plan=sweep_plan(q,1,q[1]+.3,.12,robot.planner)
    positions,velocities=zip(*(plan.sample(t) for t in np.linspace(0,plan.duration,100)))
    np.testing.assert_allclose(np.asarray(positions)[:,[0,2,3,4,5]],np.tile(q[[0,2,3,4,5]],(100,1)))
    assert np.max(np.asarray(velocities)[:,1])==pytest.approx(.12,abs=1e-7)
    np.testing.assert_allclose(plan.sample(0)[1],0,atol=1e-9)
    np.testing.assert_allclose(plan.sample(plan.duration)[1],0,atol=1e-9)
    assert plan.sample(plan.duration)[0][1]==pytest.approx(q[1]+.3)


def test_calibration_excludes_all_motion_and_parameter_writers_and_stop_keeps_target(robot):
    held=robot.state()['target_positions']
    job=robot.start_calibration(kind='gravity',joint=2,q_min=.46,q_max=.54,num_points=3,settle_time=.2,approach_speed=.2)
    assert job['active']
    for command in [lambda:robot.movej(held),lambda:robot.servo_joints(held),
                    lambda:robot.servo_twist([.01,0,0],[0,0,0]),lambda:robot.gripper(.01),
                    lambda:robot.configure_frames(reference=robot.state()['tcp_pose']),
                    lambda:robot.configure_settings({'motion.stream_timeout':.3}),lambda:robot.enable()]:
        with pytest.raises(RuntimeError):command()
    now=time.monotonic()
    for i in range(100):robot._tick(now+i*.005,.005)
    target=robot.state()['target_positions']
    assert target!=held
    robot.stop()
    assert robot.calibration()['status']=='cancelled'
    assert robot.state()['target_positions']==target
    for i in range(30):robot._tick(now+.5+i*.005,.005)
    assert robot.state()['target_positions']==target


def test_gravity_collect_fit_and_explicit_apply_simulation(robot):
    start=robot.state()['target_positions']
    robot.start_calibration(kind='gravity',joint=2,q_min=.4,q_max=.6,num_points=5,settle_time=.6,approach_speed=.1)
    now=time.monotonic()
    for i in range(18000):
        robot._tick(now+i*.005,.005)
        if robot._calibration.status!='collecting':break
    job=robot._calibration
    if job._thread:job._thread.join(timeout=15)
    assert job.status=='succeeded',job.snapshot()
    assert len(job.samples)>40
    assert not job.result['applied']
    np.testing.assert_allclose(robot._q,start,atol=1e-12)
    assert (job.directory/'samples.csv').is_file()
    assert (job.directory/'candidate.yaml').is_file()
    with pytest.raises(RuntimeError,match='disable motors'):robot.apply_calibration(job.id)
    robot.disable()
    assert robot.apply_calibration(job.id)['result']['applied']


def test_calibration_transport_rejects_zero_when_enabled_and_bad_ranges(robot):
    with TestClient(create_app(robot)) as client:
        bad={'kind':'gripper_zero','confirm_supported':True,'confirm_closed_unloaded':True}
        assert client.post('/api/calibration/start',json=bad).status_code==409
        assert client.post('/api/calibration/start',json={'kind':'gravity','q_min':-.1,'q_max':.1}).status_code==422
        assert robot.calibration() is None
        robot.disable()
        result=client.post('/api/calibration/start',json=bad)
        assert result.status_code==200,result.text
        robot._calibration._thread.join(timeout=2)
        assert robot.calibration()['status']=='succeeded'
        assert not robot.state()['enabled']


def test_friction_collection_and_vendor_fitting(robot):
    robot.start_calibration(kind='friction',joint=2,q_min=.35,q_max=.65,speeds=[.03,.06,.12],
                            settle_time=.3,approach_speed=.2)
    now=time.monotonic()
    for i in range(22000):
        robot._tick(now+i*.005,.005)
        if robot._calibration.status!='collecting':break
    job=robot._calibration
    if job._thread:job._thread.join(timeout=20)
    assert job.status=='succeeded',job.snapshot()
    assert len(job.samples)>300
    assert all(np.isfinite(list(job.result['metrics'].values())))
    assert not job.result['applied']


@pytest.mark.parametrize('field',['positions','velocities','efforts'])
def test_invalid_calibration_feedback_aborts_without_advancing_target(robot,monkeypatch,field):
    robot.start_calibration(kind='gravity',joint=2,q_min=.4,q_max=.6)
    before=robot.state()['target_positions']
    read=robot.backend.read
    def invalid():
        data=read();data[field][0]=float('nan');return data
    monkeypatch.setattr(robot.backend,'read',invalid)
    robot._tick(time.monotonic(),.005)
    assert robot.calibration()['status']=='failed'
    assert 'finite' in robot.calibration()['error']
    assert robot._q.tolist()==before
