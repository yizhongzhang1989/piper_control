"""Long opt-in dwell keeps delayed drift inside an owned finite motion, not a success."""
import copy
import os

import pytest
from robot_application_toolkit.control_lease import control_scope

from piper_control.controller import RobotController
from piper_control.model import RobotModel
from piper_control.settings import RuntimeSettings
from test_controller import StationaryFeedback


class Observed(StationaryFeedback):
    name = 'injected'
    def set_tracking_active(self, value): self.tracking = value
    def set_settling_integral_active(self, value): self.settling = value


@pytest.fixture
def rig(tmp_path, monkeypatch):
    clock = [0.]
    monkeypatch.setattr('time.monotonic', lambda: clock[0])
    backend = Observed()
    c = RobotController(backend, RobotModel(), goal_tolerance=.001,
                        goal_velocity_tolerance=.01, goal_settle_time=.2, goal_timeout=90.)
    c._settings = RuntimeSettings(c, tmp_path)
    c.control_lease._clock = lambda: clock[0]
    token = c.acquire_control('extended-dwell-test', 30)['token']
    with control_scope(token):
        c.configure_settings({'motion.goal_timeout':900., 'motion.goal_settle_time':360.})
        motion = c.movej(list(backend.q), duration=1.)
    def advance(until, renew=True):
        while clock[0] < until-1e-9:
            clock[0] = min(until, clock[0]+.05)
            if renew and int(round(clock[0]*20)) % 200 == 0:
                with control_scope(token): c.renew_control(30)
            c._tick(clock[0], .05)
    yield c, backend, clock, token, motion, advance
    c.close()


def test_delayed_drift_restarts_full_dwell_and_reopens_only_original_position_correction(rig):
    c,b,clock,token,motion,advance = rig
    goal = list(b.q)
    advance(133.)
    assert c.motion(motion['id'])['status'] == 'running'
    assert not b.tracking and b.settling
    b.q[3] += .0048
    advance(133.1)
    assert b.tracking and c._settled_since is None
    assert c.motion(motion['id'])['status'] == 'running'
    assert c.state()['target_positions'] == goal and c.state()['positions'] == b.q
    b.q[:] = goal
    advance(150.)
    since = c._settled_since
    advance(since+359.9)
    assert c.motion(motion['id'])['status'] == 'running'
    advance(since+360.1)
    assert c.motion(motion['id'])['status'] == 'succeeded'
    assert not b.tracking and not b.settling
    assert c.joint_goal_tolerances.tolist() == [.001]*6
    assert c.goal_velocity_tolerance == .01


@pytest.mark.parametrize('boundary', ['stop', 'release', 'expiry'])
def test_long_dwell_does_not_outlive_stop_or_ownership(rig, boundary):
    c,b,clock,token,motion,advance = rig
    advance(133.)
    with control_scope(token):
        if boundary == 'stop': c.stop()
        elif boundary == 'release': c.release_control()
    advance(165., renew=False)
    assert c.motion(motion['id'])['status'] != 'succeeded'
    assert c._plan is None and not b.tracking and not b.settling


def test_unresolved_drift_hits_finite_deadline_without_relaxing_goal(rig):
    c,b,clock,token,motion,advance = rig
    advance(133.)
    b.q[3] += .0048
    advance(901.1)
    assert c.motion(motion['id'])['status'] == 'aborted'
    assert 'joint4' in c.motion(motion['id'])['error']
    assert not b.tracking and not b.settling


def test_extended_setting_update_is_atomic_idle_only_and_has_hard_bounds(rig):
    c,b,clock,token,motion,advance = rig
    with control_scope(token):
        with pytest.raises(RuntimeError, match='Stop motion'):
            c.configure_settings({'motion.goal_timeout':800.})
        c.stop()
        before = copy.deepcopy(c.settings()['values'])
        for changes in ({'motion.goal_timeout':901.}, {'motion.goal_settle_time':361.},
                        {'motion.goal_timeout':359.}, {'motion.goal_settle_time':True}):
            with pytest.raises(ValueError): c.configure_settings(changes)
            assert c.settings()['values'] == before
        c.save_settings('long-dwell')
        c.configure_settings({'motion.goal_timeout':90., 'motion.goal_settle_time':.2})
        c.restore_settings('long-dwell')
        assert c.goal_timeout == 900. and c.goal_settle_time == 360.


@pytest.mark.skipif(os.environ.get('PIPER_TEST_ROS')!='1', reason='explicit isolated DDS opt-in required')
def test_real_dds_extended_settings_and_stop_without_http(tmp_path, monkeypatch):
    import threading
    import time
    import rclpy
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from robot_application_toolkit.ros_control import RosControlServer
    from robot_application_toolkit.ros_state import RosRobotClient
    monkeypatch.setattr('robot_application_toolkit.client.urlopen',
                        lambda *a,**k:pytest.fail('ROS must not fall back to HTTP'))
    b=Observed();c=RobotController(b,RobotModel(),goal_tolerance=.001)
    c._settings=RuntimeSettings(c,tmp_path);c.start()
    context=Context();rclpy.init(context=context)
    node=rclpy.create_node('extended_settling_test',namespace='/test_extended_settling',context=context)
    server=RosControlServer(node,c);executor=SingleThreadedExecutor(context=context);executor.add_node(node)
    thread=threading.Thread(target=executor.spin,daemon=True);thread.start()
    client=RosRobotClient(namespace='/test_extended_settling',timeout=5)
    try:
        client.info();client.acquire_control('dds-extended-settling',30)
        updated=client.configure_settings({'motion.goal_timeout':900.,'motion.goal_settle_time':360.})
        assert updated['values']['motion.goal_settle_time']==360.
        motion=client.movej(list(b.q),duration=.1)
        time.sleep(.4)
        assert client.motion(motion['id'])['status']=='running'
        assert client.query_state()['positions']==b.q
        with pytest.raises(RuntimeError):client.configure_settings({'motion.goal_timeout':800.})
        client.stop();assert client.motion(motion['id'])['status']=='cancelled'
        assert not b.tracking and not b.settling
        client.release_control()
    finally:
        client.close();executor.shutdown();thread.join(timeout=5)
        server.close();node.destroy_node();rclpy.shutdown(context=context);c.close()
