"""Application servo producers and rejection paths against real ros2_control."""

import copy
import os
import time

import numpy as np
import pytest

from test_ros2_control_ros import controllers, wait_for
import test_ros2_control_ros

runtime = test_ros2_control_ros.runtime

pytestmark = pytest.mark.skipif(os.environ.get('PIPER_TEST_ROS2_CONTROL') != '1',
                                reason='Explicit isolated DDS integration required')


@pytest.mark.parametrize('operation', ['servo_joints', 'servo_pose', 'servo_twist'])
def test_stream_tracks_measured_feedback_and_timeout_closes_gate(runtime, operation):
    t, client, _, _, log, _ = runtime
    client.acquire_control('servo-integration', ttl_s=30.)
    client.enable()
    motion = client.movej([.1, .7, -.8, .2, .3, .1])
    wait_for(lambda: client.motion(motion['id'])['status'] != 'running', log.read_text)
    assert client.motion(motion['id'])['status'] == 'succeeded'
    before = client.state()
    if operation == 'servo_joints':
        target = list(before['positions']); target[0] += .04
        payload = {'positions': target}
    elif operation == 'servo_pose':
        pose = copy.deepcopy(before['tcp_pose']); pose['position'][0] += .002
        payload = {'pose': pose, 'frame': 'base'}
    else:
        payload = {'linear': [.004, 0., 0.], 'angular': [0., 0., 0.], 'frame': 'base'}
    until = time.monotonic() + .6
    while time.monotonic() < until:
        assert client._rpc(operation, payload)['accepted']
        time.sleep(.025)
    assert controllers(t)['forward_position_controller'] == 'active'
    assert np.max(np.abs(np.asarray(client.state()['positions']) - before['positions'])) > .001
    wait_for(lambda: not t.read()['command_ready'], log.read_text, timeout=2.)
    assert controllers(t)['forward_position_controller'] == 'inactive'
    held = np.asarray(t.read()['positions']); time.sleep(.2)
    assert np.max(np.abs(np.asarray(t.read()['positions']) - held)) < .003
    # A new producer request may recover, but the timed-out stream never resumes.
    client.acquire_control('after-stream-timeout', ttl_s=30.)
    client.enable(); client.release_control()


def test_invalid_application_commands_do_not_change_target_or_controller(runtime):
    t, client, _, _, _, _ = runtime
    client.acquire_control('rejections', ttl_s=30.); client.enable()
    before = list(t.read()['target_positions'])
    for operation, payload in [
        ('movej', {'positions': [10.]*6, 'duration': 0.}),
        ('movej', {'positions': [0.]*5, 'duration': 0.}),
        ('servo_twist', {'linear': [0., 0., 0.], 'angular': [0., 0., 0.], 'frame': 'wrong'}),
        ('gripper', {'width': .01, 'effort': 1.}),
        ('start_calibration', {'kind': 'gravity', 'joint': 2}),
    ]:
        with pytest.raises(RuntimeError):
            client._rpc(operation, payload)
        assert t.read()['target_positions'] == before
        assert controllers(t)['forward_position_controller'] == 'inactive'
        assert controllers(t)['joint_trajectory_controller'] == 'inactive'
    client.release_control()


@pytest.mark.parametrize('operation', ['freedrive', 'servo_joints'])
def test_hardware_stop_revokes_active_application_and_clears_its_mode(runtime, operation):
    t, client, _, _, log, _ = runtime
    client.acquire_control('hardware-stop', ttl_s=30.); client.enable()
    if operation == 'freedrive':
        client.freedrive(True)
        wait_for(lambda: client.state()['freedrive']['active'], log.read_text)
    else:
        q = list(client.state()['positions']); q[0] += .04
        client.servo_joints(q)
        wait_for(lambda: client.state()['mode'] == 'servo_joints', log.read_text)
    t.hold()  # Bypass the application: the hardware gate owns the stop.
    wait_for(lambda: not client.state()['control_lease']['active'], log.read_text)
    assert client.state()['mode'] == 'idle'
    assert not client.state()['freedrive']['active']
    assert not t.read()['command_ready']
    with pytest.raises(RuntimeError):
        client.servo_joints(list(client.state()['positions']))
    client.acquire_control('new-after-hardware-stop', ttl_s=30.)
    client.freedrive(False)  # Idempotent exit must not implicitly re-enable.
    assert not t.read()['command_ready']
    client.enable(); client.freedrive(True); client.freedrive(False)
    client.release_control()
