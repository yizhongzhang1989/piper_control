"""Standard ROS parameter transactions against the actual hardware plugin.

Simulation verifies admission, atomicity and lifecycle, not physical gain tuning.
"""
import copy
import os

import pytest

import test_ros2_control_ros
from test_ros2_control_ros import action_goal, controllers, wait_for

runtime = test_ros2_control_ros.runtime
pytestmark = pytest.mark.skipif(os.environ.get('PIPER_TEST_ROS2_CONTROL') != '1',
                                reason='Explicit isolated DDS integration required')


def set_parameters(t, **values):
    from rcl_interfaces.srv import SetParametersAtomically
    from rclpy.parameter import Parameter
    client = t.node.create_client(SetParametersAtomically, 'hardware/set_parameters_atomically',
                                 callback_group=t.group)
    try:
        request = SetParametersAtomically.Request(parameters=[
            Parameter(name, Parameter.Type.DOUBLE_ARRAY, list(map(float, value))).to_parameter_msg()
            for name, value in values.items()])
        return t.call(client, request).result
    finally:
        t.node.destroy_client(client)


def get_parameters(t, names):
    from rcl_interfaces.srv import GetParameters
    from rclpy.parameter import parameter_value_to_python
    client = t.node.create_client(GetParameters, 'hardware/get_parameters', callback_group=t.group)
    try:
        return dict(zip(names, map(parameter_value_to_python,
                        t.call(client, GetParameters.Request(names=names)).values)))
    finally:
        t.node.destroy_client(client)


def test_atomic_parameters_validate_before_mutation_and_never_enable(runtime):
    t, _, _, _, log, _ = runtime
    original = copy.deepcopy(t.read())
    stiffness = original['impedance']['stiffness']
    damping = original['impedance']['damping']
    names = ['impedance.stiffness', 'impedance.damping', 'freedrive.damping']
    assert original['impedance']['stiffness_limits'] == [500.] * 6
    assert not set_parameters(t, **{'impedance.stiffness': [501.] * 6}).successful
    for invalid in ([1.] * 5, [float('nan')] * 6, [0.] * 6, [101.] * 6):
        result = set_parameters(t, **{'impedance.stiffness': [20.] * 6, 'impedance.damping': invalid})
        assert not result.successful and result.reason
        assert get_parameters(t, names)['impedance.stiffness'] == stiffness
        assert t.read()['impedance']['revision'] == 0
    result = set_parameters(t, **{'impedance.stiffness': [20.] * 6, 'impedance.damping': [1.] * 6})
    assert result.successful, result.reason
    wait_for(lambda: t.read()['impedance']['revision'] == 1, log.read_text)
    assert get_parameters(t, names)['impedance.damping'] == [1.] * 6
    assert not t.read()['enabled'] and not t.read()['command_ready']
    assert t.read()['impedance']['applied_revision'] is None
    assert t.read()['target_positions'] == original['target_positions']
    assert controllers(t)['forward_position_controller'] == 'inactive'
    assert set_parameters(t, **{'impedance.stiffness': stiffness, 'impedance.damping': damping}).successful


@pytest.mark.parametrize('runtime', [{'stiffness_limits': [750., 500., 600., 500., 500., 500.]}], indirect=True)
def test_explicit_joint_limits_match_application_and_atomic_parameters(runtime):
    t, client, _, _, log, _ = runtime
    limits = [750., 500., 600., 500., 500., 500.]
    wait_for(lambda: t.read()['impedance']['stiffness_limits'] == limits, log.read_text)
    original = copy.deepcopy(t.read())
    assert not original['enabled'] and not original['command_ready']
    assert client.settings()['fields']['driver.impedance.stiffness']['max'] == 750.
    for invalid in ([751., 20., 20., 20., 20., 20.], [20., 20., 601., 20., 20., 20.],
                    [20., 20., 20., 501., 20., 20.]):
        assert not set_parameters(t, **{'impedance.stiffness': invalid}).successful
        assert get_parameters(t, ['impedance.stiffness'])['impedance.stiffness'] == original['impedance']['stiffness']
    valid = [600., 100., 550., 30., 10., 10.]
    assert set_parameters(t, **{'impedance.stiffness': valid}).successful
    wait_for(lambda: t.read()['impedance']['stiffness'] == valid, log.read_text)
    assert not t.read()['enabled'] and not t.read()['command_ready']
    assert t.read()['target_positions'] == original['target_positions']
    client.acquire_control('explicit_joint_limits', ttl_s=3.)
    try:
        assert client.settings()['fields']['driver.impedance.stiffness']['element_max'] == limits
        with pytest.raises((RuntimeError, ValueError), match='per-joint bounds'):
            client.configure_settings({'driver.impedance.stiffness': [600.] * 6})
        valid[0] = 700.
        client.configure_settings({'driver.impedance.stiffness': valid})
        wait_for(lambda: t.read()['impedance']['stiffness'] == valid, log.read_text)
        assert not t.read()['enabled'] and not t.read()['command_ready']
    finally:
        client.release_control()


def test_live_parameters_preserve_motion_and_physical_teaching_priority(runtime):
    from std_srvs.srv import SetBool
    t, _, _, _, log, _ = runtime
    t.set_enabled(True)
    t.select('joint_trajectory_controller')
    q = list(t.read()['positions']); q[0] += .15
    handle = action_goal(t, q, duration=2.)
    assert set_parameters(t, **{'impedance.stiffness': [25.] * 6, 'freedrive.damping': [2.] * 6}).successful
    wait_for(lambda: t.read()['impedance']['applied_revision'] == 1, log.read_text)
    assert controllers(t)['joint_trajectory_controller'] == 'active'
    assert t.wait(handle.get_result_async()).status == 4
    button = t.node.create_client(SetBool, 'hardware/simulate_physical_teach', callback_group=t.group)
    try:
        assert t.call(button, SetBool.Request(data=True)).success
        wait_for(lambda: not t.read()['command_ready'], log.read_text)
        assert not set_parameters(t, **{'impedance.damping': [2.] * 6}).successful
        assert t.call(button, SetBool.Request(data=False)).success
        assert not set_parameters(t, **{'impedance.damping': [2.] * 6}).successful
        t.set_enabled(True)
        assert set_parameters(t, **{'impedance.damping': [2.] * 6}).successful
        wait_for(lambda: t.read()['impedance']['applied_revision'] == 2, log.read_text)
        t.set_freedrive(True)
        assert set_parameters(t, **{'freedrive.damping': [3.] * 6}).successful
        wait_for(lambda: t.read()['impedance']['applied_revision'] == 3, log.read_text)
        assert t.read()['freedrive']['active']
        t.set_freedrive(False)
        t.hold()
    finally:
        t.node.destroy_client(button)


def test_parameter_confirmation_accepts_roundoff_but_rejects_different_values(runtime):
    t, _, _, _, _, _ = runtime
    damping = [17.9700271285271, 27.95084971874737, 20., 3.,
               0.9006664199358162, 0.19572174125528313]
    t.configure_driver_parameters({'impedance.damping': damping})
    assert t.read()['impedance']['damping'] == pytest.approx(damping, rel=1e-12, abs=1e-12)
    assert not t.read()['enabled'] and not t.read()['command_ready']
    assert t.read()['impedance']['revision'] == 1
    read = t.read
    def mismatched_feedback():
        value = read()
        value['impedance']['damping'][2] += 1e-6
        return value
    t.read = mismatched_feedback
    try:
        with pytest.raises(RuntimeError, match='fresh hardware confirmation'):
            t.configure_driver_parameters({'impedance.damping': damping})
    finally:
        t.read = read
    assert get_parameters(t, ['impedance.damping'])['impedance.damping'] == damping
