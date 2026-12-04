"""Native no-I/O controller replay, including Python boundary validation."""
import copy
from pathlib import Path

import pytest

from piper_x_driver import _core


CONFIG = Path(__file__).parents[1] / 'vendor/Piper_workspace/config/examples/arms'


def inputs():
    q = [.1, .5, -.5, .2, .2, .2]
    feedback = dict(positions=q+[.02], velocities=[0.]*6, efforts=[0.]*6,
                    enabled=[True]*7, ages=[.005]*11,
                    status=dict(ctrl_mode=1, arm_status=0, mode_feedback=6,
                                teach_status=2, motion_status=0, trajectory_num=0, err_code=0))
    command = dict(position=q, velocity=[0.]*6, kp=[30.]*6, kd=[2.]*6, torque=[0.]*6)
    return feedback, command


def test_native_shadow_exposes_computed_frames_and_real_warmup_history():
    shadow = _core.MitShadow(str(CONFIG), 'arm_1', {'gravity_scale':0., 'friction_scale':0.,
                                                's_a':2., 'offset_ramp_s':2.})
    feedback, command = inputs()
    first = shadow.step(feedback, command, .005)
    for _ in range(499):
        settled = shadow.step(feedback, command, .005)
    assert first['adaptive_scale'] == pytest.approx(.005)
    assert first['frames'] != settled['frames']
    assert settled['computed_outputs'] == 500
    assert settled['computed_output']['kp'] == pytest.approx([90.]*6)
    assert settled['hardware_io'] is False
    assert [frame['can_id'] for frame in settled['frames']] == list(range(0x15a, 0x160))


@pytest.mark.parametrize('bad', ['seven_velocities', 'six_positions', 'integer_enable', 'nan_torque'])
def test_binding_rejects_bad_dimensions_types_and_nonfinite_values_without_advancing(bad):
    shadow = _core.MitShadow(str(CONFIG), 'arm_1')
    feedback, command = inputs()
    wrong_feedback, wrong_command = copy.deepcopy(feedback), copy.deepcopy(command)
    if bad == 'seven_velocities': wrong_command['velocity'].append(0.)
    if bad == 'six_positions': wrong_feedback['positions'].pop()
    if bad == 'integer_enable': wrong_feedback['enabled'][0] = 1
    if bad == 'nan_torque': wrong_command['torque'][0] = float('nan')
    with pytest.raises(ValueError):
        shadow.step(wrong_feedback, wrong_command, .005)
    assert shadow.step(feedback, command, .005)['computed_outputs'] == 1


def settled_shadow(overrides=None):
    settings = {'gravity_scale':.89, 'friction_scale':0., 's_a':2., 'offset_ramp_s':0.}
    settings.update(overrides or {})
    shadow = _core.MitShadow(str(CONFIG), 'arm_1', settings)
    feedback, command = inputs()
    command['kp'] = [51.,120.,120.,24.,3.,2.5]
    command['kd'] = [4.,8.,10.,.53,.3,.01]
    for _ in range(220):
        value = shadow.step(feedback, command, .005)
    return shadow, feedback, command, value


def test_watchdog_withdraws_quantized_bias_without_changing_original_hold():
    shadow, feedback, command, original = settled_shadow()
    pulse = copy.deepcopy(command)
    quantum = 32*_core.JOINT_TORQUE_C[3]/4095
    pulse['torque'][3] = 4*quantum
    active = shadow.step(feedback, pulse, .005)
    baseline_code = int.from_bytes(original['frames'][3]['data'], 'big') & 4095
    active_code = int.from_bytes(active['frames'][3]['data'], 'big') & 4095
    assert active_code - baseline_code == 4
    for i, (a, b) in enumerate(zip(active['frames'], original['frames'])):
        assert int.from_bytes(a['data'], 'big') >> 12 == int.from_bytes(b['data'], 'big') >> 12
        if i != 3: assert a == b
    for _ in range(4): shadow.elapse(feedback, .04)
    before_timeout = shadow.elapse(feedback, .03)
    assert before_timeout['command_age_s'] == pytest.approx(.19)
    assert before_timeout['frames'] == active['frames']
    expired = shadow.elapse(feedback, .02)
    assert expired['command_age_s'] == pytest.approx(.21)
    assert expired['frames'] == original['frames']
    assert expired['retained_command']['torque'] == (0.,)*6
    for field in ('position', 'kp', 'kd'):
        assert expired['retained_command'][field] == tuple(command[field])
    # No automatic retry/resume of the old pulse on later watchdog cycles.
    for _ in range(20):
        assert shadow.elapse(feedback, .05)['frames'] == original['frames']
    resumed = shadow.step(feedback, command, .005)
    assert resumed['frames'] == original['frames']
    assert resumed['command_age_s'] == 0
    assert not resumed['hardware_io']


def test_watchdog_recomputes_gravity_from_new_feedback_instead_of_replaying_old_bytes():
    shadow, feedback, command, original = settled_shadow()
    reference, _, _, _ = settled_shadow()
    pulse = copy.deepcopy(command)
    pulse['velocity'][3] = .01
    pulse['torque'][3] = .0335
    shadow.step(feedback, pulse, .005)
    reference.step(feedback, command, .005)
    moved = copy.deepcopy(feedback)
    moved['positions'][1] += .003
    for _ in range(6):
        expired = shadow.elapse(moved, .04)
        expected = reference.step(moved, command, .04)
    assert expired['gravity'] != original['gravity']
    assert expired['frames'] == expected['frames']
    assert expired['retained_command']['position'] == tuple(command['position'])
    assert expired['retained_command']['velocity'] == (0.,)*6
    assert expired['retained_command']['torque'] == (0.,)*6


def test_elapsed_replay_cannot_invent_a_startup_hold():
    shadow = _core.MitShadow(str(CONFIG), 'arm_1')
    feedback, command = inputs()
    with pytest.raises(ValueError, match='previously supplied'):
        shadow.elapse(feedback, .005)
    value = shadow.step(feedback, command, .005)
    assert value['computed_outputs'] == 1 and value['elapsed'] == .005


@pytest.mark.parametrize('bad', ['stale', 'disabled', 'wrong_mode', 'fault', 'nan',
                               'dimension', 'integer_enable', 'dt_zero', 'dt_large', 'dt_nan'])
def test_invalid_elapsed_feedback_does_not_refresh_command_or_advance_time(bad):
    shadow, feedback, _, original = settled_shadow()
    wrong = copy.deepcopy(feedback)
    dt = .005
    if bad == 'stale': wrong['ages'][0] = .201
    elif bad == 'disabled': wrong['enabled'][3] = False
    elif bad == 'wrong_mode': wrong['status']['mode_feedback'] = 1
    elif bad == 'fault': wrong['status']['err_code'] = 1
    elif bad == 'nan': wrong['velocities'][3] = float('nan')
    elif bad == 'dimension': wrong['positions'].pop()
    elif bad == 'integer_enable': wrong['enabled'][3] = 1
    elif bad == 'dt_zero': dt = 0.
    elif bad == 'dt_large': dt = .051
    elif bad == 'dt_nan': dt = float('nan')
    with pytest.raises(ValueError): shadow.elapse(wrong, dt)
    next_value = shadow.elapse(feedback, .005)
    assert next_value['computed_outputs'] == original['computed_outputs']+1
    assert next_value['elapsed'] == pytest.approx(original['elapsed']+.005)
    assert next_value['command_age_s'] == pytest.approx(.005)
