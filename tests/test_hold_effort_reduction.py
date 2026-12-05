"""Native protocol calculations only; no hardware backend is constructed."""
import copy

import pytest

from piper_control.backends.hold_effort_reduction import plan_hold_effort_reduction
from piper_control.backends.hold_gain_preflight import decode_hold_frames, equivalent_effort
from piper_control.backends.load_preserving_stiffness import encode_supported_hold


def observed_frames(kp, kd, actuator, gravity):
    return [dict(can_id=f['can_id'], data=list(f['data']))
            for f in encode_supported_hold(kp, kd, actuator, gravity)]


def basis(joint=1):
    kp = [20., 20., 15., 8., 3., 3.]
    kd = [4., 4., 10., .53, .9, .7]
    actuator = [.1, .5, -.5, .2, .1, .1]
    gravity = [0., -4., -4., -.3, -.1, 0.]
    motor = [.07, .5, -.6, .2, .1, .1]
    frames = observed_frames(kp, kd, actuator, gravity)
    force = equivalent_effort(frames, motor, [0.] * 6)[joint - 1]
    return dict(kp=kp, kd=kd, actuator=actuator, gravity=gravity,
                motor_positions=motor, reference_frames=frames, joint=joint,
                target_equivalent_nm=force - .075 if force > 0 else force + .075)


@pytest.mark.parametrize('joint', [1, 2])
def test_both_signs_reduce_monotonically_and_preserve_all_other_native_bytes(joint):
    args = basis(joint)
    original = copy.deepcopy(args)
    result = plan_hold_effort_reduction(**args)
    assert args == original
    assert result['candidate_usable'] and result['protocol_bounds_passed']
    assert not result['hardware_io'] and not result['execution_authorized']
    assert not result['physical_stopping_verified']
    rows = result['candidates']
    assert len(rows) == 201 and rows[0]['actuator'] == args['actuator']
    assert rows[0]['frames'] == args['reference_frames']
    magnitudes = [abs(row['equivalent_nm']) for row in rows]
    assert all(a >= b - 1e-12 for a, b in zip(magnitudes, magnitudes[1:]))
    for row in rows:
        assert row['kp'] == args['kp'] and row['kd'] == args['kd']
        assert abs(row['equivalent_nm']) >= abs(row['requested_equivalent_nm']) - 1e-12
        assert row['max_step_equivalent_nm'] <= .01
        assert row['max_baseline_equivalent_nm'] <= .1
        for i, frame in enumerate(row['frames']):
            if i != joint - 1:
                assert frame == args['reference_frames'][i]
                assert row['actuator'][i] == args['actuator'][i]
            else:
                assert frame['data'][2:] == args['reference_frames'][i]['data'][2:]
    quantum = decode_hold_frames(rows[-1]['frames'])[joint - 1]['kp'] * 25 / 65535
    assert abs(result['endpoint_residual_nm']) < quantum + 1e-12


def test_delta_is_independent_of_frozen_position_and_velocity_sensitivity():
    args = basis()
    result = plan_hold_effort_reduction(**args)
    first, last = result['candidates'][0], result['candidates'][-1]
    expected = last['equivalent_nm'] - first['equivalent_nm']
    for delta in (-.002, 0., .002):
        for velocity in (-.02, 0., .02):
            q = args['motor_positions'][:]
            q[0] += delta
            v = [velocity] + [0.] * 5
            change = equivalent_effort(last['frames'], q, v)[0] - equivalent_effort(first['frames'], q, v)[0]
            assert change == pytest.approx(expected, abs=1e-12)


def test_sub_lsb_request_keeps_exact_actuator_float_and_is_not_usable():
    args = basis()
    args['target_equivalent_nm'] = equivalent_effort(args['reference_frames'], args['motor_positions'], [0.] * 6)[0] - 1e-5
    result = plan_hold_effort_reduction(**args)
    assert result['protocol_bounds_passed'] and not result['effective_wire_change']
    assert not result['candidate_usable']
    assert all(row['actuator'] == args['actuator'] for row in result['candidates'])
    assert result['endpoint_residual_nm'] == pytest.approx(1e-5)


def test_coarse_native_quantum_retains_failed_steps_instead_of_filtering_them():
    args = basis()
    args['kp'][0] = 100.
    args['reference_frames'] = observed_frames(args['kp'], args['kd'], args['actuator'], args['gravity'])
    initial = equivalent_effort(args['reference_frames'], args['motor_positions'], [0.] * 6)[0]
    args['target_equivalent_nm'] = initial - .09
    result = plan_hold_effort_reduction(**args)
    assert result['effective_wire_change'] and result['peak_step_equivalent_nm'] > .01
    assert not result['protocol_bounds_passed'] and not result['candidate_usable']
    assert len(result['candidates']) == 201


def test_longer_duration_changes_timing_without_changing_wire_path():
    short = plan_hold_effort_reduction(**basis(), duration_s=4.)
    long = plan_hold_effort_reduction(**basis(), duration_s=20.)
    assert [r['frames'] for r in short['candidates']] == [r['frames'] for r in long['candidates']]
    assert long['candidates'][-1]['time_s'] == 20.
    assert min(b['time_s'] - a['time_s'] for a, b in zip(long['candidates'], long['candidates'][1:])) == pytest.approx(.1)


def test_zero_target_never_changes_effort_sign_and_reports_quantization_residual():
    args = basis()
    wire = decode_hold_frames(args['reference_frames'])[0]
    args['motor_positions'][0] += (equivalent_effort(args['reference_frames'], args['motor_positions'], [0.] * 6)[0] - .025) / wire['kp']
    args['target_equivalent_nm'] = 0.
    result = plan_hold_effort_reduction(**args)
    assert result['candidate_usable']
    assert 0 <= result['realized_endpoint_nm'] < wire['kp'] * 25 / 65535
    assert all(row['equivalent_nm'] >= 0 for row in result['candidates'])


def test_native_bytes_reference_and_observer_byte_lists_are_equivalent():
    args = basis()
    lists = plan_hold_effort_reduction(**args)
    args['reference_frames'] = encode_supported_hold(args['kp'], args['kd'], args['actuator'], args['gravity'])
    assert plan_hold_effort_reduction(**args) == lists


def test_small_stiffness_cannot_hide_a_large_actuator_reference_change():
    args = basis(4)
    args['kp'][3] = .5
    args['gravity'][3] = 0.
    args['motor_positions'][3] = -.1
    args['reference_frames'] = observed_frames(args['kp'], args['kd'], args['actuator'], args['gravity'])
    force = equivalent_effort(args['reference_frames'], args['motor_positions'], [0.] * 6)[3]
    args['target_equivalent_nm'] = force - .075
    with pytest.raises(ValueError, match='0.05 rad'):
        plan_hold_effort_reduction(**args)


@pytest.mark.parametrize('fault', ['joint_bool', 'joint_zero', 'target_bool', 'nan',
                                  'increase', 'cross_zero', 'unchanged', 'too_large',
                                  'fast', 'long', 'zero_damping', 'wrong_packet'])
def test_invalid_or_unsupported_requests_never_produce_candidates(fault):
    args = basis()
    initial = equivalent_effort(args['reference_frames'], args['motor_positions'], [0.] * 6)[0]
    if fault == 'joint_bool': args['joint'] = True
    elif fault == 'joint_zero': args['joint'] = 0
    elif fault == 'target_bool': args['target_equivalent_nm'] = False
    elif fault == 'nan': args['target_equivalent_nm'] = float('nan')
    elif fault == 'increase': args['target_equivalent_nm'] = initial + .01
    elif fault == 'cross_zero': args['target_equivalent_nm'] = -.001
    elif fault == 'unchanged': args['target_equivalent_nm'] = initial
    elif fault == 'too_large': args['target_equivalent_nm'] = initial - .101
    elif fault == 'fast': args['duration_s'] = 3.
    elif fault == 'long': args['duration_s'] = 21.
    elif fault == 'zero_damping': args['kd'][0] = 0.
    else: args['reference_frames'][5]['data'][0] ^= 1
    with pytest.raises(ValueError):
        plan_hold_effort_reduction(**args)
