"""Protocol feasibility only: no ROS client or hardware backend."""
import copy

import pytest

from piper_control.backends.hold_gain_preflight import decode_hold_frames, equivalent_effort
from piper_control.backends.load_preserving_damping import plan_load_preserving_damping
from piper_control.backends.load_preserving_stiffness import encode_supported_hold


def basis():
    kp = [30., 30., 15., 25., 3., 3.]
    kd = [4., 4., 10., .3, .9, .7]
    actuator = [.1, .5, -.5, .2, .1, .1]
    gravity = [0., -4., -4., -.3, -.1, 0.]
    return dict(kp=kp, kd=kd, actuator=actuator, gravity=gravity,
                motor_positions=[.1, .5, -.6, .203, .1, .1],
                reference_frames=encode_supported_hold(kp, kd, actuator, gravity),
                target_kd=kd[:3]+[.9]+kd[4:])


def test_quantized_zero_velocity_load_shift_is_reduced_without_changing_other_packets():
    args = basis(); original = copy.deepcopy(args)
    result = plan_load_preserving_damping(**args)
    assert args == original and result['protocol_bounds_passed']
    assert not result['hardware_io'] and not result['execution_authorized']
    first, last = result['candidates'][0], result['candidates'][-1]
    assert len(result['candidates']) == 201 and first['actuator'] == args['actuator']
    assert last['kd'] == args['target_kd'] and last['actuator'][3] != args['actuator'][3]
    uncompensated = encode_supported_hold(args['kp'], args['target_kd'], args['actuator'], args['gravity'])
    baseline = result['baseline_equivalent_nm']
    assert decode_hold_frames(first['frames'])[3]['velocity'] != 0
    plain_error = equivalent_effort(uncompensated, args['motor_positions'], [0.]*6)[3]-baseline
    assert abs(last['anchor_equivalent_error_nm']) < abs(plain_error)
    for row in result['candidates']:
        assert row['kp'] == args['kp']
        assert all(row['frames'][i] == first['frames'][i] for i in [0, 1, 2, 4, 5])
        assert all(row['actuator'][i] == args['actuator'][i] for i in [0, 1, 2, 4, 5])


def test_each_changed_wire_cell_selects_a_nearest_force_code():
    args = basis(); result = plan_load_preserving_damping(**args)
    anchor = result['baseline_equivalent_nm']
    for row in result['candidates'][1:]:
        wire = decode_hold_frames(row['frames'])[3]
        def force(position):
            return wire['kp']*(position-args['motor_positions'][3])+wire['kd']*wire['velocity']+wire['torque']
        error = abs(force(wire['position'])-anchor)
        assert error <= min(abs(force(wire['position']+n*25/65535)-anchor)
                            for n in [-2, -1, 1, 2])+1e-12
        assert error <= wire['kp']*25/65535/2+1e-12


def test_unchanged_wire_gain_does_not_rewrite_the_actuator_reference():
    args = basis(); args['target_kd'][3] = .304
    rows = plan_load_preserving_damping(**args)['candidates']
    assert len({row['realized_kd'] for row in rows}) == 1
    assert all(row['actuator'] == args['actuator'] for row in rows)


def test_failed_quantization_step_remains_in_the_complete_candidate_set():
    args = basis(); args['kp'][3] = 50.; args['target_kd'][3] = 1.3
    args['reference_frames'] = encode_supported_hold(args['kp'], args['kd'], args['actuator'], args['gravity'])
    result = plan_load_preserving_damping(**args, duration_s=5.)
    assert not result['protocol_bounds_passed'] and result['peak_step_equivalent_nm'] > .01
    assert len(result['candidates']) == 251
    assert result['candidates'][-1]['kd'] == args['target_kd']


def test_velocity_sensitivity_is_checked_beyond_the_zero_speed_anchor():
    args = basis(); result = plan_load_preserving_damping(**args)
    first, last = result['candidates'][0], result['candidates'][-1]
    velocity = [0., 0., 0., .02, 0., 0.]
    change = (equivalent_effort(last['frames'], args['motor_positions'], velocity)[3]
              - equivalent_effort(first['frames'], args['motor_positions'], velocity)[3])
    assert abs(change) > abs(last['anchor_equivalent_error_nm'])
    assert last['max_baseline_equivalent_nm'] >= abs(change)


def test_longer_duration_can_bound_work_without_removing_wire_discontinuities():
    args = basis(); short = plan_load_preserving_damping(**args, candidate_limit=201)
    long = plan_load_preserving_damping(**args, duration_s=20., candidate_limit=201)
    legacy = plan_load_preserving_damping(**args, duration_s=20.)
    assert long['candidates'] == short['candidates'] and len(legacy['candidates']) == 1001
    assert long['duration_s'] == 20.


def test_changed_unselected_baseline_packet_rejects_the_whole_plan():
    args = basis(); frame = args['reference_frames'][0]
    frame['data'] = list(frame['data']); frame['data'][1] ^= 1
    with pytest.raises(ValueError, match='all six'):
        plan_load_preserving_damping(**args)


@pytest.mark.parametrize('fault', ['unchanged', 'two_axes', 'reduction', 'too_large',
                                  'too_fast', 'nonfinite', 'zero_damping', 'clipped_gravity'])
def test_unsupported_or_unbounded_candidates_are_rejected(fault):
    args = basis()
    if fault == 'unchanged': args['target_kd'] = list(args['kd'])
    elif fault == 'two_axes': args['target_kd'][0] += .1
    elif fault == 'reduction': args['target_kd'][3] = .2
    elif fault == 'too_large': args['target_kd'][3] = 1.31
    elif fault == 'too_fast': args['duration_s'] = 2.
    elif fault == 'nonfinite': args['motor_positions'][3] = float('nan')
    elif fault == 'zero_damping': args['kd'][3] = .0001
    else: args['gravity'][3] = -100.
    with pytest.raises(ValueError): plan_load_preserving_damping(**args)


@pytest.mark.parametrize('limit', [True, 200, 201.0])
def test_unrecognized_candidate_limit_is_rejected(limit):
    with pytest.raises(ValueError, match='exactly 201'):
        plan_load_preserving_damping(**basis(), candidate_limit=limit)
