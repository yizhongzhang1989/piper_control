"""Offline, fixed-gain reference candidates for reducing one wire-equivalent effort.

This does not decide whether an axis can shed a load. In particular, a zero
wire-equivalent effort need not support gravity, a cable, or an attached tool.
No hardware backend, transport, recovery transaction, or authorization exists
in this module. Runtime ownership and physical stopping remain separate work.
"""
from __future__ import annotations

import itertools
import math

from .hold_gain_preflight import _six, decode_hold_frames
from .load_preserving_stiffness import encode_supported_hold


def plan_hold_effort_reduction(kp, kd, actuator, gravity, motor_positions,
                              reference_frames, *, joint, target_equivalent_nm,
                              duration_s=4.):
    """Retain every quantized candidate of a bounded reduction toward zero.

    The six observed packets must match the native encoder exactly. Only the
    selected position word may change; gains and all other packet bytes remain
    fixed. Each realized effort stays between the baseline and the requested
    endpoint. The endpoint may remain unreached because of wire quantization.
    A failed step bound or a sub-LSB request is reported, never called usable.
    """
    kp, kd, actuator, gravity, motor = map(
        _six, (kp, kd, actuator, gravity, motor_positions))
    if type(joint) is not int or not 1 <= joint <= 6:
        raise ValueError('One joint number in 1..6 is required')
    if (type(target_equivalent_nm) not in (int, float)
            or not math.isfinite(target_equivalent_nm)
            or type(duration_s) not in (int, float)
            or not math.isfinite(duration_s) or not 4 <= duration_s <= 20):
        raise ValueError('Finite endpoint and duration within 4..20 seconds required')
    axis = joint - 1
    observed = decode_hold_frames(reference_frames)
    frames = encode_supported_hold(kp, kd, actuator, gravity)

    def packets(value):
        return [(f['can_id'], list(f['data'])) for f in value]

    if packets(frames) != packets(reference_frames):
        raise ValueError('Native encoding must reproduce all six observed baseline packets')

    def effort(frame, position, velocity):
        return (frame['kp'] * (frame['position'] - position)
                + frame['kd'] * (frame['velocity'] - velocity) + frame['torque'])

    baseline = observed[axis]
    initial_force = effort(baseline, motor[axis], 0.)
    change = target_equivalent_nm - initial_force
    if (not 0 < abs(change) <= .1
            or abs(target_equivalent_nm) >= abs(initial_force)
            or target_equivalent_nm * initial_force < 0):
        raise ValueError('Reduce the baseline magnitude toward zero by at most 0.1 Nm')
    decreasing = change < 0
    lsb = 25 / 65535
    initial_code = (frames[axis]['data'][0] << 8) | frames[axis]['data'][1]
    previous_code = initial_code
    previous = baseline
    proposed = list(actuator)
    rows = []
    for index in range(201):
        requested = initial_force + change * index / 200
        if index:
            wire_position = (motor[axis]
                             + (requested - baseline['kd'] * baseline['velocity']
                                - baseline['torque']) / baseline['kp'])
            # Round toward the baseline to avoid crossing the requested effort.
            real_code = (wire_position + 12.5) / lsb
            code = math.ceil(real_code) if decreasing else math.floor(real_code)
            code = min(code, previous_code) if decreasing else max(code, previous_code)
            if not 0 <= code <= 65535:
                raise ValueError('Reduced effort cannot fit the native position range')
            if code != previous_code:
                proposed[axis] = (code * lsb - 12.5 + .5 * lsb
                                  - gravity[axis] / baseline['kp'])
            if abs(proposed[axis] - actuator[axis]) > .05:
                raise ValueError('Reduced reference exceeds the 0.05 rad assessment bound')
            frames = encode_supported_hold(kp, kd, proposed, gravity)
            actual_code = (frames[axis]['data'][0] << 8) | frames[axis]['data'][1]
            if actual_code != code:
                raise ValueError('Native position word differs from the reviewed code')
            previous_code = code
        decoded = decode_hold_frames(frames)[axis]
        for other in range(6):
            if other != axis and packets(frames)[other] != packets(reference_frames)[other]:
                raise ValueError('A nonselected native packet changed')
        if list(frames[axis]['data'][2:]) != list(reference_frames[axis]['data'][2:]):
            raise ValueError('Selected velocity, gains or torque bytes changed')
        realized = effort(decoded, motor[axis], 0.)
        lower, upper = sorted((initial_force, requested))
        if not lower - 1e-12 <= realized <= upper + 1e-12:
            raise ValueError('Quantized effort crossed its requested reduction interval')
        steps, totals = [], []
        for delta, velocity in itertools.product((-.002, 0., .002), (-.02, 0., .02)):
            position = motor[axis] + delta
            current = effort(decoded, position, velocity)
            steps.append(abs(current - effort(previous, position, velocity)))
            totals.append(abs(current - effort(baseline, position, velocity)))
        rows.append(dict(index=index, time_s=duration_s * index / 200,
                         kp=list(kp), kd=list(kd), actuator=list(proposed),
                         requested_equivalent_nm=requested, equivalent_nm=realized,
                         actuator_delta_rad=proposed[axis] - actuator[axis],
                         max_step_equivalent_nm=max(steps),
                         max_baseline_equivalent_nm=max(totals),
                         frames=[dict(can_id=f['can_id'], data=list(f['data'])) for f in frames]))
        previous = decoded
    peak_step = max(row['max_step_equivalent_nm'] for row in rows)
    peak_total = max(row['max_baseline_equivalent_nm'] for row in rows)
    effective = packets(rows[-1]['frames']) != packets(reference_frames)
    passed = peak_step <= .01 and peak_total <= .1
    return dict(scope='frozen-feedback native protocol calculation only; not physical load release',
                hardware_io=False, execution_authorized=False, physical_stopping_verified=False,
                joint=joint, duration_s=duration_s, baseline_matches_all_six_packets=True,
                baseline_equivalent_nm=initial_force, target_equivalent_nm=target_equivalent_nm,
                realized_endpoint_nm=rows[-1]['equivalent_nm'],
                endpoint_residual_nm=rows[-1]['equivalent_nm'] - target_equivalent_nm,
                original_actuator=list(actuator), peak_step_equivalent_nm=peak_step,
                peak_baseline_equivalent_nm=peak_total, effective_wire_change=effective,
                protocol_bounds_passed=passed, candidate_usable=passed and effective,
                limits=dict(step_nm=.01, total_nm=.1, position_sensitivity_rad=.002,
                            velocity_sensitivity_rad_s=.02, actuator_delta_rad=.05),
                candidates=rows)
