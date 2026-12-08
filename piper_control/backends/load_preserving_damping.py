"""Offline damping/reference pairs with explicit native quantization bounds.

No backend or transport is constructed. These candidates are not accepted by
the stiffness-only runtime transaction and must never be published through it.
"""
from __future__ import annotations

from .hold_gain_preflight import _six, decode_hold_frames, equivalent_effort
from .load_preserving_stiffness import encode_supported_hold
from .retained_gain_observation import damping_candidates


def plan_load_preserving_damping(kp, kd, actuator, gravity, motor_positions,
                                 reference_frames, target_kd, duration_s=4.,
                                 candidate_limit=None):
    """Assess one bounded damping increase at a frozen motor position.

    Stiffness, gravity and the other five packets stay fixed. The public
    stationary-damping limits apply, including the rate and total increment.
    Compensation selects the nearest realizable position code to the original
    equivalent effort; it cannot remove the native position quantization error.
    All discontinuities are retained, including those that fail the bounds.
    """
    kp, kd, actuator, gravity, motor, target_kd = map(
        _six, (kp, kd, actuator, gravity, motor_positions, target_kd))
    changed = [i for i, (old, new) in enumerate(zip(kd, target_kd)) if old != new]
    if len(changed) != 1 or target_kd[changed[0]] <= kd[changed[0]]:
        raise ValueError('Load-preserving assessment requires exactly one damping increase')
    joint = changed[0]
    gains = damping_candidates(kp, kd, target_kd, duration_s)
    if candidate_limit is not None and (type(candidate_limit) is not int or candidate_limit != 201):
        raise ValueError('The bounded planning candidate limit must be exactly 201')
    if candidate_limit == 201 and len(gains) > 201:
        gains = ([gains[0]] + [dict(kp=list(kp),
                 kd=[old+(new-old)*i/200 for old, new in zip(kd, target_kd)])
                 for i in range(1, 200)] + [gains[-1]])

    def packets(frames):
        return [(frame['can_id'], list(frame['data'])) for frame in frames]

    decode_hold_frames(reference_frames)
    baseline = encode_supported_hold(kp, kd, actuator, gravity)
    if packets(baseline) != packets(reference_frames):
        raise ValueError('Native encoding must reproduce all six observed baseline packets')
    baseline_decoded = decode_hold_frames(baseline)[joint]
    anchor = equivalent_effort(baseline, motor, [0.]*6)[joint]
    previous_decoded = baseline_decoded
    previous_actuator = list(actuator)
    position_lsb = 25/65535
    rows = []

    def effort(frame, position, velocity):
        return (frame['kp']*(frame['position']-position)
                + frame['kd']*(frame['velocity']-velocity) + frame['torque'])

    for index, pair in enumerate(gains):
        proposed = list(previous_actuator)
        initial = encode_supported_hold(kp, pair['kd'], proposed, gravity)
        decoded = decode_hold_frames(initial)[joint]
        if index and decoded['kd'] != previous_decoded['kd']:
            ideal = motor[joint] + (anchor - decoded['kd']*decoded['velocity']
                                    - decoded['torque'])/decoded['kp']
            code = round((ideal+12.5)/position_lsb)
            if not 0 <= code <= 65535:
                raise ValueError('Compensated position cannot fit the wire range')
            current_code = round((decoded['position']+12.5)/position_lsb)
            if code != current_code:
                proposed[joint] = ((code+.5)*position_lsb - 12.5
                                   - gravity[joint]/decoded['kp'])
        if abs(proposed[joint]-actuator[joint]) > .05:
            raise ValueError('Compensated actuator reference exceeds 0.05 rad assessment bound')
        frames = encode_supported_hold(kp, pair['kd'], proposed, gravity)
        current = decode_hold_frames(frames)[joint]
        if any(packets(frames)[i] != packets(baseline)[i] for i in range(6) if i != joint):
            raise ValueError('A nonselected native packet changed')
        steps, totals = [], []
        for offset in (-.002, 0., .002):
            position = motor[joint]+offset
            for velocity in (-.02, 0., .02):
                value = effort(current, position, velocity)
                steps.append(abs(value-effort(previous_decoded, position, velocity)))
                totals.append(abs(value-effort(baseline_decoded, position, velocity)))
        rows.append(dict(index=index, kp=list(kp), kd=list(pair['kd']), actuator=proposed,
                         actuator_delta_rad=proposed[joint]-actuator[joint],
                         realized_kd=current['kd'],
                         anchor_equivalent_error_nm=effort(current, motor[joint], 0.)-anchor,
                         max_step_equivalent_nm=max(steps), max_baseline_equivalent_nm=max(totals),
                         frames=[dict(can_id=f['can_id'], data=list(f['data'])) for f in frames]))
        previous_decoded, previous_actuator = current, proposed
    peak_step = max(row['max_step_equivalent_nm'] for row in rows)
    peak_total = max(row['max_baseline_equivalent_nm'] for row in rows)
    return dict(hardware_io=False, execution_authorized=False, physical_precision_verified=False,
                scope='frozen-feedback native protocol calculation only; no runtime transaction',
                joint=joint+1, baseline_matches_all_six_packets=True,
                original_actuator=list(actuator), original_kp=list(kp), original_kd=list(kd),
                target_kd=list(target_kd), duration_s=duration_s, baseline_equivalent_nm=anchor,
                peak_step_equivalent_nm=peak_step, peak_baseline_equivalent_nm=peak_total,
                protocol_bounds_passed=peak_step <= .01 and peak_total <= .1,
                limits=dict(step_nm=.01, total_nm=.1, position_sensitivity_rad=.002,
                            velocity_sensitivity_rad_s=.02, actuator_delta_rad=.05),
                candidates=rows)
