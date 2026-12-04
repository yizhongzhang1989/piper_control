"""Offline gain-transition assessment using the production native controller.

No backend, ROS node or actuator is constructed. Wire-equivalent PD effort is
a protocol calculation at supplied motor coordinates, not measured torque or
a robot dynamics simulation. Passing this check does not authorize execution.
"""
from __future__ import annotations

import copy
import math


def _six(values):
    result = tuple(values)
    if len(result) != 6 or any(type(v) not in (int, float) or not math.isfinite(v) for v in result):
        raise ValueError('Six finite numeric values required')
    return result


def decode_hold_frames(frames):
    """Decode the six ordered MIT packets, including signed damping and bias."""
    from piper_x_driver import _core
    if len(frames) != 6:
        raise ValueError('Exactly six MIT frames required')
    result = []
    for i, frame in enumerate(frames):
        if type(frame['can_id']) is not int or frame['can_id'] != 0x15a + i:
            raise ValueError('MIT frames must be in joint order without flags or duplicates')
        d = frame['data']
        if len(d) != 8 or any(type(v) is not int or not 0 <= v <= 255 for v in d):
            raise ValueError('Each MIT packet must contain eight bytes')
        scale = _core.MIT_GAIN_SCALE[i]
        result.append(dict(
            position=((d[0] << 8) | d[1])*25/65535-12.5,
            velocity=((d[2] << 4) | (d[3] >> 4))*90/4095-45,
            kp=(((d[3] & 15) << 8) | d[4])*500/4095*scale,
            kd=(((d[5] << 4) | (d[6] >> 4))*10/4095-5)*scale,
            torque=((((d[6] & 15) << 8) | d[7])*32/4095-16)*_core.JOINT_TORQUE_C[i]))
    return result


def equivalent_effort(frames, motor_positions, motor_velocities):
    q, v = _six(motor_positions), _six(motor_velocities)
    return [f['kp']*(f['position']-p) + f['kd']*(f['velocity']-s) + f['torque']
            for f, p, s in zip(decode_hold_frames(frames), q, v)]


def assess_transition(config_path, arm_id, settings, feedback, command, reference_frames,
                      motor_positions, *, target_kp, target_kd, duration_s=4., dt=.005,
                      max_step_effort_nm=.01, max_total_effort_nm=.1):
    """Replay a fixed-feedback out/return ramp; retain all quantization jumps.

    The baseline must exactly reproduce a separately captured native CAN hold.
    Effort deltas are also evaluated at +/- .02 rad/s to expose damping changes
    hidden by zero velocity. These are sensitivity cases, not predicted motion.
    Targets, gravity, friction and all measurement coordinates remain fixed.
    """
    from piper_x_driver import _core
    if (not math.isfinite(duration_s) or not 1 <= duration_s <= 30
            or not math.isfinite(dt) or not .001 <= dt <= .02
            or not math.isfinite(max_step_effort_nm) or not 0 < max_step_effort_nm <= .1
            or not math.isfinite(max_total_effort_nm) or not 0 < max_total_effort_nm <= 1):
        raise ValueError('Invalid offline transition duration/timestep/effort bounds')
    initial_kp, initial_kd, target_kp, target_kd = map(
        _six, (command['kp'], command['kd'], target_kp, target_kd))
    motor_positions = _six(motor_positions)
    if any(command['velocity']) or any(command['torque']) or any(feedback['velocities']):
        raise ValueError('Static hold baseline requires zero commanded and measured velocity/torque')
    if any(not 0 < v <= 500 for v in initial_kp + target_kp):
        raise ValueError('Holding stiffness must be positive and within native bounds')
    if any(not 0 < v <= 100 for v in initial_kd + target_kd):
        raise ValueError('Holding damping must be positive and within native bounds')
    decode_hold_frames(reference_frames)
    base = _core.MitShadow(str(config_path), arm_id, settings)
    changed = _core.MitShadow(str(config_path), arm_id, settings)
    warmup = max(3., float(settings.get('offset_ramp_s', 2.))+1.)
    for _ in range(math.ceil(warmup/dt)):
        original = base.step(feedback, command, dt)
        changed.step(feedback, command, dt)
    def bytes_only(frames):
        return [(f['can_id'], tuple(f['data'])) for f in frames]
    if bytes_only(original['frames']) != bytes_only(reference_frames):
        raise ValueError('Native shadow baseline does not match all six observed CAN packets')
    velocities = ([0.]*6, [.02]*6, [-.02]*6)
    previous = [equivalent_effort(original['frames'], motor_positions, v) for v in velocities]
    rows = []
    steps = math.ceil(duration_s/dt)
    for index in range(1, 2*steps+1):
        alpha = index/steps if index <= steps else (2*steps-index)/steps
        candidate = copy.deepcopy(command)
        candidate['kp'] = [a+(b-a)*alpha for a, b in zip(initial_kp, target_kp)]
        candidate['kd'] = [a+(b-a)*alpha for a, b in zip(initial_kd, target_kd)]
        reference = base.step(feedback, command, dt)
        value = changed.step(feedback, candidate, dt)
        if bytes_only(reference['frames']) != bytes_only(reference_frames):
            raise ValueError('Frozen hold baseline unexpectedly changed during replay')
        efforts = [equivalent_effort(value['frames'], motor_positions, v) for v in velocities]
        baseline = [equivalent_effort(reference['frames'], motor_positions, v) for v in velocities]
        step = [[a-b for a,b in zip(x,y)] for x,y in zip(efforts,previous)]
        total = [[a-b for a,b in zip(x,y)] for x,y in zip(efforts,baseline)]
        rows.append(dict(index=index, time_s=index*dt, fraction=alpha,
                         logical_kp=candidate['kp'], logical_kd=candidate['kd'],
                         computed=value['computed_output'],
                         frames=[dict(can_id=f['can_id'], data=list(f['data'])) for f in value['frames']],
                         equivalent_efforts_nm=efforts, step_effort_nm=step, total_effort_nm=total))
        previous = efforts
    peak_step = max(abs(v) for row in rows for case in row['step_effort_nm'] for v in case)
    peak_total = max(abs(v) for row in rows for case in row['total_effort_nm'] for v in case)
    returned = bytes_only(rows[-1]['frames']) == bytes_only(reference_frames)
    return dict(hardware_io=False, physical_precision_accepted=False,
                protocol_bounds_passed=peak_step <= max_step_effort_nm and peak_total <= max_total_effort_nm and returned,
                baseline_matches=True, returned_to_original_packets=returned,
                peak_step_effort_nm=peak_step, peak_total_effort_nm=peak_total,
                limits=dict(step_nm=max_step_effort_nm, total_nm=max_total_effort_nm),
                velocity_sensitivity_cases_rad_s=velocities, dt=dt, warmup_s=warmup, rows=rows)
