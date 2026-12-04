"""Offline correction of MIT command intercept quantization.

This module has no hardware, ROS or controller dependencies beyond the pure
native encoder. It does not enable compensation in the running controller.
The protocol PD law, not a measured motor torque, defines the error here.
"""
from __future__ import annotations

import copy
import math

from .hold_gain_preflight import _six, decode_hold_frames


def assess_quantization_correction(command, fractions, *, max_change_nm=.1):
    """Propose finite torque-code corrections without changing position or gains.

    `command` is the native computed output, including its gravity offset;
    it is NOT the outer controller's logical gain/position request. Fractions
    interpolate from the original encoded intercept toward the intended one.
    The realized Kp/Kd stay fixed. For an unsaturated axis, full correction
    leaves at most half a torque quantum of intercept error at ANY measured
    position/velocity. No motor feedback is replaced, integrated or filtered.

    Reject unrepresentable source commands instead of treating clipping as
    quantization. Return a failing bound explicitly; the returned frames are
    diagnostic artifacts and never authorization to send commands.
    """
    from piper_x_driver import _core

    keys = ('position', 'velocity', 'kp', 'kd', 'torque', 'gravity_offset')
    values = {key: _six(command[key]) for key in keys}
    fractions = _six(fractions)
    if any(not 0 <= f <= 1 for f in fractions):
        raise ValueError('Correction fractions must be within 0..1')
    if (type(max_change_nm) not in (int, float) or not math.isfinite(max_change_nm)
            or not 0 < max_change_nm <= 1):
        raise ValueError('Offline equivalent-effort bound must be within (0, 1] Nm')
    scale = tuple(_core.MIT_GAIN_SCALE)
    torque_scale = tuple(_core.JOINT_TORQUE_C)
    for i in range(6):
        p, v, kp, kd, tau, offset = (values[key][i] for key in keys)
        if (abs(p) > 12.5 or abs(p-offset) > 12.5 or abs(v) > 45
                or not 0 <= kp <= 500 or not 0 <= kd <= 5*scale[i]
                or abs(tau) > 16*torque_scale[i] or abs(offset) > 1):
            raise ValueError('Clipped or out-of-range source command is not a quantization case')
    original = _core.encode_mit_command(*(values[key] for key in keys))
    original = [dict(can_id=f['can_id'], data=list(f['data'])) for f in original]
    decoded = decode_hold_frames(original)
    frames = copy.deepcopy(original)
    rows = []
    for i, (f, fraction) in enumerate(zip(decoded, fractions)):
        kp, kd, offset = values['kp'][i], values['kd'][i], values['gravity_offset'][i]
        active = f['kp'] > 0 and kd >= 10*scale[i]/4095 and f['kd'] > 0
        if fraction and not active:
            raise ValueError('Correction requires positive active quantized impedance')
        base_position = values['position'][i] - offset
        # Native encoder preserves offset*unquantized_kp as gravity effort.
        intended = (f['kp']*base_position + offset*kp
                    + f['kd']*values['velocity'][i] + values['torque'][i])
        actual = f['kp']*f['position'] + f['kd']*f['velocity'] + f['torque']
        quantum = 32*torque_scale[i]/4095
        original_code = ((original[i]['data'][6] & 15) << 8) | original[i]['data'][7]
        needed_codes = fraction*(intended-actual)/quantum
        # Preserve the exact original code at fraction zero, including ties.
        code = original_code if fraction == 0 else round(original_code+needed_codes)
        if not 0 <= code <= 4095:
            raise ValueError('Correction would saturate the torque field')
        frames[i]['data'][6] = (frames[i]['data'][6] & 0xf0) | (code >> 8)
        frames[i]['data'][7] = code & 255
        change = (code-original_code)*quantum
        residual = actual+change-intended
        rows.append(dict(joint=i+1,active_impedance=active,fraction=fraction,
                         original_torque_code=original_code,corrected_torque_code=code,
                         torque_quantum_nm=quantum,original_error_nm=actual-intended,
                         corrected_error_nm=residual,equivalent_change_nm=change,
                         interpolation_error_nm=change-fraction*(intended-actual),
                         within_bound=abs(change) <= max_change_nm))
    return dict(hardware_io=False,physical_precision_accepted=False,
                scope='Wire PD intercept correction only; no plant dynamics or torque measurement',
                unchanged_pd_slopes=True,original_frames=original,frames=frames,rows=rows,
                bound_nm=max_change_nm,bounds_passed=all(row['within_bound'] for row in rows))
