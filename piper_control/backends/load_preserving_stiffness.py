"""Offline paired stiffness/reference candidates at one frozen motor sample.

The native wire encoder must reproduce all six independently observed packets.
This is a protocol calculation, not a controller, force measurement, dynamics
simulation or permission to publish the returned pairs. Runtime ownership,
atomic publication, checkpoint reconciliation and recovery are separate work.
"""
from __future__ import annotations

from .hold_gain_preflight import _six, decode_hold_frames, equivalent_effort
from .retained_gain_observation import stiffness_candidates


def encode_supported_hold(kp, kd, actuator, gravity):
    """Native encoder restricted to the positive unsaturated impedance branch."""
    from piper_x_driver import _core
    kp, kd, actuator, gravity = map(_six, (kp, kd, actuator, gravity))
    if any(not 0 < k < 500 for k in kp) or any(not 0 < k < 100 for k in kd):
        raise ValueError('Positive unsaturated native gains required')
    offset = [g/k for g,k in zip(gravity,kp)]
    if any(abs(x)>=1 for x in offset) or any(abs(q+g)>=12.5 for q,g in zip(actuator,offset)):
        raise ValueError('Clipped native gravity or wire positions are unsupported')
    if any(d<2*s*10/4095 for d,s in zip(kd,_core.MIT_GAIN_SCALE)):
        raise ValueError('Positive quantized damping required for supported impedance')
    frames = _core.encode_mit_command([q+g for q,g in zip(actuator,offset)],
                                      [0.]*6,list(kp),list(kd),[0.]*6,offset)
    decoded = decode_hold_frames(frames)
    if (any(f['kp']<=0 or f['kd']<=0 for f in decoded)
            or any(abs(g/f['kp'])>=1 for g,f in zip(gravity,decoded))):
        raise ValueError('Quantized gains or gravity offsets leave the supported branch')
    return frames


def plan_load_preserving_stiffness(kp, kd, actuator, gravity, motor_positions,
                                   reference_frames, target_kp, duration_s=4., candidate_limit=None):
    """Plan a small one-axis increase without the fixed-reference preload jump.

    Inputs are unscaled native gains (adaptive scale must be independently
    verified zero). Damping, gravity and all other axes stay fixed. Candidate
    positions target the nearest realizable wire force at the supplied motor
    position. Every quantization discontinuity is retained and checked over
    +/-2 mrad and +/-0.02 rad/s; a failed bound is reported, never filtered out.
    """
    kp, kd, actuator, gravity, motor, target_kp = map(
        _six,(kp,kd,actuator,gravity,motor_positions,target_kp))
    changed=[i for i,(a,b) in enumerate(zip(kp,target_kp)) if a != b]
    if len(changed)!=1:
        raise ValueError('Load-preserving assessment requires exactly one stiffness increase')
    joint=changed[0]
    gains=stiffness_candidates(kp,kd,target_kp,duration_s)
    # Long observations need slower advancement, not a larger CPU/memory burst
    # beside the receive-only encoder thread. Keep uniformly spaced logical
    # requests and no more than 201 pairs; actual wire jumps remain assessed.
    if candidate_limit is not None and (type(candidate_limit) is not int or candidate_limit!=201):
        raise ValueError('The bounded planning candidate limit must be exactly 201')
    # None retains the original sequence for previously saved schema-7 intents.
    if candidate_limit==201 and len(gains)>201:
        gains=([gains[0]]+[dict(kp=[a+(b-a)*i/200 for a,b in zip(kp,target_kp)],kd=list(kd))
                           for i in range(1,200)]+[gains[-1]])
    decode_hold_frames(reference_frames)

    def encode(target,stiffness):
        return encode_supported_hold(stiffness, kd, target, gravity)

    def packets(frames):
        return [(f['can_id'],list(f['data'])) for f in frames]

    baseline=encode(actuator,kp)
    if packets(baseline)!=packets(reference_frames):
        raise ValueError('Native encoding must reproduce all six observed baseline packets')
    force=equivalent_effort(baseline,motor,[0.]*6)[joint]
    baseline_decoded=decode_hold_frames(baseline)[joint]
    previous_decoded=baseline_decoded
    previous_actuator=list(actuator)
    previous_realized=decode_hold_frames(baseline)[joint]['kp']
    lsb=25/65535
    rows=[]
    for index,pair in enumerate(gains):
        proposed=list(previous_actuator)
        initial=encode(proposed,pair['kp'])
        decoded=decode_hold_frames(initial)[joint]
        if index and decoded['kp'] != previous_realized:
            wire_position=motor[joint]+(force-decoded['kd']*decoded['velocity']-decoded['torque'])/decoded['kp']
            code=round((wire_position+12.5)/lsb)
            if not 0<=code<=65535:raise ValueError('Compensated position cannot fit the wire range')
            # Put the logical target inside the chosen floor-quantization cell,
            # avoiding a boundary whose float rounding could select another code.
            proposed[joint]=code*lsb-12.5+.5*lsb-gravity[joint]/decoded['kp']
        if abs(proposed[joint]-actuator[joint])>.05:
            raise ValueError('Compensated actuator reference exceeds 0.05 rad assessment bound')
        frames=encode(proposed,pair['kp'])
        current_decoded=decode_hold_frames(frames)[joint]
        if any(packets(frames)[i]!=packets(baseline)[i] for i in range(6) if i!=joint):
            raise ValueError('A nonselected native packet changed')
        steps,totals=[],[]
        def effort(frame,position,velocity):
            return (frame['kp']*(frame['position']-position)
                    +frame['kd']*(frame['velocity']-velocity)+frame['torque'])
        for delta in (-.002,0.,.002):
            position=motor[joint]+delta
            for velocity in (-.02,0.,.02):
                current=effort(current_decoded,position,velocity)
                steps.append(abs(current-effort(previous_decoded,position,velocity)))
                totals.append(abs(current-effort(baseline_decoded,position,velocity)))
        anchor_error=effort(current_decoded,motor[joint],0.)-force
        rows.append(dict(index=index,kp=list(pair['kp']),kd=list(kd),actuator=proposed,
                         actuator_delta_rad=proposed[joint]-actuator[joint],
                         realized_kp=current_decoded['kp'],
                         anchor_equivalent_error_nm=anchor_error,
                         max_step_equivalent_nm=max(steps),max_baseline_equivalent_nm=max(totals),
                         frames=[dict(can_id=f['can_id'],data=list(f['data'])) for f in frames]))
        previous_actuator=proposed
        previous_decoded=current_decoded
        previous_realized=decoded['kp']
    peak_step=max(row['max_step_equivalent_nm'] for row in rows)
    peak_total=max(row['max_baseline_equivalent_nm'] for row in rows)
    return dict(hardware_io=False,execution_authorized=False,physical_precision_verified=False,
                scope='frozen-feedback native protocol calculation only',joint=joint+1,
                baseline_matches_all_six_packets=True,original_actuator=list(actuator),
                original_kp=list(kp),target_kp=list(target_kp),duration_s=duration_s,
                baseline_equivalent_nm=force,peak_step_equivalent_nm=peak_step,
                peak_baseline_equivalent_nm=peak_total,
                protocol_bounds_passed=peak_step<=.01 and peak_total<=.1,
                limits=dict(step_nm=.01,total_nm=.1,position_sensitivity_rad=.002,
                            velocity_sensitivity_rad_s=.02,actuator_delta_rad=.05),
                candidates=rows)
