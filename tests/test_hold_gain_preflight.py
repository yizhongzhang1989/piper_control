"""Production native calculations only; no ROS, sockets or physical commands."""
import copy
from pathlib import Path

import pytest
from piper_x_driver import _core
from piper_x_driver.protocol import MIT_GAIN_SCALE

from piper_control.backends.hold_gain_preflight import (
    assess_transition, decode_hold_frames, equivalent_effort,
)


CONFIG = Path(__file__).parents[1] / 'vendor/Piper_workspace/config/examples/arms'


def basis():
    q = [.1, .5, -.5, .2, .2, .2]
    feedback = dict(positions=q+[.02], velocities=[0.]*6, efforts=[0.]*6,
                    enabled=[True]*7, ages=[.005]*11,
                    status=dict(ctrl_mode=1, arm_status=0, mode_feedback=6,
                                teach_status=2, motion_status=0, trajectory_num=0, err_code=0))
    command = dict(position=q, velocity=[0.]*6, kp=[30.]*6, kd=[2.]*6, torque=[0.]*6)
    settings = dict(gravity_scale=0., friction_scale=0., s_a=2., offset_ramp_s=2.)
    shadow = _core.MitShadow(str(CONFIG), 'arm_1', settings)
    for _ in range(600):
        frames = shadow.step(feedback, command, .005)['frames']
    return feedback, command, settings, frames, q


def test_wire_decode_preserves_signed_damping_and_firmware_zero_bias():
    packets = [{'can_id':0x15a+i, 'data':[0]*8} for i in range(6)]
    values = decode_hold_frames(packets)
    assert tuple(_core.MIT_GAIN_SCALE) == MIT_GAIN_SCALE
    assert values[0] == dict(position=-12.5, velocity=-45., kp=0., kd=-123.75, torque=-16.)
    assert equivalent_effort(packets, [0.]*6, [0.]*6)[0] == pytest.approx(5552.75)
    packets = _core.encode_mit_command([0.]*6,[0.]*6,[30.]*6,[2.]*6,[0.]*6)
    zero = decode_hold_frames(packets)
    assert zero[0]['velocity'] == pytest.approx(-45/4095)
    assert zero[0]['torque'] == pytest.approx(-16/4095)


@pytest.mark.parametrize('bad', ['id','duplicate','short','byte','flagged'])
def test_malformed_wire_evidence_is_rejected(bad):
    packets = [{'can_id':0x15a+i, 'data':[0]*8} for i in range(6)]
    if bad == 'id':packets.reverse()
    if bad == 'duplicate':packets[-1] = packets[0]
    if bad == 'short':packets[0]['data'].pop()
    if bad == 'byte':packets[0]['data'][0] = 256
    if bad == 'flagged':packets[0]['can_id'] |= 0x80000000
    with pytest.raises(ValueError):decode_hold_frames(packets)


def test_native_round_trip_is_exact_and_inputs_are_not_rewritten():
    f,c,s,frames,q = basis()
    originals = copy.deepcopy((f,c,s,frames,q))
    report = assess_transition(CONFIG,'arm_1',s,f,c,frames,q,
                                target_kp=c['kp'],target_kd=[2.]*4+[2.1,2.1],duration_s=1)
    assert report['protocol_bounds_passed'] and report['returned_to_original_packets']
    assert not report['hardware_io'] and not report['physical_precision_accepted']
    assert (f,c,s,frames,q) == originals
    assert len(report['rows']) == 400
    assert report['rows'][199]['logical_kd'][-1] == pytest.approx(2.1)
    assert report['peak_step_effort_nm'] > 0
    assert report['peak_total_effort_nm'] > report['peak_step_effort_nm']
    # A small logical ramp cannot erase a discrete CAN damping quantum.
    strict = assess_transition(CONFIG,'arm_1',s,f,c,frames,q,
                               target_kp=c['kp'],target_kd=[2.]*4+[2.1,2.1],duration_s=1,
                               max_step_effort_nm=report['peak_step_effort_nm']/2)
    assert not strict['protocol_bounds_passed']


def test_any_axis_baseline_mismatch_blocks_the_counterfactual():
    f,c,s,frames,q = basis()
    frames[0]['data'] = list(frames[0]['data'])
    frames[0]['data'][0] ^= 1
    with pytest.raises(ValueError,match='all six observed CAN'):
        assess_transition(CONFIG,'arm_1',s,f,c,frames,q,target_kp=c['kp'],target_kd=c['kd'])


@pytest.mark.parametrize('bad', ['feedback','target','torque','kp','kd','duration'])
def test_nonstationary_or_unbounded_proposal_is_rejected(bad):
    f,c,s,frames,q = basis()
    kw = dict(target_kp=list(c['kp']),target_kd=list(c['kd']),duration_s=1)
    if bad=='feedback':f['velocities'][0]=.01
    if bad=='target':c['velocity'][0]=.01
    if bad=='torque':c['torque'][0]=.01
    if bad=='kp':kw['target_kp'][0]=501.
    if bad=='kd':kw['target_kd'][0]=float('nan')
    if bad=='duration':kw['duration_s']=float('inf')
    with pytest.raises(ValueError):assess_transition(CONFIG,'arm_1',s,f,c,frames,q,**kw)
