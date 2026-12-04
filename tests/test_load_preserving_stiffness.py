"""Pure native-code feasibility; these tests never construct a hardware backend."""
import copy

import pytest
from piper_x_driver import _core

from piper_control.backends.hold_gain_preflight import decode_hold_frames, equivalent_effort
from piper_control.backends.load_preserving_stiffness import plan_load_preserving_stiffness


def basis():
    kp=[30.,30.,15.,8.,3.,3.];kd=[4.,4.,10.,.53,.9,.7]
    actuator=[.1,.5,-.5,.2,.1,.1];gravity=[0.,-4.,-4.,-.3,-.1,0.]
    motor=[.1,.5,-.6,.2,.1,.1]
    offset=[g/k for g,k in zip(gravity,kp)]
    frames=_core.encode_mit_command([q+g for q,g in zip(actuator,offset)],
                                    [0.]*6,kp,kd,[0.]*6,offset)
    return dict(kp=kp,kd=kd,actuator=actuator,gravity=gravity,
                motor_positions=motor,reference_frames=frames,target_kp=kp[:2]+[16.5]+kp[3:])


def test_paired_reference_removes_preload_jump_and_preserves_every_other_packet():
    args=basis();before=copy.deepcopy(args)
    report=plan_load_preserving_stiffness(**args)
    assert args==before and not report['hardware_io'] and not report['execution_authorized']
    assert report['baseline_matches_all_six_packets'] and report['protocol_bounds_passed']
    rows=report['candidates'];assert len(rows)==201
    assert rows[0]['actuator']==args['actuator'] and rows[-1]['kp']==args['target_kp']
    assert rows[-1]['actuator'][2] != args['actuator'][2]
    for row in rows:
        assert row['kd']==args['kd']
        assert row['max_step_equivalent_nm']<=.01 and row['max_baseline_equivalent_nm']<=.1
        assert all(row['frames'][i]==rows[0]['frames'][i] for i in range(6) if i!=2)
        assert all(row['actuator'][i]==args['actuator'][i] for i in range(6) if i!=2)
    offset=[g/k for g,k in zip(args['gravity'],args['target_kp'])]
    naive=_core.encode_mit_command([q+g for q,g in zip(args['actuator'],offset)],
                                   [0.]*6,args['target_kp'],args['kd'],[0.]*6,offset)
    naive_force=equivalent_effort(naive,args['motor_positions'],[0.]*6)[2]
    assert abs(naive_force-report['baseline_equivalent_nm'])>.1
    assert abs(rows[-1]['anchor_equivalent_error_nm'])<.01


def test_no_reference_drift_when_requested_gains_stay_in_the_same_wire_cell():
    args=basis();args['target_kp'][2]=15.2
    result=plan_load_preserving_stiffness(**args)
    assert all(row['actuator']==args['actuator'] for row in result['candidates'])
    assert all(row['realized_kp']==result['candidates'][0]['realized_kp'] for row in result['candidates'])


def test_selected_wire_position_is_the_nearest_force_code():
    args=basis();result=plan_load_preserving_stiffness(**args);last=result['candidates'][-1]
    wire=decode_hold_frames(last['frames'])[2];motor=args['motor_positions'][2]
    def force(position):return wire['kp']*(position-motor)+wire['kd']*wire['velocity']+wire['torque']
    baseline=result['baseline_equivalent_nm'];actual=abs(force(wire['position'])-baseline)
    assert actual<=min(abs(force(wire['position']+delta*25/65535)-baseline) for delta in (-2,-1,1,2))


def test_missing_or_changed_packet_blocks_planning_even_on_an_unselected_axis():
    args=basis();args['reference_frames'][0]['data']=list(args['reference_frames'][0]['data'])
    args['reference_frames'][0]['data'][1]^=1
    with pytest.raises(ValueError,match='all six'):plan_load_preserving_stiffness(**args)


@pytest.mark.parametrize('fault',['two_axes','reduction','too_large','too_fast','nonfinite','zero_damping','clipped_gravity','large_shift'])
def test_unbounded_or_unsupported_candidates_are_rejected(fault):
    args=basis()
    if fault=='two_axes':args['target_kp'][0]+=.1
    elif fault=='reduction':args['target_kp'][2]=14.
    elif fault=='too_large':args['target_kp'][2]=17.
    elif fault=='too_fast':args['duration_s']=2.
    elif fault=='nonfinite':args['motor_positions'][2]=float('nan')
    elif fault=='zero_damping':args['kd'][2]=.0001
    elif fault=='clipped_gravity':args['gravity'][2]=-20.
    else:
        args['motor_positions'][2]=-1.2
    with pytest.raises(ValueError):plan_load_preserving_stiffness(**args)


def test_position_sensitivity_includes_the_new_stiffness_not_only_zero_motion():
    args=basis();report=plan_load_preserving_stiffness(**args);first,last=report['candidates'][0],report['candidates'][-1]
    q=args['motor_positions'][:];q[2]+=.002
    error=equivalent_effort(last['frames'],q,[0.]*6)[2]-equivalent_effort(first['frames'],q,[0.]*6)[2]
    assert abs(error)>abs(last['anchor_equivalent_error_nm'])
    assert last['max_baseline_equivalent_nm']>=abs(error)


def test_longer_duration_bounds_planning_work_and_slows_the_same_wire_steps():
    args=basis();short=plan_load_preserving_stiffness(**args,candidate_limit=201)
    long=plan_load_preserving_stiffness(**args,duration_s=20.,candidate_limit=201)
    assert len(long['candidates'])==201
    assert long['candidates']==short['candidates']
    assert long['duration_s']==20. and long['protocol_bounds_passed']
    interval=long['duration_s']/(len(long['candidates'])-1)
    assert interval>=.02
    for previous,current in zip(long['candidates'],long['candidates'][1:]):
        assert max(abs(a-b)/interval for a,b in zip(previous['kp'],current['kp']))<=.5


def test_unspecified_candidate_limit_preserves_legacy_long_intent_sequence():
    result=plan_load_preserving_stiffness(**basis(),duration_s=20.)
    assert len(result['candidates'])==1001 and result['protocol_bounds_passed']
