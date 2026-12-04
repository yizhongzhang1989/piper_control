"""Read-only evidence matching; native calculations, no ROS or physical backend."""
import copy
from pathlib import Path

import pytest
from piper_x_driver import _core

from piper_control.backends.retained_gain_observation import (
    damping_candidates,identify_retained_gains,confirm_static_window,
)


KP=[51.,120.,120.,24.,3.,2.5]
KD=[4.,8.,10.,.53,.3,.01]
TARGET=KD[:4]+[.6,.2]
Q=[.1,.5,-.5,.2,.2,.2]
CONFIG=Path(__file__).parents[1]/'vendor/Piper_workspace/config/examples/arms'


def native_basis(amount=2.,error=.004):
    native=_core.MitShadow(str(CONFIG),'arm_1',dict(gravity_scale=.89,friction_scale=0.,
                                                 s_a=amount,offset_ramp_s=0.))
    feedback=dict(positions=Q+[.02],velocities=[0.]*6,efforts=[0.]*6,
                  enabled=[True]*7,ages=[.001]*11,
                  status=dict(ctrl_mode=1,arm_status=0,mode_feedback=6,teach_status=2,
                              motion_status=0,trajectory_num=0,err_code=0))
    command=dict(position=[q+error for q in Q],velocity=[0.]*6,torque=[0.]*6,kp=KP,kd=KD)
    def observe(candidate):
        value=native.step(feedback,dict(command,**candidate),.005)
        driver=dict(mode='mit',mit_ready=True,position_hold_on_timeout=True,
                    mit_target=command['position'],mit_target_velocity=[0.]*6,
                    mit_target_torque=[0.]*6,applied_kp=list(value['computed_output']['kp']),
                    applied_kd=list(value['computed_output']['kd']),s_a_applied=amount,
                    configuration=dict(adaptive_stiffness_b=.08,adaptive_stiffness_power=3.),
                    can_tx_frames=100,can_tx_confirmation=dict(supported=True,failed=False))
        return driver,value
    return observe


@pytest.mark.parametrize('amount,error',[(0.,.004),(2.,.004),(2.,-.05),(3.,.03)])
def test_every_predeclared_ramp_command_is_recovered_exactly_from_native_output(amount,error):
    candidates=damping_candidates(KP,KD,TARGET)
    observe=native_basis(amount,error)
    assert len(candidates)==201 and candidates[0]['kd']==KD and candidates[-1]['kd']==TARGET
    for index,candidate in enumerate(candidates):
        driver,_=observe(candidate)
        before=copy.deepcopy(driver)
        result=identify_retained_gains(driver,Q,candidates)
        assert result['index']==index and result['kp']==KP and result['kd']==candidate['kd']
        assert driver==before


@pytest.mark.parametrize('fault',['saturated_kp','saturated_kd','automatic','wrong_output_coordinates',
                                  'cartesian','motion','torque','wrong_settings','ambiguous','undeclared',
                                  'native_disagreement','partial_native','native_fault','invalid_adaptive'])
def test_ambiguous_or_unqualified_gain_evidence_is_rejected(fault):
    candidates=damping_candidates(KP,KD,TARGET);driver,_=native_basis()(candidates[100]);q=list(Q)
    if fault=='saturated_kp':driver['applied_kp'][0]=500.
    elif fault=='saturated_kd':driver['applied_kd'][0]=100.
    elif fault=='automatic':candidates[100]['kd'][0]=-1.
    elif fault=='wrong_output_coordinates':q[0]+=.001
    elif fault=='cartesian':driver['cartesian_mit_active']=True
    elif fault=='motion':driver['mit_target_velocity'][0]=.001
    elif fault=='torque':driver['mit_target_torque'][0]=.001
    elif fault=='wrong_settings':driver['configuration']['adaptive_stiffness_b']=.1
    elif fault=='ambiguous':candidates.append(copy.deepcopy(candidates[100]))
    elif fault=='undeclared':candidates.pop(100)
    elif fault=='native_disagreement':driver.update(mit_target_kp=KP,mit_target_kd=KD)
    elif fault=='partial_native':driver['mit_target_kp']=KP
    elif fault=='native_fault':driver['last_error']='native failure'
    elif fault=='invalid_adaptive':driver['s_a_applied']=float('nan')
    with pytest.raises((ValueError,KeyError)):identify_retained_gains(driver,q,candidates)


def window():
    candidates=damping_candidates(KP,KD,TARGET);driver,_=native_basis()(candidates[100]);samples=[]
    for i in range(7):
        d=copy.deepcopy(driver);d['can_tx_frames']+=24*i
        state=dict(enabled=True,connected=True,command_ready=True,errors=[],feedback_age=.001,
                   velocities=[0.]*6,positions=Q,extra=dict(driver=d,driver_age=.001))
        samples.append(dict(received_monotonic=10.+i*.02,state=state))
    return samples,candidates


def test_static_window_confirms_one_exact_command_without_changing_records():
    samples,candidates=window();before=copy.deepcopy(samples)
    result=confirm_static_window(samples,candidates)
    assert result['index']==100 and result['observations']==7 and result['duration_s']==pytest.approx(.12)
    assert result['hardware_commands_sent'] is False and samples==before


@pytest.mark.parametrize('fault',['short','few','duplicate','gap','stale','moving','changed_gain',
                                  'changed_position','changed_target','changed_config','no_can_health',
                                  'reconstructed','not_ready'])
def test_static_confirmation_rejects_stale_incoherent_or_changed_windows(fault):
    samples,candidates=window();state=samples[-1]['state'];driver=state['extra']['driver']
    if fault=='short':
        for i,sample in enumerate(samples):sample['received_monotonic']=10+i*.01
    elif fault=='few':samples=samples[:5]
    elif fault=='duplicate':driver['can_tx_frames']=samples[-2]['state']['extra']['driver']['can_tx_frames']
    elif fault=='gap':samples[-1]['received_monotonic']+=.06
    elif fault=='stale':state['extra']['driver_age']=.051
    elif fault=='moving':state['velocities'][0]=.006
    elif fault=='changed_gain':driver['applied_kd'][0]+=.001
    elif fault=='changed_position':state['positions']=list(Q);state['positions'][0]+=.00001
    elif fault=='changed_target':driver['mit_target'][0]+=.00001
    elif fault=='changed_config':driver['configuration']['adaptive_stiffness_b']+=.0001
    elif fault=='no_can_health':driver['can_tx_confirmation']['supported']=False
    elif fault=='reconstructed':state['extra']['feedback_reconstruction']={'inferred':[True]*6}
    elif fault=='not_ready':state['command_ready']=False
    with pytest.raises(ValueError):confirm_static_window(samples,candidates)


@pytest.mark.parametrize('fault',['zero','too_small','too_fast','too_far','automatic','duration','period'])
def test_unqualified_sequences_are_not_constructed(fault):
    values=dict(kp=KP,original_kd=KD,target_kd=list(TARGET),duration_s=4.,period_s=.02)
    if fault=='zero':values['target_kd']=KD
    elif fault=='too_small':values['target_kd']=KD[:5]+[.01001]
    elif fault=='too_fast':values['target_kd'][4]=1.2
    elif fault=='too_far':values.update(target_kd=KD[:4]+[1.4,.2],duration_s=20.)
    elif fault=='automatic':values['target_kd'][4]=-1
    elif fault=='duration':values['duration_s']=float('nan')
    elif fault=='period':values['period_s']=.005
    with pytest.raises(ValueError):damping_candidates(**values)


def test_incremental_window_owns_snapshots_and_requires_distinct_samples():
    from piper_control.backends.retained_gain_observation import StaticGainMatcher
    samples,candidates=window();matcher=StaticGainMatcher(candidates)
    first=samples[0]
    assert matcher.feed(first['received_monotonic'],first['state']) is None
    assert matcher.feed(first['received_monotonic'],first['state']) is None
    assert len(matcher.samples)==1
    first['state']['extra']['driver']['configuration']['unrelated']=True
    assert 'unrelated' not in matcher.samples[0]['state']['extra']['driver']['configuration']
    result=None
    for sample in samples[1:]:result=matcher.feed(sample['received_monotonic'],sample['state'])
    assert result['index']==100 and result['observations']==7


@pytest.mark.parametrize('fault',['gap','counter','configuration','backwards','unknown'])
def test_incremental_window_restarts_or_rejects_incoherent_evidence(fault):
    from piper_control.backends.retained_gain_observation import StaticGainMatcher
    samples,candidates=window();matcher=StaticGainMatcher(candidates)
    for sample in samples[:3]:matcher.feed(sample['received_monotonic'],sample['state'])
    changed=samples[3]
    if fault=='gap':changed['received_monotonic']+=.1
    elif fault=='counter':changed['state']['extra']['driver']['can_tx_frames']=0
    elif fault=='configuration':changed['state']['extra']['driver']['configuration']['unrelated']=True
    elif fault=='backwards':changed['received_monotonic']=9.
    elif fault=='unknown':changed['state']['extra']['driver']['applied_kd'][0]+=.001
    if fault in ('backwards','unknown'):
        with pytest.raises(ValueError):matcher.feed(changed['received_monotonic'],changed['state'])
    else:
        assert matcher.feed(changed['received_monotonic'],changed['state']) is None
        assert len(matcher.samples)==1


def test_process_witness_detects_pause_identity_mismatch_and_exit_of_owned_dummy():
    import os
    import signal
    import subprocess
    import sys
    import time
    from piper_control.backends.driver_pause import process_identity,_stat
    from piper_control.backends.retained_gain_observation import NativeGainWitness
    dummy=subprocess.Popen([sys.executable,'-c','import time; time.sleep(20)'])
    try:
        identity=process_identity(dummy.pid);witness=NativeGainWitness(identity)
        witness.check()
        with pytest.raises(RuntimeError,match='identity'):
            NativeGainWitness(dict(identity,executable_sha256='0'*64))
        os.kill(dummy.pid,signal.SIGSTOP)
        deadline=time.monotonic()+1
        while _stat(dummy.pid)[0]!='T' and time.monotonic()<deadline:time.sleep(.001)
        with pytest.raises(RuntimeError,match='paused'):witness.check()
        os.kill(dummy.pid,signal.SIGCONT)
        dummy.terminate();dummy.wait(timeout=2)
        with pytest.raises(RuntimeError,match='no longer observable'):witness.check()
    finally:
        if dummy.poll() is None:
            os.kill(dummy.pid,signal.SIGCONT);dummy.kill();dummy.wait(timeout=2)
