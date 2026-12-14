"""Shared real-plugin DDS and vCAN checks for the explicit finite probe profile."""
import json
import time
import numpy as np
from test_ros2_control_ros import wait_for


def assert_ladder_history(references, joint, amplitude):
    records=sorted(references.values(),key=lambda r:r['sequence'])
    assert joint==3 and records
    assert records[0]['control_cycle']['fixed_target_probe_elapsed_s']<.02
    assert records[-1]['control_cycle']['fixed_target_probe_elapsed_s']>=15.
    assert all(b['sequence']==a['sequence']+1 for a,b in zip(records,records[1:]))
    samples=[[] for _ in range(5)]
    for record in records:
        elapsed=record['control_cycle']['fixed_target_probe_elapsed_s']
        output=record['control_cycle']['fixed_target_probe_torque_nm']
        expected=0.
        for i,level in enumerate((1/3,2/3,1,2/3,1/3)):
            cycles=3*(elapsed-1-2.5*i)
            if 0<cycles<6:
                u=min(cycles,6-cycles,1.)
                expected=amplitude*level*u**3*(10-15*u+6*u*u)*np.sin(2*np.pi*cycles)
                if 1<=cycles<=5:samples[i].append(output[joint])
        assert abs(output[joint]-expected)<1e-10
        assert all(x==0. for j,x in enumerate(output) if j!=joint)
        if elapsed>=13.:assert output==[0.]*6
    for values,level in zip(samples,(1/3,2/3,1,2/3,1/3)):
        assert len(values)>150
        assert max(values)>amplitude*level*.995 and min(values)<-amplitude*level*.995


def assert_high_sine_history(references, joint, amplitude):
    records=sorted(references.values(),key=lambda r:r['sequence'])
    assert joint==3 and records
    assert records[0]['control_cycle']['fixed_target_probe_elapsed_s']<.02
    assert records[-1]['control_cycle']['fixed_target_probe_elapsed_s']>=15.
    assert all(b['sequence']==a['sequence']+1 for a,b in zip(records,records[1:]))
    samples=[[] for _ in range(3)]
    for record in records:
        elapsed=record['control_cycle']['fixed_target_probe_elapsed_s'];output=record['control_cycle']['fixed_target_probe_torque_nm'];expected=0.
        for i,(start,f) in enumerate(zip((2.,3.+12./7.,5.2+12./7.),(7.,10.,12.))):
            cycles=(elapsed-start)*f
            if 0<cycles<12:
                u=min(cycles,12-cycles,1.)
                expected=amplitude*u**3*(10-15*u+6*u*u)*np.sin(2*np.pi*cycles)
                if 1<=cycles<=11:samples[i].append(output[joint])
        assert abs(output[joint]-expected)<1e-10
        assert all(x==0. for j,x in enumerate(output) if j!=joint)
        if elapsed>=6.2+12./7.:assert output==[0.]*6
    for values in samples:
        assert len(values)>120
        assert max(values)>amplitude*.99 and min(values)<-amplitude*.99


def assert_low_sine_history(references,joint,amplitude):
    records=sorted(references.values(),key=lambda r:r['sequence'])
    assert joint==3 and records
    assert records[0]['control_cycle']['fixed_target_probe_elapsed_s']<.02
    assert records[-1]['control_cycle']['fixed_target_probe_elapsed_s']>=15.
    assert all(b['sequence']==a['sequence']+1 for a,b in zip(records,records[1:]))
    samples=[[] for _ in range(3)]
    for record in records:
        elapsed=record['control_cycle']['fixed_target_probe_elapsed_s'];output=record['control_cycle']['fixed_target_probe_torque_nm'];expected=0.
        for i,(start,f) in enumerate(((1.,1.),(7.5,2.),(11.,4.))):
            cycles=(elapsed-start)*f
            if 0<cycles<6:
                u=min(cycles,6-cycles,1.)
                expected=amplitude*u**3*(10-15*u+6*u*u)*np.sin(2*np.pi*cycles)
                if 1<=cycles<=5:samples[i].append(output[joint])
        assert abs(output[joint]-expected)<1e-10
        assert all(x==0. for j,x in enumerate(output) if j!=joint)
        if elapsed>=12.5:assert output==[0.]*6
    for values in samples:
        assert len(values)>150
        assert max(values)>amplitude*.99 and min(values)<-amplitude*.99


def assert_reference_snapshot_consistency(states):
    for state in states:
        records=state['tracking_reference_history']['records']
        if not records:continue
        last=records[-1];snapshot=state['tracking_snapshot'];cycle=last['control_cycle']
        assert last['sequence']==snapshot['sequence']
        for field in ('reference_unix_s','reference_monotonic_s','target_positions','target_velocities'):
            assert last[field]==snapshot[field]
        for field in ('sample_unix_s','motor_receive_unix_s','positions','velocities'):
            assert cycle[field]==snapshot[field]
        assert state['publication_timing']['lock_duration_s']>=0.
        assert state['publication_timing']['history_serialization_duration_s']>=0.


def assert_carrier_history(references, joint, amplitude, frequency=40., carrier_amplitude=.2):
    # 20 Hz public snapshots alias a 40 Hz carrier. Audit every successful
    # write, including the two complete plateaus and the final zero interval.
    records=sorted(references.values(),key=lambda r:r['sequence'])
    assert records and records[0]['control_cycle']['fixed_target_probe_elapsed_s']<.02
    assert records[-1]['control_cycle']['fixed_target_probe_elapsed_s']>=15.
    assert all(b['sequence']==a['sequence']+1 for a,b in zip(records,records[1:]))
    values=[r['control_cycle']['fixed_target_probe_torque_nm'][joint] for r in records]
    assert max(values)>amplitude+.75*carrier_amplitude and min(values)<-(amplitude+.75*carrier_amplitude)
    assert max(map(abs,values))<=amplitude+carrier_amplitude
    for record in records:
        elapsed=record['control_cycle']['fixed_target_probe_elapsed_s']
        h=lambda x:x**3*(10+x*(-15+6*x))
        base=amplitude*(h(elapsed-2) if 2<=elapsed<3 else 1 if 3<=elapsed<5 else 1-h(elapsed-5) if 5<=elapsed<6 else -h(elapsed-8) if 8<=elapsed<9 else -1 if 9<=elapsed<11 else h(elapsed-11)-1 if 11<=elapsed<12 else 0)
        carrier=carrier_amplitude*h(min((elapsed-.5)/.25,(12.75-elapsed)/.25,1))*np.sin(2*np.pi*frequency*(elapsed-.5)) if .5<elapsed<12.75 else 0.
        output=record['control_cycle']['fixed_target_probe_torque_nm']
        assert abs(output[joint]-base-carrier)<1e-10
        assert all(x==0. for i,x in enumerate(output) if i!=joint)
        if elapsed>=12.75:assert output==[0.]*6


def exercise_fixed_target_probe(t, log, scenario, firmware_state=None, frames=None):
    from std_msgs.msg import String
    from robot_application_toolkit.motion_planning import Plan
    published=[]
    # Fixture closes executor before destroying its subscriptions.
    def record(message):
        state=json.loads(message.data);published.append(state)
        with log.with_name('probe-hardware.jsonl').open('a') as stream:stream.write(message.data+'\n')
    t.node.create_subscription(String,'hardware/state',record,20,callback_group=t.group)
    assert t.read()['fixed_target_torque_probe']['request_nm']==[0.]*6
    assert not t.read()['fixed_target_torque_probe']['active']
    assert t.read()['fixed_target_torque_probe']['last_rejection'] is None
    t.set_enabled(True)
    time.sleep(.1)
    assert not t.read()['fixed_target_torque_probe']['active']
    assert t.read()['fixed_target_torque_probe']['request_nm']==[0.]*6
    meta=t.read()['fixed_target_torque_probe'];joint=meta['joint']-1;amplitude=meta['amplitude_nm']
    assert joint in (2,3)
    if joint==2:assert 'j4_amplitude_nm' not in meta and amplitude==1. and meta['waveform']=='signed_quintic'
    q=np.array(t.read()['target_positions'])
    t.select('joint_trajectory_controller')
    _, result=t.trajectory(Plan(np.array([0.,18.]),np.array([q,q]),np.zeros((2,6))),[.01]*6,.02,2.)
    if firmware_state is not None and 'joint_velocity_feedback' in t.read():
        firmware_state['velocity']=[0.,0.,0.,.04,0.,0.]
        wait_for(lambda:t.read()['joint_velocity_feedback']['request_nm'][3]<-.001,log.read_text)
    # Public20Hz values can miss every positive carrier peak. Use successful
    # write history for the start trigger as well as waveform verification.
    def excited():
        state=t.read()
        return any(abs(r['control_cycle']['fixed_target_probe_torque_nm'][joint])>.5*amplitude
                   for r in state['tracking_reference_history']['records'])
    wait_for(excited,lambda:json.dumps(t.read())+'\n'+log.read_text(),timeout=5.)
    if scenario=='complete':
        wait_for(lambda:t.read()['fixed_target_torque_probe']['complete'],log.read_text,timeout=15.)
        assert t.read()['fixed_target_torque_probe']['request_nm']==[0.]*6
        if firmware_state is not None and 'joint_velocity_feedback' in t.read():
            # End the explicit feedback stimulus before the real controller's
            # unchanged .02 rad/s endpoint check, not by relaxing that check.
            firmware_state['velocity']=[0.]*6
        assert t.wait(result,timeout=5.).status==4,log.read_text()
        values=[s['fixed_target_torque_probe']['request_nm'][joint] for s in published]
        wave=t.read()['fixed_target_torque_probe']['waveform']
        low_sine=wave=='sine_1_2_4';high_sine=wave=='sine_7_10_12';ladder=wave=='sine3_amplitude_ladder';sine=wave=='sine_3_5_7';carrier=wave in ('signed_quintic_carrier40','signed_quintic_carrier20','signed_quintic_carrier40_strong')
        if not carrier and not ladder and not high_sine and not low_sine:
            assert (max(values)>amplitude-.01 and min(values)<-(amplitude-.01)) if sine else (max(values)==amplitude and min(values)==-amplitude)
        if frames is not None and meta.get('input_route','torque')=='torque':
            wire_values=[((int.from_bytes(d,'big')&4095)/4095*32-16)*([1.,1.,1.,1.0723,1.016565,.813252][joint]) for i,d in frames[:] if i==0x15a+joint]
            if 'gravity_position_fraction' not in t.read():
                threshold=amplitude+(.15 if carrier else -.02)
                assert max(wire_values)>threshold and min(wire_values)<-threshold
        assert_reference_snapshot_consistency(published)
        references={r['sequence']:r for s in published for r in s['tracking_reference_history']['records']}
        outputs=[r['control_cycle']['fixed_target_probe_torque_nm'] for r in references.values()]
        if low_sine:
            assert_low_sine_history(references,joint,amplitude)
        elif high_sine:
            assert_high_sine_history(references,joint,amplitude)
        elif ladder:
            assert_ladder_history(references,joint,amplitude)
        elif carrier:
            assert_carrier_history(references,joint,amplitude,t.read()['fixed_target_torque_probe']['carrier_frequency_hz'],t.read()['fixed_target_torque_probe']['carrier_amplitude_nm'])
        else:
            assert (max(r[joint] for r in outputs)>.299 and min(r[joint] for r in outputs)<-.299) if sine else (max(r[joint] for r in outputs)==amplitude and min(r[joint] for r in outputs)==-amplitude)
        assert all(all(x==0. for j,x in enumerate(r) if j!=joint) for r in outputs)
        assert all(np.max(np.abs(np.array(r['target_positions'])-q))<1e-9 for r in references.values())
        assert all(r['target_velocities']==[0.]*6 for r in references.values())
        route=meta.get('input_route','torque')
        for record in references.values():
            c=record['control_cycle']
            assert c['fixed_target_probe_input_route']==route
            expected=[0.]*6
            if route=='position':expected[3]=c['fixed_target_probe_torque_nm'][3]/96.
            assert np.allclose(c['fixed_target_probe_position_offset_rad'],expected,atol=1e-15,rtol=0)
        if route=='position' and frames is not None:
            # Independent packet evidence: position field carries the sine;
            # FF field remains at its zero code, not an aliased public peak.
            words=[int.from_bytes(d,'big')for i,d in frames[:]if i==0x15d]
            assert words and len(set(z&4095 for z in words))==1
            positions=[((z>>48)&65535)*25/65535-12.5 for z in words]
            assert max(positions)-q[3]>.0016 and min(positions)-q[3]<-.0016
            assert max(abs(x-q[3])for x in positions)<=.2/96+25/65535+1e-12

        t.hold()
    elif scenario=='cancel':
        t.hold()
    elif scenario=='target':
        end=q.copy();end[joint]+=.001
        t.trajectory(Plan(np.array([0.,.5]),np.array([q,end]),np.zeros((2,6))),[.01]*6,.02,2.)
        wait_for(lambda:bool(t.read()['errors']),log.read_text)
        assert 'Fixed target torque probe' in ' '.join(t.read()['errors'])
    elif scenario=='stale':
        assert firmware_state is not None
        firmware_state['feedback']=False
        wait_for(lambda:not t.read()['ros2_control']['armed'],log.read_text)
        firmware_state['feedback']=True
        wait_for(lambda:t.read()['connected'],log.read_text)
        assert not t.read()['command_ready']
    elif scenario=='bound':
        assert firmware_state is not None
        injected=[0.]*6;injected[joint]=-.101 if joint==2 else -.253
        firmware_state['velocity']=injected  # Manager proxy requires replacing the value.
        if t.read()['fixed_target_torque_probe']['waveform'] in ('sine_1_2_4','sine_7_10_12','sine_3_5_7','sine3_amplitude_ladder','signed_quintic_carrier40','signed_quintic_carrier20','signed_quintic_carrier40_strong'):
            time.sleep(.1)
            assert not t.read()['errors'] and t.read()['fixed_target_torque_probe']['active']
            firmware_state['velocity']=[0.,0.,0.,.351,0.,0.]
        wait_for(lambda:bool(t.read()['errors']),log.read_text)
        assert 'measured joint envelope exceeded' in ' '.join(t.read()['errors'])
        rejected=t.read()['fixed_target_torque_probe']['last_rejection']
        assert rejected['reason']=='Fixed target torque probe measured joint envelope exceeded'
        assert 0<rejected['control_period_s']<.02
        assert rejected['reference_monotonic_s']>rejected['last_success_monotonic_s']>0
        assert rejected['last_success_sequence']>0 and rejected['last_success_elapsed_s']>0
        firmware_state['velocity']=[0.]*6
    elif scenario=='teach':
        assert firmware_state is not None
        firmware_state['teaching']=1
        wait_for(lambda:not t.read()['ros2_control']['armed'],log.read_text)
    else:raise ValueError(scenario)
    wait_for(lambda:t.read()['fixed_target_torque_probe']['request_nm']==[0.]*6,log.read_text)
    if 'joint_velocity_feedback' in t.read():
        wait_for(lambda:t.read()['joint_velocity_feedback']['request_nm']==[0.]*6,log.read_text)
        if firmware_state is not None:firmware_state['velocity']=[0.]*6
    assert not t.read()['fixed_target_torque_probe']['active']
    assert t.read()['fixed_target_torque_probe']['position_offset_rad']==[0.]*6
    if 'carrier_request_nm' in t.read()['fixed_target_torque_probe']:
        assert t.read()['fixed_target_torque_probe']['carrier_request_nm']==0.
        assert t.read()['fixed_target_torque_probe']['base_request_nm']==0.
    wait_for(lambda:not t.read()['ros2_control']['claimed'],log.read_text)
    if frames is not None and scenario in ('complete','cancel'):
        begin=len(frames);time.sleep(.06)
        wire=[d for i,d in frames[begin:] if i==0x15a+joint]
        assert wire
        # Diagnostic force clears; explicitly torque-allocated gravity remains.
        # Torque uses JOINT_TORQUE_C, not the independent Kp/Kd gain multiplier.
        gravity=t.read().get('gravity_torque_nm',[0.]*6)[joint]
        if 'gravity_position_fraction' in t.read():
            assert t.read()['gravity_position_fraction']==[1.,1.,1.,0.,1.,1.]
            assert abs(gravity)>.01
        assert all(abs(((int.from_bytes(d,'big')&4095)/4095*32-16)*([1.,1.,1.,1.0723,1.016565,.813252][joint])-gravity)<.009 for d in wire)
