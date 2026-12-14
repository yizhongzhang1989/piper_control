"""Isolated actual ros2_control plugin; simulated robot, no physical motion."""
import pytest
from test_ros2_control_ros import runtime, pytestmark
from fixed_target_probe_checks import exercise_fixed_target_probe,assert_carrier_history,assert_ladder_history,assert_high_sine_history,assert_reference_snapshot_consistency,assert_low_sine_history

PROFILE=dict(_launch_max_velocity=.1,fixed_target_torque_probe=dict(j4_amplitude_nm=.3),kp=[500,500,500,96,45,36],
             kd=[8,27,24,1.5,1.15,.277],gravity_scale=0.,friction_scale=0.,
             motion_friction_scale=0.,velocity_feedforward_scale=0.)
J3_PROFILE=dict(PROFILE,fixed_target_torque_probe=dict(joint=3,amplitude_nm=1.),kp=[500,500,750,96,45,36],stiffness_limits=[500,500,750,500,500,500])
SINE_PROFILE=dict(PROFILE,fixed_target_torque_probe=dict(j4_amplitude_nm=.3,waveform='sine_3_5_7'))
CARRIER_PROFILE=dict(PROFILE,fixed_target_torque_probe=dict(j4_amplitude_nm=.3,waveform='signed_quintic_carrier40'))
CARRIER20_PROFILE=dict(PROFILE,fixed_target_torque_probe=dict(j4_amplitude_nm=.3,waveform='signed_quintic_carrier20'))
POSITION_ROUTE_PROFILE=dict(PROFILE,fixed_target_torque_probe=dict(j4_amplitude_nm=.2,waveform='sine_7_10_12',input_route='position'))
HIGH_SINE_PROFILE=dict(PROFILE,fixed_target_torque_probe=dict(j4_amplitude_nm=.2,waveform='sine_7_10_12'))
LADDER_PROFILE=dict(PROFILE,fixed_target_torque_probe=dict(j4_amplitude_nm=.3,waveform='sine3_amplitude_ladder'))
@pytest.mark.parametrize('runtime',[PROFILE,SINE_PROFILE,J3_PROFILE,CARRIER_PROFILE,CARRIER20_PROFILE,LADDER_PROFILE,HIGH_SINE_PROFILE,POSITION_ROUTE_PROFILE],indirect=True)
@pytest.mark.parametrize('scenario',['complete','cancel','target'])
def test_explicit_finite_probe_and_clear(runtime,scenario):
    t,_,_,_,log,_=runtime
    exercise_fixed_target_probe(t,log,scenario)

@pytest.mark.parametrize('runtime',[PROFILE,SINE_PROFILE,J3_PROFILE,CARRIER_PROFILE,CARRIER20_PROFILE,LADDER_PROFILE,HIGH_SINE_PROFILE,POSITION_ROUTE_PROFILE],indirect=True)
@pytest.mark.parametrize('expire',[False,True])
def test_application_lease_controls_fixed_target_probe(runtime,expire):
    import time,json
    from std_msgs.msg import String
    from robot_application_toolkit.console_control import ConsoleControl
    from test_ros2_control_ros import wait_for
    t,client,_,_,log,_=runtime
    import gc
    gc_events=[];gc_started={}
    def record_gc(phase,info):
        generation=info['generation']
        if phase=='start':gc_started[generation]=time.monotonic()
        elif generation in gc_started:gc_events.append((generation,gc_started.pop(generation),time.monotonic()))
    gc.callbacks.append(record_gc)
    def record(message):
        with log.with_name('application-hardware.jsonl').open('a') as stream:
            stream.write(message.data+'\n')
    t.node.create_subscription(String,'hardware/state',record,20,callback_group=t.group)
    def record_application(message):
        observed=time.time();state=json.loads(message.data)
        row=dict(received_unix=observed,timestamp=state.get('timestamp'),feedback_age=state.get('feedback_age'),
                 hardware=state.get('feedback_timing'),motion=state.get('motion'),application_observation=state.get('application_observation'),
                 sequence=(state.get('tracking_snapshot') or {}).get('sequence'))
        with log.with_name('application-state-timing.jsonl').open('a') as stream:
            stream.write(json.dumps(row)+'\n')
    t.node.create_subscription(String,'state',record_application,1,callback_group=t.group)
    control=ConsoleControl(client,'sim')
    try:
        session=control.acquire(interlock_confirmed=True)
        control.execute(session,'enable')
        assert not client.query_state()['fixed_target_torque_probe']['active']
        meta=client.query_state()['fixed_target_torque_probe'];amplitude=meta['amplitude_nm'];joint=meta['joint']-1
        q=client.query_state()['target_positions']
        motion=client.trajectory([dict(time_from_start=x,positions=q,velocities=[0.]*6) for x in (0.,18.)],joint_names=client.info()['joint_names'])
        maximum=minimum=0.;deadline=time.monotonic()+25;last_heartbeat=time.monotonic();expire_started=None;excitation_seen=False;complete_meta=None
        while time.monotonic()<deadline:
            if not expire or expire_started is None:
                control.heartbeat(session);last_heartbeat=time.monotonic()
            # Match the real console's streaming state path. A service request
            # on every30ms poll duplicates the full history serialization and
            # competes with the topic/watchdog executor during this long action.
            # state() retains its original200ms freshness rejection.
            s=client.state();probe=s['fixed_target_torque_probe'];maximum=max(maximum,probe['request_nm'][joint]);minimum=min(minimum,probe['request_nm'][joint])
            excitation_seen |= any(abs(r['control_cycle']['fixed_target_probe_torque_nm'][joint])>.5*amplitude for r in s['tracking_reference_history']['records'])
            if expire and excitation_seen and expire_started is None:expire_started=last_heartbeat
            if expire and not s['control_lease']['active']:break
            if (s.get('motion') or {}).get('id')==motion['id'] and s['motion']['status']!='running':
                assert not expire and s['motion']['status']=='succeeded',s
                assert probe['complete']
                complete_meta=dict(probe)
                break
            time.sleep(.03)
        else:raise AssertionError('Application lifecycle deadline')
        if expire:
            wait_for(lambda:not client.query_state()['fixed_target_torque_probe']['active'] and not client.query_state()['ros2_control']['claimed'],log.read_text,timeout=1.)
            s=client.query_state();probe=s['fixed_target_torque_probe']
            assert not s['control_lease']['active'] and probe['request_nm']==[0.]*6 and not probe['active']
            assert excitation_seen and time.monotonic()-expire_started<2.5
            # Lease revocation is published before asynchronous controller
            # deactivation; require bounded complete clearing after that event.
        control.stop()
        wait_for(lambda:not client.query_state()['ros2_control']['claimed'],log.read_text)
        assert client.query_state()['fixed_target_torque_probe']['request_nm']==[0.]*6
        assert client.query_state()['fixed_target_torque_probe']['position_offset_rad']==[0.]*6
        if complete_meta is not None:
            # Full immutable records remain on disk while control is active.
            # Retaining all repeated32-record packets caused >140ms Python GC
            # pauses and starved the test client's unchanged200ms watchdog.
            published=[json.loads(line) for line in log.with_name('application-hardware.jsonl').read_text().splitlines()]
            references={r['sequence']:r for state in published for r in state['tracking_reference_history']['records']}
            assert_reference_snapshot_consistency(published)
            if complete_meta['waveform']=='sine_1_2_4':assert_low_sine_history(references,joint,amplitude)
            elif complete_meta['waveform']=='sine_7_10_12':assert_high_sine_history(references,joint,amplitude)
            elif complete_meta['waveform']=='sine3_amplitude_ladder':assert_ladder_history(references,joint,amplitude)
            elif complete_meta['waveform'] in ('signed_quintic_carrier40','signed_quintic_carrier20','signed_quintic_carrier40_strong'):assert_carrier_history(references,joint,amplitude,complete_meta['carrier_frequency_hz'],complete_meta['carrier_amplitude_nm'])
            else:assert (maximum>amplitude-.01 and minimum<-(amplitude-.01)) if complete_meta['waveform']!='signed_quintic' else (maximum==amplitude and minimum==-amplitude)
    except BaseException as error:
        evidence=dict(error=repr(error),unix=time.time(),console=control.snapshot(),hardware=t.read())
        with client._condition:
            cached=client._state
            evidence['client_cache']=dict(received_monotonic=client._received,observed_monotonic=time.monotonic(),
                present=cached is not None,timestamp=None if cached is None else cached.get('timestamp'),
                feedback_age=None if cached is None else cached.get('feedback_age'))
        try:evidence['application']=client.query_state()
        except Exception as query_error:evidence['query_error']=repr(query_error)
        log.with_name('application-failure.json').write_text(json.dumps(evidence,indent=2)+'\n')
        raise
    finally:
        control.close()
        gc.callbacks.remove(record_gc)
        log.with_name('application-gc-events.json').write_text(json.dumps(gc_events))

@pytest.mark.parametrize('probe',[
    dict(joint=2,amplitude_nm=.3),
    dict(joint=3,amplitude_nm=1.00001),
    dict(joint=3,amplitude_nm=.3,waveform='sine_3_5_7'),
    pytest.param(dict(joint=3,amplitude_nm=.3,waveform='sine_1_2_4'),id='low_sine_wrong_joint'),
    pytest.param(dict(joint=4,amplitude_nm=.30001,waveform='sine_1_2_4'),id='low_sine_wrong_amplitude'),
    dict(joint=3,amplitude_nm=.3,waveform='sine3_amplitude_ladder'),
    dict(joint=3,amplitude_nm=.2,waveform='sine_7_10_12'),
    dict(joint=4,amplitude_nm=.100001,waveform='signed_quintic_carrier40_strong'),
    dict(joint=3,amplitude_nm=.1,waveform='signed_quintic_carrier40_strong'),
    dict(joint=3,amplitude_nm=.3,waveform='signed_quintic_carrier40'),
    dict(joint=3,amplitude_nm=.3,waveform='signed_quintic_carrier20'),
    dict(joint=3,amplitude_nm=1.,j4_amplitude_nm=.3),
    dict(joint=3),
    dict(j4_amplitude_nm=.3,unreviewed_axis=3),
    dict(j4_amplitude_nm=.2,waveform='sine_7_10_12',input_route='unknown'),
    dict(j4_amplitude_nm=.3,waveform='sine_7_10_12',input_route='position'),
    dict(j4_amplitude_nm=.2,waveform='sine_3_5_7',input_route='position'),
    dict(joint=3,amplitude_nm=.2,input_route='position'),
])
def test_probe_joint_configuration_rejected_before_enable(tmp_path,probe):
    import subprocess,uuid,yaml
    from test_ros2_control_ros import run_rejection_launch
    profile=tmp_path/'invalid-probe.yaml'
    values={k:v for k,v in PROFILE.items() if not k.startswith('_')}
    values['fixed_target_torque_probe']=probe
    profile.write_text(yaml.safe_dump(values))
    result=run_rejection_launch(['ros2','launch','piper_control','control.launch.py','backend:=sim',
        'namespace:=/bad_probe_'+uuid.uuid4().hex[:8],f'control_profile:={profile}','max_velocity:=.1'],
        cwd=tmp_path,stdin=subprocess.DEVNULL,text=True,timeout=18.,start_new_session=True)
    assert result.returncode!=0
    message=(result.stdout+result.stderr).lower()
    expected=('strong carrier requires base at most0.1nm' if probe.get('waveform')=='signed_quintic_carrier40_strong' and probe.get('joint')==4 else 'fixed target')
    assert expected in message or 'fixed position route' in message

LOW_SINE_PROFILE=dict(PROFILE,fixed_target_torque_probe=dict(j4_amplitude_nm=.3,waveform='sine_1_2_4'))
@pytest.mark.parametrize('runtime',[LOW_SINE_PROFILE],indirect=True)
@pytest.mark.parametrize('expire',[False,True])
def test_low_frequency_application_probe(runtime,expire):
    test_application_lease_controls_fixed_target_probe(runtime,expire)
