"""Exercise the actual CAN library through SystemInterface, inside a private netns."""

import math
import json
import os
import shutil
import signal
import socket
import struct
import subprocess
import threading
import time
from pathlib import Path

import pytest
import yaml
import numpy as np

from test_ros2_control_ros import wait_for, assert_control_cycle_history

pytestmark = pytest.mark.skipif(os.environ.get("PIPER_TEST_ROS2_VCAN") != "1",
                                reason="Private virtual CAN namespace required")


@pytest.mark.parametrize('cartesian_stiffness', [500., 3000., 'source_time', 'rate400', 'integral_time', 'direct_velocity'])
@pytest.mark.parametrize('use_spatial', [False, True, 'j3', 'j3_fast', 'j3_bandwidth', 'j3_taper', 'j3_phase_lead', 'j3_quant_j4', 'friction_gate', 'cartesian_hold', 'torque_dither'])
@pytest.mark.parametrize('initial_control,initial_motion', [(2, 6), (0, 5)])
def test_native_can_button_priority_recovery_and_shutdown_hold(tmp_path, initial_control, initial_motion, use_spatial, cartesian_stiffness, *, fixed_probe_damping=1.5, joint_feedback_gains=(.5,.08,10.)):
    wide_delta = {'native_low': -5, 'native_high': 5}.get(cartesian_stiffness)
    bilateral = cartesian_stiffness == 'native_span'
    native = cartesian_stiffness == 'native_mit' or wide_delta is not None or bilateral
    precision = native or cartesian_stiffness == 'precision'
    if precision:
        cartesian_stiffness = 500.
    fixed_probe = str(cartesian_stiffness).startswith('fixed_probe_')
    fixed_probe_scenario = str(cartesian_stiffness).removeprefix('fixed_probe_')
    fixed_probe_j3 = fixed_probe_scenario.startswith('j3_')
    if fixed_probe_j3: fixed_probe_scenario=fixed_probe_scenario.removeprefix('j3_')
    fixed_probe_gravity = fixed_probe_scenario.startswith('gravity_torque_')
    if fixed_probe_gravity: fixed_probe_scenario=fixed_probe_scenario.removeprefix('gravity_torque_')
    fixed_probe_position_route=fixed_probe_scenario.startswith('posroute_')
    if fixed_probe_position_route:fixed_probe_scenario=fixed_probe_scenario.removeprefix('posroute_')
    fixed_probe_phase=fixed_probe_scenario.startswith('phase_')
    if fixed_probe_phase:fixed_probe_scenario=fixed_probe_scenario.removeprefix('phase_')
    fixed_probe_low_sine = fixed_probe_scenario.startswith('lowsine_')
    if fixed_probe_low_sine: fixed_probe_scenario=fixed_probe_scenario.removeprefix('lowsine_')
    fixed_probe_high_sine = fixed_probe_scenario.startswith('highsine_')
    if fixed_probe_high_sine: fixed_probe_scenario=fixed_probe_scenario.removeprefix('highsine_')
    fixed_probe_ladder = fixed_probe_scenario.startswith('ladder_')
    if fixed_probe_ladder: fixed_probe_scenario=fixed_probe_scenario.removeprefix('ladder_')
    fixed_probe_sine = fixed_probe_scenario.startswith('sine_')
    if fixed_probe_sine: fixed_probe_scenario=fixed_probe_scenario.removeprefix('sine_')
    fixed_probe_carrier_strong = fixed_probe_scenario.startswith('carrier040_')
    if fixed_probe_carrier_strong: fixed_probe_scenario=fixed_probe_scenario.removeprefix('carrier040_')
    fixed_probe_carrier = fixed_probe_scenario.startswith('carrier40_')
    if fixed_probe_carrier: fixed_probe_scenario=fixed_probe_scenario.removeprefix('carrier40_')
    fixed_probe_carrier20 = fixed_probe_scenario.startswith('carrier20_')
    if fixed_probe_carrier20: fixed_probe_scenario=fixed_probe_scenario.removeprefix('carrier20_')
    if fixed_probe: cartesian_stiffness = 3000.
    fast_reference_dynamics = cartesian_stiffness == 'reference_dynamics_fast'
    reference_dynamics = cartesian_stiffness in ('reference_dynamics', 'reference_dynamics_fast')
    if reference_dynamics:cartesian_stiffness=3000.
    joint_feedback = cartesian_stiffness == 'joint_feedback'
    feedback_gain,feedback_limit,feedback_rate=joint_feedback_gains
    assert joint_feedback_gains in ((.5,.08,10.),(4.,.3,40.))
    joint_feedforward = cartesian_stiffness in ('joint_feedforward','joint_feedback')
    if joint_feedforward: cartesian_stiffness = 3000.
    direct_velocity = cartesian_stiffness == 'direct_velocity'
    if direct_velocity: cartesian_stiffness = 3000.
    integral_time = cartesian_stiffness == 'integral_time'
    if integral_time: cartesian_stiffness = 3000.
    requested_rate = {'rate400': 400, 'rate500': 500}.get(cartesian_stiffness)
    if requested_rate: cartesian_stiffness = 3000.
    source_time = cartesian_stiffness == 'source_time'
    if source_time: cartesian_stiffness = 3000.
    assert os.environ.get("ROS_LOCALHOST_ONLY") == "1"
    assert int(os.environ["ROS_DOMAIN_ID"]) not in (0, 42)
    assert os.readlink("/proc/self/ns/net") != os.environ["PIPER_TEST_PARENT_NETNS"]
    assert {name for _, name in socket.if_nameindex()} == {"lo", "testcan0"}
    from piper_control.configuration import default_config
    from piper_control.ros2_runtime import Ros2Transport

    shutil.copytree(default_config().parent, tmp_path / "config")
    path = tmp_path / "config/piper.yaml"
    config = yaml.safe_load(path.read_text())
    config.update(id="can_test", namespace="/piper_can_test", can_port="testcan0", s_a=2.0, offset_ramp_s=0.0)
    path.write_text(yaml.safe_dump(config))
    profile = tmp_path / "feedforward.yaml"
    profile.write_text("velocity_feedforward_scale: 0.5\nmotion_friction_scale: 0.2\n"
                       "friction_scale: 0.0\ngravity_scale: 0.0\nzero_velocity_bias_scale: 1.0\n"
                       "motion_friction_target_velocity: true\n"
                       "position_quantization_compensation_scale: 0.5\n"
                       "velocity_lead:\n  horizon: [0.01, 0, 0, 0, 0, 0]\n"
                       "  torque_limit: [0.2, 0, 0, 0, 0, 0]\n"
                       "  torque_rate: [2, 0, 0, 0, 0, 0]\n"
                       "position_integral:\n  gain: [20, 80, 80, 10, 4, 2]\n"
                       "  torque_limit: [0.4, 1, 1, 0.15, 0.1, 0.05]\n"
                       "  torque_rate: [0.2, 0.5, 0.5, 0.1, 0.05, 0.03]\n")
    from piper_control.model import RobotModel
    contents = yaml.safe_load(profile.read_text())
    if integral_time: contents['position_integral']['reference_at_motor_time']=[False,True,True,False,False,False]
    if direct_velocity:
        contents['direct_analytic_velocity']=True
        contents['velocity_feedforward_scale']=1.
    contents['stiffness_limits'] = [750., 500., 500., 500., 500., 500.]
    contents['cartesian_position_feedback'] = dict(
        stiffness=cartesian_stiffness, filter_time=.01 if cartesian_stiffness==3000. else .02, damping=10., damping_source='motor_velocity' if source_time else 'filtered_error', velocity_filter_time=.02,
        reference_at_motor_time=source_time,
        tool_offset=[.01, -.02, .15], model_urdf=str(RobotModel().urdf_path))
    if use_spatial:
        contents['motion_spatial_torque']=dict(phase_source='reference',amplitudes=[.04,0.,0.,0.,0.,0.],
            periods=[.01]*6,phases=[0.]*6,origins=[.1,0.,0.,0.,0.,0.],torque_rates=[1.,0.,0.,0.,0.,0.],
            velocity_scale=.005,filter=.01)
        if use_spatial in ('j3','j3_bandwidth','j3_fast','j3_taper','j3_phase_lead','j3_quant_j4','j3_motor'):
            contents['motion_spatial_torque'].update(amplitudes=[0.,0.,.3,0.,0.,0.],
                origins=[0.,0.,-.5,0.,0.,0.],torque_rates=[0.,0.,30. if use_spatial in ('j3_fast','j3_taper','j3_phase_lead','j3_quant_j4','j3_motor') else 6.,0.,0.,0.])
    if use_spatial=='j3_bandwidth':
        contents['motion_spatial_torque']['torque_rates'][2]=60.
        contents['motion_spatial_torque']['j3_filter']=.001
    if use_spatial=='j3_taper':
        contents['motion_spatial_torque']['j3_velocity_taper']=dict(full_below=.2,zero_above=.3)
    if use_spatial=='j3_phase_lead':
        contents['motion_spatial_torque']['j3_phase_lead_filter_fraction']=1.
    if use_spatial=='j3_motor':
        contents['motion_spatial_torque']['j3_motor_phase']=dict(maximum_source_age=.02)
        contents['motion_spatial_torque']['phases'][2]=.15
    if use_spatial in ('j4_motor','j4_motor_fast'):
        contents['motion_spatial_torque'].update(amplitudes=[0.,0.,0.,.06,0.,0.],
            phases=[0.,0.,0.,.15,0.,0.],torque_rates=[0.,0.,0.,2.,0.,0.],
            j4_motor_phase=dict(maximum_source_age=.02))
    if use_spatial=='j4_motor_fast':
        contents['motion_spatial_torque']['amplitudes'][3]=.09
        contents['motion_spatial_torque']['torque_rates'][3]=6.
    if use_spatial=='j3_quant_j4':
        contents['position_quantization_compensation_axes']=[False,False,False,True,False,False]
    if use_spatial=='friction_gate':
        contents['motion_friction_velocity_margin']=[.02,0.,0.,0.,0.,0.]
        friction=tmp_path/'friction.yaml'
        friction.write_text(yaml.safe_dump(dict(version=1,arm_id='can_test',joints=dict(joint1=dict(fc=.2,fs=.2)))))
        config['friction_config']=str(friction)
        path.write_text(yaml.safe_dump(config))
    if use_spatial=='torque_dither':
        contents['reference_torque_dither']=dict(amplitudes=[.05,0.,0.,0.,0.,0.],frequency=40.,velocity_scale=.005,onset_time=.02,torque_rate=20.)
    if use_spatial=='cartesian_hold':
        contents['cartesian_position_feedback']['reference_hold_delay']=.05
    if joint_feedforward:
        contents['velocity_feedforward_joint_scale']=[1.,1.,.25,0.,1.,1.]
        contents['kd']=list(config['kd']);contents['kd'][3]=3.
        contents['motion_friction_scale']=0.
        contents['position_integral']['gain'][3]=0.
        contents['cartesian_position_feedback']['torque_limit']=[.6,.8,.8,0.,.2,.08]
        contents['position_quantization_compensation_axes']=[True,True,True,False,True,True]
    if joint_feedback:
        contents['joint_velocity_feedback']=dict(gain=[0,0,0,feedback_gain,0,0],torque_limit=[0,0,0,feedback_limit,0,0],
            torque_rate=[0,0,0,feedback_rate,0,0],filter_time=.003,maximum_source_age=.012)
    if reference_dynamics:
        from test_ros2_control_ros import reference_dynamics_configuration
        contents['reference_dynamics']=reference_dynamics_configuration()
        if fast_reference_dynamics:
            contents['reference_dynamics'].update(scale=1.,acceleration_filter_time=.001,
                acceleration_limit=14.,torque_limit=[.02,.1,.5,.3,.01,.01],
                torque_rate=[2.,5.,40.,24.,1.,1.],additional_joint_inertia=[0,0,.01,.01,0,0])
    if fixed_probe:
        assert fixed_probe_damping in (.5,1.5,2.5)
        contents=dict(fixed_target_torque_probe=dict(j4_amplitude_nm=.3,**({'waveform':'sine_3_5_7'} if fixed_probe_sine else {})),
            kp=[500,500,500,96,45,36],kd=[8,27,24,fixed_probe_damping,1.15,.277],
            gravity_scale=0.,friction_scale=0.,motion_friction_scale=0.,velocity_feedforward_scale=0.)
        if fixed_probe_position_route:contents['fixed_target_torque_probe']['input_route']='position'
        if fixed_probe_low_sine:contents['fixed_target_torque_probe'].update(waveform='sine_1_2_4',j4_amplitude_nm=.3)
        if fixed_probe_high_sine:contents['fixed_target_torque_probe'].update(waveform='sine_7_10_12',j4_amplitude_nm=.2)
        if fixed_probe_phase:
            contents['joint_velocity_feedback']=dict(gain=[0,0,0,.2,0,0],torque_limit=[0,0,0,.08,0,0],
                torque_rate=[0,0,0,10,0,0],filter_time=.003,maximum_source_age=.012,
                j4_phase_lead=dict(zero_time=.03,pole_time=.005))
        if fixed_probe_ladder:contents['fixed_target_torque_probe']['waveform']='sine3_amplitude_ladder'
        if fixed_probe_carrier_strong:contents['fixed_target_torque_probe'].update(j4_amplitude_nm=.1,waveform='signed_quintic_carrier40_strong')
        if fixed_probe_carrier:contents['fixed_target_torque_probe']['waveform']='signed_quintic_carrier40'
        if fixed_probe_carrier20:contents['fixed_target_torque_probe']['waveform']='signed_quintic_carrier20'
        if fixed_probe_j3:
            contents.update(fixed_target_torque_probe=dict(joint=3,amplitude_nm=1.),
                kp=[500,500,750,96,45,36],stiffness_limits=[500,500,750,500,500,500])
        if fixed_probe_gravity:
            contents.update(gravity_scale=1.,gravity_position_fraction=[1.,1.,1.,0.,1.,1.])
    if precision:
        precision_name = "arm_2_native.yaml" if native else "arm_2_precision.yaml"
        contents = yaml.safe_load((default_config().parent/"profiles"/precision_name).read_text())
        contents["precision_mit"]["arm_id"] = config["id"]
        if wide_delta is not None or bilateral:
            from piper_control.native_impedance import candidate_profile
            if bilateral:
                contents = candidate_profile(contents, kp_span=5.)
                # Exercise opposite ends of the inertia law simultaneously
                # against the same measured pose, with synthetic reference loads.
                contents["native_mit"]["inertia_ref"] = [.1, .5, .25, .05, .009, .0012]
            else:
                contents = candidate_profile(contents, kp_delta=wide_delta)
    profile.write_text(yaml.safe_dump(contents))
    bus = socket.socket(socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    bus.bind(("testcan0",)); bus.setblocking(False)
    stop = threading.Event()
    state = dict(teaching=2, control=initial_control, motion=initial_motion, feedback=True)
    frames = []
    q = [.1, .5, -.5, .2, .2, .2]
    # Firmware angles deliberately differ from the motor encoder. State and
    # action tolerances must use the motor coordinates used by the MIT loop.
    encoded = [round((x - .015) * 180000 / math.pi) for x in q]

    def send(identifier, data):
        bus.send(struct.pack("=IB3x8s", identifier, len(data), data))

    motors_ready_at = time.monotonic() + .4

    frame_queue = None
    feedback_cycles=[]

    def firmware():
        while not stop.is_set():
            received=[]
            while True:
                try:
                    raw = bus.recv(16)
                except BlockingIOError:
                    break
                identifier, size, data = struct.unpack("=IB3x8s", raw)
                received.append((identifier, data))
                if identifier == 0x4AF and size == 1 and data[0] == 1:
                    version = bytearray(88)
                    version[:8], version[60:68] = b"H-V1.2-1", b"S-V1.9-1"
                    for i in range(0, 88, 8): send(0x4AF, version[i:i+8])
                elif identifier == 0x151:
                    state["control"], state["motion"] = data[0], data[1]
            if received:
                if frame_queue is None: frames.extend(received)
                else: frame_queue.put(received)
            snapshot=state.copy()  # One IPC snapshot, not an RPC for each motor field.
            if snapshot["feedback"]:
                feedback_cycles.append(time.time())
                for i in range(3): send(0x2A5+i, struct.pack(">ii", *encoded[i*2:i*2+2]))
                send(0x2A8, bytes([0, 0, 0, 0, 0, 0, 64, 0]))
                send(0x2A1, bytes([2 if snapshot["teaching"] == 1 else snapshot["control"], 0,
                                    snapshot["motion"], snapshot["teaching"], 0, 0, 0, 0]))
                for i in range(6):
                    if time.monotonic() >= motors_ready_at:
                        send(0x251+i, struct.pack(">hhi", round(snapshot.get("velocity",[0.]*6)[i]*1000), 0, round(q[i]*1000)))
                    send(0x261+i, bytes([0, 0, 0, 0, 0, 64, 0, 0]))
            stop.wait(.003)
        (tmp_path/'firmware-feedback-cycles.json').write_text(json.dumps(feedback_cycles))

    log = tmp_path / "launch.log"
    extra_args=[]
    if requested_rate:
        controllers=yaml.safe_load((Path(__file__).resolve().parents[1]/"config/ros2_controllers.yaml").read_text())
        controllers["/**/controller_manager"]["ros__parameters"]["update_rate"]=requested_rate
        custom=tmp_path/f"controllers{requested_rate}.yaml";custom.write_text(yaml.safe_dump(controllers))
        extra_args=[f"controllers:={custom}"]
    worker = threading.Thread(target=firmware)
    manager = None
    frame_collector=None; frame_done=threading.Event()
    process = t = None
    try:
        if fixed_probe:
            # The motor producer must not share the DDS client's Python GIL or
            # garbage collection pauses: real hardware sends independently.
            import multiprocessing
            ctx=multiprocessing.get_context('fork')
            # Producer state is shared memory; feedback must never wait on an
            # RPC server while the test reads a growing command history.
            class SharedState:
                keys=('teaching','control','motion','feedback')
                def __init__(self, initial):
                    self.data=ctx.Array('d', [initial[k] for k in self.keys]+[0.]*6)
                def __setitem__(self,key,value):
                    with self.data.get_lock():
                        if key=='velocity':self.data[4:10]=value
                        else:self.data[self.keys.index(key)]=value
                def __getitem__(self,key):return self.copy()[key]
                def copy(self):
                    with self.data.get_lock():values=self.data[:]
                    return dict(zip(self.keys,map(int,values[:4])),velocity=values[4:10])
            state=SharedState(state);frame_queue=ctx.Queue()
            import queue
            def collect_frames():
                while not frame_done.is_set():
                    try:frames.extend(frame_queue.get(timeout=.05))
                    except queue.Empty:pass
            frame_collector=threading.Thread(target=collect_frames)
            stop=ctx.Event();worker=ctx.Process(target=firmware)
        worker.start()
        if frame_collector is not None:frame_collector.start()
        with log.open("w") as stream:
            process = subprocess.Popen(["ros2", "launch", "piper_control", "control.launch.py",
                                        "backend:=hardware", f"config:={path}", "max_velocity:=0.1",
                                        f"control_profile:={profile}", *extra_args], cwd=tmp_path,
                                       stdout=stream, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                                       start_new_session=True)
        t = Ros2Transport(config["namespace"], node_name="can_test_client")
        t.ready()
        if requested_rate: wait_for(lambda:.9*requested_rate<=t.read().get("control_rate_hz",0)<=1.1*requested_rate,log.read_text)
        if precision:
            assert not t.read()["command_ready"]
            assert not any(0x15A <= i <= 0x15F for i, _ in frames)
            assert t.read()["positions"] == pytest.approx([x-.015 for x in q], abs=.00002)
            assert t.read()["position_source"] == "firmware_0x2a5_0x2a7"
            t.set_enabled(True)
            t.select("forward_position_controller")
            target = list(t.read()["positions"])
            target[0] += .006
            t.position(target)
            wait_for(lambda: t.read()["precision_mit"]["motor_target_rad"][0] > .105, log.read_text)
            if wide_delta is not None or bilateral:
                base = contents["native_mit"]["kp_codes"]
                signs = [1, -1, 1, -1, 1, -1] if bilateral else [1 if wide_delta > 0 else -1]*6
                expected = [k + 41*sign for k,sign in zip(base, signs)]
                wait_for(lambda: t.read()["precision_mit"]["native_mit"]["kp_codes"] == expected,
                         log.read_text, timeout=23.)
            t.hold()
            wait_for(lambda: not t.read()["ros2_control"]["claimed"], log.read_text)
            held = t.read()["precision_mit"]
            assert held["velocity_rad_s"] == [0.]*6
            assert held["support_nm"][0] > 0.
            if native:
                profile = contents["native_mit"]
                actual = held["native_mit"]
                assert actual["kd_codes"] == profile["kd_codes"]
                assert actual["inertia_kg_m2"][0] == pytest.approx(.14131868, abs=.00001)
                if wide_delta is None and not bilateral:
                    assert any(k < k0 for k, k0 in zip(actual["kp_codes"], profile["kp_codes"]))
                else:
                    assert actual["kp_codes"] == expected
                    for j in range(6):
                        codes = [((data[3]&15)<<8) | data[4] for ident, data in frames if ident == 0x15A+j]
                        assert codes[0] == base[j] and codes[-1] == expected[j]
                        assert set(np.diff(codes)) == {0, signs[j]}
            start = len(frames)
            time.sleep(.1)
            after = frames[start:]
            for j in range(6):
                commands = [data for identifier,data in after if identifier == 0x15A+j]
                assert commands and len(set(commands)) == 1
                data = commands[-1]
                assert (data[2] << 4 | data[3] >> 4) == 2047
                if native:
                    assert ((data[3] & 15) << 8 | data[4]) == actual["kp_codes"][j]
                    assert (data[5] << 4 | data[6] >> 4) == actual["kd_codes"][j]
                assert abs(int.from_bytes(data[:2],"big")*25/65535-12.5-held["motor_target_rad"][j]) < .000382
            assert not any(i in (0x155,0x156,0x157) for i,_ in frames)
            state["feedback"] = False
            wait_for(lambda: not t.read()["connected"], log.read_text)
            state["feedback"] = True
            wait_for(lambda: t.read()["connected"], log.read_text)
            assert not t.read()["command_ready"]
            return
        assert t.read()["positions"] == pytest.approx(q)
        assert t.read()["firmware_joint_positions"] == pytest.approx([x - .015 for x in q], abs=.00002)
        assert t.read()["position_source"] == "motor_0x251_0x256"
        timing = t.read()['feedback_timing']
        assert timing['clock'] == 'unix' and timing['source'] == 'driver_CAN_receive'
        assert all(0 < stamp <= timing['sample_unix_s'] + .001
                   for stamp in timing['motor_receive_unix_s'])
        assert timing['sample_unix_s'] <= timing['published_unix_s'] <= time.time() + .001
        assert not t.read()['tracking_snapshot']['active']
        assert not t.read()["command_ready"]
        if fixed_probe:
            from fixed_target_probe_checks import exercise_fixed_target_probe
            assert not any(i in (0x471,0x150,0x151) or 0x15A<=i<=0x15F for i,_ in frames[:])
            exercise_fixed_target_probe(t,log,fixed_probe_scenario,firmware_state=state,frames=frames)
            return
        if use_spatial=='torque_dither':
            assert t.read()['reference_torque_dither']==dict(enabled=True,amplitudes_nm=[.05,0.,0.,0.,0.,0.],frequency_hz=40.,velocity_scale_rad_s=.005,onset_time_s=.02,torque_rate_nm_s=20.,request_nm=[0.]*6)
        else: assert 'reference_torque_dither' not in t.read()
        if use_spatial=='friction_gate':
            gate=t.read()['motion_friction_velocity_attenuation']
            assert gate==dict(margins_rad_s=[.02,0.,0.,0.,0.,0.],active=False,gains=[1.]*6,maximum_motor_age_s=.03)
        else: assert 'motion_friction_velocity_attenuation' not in t.read()
        if use_spatial=='cartesian_hold':
            assert t.read()['cartesian_position_feedback']['reference_hold']==dict(delay_s=.05,quiet_elapsed_s=0.,retiring_correction=False)
        else: assert 'reference_hold' not in t.read()['cartesian_position_feedback']
        if use_spatial:
            assert t.read()['motion_spatial_torque']['phase_source']=='reference'
            assert t.read()['motion_spatial_torque']['torque_rates_nm_s']==contents['motion_spatial_torque']['torque_rates']
            assert t.read()['motion_spatial_torque']['request_nm']==[0.]*6
            if use_spatial=='j3_bandwidth':assert t.read()['motion_spatial_torque']['j3_filter_s']==.001
            else:assert 'j3_filter_s' not in t.read()['motion_spatial_torque']
            if use_spatial=='j3_phase_lead':
                assert t.read()['motion_spatial_torque']['j3_phase_lead_filter_fraction']==1.
                assert t.read()['motion_spatial_torque']['j3_applied_phase_lead_rad']==0.
            else: assert 'j3_phase_lead_filter_fraction' not in t.read()['motion_spatial_torque']
            if use_spatial=='j3_taper':
                assert t.read()['motion_spatial_torque']['j3_velocity_taper']==dict(full_below_rad_s=.2,zero_above_rad_s=.3)
            else: assert 'j3_velocity_taper' not in t.read()['motion_spatial_torque']
        else: assert 'motion_spatial_torque' not in t.read()
        assert t.read()["position_quantization_compensation_scale"] == .5
        assert t.read()["position_quantization_compensation_applied_scale"] == 0.
        assert t.read()["cartesian_position_feedback"]["configured"]
        assert t.read()["cartesian_position_feedback"]["stiffness_n_m"]==cartesian_stiffness
        c=t.read()['cartesian_position_feedback']
        assert c['filter_time_s']==(.01 if cartesian_stiffness==3000. else .02)
        assert c['force_limit_n']==2. and c['deadband_m']==.00025
        assert c['torque_limits_nm']==[.6,.8,.8,0. if joint_feedforward else .3,.2,.08]
        assert t.read()['velocity_feedforward_joint_scale']==([1.,1.,.25,0.,1.,1.] if joint_feedforward else [1.]*6)
        assert c['torque_rates_nm_s']==[10.,10.,10.,3.,2.,1.]

        assert t.read()["cartesian_position_feedback"]["damping_source"] == ('motor_velocity' if source_time else 'filtered_error')
        assert t.read()['cartesian_position_feedback']['reference_at_motor_time'] == source_time
        assert not t.read()['cartesian_position_feedback']['reference_alignment']['ready']
        assert not t.read()['position_integral_reference_alignment']['ready']
        assert t.read()['direct_analytic_velocity']['configured']==direct_velocity
        assert not t.read()['direct_analytic_velocity']['active']
        assert t.read()["cartesian_position_feedback"]["damping_velocity_error_m_s"] == [0.] * 3
        assert not t.read()["cartesian_position_feedback"]["active"]
        assert t.read()["cartesian_position_feedback"]["torque_nm"] == [0.] * 6
        assert t.read()["cartesian_position_feedback"]["damping_velocity_error_m_s"] == [0.] * 3
        assert not any(i in (0x471, 0x150, 0x151) or 0x15A <= i <= 0x15F for i, _ in frames), log.read_text()
        assert t.read()['impedance']['stiffness_limits'] == [750., 500., 500., 500., 500., 500.]
        original_kp = list(t.read()['impedance']['stiffness'])
        enabled_before_configuration = t.read()['enabled']
        larger_kp = original_kp.copy(); larger_kp[0] = 600.
        t.configure_driver_parameters({'impedance.stiffness': larger_kp})
        assert t.read()['enabled'] == enabled_before_configuration
        assert not t.read()['command_ready'] and not t.read()['ros2_control']['claimed']
        assert not any(i in (0x471, 0x150, 0x151) or 0x15A <= i <= 0x15F for i, _ in frames), log.read_text()
        before_enable = len(frames)
        t.set_enabled(True)
        # A released CPV hold must also enter MIT using the fresh motor
        # coordinate, never the deliberately offset firmware joint coordinate.
        # The zero-gravity fixture makes the first wire target directly checkable.
        wait_for(lambda: all(any(identifier == 0x15A + j for identifier, _ in frames[before_enable:])
                             for j in range(6)), log.read_text)
        for j in range(6):
            data = next(data for identifier, data in frames[before_enable:] if identifier == 0x15A + j)
            decoded = int.from_bytes(data[:2], 'big') * 25. / 65535. - 12.5
            assert decoded == pytest.approx(q[j], abs=25. / 65535.)
        assert not any(0x181 <= identifier <= 0x186 and data[:1] == b'w'
                       for identifier, data in frames[before_enable:])
        t.select('forward_position_controller')
        wait_for(lambda: t.read()['native_applied_stiffness'][0] > 500., log.read_text)
        wait_for(lambda: any(
            abs((((data[3] & 15) << 8) | data[4]) * 500. / 4095. * 24.75
                - t.read()['native_applied_stiffness'][0]) < 24.75 * 500. / 4095.
            for identifier, data in frames[-50:] if identifier == 0x15A), log.read_text)
        t.hold()
        wait_for(lambda: not t.read()['ros2_control']['claimed'], log.read_text)
        t.configure_driver_parameters({'impedance.stiffness': original_kp})
        t.set_enabled(True)
        t.select("forward_position_controller")
        wait_for(lambda: t.read()["zero_velocity_bias_torque"][0] > 0., log.read_text)
        kd = t.read()["native_applied_damping"][0]
        assert kd > t.read()["impedance"]["damping"][0] * 1.5
        # With a stationary target, the real torque bytes cancel the decoded
        # velocity field's half-step bias (within one torque quantization step).
        wait_for(lambda: any(
            abs((((data[6] & 15) << 8) | data[7]) * 32. / 4095. - 16.
                - kd * 45. / 4095.) < 32. / 4095.
            for identifier, data in frames[-50:] if identifier == 0x15A), log.read_text)
        target = q.copy(); target[0] += .1
        t.position(target)
        wait_for(lambda: sum(0x15A <= i <= 0x15F for i, _ in frames) > 60, log.read_text)
        wait_for(lambda: abs(t.read()["target_velocities"][0] - (.1 if direct_velocity else .05)) < .001, log.read_text)
        assert t.read()["position_quantization_compensation_applied_scale"] == 0.
        assert t.read()["velocity_lead_torque"] == [0.] * 6
        if reference_dynamics and not t.read()['ros2_control']['claimed']:
            assert t.read()['reference_dynamics']['request_nm']==[0.]*6
            assert not t.read()['reference_dynamics']['active']
        if joint_feedback:
            assert t.read()["joint_velocity_feedback"]["request_nm"]==[0.]*6
            assert not any(t.read()["joint_velocity_feedback"]["active_axes"])  # No analytic velocity interface.
        assert not t.read()["cartesian_position_feedback"]["active"]
        assert t.read()["cartesian_position_feedback"]["torque_nm"] == [0.] * 6
        assert t.read()["cartesian_position_feedback"]["damping_velocity_error_m_s"] == [0.] * 3
        wait_for(lambda: t.read()["position_integral_torque"][0] > 0., log.read_text)
        assert t.read()["position_integral_torque"][0] <= .4
        assert t.read()["zero_velocity_bias_torque"] == pytest.approx(
            [kd * 45. / 4095. for kd in t.read()["native_applied_damping"]], rel=.02)
        # Actual MIT traffic retains zero velocity encoding and adds feedforward
        # torque, avoiding the coarse 90/4095 rad/s velocity-field steps.
        moving = [data for identifier, data in frames[-100:] if identifier == 0x15A]
        assert moving
        assert all(((data[2] << 4) | (data[3] >> 4)) == 2047 for data in moving)
        # Adaptive Kd is about sqrt(3) times the base value here. Positive
        # friction/integral cannot reduce this required feedforward lower bound.
        minimum = t.read()["native_applied_damping"][0] * ((.1 if direct_velocity else .05) + 45. / 4095.)
        assert any((((data[6] & 15) << 8) | data[7]) * 32. / 4095. - 16.
                   >= minimum * .98 - 32. / 4095. for data in moving)
        t.hold()
        wait_for(lambda: not t.read()["ros2_control"]["claimed"], log.read_text)
        assert t.read()["target_velocities"] == [0.] * 6
        assert t.read()["friction_scale_applied"] == 0.
        if use_spatial=='friction_gate':
            assert not t.read()['motion_friction_velocity_attenuation']['active']
            assert t.read()['motion_friction_velocity_attenuation']['gains']==[1.]*6
        assert t.read()["position_integral_torque"] == [0.] * 6
        assert t.read()["zero_velocity_bias_torque"] == [0.] * 6
        assert t.read()["position_quantization_compensation_applied_scale"] == 0.
        assert t.read()["velocity_lead_torque"] == [0.] * 6
        if reference_dynamics and not t.read()['ros2_control']['claimed']:
            assert t.read()['reference_dynamics']['request_nm']==[0.]*6
            assert not t.read()['reference_dynamics']['active']
        if joint_feedback:
            assert t.read()["joint_velocity_feedback"]["request_nm"]==[0.]*6
            assert not any(t.read()["joint_velocity_feedback"]["active_axes"])
        if use_spatial: assert t.read()['motion_spatial_torque']['request_nm']==[0.]*6
        if use_spatial=='j3_phase_lead': assert t.read()['motion_spatial_torque']['j3_applied_phase_lead_rad']==0.
        if use_spatial=='torque_dither': assert t.read()['reference_torque_dither']['request_nm']==[0.]*6
        assert not t.read()["cartesian_position_feedback"]["active"]
        assert t.read()["cartesian_position_feedback"]["torque_nm"] == [0.] * 6
        assert t.read()["cartesian_position_feedback"]["damping_velocity_error_m_s"] == [0.] * 3
        # A replacement trajectory starts from measured q, which differs from
        # the previous target. The JTC velocity is zero during this rebase:
        # differentiating the target jump would inject a negative torque pulse.
        from robot_application_toolkit.motion_planning import Plan
        t.set_enabled(True)
        t.select("joint_trajectory_controller")
        end = np.array(q); end[0] += .008
        if joint_feedforward: end[2:4] += .008
        if reference_dynamics: end[1] += .008
        if use_spatial in ('j3','j3_bandwidth','j3_fast','j3_taper','j3_phase_lead','j3_quant_j4','j3_motor'): end[2] += .008
        if use_spatial in ('j4_motor','j4_motor_fast'): end[3] += .008
        plan = Plan(np.array([0., 2. if use_spatial=='torque_dither' else .5]), np.array([q, end]))
        trajectory_frame_start=len(frames)
        _, result = t.trajectory(plan, [.01] * 6, .02, 2.)
        wait_for(lambda: t.read()["velocity_lead_torque"][0] > .001, log.read_text)
        observed = t.read()
        assert observed['direct_analytic_velocity']['active']==direct_velocity
        if direct_velocity:
            assert observed['zero_velocity_bias_torque']==[0.]*6
            wait_for(lambda:any(((d[2]<<4)|(d[3]>>4))!=2047
                for i,d in frames[trajectory_frame_start:] if i==0x15A),log.read_text)
        snapshot = observed['tracking_snapshot']
        assert snapshot['active'] and snapshot['sequence'] > 0
        assert snapshot['positions'] == pytest.approx(q)
        assert snapshot['velocities'] == [0.] * 6
        assert q[0] <= snapshot['target_positions'][0] <= end[0] + 1e-8
        assert snapshot['target_velocities'][0] > 0.
        if reference_dynamics and not t.read()['ros2_control']['claimed']:
            assert t.read()['reference_dynamics']['request_nm']==[0.]*6
            assert not t.read()['reference_dynamics']['active']
        if joint_feedback:
            wait_for(lambda:t.read()['joint_velocity_feedback']['request_nm'][3]>.001,log.read_text)
            feedback=t.read()['joint_velocity_feedback']
            assert feedback['alignment_ready'] and feedback['active_axes']==[False,False,False,True,False,False]
            assert 0.<feedback['request_nm'][3]<=feedback_limit
            assert all(x==0. for i,x in enumerate(feedback['request_nm']) if i!=3)
        if joint_feedforward:
            assert snapshot['target_velocities'][2]>0. and snapshot['target_velocities'][3]>0.
            assert observed['target_velocities']==pytest.approx(
                np.array(snapshot['target_velocities'])*.5*np.array([1.,1.,.25,0.,1.,1.]),abs=1e-10)
            # Isolate J4 wire feedforward: gravity/friction/integral/Cartesian
            # and position-word correction are zero on that axis. Only the
            # original zero-velocity encoding bias remains, while the original
            # analytic velocity is preserved above in the written reference.
            wrist=[d for i,d in frames[trajectory_frame_start:] if i==0x15D]
            assert wrist
            for data in wrist:
                kd=(((data[5]<<4)|(data[6]>>4))*10./4095.-5.)*2.10
                torque=((((data[6]&15)<<8)|data[7])*32./4095.-16.)*1.0723
                if joint_feedback:
                    assert -.011<=torque-kd*45./4095.<=feedback_limit+.011
                else:
                    assert abs(torque-kd*45./4095.)<=32./4095.*1.0723+.002
                assert ((data[2]<<4)|(data[3]>>4))==2047
        assert all(0 < stamp <= snapshot['sample_unix_s'] + .001
                   for stamp in snapshot['motor_receive_unix_s'])
        assert snapshot['sample_unix_s'] <= snapshot['reference_unix_s']
        assert snapshot['reference_unix_s'] <= observed['feedback_timing']['published_unix_s']
        assert abs(snapshot['reference_unix_s'] - snapshot['reference_monotonic_s']
                   - (time.time() - time.monotonic())) < .005
        wait_for(lambda: t.read()['tracking_snapshot']['sequence'] > snapshot['sequence'], log.read_text)
        history_sample = t.read()
        assert_control_cycle_history(history_sample)
        history = history_sample['tracking_reference_history']
        assert history['schema_version'] == 1 and history['capacity'] == 32
        references = history['records']
        if use_spatial=='j3_motor':
            assert observed['motion_spatial_torque']['j3_motor_phase']['maximum_source_age_s']==.02
            ready=[r for r in references if r['control_cycle']['j3_spatial_motor_phase']['ready']]
            assert ready
            for r in ready:
                c=r['control_cycle'];p=c['j3_spatial_motor_phase']
                assert p['position_rad']==c['positions'][2]==pytest.approx(q[2])
                assert 0<=p['calculation_unix_s']-c['motor_receive_unix_s'][2]<=.02
                assert p['calculation_unix_s']<=r['reference_unix_s']
                assert abs(c['motion_spatial_torque_nm'][2])<=.3
            assert any(abs(r['control_cycle']['motion_spatial_torque_nm'][2])>1e-5 for r in ready)
        if use_spatial in ('j4_motor','j4_motor_fast'):
            assert observed['motion_spatial_torque']['j4_motor_phase']['maximum_source_age_s']==.02
            ready=[r for r in references if r['control_cycle']['j4_spatial_motor_phase']['ready']]
            assert ready
            for r in ready:
                c=r['control_cycle'];p=c['j4_spatial_motor_phase']
                assert p['position_rad']==c['positions'][3]==pytest.approx(q[3])
                assert 0<=p['calculation_unix_s']-c['motor_receive_unix_s'][3]<=.02
                assert p['calculation_unix_s']<=r['reference_unix_s']
                assert abs(c['motion_spatial_torque_nm'][3])<=(.09 if use_spatial=='j4_motor_fast' else .06)
            assert any(abs(r['control_cycle']['motion_spatial_torque_nm'][3])>1e-5 for r in ready)
        assert 2 <= len(references) <= 32
        assert all(b['sequence'] == a['sequence'] + 1 and
                   b['reference_unix_s'] > a['reference_unix_s'] and
                   b['reference_monotonic_s'] > a['reference_monotonic_s']
                   for a,b in zip(references,references[1:]))
        assert all(len(x['target_positions']) == len(x['target_velocities']) == 6
                   for x in references)
        assert all(x['control_cycle']['positions'] == pytest.approx(q) and
                   x['control_cycle']['velocities'] == [0.] * 6 for x in references)
        if reference_dynamics and not t.read()['ros2_control']['claimed']:
            assert t.read()['reference_dynamics']['request_nm']==[0.]*6
            assert not t.read()['reference_dynamics']['active']
        if joint_feedback:
            assert any(x['joint_velocity_feedback_torque_nm'][3]>.001 for x in references)
            assert all(abs(x['joint_velocity_feedback_torque_nm'][3])<=feedback_limit for x in references)
            state['velocity']=[0.,0.,0.,.2,0.,0.]
            wait_for(lambda:t.read()['joint_velocity_feedback']['request_nm'][3]<-.02,log.read_text)
            state['velocity']=[0.]*6
        if reference_dynamics:
            assert any(max(abs(z) for z in x['reference_dynamics_torque_nm'])>1e-5 for x in references), json.dumps(dict(state=t.read()['reference_dynamics'],history=references))
            limits=contents['reference_dynamics']['torque_limit']
            assert all(all(abs(z)<=cap for z,cap in zip(x['reference_dynamics_torque_nm'],limits)) for x in references)
            assert all(len(x['reference_acceleration_rad_s2'])==6 for x in references)
        # This buffer includes multiple actual writes within one DDS period.
        assert references[-1]['reference_unix_s'] - references[-2]['reference_unix_s'] < .04
        assert 0. < t.read()["velocity_lead_torque"][0] <= .2
        if use_spatial:
            spatial_axis = 3 if use_spatial in ('j4_motor','j4_motor_fast') else 2 if use_spatial in ('j3','j3_bandwidth','j3_fast','j3_taper','j3_phase_lead','j3_quant_j4','j3_motor') else 0
            wait_for(lambda: abs(t.read()['motion_spatial_torque']['request_nm'][spatial_axis])>1e-4,log.read_text)
            if use_spatial=='j3_phase_lead':
                wait_for(lambda:0.<t.read()['motion_spatial_torque']['j3_applied_phase_lead_rad']<math.pi/2,log.read_text)
            request = t.read()['motion_spatial_torque']['request_nm']
            assert abs(request[spatial_axis]) <= (.09 if use_spatial=='j4_motor_fast' else .06 if use_spatial=='j4_motor' else .3 if use_spatial in ('j3','j3_bandwidth','j3_fast','j3_taper','j3_phase_lead','j3_quant_j4','j3_motor') else .04)
            assert all(value == 0. for axis,value in enumerate(request) if axis != spatial_axis)
        if use_spatial=='torque_dither':
            wait_for(lambda:abs(t.read()['reference_torque_dither']['request_nm'][0])>.001,log.read_text)
            request=t.read()['reference_torque_dither']['request_nm']
            assert abs(request[0])<=.05 and request[1:]==[0.]*5
        assert t.read()["position_quantization_compensation_applied_scale"] == .5
        if joint_feedforward:
            assert t.read()['position_quantization_compensation_axes']==[True,True,True,False,True,True]
        elif use_spatial=='j3_quant_j4':
            assert t.read()['position_quantization_compensation_axes']==[False,False,False,True,False,False]
        else: assert 'position_quantization_compensation_axes' not in t.read()
        wait_for(lambda: t.read()["cartesian_position_feedback"]["torque_nm"][0] > .001, log.read_text)
        assert t.read()["cartesian_position_feedback"]["active"]
        if integral_time:
            wait_for(lambda:t.read()['position_integral_reference_alignment']['ready'],log.read_text)
            a=t.read()['position_integral_reference_alignment']
            assert 0<a['maximum_bracket_s']<=.02 and all(0<=v<=.02 for v in a['source_age_s'])
            assert t.read()['position_integral_reference_at_motor_time']==[False,True,True,False,False,False]
        else: assert t.read()['position_integral_reference_at_motor_time']==[False]*6
        if source_time:
            wait_for(lambda: t.read()['cartesian_position_feedback']['reference_alignment']['ready'], log.read_text)
            aligned = t.read()['cartesian_position_feedback']['reference_alignment']
            assert 0. < aligned['maximum_bracket_s'] <= .02
            assert all(0. <= age <= .02 for age in aligned['source_age_s'])
            assert q[0] <= aligned['target_positions'][0] <= end[0] + 1e-8
            assert all(len(aligned[k]) == 6 for k in ['target_positions', 'target_velocities'])

        if use_spatial=='friction_gate':
            wait_for(lambda:t.read()['motion_friction_velocity_attenuation']['active'],log.read_text)
            state['velocity']=[.08,0.,0.,0.,0.,0.]
            wait_for(lambda:t.read()['motion_friction_velocity_attenuation']['gains'][0]==0.,log.read_text)
            assert t.read()['target_velocities'][0]>0.
            assert t.read()['motion_friction_velocity_attenuation']['gains'][1:]==[1.]*5
            state['velocity']=[0.]*6
            wait_for(lambda:t.read()['motion_friction_velocity_attenuation']['gains']==[1.]*6,log.read_text)
        assert max(abs(x) for x in t.read()["cartesian_position_feedback"]["torque_nm"]) <= .8
        assert t.read()["target_positions"][0] <= end[0] + 1e-8
        assert t.wait(result).status == 4
        wait_for(lambda: t.read()["velocity_reference_source"] == "controller", log.read_text)
        if use_spatial=='cartesian_hold':
            wait_for(lambda:t.read()['cartesian_position_feedback']['reference_hold']['retiring_correction'] and t.read()['cartesian_position_feedback']['torque_nm']==[0.]*6,log.read_text)
            assert not t.read()['cartesian_position_feedback']['active']
            assert t.read()['target_positions']==pytest.approx(end)
        if use_spatial=='torque_dither':
            wait_for(lambda:t.read()['reference_torque_dither']['request_nm']==[0.]*6,log.read_text)
        count = len(frames)
        plan = Plan(np.array([0., .4]), np.array([q, q]))
        _, result = t.trajectory(plan, [.01] * 6, .02, 2.)
        assert t.wait(result).status == 4
        rebased = [data for identifier, data in frames[count:] if identifier == 0x15A]
        assert len(rebased) > 20
        assert all(((data[2] << 4) | (data[3] >> 4)) == 2047 for data in rebased)
        assert min((((data[6] & 15) << 8) | data[7]) * 32. / 4095. - 16.
                   for data in rebased) > -.05
        assert t.read()["target_velocities"] == [0.] * 6
        wait_for(lambda: t.read()["velocity_lead_torque"] == [0.] * 6, log.read_text)
        t.hold()
        assert t.read()["target_velocities"] == [0.] * 6
        wait_for(lambda: not t.read()['tracking_snapshot']['active'], log.read_text)
        if use_spatial=='friction_gate':
            assert not t.read()['motion_friction_velocity_attenuation']['active']
            assert t.read()['motion_friction_velocity_attenuation']['gains']==[1.]*6
        stopped_reference = t.read()['tracking_reference_history']['records'][-1]
        time.sleep(.1)
        assert t.read()['tracking_reference_history']['records'][-1] == stopped_reference
        assert not t.read()['cartesian_position_feedback']['reference_alignment']['ready']
        assert not t.read()['position_integral_reference_alignment']['ready']
        assert t.read()['direct_analytic_velocity']['configured']==direct_velocity
        assert not t.read()['direct_analytic_velocity']['active']
        t.set_enabled(True)
        try:
            t.select("forward_position_controller")
        except RuntimeError as error:
            time.sleep(.1)  # Capture the fault feedback without retrying activation.
            raise AssertionError(json.dumps(t.read()) + "\n" + log.read_text()) from error
        t.position(target)
        state["teaching"] = 1
        wait_for(lambda: t.read().get("physical_teach", {}).get("active"), log.read_text)
        time.sleep(.1)
        count = len(frames)
        t.position(target)
        time.sleep(.15)
        assert not any(0x15A <= i <= 0x15F or i in (0x150, 0x151, 0x471) for i, _ in frames[count:]), log.read_text()
        assert t.read()["target_velocities"] == [0.] * 6
        assert t.read()["friction_scale_applied"] == 0.
        if use_spatial=='friction_gate':
            assert not t.read()['motion_friction_velocity_attenuation']['active']
            assert t.read()['motion_friction_velocity_attenuation']['gains']==[1.]*6
        assert t.read()["position_integral_torque"] == [0.] * 6
        assert t.read()["zero_velocity_bias_torque"] == [0.] * 6
        assert t.read()["position_quantization_compensation_applied_scale"] == 0.
        assert t.read()["velocity_lead_torque"] == [0.] * 6
        if reference_dynamics and not t.read()['ros2_control']['claimed']:
            assert t.read()['reference_dynamics']['request_nm']==[0.]*6
            assert not t.read()['reference_dynamics']['active']
        if joint_feedback:
            assert t.read()["joint_velocity_feedback"]["request_nm"]==[0.]*6
            assert not any(t.read()["joint_velocity_feedback"]["active_axes"])
        if use_spatial: assert t.read()['motion_spatial_torque']['request_nm']==[0.]*6
        if use_spatial=='j3_phase_lead': assert t.read()['motion_spatial_torque']['j3_applied_phase_lead_rad']==0.
        if use_spatial=='torque_dither': assert t.read()['reference_torque_dither']['request_nm']==[0.]*6
        assert not t.read()["cartesian_position_feedback"]["active"]
        assert t.read()["cartesian_position_feedback"]["torque_nm"] == [0.] * 6
        assert t.read()["cartesian_position_feedback"]["damping_velocity_error_m_s"] == [0.] * 3
        state.update(teaching=2, control=2)
        wait_for(lambda: not t.read()["physical_teach"]["active"], log.read_text)
        wait_for(lambda: not t.read()["ros2_control"]["stopping"], log.read_text)
        t.set_enabled(True)
        t.set_freedrive(True)
        wait_for(lambda: t.read()["freedrive"]["active"], log.read_text)
        assert t.read()["target_velocities"] == [0.] * 6
        assert t.read()["friction_scale_applied"] == 0.
        if use_spatial=='friction_gate':
            assert not t.read()['motion_friction_velocity_attenuation']['active']
            assert t.read()['motion_friction_velocity_attenuation']['gains']==[1.]*6
        assert t.read()["position_integral_torque"] == [0.] * 6
        assert t.read()["zero_velocity_bias_torque"] == [0.] * 6
        assert t.read()["position_quantization_compensation_applied_scale"] == 0.
        assert t.read()["velocity_lead_torque"] == [0.] * 6
        if reference_dynamics and not t.read()['ros2_control']['claimed']:
            assert t.read()['reference_dynamics']['request_nm']==[0.]*6
            assert not t.read()['reference_dynamics']['active']
        if joint_feedback:
            assert t.read()["joint_velocity_feedback"]["request_nm"]==[0.]*6
            assert not any(t.read()["joint_velocity_feedback"]["active_axes"])
        if use_spatial: assert t.read()['motion_spatial_torque']['request_nm']==[0.]*6
        if use_spatial=='j3_phase_lead': assert t.read()['motion_spatial_torque']['j3_applied_phase_lead_rad']==0.
        if use_spatial=='torque_dither': assert t.read()['reference_torque_dither']['request_nm']==[0.]*6
        assert not t.read()["cartesian_position_feedback"]["active"]
        assert t.read()["cartesian_position_feedback"]["torque_nm"] == [0.] * 6
        assert t.read()["cartesian_position_feedback"]["damping_velocity_error_m_s"] == [0.] * 3
        t.set_freedrive(False)
        t.select("forward_position_controller")
        state["feedback"] = False
        wait_for(lambda: not t.read()["connected"] and not t.read()["command_ready"], log.read_text)
        wait_for(lambda: not t.read()["ros2_control"]["claimed"], log.read_text)
        assert t.read()["errors"]
        assert t.read()["target_velocities"] == [0.] * 6
        assert t.read()["friction_scale_applied"] == 0.
        if use_spatial=='friction_gate':
            assert not t.read()['motion_friction_velocity_attenuation']['active']
            assert t.read()['motion_friction_velocity_attenuation']['gains']==[1.]*6
        assert t.read()["position_integral_torque"] == [0.] * 6
        assert t.read()["zero_velocity_bias_torque"] == [0.] * 6
        assert t.read()["position_quantization_compensation_applied_scale"] == 0.
        assert t.read()["velocity_lead_torque"] == [0.] * 6
        if reference_dynamics and not t.read()['ros2_control']['claimed']:
            assert t.read()['reference_dynamics']['request_nm']==[0.]*6
            assert not t.read()['reference_dynamics']['active']
        if joint_feedback:
            assert t.read()["joint_velocity_feedback"]["request_nm"]==[0.]*6
            assert not any(t.read()["joint_velocity_feedback"]["active_axes"])
        if use_spatial: assert t.read()['motion_spatial_torque']['request_nm']==[0.]*6
        if use_spatial=='j3_phase_lead': assert t.read()['motion_spatial_torque']['j3_applied_phase_lead_rad']==0.
        if use_spatial=='torque_dither': assert t.read()['reference_torque_dither']['request_nm']==[0.]*6
        assert not t.read()["cartesian_position_feedback"]["active"]
        assert t.read()["cartesian_position_feedback"]["torque_nm"] == [0.] * 6
        assert t.read()["cartesian_position_feedback"]["damping_velocity_error_m_s"] == [0.] * 3
        state["feedback"] = True
        wait_for(lambda: t.read()["connected"], log.read_text)
        assert not t.read()["command_ready"]  # Fresh feedback alone cannot resume a stale task.
        t.set_enabled(True)
        time.sleep(.1)
        count = len(frames)
        os.killpg(process.pid, signal.SIGINT)
        assert process.wait(timeout=12) == 0, log.read_text()
        time.sleep(.03)
        shutdown = frames[count:]
        assert any(0x15A <= i <= 0x15F for i, _ in shutdown), log.read_text()
        assert not any(i == 0x150 and data[2] == 1 for i, data in shutdown)
        assert not any(i == 0x471 and data[1] == 2 for i, data in shutdown)
        assert not any(i == 0x470 and data[0] == 0xFA for i, data in shutdown)
    finally:
        if process is not None and process.poll() is None:
            os.killpg(process.pid, signal.SIGINT)
            try: process.wait(timeout=12)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL); process.wait(timeout=3)
        try:
            if t is not None: t.close()
        finally:
            stop.set()
            if getattr(worker,'ident',None) is not None or getattr(worker,'pid',None) is not None:
                worker.join(timeout=3)
                if fixed_probe and worker.is_alive():worker.terminate();worker.join(timeout=3)
            frame_done.set()
            if frame_collector is not None and frame_collector.ident is not None:frame_collector.join(timeout=2)
            if frame_queue is not None:frame_queue.close();frame_queue.join_thread()
            bus.close()
            if manager is not None:manager.shutdown()


@pytest.mark.parametrize('initial_control,initial_motion', [(2, 6), (0, 5)])
def test_per_joint_velocity_feedforward_preserves_reference_and_stop(tmp_path, initial_control, initial_motion):
    test_native_can_button_priority_recovery_and_shutdown_hold(
        tmp_path, initial_control, initial_motion, False, 'joint_feedforward')


@pytest.mark.parametrize('initial_control,initial_motion', [(2, 6), (0, 5)])
def test_joint_velocity_feedback_preserves_reference_and_stop(tmp_path, initial_control, initial_motion):
    test_native_can_button_priority_recovery_and_shutdown_hold(
        tmp_path, initial_control, initial_motion, False, 'joint_feedback')


@pytest.mark.parametrize('variant', ['reference_dynamics','reference_dynamics_fast'])
@pytest.mark.parametrize('initial_control,initial_motion', [(2,6),(0,5)])
def test_reference_dynamics_preserves_reference_and_stop(tmp_path,initial_control,initial_motion,variant):
    test_native_can_button_priority_recovery_and_shutdown_hold(
        tmp_path,initial_control,initial_motion,False,variant)


@pytest.mark.parametrize('scenario',['complete','cancel','stale','teach','target','bound'])
@pytest.mark.parametrize('sine',[False,True])
def test_fixed_target_torque_probe_native_lifecycle(tmp_path,scenario,sine):
    test_native_can_button_priority_recovery_and_shutdown_hold(tmp_path,0,5,False,'fixed_probe_'+('sine_' if sine else '')+scenario)


@pytest.mark.parametrize('scenario',['complete','cancel','stale','teach'])
def test_gravity_torque_allocation_preserves_support_and_probe_stop(tmp_path,scenario):
    test_native_can_button_priority_recovery_and_shutdown_hold(
        tmp_path,0,5,False,'fixed_probe_gravity_torque_'+scenario)


@pytest.mark.parametrize('scenario',['complete','cancel','stale','teach','target','bound'])
def test_j3_fixed_target_probe_native_lifecycle(tmp_path,scenario):
    test_native_can_button_priority_recovery_and_shutdown_hold(
        tmp_path,0,5,False,'fixed_probe_j3_'+scenario)


@pytest.mark.parametrize('scenario',['complete','cancel','stale','teach','target','bound'])
def test_carrier40_fixed_target_probe_native_lifecycle(tmp_path,scenario):
    test_native_can_button_priority_recovery_and_shutdown_hold(
        tmp_path,0,5,False,'fixed_probe_carrier40_'+scenario)


@pytest.mark.parametrize('scenario',['complete','cancel','stale','teach','target','bound'])
def test_carrier20_fixed_target_probe_native_lifecycle(tmp_path,scenario):
    test_native_can_button_priority_recovery_and_shutdown_hold(tmp_path,0,5,False,'fixed_probe_carrier20_'+scenario)


@pytest.mark.parametrize("scenario",["complete","cancel","stale","teach","target","bound"])
def test_carrier040_fixed_target_probe_native_lifecycle(tmp_path,scenario):
    test_native_can_button_priority_recovery_and_shutdown_hold(tmp_path,0,5,False,"fixed_probe_carrier040_"+scenario)

@pytest.mark.parametrize('scenario',['complete','cancel','stale','teach','target','bound'])
def test_low_frequency_fixed_target_probe_native_lifecycle(tmp_path,scenario):
    test_native_can_button_priority_recovery_and_shutdown_hold(tmp_path,0,5,False,"fixed_probe_lowsine_"+scenario)


def test_precision_dual_encoder_gravity_and_frozen_stop(tmp_path):
    test_native_can_button_priority_recovery_and_shutdown_hold(tmp_path, 0, 5, False, "precision")


def test_native_gain_codes_and_inertia_survive_stop(tmp_path):
    test_native_can_button_priority_recovery_and_shutdown_hold(tmp_path, 0, 5, False, "native_mit")


@pytest.mark.parametrize('mode', ['native_low', 'native_high', 'native_span'])
def test_native_five_unit_ramp_reaches_wire_endpoint(tmp_path, mode):
    test_native_can_button_priority_recovery_and_shutdown_hold(tmp_path, 0, 5, False, mode)
