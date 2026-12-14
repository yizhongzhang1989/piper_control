"""Firmware position handoff/stop exercised through the real CAN plugin.

This emulator validates transactions and coordinates, never physical accuracy.
Run only in the same private vCAN environment as test_ros2_control_vcan.
"""
import math
import json
import os
import re
import shutil
import signal
import socket
import struct
import subprocess
import threading
import time

import numpy as np
import pytest
import yaml

from test_ros2_control_ros import wait_for

pytestmark = pytest.mark.skipif(os.environ.get("PIPER_TEST_ROS2_VCAN") != "1",
                                reason="Private virtual CAN namespace required")


@pytest.mark.parametrize('emulate_driver_echo,response,integral,start_joint', [
    (False, 'planned', False, False), (True, 'planned', False, False), (True, 'direct', False, False),
    (True, 'planned', True, False), (True, 'planned', True, True),
    (True, 'planned', True, 'unchanged'),
    (True, 'planned', 'lead', True), (True, 'planned', 'leadfast', True),
    (True, 'planned', False, 'bounded'),
    (True, 'cpv', False, True), (True, 'cpv', False, False),
    (False, 'cpv', False, True), (True, 'planned', False, 'cpv_recovery'),
    (True, 'cpv', False, 'cpv_bounded'),
    (True, 'cpv', 'cpvlead', 'cpv_bounded'),
    (True, 'cpv', 'cpvfast', 'cpv_bounded'),
    (True, 'cpv', 'cpvfast_plain', 'cpv_bounded'),
    (True, 'cpv', 'cpv_acceleration', 'cpv_bounded'),
    (True, 'cpv', 'cpv_feedback', 'cpv_bounded'),
    (True, 'cpv', 'cpv_source_time', 'cpv_bounded'),
    (True, 'cpv', 'cpv_source_gain8', 'cpv_bounded'),
    (True, 'cpv', 'cpv_source_filter5', 'cpv_bounded'),
    (True, 'cpv', 'cpv_source_velocity', 'cpv_bounded'),
    (True, 'cpv', 'cpv_100_budget', 'cpv_bounded'),
    (True, 'cpv', 'cpv_fast_extension', 'cpv_bounded'),
    (True, 'cpv', 'cpv_axis_scale', 'cpv_bounded'),
    (True, 'cpv', 'cpv_cadence35', 'cpv_bounded'),
    (True, 'cpv', 'cpv_friction', 'cpv_bounded'),
    (True, 'cpv', 'cpv_spatial', 'cpv_bounded'),
    (True, 'cpv', 'cpv_spatial_reference', 'cpv_bounded'),
    (True, 'cpv', 'cpv_spatial_directional', 'cpv_bounded'),
    (True, 'cpv', 'cpv_dither', 'cpv_bounded'),
])
def test_firmware_position_coordinates_stop_timeout_and_recovery(tmp_path, emulate_driver_echo, response, integral, start_joint):
    use_source_gain8=integral=='cpv_source_gain8'
    use_source_velocity=integral=='cpv_source_velocity'
    use_source_filter5=integral=='cpv_source_filter5'
    use_source_time=integral in ('cpv_source_time','cpv_source_gain8','cpv_source_filter5','cpv_source_velocity')
    if use_source_time:integral='cpv_feedback'
    use_cadence35=integral=='cpv_cadence35'
    use_axis_scale=use_cadence35 or integral=='cpv_axis_scale'
    if use_axis_scale:integral='cpv_fast_extension'
    use_dither=integral=='cpv_dither'
    if use_dither:integral='cpv_feedback'
    spatial_directional=integral=='cpv_spatial_directional'
    spatial_reference=spatial_directional or integral=='cpv_spatial_reference'
    use_spatial=spatial_reference or integral=='cpv_spatial'
    if use_spatial:integral='cpv_feedback'
    use_friction=integral=='cpv_friction'
    if use_friction:integral='cpv_feedback'
    fast_extension=integral=='cpv_fast_extension'
    if fast_extension:integral='cpv_100_budget'
    high_budget=integral=='cpv_100_budget'
    use_feedback=integral in ('cpv_feedback','cpv_100_budget')
    use_acceleration=integral in ('cpv_acceleration','cpv_feedback','cpv_100_budget')
    if use_acceleration:integral='cpvfast'
    use_schedule=integral=='cpvfast'
    if integral=='cpvfast_plain':integral='cpvfast'
    assert os.environ.get("ROS_LOCALHOST_ONLY") == "1"
    assert int(os.environ["ROS_DOMAIN_ID"]) not in (0, 42)
    assert os.readlink("/proc/self/ns/net") != os.environ["PIPER_TEST_PARENT_NETNS"]
    assert {name for _, name in socket.if_nameindex()} == {"lo", "testcan0"}
    from piper_control.configuration import default_config
    from piper_control.ros2_runtime import Ros2Transport
    from robot_application_toolkit.motion_planning import Plan

    shutil.copytree(default_config().parent, tmp_path / "config")
    path = tmp_path / "config/piper.yaml"
    config = yaml.safe_load(path.read_text())
    config.update(id="fw_test", namespace="/piper_fw_test", can_port="testcan0", s_a=0., offset_ramp_s=0.)
    path.write_text(yaml.safe_dump(config))
    lead = integral in ('lead', 'leadfast', 'cpvlead', 'cpvfast')
    speed_percent = 1 if response == 'cpv' else (10 if integral == 'leadfast' else 5)
    expected_mode = 5 if response == 'cpv' else 1
    bounded = start_joint in ('bounded', 'cpv_bounded')

    def position_frame(identifier):
        return 0x155 <= identifier <= 0x157 or 0x181 <= identifier <= 0x186

    def actuator_frame(identifier):
        return identifier in (0x471, 0x150, 0x151) or 0x155 <= identifier <= 0x15F or 0x181 <= identifier <= 0x186
    joint_cap = .4 if high_budget else .6 if integral == 'leadfast' else (.3 if integral == 'cpvfast' else .1)
    profile = tmp_path / "firmware.yaml"
    profile.write_text(f"actuation_mode: firmware_position\nfirmware_speed_percent: {speed_percent}\n"
                       "friction_scale: 0.0\ngravity_scale: 0.0\n"
                       f"firmware_position_response: {response}\n")
    if integral == 'cpvfast':
        profile.write_text(profile.read_text() + 'firmware_cpv_extended_diagnostics: true\nfirmware_position_lead_limit: 0.015\n')
    if response == 'direct':
        profile.write_text(profile.read_text() + 'firmware_position_lead_limit: 0.015\n')
    if integral and integral not in ('cpvlead','cpvfast'):
        profile.write_text(profile.read_text() +
                           'firmware_position_integral: {gain: 4, limit: 0.003, rate: 0.003, deadband: 0.00035}\n')
    if lead:
        profile.write_text(profile.read_text() +
                           ('firmware_position_velocity_lead: {horizon: 0.03, limit: 0.009, rate: 0.05, low_speed_horizons: [0.01, 0.01, 0.01, 0.01, 0.01, 0.01], low_speed: 0.01, high_speed: 0.04}\n' if use_schedule else 'firmware_position_velocity_lead: {horizon: 0.03, limit: 0.009, rate: 0.05}\n' if integral=='cpvfast' else 'firmware_position_velocity_lead: {horizon: 0.02, limit: 0.003, rate: 0.05}\n' if response=='cpv' else 'firmware_position_velocity_lead: {horizon: 0.02, limit: 0.01, rate: 0.05}\n'))
    if use_acceleration:
        config_profile=yaml.safe_load(profile.read_text())
        config_profile['firmware_position_velocity_lead'].update(acceleration_scale=.5,acceleration_filter=.02,acceleration_limit=2.5)
        profile.write_text(yaml.safe_dump(config_profile))
    if use_feedback:
        profile.write_text(profile.read_text()+'firmware_position_feedback: {gain: 0.3, filter: 0.02, limit: 0.002}\n')
    if use_source_time:
        data=yaml.safe_load(profile.read_text());data['firmware_position_feedback']['reference_at_motor_time']=True
        if use_source_gain8:data['firmware_position_feedback']['gain']=.8
        if use_source_filter5:data['firmware_position_feedback']['filter']=.005
        if use_source_velocity:data['firmware_position_feedback']['velocity_gain_s']=[0.,0.,0.,.003,0.,0.]
        profile.write_text(yaml.safe_dump(data))
    if use_friction:
        profile.write_text(profile.read_text()+'firmware_position_friction: {amplitudes: [0, 0, .0008, 0, 0, 0], velocity_scale: .005}\n')
    if use_dither:
        profile.write_text(profile.read_text()+yaml.safe_dump(dict(firmware_position_dither=dict(amplitudes=[0.,0.,.00025,0.,0.,0.],frequency=10.,velocity_scale=.005))))
    if use_spatial:
        spatial_config=dict(
            phase_source='reference' if spatial_reference else 'motor',
            amplitudes=[0.,0.,.00075,0.,0.,0.],periods=[.01]*6,phases=[.24]*6,origins=[0.]*6,velocity_scale=.005,filter=.02)
        if spatial_directional:
            spatial_config.update(negative_amplitudes=[0.,0.,.0016,0.,0.,0.],negative_phases=[-.14]*6)
        profile.write_text(profile.read_text()+yaml.safe_dump(dict(firmware_position_spatial=spatial_config)))
    if high_budget:
        config_profile=yaml.safe_load(profile.read_text())
        config_profile['firmware_position_lead_limit']=.035
        config_profile['firmware_position_velocity_lead'].update(limit=.023,rate=.1)
        profile.write_text(yaml.safe_dump(config_profile))
    if fast_extension:
        config_profile=yaml.safe_load(profile.read_text())
        config_profile['firmware_position_velocity_lead'].update(
            limit=.03,fast_horizons=[.05,.07,.07,.07,.05,.05],fast_low_speed=.2,fast_high_speed=.35)
        profile.write_text(yaml.safe_dump(config_profile))
    if start_joint == 'unchanged':
        profile.write_text(profile.read_text() + 'firmware_position_recover_unchanged_mode: true\n')
    if use_axis_scale:
        config_profile=yaml.safe_load(profile.read_text())
        config_profile['firmware_position_velocity_lead']['axis_scale']=[1.,.4,.4,1.,1.,1.]
        if use_cadence35:config_profile['firmware_position_minimum_write_interval']=.0035
        profile.write_text(yaml.safe_dump(config_profile))
    if start_joint == 'cpv_bounded':
        from ament_index_python.packages import get_package_share_directory
        from pathlib import Path
        model = Path(get_package_share_directory('piper_description')) / 'urdf/piper_description.urdf'
        assert model.is_file()
        profile.write_text(profile.read_text() + yaml.safe_dump({
            'firmware_cpv_bounded_hold_adoption': True,
            'firmware_cpv_hold_geometry': {'model_urdf': str(model), 'tool_offset': [0., 0., .15]}}))
    if start_joint == 'cpv_recovery':
        profile.write_text(profile.read_text() + 'firmware_position_recover_cpv_mode: true\n')
    if start_joint == 'bounded':
        profile.write_text(profile.read_text() + 'firmware_position_bounded_hold_adoption: true\n')
    launch_env = os.environ.copy()
    if emulate_driver_echo:
        # Test-only syscall shim: vCAN provides own-socket MSG_CONFIRM but not
        # physical driver echo. Exercise the remaining plugin transactions with
        # a modeled capability, while the other case tests the real rejection.
        # This is injected only into this isolated child, never production code.
        shim = tmp_path / 'modeled_echo.c'
        shim.write_text('''
#define _GNU_SOURCE
#include <dlfcn.h>
#include <ifaddrs.h>
#include <string.h>
int getifaddrs(struct ifaddrs **out) {
  int (*real)(struct ifaddrs **) = dlsym(RTLD_NEXT, "getifaddrs");
  int result = real(out);
  if (result) return result;
  for (struct ifaddrs *p = *out; p; p = p->ifa_next)
    if (p->ifa_name && strcmp(p->ifa_name, "can1") == 0) return result;
  for (struct ifaddrs *p = *out; p; p = p->ifa_next)
    if (p->ifa_name && strcmp(p->ifa_name, "testcan0") == 0) p->ifa_flags |= 1U << 18;
  return result;
}
''')
        library = tmp_path / 'modeled_echo.so'
        subprocess.run(['cc', '-shared', '-fPIC', str(shim), '-ldl', '-o', str(library)], check=True)
        launch_env['LD_PRELOAD'] = str(library)
    bus = socket.socket(socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    bus.setsockopt(socket.SOL_SOCKET, 35, 1)  # SO_TIMESTAMPNS: not emulator scheduling time
    bus.bind(("testcan0",)); bus.setblocking(False)
    stop = threading.Event()
    state = dict(teaching=2, control=1 if start_joint else 0,
                 motion=255 if start_joint == 'unchanged' else (5 if start_joint in ('cpv_recovery','cpv_bounded') else (1 if start_joint else 6)),
                 feedback=True, ack=False, follow=True, foreign=False,
                 moving_until=0., moving_speed=30, reported_motion_override=None)
    q = np.array([.1, .5, -.5, .2, .2, .2])
    offset = np.array([.002, .015, .008, -.002, .001, -.001])
    target = q.copy() if start_joint in ('cpv_recovery','cpv_bounded') else q + offset
    load_error = np.zeros(6)
    frames = []
    timed_frames = []

    def send(identifier, data):
        bus.send(struct.pack("=IB3x8s", identifier, len(data), data))

    emulator_feedback_batches = []

    def firmware():
        last_step = time.monotonic()
        while not stop.is_set():
            while True:
                try: raw, ancillary, _, _ = bus.recvmsg(16, 128)
                except BlockingIOError: break
                identifier, size, data = struct.unpack("=IB3x8s", raw)
                frames.append((identifier, data))
                for level, kind, value in ancillary:
                    if level == socket.SOL_SOCKET and kind == 35:
                        sec, ns = struct.unpack('=qq', value)
                        timed_frames.append((sec + ns * 1e-9, identifier, data))
                if identifier == 0x4AF and size == 1 and data[0] == 1:
                    version = bytearray(88)
                    version[:8], version[60:68] = b"H-V1.2-1", b"S-V1.9-1"
                    for i in range(0, 88, 8): send(0x4AF, version[i:i+8])
                elif identifier == 0x470 and data[0] == 0xFC:
                    # Physical Follower-link initialization clears CAN control
                    # while retaining position mode and enabled motor holding.
                    state['control'] = 0
                elif identifier == 0x151 and data[1] != 255:
                    if not state['foreign'] and (data[1] not in (1, 5) or state['ack']):
                        state['control'], state['motion'] = data[0], data[1]
                elif 0x155 <= identifier <= 0x157:
                    i = (identifier - 0x155) * 2
                    target[i:i+2] = np.array(struct.unpack('>ii', data)) * math.pi / 180000.
                elif 0x181 <= identifier <= 0x186 and size == 7 and data[:3] == b'wpo':
                    i = identifier - 0x181
                    sign = -1 if i in (3, 4) else 1
                    target[i] = sign * struct.unpack('>i', data[3:7])[0] * math.pi / 180000.
            if state['follow'] and state['motion'] in (1, 5):
                elapsed = time.monotonic() - last_step
                fraction = 1. - math.exp(-elapsed / .03) if lead else 1.
                q[:] += (target - (0. if state['motion'] == 5 else offset) - load_error - q) * fraction
            last_step = time.monotonic()
            if state['feedback']:
                encoded = np.rint((q + offset) * 180000 / math.pi).astype(int)
                for i in range(3): send(0x2A5+i, struct.pack('>ii', *encoded[2*i:2*i+2]))
                send(0x2A8, bytes([0, 0, 0, 0, 0, 0, 64, 0]))
                send(0x2A1, bytes([2 if state['teaching'] == 1 else state['control'], 0,
                                   state['motion'] if state['reported_motion_override'] is None else state['reported_motion_override'],
                                   state['teaching'], 0, 0, 0, 0]))
                for i in range(6):
                    speed = state['moving_speed'] if i == 3 and time.monotonic() < state['moving_until'] else 0
                    send(0x251+i, struct.pack('>hhi', speed, 0, round(q[i]*1000)))
                    send(0x261+i, bytes([0, 0, 0, 0, 0, 64, 0, 0]))
                emulator_feedback_batches.append(time.monotonic())
            stop.wait(.003)

    worker = threading.Thread(target=firmware); worker.start()
    log = tmp_path / 'launch.log'
    with log.open('w') as stream:
        process = subprocess.Popen(['ros2', 'launch', 'piper_control', 'control.launch.py',
                                    'backend:=hardware', f'config:={path}', f'max_velocity:={joint_cap}',
                                    f'control_profile:={profile}'], cwd=tmp_path,
                                   stdout=stream, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                                   start_new_session=True, env=launch_env)
    t = Ros2Transport(config['namespace'], node_name='fw_test_client')
    manager = None
    shutdown_requested = False
    entry_observations = []
    def shutdown_launch():
        nonlocal shutdown_requested
        if process.poll() is not None:
            return
        if not shutdown_requested:
            # Let launch deliver one signal to each child; signaling the whole
            # group also lets launch send a duplicate into Python cleanup.
            process.send_signal(signal.SIGINT)
            shutdown_requested = True
        try:
            # Launch itself may escalate a child after ten seconds. Do not
            # race that deadline or abandon the launch tree on TimeoutExpired.
            process.wait(timeout=15.)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait(timeout=5.)
            raise
    try:
        t.ready()
        s = t.read()
        assert s['actuation_mode'] == 'firmware_position'
        assert s['firmware_position_control']['response'] == response
        assert s['firmware_position_control']['speed_percent'] == speed_percent
        assert s['firmware_position_control']['bounded_hold_adoption'] == (start_joint == 'bounded')
        assert not s['firmware_position_control']['bounded_hold_adoption_used']
        assert s['firmware_position_control']['cpv_bounded_hold_adoption'] == (start_joint == 'cpv_bounded')
        assert s['firmware_position_control']['holding_tcp_speed_limit_m_s'] == (.1 if start_joint == 'cpv_bounded' else 0.)
        assert s['firmware_position_control']['lead_limit_rad'] == (.035 if high_budget else .015 if response == 'direct' or integral=='cpvfast' else .005)
        if high_budget:
            assert s['firmware_position_control']['velocity_lead_limit_rad']==(.03 if fast_extension else .023)
            assert s['firmware_position_control']['velocity_lead_rate_rad_s']==.1
        assert s['firmware_position_control']['velocity_lead_axis_scale']==([1.,.4,.4,1.,1.,1.] if use_axis_scale else [1.]*6)
        extension=s['firmware_position_control']['velocity_lead_extension']
        assert extension['enabled']==fast_extension
        if fast_extension:
            assert extension==dict(enabled=True,horizons_s=[.05,.07,.07,.07,.05,.05],low_speed_rad_s=.2,high_speed_rad_s=.35)
        assert s['firmware_position_control']['cpv_extended_diagnostics'] == (integral=='cpvfast')
        schedule=s['firmware_position_control']['velocity_lead_schedule']
        assert schedule['enabled'] == use_schedule
        if use_schedule:
            assert schedule['low_horizons_s']==[.01]*6 and schedule['low_speed_rad_s']==.01 and schedule['high_speed_rad_s']==.04
        assert s['firmware_position_control']['acceleration_feedforward']==dict(scale=.5 if use_acceleration else 0.,filter_s=.02,limit_rad_s2=2.5)
        assert s['firmware_position_control']['reference_acceleration_rad_s2']==[0.]*6
        assert s['firmware_position_control']['position_feedback']==dict(gain=.8 if use_source_gain8 else .3 if use_feedback else 0.,filter_s=.005 if use_source_filter5 else .02,limit_rad=.002)
        assert s['firmware_position_control']['position_feedback_reference_at_motor_time']==use_source_time
        assert s['firmware_position_control']['position_feedback_velocity_gain_s']==([0.,0.,0.,.003,0.,0.] if use_source_velocity else [0.]*6)
        assert s['firmware_position_control']['position_feedback_request_rad']==[0.]*6
        assert s['firmware_position_control']['position_dither']['enabled']==use_dither
        assert s['firmware_position_control']['position_dither_request_rad']==[0.]*6
        assert s['firmware_position_control']['position_friction']['enabled']==use_friction
        assert s['firmware_position_control']['position_friction_request_rad']==[0.]*6
        assert s['firmware_position_control']['position_spatial']['enabled']==use_spatial
        assert s['firmware_position_control']['position_spatial']['phase_source']==('reference' if spatial_reference else 'motor')
        if spatial_directional:
            assert s['firmware_position_control']['position_spatial']['directional_reference']==dict(negative_amplitudes_rad=[0.,0.,.0016,0.,0.,0.],negative_phases_rad=[-.14]*6)
        assert s['firmware_position_control']['position_spatial_request_rad']==[0.]*6
        assert not s['command_ready'] and not s['firmware_position_control']['offset_valid']
        assert s['firmware_position_control']['position_correction_rad'] == [0.] * 6
        assert s['firmware_position_control']['velocity_lead_rad'] == [0.] * 6
        assert s['firmware_position_control']['velocity_lead_horizon_s'] == (.03 if integral=='cpvfast' else .02 if lead else 0.)
        assert not s['freedrive']['available']
        assert not any(actuator_frame(i) for i, _ in frames)
        with pytest.raises(RuntimeError, match='MIT gains are unavailable'):
            t.configure_driver_parameters({'impedance.stiffness': [50.]*6})
        if not emulate_driver_echo:
            with pytest.raises(RuntimeError, match='Driver-level CAN TX echo is required'):
                t.set_enabled(True)
            assert not t.read()['ros2_control']['armed']
            assert not any(position_frame(i) for i, _ in frames)
            return
        # A persistent moving joint rejects before any mode/target writes.
        state['moving_until'] = time.monotonic() + 1.
        state['moving_speed'] = (400 if response == 'cpv' else 300) if bounded else 30
        wait_for(lambda: t.read()['velocities'][3] > .02, log.read_text)
        count = len(frames)
        expected = ('Bounded CPV adoption ' if response=='cpv' else 'Bounded J adoption ')+'joint/coordinate/speed bound: joint=4' if bounded else 'stationary window missing: joint=4'
        with pytest.raises(RuntimeError, match=expected):
            t.set_enabled(True)
        assert not any(actuator_frame(i) for i, _ in frames[count:])
        # A finite pulse is observed until quiet, without resubmitting enable.
        state['moving_speed'] = 30
        state['moving_until'] = time.monotonic() + (2. if bounded else .05)
        if bounded:
            # A new explicit request uses the latest fixed history, including
            # rejected samples until they have left that interval. No service
            # callback waits for a convenient quiet window.
            time.sleep(.16)
        # A previous rejected request and the concurrent launch startup can
        # leave the client between publication generations. Establish a fresh
        # simulated feedback sample before the next, single explicit enable;
        # do not weaken the native 25 ms checks or retry a control request.
        def fresh_simulated_entry():
            sample = t.read()
            return sample if sample['connected'] and sample['feedback_age'] < .01 else False
        entry_observations.append(dict(monotonic=time.monotonic(),sample=wait_for(fresh_simulated_entry,log.read_text)))
        if start_joint:
            count = len(frames)
            state['ack'] = True
            enable_started = time.monotonic()
            t.set_enabled(True)
            if bounded:
                assert time.monotonic() - enable_started < .12
                assert t.read()['firmware_position_control']['bounded_hold_adoption_used']
                assert t.read()['velocities'][3] > .02
                state['moving_until'] = 0.
            assert not any(0x15A <= i <= 0x15F or (i == 0x151 and data[1] == 6)
                           for i, data in frames[count:])
        else:
            # A missing mode acknowledgement still latches and never opens the gate.
            with pytest.raises(RuntimeError, match='acknowledgement missing'):
                t.set_enabled(True)
            wait_for(lambda: t.read()['errors'], log.read_text)
            assert not t.read()['ros2_control']['armed']
            state['ack'] = True
            t.set_enabled(True)
        state['ack'] = True
        s = t.read()
        assert s['firmware_position_control']['coordinate_offset'] == pytest.approx(np.zeros(6) if response == 'cpv' else offset, abs=2e-5)
        assert s['firmware_position_control']['target_coordinate'] == ('motor' if response == 'cpv' else 'firmware_joint')
        assert s['impedance']['applied_revision'] is None
        assert s['positions'] == pytest.approx(q, abs=.00051)
        # The finite moving pulse above delays enable under the hardware lock.
        # Overdue manager cycles must not flood CAN after that transaction.
        time.sleep(.15)
        speed_selectors = [(stamp, data) for stamp, identifier, data in timed_frames
                           if identifier == 0x151 and data[:3] == bytes([1, expected_mode, speed_percent])]
        assert len(speed_selectors) == (2 if response == 'cpv' and not start_joint else 1)
        first_stream = speed_selectors[-1][0]
        assert speed_selectors[0][1][3] == (0xAD if response == 'direct' else 0)
        assert not any(identifier == 0x151 and data[1] == 255
                       for stamp, identifier, data in timed_frames if stamp >= first_stream)
        periodic = [stamp for stamp, identifier, _ in timed_frames
                    if identifier == (0x181 if response == 'cpv' else 0x155) and stamp >= first_stream]
        assert len(periodic) >= 5
        # CPV intentionally repeats the first position after mode selection.
        checked_periodic = periodic[2:] if response == 'cpv' else periodic
        assert s['firmware_position_control']['minimum_write_interval_s']==pytest.approx(.0035 if use_cadence35 else .0045,abs=1e-12)
        assert min(np.diff(checked_periodic)) >= (.003 if use_cadence35 else .004), periodic
        if response == 'cpv':
            mode_index = max(i for i, (identifier, data) in enumerate(frames)
                             if identifier == 0x151 and data[1] == 5)
            before = frames[mode_index-6:mode_index]
            after = frames[mode_index+1:mode_index+13]
            assert [i for i, _ in before] == list(range(0x181, 0x187))
            assert after == before * 2
            for joint, (_, payload) in enumerate(before):
                decoded = struct.unpack('>i', payload[3:7])[0] * math.pi / 180000.
                assert decoded == pytest.approx(q[joint] *
                                               (-1 if joint in (3, 4) else 1), abs=2e-5)
        t.select('joint_trajectory_controller')
        begin = np.array(t.read()['positions']); end = begin.copy(); end[2] += .01
        count = len(frames)
        _, result = t.trajectory(Plan(np.array([0., 1.]), np.array([begin, end])), [.005]*6, .003, 2.)
        if lead:
            wait_for(lambda: t.read()['firmware_position_control']['velocity_lead_rad'][2] > .0001,
                     log.read_text)
            moving = t.read()
            fw = moving['firmware_position_control']
            assert np.array(fw['target_positions']) == pytest.approx(
                np.array(moving['target_positions']) + np.array(fw['coordinate_offset']) +
                np.array(fw['position_correction_rad']) + np.array(fw['velocity_lead_rad']), abs=1e-10)
        if use_dither:
            wait_for(lambda: abs(t.read()['firmware_position_control']['position_dither_request_rad'][2])>.0001,log.read_text)
            ds=t.read()
            assert max(abs(x) for x in ds['firmware_position_control']['position_dither_request_rad'])<=.00025
            assert ds['target_positions'][2]<=end[2]+1e-10
        if use_spatial:
            wait_for(lambda: abs(t.read()['firmware_position_control']['position_spatial_request_rad'][2])>.0001,log.read_text)
            spatial_state=t.read()
            assert spatial_state['target_positions'][2]<=end[2]+1e-10
            assert max(abs(x) for x in spatial_state['firmware_position_control']['position_spatial_request_rad'])<=(.0016 if spatial_directional else .00075)
        if use_friction:
            wait_for(lambda: t.read()['firmware_position_control']['position_friction_request_rad'][2]>.0004, log.read_text)
            moving=t.read()
            assert moving['target_positions'][2]<=end[2]+1e-10
            assert max(abs(x) for x in moving['firmware_position_control']['position_friction_request_rad'])<=.0008
        reference_state = wait_for(
            lambda: (sample if len((sample := t.read())['tracking_reference_history']['records']) >= 2 else False),
            log.read_text)
        reference_history = reference_state['tracking_reference_history']
        assert reference_history['actuation_mode'] == 'firmware_position'
        assert reference_history['reference_space'] == 'nominal_before_actuator_compensation'
        records = reference_history['records']
        assert all(b['sequence'] == a['sequence'] + 1 for a, b in zip(records, records[1:]))
        assert all(b['reference_monotonic_s'] - a['reference_monotonic_s'] >= .0044
                   for a, b in zip(records, records[1:]))
        assert all(begin[2] - 1e-9 <= row['target_positions'][2] <= end[2] + 1e-9
                   for row in records)
        assert all(row['control_cycle']['sample_unix_s'] <= row['reference_unix_s']
                   and len(row['control_cycle']['motor_receive_unix_s']) == 6 for row in records)
        assert t.wait(result).status == 4, log.read_text()
        wait_for(lambda: abs(t.read()['positions'][2] - end[2]) < .0011, log.read_text)
        assert not any(0x15A <= i <= 0x15F for i, _ in frames[count:])
        assert not any(i == 0x151 for i, _ in frames[count:])
        assert t.read()['firmware_position_control']['coordinate_offset'] == s['firmware_position_control']['coordinate_offset']
        if integral and integral not in ('cpvlead','cpvfast'):
            # A persistent inner-servo bias is corrected using motor feedback,
            # without changing nominal target positions or the frozen mapping.
            load_error[1] = .0015
            wait_for(lambda: t.read()['firmware_position_control']['position_correction_rad'][1] > .0008,
                     log.read_text)
            wait_for(lambda: abs(t.read()['positions'][1] - end[1]) < .0006, log.read_text)
            corrected = t.read()
            assert corrected['target_positions'] == pytest.approx(end, abs=1e-8)
            assert corrected['firmware_position_control']['coordinate_offset'] == s['firmware_position_control']['coordinate_offset']
            assert max(abs(x) for x in corrected['firmware_position_control']['position_correction_rad']) <= .003
        if use_feedback:
            load_error[1]=.0015
            wait_for(lambda: t.read()['firmware_position_control']['position_feedback_request_rad'][1]>.0002,
                     log.read_text)
            corrected=t.read()
            assert corrected['target_positions']==pytest.approx(end,abs=1e-8)
            assert corrected['firmware_position_control']['coordinate_offset']==s['firmware_position_control']['coordinate_offset']
            assert max(abs(x) for x in corrected['firmware_position_control']['position_feedback_request_rad'])<=.002
            assert max(abs(x) for x in corrected['firmware_position_control']['velocity_lead_rad'])<=.009
        if use_friction or use_spatial or use_dither:
            # Reverse under the same controller, then stop during the response.
            begin=np.array(t.read()['positions']); end=begin.copy();end[2]-=.01
            _, result=t.trajectory(Plan(np.array([0.,1.]),np.array([begin,end])),[.005]*6,.003,2.)
            if use_friction:wait_for(lambda: t.read()['firmware_position_control']['position_friction_request_rad'][2]<-.0004,log.read_text)
            elif use_spatial:wait_for(lambda: abs(t.read()['firmware_position_control']['position_spatial_request_rad'][2])>.0001,log.read_text)
            else:wait_for(lambda: abs(t.read()['firmware_position_control']['position_dither_request_rad'][2])>.0001,log.read_text)
        held_target = t.read()['firmware_position_control']['target_positions']
        t.hold()
        wait_for(lambda: not t.read()['ros2_control']['claimed'], log.read_text)
        time.sleep(.05); count = len(frames); time.sleep(.25)
        assert t.read()['firmware_position_control']['latched']
        if use_friction or use_spatial or use_dither or use_feedback:
            # Motion or active feedback can update the actuator target between
            # a ROS snapshot and the stop RPC. The retained target must match
            # the last actual CAN command, including its position encoding.
            wire_target=[]
            for joint in range(6):
                sent=[data for identifier,data in frames[:count]
                      if identifier==0x181+joint and data[:3]==b'wpo']
                assert sent, 'Missing final CPV position command'
                value=struct.unpack('>i',sent[-1][3:7])[0]*math.pi/180000.
                wire_target.append(value*(-1 if joint in (3,4) else 1))
            assert t.read()['firmware_position_control']['target_positions']==pytest.approx(wire_target,abs=2e-5)
        else:
            assert t.read()['firmware_position_control']['target_positions'] == pytest.approx(held_target, abs=.0001)
        assert t.read()['firmware_position_control']['position_correction_rad'] == [0.] * 6
        assert t.read()['firmware_position_control']['velocity_lead_rad'] == [0.] * 6
        assert t.read()['firmware_position_control']['position_feedback_request_rad'] == [0.] * 6
        assert t.read()['firmware_position_control']['position_friction_request_rad'] == [0.] * 6
        assert t.read()['firmware_position_control']['position_spatial_request_rad'] == [0.] * 6
        assert t.read()['firmware_position_control']['position_dither_request_rad'] == [0.] * 6
        assert not any(actuator_frame(i) for i, _ in frames[count:])
        with pytest.raises(RuntimeError): t.select('forward_position_controller')
        reentry_frames=len(frames)
        before_reentry=t.read()['firmware_position_control']['target_positions']
        t.set_enabled(True)
        if start_joint=='cpv_bounded':
            assert not any(i==0x151 for i,_ in frames[reentry_frames:])
            assert t.read()['firmware_position_control']['target_positions']==pytest.approx(before_reentry,abs=1e-12)
        t.select('forward_position_controller')
        # A stalled controller loop must not refresh an expired stream on return.
        manager = int(re.search(r'\[ros2_control_node-\d+\]: process started with pid \[(\d+)\]', log.read_text())[1])
        os.kill(manager, signal.SIGSTOP); time.sleep(.3)
        count = len(frames); os.kill(manager, signal.SIGCONT)
        wait_for(lambda: t.read()['firmware_position_control']['latched'] and
                 not t.read()['ros2_control']['armed'] and t.read()['connected'], log.read_text)
        # Depending on RX scheduling, stale hardware feedback can close the
        # gate before the command-timeout check. Both must retain the target.
        assert any(word in ' '.join(t.read()['errors']) for word in ('feedback', 'timed out'))
        assert not any(position_frame(i) for i, _ in frames[count:])
        wait_for(lambda: not t.read()['ros2_control']['claimed'], log.read_text)
        if bounded:
            # The stalled read loop has no usable recent hold window. Collect
            # a new fixed interval while released before explicit recovery.
            time.sleep(.16)
        t.set_enabled(True); t.select('forward_position_controller')
        state['follow'] = False
        stalled = t.read()
        bad = np.array(stalled['positions'])
        bad[2] += stalled['firmware_position_control']['lead_limit_rad'] + .01
        t.position(bad)
        wait_for(lambda: bool(t.read()['errors']), log.read_text)
        assert 'lead bound' in t.read()['errors'][0]
        assert 'snapshot=' in t.read()['errors'][0]
        assert not t.read()['ros2_control']['armed']
        state['follow'] = True
        wait_for(lambda: not t.read()['ros2_control']['claimed'], log.read_text)
        if bounded and lead:
            # The modeled 30 ms inner servo was intentionally prevented from
            # following. Let it reach the retained target before collecting
            # the fixed 120 ms holding history; that history must not include
            # the real settling transient after follow is restored.
            wait_for(lambda: np.max(np.abs(q - target +
                     (0. if response == 'cpv' else offset) + load_error)) < .00001,
                     log.read_text)
        if bounded: time.sleep(.16)
        t.set_enabled(True)
        recovered_at = time.monotonic()
        def newly_recovered():
            # Native JSON has no application timestamp. Snapshot the transport's
            # receive generation and immutable published dictionary together.
            with t._data_lock:
                data, received = t._data, t._received
            return (received > recovered_at and data.get('connected') and
                    time.monotonic()-received+data.get('feedback_age',1.) < .2 and
                    data['firmware_position_control']['ready'] and
                    data['ros2_control']['armed'] and not data['errors'])
        wait_for(newly_recovered, log.read_text)
        # An unexplained sentinel from firmware is still a fault. Target-only
        # streaming must not reassert mode and erase external mode evidence.
        # Keep the injected status independent of queued initialization frames
        # in the emulator; those frames must not erase the test stimulus.
        state['reported_motion_override'] = 255
        wait_for(lambda: bool(t.read()['errors']), log.read_text)
        count = len(frames); time.sleep(.05)
        assert not any(i == 0x151 or position_frame(i) for i, _ in frames[count:])
        assert not t.read()['ros2_control']['armed']
        state['reported_motion_override'] = None
        state['motion'] = expected_mode
        time.sleep(.16 if bounded else .06); t.set_enabled(True)
        state.update(control=2, foreign=True)
        wait_for(lambda: bool(t.read()['errors']), log.read_text)
        count = len(frames)
        with pytest.raises(RuntimeError, match='foreign control'): t.set_enabled(True)
        time.sleep(.05)
        assert not any(actuator_frame(i) for i, _ in frames[count:])
        state.update(control=1, motion=expected_mode, foreign=False)
        time.sleep(.16 if bounded else .06); t.set_enabled(True)
        state['teaching'] = 1
        wait_for(lambda: t.read()['physical_teach']['active'], log.read_text)
        count = len(frames); time.sleep(.1)
        assert not any(actuator_frame(i) for i, _ in frames[count:])
        state.update(teaching=2, control=2)
        wait_for(lambda: not t.read()['physical_teach']['active'], log.read_text)
        t.set_enabled(True); t.hold()
        count = len(frames)
        shutdown_launch()
        assert process.returncode == 0, log.read_text()
        assert not any(0x15A <= i <= 0x15F for i, _ in frames[count:])
    except BaseException:
        (tmp_path / 'failure.json').write_text(json.dumps(dict(
            state=state, hardware=t.read(), entry_observations=entry_observations,
            frames=[(i, data.hex()) for i, data in frames[-300:]]), indent=2))
        raise
    finally:
        if manager:
            try: os.kill(manager, signal.SIGCONT)
            except ProcessLookupError: pass
        try:
            shutdown_launch()
        finally:
            try: t.close()
            finally:
                stop.set(); worker.join(); bus.close()
                (tmp_path/'emulator-feedback-batches.json').write_text(json.dumps(emulator_feedback_batches))
