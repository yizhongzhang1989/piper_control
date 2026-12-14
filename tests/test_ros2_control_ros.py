"""Real controller_manager/plugin/actions in an isolated DDS domain, simulation only."""

import json
import os
from pathlib import Path
import re
import signal
import socket
import subprocess
import time
import urllib.request
import uuid

import numpy as np
import pytest

pytestmark = pytest.mark.skipif(os.environ.get("PIPER_TEST_ROS2_CONTROL") != "1",
                                reason="Explicit isolated ros2_control integration run required")


def wait_for(check, evidence=lambda: "condition timed out", timeout=10.):
    until = time.monotonic() + timeout
    while time.monotonic() < until:
        try:
            value = check()
            if value:
                return value
        except (RuntimeError, ValueError, OSError):
            pass
        time.sleep(.02)
    pytest.fail(evidence())


def alive(pid):
    path = Path(f"/proc/{pid}/stat")
    return path.exists() and path.read_text().split(") ", 1)[1][0] != "Z"


def run_rejection_launch(args, *, timeout, capture_output=True, **kwargs):
    """Keep timed-out simulation launch descendants out of later DDS tests."""
    assert kwargs.get('start_new_session') is True
    assert capture_output
    with subprocess.Popen(args, stdout=subprocess.PIPE, stderr=subprocess.PIPE, **kwargs) as process:
        try:
            stdout, stderr = process.communicate(timeout=timeout)
        except subprocess.TimeoutExpired:
            try:
                os.killpg(process.pid, signal.SIGINT)
            except ProcessLookupError:
                pass
            try:
                process.communicate(timeout=3.)
            except subprocess.TimeoutExpired:
                pass
            finally:
                try:
                    os.killpg(process.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
                process.communicate()
            raise
        return subprocess.CompletedProcess(args, process.returncode, stdout, stderr)


def test_rejection_launch_timeout_cleans_child_process(tmp_path):
    import sys
    child_pid = tmp_path / 'simulation-child.pid'
    script = ('import subprocess,sys,time,pathlib; '
              'p=subprocess.Popen([sys.executable,"-c","import time;time.sleep(60)"]); '
              'pathlib.Path(sys.argv[1]).write_text(str(p.pid)); time.sleep(60)')
    with pytest.raises(subprocess.TimeoutExpired):
        run_rejection_launch([sys.executable, '-c', script, str(child_pid)],
                             timeout=1., text=True, start_new_session=True)
    assert child_pid.is_file()
    wait_for(lambda: not alive(int(child_pid.read_text())))


@pytest.fixture
def runtime(tmp_path, request):
    assert os.environ.get("ROS_LOCALHOST_ONLY") == "1"
    assert int(os.environ["ROS_DOMAIN_ID"]) not in (0, 42)
    from piper_control.ros2_runtime import Ros2Transport
    from robot_application_toolkit.ros_state import RosRobotClient

    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        port = sock.getsockname()[1]
    namespace = "/piper_test_" + uuid.uuid4().hex[:8]
    extra = []
    if hasattr(request, "param"):
        if isinstance(request.param, dict):
            import yaml
            profile = tmp_path / 'test-profile.yaml'
            settings = dict(request.param)
            launch_max_velocity = settings.pop('_launch_max_velocity', None)
            if settings.pop('_reference_dynamics',False):settings['reference_dynamics']=reference_dynamics_configuration()
            if launch_max_velocity is not None:
                extra.append(f'max_velocity:={launch_max_velocity}')
            profile.write_text(yaml.safe_dump(settings))
            extra.append(f'control_profile:={profile}')
        else:
            _, _, file, _ = request.getfixturevalue(request.param)
            extra.append(f"kinematic_calibration:={file}")
    log = tmp_path / "launch.log"
    with log.open("w") as stream:
        process = subprocess.Popen(["ros2", "launch", "piper_control", "control.launch.py",
                                    "backend:=sim", f"namespace:={namespace}", f"dashboard_port:={port}", *extra],
                                   cwd=tmp_path, stdin=subprocess.DEVNULL, stdout=stream, stderr=subprocess.STDOUT,
                                   env=dict(os.environ, XDG_STATE_HOME=str(tmp_path / "state")),
                                   start_new_session=True)
    transport = client = None
    def evidence():
        return log.read_text()
    def close():
        if process.poll() is None:
            os.killpg(process.pid, signal.SIGINT)
            try:
                process.wait(timeout=12)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait(timeout=3)
                pytest.fail("Launch did not shut down cleanly\n" + evidence())
        children = [int(x) for x in re.findall(r"process started with pid \[(\d+)\]", evidence())]
        assert not any(alive(pid) for pid in children), evidence()
    try:
        transport = Ros2Transport(namespace, node_name="integration_test")
        client = RosRobotClient(namespace=namespace, timeout=5.)
        transport.ready()
        wait_for(lambda: client.state().get("connected"), evidence)
        yield transport, client, port, process, log, close
    finally:
        try:
            close()
        finally:
            if client is not None:
                client.close()
            if transport is not None:
                transport.close()


def controllers(transport):
    return {c.name: c.state for c in transport.call(transport.list_client, transport._List.Request()).controller}


def action_goal(transport, target, duration=1.):
    from trajectory_msgs.msg import JointTrajectoryPoint
    from builtin_interfaces.msg import Duration
    goal = transport._Action.Goal()
    goal.trajectory.joint_names = [f"joint{i}" for i in range(1, 7)]
    ns = round(duration * 1e9)
    goal.trajectory.points = [JointTrajectoryPoint(positions=list(target),
                               time_from_start=Duration(sec=ns // 10**9, nanosec=ns % 10**9))]
    assert transport.action.wait_for_server(timeout_sec=3.)
    handle = transport.wait(transport.action.send_goal_async(goal))
    assert handle.accepted
    return handle


def test_hardware_plugin_configuration_failure_has_nonzero_launch_exit(tmp_path):
    assert os.environ.get("ROS_LOCALHOST_ONLY") == "1"
    assert int(os.environ["ROS_DOMAIN_ID"]) not in (0, 42)
    profile = tmp_path / "invalid-profile.yaml"
    profile.write_text("kp: [0, 0, 0, 0, 0, 0]\n")
    result = run_rejection_launch(["ros2", "launch", "piper_control", "control.launch.py",
                             "backend:=sim", "namespace:=/bad_" + uuid.uuid4().hex[:8],
                             f"control_profile:={profile}"], cwd=tmp_path, stdin=subprocess.DEVNULL,
                            capture_output=True, text=True, timeout=15., start_new_session=True)
    output = result.stdout + result.stderr
    assert result.returncode != 0, output
    assert "Position holding requires finite positive gains" in output
    children = [int(x) for x in re.findall(r"process started with pid \[(\d+)\]", output)]
    assert not any(alive(pid) for pid in children), output


@pytest.mark.parametrize("field,scale,limit,error", [
    ("velocity_feedforward_scale", -0.1, 0.1, "Velocity feedforward requires scale"),
    ("velocity_feedforward_scale", 1.1, 0.1, "Velocity feedforward requires scale"),
    ("velocity_feedforward_scale", 0.5, 0.0, "Velocity feedforward requires scale"),
    ("velocity_feedforward_joint_scale", [1.] * 5, .1, "Velocity feedforward joint scale"),
    ("velocity_feedforward_joint_scale", [1., 1., 1., -.1, 1., 1.], .1, "Velocity feedforward joint scale"),
    ("velocity_feedforward_joint_scale", [1., 1., 1., 1.1, 1., 1.], .1, "Velocity feedforward joint scale"),
    ("velocity_feedforward_joint_scale", "[1, 1, 1, .nan, 1, 1]", .1, "Velocity feedforward joint scale"),
    ("actuation_mode", "firmware_position\nvelocity_feedforward_joint_scale: [1, 1, 1, 0, 1, 1]", .1, "Firmware position requires"),
    ("zero_velocity_bias_scale", -0.1, 0.1, "Invalid zero velocity bias scale"),
    ("zero_velocity_bias_scale", 1.1, 0.1, "Invalid zero velocity bias scale"),
    ("position_quantization_compensation_scale", -0.1, 0.1, "Position quantization compensation requires scale"),
    ("position_quantization_compensation_scale", 1.1, 0.1, "Position quantization compensation requires scale"),
    ("position_quantization_compensation_scale", ".nan", 0.1, "Position quantization compensation requires scale"),
    ("position_quantization_compensation_scale", 0.5, 0.0, "Position quantization compensation requires scale"),
    ("position_quantization_compensation_scale", "1\nposition_quantization_compensation_axes: [false, false, true]", .1, "Position quantization axes"),
    ("position_quantization_compensation_scale", "0\nposition_quantization_compensation_axes: [false, false, false, true, false, false]", .1, "Position quantization axes"),
    ("position_quantization_compensation_scale", "1\nposition_quantization_compensation_axes: [false, false, false, false, false, false]", .1, "Position quantization axes"),
    ("stiffness_limits", [751., 500., 500., 500., 500., 500.], .1, "stiffness limits"),
    ("stiffness_limits", [750., 500., 500., 501., 500., 500.], .1, "stiffness limits"),
    ("stiffness_limits", [0., 500., 500., 500., 500., 500.], .1, "stiffness limits"),
    ("stiffness_limits", [500.] * 5, .1, "six values"),
    ("kp", [600., 100., 100., 30., 10., 10.], .1, "finite positive gains within native bounds"),
    ("actuation_mode", "unsupported", .1, "actuation_mode must be"),
    ("actuation_mode", "firmware_position\nfirmware_position_response: cpv\nfirmware_speed_percent: 5", 0.1, "Experimental CPV requires"),
    ("actuation_mode", "firmware_position\nfirmware_position_response: cpv\nfirmware_speed_percent: 1", 0.11, "Experimental CPV requires"),
    ("actuation_mode", "firmware_position\nfirmware_position_response: cpv\nfirmware_speed_percent: 1\nfirmware_position_lead_limit: .006", 0.1, "Experimental CPV requires"),
    ("actuation_mode", "firmware_position\nfirmware_position_response: cpv\nfirmware_speed_percent: 1\nfirmware_position_integral: {gain: 1}", 0.1, "Experimental CPV requires"),
    ("actuation_mode", "firmware_position\nfirmware_position_response: cpv\nfirmware_position_bounded_hold_adoption: true", .1, "Bounded J adoption requires"),
    ("firmware_position_recover_cpv_mode", "true", .1, "CPV recovery requires"),
    ("firmware_cpv_bounded_hold_adoption", "true", .1, "Bounded CPV adoption requires"),
    ("firmware_cpv_extended_diagnostics", "true", .1, "Extended CPV diagnostics requires"),
    ("actuation_mode", "firmware_position\nfirmware_position_response: cpv\nfirmware_cpv_extended_diagnostics: true", .3, "Extended CPV diagnostics requires"),
    ("actuation_mode", "firmware_position\nfirmware_position_response: cpv\nfirmware_speed_percent: 1\nfirmware_position_velocity_lead: {horizon: .021, limit: .003, rate: .05}", .1, "Experimental CPV requires"),
    ("actuation_mode", "firmware_position\nfirmware_position_response: cpv\nfirmware_speed_percent: 1\nfirmware_position_velocity_lead: {horizon: .02, limit: .004, rate: .05}", .1, "Experimental CPV requires"),
    ("actuation_mode", "firmware_position\nfirmware_position_response: cpv\nfirmware_speed_percent: 1\nfirmware_position_velocity_lead: {horizon: .02, limit: .003, rate: .051}", .1, "Experimental CPV requires"),
    ("actuation_mode", "firmware_position\nfirmware_position_response: cpv\nfirmware_speed_percent: 1\nfirmware_cpv_bounded_hold_adoption: true", .1, "Bounded CPV adoption requires explicit holding geometry"),
    ("firmware_position_response", "unsupported", .1, "firmware_position_response must be"),
    ("firmware_position_lead_limit", .021, .1, "firmware_position_lead_limit exceeds"),
    ("firmware_position_integral", "{gain: 1}", .1, "Invalid bounded firmware position integral"),
    ("firmware_position_velocity_lead", "{horizon: 0.02}", .1, "Invalid bounded firmware position velocity lead"),
    ("actuation_mode", "firmware_position\nfirmware_position_velocity_lead: {horizon: 0.051}", .1, "Invalid bounded firmware position velocity lead"),
    ("actuation_mode", "firmware_position\nfirmware_position_velocity_lead: {limit: 0.016}", .1, "Invalid bounded firmware position velocity lead"),
    ("actuation_mode", "firmware_position\nfirmware_position_velocity_lead: {rate: .nan}", .1, "Invalid bounded firmware position velocity lead"),
    ("actuation_mode", "firmware_position\nfirmware_position_response: direct\nfirmware_position_velocity_lead: {horizon: 0.02}", .1, "Invalid bounded firmware position velocity lead"),
    ("firmware_position_recover_unchanged_mode", "true", .1, "Unchanged-mode recovery requires"),
    ("firmware_position_bounded_hold_adoption", "true", .1, "Bounded J adoption requires"),
    ("actuation_mode", "firmware_position\nfirmware_position_response: direct\nfirmware_position_bounded_hold_adoption: true", .1, "Bounded J adoption requires"),
    ("actuation_mode", "firmware_position\nfirmware_position_response: direct\nfirmware_position_recover_unchanged_mode: true", .1, "Unchanged-mode recovery requires"),
    ("actuation_mode", "firmware_position\nfirmware_position_integral: {gain: 6}", .1, "Invalid bounded firmware position integral"),
    ("actuation_mode", "firmware_position\nfirmware_position_integral: {limit: 0.004}", .1, "Invalid bounded firmware position integral"),
    ("actuation_mode", "firmware_position\nfirmware_position_integral: {rate: 0.006}", .1, "Invalid bounded firmware position integral"),
    ("actuation_mode", "firmware_position\nfirmware_position_integral: {deadband: -0.001}", .1, "Invalid bounded firmware position integral"),
    ("firmware_speed_percent", 21, .1, "firmware_speed_percent must be"),
    ("actuation_mode", "firmware_position\nfirmware_position_response: direct\nfirmware_speed_percent: 6", .1, "firmware_speed_percent must be"),
    ("actuation_mode", "firmware_position\nfirmware_position_response: direct", .31, "Firmware position requires"),
    ("actuation_mode", "firmware_position", .61, "Firmware position requires"),
    ("actuation_mode", "firmware_position\nvelocity_feedforward_scale: 1.0", .1, "Firmware position requires"),

])
def test_feedforward_rejects_invalid_configuration(tmp_path, field, scale, limit, error):
    assert os.environ.get("ROS_LOCALHOST_ONLY") == "1"
    assert int(os.environ["ROS_DOMAIN_ID"]) not in (0, 42)
    profile = tmp_path / "invalid-feedforward.yaml"
    profile.write_text(f"{field}: {scale}\n")
    result = run_rejection_launch([
        "ros2", "launch", "piper_control", "control.launch.py", "backend:=sim",
        "namespace:=/bad_ff_" + uuid.uuid4().hex[:8], f"control_profile:={profile}",
        f"max_velocity:={limit}",
    ], cwd=tmp_path, stdin=subprocess.DEVNULL, capture_output=True, text=True,
        timeout=15., start_new_session=True)
    output = result.stdout + result.stderr
    assert result.returncode != 0, output
    assert error in output
    children = [int(x) for x in re.findall(r"process started with pid \[(\d+)\]", output)]
    assert not any(alive(pid) for pid in children), output


@pytest.mark.parametrize("field,value,limit", [
    ("stiffness", -1., .1), ("stiffness", 3001., .1),
    ("stiffness", float('nan'), .1), ("filter_time", 0., .1),
    ("force_limit", 6., .1), ("torque_limit", [2.]*6, .1),
    ("tool_offset", [0., 0.], .1), ("stiffness", 500., 0.),
    ("damping", -1., .1), ("damping", 51., .1), ("damping", float('nan'), .1),
    ("damping_source", "unknown", .1), ("velocity_filter_time", 0., .1),
    ("source_time_zero_gain", True, .1), ("source_time_error_damping", True, .1),
    ("velocity_filter_time", .101, .1), ("velocity_filter_time", float('nan'), .1),
    ("reference_hold_delay", -.1, .1), ("reference_hold_delay", .049, .1),
    ("reference_hold_delay", 1.001, .1), ("reference_hold_delay", float('nan'), .1),
])
def test_cartesian_feedback_invalid_profile_does_not_activate(tmp_path, field, value, limit):
    import yaml
    from piper_control.model import RobotModel
    assert os.environ.get("ROS_LOCALHOST_ONLY") == "1"
    assert int(os.environ["ROS_DOMAIN_ID"]) not in (0, 42)
    config = dict(stiffness=500., tool_offset=[0., 0., .15], model_urdf=str(RobotModel().urdf_path))
    if field.startswith('source_time_'):
        config['reference_at_motor_time'] = True
        if field == 'source_time_zero_gain': config['stiffness'] = 0.
        else: config['damping_source'] = 'filtered_error'
    else: config[field] = value
    profile = tmp_path / "invalid-cartesian.yaml"
    profile.write_text(yaml.safe_dump(dict(cartesian_position_feedback=config)))
    result = run_rejection_launch([
        "ros2", "launch", "piper_control", "control.launch.py", "backend:=sim",
        "namespace:=/bad_cart_" + uuid.uuid4().hex[:8], f"control_profile:={profile}",
        f"max_velocity:={limit}",
    ], cwd=tmp_path, stdin=subprocess.DEVNULL, capture_output=True, text=True,
        timeout=15., start_new_session=True)
    output = result.stdout + result.stderr
    assert result.returncode != 0, output
    assert "Cartesian" in output, output
    children = [int(x) for x in re.findall(r"process started with pid \[(\d+)\]", output)]
    assert not any(alive(pid) for pid in children), output


def assert_control_cycle_history(sample):
    """Validate actual published JSON and its immutable per-write read snapshot."""
    snapshot = sample['tracking_snapshot']
    records = sample['tracking_reference_history']['records']
    assert records and records[-1]['sequence'] == snapshot['sequence']
    cycle = records[-1]['control_cycle']
    assert cycle['schema_version'] == 1
    for key in ['sample_unix_s', 'motor_receive_unix_s', 'positions', 'velocities']:
        assert cycle[key] == snapshot[key]
    for record in records:
        c = record['control_cycle']
        assert 0 < c['epoch_first_sequence'] <= record['sequence']
        assert 0 < c['period_s'] < .1
        assert 0 < c['sample_unix_s'] <= record['reference_unix_s']
        assert all(0 < stamp <= c['sample_unix_s'] + .001 for stamp in c['motor_receive_unix_s'])
        for key in ['positions', 'velocities', 'position_integral_torque_nm',
                    'velocity_lead_torque_nm', 'motion_spatial_torque_nm', 'cartesian_torque_nm']:
            assert len(c[key]) == 6 and np.isfinite(c[key]).all()
    if snapshot['active']:
        assert cycle['position_integral_torque_nm'] == sample['position_integral_torque']
        assert cycle['velocity_lead_torque_nm'] == sample['velocity_lead_torque']
        assert cycle['cartesian_torque_nm'] == sample['cartesian_position_feedback']['torque_nm']


def test_standard_interfaces_resources_actions_and_cancel(runtime):
    t, client, _, _, log, _ = runtime
    initial = client.state()
    assert initial["connected"] and not initial["enabled"], initial
    timing = t.read()['feedback_timing']
    assert timing['clock'] == 'unix' and timing['source'] == 'simulated_sample'
    assert timing['motor_receive_unix_s'] == [timing['sample_unix_s']] * 6
    assert not t.read()['tracking_snapshot']['active']
    assert controllers(t) == {"joint_trajectory_controller": "inactive", "forward_position_controller": "inactive",
                              "joint_state_broadcaster": "active"}
    from sensor_msgs.msg import JointState
    from geometry_msgs.msg import PoseStamped
    measured = []
    poses = []
    t.node.create_subscription(JointState, "joint_states", measured.append, 10, callback_group=t.group)
    t.node.create_subscription(PoseStamped, "tcp_pose", poses.append, 10, callback_group=t.group)
    wait_for(lambda: measured, log.read_text)
    wait_for(lambda: poses, log.read_text)
    assert poses[-1].header.frame_id == t.namespace.strip("/") + "/base_link"
    assert set(measured[-1].name) == {f"joint{i}" for i in range(1, 7)}
    with pytest.raises(RuntimeError, match="rejected"):
        t.select("forward_position_controller")  # Loading/activation must not auto-enable.
    t.set_enabled(True)
    t.select("forward_position_controller")
    target = np.asarray(t.read()["positions"])
    target[0] += .08
    t.position(target)
    wait_for(lambda: np.max(np.abs(np.asarray(t.read()["positions"]) - target)) < .002, log.read_text)
    assert controllers(t)["joint_trajectory_controller"] == "inactive"
    t.select("joint_trajectory_controller")
    target[0] -= .04
    result = t.wait(action_goal(t, target).get_result_async())
    assert result.status == 4 and result.result.error_code == 0
    target[0] += .3
    handle = action_goal(t, target, duration=4.)
    time.sleep(.15)
    sample = t.read()
    snapshot = sample['tracking_snapshot']
    assert snapshot['active'] and snapshot['sequence'] > 0
    assert snapshot['motor_receive_unix_s'] == [snapshot['sample_unix_s']] * 6
    assert 0 < snapshot['sample_unix_s'] <= snapshot['reference_unix_s']
    assert snapshot['reference_unix_s'] <= sample['feedback_timing']['published_unix_s'] <= time.time() + .001
    assert len(snapshot['positions']) == len(snapshot['target_positions']) == 6
    assert snapshot['target_velocities'][0] > 0.
    assert_control_cycle_history(sample)
    previous = {x['sequence']: x for x in sample['tracking_reference_history']['records']}
    wait_for(lambda: t.read()['tracking_snapshot']['sequence'] > snapshot['sequence'], log.read_text)
    later = t.read()
    overlap = [x for x in later['tracking_reference_history']['records'] if x['sequence'] in previous]
    assert overlap and all(x == previous[x['sequence']] for x in overlap)
    assert t.wait(handle.cancel_goal_async()).goals_canceling
    result = t.wait(handle.get_result_async())
    assert result.status == 5
    t.hold()
    wait_for(lambda: not t.read()["ros2_control"]["claimed"], log.read_text)
    assert not t.read()['tracking_snapshot']['active']
    assert not t.node.count_publishers(t.namespace + "/command/mit")
    # The fixture closes the transport executor before destroying its node.
    # Destroying these subscriptions while that executor spins races its
    # wait-set handlers in rclpy (InvalidHandle).


def test_acceleration_limited_reference_runs_through_standard_action(runtime):
    from piper_control.model import RobotModel
    from robot_application_toolkit.motion_planning import Planner
    t, _, _, _, log, _ = runtime
    start = np.array(t.read()['positions']); goal = start.copy(); goal[0] += .04
    plan = Planner(RobotModel(), max_velocity=.1, max_acceleration=.05).movej(start, goal)
    assert plan.duration > 2.
    assert max(plan.acceleration_peaks()) <= .050001
    t.set_enabled(True); t.select('joint_trajectory_controller')
    _, result = t.trajectory(plan, [.01]*6, .003, 2.)
    assert t.wait(result).status == 4, log.read_text()
    wait_for(lambda: np.max(np.abs(np.array(t.read()['positions'])-goal)) < .003, log.read_text)
    t.hold()
    wait_for(lambda: not t.read()['ros2_control']['claimed'], log.read_text)


def test_s_curve_cartesian_reference_runs_through_standard_action(runtime):
    from piper_control.model import RobotModel, pose_from_matrix
    from robot_application_toolkit.motion_planning import Planner
    t, _, _, _, log, _ = runtime
    model = RobotModel()
    planner = Planner(model, max_velocity=1., max_acceleration=2.)
    start = np.array([.3, .9, -1.2, .2, -.5, .4])
    t.set_enabled(True); t.select('joint_trajectory_controller')
    _, result = t.trajectory(planner.movej(t.read()['positions'], start), [.01]*6, .003, 2.)
    assert t.wait(result).status == 4, log.read_text()
    end = model.forward(start); end[:3, 3] += [.02, 0, 0]
    plan = planner.cartesian(start, pose_from_matrix(end), speed=.03, time_profile='s_curve')
    assert plan.timing['cartesian_time_profile'] == 's_curve'
    _, result = t.trajectory(plan, [.01]*6, .003, 2.)
    assert t.wait(result).status == 4, log.read_text()
    wait_for(lambda: np.linalg.norm(model.forward(t.read()['positions'])[:3, 3]-end[:3, 3]) < .001,
             log.read_text)
    t.hold()
    wait_for(lambda: not t.read()['ros2_control']['claimed'], log.read_text)


def test_standard_trajectory_topic_tracks_and_does_not_replay_after_stop(runtime):
    from builtin_interfaces.msg import Duration
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
    t, _, _, _, log, _ = runtime
    t.set_enabled(True); t.select('joint_trajectory_controller')
    publisher = t.node.create_publisher(JointTrajectory, 'joint_trajectory_controller/joint_trajectory', 1)
    wait_for(lambda: publisher.get_subscription_count() > 0, log.read_text)
    q = list(t.read()['positions']); q[1] += .04
    command = JointTrajectory(joint_names=[f'joint{i}' for i in range(1, 7)], points=[
        JointTrajectoryPoint(positions=q, time_from_start=Duration(sec=1))])
    publisher.publish(command)
    wait_for(lambda: max(abs(a-b) for a, b in zip(t.read()['positions'], q)) < .003, log.read_text)
    t.hold()
    held = list(t.read()['positions'])
    command.points[0].positions[1] += .1
    publisher.publish(command)  # A late command after stop must not replay.
    time.sleep(.1)
    t.set_enabled(True); t.select('joint_trajectory_controller')
    time.sleep(.3)
    assert max(abs(a-b) for a, b in zip(t.read()['positions'], held)) < .003
    t.hold(); t.node.destroy_publisher(publisher)


def test_physical_button_cancels_and_drops_old_commands(runtime):
    t, client, _, _, log, _ = runtime
    from std_srvs.srv import SetBool
    button = t.node.create_client(SetBool, "hardware/simulate_physical_teach", callback_group=t.group)
    client.acquire_control("button-test", ttl_s=30.)
    client.enable()
    target = list(client.state()["positions"])
    target[0] += .3
    motion = client.movej(target, duration=4.)
    time.sleep(.1)
    assert t.call(button, SetBool.Request(data=True)).success
    wait_for(lambda: client.motion(motion["id"])["status"] == "aborted", log.read_text)
    wait_for(lambda: controllers(t)["joint_trajectory_controller"] == "inactive", log.read_text)
    assert not t.read()["command_ready"]
    # The application status topic is asynchronous to the motion RPC and manager.
    wait_for(lambda: not client.state()["control_lease"]["active"], log.read_text, timeout=1.)
    assert not t.call(t.enable_client, SetBool.Request(data=True)).success
    t.position(target)  # Queued pre-recovery target must not survive activation.
    assert t.call(button, SetBool.Request(data=False)).success
    wait_for(lambda: not client.state()["physical_teach"]["active"], log.read_text)
    held = np.asarray(t.read()["positions"])
    time.sleep(.25)
    assert np.max(np.abs(np.asarray(t.read()["positions"]) - held)) < .002
    client.acquire_control("new-button-session", ttl_s=30.)
    client.enable()
    t.select("forward_position_controller")
    time.sleep(.2)
    assert np.max(np.abs(np.asarray(t.read()["positions"]) - held)) < .002
    # Software freedrive still works after a full physical-button session.
    client.freedrive(True)
    wait_for(lambda: t.read()["freedrive"]["active"], log.read_text)
    client.freedrive(False)
    target = held.tolist(); target[0] += .02
    next_motion = client.movej(target)
    wait_for(lambda: client.motion(next_motion["id"])["status"] == "succeeded", log.read_text)
    client.release_control()


def test_invalid_commands_and_application_loss_latch_stop(runtime):
    t, _, _, _, log, _ = runtime
    t.set_enabled(True)
    t.select("forward_position_controller")
    target = list(t.read()["positions"]); target[0] = float("nan")
    with pytest.raises(ValueError):
        t.position(target)
    # Bypass client validation to exercise the hardware's independent gate.
    t.publisher.publish(t._Array(data=target))
    wait_for(lambda: t.read()["errors"], log.read_text)
    wait_for(lambda: controllers(t)["forward_position_controller"] == "inactive", log.read_text)
    assert not t.read()["command_ready"]
    held = list(t.read()["positions"])
    target = held.copy(); target[0] += .4
    t.position(target)
    time.sleep(.2)
    assert np.max(np.abs(np.asarray(t.read()["positions"]) - held)) < .002
    t.set_enabled(True)
    t.watchdog(True)
    t.select("joint_trajectory_controller")
    handle = action_goal(t, target, duration=4.)
    # No heartbeat: the hardware gate must stop even with a healthy manager and
    # a valid queued trajectory, independently of the Python application's loop.
    wait_for(lambda: any("heartbeat" in e for e in t.read()["errors"]), log.read_text, timeout=3.)
    wait_for(lambda: controllers(t)["joint_trajectory_controller"] == "inactive", log.read_text)
    assert t.wait(handle.get_result_async()).status != 4
    t.heartbeat()  # A delayed heartbeat from the expired generation cannot reopen the gate.
    time.sleep(.1)
    assert not t.read()["command_ready"]


def test_lost_goal_acknowledgement_stops_accepted_trajectory(runtime, monkeypatch):
    t, _, _, _, log, _ = runtime
    from piper_control.model import RobotModel
    from piper_control.ros2_runtime import ManagedController
    from robot_application_toolkit.control_lease import control_scope
    controller = ManagedController(t, RobotModel())
    lease = controller.acquire_control("lost-ack", ttl_s=30.)
    original = t.trajectory
    accepted = []

    def lose_acknowledgement(*args):
        accepted.append(original(*args))
        raise RuntimeError("ROS request timed out; result unknown")

    monkeypatch.setattr(t, "trajectory", lose_acknowledgement)
    with control_scope(lease["token"]):
        try:
            controller.enable()
            target = list(t.read()["positions"]); target[0] += .2
            with pytest.raises(RuntimeError, match="result unknown"):
                controller.movej(target, duration=4.)
            assert accepted
            wait_for(lambda: not t.read()["command_ready"], log.read_text)
            assert controllers(t)["joint_trajectory_controller"] == "inactive"
            assert t.wait(accepted[0][1]).status != 4
        finally:
            controller.release_control()
            controller.close()


def test_two_managers_keep_resources_feedback_and_stop_isolated(runtime, tmp_path):
    t, _, _, _, _, _ = runtime
    from piper_control.ros2_runtime import Ros2Transport
    namespace = t.namespace + "/second"
    path = tmp_path / "second.log"
    with path.open("w") as log:
        process = subprocess.Popen(["ros2", "launch", "piper_control", "control.launch.py",
                                    "backend:=sim", f"namespace:={namespace}"],
                                   cwd=tmp_path, stdin=subprocess.DEVNULL, stdout=log,
                                   stderr=subprocess.STDOUT, start_new_session=True)
    second = Ros2Transport(namespace, node_name="second_test_client")
    try:
        second.ready()
        first_origin = np.asarray(t.read()["positions"])
        second_origin = np.asarray(second.read()["positions"])
        t.set_enabled(True); second.set_enabled(True)
        t.select("forward_position_controller"); second.select("forward_position_controller")
        target = first_origin.copy(); target[0] += .04
        t.position(target)
        wait_for(lambda: np.max(np.abs(np.asarray(t.read()["positions"]) - target)) < .002, path.read_text)
        assert np.max(np.abs(np.asarray(second.read()["positions"]) - second_origin)) < .002
        second.hold()
        assert controllers(second)["forward_position_controller"] == "inactive"
        assert controllers(t)["forward_position_controller"] == "active"
        assert t.read()["command_ready"]
        t.hold()
    finally:
        if process.poll() is None:
            os.killpg(process.pid, signal.SIGINT)
            try:
                process.wait(timeout=12)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait(timeout=3)
                pytest.fail("Second namespace did not shut down cleanly\n" + path.read_text())
        second.close()
    assert process.returncode == 0, path.read_text()
    children = [int(x) for x in re.findall(r"process started with pid \[(\d+)\]", path.read_text())]
    assert not any(alive(pid) for pid in children), path.read_text()


def test_dashboard_runs_standard_motion_and_exit_leaves_no_nodes(runtime):
    t, client, port, process, log, close = runtime
    headers = {"Content-Type": "application/json"}
    def request(path, data=None):
        req = urllib.request.Request(f"http://127.0.0.1:{port}/api/{path}", headers=headers,
                                     data=None if data is None else json.dumps(data).encode())
        with urllib.request.urlopen(req, timeout=6.) as response:
            return json.load(response)
    wait_for(lambda: request("info"), log.read_text)
    headers["X-Control-Token"] = request("control/acquire", {"owner": "dashboard-test", "ttl_s": 30.})["token"]
    request("enable", {})
    target = request("state")["positions"]; target[0] += .03
    motion = request("movej", {"positions": target, "duration": 0.})
    wait_for(lambda: client.motion(motion["id"])["status"] == "succeeded", log.read_text)
    assert controllers(t)["forward_position_controller"] == "active"
    request("stop", {})
    request("control/release", {})
    assert request("settings")["fields"]
    close()
    assert process.returncode == 0, log.read_text()
    assert "Traceback" not in log.read_text()


@pytest.mark.parametrize("bad", ["velocity", "lead", "horizon", "offset", "rate", "integral"])
def test_extended_cpv_retains_finite_response_limits(tmp_path, bad):
    import yaml
    from piper_control.model import RobotModel
    assert os.environ.get("ROS_LOCALHOST_ONLY") == "1"
    assert int(os.environ["ROS_DOMAIN_ID"]) not in (0, 42)
    config = dict(actuation_mode="firmware_position", firmware_position_response="cpv",
                  firmware_speed_percent=1, firmware_cpv_extended_diagnostics=True,
                  firmware_cpv_bounded_hold_adoption=True,
                  firmware_cpv_hold_geometry=dict(model_urdf=str(RobotModel().urdf_path), tool_offset=[0.,0.,.15]),
                  firmware_position_lead_limit=.035,
                  firmware_position_velocity_lead=dict(horizon=.02, limit=.023, rate=.1))
    limit=.6
    if bad=="velocity": limit=.601
    if bad=="lead": config['firmware_position_lead_limit']=.0351
    if bad=="horizon": config['firmware_position_velocity_lead']['horizon']=.0501
    if bad=="offset": config['firmware_position_velocity_lead']['limit']=.0231
    if bad=="rate": config['firmware_position_velocity_lead']['rate']=.1001
    if bad=="integral": config['firmware_position_integral']={'gain':1}
    profile=tmp_path/'invalid-extended-cpv.yaml'; profile.write_text(yaml.safe_dump(config))
    result=run_rejection_launch([
        "ros2", "launch", "piper_control", "control.launch.py", "backend:=sim",
        "namespace:=/bad_cpv_"+uuid.uuid4().hex[:8], f"control_profile:={profile}",
        f"max_velocity:={limit}",
    ],cwd=tmp_path,stdin=subprocess.DEVNULL,capture_output=True,text=True,timeout=15.,start_new_session=True)
    output=result.stdout+result.stderr
    assert result.returncode!=0 and 'Experimental CPV requires' in output,output
    children=[int(x) for x in re.findall(r"process started with pid \[(\d+)\]",output)]
    assert not any(alive(pid) for pid in children),output


@pytest.mark.parametrize("bad", ["missing", "size", "horizon", "overlap", "speed", "offset", "no_schedule", "no_optin", "velocity"])
def test_fast_lead_extension_requires_bounded_explicit_configuration(tmp_path, bad):
    import yaml
    from piper_control.model import RobotModel
    assert os.environ.get("ROS_LOCALHOST_ONLY") == "1"
    assert int(os.environ["ROS_DOMAIN_ID"]) not in (0, 42)
    lead=dict(horizon=.05,limit=.03,rate=.1,low_speed_horizons=[.03]*6,low_speed=.1,
              high_speed=.2,fast_horizons=[.05,.07,.07,.07,.05,.05],fast_low_speed=.2,fast_high_speed=.35)
    config=dict(actuation_mode='firmware_position',firmware_position_response='cpv',
                firmware_speed_percent=1,firmware_cpv_extended_diagnostics=bad!='no_optin',
                firmware_cpv_bounded_hold_adoption=True,firmware_position_lead_limit=.035,
                firmware_cpv_hold_geometry=dict(model_urdf=str(RobotModel().urdf_path),tool_offset=[0.,0.,.15]),
                firmware_position_velocity_lead=lead)
    if bad=='missing':del lead['fast_low_speed']
    if bad=='size':lead['fast_horizons']=[.07]*5
    if bad=='horizon':lead['fast_horizons'][1]=.0751
    if bad=='overlap':lead['fast_low_speed']=.19
    if bad=='speed':lead['fast_high_speed']=.19
    if bad=='offset':lead['limit']=.0301
    if bad=='no_schedule':
        for key in ['low_speed_horizons','low_speed','high_speed']:del lead[key]
    profile=tmp_path/'invalid-fast-lead.yaml';profile.write_text(yaml.safe_dump(config))
    result=run_rejection_launch([
        'ros2','launch','piper_control','control.launch.py','backend:=sim',
        'namespace:=/bad_fast_'+uuid.uuid4().hex[:8],f'control_profile:={profile}',
        'max_velocity:='+('.401' if bad=='velocity' else '.4'),
    ],cwd=tmp_path,stdin=subprocess.DEVNULL,capture_output=True,text=True,timeout=15.,start_new_session=True)
    output=result.stdout+result.stderr
    expected=('Invalid bounded firmware lead schedule' if bad in ['horizon','speed'] else
              'Experimental CPV requires' if bad=='offset' else
              'Firmware lead schedule requires explicit extended CPV' if bad=='no_optin' else 'Fast lead extension requires')
    assert result.returncode!=0 and expected in output,output
    children=[int(x) for x in re.findall(r'process started with pid \[(\d+)\]',output)]
    assert not any(alive(pid) for pid in children),output


@pytest.mark.parametrize("bad", ["missing", "size", "horizon", "speed_order", "speed_max", "no_optin"])
def test_cpv_lead_schedule_rejects_unreviewed_configuration(tmp_path, bad):
    import yaml
    from piper_control.model import RobotModel
    assert os.environ.get("ROS_LOCALHOST_ONLY") == "1"
    assert int(os.environ["ROS_DOMAIN_ID"]) not in (0, 42)
    lead=dict(horizon=.05,limit=.012,rate=.05,low_speed_horizons=[.02]*6,low_speed=.04,high_speed=.1)
    if bad=="missing":del lead['high_speed']
    if bad=="size":lead['low_speed_horizons']=[.02]*5
    if bad=="horizon":lead['low_speed_horizons'][3]=.051
    if bad=="speed_order":lead['high_speed']=.04
    if bad=="speed_max":lead['high_speed']=.601
    config=dict(actuation_mode="firmware_position",firmware_position_response="cpv",firmware_speed_percent=1,
                firmware_cpv_extended_diagnostics=bad!="no_optin",firmware_cpv_bounded_hold_adoption=True,
                firmware_cpv_hold_geometry=dict(model_urdf=str(RobotModel().urdf_path),tool_offset=[0.,0.,.15]),
                firmware_position_velocity_lead=lead)
    profile=tmp_path/'invalid-cpv-schedule.yaml';profile.write_text(yaml.safe_dump(config))
    result=run_rejection_launch(["ros2","launch","piper_control","control.launch.py","backend:=sim",
        "namespace:=/bad_schedule_"+uuid.uuid4().hex[:8],f"control_profile:={profile}","max_velocity:=.1"],
        cwd=tmp_path,stdin=subprocess.DEVNULL,capture_output=True,text=True,timeout=15.,start_new_session=True)
    output=result.stdout+result.stderr
    assert result.returncode!=0 and 'lead schedule' in output,output
    children=[int(x) for x in re.findall(r"process started with pid \[(\d+)\]",output)]
    assert not any(alive(pid) for pid in children),output


@pytest.mark.parametrize("bad", ["missing", "scale", "filter", "limit", "no_optin", "no_horizon"])
def test_cpv_acceleration_rejects_unreviewed_configuration(tmp_path, bad):
    import yaml
    from piper_control.model import RobotModel
    assert os.environ.get("ROS_LOCALHOST_ONLY") == "1"
    assert int(os.environ["ROS_DOMAIN_ID"]) not in (0, 42)
    lead=dict(horizon=.02,limit=.003,rate=.05,acceleration_scale=.5,acceleration_filter=.02,acceleration_limit=2.5)
    if bad=="missing":del lead['acceleration_limit']
    if bad=="scale":lead['acceleration_scale']=1.01
    if bad=="filter":lead['acceleration_filter']=.001
    if bad=="limit":lead['acceleration_limit']=2.51
    if bad=="no_horizon":lead['horizon']=0.
    config=dict(actuation_mode="firmware_position",firmware_position_response="cpv",firmware_speed_percent=1,
                firmware_cpv_extended_diagnostics=bad!="no_optin",firmware_cpv_bounded_hold_adoption=True,
                firmware_cpv_hold_geometry=dict(model_urdf=str(RobotModel().urdf_path),tool_offset=[0.,0.,.15]),
                firmware_position_velocity_lead=lead)
    profile=tmp_path/'invalid-cpv-acceleration.yaml';profile.write_text(yaml.safe_dump(config))
    result=run_rejection_launch(["ros2","launch","piper_control","control.launch.py","backend:=sim",
        "namespace:=/bad_acceleration_"+uuid.uuid4().hex[:8],f"control_profile:={profile}","max_velocity:=.1"],
        cwd=tmp_path,stdin=subprocess.DEVNULL,capture_output=True,text=True,timeout=15.,start_new_session=True)
    output=result.stdout+result.stderr
    assert result.returncode!=0 and 'acceleration' in output,output
    children=[int(x) for x in re.findall(r"process started with pid \[(\d+)\]",output)]
    assert not any(alive(pid) for pid in children),output


@pytest.mark.parametrize("bad", ["missing", "gain", "filter", "aligned_filter", "velocity_unaligned", "velocity_size", "velocity_gain", "limit", "no_optin", "no_horizon", "wrong_mode"])
def test_cpv_position_feedback_rejects_invalid_configuration(tmp_path, bad):
    import yaml
    from piper_control.model import RobotModel
    assert os.environ.get("ROS_LOCALHOST_ONLY") == "1"
    assert int(os.environ["ROS_DOMAIN_ID"]) not in (0, 42)
    feedback=dict(gain=.3,filter=.02,limit=.002)
    if bad=="missing":del feedback['filter']
    if bad=="gain":feedback['gain']=.601
    if bad=="filter":feedback['filter']=.009
    if bad=="aligned_filter":feedback.update(filter=.00499,reference_at_motor_time=True)
    if bad=="limit":feedback['limit']=.00201
    if bad.startswith("velocity_"):
        feedback.update(reference_at_motor_time=bad!="velocity_unaligned",velocity_gain_s=[0.,0.,0.,.003,0.,0.])
        if bad=="velocity_size":feedback["velocity_gain_s"]=[.003]
        if bad=="velocity_gain":feedback["velocity_gain_s"][3]=.01001
    config=dict(actuation_mode="firmware_position",firmware_position_response="planned" if bad=="wrong_mode" else "cpv",
                firmware_speed_percent=1,firmware_cpv_extended_diagnostics=bad!="no_optin",
                firmware_cpv_bounded_hold_adoption=bad!="wrong_mode",
                firmware_cpv_hold_geometry=dict(model_urdf=str(RobotModel().urdf_path),tool_offset=[0.,0.,.15]),
                firmware_position_velocity_lead=dict(horizon=0. if bad=="no_horizon" else .02,limit=.003,rate=.05),
                firmware_position_feedback=feedback)
    profile=tmp_path/'invalid-cpv-position-feedback.yaml';profile.write_text(yaml.safe_dump(config))
    result=run_rejection_launch(["ros2","launch","piper_control","control.launch.py","backend:=sim",
        "namespace:=/bad_position_feedback_"+uuid.uuid4().hex[:8],f"control_profile:={profile}","max_velocity:=.1"],
        cwd=tmp_path,stdin=subprocess.DEVNULL,capture_output=True,text=True,timeout=15.,start_new_session=True)
    output=result.stdout+result.stderr
    assert result.returncode!=0 and 'feedback' in output,output
    children=[int(x) for x in re.findall(r"process started with pid \[(\d+)\]",output)]
    assert not any(alive(pid) for pid in children),output


@pytest.mark.parametrize("bad", ["missing", "size", "negative", "amplitude", "nan", "scale_low", "scale_high", "no_optin", "no_horizon"])
def test_cpv_friction_rejects_invalid_configuration(tmp_path, bad):
    import yaml
    from piper_control.model import RobotModel
    assert os.environ.get("ROS_LOCALHOST_ONLY") == "1"
    assert int(os.environ["ROS_DOMAIN_ID"]) not in (0, 42)
    friction=dict(amplitudes=[0.,0.,0.,.0008,0.,0.],velocity_scale=.005)
    if bad=='missing':del friction['velocity_scale']
    if bad=='size':friction['amplitudes']=[.0008]*5
    if bad=='negative':friction['amplitudes'][3]=-.0001
    if bad=='amplitude':friction['amplitudes'][3]=.002001
    if bad=='nan':friction['amplitudes'][3]=float('nan')
    if bad=='scale_low':friction['velocity_scale']=.00499
    if bad=='scale_high':friction['velocity_scale']=.05001
    config=dict(actuation_mode='firmware_position',firmware_position_response='cpv',
                firmware_speed_percent=1,firmware_cpv_extended_diagnostics=bad!='no_optin',
                firmware_cpv_bounded_hold_adoption=True,
                firmware_cpv_hold_geometry=dict(model_urdf=str(RobotModel().urdf_path),tool_offset=[0.,0.,.15]),
                firmware_position_velocity_lead=dict(horizon=0. if bad=='no_horizon' else .02,limit=.003,rate=.05),
                firmware_position_friction=friction)
    profile=tmp_path/'invalid-friction.yaml';profile.write_text(yaml.safe_dump(config))
    result=run_rejection_launch(['ros2','launch','piper_control','control.launch.py','backend:=sim',
        'namespace:=/bad_friction_'+uuid.uuid4().hex[:8],f'control_profile:={profile}','max_velocity:=.1'],
        cwd=tmp_path,stdin=subprocess.DEVNULL,capture_output=True,text=True,timeout=15.,start_new_session=True)
    output=result.stdout+result.stderr
    assert result.returncode!=0 and 'friction' in output,output
    children=[int(x) for x in re.findall(r'process started with pid \[(\d+)\]',output)]
    assert not any(alive(pid) for pid in children),output


@pytest.mark.parametrize("bad", ["missing", "size", "amplitude", "nan", "period", "slope", "phase", "origin", "filter", "scale", "source", "no_optin", "no_horizon", "direction_motor", "direction_missing", "direction_size", "direction_negative", "direction_nan", "direction_slope", "direction_phase"])
def test_cpv_spatial_rejects_invalid_configuration(tmp_path, bad):
    import yaml
    from piper_control.model import RobotModel
    assert os.environ.get("ROS_LOCALHOST_ONLY") == "1"
    assert int(os.environ["ROS_DOMAIN_ID"]) not in (0, 42)
    spatial=dict(amplitudes=[0.,0.,0.,.00075,0.,0.],periods=[.00775]*6,phases=[.24]*6,
                 origins=[0.]*6,velocity_scale=.005,filter=.02)
    if bad=='missing':del spatial['filter']
    if bad=='size':spatial['amplitudes']=[.00075]*5
    if bad=='amplitude':spatial['amplitudes'][3]=.002001
    if bad=='nan':spatial['amplitudes'][3]=float('nan')
    if bad=='period':spatial['periods'][3]=.00499
    if bad=='slope':spatial['amplitudes'][3]=.001
    if bad=='phase':spatial['phases'][3]=3.15
    if bad=='origin':spatial['origins'][3]=6.29
    if bad=='filter':spatial['filter']=.0099
    if bad=='scale':spatial['velocity_scale']=.00499
    if bad=='source':spatial['phase_source']='velocity'
    if bad.startswith('direction_'):
        spatial.update(phase_source='reference',negative_amplitudes=[0.,0.,0.,.0015,0.,0.],negative_phases=[0.]*6)
        if bad=='direction_motor':spatial['phase_source']='motor'
        if bad=='direction_missing':del spatial['negative_phases']
        if bad=='direction_size':spatial['negative_amplitudes']=[0.]*5
        if bad=='direction_negative':spatial['negative_amplitudes'][3]=-1.
        if bad=='direction_nan':spatial['negative_amplitudes'][3]=float('nan')
        if bad=='direction_slope':spatial['negative_amplitudes'][3]=.0017
        if bad=='direction_phase':spatial['negative_phases'][3]=3.15
    config=dict(actuation_mode='firmware_position',firmware_position_response='cpv',
                firmware_speed_percent=1,firmware_cpv_extended_diagnostics=bad!='no_optin',
                firmware_cpv_bounded_hold_adoption=True,
                firmware_cpv_hold_geometry=dict(model_urdf=str(RobotModel().urdf_path),tool_offset=[0.,0.,.15]),
                firmware_position_velocity_lead=dict(horizon=0. if bad=='no_horizon' else .02,limit=.003,rate=.05),
                firmware_position_spatial=spatial)
    profile=tmp_path/'invalid-spatial.yaml';profile.write_text(yaml.safe_dump(config))
    result=run_rejection_launch(['ros2','launch','piper_control','control.launch.py','backend:=sim',
        'namespace:=/bad_spatial_'+uuid.uuid4().hex[:8],f'control_profile:={profile}','max_velocity:=.1'],
        cwd=tmp_path,stdin=subprocess.DEVNULL,capture_output=True,text=True,timeout=15.,start_new_session=True)
    output=result.stdout+result.stderr
    assert result.returncode!=0 and 'spatial' in output,output
    children=[int(x) for x in re.findall(r'process started with pid \[(\d+)\]',output)]
    assert not any(alive(pid) for pid in children),output


@pytest.mark.parametrize('bad', ['missing','size','negative','amplitude','nan','frequency_low','frequency_high','carrier_acceleration','scale','no_optin','no_horizon','non_cpv'])
def test_cpv_dither_rejects_invalid_configuration(tmp_path,bad):
    import yaml
    from piper_control.model import RobotModel
    assert os.environ.get('ROS_LOCALHOST_ONLY')=='1'
    assert int(os.environ['ROS_DOMAIN_ID']) not in (0,42)
    dither=dict(amplitudes=[0.,0.,0.,.00025,0.,0.],frequency=10.,velocity_scale=.005)
    if bad=='missing':del dither['frequency']
    if bad=='size':dither['amplitudes']=[.00025]*5
    if bad=='negative':dither['amplitudes'][3]=-.0001
    if bad=='amplitude':dither['amplitudes'][3]=.000501
    if bad=='nan':dither['amplitudes'][3]=float('nan')
    if bad=='frequency_low':dither['frequency']=4.99
    if bad=='frequency_high':dither['frequency']=15.01
    if bad=='carrier_acceleration':dither['amplitudes'][3]=.0005
    if bad=='scale':dither['velocity_scale']=.00499
    config=dict(actuation_mode='firmware_position',firmware_position_response='planned' if bad=='non_cpv' else 'cpv',
                firmware_speed_percent=1,firmware_cpv_extended_diagnostics=bad!='no_optin',
                firmware_cpv_bounded_hold_adoption=bad!='non_cpv',
                firmware_cpv_hold_geometry=dict(model_urdf=str(RobotModel().urdf_path),tool_offset=[0.,0.,.15]),
                firmware_position_velocity_lead=dict(horizon=0. if bad=='no_horizon' else .02,limit=.003,rate=.05),
                firmware_position_dither=dither)
    profile=tmp_path/'invalid-dither.yaml';profile.write_text(yaml.safe_dump(config))
    result=run_rejection_launch(['ros2','launch','piper_control','control.launch.py','backend:=sim',
        'namespace:=/bad_dither_'+uuid.uuid4().hex[:8],f'control_profile:={profile}','max_velocity:=.1'],
        cwd=tmp_path,stdin=subprocess.DEVNULL,capture_output=True,text=True,timeout=15.,start_new_session=True)
    output=result.stdout+result.stderr
    assert result.returncode!=0 and 'dither' in output,output
    children=[int(x) for x in re.findall(r'process started with pid \[(\d+)\]',output)]
    assert not any(alive(pid) for pid in children),output


@pytest.mark.parametrize('bad',['missing','size','negative','amplitude','nan','period','phase','origin','filter','scale','rate','rate_zero','source','firmware','j3_amplitude','j3_rate','j3_filter_low','j3_filter_nan','j3_filter_zero_axis','shoulder_budget_on_j2','taper_missing','taper_extra','taper_order','taper_zero_axis','taper_nan','phase_lead_negative','phase_lead_high','phase_lead_nan','phase_lead_zero_axis','motor_age_low','motor_age_high','motor_age_nan','motor_missing','motor_extra','motor_zero_axis','j3motor_low','j3motor_high','j3motor_nan','j3motor_missing','j3motor_extra','j3motor_zero','j3motor_lead','j4_rate_on_j5'])
def test_motion_spatial_torque_rejects_invalid_configuration(tmp_path,bad):
    import yaml
    assert os.environ['ROS_LOCALHOST_ONLY']=='1' and int(os.environ['ROS_DOMAIN_ID']) not in (0,42)
    spatial=dict(phase_source='reference',amplitudes=[0.,0.,0.,.06,0.,0.],periods=[.01]*6,
                 phases=[0.]*6,origins=[0.]*6,torque_rates=[1.]*6,filter=.01,velocity_scale=.005)
    if bad=='missing':del spatial['filter']
    if bad=='size':spatial['amplitudes']=[.06]*5
    if bad=='negative':spatial['amplitudes'][3]=-.01
    if bad=='amplitude':spatial['amplitudes'][3]=.10001
    if bad=='nan':spatial['amplitudes'][3]=float('nan')
    if bad=='period':spatial['periods'][3]=.00499
    if bad=='phase':spatial['phases'][3]=3.15
    if bad=='origin':spatial['origins'][3]=6.29
    if bad=='filter':spatial['filter']=.0099
    if bad=='scale':spatial['velocity_scale']=.00499
    if bad=='rate':spatial['torque_rates'][3]=6.00001
    if bad=='j4_rate_on_j5':spatial['amplitudes'][4]=.06;spatial['torque_rates'][4]=2.00001
    if bad=='rate_zero':spatial['torque_rates'][3]=0.
    if bad=='source':spatial['phase_source']='motor'
    if bad.startswith('motor_'):
        spatial['j4_motor_phase']=dict(maximum_source_age=.02)
        if bad=='motor_age_low':spatial['j4_motor_phase']['maximum_source_age']=.00499
        if bad=='motor_age_high':spatial['j4_motor_phase']['maximum_source_age']=.020001
        if bad=='motor_age_nan':spatial['j4_motor_phase']['maximum_source_age']=float('nan')
        if bad=='motor_missing':spatial['j4_motor_phase']={}
        if bad=='motor_extra':spatial['j4_motor_phase']['joint']=2
        if bad=='motor_zero_axis':spatial['amplitudes'][3]=0.
    if bad.startswith('j3motor_'):
        spatial['amplitudes'][2]=.3;spatial['torque_rates'][2]=30.
        spatial['j3_motor_phase']=dict(maximum_source_age=.02)
        if bad=='j3motor_low':spatial['j3_motor_phase']['maximum_source_age']=.00499
        if bad=='j3motor_high':spatial['j3_motor_phase']['maximum_source_age']=.020001
        if bad=='j3motor_nan':spatial['j3_motor_phase']['maximum_source_age']=float('nan')
        if bad=='j3motor_missing':spatial['j3_motor_phase']={}
        if bad=='j3motor_extra':spatial['j3_motor_phase']['joint']=3
        if bad=='j3motor_zero':spatial['amplitudes'][2]=0.
        if bad=='j3motor_lead':spatial['j3_phase_lead_filter_fraction']=.5
    if bad=='j3_amplitude':spatial['amplitudes'][2]=.30001
    if bad=='j3_rate':spatial['amplitudes'][2]=.3;spatial['torque_rates'][2]=60.001
    if bad.startswith('j3_filter_'):
        spatial['amplitudes'][2]=0. if bad=='j3_filter_zero_axis' else .3
        spatial['j3_filter']=float('nan') if bad=='j3_filter_nan' else .000999 if bad=='j3_filter_low' else .001
    if bad=='shoulder_budget_on_j2':spatial['amplitudes'][1]=.3;spatial['torque_rates'][1]=6.
    if bad.startswith('taper_'):
        spatial['amplitudes'][2]=.3
        spatial['j3_velocity_taper']=dict(full_below=.2,zero_above=.3)
        if bad=='taper_missing':del spatial['j3_velocity_taper']['full_below']
        if bad=='taper_extra':spatial['j3_velocity_taper']['axis']=3
        if bad=='taper_order':spatial['j3_velocity_taper']['zero_above']=.1
        if bad=='taper_zero_axis':spatial['amplitudes'][2]=0.
        if bad=='taper_nan':spatial['j3_velocity_taper']['full_below']=float('nan')
    if bad.startswith('phase_lead_'):
        spatial['amplitudes'][2]=0. if bad=='phase_lead_zero_axis' else .3
        spatial['j3_phase_lead_filter_fraction']={'phase_lead_negative':-.001,'phase_lead_high':1.001,'phase_lead_nan':float('nan'),'phase_lead_zero_axis':1.}[bad]
    config=dict(actuation_mode='firmware_position' if bad=='firmware' else 'mit',motion_spatial_torque=spatial)
    profile=tmp_path/'invalid-spatial-torque.yaml';profile.write_text(yaml.safe_dump(config))
    result=run_rejection_launch(['ros2','launch','piper_control','control.launch.py','backend:=sim',
        'namespace:=/bad_spatial_torque_'+uuid.uuid4().hex[:8],f'control_profile:={profile}','max_velocity:=.1'],
        cwd=tmp_path,stdin=subprocess.DEVNULL,capture_output=True,text=True,timeout=15.,start_new_session=True)
    output=result.stdout+result.stderr
    assert result.returncode!=0 and 'spatial' in output.lower(),output
    children=[int(x) for x in re.findall(r'process started with pid \[(\d+)\]',output)]
    assert not any(alive(pid) for pid in children),output


@pytest.mark.parametrize('runtime',[dict(_launch_max_velocity=.1,motion_friction_scale=.2,friction_scale=0.,motion_friction_target_velocity=True,motion_friction_velocity_margin=[0.,0.,0.,.02,0.,0.])],indirect=True)
def test_reference_friction_velocity_configuration_is_passive_at_startup(runtime):
    t,client,*_=runtime
    state=t.read()
    assert state['motion_friction_velocity_attenuation']==dict(margins_rad_s=[0.,0.,0.,.02,0.,0.],active=False,gains=[1.]*6,maximum_motor_age_s=.03)
    assert not state['command_ready'] and not state['ros2_control']['armed'] and not state['ros2_control']['claimed']


@pytest.mark.parametrize('change',[
    dict(motion_friction_velocity_margin=[.02]*5),
    dict(motion_friction_velocity_margin=[0.,0.,0.,-.02,0.,0.]),
    dict(motion_friction_velocity_margin=[0.,0.,0.,.0009,0.,0.]),
    dict(motion_friction_velocity_margin=[0.,0.,0.,.101,0.,0.]),
    dict(motion_friction_target_velocity=False),dict(motion_friction_scale=0.),
    dict(actuation_mode='firmware_position')])
def test_reference_friction_velocity_rejects_invalid_configuration(tmp_path,change):
    import yaml
    config=dict(motion_friction_scale=.2,friction_scale=0.,motion_friction_target_velocity=True,motion_friction_velocity_margin=[0.,0.,0.,.02,0.,0.]);config.update(change)
    profile=tmp_path/'bad-reference-friction.yaml';profile.write_text(yaml.safe_dump(config))
    result=run_rejection_launch(['ros2','launch','piper_control','control.launch.py','backend:=sim','namespace:=/bad_reference_friction_'+uuid.uuid4().hex[:8],f'control_profile:={profile}','max_velocity:=.1'],cwd=tmp_path,stdin=subprocess.DEVNULL,capture_output=True,text=True,timeout=18.,start_new_session=True)
    output=result.stdout+result.stderr
    assert result.returncode!=0,output
    assert any(x in output for x in ['velocity margins require','velocity margins require six','Reference friction attenuation requires','Firmware position requires']),output
    children=[int(x) for x in re.findall(r'process started with pid \[(\d+)\]',output)]
    assert not any(alive(pid) for pid in children),output


@pytest.mark.parametrize('runtime',[dict(_launch_max_velocity=.1,reference_torque_dither=dict(amplitudes=[0.,0.,0.,.05,0.,0.],frequency=40.,velocity_scale=.005,onset_time=.02,torque_rate=20.))],indirect=True)
def test_reference_torque_dither_starts_passive(runtime):
    t,client,*_=runtime
    state=t.read()
    assert state['reference_torque_dither']==dict(enabled=True,amplitudes_nm=[0.,0.,0.,.05,0.,0.],frequency_hz=40.,velocity_scale_rad_s=.005,onset_time_s=.02,torque_rate_nm_s=20.,request_nm=[0.]*6)
    assert not state['command_ready'] and not state['ros2_control']['armed'] and not state['ros2_control']['claimed']


@pytest.mark.parametrize('bad',['missing','extra','size','amplitude','nan','frequency','onset','rate','firmware'])
def test_reference_torque_dither_rejects_invalid_configuration(tmp_path,bad):
    import yaml
    assert os.environ['ROS_LOCALHOST_ONLY']=='1' and int(os.environ['ROS_DOMAIN_ID']) not in (0,42)
    dither=dict(amplitudes=[0.,0.,0.,.05,0.,0.],frequency=40.,velocity_scale=.005,onset_time=.02,torque_rate=20.)
    if bad=='missing':del dither['onset_time']
    if bad=='extra':dither['unreviewed']=1
    if bad=='size':dither['amplitudes']=[.05]*5
    if bad=='amplitude':dither['amplitudes'][3]=.10001
    if bad=='nan':dither['amplitudes'][3]=float('nan')
    if bad=='frequency':dither['frequency']=40.01
    if bad=='onset':dither['onset_time']=.0199
    if bad=='rate':dither['torque_rate']=30.01
    profile=tmp_path/'invalid-reference-dither.yaml'
    profile.write_text(yaml.safe_dump(dict(actuation_mode='firmware_position' if bad=='firmware' else 'mit',reference_torque_dither=dither)))
    result=run_rejection_launch(['ros2','launch','piper_control','control.launch.py','backend:=sim',
        'namespace:=/bad_reference_dither_'+uuid.uuid4().hex[:8],f'control_profile:={profile}','max_velocity:=.1'],
        cwd=tmp_path,stdin=subprocess.DEVNULL,capture_output=True,text=True,timeout=15.,start_new_session=True)
    output=result.stdout+result.stderr
    assert result.returncode!=0 and 'dither' in output.lower(),output
    children=[int(x) for x in re.findall(r'process started with pid \[(\d+)\]',output)]
    assert not any(alive(pid) for pid in children),output


@pytest.mark.parametrize('runtime',[dict(_launch_max_velocity=.1,position_integral=dict(
    gain=[0.,20.,20.,0.,0.,0.],torque_limit=[0.,1.,1.,0.,0.,0.],torque_rate=[0.,1.,1.,0.,0.,0.],
    reference_at_motor_time=[False,True,True,False,False,False]))],indirect=True)
def test_integral_source_time_starts_passive(runtime):
    t,client,*_=runtime
    s=t.read()
    assert s['position_integral_reference_at_motor_time']==[False,True,True,False,False,False]
    assert s['position_integral_torque']==[0.]*6
    assert not s['position_integral_reference_alignment']['ready']
    assert not s['command_ready'] and not s['ros2_control']['armed'] and not s['ros2_control']['claimed']


@pytest.mark.parametrize('bad',['size','gain','firmware'])
def test_integral_source_time_rejects_invalid_configuration(tmp_path,bad):
    import yaml
    config=dict(position_integral=dict(gain=[20.]*6,torque_limit=[1.]*6,torque_rate=[1.]*6,
        reference_at_motor_time=[False,True,True,False,False,False]))
    if bad=='size':config['position_integral']['reference_at_motor_time']=[True]*5
    if bad=='gain':config['position_integral']['gain'][1]=0.
    if bad=='firmware':config['actuation_mode']='firmware_position'
    profile=tmp_path/'invalid-integral-time.yaml';profile.write_text(yaml.safe_dump(config))
    result=run_rejection_launch(['ros2','launch','piper_control','control.launch.py','backend:=sim',
        'namespace:=/bad_integral_time_'+uuid.uuid4().hex[:8],f'control_profile:={profile}','max_velocity:=.1'],
        cwd=tmp_path,stdin=subprocess.DEVNULL,capture_output=True,text=True,timeout=18.,start_new_session=True)
    output=result.stdout+result.stderr
    assert result.returncode!=0 and 'Integral reference alignment' in output,output
    children=[int(x) for x in re.findall(r'process started with pid \[(\d+)\]',output)]
    assert not any(alive(pid) for pid in children),output


@pytest.mark.parametrize('runtime',[dict(_launch_max_velocity=.1,direct_analytic_velocity=True,
    velocity_feedforward_scale=1.,zero_velocity_bias_scale=1.)],indirect=True)
def test_direct_analytic_velocity_starts_passive(runtime):
    t,client,*_=runtime
    s=t.read()
    assert s['direct_analytic_velocity']==dict(configured=True,active=False,
        encoding='target_velocity_plus_joint_torque_residual')
    assert not s['command_ready'] and not s['ros2_control']['armed'] and not s['ros2_control']['claimed']


@pytest.mark.parametrize('runtime',[
    dict(_launch_max_velocity=.1,velocity_feedforward_scale=.5),
    dict(_launch_max_velocity=.1,velocity_feedforward_scale=.5,
         velocity_feedforward_joint_scale=[1.,1.,.25,0.,1.,1.])],indirect=True)
def test_per_joint_velocity_feedforward_starts_passive(runtime,request):
    t,*_=runtime;s=t.read()
    expected=request.node.callspec.params['runtime'].get('velocity_feedforward_joint_scale',[1.]*6)
    assert s['velocity_feedforward_joint_scale']==expected
    assert s['target_velocities']==[0.]*6
    assert not s['command_ready'] and not s['ros2_control']['armed'] and not s['ros2_control']['claimed']


@pytest.mark.parametrize('bad',['feedforward','joint_feedforward','bias','firmware','unbounded'])
def test_direct_analytic_velocity_rejects_invalid_configuration(tmp_path,bad):
    import yaml
    config=dict(direct_analytic_velocity=True,velocity_feedforward_scale=1.,zero_velocity_bias_scale=1.)
    if bad=='feedforward':config['velocity_feedforward_scale']=.5
    if bad=='joint_feedforward':config['velocity_feedforward_joint_scale']=[1,1,1,0,1,1]
    if bad=='bias':config['zero_velocity_bias_scale']=0.
    if bad=='firmware':config['actuation_mode']='firmware_position'
    profile=tmp_path/'invalid-direct-velocity.yaml';profile.write_text(yaml.safe_dump(config))
    result=run_rejection_launch(['ros2','launch','piper_control','control.launch.py','backend:=sim',
        'namespace:=/bad_direct_velocity_'+uuid.uuid4().hex[:8],f'control_profile:={profile}',
        'max_velocity:=0' if bad=='unbounded' else 'max_velocity:=.1'],
        cwd=tmp_path,stdin=subprocess.DEVNULL,capture_output=True,text=True,timeout=18.,start_new_session=True)
    output=result.stdout+result.stderr
    assert result.returncode!=0 and 'Direct analytic velocity requires' in output,output
    children=[int(x) for x in re.findall(r'process started with pid \[(\d+)\]',output)]
    assert not any(alive(pid) for pid in children),output


JOINT_VELOCITY_FEEDBACK = dict(gain=[0,0,0,.5,0,0],torque_limit=[0,0,0,.08,0,0],
    torque_rate=[0,0,0,10,0,0],filter_time=.003,maximum_source_age=.012)

@pytest.mark.parametrize('runtime', [dict(_launch_max_velocity=.1),dict(_launch_max_velocity=.1,
    joint_velocity_feedback=JOINT_VELOCITY_FEEDBACK)], indirect=True)
def test_joint_velocity_feedback_starts_passive(runtime, request):
    t,*_=runtime;s=t.read()
    if 'joint_velocity_feedback' in request.node.callspec.params['runtime']:
        f=s['joint_velocity_feedback']
        assert f['gain_nm_s_rad']==[0,0,0,.5,0,0] and f['torque_limits_nm']==[0,0,0,.08,0,0]
        assert f['request_nm']==[0.]*6 and f['active_axes']==[False]*6
        assert not f['alignment_ready'] and f['maximum_source_age_s']==.012
    else: assert 'joint_velocity_feedback' not in s
    assert not s['command_ready'] and not s['ros2_control']['armed'] and not s['ros2_control']['claimed']

@pytest.mark.parametrize('bad',['length','gain','limit','rate','filter','age','nan','firmware','direct','unbounded'])
def test_joint_velocity_feedback_rejects_invalid_configuration(tmp_path,bad):
    import copy,yaml
    feedback=copy.deepcopy(JOINT_VELOCITY_FEEDBACK)
    config=dict(joint_velocity_feedback=feedback)
    if bad=='length':feedback['gain']=[.5]*5
    if bad=='gain':feedback['gain'][3]=4.01
    if bad=='limit':feedback['torque_limit'][3]=.301
    if bad=='rate':feedback['torque_rate'][3]=40.1
    if bad=='filter':feedback['filter_time']=-.001
    if bad=='age':feedback['maximum_source_age']=.021
    if bad=='nan':feedback['gain'][3]=float('nan')
    if bad=='firmware':config['actuation_mode']='firmware_position'
    if bad=='direct':config['direct_analytic_velocity']=True
    profile=tmp_path/'invalid-joint-feedback.yaml';profile.write_text(yaml.safe_dump(config))
    result=run_rejection_launch(['ros2','launch','piper_control','control.launch.py','backend:=sim',
        'namespace:=/bad_joint_feedback_'+uuid.uuid4().hex[:8],f'control_profile:={profile}',
        'max_velocity:=0' if bad=='unbounded' else 'max_velocity:=.1'],
        cwd=tmp_path,stdin=subprocess.DEVNULL,capture_output=True,text=True,timeout=18.,start_new_session=True)
    output=result.stdout+result.stderr
    assert result.returncode!=0 and 'joint velocity feedback' in output.lower(),output
    children=[int(x) for x in re.findall(r'process started with pid \[(\d+)\]',output)]
    assert not any(alive(pid) for pid in children),output


def reference_dynamics_configuration():
    from piper_control.model import RobotModel
    return dict(model_urdf=str(RobotModel().urdf_path),scale=.5,acceleration_filter_time=.005,
        acceleration_limit=5.,torque_limit=[.05,.3,.15,.08,.02,.01],torque_rate=[2,5,5,2,1,1],
        payload_mass=0.,payload_com=[0.,0.,0.],payload_inertia=[0.]*6)

@pytest.mark.parametrize('runtime',[dict(_launch_max_velocity=.1),
    dict(_launch_max_velocity=.1,_reference_dynamics=True)],indirect=True)
def test_reference_dynamics_starts_passive(runtime,request):
    t,*_=runtime;s=t.read()
    if request.node.callspec.params['runtime'].get('_reference_dynamics'):
        d=s['reference_dynamics'];assert d['scale']==.5 and d['payload_mass_kg']==0.
        assert d['request_nm']==[0.]*6 and d['reference_acceleration_rad_s2']==[0.]*6
        assert not d['active'] and d['torque_limits_nm']==[.05,.3,.15,.08,.02,.01]
    else:assert 'reference_dynamics' not in s
    assert not s['command_ready'] and not s['ros2_control']['armed'] and not s['ros2_control']['claimed']

@pytest.mark.parametrize('bad',['length','scale','cap','rate','rate_high','fast_cap','filter','acceleration','payload','inertia','additional_length','additional_negative','additional_high','additional_nan','nan','firmware','direct','unbounded'])
def test_reference_dynamics_rejects_invalid_configuration(tmp_path,bad):
    import yaml
    d=reference_dynamics_configuration();config=dict(reference_dynamics=d)
    if bad=='length':d['torque_limit']=[.1]*5
    if bad=='scale':d['scale']=1.1
    if bad=='cap':d['torque_limit'][0]=1.1
    if bad=='rate':d['torque_rate'][0]=0.
    if bad=='rate_high':d['torque_rate'][2]=40.001
    if bad=='fast_cap':d['torque_limit'][2]=.50001;d['torque_rate'][2]=20.001
    if bad=='filter':d['acceleration_filter_time']=0.
    if bad=='acceleration':d['acceleration_limit']=21.
    if bad=='payload':d['payload_mass']=-1.
    if bad=='inertia':d['payload_inertia']=[-.01,0,0,.01,0,.01]
    if bad=='additional_length':d['additional_joint_inertia']=[0.]*5
    if bad=='additional_negative':d['additional_joint_inertia']=[0,0,0,-.001,0,0]
    if bad=='additional_high':d['additional_joint_inertia']=[0,0,0,.05001,0,0]
    if bad=='additional_nan':d['additional_joint_inertia']=[0,0,0,float('nan'),0,0]
    if bad=='nan':d['scale']=float('nan')
    if bad=='firmware':config['actuation_mode']='firmware_position'
    if bad=='direct':config['direct_analytic_velocity']=True
    profile=tmp_path/'invalid-reference-dynamics.yaml';profile.write_text(yaml.safe_dump(config))
    result=run_rejection_launch(['ros2','launch','piper_control','control.launch.py','backend:=sim',
        'namespace:=/bad_reference_dynamics_'+uuid.uuid4().hex[:8],f'control_profile:={profile}',
        'max_velocity:=0' if bad=='unbounded' else 'max_velocity:=.1'],
        cwd=tmp_path,stdin=subprocess.DEVNULL,capture_output=True,text=True,timeout=18.,start_new_session=True)
    output=result.stdout+result.stderr
    assert result.returncode!=0 and 'reference dynamics' in output.lower(),output
    children=[int(x) for x in re.findall(r'process started with pid \[(\d+)\]',output)]
    assert not any(alive(pid) for pid in children),output
