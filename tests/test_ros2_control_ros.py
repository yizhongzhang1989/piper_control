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
        _, _, file, _ = request.getfixturevalue(request.param)
        extra.append(f"kinematic_calibration:={file}")
    log = tmp_path / "launch.log"
    with log.open("w") as stream:
        process = subprocess.Popen(["ros2", "launch", "piper_control", "control.launch.py",
                                    "backend:=sim", f"namespace:={namespace}", f"dashboard_port:={port}", *extra],
                                   cwd=tmp_path, stdin=subprocess.DEVNULL, stdout=stream, stderr=subprocess.STDOUT,
                                   env=dict(os.environ, XDG_STATE_HOME=str(tmp_path / "state")),
                                   start_new_session=True)
    transport = Ros2Transport(namespace, node_name="integration_test")
    client = RosRobotClient(namespace=namespace, timeout=5.)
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
        transport.ready()
        wait_for(lambda: client.state().get("connected"), evidence)
        yield transport, client, port, process, log, close
    finally:
        try:
            close()
        finally:
            client.close()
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
    result = subprocess.run(["ros2", "launch", "piper_control", "control.launch.py",
                             "backend:=sim", "namespace:=/bad_" + uuid.uuid4().hex[:8],
                             f"control_profile:={profile}"], cwd=tmp_path, stdin=subprocess.DEVNULL,
                            capture_output=True, text=True, timeout=15., start_new_session=True)
    output = result.stdout + result.stderr
    assert result.returncode != 0, output
    assert "Position holding requires finite positive gains" in output
    children = [int(x) for x in re.findall(r"process started with pid \[(\d+)\]", output)]
    assert not any(alive(pid) for pid in children), output


def test_standard_interfaces_resources_actions_and_cancel(runtime):
    t, client, _, _, log, _ = runtime
    initial = client.state()
    assert initial["connected"] and not initial["enabled"], initial
    assert controllers(t) == {"joint_trajectory_controller": "inactive", "forward_position_controller": "inactive",
                              "joint_state_broadcaster": "active"}
    from sensor_msgs.msg import JointState
    from geometry_msgs.msg import PoseStamped
    measured = []
    poses = []
    subscription = t.node.create_subscription(JointState, "joint_states", measured.append, 10, callback_group=t.group)
    pose_subscription = t.node.create_subscription(PoseStamped, "tcp_pose", poses.append, 10, callback_group=t.group)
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
    assert t.wait(handle.cancel_goal_async()).goals_canceling
    result = t.wait(handle.get_result_async())
    assert result.status == 5
    t.hold()
    wait_for(lambda: not t.read()["ros2_control"]["claimed"], log.read_text)
    assert not t.node.count_publishers(t.namespace + "/command/mit")
    t.node.destroy_subscription(subscription)
    t.node.destroy_subscription(pose_subscription)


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
    assert not client.state()["control_lease"]["active"]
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
