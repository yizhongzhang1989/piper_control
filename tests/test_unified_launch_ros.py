"""Unified hardware launch against firmware fixtures in a private virtual CAN network.

These tests exercise the real native driver and Python adapter, never a real arm.
"""

import json
import math
import os
from pathlib import Path
import re
import shutil
import signal
import socket
import struct
import subprocess
import threading
import time
import urllib.error
import urllib.request

import pytest
import yaml

pytestmark = pytest.mark.skipif(
    os.environ.get("PIPER_TEST_VCAN") != "1", reason="Private virtual CAN required"
)


def require_private_can():
    assert int(os.environ["ROS_DOMAIN_ID"]) not in (0, 42)
    assert os.environ["ROS_LOCALHOST_ONLY"] == "1"
    assert os.readlink("/proc/self/ns/net") != os.environ["PIPER_TEST_PARENT_NETNS"]
    assert {name for _, name in socket.if_nameindex()} == {"lo", "testcan0"}


def unused_port():
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        return sock.getsockname()[1]


def wait_for(check, evidence, timeout=20):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        try:
            result = check()
            if result:
                return result
        except (OSError, ValueError, RuntimeError):
            pass
        time.sleep(.025)
    pytest.fail(evidence())


def state(port):
    with urllib.request.urlopen(f"http://127.0.0.1:{port}/api/state", timeout=.5) as response:
        return json.load(response)


def running(pid):
    path = Path(f"/proc/{pid}/stat")
    return path.exists() and path.read_text().split(") ", 1)[1][0] != "Z"


@pytest.fixture
def runtime(tmp_path):
    require_private_can()
    from piper_control.configuration import default_config

    shutil.copytree(default_config().parent, tmp_path / "robot config")
    config_path = tmp_path / "robot config/piper.yaml"
    config = yaml.safe_load(config_path.read_text())
    config.update(id="unified_test", namespace="/piper", can_port="testcan0")
    config_path.write_text(yaml.safe_dump(config))
    env = {k: v for k, v in os.environ.items() if not k.startswith("MMC_")}
    env.update(XDG_STATE_HOME=str(tmp_path / "state"),
               ROBOT_PARAMETER_STORE="none", ROBOT_STATE_STORE="none",
               PIPER_CONFIG_DIR="/invalid/environment/config")
    processes = []
    driver_pid_file = tmp_path / "state/piper_control/driver_unified_test.pid"
    driver_log = driver_pid_file.with_suffix(".log")

    def launch(*arguments, native=False):
        log = tmp_path / f"launch_{len(processes)}.log"
        command = ["ros2", "launch", "piper_control", "control.launch.py",
                   "backend:=hardware", f"config:={config_path}", *arguments]
        if native:
            from ament_index_python.packages import get_package_prefix
            command = [str(Path(get_package_prefix("piper_x_driver")) / "lib/piper_x_driver/driver"),
                       "--ros-args", "-r", "__ns:=/piper", "-p", "arm_id:=unified_test",
                       "-p", f"config_file:={config_path}", "-p", "position_hold_on_timeout:=true"]
        with log.open("w") as stream:
            process = subprocess.Popen(
                command,
                env=env, cwd=tmp_path, stdin=subprocess.DEVNULL,
                stdout=stream, stderr=subprocess.STDOUT, start_new_session=True)
        processes.append(process)
        return process, log

    def evidence():
        return "\n".join(path.read_text() for path in [*tmp_path.glob("launch_*.log"), driver_log]
                         if path.is_file())

    def close():
        for process in reversed(processes):
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
                try:
                    process.wait(timeout=12)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait(timeout=3)
        if driver_pid_file.exists():
            pid = int(driver_pid_file.read_text())
            if running(pid):
                os.killpg(pid, signal.SIGINT)
                wait_for(lambda: not running(pid), evidence, timeout=10)

    yield launch, driver_pid_file, evidence, close
    close()

@pytest.fixture
def firmware(runtime, request):
    require_private_can()
    stop = threading.Event()
    received = []
    options = getattr(request, "param", {})
    bus = socket.socket(socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    bus.bind(("testcan0",))
    bus.setblocking(False)

    def send(can_id, data):
        bus.send(struct.pack("=IB3x8s", can_id, len(data), data))

    def emulate():
        control, motion = 2, 6
        reporting = not options.get("silent", False)
        teaching = options.get("teaching", 2)
        q = [.1, .5, -.5, .2, .2, .2]
        encoded = [round(x * 180000 / math.pi) for x in q]
        while not stop.is_set():
            while True:
                try:
                    frame = bus.recv(16)
                except BlockingIOError:
                    break
                can_id, size, data = struct.unpack("=IB3x8s", frame)
                received.append((can_id, data))
                if can_id == 0x4AF and size == 1 and data[0] == 1:
                    version = bytearray(88)
                    version[:8] = b"H-V1.2-1"
                    version[60:68] = options.get("version", b"S-V1.9-1")
                    for i in range(0, 88, 8):
                        send(0x4AF, version[i:i+8])
                elif can_id == 0x151:
                    control, motion = data[0], data[1]
                elif can_id == 0x470:
                    reporting = data[0] == 0xFC
            if not reporting:
                stop.wait(.003)
                continue
            for i in range(3):
                send(0x2A5+i, struct.pack(">ii", *encoded[i*2:i*2+2]))
            send(0x2A8, bytes([0, 0, 0, 0, 0, 0, 64, 0]))
            if not options.get("missing_status", False):
                send(0x2A1, bytes([2 if teaching == 1 else control, 0, motion, teaching, 0, 0, 0, 0]))
            for i in range(6):
                send(0x251+i, struct.pack(">hhi", 0, 0, round(q[i]*1000)))
                send(0x261+i, bytes([0, 0, 0, 0, 0, 64, 0, 0]))
            stop.wait(.003)

    thread = threading.Thread(target=emulate)
    thread.start()
    yield received
    try:
        runtime[3]()
    finally:
        stop.set()
        thread.join(timeout=3)
        bus.close()


@pytest.mark.parametrize("dashboard", [False, True])
def test_one_launch_closes_owned_driver_and_restarts_cleanly(runtime, firmware, dashboard):
    launch, pid_file, evidence, _ = runtime
    from robot_application_toolkit.ros_state import RosRobotClient
    ui_port = unused_port()
    client = RosRobotClient(namespace="/piper")
    arguments = []
    if dashboard:
        arguments.append(f"dashboard_port:={ui_port}")
    process, log = launch(*arguments)
    current = wait_for(lambda: client.state(), evidence)
    assert current["connected"] and current["enabled"] and not current["errors"], current
    assert current["extra"]["namespace"] == "/piper"
    assert current["extra"]["driver"]["position_hold_on_timeout"] is True
    pid = int(pid_file.read_text())
    assert running(pid) and current["extra"]["driver_pid"] == pid
    assert any(frame[0] == 0x4AF for frame in firmware), "Native firmware startup must run"
    if dashboard:
        assert wait_for(lambda: state(ui_port), evidence)["connected"]
        match = re.search(r"\[piper_dashboard-\d+\]: process started with pid \[(\d+)\]", log.read_text())
        assert match, evidence()
        os.kill(int(match[1]), signal.SIGINT)
        wait_for(lambda: "process has finished cleanly" in log.read_text(), evidence)
        assert process.poll() is None and client.state()["connected"] and running(pid)
    else:
        assert "piper_dashboard-" not in log.read_text()
    os.killpg(process.pid, signal.SIGINT)
    assert process.wait(timeout=12) == 0, evidence()
    assert not running(pid), "Ctrl+C must reap the native driver started by this controller"
    # Shutdown preserves enabled MIT control; it must not select Leader/drag,
    # disable motors, reset the firmware, or select a trajectory mode.
    assert not any(ident == 0x470 and data[0] == 0xFA for ident, data in firmware)
    assert not any(ident == 0x191 for ident, _ in firmware)
    wait_for(lambda: not any(ns == "/piper" for _, ns in client._node.get_node_names_and_namespaces()),
             evidence)
    replacement, replacement_log = launch()
    assert wait_for(lambda: client.state(), evidence)["connected"]
    replacement_pid = int(pid_file.read_text())
    assert replacement_pid != pid and running(replacement_pid)
    assert "Started Piper driver" in replacement_log.read_text()
    assert replacement.poll() is None
    os.killpg(replacement.pid, signal.SIGINT)
    assert replacement.wait(timeout=12) == 0, evidence()
    assert not running(replacement_pid)
    client.close()


@pytest.mark.parametrize("start_driver", ["true", "false"])
def test_attached_driver_keeps_its_original_owner(runtime, firmware, start_driver):
    from robot_application_toolkit.ros_state import RosRobotClient
    launch, pid_file, evidence, _ = runtime
    native, _ = launch(native=True)
    with RosRobotClient(namespace="/piper") as client:
        wait_for(lambda: client._node.count_publishers("/piper/joint_states_feedback") == 1, evidence)
        process, _ = launch(f"start_driver:={start_driver}")
        assert wait_for(lambda: client.state(), evidence)["connected"]
        assert not pid_file.exists(), "Attaching must not create another native driver"
        os.killpg(process.pid, signal.SIGINT)
        assert process.wait(timeout=12) == 0, evidence()
        assert native.poll() is None, "The attached controller must leave the external driver alive"
        assert running(native.pid)


@pytest.mark.parametrize("stop_signal", [signal.SIGINT, signal.SIGTERM])
def test_startup_interruption_reaps_owned_driver(runtime, stop_signal):
    launch, pid_file, evidence, _ = runtime
    process, log = launch()
    wait_for(pid_file.exists, evidence)
    pid = int(pid_file.read_text())
    match = re.search(r"\[piper_controller-\d+\]: process started with pid \[(\d+)\]", log.read_text())
    assert match, evidence()
    os.kill(int(match[1]), stop_signal)
    # Also model launch forwarding another stop signal while startup unwinds.
    os.killpg(process.pid, signal.SIGINT)
    assert process.wait(timeout=12) == 0, evidence()
    assert not running(pid), "Startup cancellation must not orphan the native process"


def test_driver_failure_is_not_reported_as_ready(runtime):
    launch, pid_file, evidence, _ = runtime
    process, _ = launch()
    assert process.wait(timeout=15) != 0, evidence()
    assert pid_file.exists()
    assert "expected ('S-V1.9-0', 'S-V1.9-1'), received ''" in evidence()
    assert "Driver exited" in evidence()


def test_duplicate_namespace_rejected_before_driver_start(runtime):
    from piper_control.runtime import reserve_namespace
    launch, pid_file, evidence, _ = runtime
    with reserve_namespace('/piper'):
        process, _ = launch()
        assert process.wait(timeout=8) != 0, evidence()
    assert not pid_file.exists(), evidence()
    assert "already owns ROS namespace" in evidence()


@pytest.mark.parametrize("firmware", [{"silent": True}], indirect=True)
def test_silent_follower_startup_and_full_native_restart(runtime, firmware):
    from robot_application_toolkit.ros_state import RosRobotClient
    launch, pid_file, evidence, close = runtime
    previous_pid = None
    for _ in range(2):
        process, _ = launch()
        with RosRobotClient(namespace="/piper") as client:
            wait_for(lambda: client.info(), evidence)
            current = wait_for(lambda: client.state(), evidence)
            assert current["connected"] and current["enabled"] and not current["errors"], current
        pid = int(pid_file.read_text())
        assert running(pid) and pid != previous_pid
        assert process.poll() is None
        close()  # Native exit leaves the motor hold and feedback active.
        assert not running(pid)
        previous_pid = pid
    followers = [i for i, (ident, data) in enumerate(firmware) if ident == 0x470 and data[0] == 0xFC]
    assert len(followers) == 2
    for start, end in zip([0, followers[0]+1], followers):
        assert any(ident == 0x4AF for ident, _ in firmware[start:end])


@pytest.mark.parametrize("firmware,reason,allowed", [
    ({"silent": True, "teaching": 1}, "Physical teaching", {0x4AF, 0x470}),
    ({"teaching": 1}, "Physical teaching", set()),
    ({"silent": True, "missing_status": True}, "fresh CAN status", {0x4AF, 0x470}),
    ({"silent": True, "version": b"S-V0.0-0"}, "expected ('S-V1.9-0'", {0x4AF}),
], indirect=["firmware"])
def test_bootstrap_never_enables_or_moves_without_verified_feedback(runtime, firmware, reason, allowed):
    launch, pid_file, evidence, _ = runtime
    process, _ = launch()
    assert process.wait(timeout=15) != 0, evidence()
    assert reason in evidence()
    assert not running(int(pid_file.read_text()))
    assert {ident for ident, _ in firmware} <= allowed, firmware
    # In particular no end-teaching/reset, mode, enable, gripper or target frames.
    for ident, data in firmware:
        if ident == 0x470:
            assert data == bytes([0xFC, 0, 0, 0, 0, 0, 0, 0])
