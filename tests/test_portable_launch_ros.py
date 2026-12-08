"""Installed public launch, actual physics simulators, isolated DDS, no station config."""

import json
import os
import re
import signal
import shutil
import socket
import subprocess
import time
import urllib.request
import uuid

import pytest
import yaml

pytestmark = pytest.mark.skipif(
    os.environ.get("PIPER_TEST_ROS") != "1", reason="Opt-in isolated DDS test"
)


@pytest.mark.parametrize("occupied", [False, True])
def test_portable_launch_namespace_and_dashboard_lifetimes(tmp_path, occupied):
    from robot_application_toolkit.ros_state import RosRobotClient
    from piper_control.configuration import default_config

    assert int(os.environ["ROS_DOMAIN_ID"]) not in (0, 42)
    assert os.environ["ROS_LOCALHOST_ONLY"] == "1"
    environment = {k: v for k, v in os.environ.items() if not k.startswith("MMC_")}
    environment.pop("ROBOT_CONFIG_FILE", None)
    environment.update(ROBOT_PARAMETER_STORE="none", ROBOT_STATE_STORE="none")
    namespace = "/portable_" + uuid.uuid4().hex
    shutil.copytree(default_config().parent, tmp_path / "custom robot")
    config_path = tmp_path / "custom robot/piper.yaml"
    config = yaml.safe_load(config_path.read_text())
    config.update(id="right", namespace=namespace + "/right", can_port="testcan0")
    config_path.write_text(yaml.safe_dump(config))
    processes = []
    ports = set()

    def unused_port():
        while True:
            with socket.socket() as sock:
                sock.bind(("127.0.0.1", 0))
                port = sock.getsockname()[1]
            if port not in ports:
                ports.add(port)
                return port

    ui_port = unused_port()
    api = RosRobotClient(namespace="/piper")
    other = RosRobotClient(namespace=namespace + "/right")
    ui = f"http://127.0.0.1:{ui_port}"

    def launch(filename, *arguments):
        log_path = tmp_path / f"{len(processes)}.log"
        with log_path.open("w") as log:
            process = subprocess.Popen(
                ["ros2", "launch", "piper_control", filename, *arguments],
                cwd=tmp_path,
                env=environment,
                stdin=subprocess.DEVNULL,
                stdout=log,
                stderr=subprocess.STDOUT,
                start_new_session=True,
            )
        processes.append(process)
        return process, log_path

    def wait(check, log_path):
        deadline = time.monotonic() + 20
        while time.monotonic() < deadline:
            try:
                result = check()
                if result:
                    return result
            except (OSError, RuntimeError):
                pass
            time.sleep(0.05)
        pytest.fail(log_path.read_text())

    def state(base):
        if isinstance(base, RosRobotClient):
            return base.state()
        with urllib.request.urlopen(base + "/api/state", timeout=1) as response:
            return json.load(response)

    blocker = socket.socket()
    try:
        if occupied:
            blocker.bind(("127.0.0.1", ui_port))
            blocker.listen()
        combined, log_path = launch(
            "control.launch.py",
            f"dashboard_port:={ui_port}",
        )
        headless, other_log = launch(
            "control.launch.py", f"config:={config_path}"
        )
        assert wait(lambda: state(api), log_path)["enabled"] is False
        assert wait(lambda: state(other), other_log)["enabled"] is False
        assert "piper_dashboard-" not in other_log.read_text()
        with (
            RosRobotClient(namespace="/piper") as left,
            RosRobotClient(namespace=namespace + "/right") as right,
        ):
            assert left.info()["joint_names"] == right.info()["joint_names"]
            left.acquire_control("portable_launch_test", 30)
            left.enable()
            assert wait(lambda: state(api)["enabled"], log_path)
            assert state(other)["enabled"] is False
            left.stop()
            left.disable()
            left.release_control()
        if occupied:
            wait(lambda: "address already in use" in log_path.read_text(), log_path)
            blocker.close()
        else:
            assert wait(lambda: state(ui), log_path)["connected"]
            with urllib.request.urlopen(ui, timeout=1) as response:
                assert b"<html" in response.read().lower()
            with urllib.request.urlopen(ui + "/app.js", timeout=1) as response:
                assert response.status == 200
            with urllib.request.urlopen(ui + "/robot/model.urdf", timeout=1) as response:
                assert b"<robot" in response.read()
            match = re.search(
                r"\[piper_dashboard-\d+\]: process started with pid \[(\d+)\]", log_path.read_text()
            )
            assert match, log_path.read_text()
            os.kill(int(match[1]), signal.SIGINT)
            wait(lambda: "process has finished cleanly" in log_path.read_text(), log_path)
        assert combined.poll() is None and headless.poll() is None
        assert state(api)["connected"] and state(other)["connected"]
        empty, empty_log = launch("dashboard.launch.py")
        assert empty.wait(timeout=10) == 0, empty_log.read_text()
        assert "process started with pid" not in empty_log.read_text()
        separate, separate_log = launch(
            "dashboard.launch.py", f"dashboard_port:={ui_port}"
        )
        assert wait(lambda: state(ui), separate_log)["connected"]
        other_ui_port = unused_port()
        other_dashboard, other_dashboard_log = launch(
            "dashboard.launch.py", f"config:={config_path}", f"dashboard_port:={other_ui_port}"
        )
        assert wait(
            lambda: state(f"http://127.0.0.1:{other_ui_port}"), other_dashboard_log
        )["connected"]
        # Both backends use the same role name, with endpoints isolated by robot namespace.
        expected = {("dashboard", "/piper"), ("dashboard", namespace + "/right")}
        assert wait(
            lambda: expected.issubset(api._node.get_node_names_and_namespaces()), separate_log
        )
        for _, robot_namespace in expected:
            assert wait(
                lambda: (robot_namespace + "/state", ["std_msgs/msg/String"])
                in api._node.get_subscriber_names_and_types_by_node("dashboard", robot_namespace),
                separate_log,
            )
        os.killpg(separate.pid, signal.SIGINT)
        separate.wait(timeout=10)
        assert other_dashboard.poll() is None
        assert state(f"http://127.0.0.1:{other_ui_port}")["connected"]
        assert combined.poll() is None and state(api)["connected"]
        assert headless.poll() is None and state(other)["connected"]
    finally:
        api.close()
        other.close()
        blocker.close()
        for process in reversed(processes):
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
                try:
                    process.wait(timeout=12)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait(timeout=3)
