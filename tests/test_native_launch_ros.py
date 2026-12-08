"""Execute the native launch only inside a private virtual-CAN network namespace."""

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

pytestmark = pytest.mark.skipif(
    os.environ.get("PIPER_TEST_VCAN") != "1", reason="Private virtual CAN required"
)


@pytest.mark.parametrize("feedback", [True, False])
def test_native_launch_owns_config_and_propagates_startup_failure(tmp_path, feedback):
    import rclpy
    from ament_index_python.packages import get_package_share_directory
    from std_msgs.msg import String

    assert int(os.environ["ROS_DOMAIN_ID"]) not in (0, 42)
    assert os.environ["ROS_LOCALHOST_ONLY"] == "1"
    assert os.readlink("/proc/self/ns/net") != os.environ["PIPER_TEST_PARENT_NETNS"]
    assert {name for _, name in socket.if_nameindex()} == {"lo", "testcan0"}
    config = Path(get_package_share_directory("piper_control")) / "config"
    shutil.copytree(config, tmp_path / "config")
    arm_path = tmp_path / "config/piper.yaml"
    arm = yaml.safe_load(arm_path.read_text())
    arm.update(can_port="testcan0", namespace="/launch_test_arm")
    arm_path.write_text(yaml.safe_dump(arm))
    # A caller's stale config must not override the explicit workspace.
    environment = dict(os.environ)
    if feedback:
        environment["PIPER_CONFIG_DIR"] = "/missing/stale/config"
    else:
        environment.pop("PIPER_CONFIG_DIR", None)
    environment.pop("PIPER_WORKSPACE", None)
    commands = []
    stop = threading.Event()
    firmware = socket.socket(socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    firmware.bind(("testcan0",))
    firmware.setblocking(False)

    def emulate_feedback():
        frames = {can_id: bytes(8) for can_id in range(0x2A5, 0x2A9)}
        frames[0x2A1] = bytes([0, 0, 6, 2, 0, 0, 0, 0])
        frames.update({can_id: bytes(8) for can_id in range(0x251, 0x257)})
        frames.update({can_id: bytes(8) for can_id in range(0x261, 0x267)})
        while not stop.is_set():
            if feedback:
                for can_id, data in frames.items():
                    firmware.send(struct.pack("=IB3x8s", can_id, 8, data))
            while True:
                try:
                    commands.append(firmware.recv(16))
                except BlockingIOError:
                    break
            stop.wait(0.005)

    thread = threading.Thread(target=emulate_feedback)
    thread.start()
    log_path = tmp_path / "launch.log"
    rclpy.init()
    node = rclpy.create_node("native_launch_check")
    samples = []
    node.create_subscription(
        String,
        "/launch_test_arm/control_state",
        lambda msg: samples.append(json.loads(msg.data)),
        10,
    )
    process = None
    try:
        with log_path.open("w") as log:
            process = subprocess.Popen(
                [
                    "ros2",
                    "launch",
                    "piper_control",
                    "driver.launch.py",
                    f"config:={arm_path}",
                    "startup_mode:=observe",
                ],
                env=environment,
                cwd=tmp_path,
                stdin=subprocess.DEVNULL,
                stdout=log,
                stderr=subprocess.STDOUT,
                start_new_session=True,
            )
        if feedback:
            deadline = time.monotonic() + 8
            while time.monotonic() < deadline and not samples and process.poll() is None:
                rclpy.spin_once(node, timeout_sec=0.1)
            assert samples, log_path.read_text()
            assert samples[-1]["read_only"] is True
            assert samples[-1]["can_tx_frames"] == 0
            assert samples[-1]["configuration"]["can_port"] == "testcan0"
            assert samples[-1]["configuration"]["config_file"] == str(arm_path)
        else:
            assert process.wait(timeout=8) != 0, log_path.read_text()
            assert "CAN receive stream did not become ready" in log_path.read_text()
            assert "Piper driver exited" in log_path.read_text()
    finally:
        if process is not None and process.poll() is None:
            os.killpg(process.pid, signal.SIGINT)
            process.wait(timeout=10)
        node.destroy_node()
        rclpy.shutdown()
        stop.set()
        thread.join(timeout=2)
        firmware.close()
    assert not commands, "Observe launch must not send CAN commands, including at shutdown"
