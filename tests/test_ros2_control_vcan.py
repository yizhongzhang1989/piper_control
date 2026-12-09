"""Exercise the actual CAN library through SystemInterface, inside a private netns."""

import math
import os
import shutil
import signal
import socket
import struct
import subprocess
import threading
import time

import pytest
import yaml

from test_ros2_control_ros import wait_for

pytestmark = pytest.mark.skipif(os.environ.get("PIPER_TEST_ROS2_VCAN") != "1",
                                reason="Private virtual CAN namespace required")


def test_native_can_button_priority_recovery_and_shutdown_hold(tmp_path):
    assert os.environ.get("ROS_LOCALHOST_ONLY") == "1"
    assert int(os.environ["ROS_DOMAIN_ID"]) not in (0, 42)
    assert os.readlink("/proc/self/ns/net") != os.environ["PIPER_TEST_PARENT_NETNS"]
    assert {name for _, name in socket.if_nameindex()} == {"lo", "testcan0"}
    from piper_control.configuration import default_config
    from piper_control.ros2_runtime import Ros2Transport

    shutil.copytree(default_config().parent, tmp_path / "config")
    path = tmp_path / "config/piper.yaml"
    config = yaml.safe_load(path.read_text())
    config.update(id="can_test", namespace="/piper_can_test", can_port="testcan0")
    path.write_text(yaml.safe_dump(config))
    bus = socket.socket(socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    bus.bind(("testcan0",)); bus.setblocking(False)
    stop = threading.Event()
    state = dict(teaching=2, control=2, motion=6, feedback=True)
    frames = []
    q = [.1, .5, -.5, .2, .2, .2]
    # Firmware angles deliberately differ from the motor encoder. State and
    # action tolerances must use the motor coordinates used by the MIT loop.
    encoded = [round((x - .015) * 180000 / math.pi) for x in q]

    def send(identifier, data):
        bus.send(struct.pack("=IB3x8s", identifier, len(data), data))

    motors_ready_at = time.monotonic() + .4

    def firmware():
        while not stop.is_set():
            while True:
                try:
                    raw = bus.recv(16)
                except BlockingIOError:
                    break
                identifier, size, data = struct.unpack("=IB3x8s", raw)
                frames.append((identifier, data))
                if identifier == 0x4AF and size == 1 and data[0] == 1:
                    version = bytearray(88)
                    version[:8], version[60:68] = b"H-V1.2-1", b"S-V1.9-1"
                    for i in range(0, 88, 8): send(0x4AF, version[i:i+8])
                elif identifier == 0x151:
                    state["control"], state["motion"] = data[0], data[1]
            if state["feedback"]:
                for i in range(3): send(0x2A5+i, struct.pack(">ii", *encoded[i*2:i*2+2]))
                send(0x2A8, bytes([0, 0, 0, 0, 0, 0, 64, 0]))
                send(0x2A1, bytes([2 if state["teaching"] == 1 else state["control"], 0,
                                    state["motion"], state["teaching"], 0, 0, 0, 0]))
                for i in range(6):
                    if time.monotonic() >= motors_ready_at:
                        send(0x251+i, struct.pack(">hhi", 0, 0, round(q[i]*1000)))
                    send(0x261+i, bytes([0, 0, 0, 0, 0, 64, 0, 0]))
            stop.wait(.003)

    worker = threading.Thread(target=firmware)
    worker.start()
    log = tmp_path / "launch.log"
    with log.open("w") as stream:
        process = subprocess.Popen(["ros2", "launch", "piper_control", "control.launch.py",
                                    "backend:=hardware", f"config:={path}"], cwd=tmp_path,
                                   stdout=stream, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                                   start_new_session=True)
    t = Ros2Transport(config["namespace"], node_name="can_test_client")
    try:
        t.ready()
        assert t.read()["positions"] == pytest.approx(q)
        assert t.read()["firmware_joint_positions"] == pytest.approx([x - .015 for x in q], abs=.00002)
        assert t.read()["position_source"] == "motor_0x251_0x256"
        assert not t.read()["command_ready"]
        assert not any(i in (0x471, 0x150, 0x151) or 0x15A <= i <= 0x15F for i, _ in frames), log.read_text()
        t.set_enabled(True)
        t.select("forward_position_controller")
        target = q.copy(); target[0] += .01
        t.position(target)
        wait_for(lambda: sum(0x15A <= i <= 0x15F for i, _ in frames) > 60, log.read_text)
        state["teaching"] = 1
        wait_for(lambda: t.read().get("physical_teach", {}).get("active"), log.read_text)
        time.sleep(.1)
        count = len(frames)
        t.position(target)
        time.sleep(.15)
        assert not any(0x15A <= i <= 0x15F or i in (0x150, 0x151, 0x471) for i, _ in frames[count:]), log.read_text()
        state.update(teaching=2, control=2)
        wait_for(lambda: not t.read()["physical_teach"]["active"], log.read_text)
        wait_for(lambda: not t.read()["ros2_control"]["stopping"], log.read_text)
        t.set_enabled(True)
        t.set_freedrive(True)
        wait_for(lambda: t.read()["freedrive"]["active"], log.read_text)
        t.set_freedrive(False)
        t.select("forward_position_controller")
        state["feedback"] = False
        wait_for(lambda: not t.read()["connected"] and not t.read()["command_ready"], log.read_text)
        wait_for(lambda: not t.read()["ros2_control"]["claimed"], log.read_text)
        assert t.read()["errors"]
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
        if process.poll() is None:
            os.killpg(process.pid, signal.SIGINT)
            try: process.wait(timeout=12)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL); process.wait(timeout=3)
        t.close()
        stop.set(); worker.join(timeout=3); bus.close()
