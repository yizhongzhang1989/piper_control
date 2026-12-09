"""Corrected model consistency through real DDS, controller actions, TF and HTTP."""

import copy
import hashlib
import os
import urllib.request

import numpy as np
import pytest
from test_instance_kinematics import calibrated  # noqa: F401
from test_ros2_control_ros import runtime, wait_for  # noqa: F401

pytestmark = pytest.mark.skipif(
    os.getenv("PIPER_TEST_ROS2_CONTROL") != "1", reason="isolated DDS integration required"
)


@pytest.mark.parametrize("runtime", ["calibrated"], indirect=True)
def test_corrected_model_drives_native_api_tf_and_dashboard(runtime, calibrated):
    from rclpy.time import Time
    from tf2_ros import Buffer, TransformListener
    from piper_control.model import matrix_from_pose
    from robot_application_toolkit.kinematic_calibration import UrdfChain

    transport, client, port, _, log, _ = runtime
    _, model, _, _ = calibrated
    info, state = client.info(), client.state()
    assert not state["enabled"] and not state["control_lease"]["active"]
    assert info["model_sha256"] == state["frames"]["model_sha256"] == model.calibration["model_sha256"]
    raw = wait_for(lambda: urllib.request.urlopen(
        f"http://127.0.0.1:{port}/robot/model.urdf", timeout=5
    ).read(), log.read_text)
    assert hashlib.sha256(raw).hexdigest() == info["model_sha256"]
    view = UrdfChain(raw, base_link="base_link", tip_link="link6")
    buffer = Buffer(node=transport.node)
    listener = TransformListener(buffer, transport.node, spin_thread=False)
    prefix = transport.namespace.strip("/") + "/"
    try:
        client.acquire_control("instance-model-verification", ttl_s=30)
        client.enable()
        motion = client.movej([.1, .7, -.8, .2, .3, .1], duration=1)
        wait_for(lambda: client.motion(motion["id"])["status"] != "running", log.read_text)
        assert client.motion(motion["id"])["status"] == "succeeded"
        state = client.state()
        target = copy.deepcopy(state["tcp_pose"])
        target["position"][0] += .001
        motion = client.movel(target, duration=1)
        wait_for(lambda: client.motion(motion["id"])["status"] != "running", log.read_text)
        assert client.motion(motion["id"])["status"] == "succeeded"
        state = client.state()
        np.testing.assert_allclose(matrix_from_pose(state["tcp_pose"]),
                                   view.forward(state["positions"]) @ model.tool_transform, atol=1e-10)
        np.testing.assert_allclose(state["tcp_pose"]["position"], target["position"], atol=1e-4)
        wait_for(lambda: buffer.can_transform(prefix + "base_link", prefix + "link6", Time()), log.read_text)
        transform = buffer.lookup_transform(prefix + "base_link", prefix + "link6", Time()).transform
        measured_tf = matrix_from_pose(dict(
            position=[transform.translation.x, transform.translation.y, transform.translation.z],
            orientation=[transform.rotation.x, transform.rotation.y, transform.rotation.z, transform.rotation.w],
        ))
        np.testing.assert_allclose(measured_tf, view.forward(state["positions"]), atol=1e-4)
        client.release_control()
    finally:
        listener.unregister()
