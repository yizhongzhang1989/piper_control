"""Real ROS gateway and leases, with stationary test feedback (no physical arm)."""

import concurrent.futures
import os
import time
import uuid

import pytest
from fastapi.testclient import TestClient
from piper_control.controller import RobotController
from piper_control.dashboard import create_dashboard
from piper_control.model import RobotModel
from piper_control.ros_bridge import RosBridge
from piper_control.settings import RuntimeSettings
from robot_application_toolkit.ros_state import RosRobotClient
from test_controller import StationaryFeedback

pytestmark = pytest.mark.skipif(
    os.environ.get("PIPER_TEST_ROS") != "1", reason="isolated DDS required"
)


def test_dashboard_ros_sessions_settings_download_and_lease_expiry(tmp_path):
    assert int(os.environ["ROS_DOMAIN_ID"]) not in (0, 42)
    namespace = "/gateway_" + uuid.uuid4().hex
    backend = StationaryFeedback()
    backend.name = "fixture"
    controller = RobotController(backend, RobotModel())
    controller._settings = RuntimeSettings(controller, tmp_path)
    document = tmp_path / "report.json"
    document.write_text('{"fixture":true}')
    controller.calibration_file = lambda job_id, name: document
    controller.start()
    bridge = RosBridge(controller, namespace=namespace)
    try:
        with TestClient(create_dashboard(namespace)) as ui:
            # Cleanup executors keep the namespace without duplicating the fixed role name.
            with ui.app.state.ros_client.fork() as cleanup:
                assert cleanup._node.get_namespace() == namespace
                assert cleanup._node.get_name() != "dashboard"
                assert cleanup.info()["joint_names"]
            assert ui.get("/api/info").status_code == 200
            assert not controller.control_lease.snapshot()["active"]
            assert ui.get("/api/calibration").status_code == 200
            assert ui.get("/api/calibration/test/files/report.json").json() == {"fixture": True}
            assert (
                ui.post("/api/movej", json={"positions": [0.1, 0.5, -0.5, 0, 0.2, 0]}).status_code
                == 409
            )
            lease = ui.post("/api/control/acquire", json={"owner": "first", "ttl_s": 3}).json()
            headers = {"X-Control-Token": lease["token"]}
            assert ui.post("/api/control/acquire", json={"owner": "second"}).status_code == 409
            assert (
                ui.post("/api/settings/save", json={"name": "gateway"}, headers=headers).status_code
                == 200
            )
            assert ui.get("/api/settings/profiles/gateway").status_code == 200
            assert (
                ui.post(
                    "/api/settings/save",
                    json={"name": "invalid"},
                    headers={"X-Control-Token": "wrong"},
                ).status_code
                == 409
            )

            def renew(token):
                return ui.post(
                    "/api/control/renew", json={"ttl_s": 3}, headers={"X-Control-Token": token}
                ).status_code

            with concurrent.futures.ThreadPoolExecutor(4) as pool:
                tokens = [lease["token"], "wrong"] * 4
                assert list(pool.map(renew, tokens)) == [200, 409] * 4
            task = ui.post(
                "/api/movej",
                json={"positions": [0.1, 0.5, -0.5, 0, 0.2, 0], "duration": 4},
                headers=headers,
            ).json()
            assert task["status"] == "running"
        # Dashboard process loss doesn't close controller; its abandoned lease expires and holds.
        deadline = time.monotonic() + 5
        while time.monotonic() < deadline and controller.motion(task["id"])["status"] == "running":
            time.sleep(0.02)
        assert controller.motion(task["id"])["status"] == "cancelled"
        with RosRobotClient(namespace=namespace) as client:
            assert client.info()["joint_names"]
            assert client.state()["connected"]
            token_before, instance_before = client.control_token, client.server_instance
            scoped = client.scoped("request-only")
            scoped._rpc("info")
            assert (client.control_token, client.server_instance) == (token_before, instance_before)
            assert scoped.state()["connected"]
            scoped.close()
            with pytest.raises(RuntimeError, match="closed"):
                scoped._rpc("info")
            assert client.info()["joint_names"]
            scoped = client.scoped()
            client.close()
            with pytest.raises(RuntimeError, match="closed"):
                scoped._rpc("info")
    finally:
        bridge.close()
        controller.close()
