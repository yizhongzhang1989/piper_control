"""Real JTC, forward and HTTP recorder on an isolated simulated plant."""

import json
import os
from pathlib import Path
from urllib.request import Request, urlopen

import numpy as np
import pytest
import test_ros2_control_ros as standard
import yaml
from test_ros2_control_ros import action_goal, wait_for

pytestmark = standard.pytestmark
runtime = standard.runtime

PROFILE = yaml.safe_load(
    (Path(__file__).parents[1] / "config/profiles/arm_2_precision.yaml").read_text()
)


NATIVE = yaml.safe_load(
    (Path(__file__).parents[1] / "config/profiles/arm_2_native.yaml").read_text()
)


@pytest.mark.parametrize(
    "runtime", [dict(p, _launch_max_velocity=0.3) for p in (PROFILE, NATIVE)], indirect=True
)
def test_precision_record_replay_and_stop(runtime):
    t, client, port, _, log, _ = runtime

    def post(endpoint, body):
        request = Request(
            f"http://127.0.0.1:{port}/api/precision/{endpoint}",
            data=json.dumps(body).encode(),
            headers={"Content-Type": "application/json"},
        )
        with urlopen(request, timeout=8) as response:
            return json.load(response)

    assert not t.read()["enabled"] and not t.read()["precision_mit"]["seeded"]
    assert client.info()["precision_mit"]
    wait_for(lambda: "Uvicorn running" in log.read_text(), log.read_text)
    with urlopen(f"http://127.0.0.1:{port}/precision.js") as response:
        assert b"precision/" in response.read()
    runs = []
    for _ in range(2):
        meta = post("start", {})
        assert not t.read()["command_ready"]
        t.set_enabled(True)
        t.select("joint_trajectory_controller")
        q = list(t.read()["positions"])
        for angle in (0.61, 0.49):
            q[1] = angle
            result = t.wait(action_goal(t, q, 1.2).get_result_async())
            assert result.status == 4, (result, t.read()["errors"])
        t.hold()
        wait_for(lambda: not t.read()["ros2_control"]["claimed"], log.read_text)
        held = t.read()["precision_mit"]
        assert held["velocity_rad_s"] == [0.0] * 6
        assert np.max(np.abs(held["support_nm"])) > 0
        data = post("finish", meta)
        assert "error" not in data and len(data["rows"]) > 300
        runs.append(data)
    gravity = post("gravity", dict(runs=runs[:1]))
    assert not gravity["accepted"] and "2" in gravity["axes"]
    assert yaml.safe_load(gravity["model"])["arm_id"] == "piper"
    report = post("fit", dict(train=runs[0], validation=runs[1]))
    assert not report["accepted"] and report["backend"] == "ros2_control_sim"
    assert yaml.safe_load(report["profile"])["precision_mit"]["arm_id"] == "piper"
    for key in ("support_nm", "motor_target_rad", "velocity_rad_s", "integral_nm", "outer_nm"):
        assert t.read()["precision_mit"][key] == held[key]
    t.set_enabled(True)
    t.select("forward_position_controller")
    q = np.array(t.read()["positions"])
    q[0] += 0.015
    t.position(q)
    wait_for(lambda: abs(t.read()["positions"][0] - q[0]) < 0.002, log.read_text)
    t.hold()
    wait_for(lambda: not t.read()["command_ready"])
    assert t.read()["precision_mit"]["velocity_rad_s"] == [0.0] * 6
    if os.getenv("PIPER_TEST_BROWSER") == "1":
        from playwright.sync_api import expect, sync_playwright

        with sync_playwright() as pw:
            browser = pw.chromium.launch(args=["--no-sandbox", "--enable-unsafe-swiftshader"])
            page = browser.new_page()
            page.goto(f"http://127.0.0.1:{port}/#calibration")
            for name, run in zip(("train", "validation"), runs):
                page.locator("#precision-" + name).set_input_files(
                    dict(
                        name=name + ".json",
                        mimeType="application/json",
                        buffer=json.dumps(run).encode(),
                    )
                )
            page.click("#precision-fit")
            expect(page.locator("#precision-axes tr")).to_have_count(6)
            with page.expect_download() as downloaded:
                page.click("#precision-profile")
            candidate = yaml.safe_load(downloaded.value.path().read_text())
            assert candidate["actuation_mode"] == "mit"
            assert "gravity_sha256" not in candidate["precision_mit"]
            assert not t.read()["command_ready"] and not client.state()["control_lease"]["active"]
            browser.close()
