"""The same public MoveIt client executing Piper's real ros2_control simulator."""

import os
import time

import numpy as np
import pytest

pytest.importorskip("moveit_msgs.action")

import test_ros2_control_ros
from action_msgs.msg import GoalStatus
from moveit_msgs.msg import MoveItErrorCodes
from robot_application_toolkit.moveit_client import MoveItSequenceClient
from test_moveit_sequence import START, sequence
from test_ros2_control_ros import controllers, wait_for

from piper_control.model import RobotModel
from piper_control.moveit_sequence import LinkModel

runtime = test_ros2_control_ros.runtime

pytestmark = pytest.mark.skipif(
    os.environ.get("PIPER_TEST_ROS2_CONTROL") != "1", reason="isolated DDS simulation only"
)


@pytest.mark.parametrize("finish", ["complete", "cancel", "heartbeat", "external-stop"])
def test_standard_sequence_executes_and_releases(runtime, finish):
    transport, robot, _, _, log, _ = runtime
    robot.acquire_control("sequence-test-setup", ttl_s=30.0)
    robot.enable()
    task = robot.movej(START)
    wait_for(lambda: robot.motion(task["id"])["status"] == "succeeded", log.read_text)
    robot.release_control()
    info = robot.info()
    assert info["moveit_sequence"]["pipeline"] == "joint_spline_sequence"
    assert info["moveit_sequence"]["rate_basis"]["joint_acceleration"] == [3.0] * 6
    model = LinkModel(RobotModel(), "link6", (0, 0, 0))
    # The start follows actual simulator feedback, not an application-side FK guess.
    request = sequence(
        model,
        rounded=True,
        speed=1.0 if finish == "complete" else 0.01,
        start=robot.query_state()["positions"],
    )
    client = MoveItSequenceClient(
        transport.node,
        planning_service=robot.namespace + "/plan_sequence_path",
        sequence_action=robot.namespace + "/sequence_move_group",
    )
    assert client.ready(4)
    preview = client.preview(request.message())
    assert preview.error_code.val == MoveItErrorCodes.SUCCESS, log.read_text()
    points = preview.planned_trajectories[0].joint_trajectory.points
    assert points[-1].time_from_start.sec + points[-1].time_from_start.nanosec * 1e-9 > 0
    assert controllers(transport)["joint_trajectory_controller"] == "inactive"
    receipt = client.execute(request.message())
    with pytest.raises(TimeoutError):
        receipt.wait(0.08)
    wait_for(
        lambda: controllers(transport)["joint_trajectory_controller"] == "active", log.read_text
    )
    with pytest.raises(RuntimeError, match="control"):
        robot.movej(START)
    if finish == "cancel":
        receipt.cancel()
    elif finish == "external-stop":
        robot.stop()
    elif finish == "heartbeat":
        time.sleep(2)
    result = receipt.wait(12)
    expected = (
        GoalStatus.STATUS_SUCCEEDED
        if finish == "complete"
        else GoalStatus.STATUS_CANCELED
        if finish == "cancel"
        else GoalStatus.STATUS_ABORTED
    )
    assert result.status == expected, log.read_text()
    if finish == "complete":
        assert result.result.response.error_code.val == MoveItErrorCodes.SUCCESS
        assert np.max(abs(np.asarray(transport.read()["positions"]) - points[-1].positions)) < 0.01
    evidence = robot.motion(receipt.id)
    assert evidence["stop_confirmed"]
    assert evidence["status"] == ("succeeded" if finish == "complete" else "aborted")
    if finish == "complete":
        observed = evidence["completed"]
        assert len(observed) == len(request.segments)
        assert all(r["source"] == "FollowJointTrajectory.feedback.actual" for r in observed)
        assert all(r["endpoint_observed"] and r["timestamp_ms"] > 0 for r in observed), observed
        assert all(r["measured_speeds"] is None for r in observed)
    state = transport.read()
    assert state["enabled"] and not state["command_ready"]
    assert not any(state["ros2_control"][k] for k in ("armed", "claimed", "stopping"))
    assert controllers(transport)["joint_trajectory_controller"] == "inactive"
    client.close()
    # An explicit new producer can regain control; the old goal never resumes.
    robot.acquire_control("after-sequence", ttl_s=3)
    robot.enable()
    robot.release_control()


def test_disabled_sequence_goal_cannot_power_on(runtime):
    transport, robot, _, _, log, _ = runtime
    model = LinkModel(RobotModel(), "link6", (0, 0, 0))
    # First place the simulated arm in a nonsingular configuration, then disable.
    robot.acquire_control("disabled-test-setup", ttl_s=30.0)
    robot.enable()
    task = robot.movej(START)
    wait_for(lambda: robot.motion(task["id"])["status"] == "succeeded", log.read_text)
    robot.disable()
    robot.release_control()
    request = sequence(model, start=robot.query_state()["positions"])
    client = MoveItSequenceClient(
        transport.node,
        planning_service=robot.namespace + "/plan_sequence_path",
        sequence_action=robot.namespace + "/sequence_move_group",
    )
    assert client.ready(3)
    result = client.execute(request.message()).wait(5)
    assert result.status == GoalStatus.STATUS_ABORTED
    assert not transport.read()["enabled"] and not transport.read()["command_ready"]
    assert controllers(transport)["joint_trajectory_controller"] == "inactive"
    client.close()


@pytest.mark.parametrize("path_mode", ["straight", "rounded"])
def test_same_feature_application_uses_piper_simulated_driver(
    runtime, tmp_path, monkeypatch, path_mode
):
    """Shared task + actual ROS/JTC simulator; synthetic cameras/board, no CAN.

    Only this test replaces the task's hardware-mode boundary. The driver remains
    backend:=sim and the replacement explicitly rejects real hardware. There is
    no corresponding production parameter or simulated hardware admission path.
    """
    from types import SimpleNamespace

    from robot_calibration_ros.tcp_verification import sequence_run as application
    from robot_calibration_ros.tcp_verification.geometry import cartesian_route
    from robot_calibration_ros.tcp_verification.ros_sequence import compile_sequence
    from robot_calibration_ros.tcp_verification.rounded import rounded_route
    from robot_calibration_ros.tcp_verification.sequence_state import identity, tool_pose

    transport, robot, _, _, log, _ = runtime
    assert robot.info()["backend"] == "simulation"
    assert int(os.environ["ROS_DOMAIN_ID"]) not in (0, 42, 187)
    robot.acquire_control("synthetic-feature-setup", ttl_s=30.0)
    robot.enable()
    task = robot.movej(START)
    wait_for(lambda: robot.motion(task["id"])["status"] == "succeeded", log.read_text)
    robot.release_control()
    profile = robot.info()["moveit_sequence"]
    state = robot.query_state()
    tool = dict(position=[0.012, -0.004, 0.02], orientation=[0.5, 0.5, 0.5, 0.5])
    mount, pose = tool_pose(state, tool, profile)
    target = list(pose["position"])
    target[2] -= 0.015
    other = [target[0] + 0.008, target[1], target[2]]
    board = dict(
        reference=dict(xyz=[target, other]),
        targets=[dict(index=i, point_m=p) for i, p in enumerate((target, other))],
        visit_speeds=dict(traverse=50, approach=60, lift=100, **{"return": 100}),
        visit_accelerations=dict(traverse=30, approach=35, lift=100, **{"return": 100}),
        point_distance_mm=0.0,
    )
    route = rounded_route if path_mode == "rounded" else cartesian_route
    steps = route(board, pose["position"], pose["orientation"])
    compiled = compile_sequence(
        profile, state["joint_names"], state["positions"], mount, tool, steps
    )
    plan = dict(
        steps=steps,
        board=board,
        controller_identity=identity(state),
        sequence_profile=profile,
        start_tcp_m=pose["position"],
        tool=dict(definition=tool),
    )
    original_health = application.healthy

    def simulator_health(observation, **kwargs):
        assert observation["backend"] == "simulation", (
            "This test must never consume physical hardware"
        )
        original_health(dict(observation, backend="hardware"), **kwargs)
        return observation

    monkeypatch.setattr(application, "healthy", simulator_health)

    class Camera:
        sequence = 0

        def read(self, **kwargs):
            self.sequence += 1
            return SimpleNamespace(
                sequence=self.sequence,
                image=np.zeros((8, 8, 3), np.uint8),
                received_monotonic=time.monotonic(),
                received_at_unix=time.time(),
                connection_id=1,
            )

    client = MoveItSequenceClient(
        transport.node,
        planning_service=robot.namespace + "/plan_sequence_path",
        sequence_action=robot.namespace + "/sequence_move_group",
    )
    try:
        assert client.ready(3)
        preview = client.preview(compiled.request.message())
        assert preview.error_code.val == MoveItErrorCodes.SUCCESS, log.read_text()
        run = application.SequenceRun(
            plan,
            compiled,
            robot,
            client,
            dict(top=Camera(), wrist=Camera()),
            SimpleNamespace(freeze=lambda _: board, check_reviewed=lambda a, b: None),
            tmp_path,
            lambda: True,
        )
        result = run.run()
        assert result["status"] == "completed" and result["stop_confirmed"]
        assert result["position_verified"] and len(result["completed"]) == 2
        assert (
            len(result["observations"]) == len(compiled.request.segments) and run.phase == "return"
        )
        assert all(
            r["source"] == "FollowJointTrajectory.feedback.actual" for r in result["observations"]
        )
        assert run.speed_l is None and run.acc_l is None
        assert robot.query_state()["backend"] == "simulation"
        assert np.linalg.norm(np.asarray(result["final_tcp_m"]) - pose["position"]) < 0.003
    finally:
        client.close()
