"""Piper's standard Cartesian sequence provider over ros2_control execution."""

import copy
import threading
import time
from contextlib import contextmanager
from dataclasses import dataclass

import numpy as np
from robot_application_toolkit.control_lease import control_scope
from robot_application_toolkit.motion_planning import matrix_pose
from robot_application_toolkit.motion_sequence import parse_sequence
from robot_application_toolkit.sequence_evidence import SequenceEvidence
from robot_application_toolkit.sequence_planning import SequenceLimits, plan_sequence

PIPELINE = "joint_spline_sequence"


class LinkModel:
    """Freeze the loaded kinematics, with the requested constrained link point."""

    def __init__(self, model, link, offset):
        self.model = copy.copy(model)
        self.names, self.lower, self.upper, self.velocity = (
            list(model.names),
            model.lower.copy(),
            model.upper.copy(),
            model.velocity.copy(),
        )
        if link not in ("link6", "tcp"):
            raise ValueError("Piper sequence link must be link6 or tcp")
        self.model.tool_transform = model.tool_transform.copy()
        self.model.tcp_offset = model.tcp_offset.copy()
        self.model.angle_offsets = model.angle_offsets.copy()
        # model.forward/inverse address the active TCP; convert on the driver
        # side, never by importing a model into the verification application.
        self.point_from_tcp = np.eye(4) if link == "tcp" else np.linalg.inv(model.tool_transform)
        translation = np.eye(4)
        translation[:3, 3] = offset
        self.point_from_tcp = self.point_from_tcp @ translation
        self.tcp_from_point = np.linalg.inv(self.point_from_tcp)

    def forward(self, q):
        return self.model.forward(q) @ self.point_from_tcp

    def inverse(self, transform, seed):
        return self.model.inverse(transform @ self.tcp_from_point, seed)


@dataclass
class Prepared:
    response: object
    identity: tuple
    start: np.ndarray
    sequence_plan: object
    sequence: object
    model: object
    joint_tolerances: np.ndarray


class PiperSequenceProvider:
    def __init__(self, robot, config):
        self.robot = robot
        self.evidence = SequenceEvidence()
        if set(config) != {"joint_acceleration", "linear_velocity", "angular_velocity"}:
            raise ValueError(
                "Sequence planning needs explicit joint acceleration and Cartesian rate bases"
            )
        self.config = copy.deepcopy(config)
        self.limits()  # Fail startup before advertising an unusable endpoint.

    def limits(self):
        robot = self.robot
        return SequenceLimits(
            tuple(float(v) for v in np.minimum(robot.model.velocity, robot.planner.velocity)),
            tuple(self.config["joint_acceleration"]),
            self.config["linear_velocity"],
            self.config["angular_velocity"],
        )

    def profile(self):
        limits = self.limits()
        return dict(
            evidence_schema=1,
            start_tolerances=[1e-4] * len(self.robot.model.names),
            planning_service="plan_sequence_path",
            sequence_action="sequence_move_group",
            pipeline=PIPELINE,
            group="arm",
            base_frame="base_link",
            link="link6",
            links=["link6", "tcp"],
            min_items=1,
            max_items=1024,
            velocity_scale=[0.01, 1.0],
            acceleration_scale=[0.01, 1.0],
            planners=["LIN", "CIRC"],
            blending="tangent_only",
            planned_trajectory_timing="timed_joint_spline",
            collision_checked=False,
            producer_heartbeat=True,
            producer_heartbeat_timeout_s=1.5,
            execution=dict(
                planner="driver_joint_spline",
                controller="follow_joint_trajectory",
                cancel="goal_uuid",
                completion="hold_and_release",
                producer_loss="hold_and_release",
            ),
            observation=dict(
                source="FollowJointTrajectory.feedback.actual",
                position="measured_joints_fk",
                rates=[],
            ),
            rate_basis=dict(
                source="URDF joint velocity and explicit sequence planning configuration",
                joint_velocity=list(limits.velocity),
                joint_acceleration=list(limits.acceleration),
                linear_velocity=limits.linear_velocity,
                angular_velocity=limits.angular_velocity,
                units="rad/s, rad/s^2, m/s, rad/s; planning references, not measured motor maxima",
            ),
        )

    def identity(self):
        robot = self.robot
        return robot._epoch, robot._frame_revision, robot.settings()["revision"]

    def snapshot(self):
        robot = self.robot
        state = robot.state()
        if (
            not state.get("connected")
            or state.get("feedback_age", float("inf")) > robot.feedback_timeout
        ):
            raise RuntimeError("Fresh Piper feedback required for sequence planning")
        if (
            state.get("errors")
            or state.get("freedrive", {}).get("active")
            or state.get("physical_teach", {}).get("active")
        ):
            raise RuntimeError("Piper must be healthy and outside teaching mode")
        if robot._plan is not None or robot._stream_time is not None:
            raise RuntimeError("Piper already has an active motion")
        if max(abs(v) for v in state["velocities"]) > robot.goal_velocity_tolerance:
            raise RuntimeError("Piper must be stationary for sequence planning")
        if state.get("fixed_target_torque_probe", {}).get("configured"):
            raise RuntimeError("Sequence motion is unavailable in the fixed-target probe mode")
        return state

    def prepare(self, request):
        from builtin_interfaces.msg import Duration
        from moveit_msgs.msg import MotionSequenceResponse, MoveItErrorCodes, RobotTrajectory
        from trajectory_msgs.msg import JointTrajectoryPoint

        sequence = parse_sequence(request, max_items=1024, pipelines=[PIPELINE])
        if sequence.group != "arm" or sequence.base_frame != "base_link":
            raise ValueError("Piper sequence requires arm / base_link")
        robot = self.robot
        with robot._lock:
            state = self.snapshot()
            identity = self.identity()
            model = LinkModel(robot.model, sequence.link, sequence.target_offset)
            limits = self.limits()
        if set(sequence.joint_names) != set(model.names):
            raise ValueError("Sequence joints differ from the loaded Piper model")
        start = np.asarray(
            [sequence.start_positions[sequence.joint_names.index(n)] for n in model.names]
        )
        if np.max(abs(start - state["positions"])) > 1e-4:
            raise RuntimeError("Sequence start differs from the measured Piper state")
        deadline = time.monotonic() + sequence.planning_time

        def check():
            if time.monotonic() >= deadline:
                raise RuntimeError("Sequence planning exceeded its allowed time")
            if robot._closed.is_set():
                raise RuntimeError("Piper controller is closing")

        planned = plan_sequence(model, sequence, limits, check=check)
        with robot._lock:
            latest = self.snapshot()
            if self.identity() != identity or np.max(abs(start - latest["positions"])) > 1e-4:
                raise RuntimeError("Piper start or configuration changed while planning")
        response = MotionSequenceResponse()
        response.error_code.val = MoveItErrorCodes.SUCCESS
        response.sequence_start.joint_state.name = model.names
        response.sequence_start.joint_state.position = start.tolist()
        trajectory = RobotTrajectory()
        trajectory.joint_trajectory.joint_names = model.names
        for t, q, v in zip(planned.plan.times, planned.plan.positions, planned.plan.velocities):
            ns = round(t * 1e9)
            trajectory.joint_trajectory.points.append(
                JointTrajectoryPoint(
                    positions=q.tolist(),
                    velocities=v.tolist(),
                    time_from_start=Duration(sec=ns // 10**9, nanosec=ns % 10**9),
                )
            )
        response.planned_trajectories = [trajectory]
        return Prepared(
            response, identity, start, planned, sequence, model, robot.joint_goal_tolerances.copy()
        )

    @contextmanager
    def execution(self, prepared, goal_id, check):
        robot = self.robot
        with robot._lock:
            state = self.snapshot()
            if not state["enabled"]:
                raise RuntimeError("Sequence execution requires an already enabled Piper")
            if (
                self.identity() != prepared.identity
                or np.max(abs(prepared.start - state["positions"])) > 1e-4
            ):
                raise RuntimeError("Piper start or configuration changed before execution")
            lease = robot.acquire_control("moveit:" + goal_id, 30.0)
        sequence = prepared.sequence
        self.evidence.begin(
            goal_id,
            joint_names=prepared.model.names,
            base_frame=sequence.base_frame,
            link=sequence.link,
            target_offset=sequence.target_offset,
        )
        observed = TrajectoryObservations(prepared, self.evidence, goal_id)
        succeeded = held = False
        with control_scope(lease["token"]):
            try:
                check()
                with robot._lock:
                    actual, epoch = robot._prepare()
                    if np.max(abs(actual - prepared.start)) > 1e-4:
                        raise RuntimeError("Piper moved during controller attachment")
                    check()
                    task = robot._submit(
                        prepared.sequence_plan.plan,
                        "moveit_sequence",
                        epoch,
                        feedback_callback=observed.feedback,
                    )
                run = PiperSequenceRun(robot, task["id"], observed)
                yield run
                succeeded = run.succeeded
            finally:
                try:
                    robot.stop()
                    # The existing hold closes the hardware gate and deactivates
                    # standard controllers. Wait for its measured state publication.
                    deadline = time.monotonic() + 1.0
                    while True:
                        state = robot.backend.read()
                        graph = state.get("ros2_control", {})
                        if (
                            state.get("connected")
                            and not state.get("command_ready")
                            and not any(
                                graph.get(k, True) for k in ("armed", "claimed", "stopping")
                            )
                        ):
                            held = True
                            break
                        if time.monotonic() >= deadline:
                            raise RuntimeError("Piper sequence hold/release is unconfirmed")
                        time.sleep(0.01)
                finally:
                    observed.close()
                    self.evidence.finish(
                        goal_id,
                        succeeded=succeeded,
                        stop_confirmed=held,
                        final_generation=robot._epoch if held else None,
                    )
                    # External stop may already have revoked the lease. Do not
                    # clear its latch: the next explicit acquisition recovers it.
                    if robot.control_lease.snapshot()["active"]:
                        robot.control_lease.release()
                    robot.backend.watchdog(False)


class TrajectoryObservations:
    """Actual JTC feedback; desired time selects a window, never a measured pose.

    Nearest observed endpoint in each disjoint time window is retained. Missing
    or distant observations remain failed evidence, including the last segment.
    Firmware SpeedL/AccL do not exist for this pipeline and are never invented.
    """

    def __init__(self, prepared, evidence, goal_id):
        self.prepared, self.evidence, self.goal_id = prepared, evidence, goal_id
        ends = prepared.sequence_plan.segment_end_times
        self.boundaries = [(a + b) / 2 for a, b in zip(ends, ends[1:])]
        self.lock = threading.RLock()
        self.index, self.best, self.error = 0, None, None
        self.closed, self.last_time = False, -1.0

    def check(self):
        with self.lock:
            if self.error:
                raise RuntimeError(self.error)

    def _append(self):
        record = self.best or dict(
            segment=self.index,
            positions=None,
            constrained_pose=None,
            endpoint_observed=False,
            distance_m=None,
            timestamp_ms=None,
            measured_speeds=None,
            source="FollowJointTrajectory.feedback.actual",
            samples=0,
        )
        self.evidence.append(self.goal_id, record)
        self.index += 1
        self.best = None

    def feedback(self, message):
        with self.lock:
            if self.closed or self.error:
                return
            try:
                feedback = message.feedback
                names = list(feedback.joint_names)
                if names != self.prepared.model.names:
                    raise ValueError("Joint trajectory feedback identity changed")
                q = np.asarray(feedback.actual.positions)
                if q.shape != self.prepared.start.shape or not np.isfinite(q).all():
                    raise ValueError("Invalid actual trajectory positions")
                phase = feedback.desired.time_from_start
                t = phase.sec + phase.nanosec * 1e-9
                if t < self.last_time:
                    raise ValueError("Trajectory feedback phase moved backwards")
                self.last_time = t
                while self.index < len(self.boundaries) and t > self.boundaries[self.index]:
                    self._append()
                pose = matrix_pose(self.prepared.model.forward(q))
                target = self.prepared.sequence.segments[self.index]
                distance = float(np.linalg.norm(np.asarray(pose["position"]) - target.position))
                expected, _ = self.prepared.sequence_plan.plan.sample(
                    self.prepared.sequence_plan.segment_end_times[self.index]
                )
                endpoint = distance <= 0.003 and (
                    bool(target.blend_radius)
                    or bool(np.all(abs(q - expected) <= self.prepared.joint_tolerances))
                )
                better = self.best is None or (endpoint, -distance) > (
                    self.best["endpoint_observed"],
                    -self.best["distance_m"],
                )
                if better:
                    stamp = feedback.header.stamp
                    self.best = dict(
                        segment=self.index,
                        positions=q.tolist(),
                        constrained_pose=pose,
                        timestamp_ms=(stamp.sec * 10**9 + stamp.nanosec) / 10**6,
                        source="FollowJointTrajectory.feedback.actual",
                        samples=1,
                        phase_time_s=t,
                        phase_time_source="feedback.desired.time_from_start",
                        endpoint_observed=endpoint,
                        distance_m=distance,
                        measured_speeds=None,
                        joint_velocities=list(feedback.actual.velocities),
                    )
            except Exception as exc:
                self.error = str(exc)

    def complete(self):
        with self.lock:
            self.check()
            if not self.closed:
                while self.index < len(self.prepared.sequence.segments):
                    self._append()
                self.closed = True

    def close(self):
        with self.lock:
            self.closed = True


class PiperSequenceRun:
    def __init__(self, robot, motion_id, observations):
        self.robot, self.motion_id = robot, motion_id
        self.observations = observations
        self.succeeded = False

    def poll(self):
        self.observations.check()
        self.robot.renew_control(30.0)
        status = self.robot.motion(self.motion_id)
        if status["status"] not in ("running", "succeeded"):
            raise RuntimeError(status.get("error") or "Piper sequence interrupted")
        self.succeeded = status["status"] == "succeeded"
        if self.succeeded:
            self.observations.complete()
        return status["status"]
