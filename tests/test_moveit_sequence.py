"""Actual Piper kinematics, full tool transforms and phase-local reference limits."""

from dataclasses import replace

import numpy as np
import pytest
from robot_application_toolkit.motion_sequence import CartesianSegment, CartesianSequence
from robot_application_toolkit.sequence_planning import SequenceLimits, plan_sequence
from scipy.spatial.transform import Rotation

from piper_control.model import RobotModel
from piper_control.moveit_sequence import PIPELINE, LinkModel

START = [0.1, 0.7, -0.8, 0.2, 0.3, 0.1]


def sequence(model, *, rounded=False, speed=1.0, acceleration=1.0, start=START):
    t = model.forward(start)
    p = t[:3, 3]
    orientation = tuple(Rotation.from_matrix(t[:3, :3]).as_quat().tolist())

    def item(delta, **kwargs):
        return CartesianSegment(
            tuple((p + delta).tolist()), orientation, speed, acceleration, **kwargs
        )

    rows = (
        [
            item([0, 0, 0.01], blend_radius=0.001),
            item(
                [0.005, 0, 0.015],
                blend_radius=0.001,
                via=tuple((p + [0.005 * (1 - 2**-0.5), 0, 0.01 + 0.005 * 2**-0.5]).tolist()),
            ),
            item([0.012, 0, 0.015]),
        ]
        if rounded
        else [item([0, 0, 0.004]), item([0, 0, 0])]
    )
    return CartesianSequence(
        "arm",
        "base_link",
        "link6",
        tuple(model.names),
        tuple(start),
        tuple(rows),
        pipeline=PIPELINE,
    )


@pytest.fixture
def model():
    robot = RobotModel(
        tcp_offset=[0.01, -0.02, 0.04],
        tcp_orientation=Rotation.from_euler("xyz", [0.1, 0.2, 0.3]).as_quat(),
    )
    return LinkModel(robot, "link6", (0.002, -0.001, 0.03))


def limits(model):
    return SequenceLimits(tuple(model.velocity.tolist()), (3.0,) * len(model.names), 0.2, 0.8)


@pytest.mark.parametrize("rounded", [False, True])
def test_full_pose_geometry_continuity_and_phase_limits(model, rounded):
    request = sequence(model, rounded=rounded)
    request = replace(
        request,
        segments=tuple(
            replace(row, velocity_scale=v, acceleration_scale=a)
            for row, (v, a) in zip(request.segments, [(0.5, 0.3), (0.6, 0.35), (1.0, 1.0)])
        ),
    )
    result = plan_sequence(model, request, limits(model))
    plan = result.plan
    for i, (row, end, evidence) in enumerate(
        zip(request.segments, result.segment_end_times, result.reference_rates)
    ):
        q, v = plan.sample(end)
        t = model.forward(q)
        assert np.linalg.norm(t[:3, 3] - row.position) < 1e-7
        assert (
            Rotation.from_matrix(t[:3, :3]).inv() * Rotation.from_quat(row.orientation)
        ).magnitude() < 1e-7
        assert np.all(
            np.asarray(evidence["reference_joint_velocity_peak"])
            <= model.velocity * row.velocity_scale
        )
        assert max(evidence["reference_joint_acceleration_peak"]) <= 3 * row.acceleration_scale
        if row.blend_radius:
            assert np.linalg.norm(v) > 1e-3  # A real continuous join, not stop/start concatenation.
            assert np.max(abs(plan.sample(end - 1e-6)[1] - plan.sample(end + 1e-6)[1])) < 1e-4
        else:
            assert np.max(abs(v)) < 1e-10  # Exact feature reversals and final return.
        begin = 0 if i == 0 else result.segment_end_times[i - 1]
        # Independently sample the delivered Hermite reference, not the planner's evidence.
        sampled = np.linspace(begin, end, 2001)
        assert np.all(abs(plan._spline(sampled, 1)) <= model.velocity * row.velocity_scale + 1e-6)
        inner = sampled[1:-1]
        assert np.max(abs(plan._spline(inner, 2))) <= 3 * row.acceleration_scale + 1e-6


def test_velocity_and_acceleration_each_change_actual_timestamps(model):
    base = sequence(model)
    fast = plan_sequence(model, base, limits(model)).plan.duration
    low_v = plan_sequence(model, sequence(model, speed=0.01), limits(model)).plan.duration
    low_a = plan_sequence(model, sequence(model, acceleration=0.01), limits(model)).plan.duration
    assert low_v > fast * 3
    assert low_a > fast * 3


def test_tangent_only_pipeline_rejects_an_unimplemented_fillet(model):
    request = sequence(model)
    request = replace(
        request, segments=(replace(request.segments[0], blend_radius=0.001), request.segments[1])
    )
    with pytest.raises(ValueError, match="tangent"):
        plan_sequence(model, request, limits(model))


def test_model_offset_transform_and_snapshot_do_not_follow_later_tcp_edits():
    original = RobotModel(tcp_offset=[0.01, 0.02, 0.04], tcp_orientation=[0, 0, 1, 0])
    constrained = LinkModel(original, "link6", (0, 0, 0.02))
    flange = original.forward(START) @ np.linalg.inv(original.tool_transform)
    wanted = flange.copy()
    wanted[:3, 3] += flange[:3, :3] @ [0, 0, 0.02]
    assert np.allclose(constrained.forward(START), wanted)
    assert np.max(abs(constrained.inverse(wanted, START) - START)) < 1e-8
    original.tool_transform[:] = np.eye(4)
    original.tcp_offset[:] = 0
    assert np.allclose(constrained.forward(START), wanted)


def test_planning_can_be_interrupted_without_returning_a_partial_plan(model):
    def check():
        raise RuntimeError("producer left")

    with pytest.raises(RuntimeError, match="producer left"):
        plan_sequence(model, sequence(model, rounded=True), limits(model), check=check)


def test_equivalent_segment_subdivision_does_not_artificially_slow_the_path(model):
    initial = model.forward(START)
    orientation = tuple(Rotation.from_matrix(initial[:3, :3]).as_quat().tolist())
    durations = []
    for count in (1, 20):
        rows = tuple(
            CartesianSegment(
                tuple((initial[:3, 3] + [0, 0, 0.02 * (i + 1) / count]).tolist()),
                orientation,
                1.0,
                1.0,
                blend_radius=0.002 / count if i + 1 < count else 0.0,
            )
            for i in range(count)
        )
        request = replace(sequence(model), segments=rows)
        durations.append(plan_sequence(model, request, limits(model)).plan.duration)
    assert durations[1] == pytest.approx(durations[0], rel=0.05)


def test_full_orientation_motion_is_preserved_in_a_stationary_point(model):
    initial = model.forward(START)
    wanted = Rotation.from_matrix(initial[:3, :3]) * Rotation.from_euler(
        "xyz", [0.002, -0.003, 0.001]
    )
    row = CartesianSegment(
        tuple(initial[:3, 3].tolist()), tuple(wanted.as_quat().tolist()), 0.6, 0.35
    )
    request = replace(sequence(model), segments=(row,))
    result = plan_sequence(model, request, limits(model))
    final = model.forward(result.plan.positions[-1])
    assert np.linalg.norm(final[:3, 3] - initial[:3, 3]) < 1e-7
    assert (Rotation.from_matrix(final[:3, :3]).inv() * wanted).magnitude() < 1e-7
