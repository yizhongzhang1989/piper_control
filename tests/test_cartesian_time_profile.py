"""Optional progress timing must preserve geometry and all planner limits."""
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from piper_control.model import RobotModel, pose_from_matrix
from robot_application_toolkit.motion_planning import Planner


@pytest.mark.parametrize('circle', [False, True])
def test_s_curve_preserves_cartesian_geometry_and_continuous_acceleration(circle):
    model = RobotModel()
    start = np.array([.3, .9, -1.2, .2, -.5, .4])
    begin = model.forward(start)
    end, via = begin.copy(), begin.copy()
    end[:3, 3] += [.06, 0, 0]
    via[:3, 3] += [.03, .03, 0]
    planner = Planner(model, max_velocity=1.)
    plan = planner.cartesian(start, pose_from_matrix(end),
                             pose_from_matrix(via) if circle else None,
                             speed=.1, time_profile='s_curve')
    samples = [plan.sample(t) for t in np.linspace(0, plan.duration, 2001)]
    points = np.array([model.forward(q)[:3, 3] for q, _ in samples])
    velocities = np.array([model.jacobian(q)[:3] @ v for q, v in samples])
    if circle:
        center = begin[:3, 3] + [.03, 0, 0]
        assert np.max(abs(np.linalg.norm(points-center, axis=1)-.03)) < 2e-6
        assert np.max(abs(points[:, 2]-begin[2, 3])) < 2e-6
    else:
        assert np.max(abs(points[:, 1:]-begin[None, 1:3, 3])) < 2e-6
        assert np.all(np.diff(points[:, 0]) >= -1e-10)
    assert np.max(np.linalg.norm(velocities, axis=1)) == pytest.approx(.1, abs=2e-6)
    np.testing.assert_allclose(points[[0, -1]], [begin[:3, 3], end[:3, 3]], atol=2e-6)
    for t in [0., plan.duration]:
        assert np.max(abs(plan.sample(t)[1])) < 1e-10
    acceleration = plan._spline.derivative(2)
    knots = plan.times[1:-1]
    assert np.max(abs(acceleration(knots-1e-9)-acceleration(knots+1e-9))) < 1e-5
    assert plan.timing['cartesian_time_profile'] == 's_curve'


def test_s_curve_reduces_line_transients_at_same_peak_and_retimes_for_limits():
    model = RobotModel()
    start = np.array([.3, .9, -1.2, .2, -.5, .4])
    end = model.forward(start)
    end[:3, 3] += [.06, 0, 0]
    planner = Planner(model, max_velocity=1.)
    default = planner.cartesian(start, pose_from_matrix(end), speed=.1)
    explicit = planner.cartesian(start, pose_from_matrix(end), speed=.1,
                                  time_profile='quintic')
    np.testing.assert_array_equal(default.times, explicit.times)
    np.testing.assert_array_equal(default.positions, explicit.positions)
    plan = planner.cartesian(start, pose_from_matrix(end), speed=.1, time_profile='s_curve')
    assert plan.duration / default.duration == pytest.approx(2/1.875)
    assert max(plan.acceleration_peaks()) < .85 * max(default.acceleration_peaks())
    assert np.max(abs(plan._spline.c[0])) < .85 * np.max(abs(default._spline.c[0]))
    limited = Planner(model, max_velocity=.1, max_acceleration=.05)
    retimed = limited.cartesian(start, pose_from_matrix(end), speed=.1, time_profile='s_curve')
    assert retimed.duration > plan.duration
    assert max(retimed.acceleration_peaks()) <= .050001
    assert retimed.timing['scale'] > 1.
    for phase in np.linspace(0, 1, 101):
        np.testing.assert_allclose(retimed.sample(phase*retimed.duration)[0],
                                   plan.sample(phase*plan.duration)[0], atol=1e-10)
    with pytest.raises(ValueError, match='acceleration'):
        limited.cartesian(start, pose_from_matrix(end), duration=plan.duration,
                          time_profile='s_curve')


def test_s_curve_rotation_uses_angular_cap_and_retains_fixed_tcp():
    model = RobotModel()
    start = np.array([.3, .9, -1.2, .2, -.5, .4])
    begin = model.forward(start)
    end = begin.copy()
    end[:3, :3] = Rotation.from_rotvec([.08, 0, 0]).as_matrix() @ begin[:3, :3]
    plan = Planner(model, max_velocity=1.).cartesian(
        start, pose_from_matrix(end), speed=.1, angular_speed=.05, time_profile='s_curve')
    samples = [plan.sample(t) for t in np.linspace(0, plan.duration, 501)]
    assert plan.duration == pytest.approx(3.2)
    assert max(np.linalg.norm(model.jacobian(q)[3:] @ v) for q, v in samples) <= .050002
    assert max(np.linalg.norm(model.forward(q)[:3, 3]-begin[:3, 3]) for q, _ in samples) < 2e-6


@pytest.mark.parametrize('invalid', ['s-curve', '', None, True, 1])
def test_unknown_time_profile_rejected_before_model_access(invalid):
    with pytest.raises(ValueError, match='time_profile'):
        Planner(RobotModel()).cartesian([], {}, time_profile=invalid)
