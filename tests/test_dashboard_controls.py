import numpy as np
import pytest
from scipy.spatial.transform import Rotation
from fastapi.testclient import TestClient
from piper_control.model import RobotModel, pose_from_matrix, matrix_from_pose
from piper_control.backends.simulation import SimulationBackend
from piper_control.controller import RobotController
from piper_control.server import create_app


@pytest.fixture
def robot():
    model = RobotModel()
    backend = SimulationBackend(model)
    controller = RobotController(backend, model)
    controller.enable()
    yield controller
    controller.close()


def test_tool_and_reference_changes_do_not_move_joint_hold(robot):
    before = robot.state()
    tool = dict(position=[.02, -.01, .21], orientation=Rotation.from_euler('z', .3).as_quat().tolist())
    old_tcp = matrix_from_pose(before['tcp_pose'])
    flange = old_tcp @ np.linalg.inv(robot.model.tool_transform)
    robot.configure_frames(tool=tool, reference=before['tcp_pose'])
    after = robot.state()
    assert after['target_positions'] == before['target_positions']
    assert after['positions'] == before['positions']
    np.testing.assert_allclose(matrix_from_pose(after['tcp_pose']), flange @ matrix_from_pose(tool), atol=1e-10)
    np.testing.assert_allclose(matrix_from_pose(after['tcp_pose_reference']), np.linalg.inv(old_tcp) @ flange @ matrix_from_pose(tool), atol=1e-10)


def test_reference_pose_planning_and_twist_use_rotation(robot):
    origin = robot.state()['tcp_pose']
    robot.configure_frames(reference=origin)
    target = dict(position=[.001, 0, 0], orientation=[0, 0, 0, 1])
    robot.movel(target, duration=1, frame='reference')
    expected = matrix_from_pose(origin) @ matrix_from_pose(target)
    np.testing.assert_allclose(robot.model.forward(robot._plan.positions[-1]), expected, atol=2e-5)
    with pytest.raises(RuntimeError, match='Stop motion'):
        robot.configure_frames(reference=origin)
    robot.stop()
    robot.servo_twist([.01, 0, 0], [0, .02, 0], frame='reference')
    np.testing.assert_allclose(robot._twist[0], matrix_from_pose(origin)[:3, :3] @ [.01, 0, 0])
    assert robot._twist[2] == 'base'


def test_gripper_has_physical_feedback_and_preserves_arm_target(robot):
    held = robot.state()['target_positions']
    robot.gripper(.04, 2)
    initial = robot.state()['gripper']['width']
    assert initial < .002  # Command acceptance is not fabricated completion.
    for _ in range(1000):
        robot.backend.step(.001)
    assert robot.state()['gripper']['width'] == pytest.approx(.04, abs=.001)
    assert robot.state()['target_positions'] == held
    for width, effort in [(.071, 1), (-.01, 1), (.04, 6), (.04, float('nan'))]:
        with pytest.raises(ValueError): robot.gripper(width, effort)


def test_frame_and_gripper_transport_validation(robot):
    with TestClient(create_app(robot)) as client:
        assert client.get('/api/frames').status_code == 200
        bad = {'position':[0,0,.2],'orientation':[0,0,0,0]}
        response = client.post('/api/frames', json={'tool': bad})
        assert response.status_code == 409 and "set_parameters_atomically" in response.text
        with pytest.raises(ValueError):
            robot.configure_frames(tool=bad)
        assert client.post('/api/gripper', json={'width':.03,'effort':1}).json()['accepted']
        assert client.post('/api/gripper', json={'width':.1}).status_code == 422
        assert client.post('/api/stream/tcp', json={'pose':robot.state()['tcp_pose'], 'frame':'bad'}).status_code == 422
