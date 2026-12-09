"""One instance correction must agree across FK, IK, link transforms and ROS description."""

import json

import numpy as np
import pytest
from piper_control.model import RobotModel
from piper_control.ros2_launch import robot_description
from robot_application_toolkit.kinematic_calibration import (
    UrdfChain, evaluate_kinematics, identify_kinematics, transform,
)


@pytest.fixture
def calibrated(tmp_path):
    nominal = RobotModel()
    chain = UrdfChain(nominal.urdf_path, base_link="base_link", tip_link="link6")
    rng = np.random.default_rng(42)
    q = rng.uniform(nominal.lower + .3, nominal.upper - .3, (44, 6))
    parameters, offsets = chain.parameters(), [.018, -.024, .012, -.015]
    camera, board = transform([0, .03, .1, .2, -.1, 0]), transform([.4, .1, 0, .3, 0, 0])
    optical = np.linalg.inv(chain.forward(q, parameters=parameters, corrections=offsets) @ camera) @ board
    report = identify_kinematics(chain, q[:36], optical[:36],
                                ["validation" if i % 6 == 0 else "fit" for i in range(36)],
                                camera_to_tip=camera, board_to_base=board)
    report["provenance"] = dict(view_ids=["training-view"], source_hashes=["training-hash"])
    validation = evaluate_kinematics(chain, report, q[36:], optical[36:],
                                    view_ids=[f"new-view-{i}" for i in range(8)],
                                    source_hashes=[f"new-hash-{i}" for i in range(8)])
    assert validation["accepted"]
    file = tmp_path / "instance.json"
    file.write_text(json.dumps(dict(schema_version=1, robot_instance_id="piper",
                                   identification=report, independent_validation=validation)))
    model = RobotModel(calibration_file=file, instance_id="piper")
    return nominal, model, file, q[36:]


def test_instance_description_fk_ik_and_link_transforms_agree(calibrated):
    nominal, model, file, joints = calibrated
    assert model._native is None
    assert model.metadata()["kinematics"] == "calibrated_urdf"
    assert np.max(np.abs(model.forward(joints[0]) - nominal.forward(joints[0]))) > .001
    description, _ = robot_description(None, namespace="/instance_test", kinematic_calibration=str(file))
    chain = UrdfChain(description.encode(), base_link="base_link", tip_link="link6")
    for q in joints:
        target = model.forward(q)
        np.testing.assert_allclose(target, chain.forward(q) @ model.tool_transform, atol=1e-12)
        np.testing.assert_allclose(target, model.frames(q)["tcp"], atol=1e-12)
        solved = model.inverse(target, q + .01)
        np.testing.assert_allclose(model.forward(solved), target, atol=1e-8)
    np.testing.assert_array_equal(model.lower, nominal.lower)
    np.testing.assert_array_equal(model.upper, nominal.upper)
    with pytest.raises(ValueError, match="cannot be combined"):
        RobotModel(calibration_file=file, instance_id="piper", angle_offsets=[.01]*6)
