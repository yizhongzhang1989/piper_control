import xml.etree.ElementTree as ET

import pytest

from piper_control.configuration import default_config
from piper_control.ros2_launch import robot_description


def test_model_exposes_six_position_resources_and_measured_states():
    text, namespace = robot_description(default_config(), namespace="/cell/right")
    root = ET.fromstring(text)
    system = root.find("ros2_control")
    assert namespace == "/cell/right"
    assert system.findtext("hardware/plugin") == "piper_control/PiperSystem"
    assert len(root.findall("ros2_control")) == 1
    assert [j.get("name") for j in system.findall("joint")] == [f"joint{i}" for i in range(1, 7)]
    for joint in system.findall("joint"):
        assert [x.get("name") for x in joint.findall("command_interface")] == ["position", "velocity"]
        assert {x.get("name") for x in joint.findall("state_interface")} == {"position", "velocity", "effort"}
        original = root.find(f"joint[@name='{joint.get('name')}']/limit")
        assert joint.findtext("command_interface/param[@name='min']") == original.get("lower")
        assert joint.findtext("command_interface/param[@name='max']") == original.get("upper")
    assert system.findtext("hardware/param[@name='max_velocity']") == "0.0"


@pytest.mark.parametrize("options", [{"backend": "unknown"}, {"namespace": "relative"},
                                   {"backend": "hardware", "namespace": "/wrong_robot"},
                                   {"max_velocity": "nan"}, {"max_velocity": "-1"}])
def test_invalid_hardware_description_fails_before_launch(options):
    with pytest.raises(ValueError):
        robot_description(default_config(), **options)
