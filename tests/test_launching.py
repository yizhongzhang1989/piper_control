"""Unified launch selection without importing hardware or accessing devices."""

import pytest
from piper_control.launching import commands
from piper_control.configuration import default_config


def options(**overrides):
    return {
        "python": "python3",
        "backend": "sim",
        "start_driver": "true",
        "namespace": "/left/piper",
        "host": "127.0.0.1",
        "dashboard_port": "",
        "config": str(default_config()),
        "control_profile": "",
        "max_velocity": "",
        **overrides,
    }


@pytest.mark.parametrize("backend", ["sim", "hardware"])
def test_headless_launch_only_exposes_selected_controller(backend):
    controller, dashboard = commands(options(backend=backend, namespace="/piper"))
    assert dashboard == []
    assert controller[:3] == ["python3", "-m", "piper_control"]
    assert controller[controller.index("--backend") + 1] == backend
    assert controller[controller.index("--ros-namespace") + 1] == "/piper"
    assert "--ros" in controller
    assert ("--launch-driver" in controller) is (backend == "hardware")
    assert "--max-velocity" not in controller and "--control-profile" not in controller


def test_dashboard_uses_explicit_port_and_same_controller():
    controller, dashboard = commands(options(dashboard_port="9000"))
    assert "--port" not in controller and "--http-port" not in controller
    assert dashboard[dashboard.index("--namespace") + 1] == "/left/piper"
    assert dashboard[-2:] == ["--port", "9000"]
    assert commands(options(), dashboard_only=True) == ([], [])
    assert commands(options(dashboard_port="9000"), dashboard_only=True) == (
        [],
        dashboard,
    )


@pytest.mark.parametrize(
    "changes",
    [
        {"dashboard_port": "0"},
        {"dashboard_port": "true"},
        {"dashboard_port": "65536"},
        {"backend": "mock"},
        {"start_driver": "yes"},
        {"namespace": "relative"},
        {"backend": "hardware", "namespace": "/wrong_robot"},
    ],
)
def test_invalid_launch_inputs_rejected(changes):
    with pytest.raises(ValueError):
        commands(options(**changes))


def test_explicit_control_parameters_are_forwarded():
    controller, _ = commands(options(control_profile="/recipe/profile.yaml", max_velocity="0.5"))
    assert controller[-4:] == ["--control-profile", "/recipe/profile.yaml", "--max-velocity", "0.5"]


def test_attach_only_and_dashboard_never_start_a_driver():
    controller, _ = commands(options(backend="hardware", namespace="", start_driver="false"))
    assert "--launch-driver" not in controller
    controller, dashboard = commands(
        options(backend="hardware", namespace="", dashboard_port="8090"), dashboard_only=True)
    assert controller == [] and "--launch-driver" not in dashboard
