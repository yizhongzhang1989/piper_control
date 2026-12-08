"""Unified Piper startup; hardware is selected explicitly, DDS belongs to the caller."""

import os
import re
import sys
from pathlib import Path

from .configuration import default_config, load_config


def runtime_defaults():
    from ament_index_python.packages import get_package_prefix

    prefix = Path(get_package_prefix("piper_control"))
    share = prefix / "share/piper_control"
    source = (prefix / (share / "source_path.txt").read_text().strip()).resolve()
    if not (source / "piper_control/__main__.py").is_file():
        source = None
    python = source / ".venv/bin/python" if source else None
    return {
        "python": os.getenv("PIPER_CONTROL_PYTHON")
        or (str(python) if python and python.is_file() else sys.executable),
        "config": str(default_config()),
    }


def description(dashboard_only=False):
    from launch import LaunchDescription
    from launch.actions import DeclareLaunchArgument, OpaqueFunction

    defaults = {
        **runtime_defaults(),
        "backend": "sim",
        "start_driver": "true",
        "namespace": "",
        "host": "127.0.0.1",
        "dashboard_port": "",
        "control_profile": "",
        "max_velocity": "",
    }
    help_text = {
        "python": "Python interpreter with controller dependencies installed",
        "config": "Robot YAML file; defaults to config/piper.yaml",
        "backend": "sim or hardware; hardware starts/reuses the native driver",
        "start_driver": "Start/reuse native hardware driver; false only attaches an existing one",
        "namespace": "Defaults to config namespace (/piper); simulation override only",
        "host": "Dashboard HTTP listen address",
        "dashboard_port": "Optional dashboard port; empty means headless",
        "control_profile": "Optional profile YAML or 'source' for native gains",
        "max_velocity": "Optional joint speed limit in rad/s; empty means no cap",
    }
    return LaunchDescription(
        [
            *(DeclareLaunchArgument(key, default_value=value, description=help_text[key])
              for key, value in defaults.items()),
            OpaqueFunction(function=lambda context: build(context, defaults, dashboard_only)),
        ]
    )


def commands(options, dashboard_only=False):
    """Resolve argv before any process starts; preserve the controller's CLI defaults."""
    if options["backend"] not in {"sim", "hardware"}:
        raise ValueError("backend must be sim or hardware")
    if options["start_driver"] not in {"true", "false"}:
        raise ValueError("start_driver must be true or false")
    config_path, config = load_config(options["config"])
    namespace = options["namespace"] or config["namespace"]
    if not re.fullmatch(r"(?:/[A-Za-z_][A-Za-z0-9_]*)+", namespace):
        raise ValueError("namespace must be an absolute ROS namespace")
    if options["backend"] == "hardware" and namespace != config["namespace"]:
        raise ValueError("hardware namespace must match config; give each robot its own config file")
    value = options["dashboard_port"]
    if value and (not re.fullmatch(r"[0-9]{1,5}", value) or not 1 <= int(value) <= 65535):
        raise ValueError("dashboard_port must be an integer within 1..65535")
    controller = [
        options["python"],
        "-m",
        "piper_control",
        "--backend",
        options["backend"],
        "--ros",
        "--ros-namespace",
        namespace,
        "--config",
        str(config_path),
    ]
    if options["backend"] == "hardware" and options["start_driver"] == "true":
        controller.append("--launch-driver")
    for key in ("control_profile", "max_velocity"):
        if options[key]:
            controller.extend(["--" + key.replace("_", "-"), options[key]])
    dashboard = []
    if options["dashboard_port"]:
        dashboard = [
            options["python"],
            "-m",
            "piper_control.dashboard",
            "--namespace",
            namespace,
            "--host",
            options["host"],
            "--port",
            options["dashboard_port"],
        ]
    return ([] if dashboard_only else controller), dashboard


def build(context, defaults, dashboard_only):
    from launch.actions import ExecuteProcess, RegisterEventHandler
    from launch.event_handlers import OnProcessExit
    from launch.substitutions import LaunchConfiguration

    options = {key: LaunchConfiguration(key).perform(context) for key in defaults}
    controller_argv, dashboard_argv = commands(options, dashboard_only)
    actions = []
    if controller_argv:
        controller = ExecuteProcess(
            cmd=controller_argv, name="piper_controller", output="both", sigterm_timeout="20"
        )

        def controller_exited(event, launch_context):
            if not launch_context.is_shutdown:
                raise RuntimeError(f"Piper controller exited ({event.returncode})")
            return []

        actions += [
            RegisterEventHandler(
                OnProcessExit(target_action=controller, on_exit=controller_exited)
            ),
            controller,
        ]
    if dashboard_argv:
        # UI exit or bind failure must never shut down the controller.
        actions.append(ExecuteProcess(cmd=dashboard_argv, name="piper_dashboard", output="both"))
    return actions
