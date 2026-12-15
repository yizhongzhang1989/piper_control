"""Standard ros2_control bringup. Importing/generating a launch never enables hardware."""

import hashlib
import math
from pathlib import Path
import re
import xml.etree.ElementTree as ET

import yaml

from .configuration import config_directory, load_config
from .launching import runtime_defaults


def robot_description(config_file, backend="sim", namespace=None, control_profile="", max_velocity="", kinematic_calibration=""):
    """Use the packaged mechanical model and exactly one ros2_control system."""
    path, config = load_config(config_file)
    namespace = namespace or config["namespace"]
    if backend not in {"sim", "hardware"}:
        raise ValueError("backend must be sim or hardware")
    if not re.fullmatch(r"(?:/[A-Za-z_][A-Za-z0-9_]*)+", namespace):
        raise ValueError("namespace must be absolute")
    if backend == "hardware" and namespace != config["namespace"]:
        raise ValueError("hardware namespace must match config")
    limit = float(max_velocity) if max_velocity else 0.
    if not math.isfinite(limit) or limit < 0:
        raise ValueError("max_velocity must be finite and nonnegative; 0 means no software cap")
    from robot_application_toolkit.tcp_configuration import TcpConfiguration
    TcpConfiguration("link6", config.get("tcp"))
    effector = config["end_effector"]
    if effector not in {"bare", "gripper", "gripper_with_wrench", "teaching_handle"}:
        raise ValueError("unsupported end effector")
    model_path = Path(__file__).parent / "assets/model" / f"{effector}.urdf"
    if kinematic_calibration:
        from robot_application_toolkit.model_calibration import load_instance_calibration

        _, description = load_instance_calibration(model_path, kinematic_calibration, instance_id=config["id"])
        root = ET.fromstring(description)
    else:
        root = ET.parse(model_path).getroot()
    for mesh in root.iter("mesh"):
        filename = mesh.get("filename", "")
        if not filename.startswith(("package://", "file://")):
            mesh.set("filename", (model_path.parent / filename).resolve().as_uri())
    system = ET.SubElement(root, "ros2_control", name="PiperSystem", type="system")
    hardware = ET.SubElement(system, "hardware")
    ET.SubElement(hardware, "plugin").text = "piper_control/PiperSystem"
    profile = control_profile or str(config_directory() / "profiles/position_control.yaml")
    gravity_file = path.parent / config["gravity_config"] if config.get("gravity_config") else None
    digest = hashlib.sha256(gravity_file.read_bytes()).hexdigest() if gravity_file else ""
    if profile != "source":
        profile = str(Path(profile).expanduser().resolve(strict=True))
        settings = yaml.safe_load(Path(profile).read_text()) or {}
        if isinstance(settings, dict) and "native_mit" in settings:
            from .native_impedance import NativeImpedance
            NativeImpedance.from_profile(settings)
        if isinstance(settings, dict) and "precision_mit" in settings:
            precision = settings["precision_mit"]
            if precision.get("gravity_sha256", digest) != digest:
                raise ValueError("Precision MIT gravity calibration changed")
            if backend == "hardware" and not precision.get("gravity_sha256"):
                raise ValueError("Bind the verified gravity_sha256 before hardware commissioning")
    parameters = dict(backend=backend, config_file=str(path), arm_id=config["id"], namespace=namespace,
                      control_profile=profile, max_velocity=str(limit), gravity_sha256=digest or "none")
    for name, value in parameters.items():
        ET.SubElement(hardware, "param", name=name).text = value
    for i in range(1, 7):
        name = f"joint{i}"
        limit_element = root.find(f"joint[@name='{name}']/limit")
        joint = ET.SubElement(system, "joint", name=name)
        command = ET.SubElement(joint, "command_interface", name="position")
        for field, attr in (("min", "lower"), ("max", "upper")):
            ET.SubElement(command, "param", name=field).text = limit_element.get(attr)
        reference = ET.SubElement(joint, "command_interface", name="velocity")
        speed = float(limit_element.get("velocity"))
        ET.SubElement(reference, "param", name="min").text = str(-speed)
        ET.SubElement(reference, "param", name="max").text = str(speed)
        for interface in ("position", "velocity", "effort"):
            ET.SubElement(joint, "state_interface", name=interface)
    return ET.tostring(root, encoding="unicode"), namespace


def description():
    from launch import LaunchDescription
    from launch.actions import DeclareLaunchArgument, OpaqueFunction
    defaults = dict(runtime_defaults(), backend="sim", namespace="", dashboard_port="", host="127.0.0.1",
                    control_profile="", max_velocity="", kinematic_calibration="", tcp_config_json="", controllers=str(config_directory() / "ros2_controllers.yaml"))
    return LaunchDescription([
        *(DeclareLaunchArgument(key, default_value=value) for key, value in defaults.items()),
        OpaqueFunction(function=lambda context: build(context, defaults)),
    ])


def build(context, defaults):
    from launch.actions import EmitEvent, ExecuteProcess, RegisterEventHandler
    from launch.event_handlers import OnProcessExit
    from launch.events import Shutdown
    from launch.substitutions import LaunchConfiguration
    from launch_ros.actions import Node
    from launch_ros.parameter_descriptions import ParameterValue

    options = {key: LaunchConfiguration(key).perform(context) for key in defaults}
    text, namespace = robot_description(options["config"], options["backend"], options["namespace"],
                                        options["control_profile"], options["max_velocity"], options["kinematic_calibration"])
    port = options["dashboard_port"]
    if port and (not port.isdigit() or not 1 <= int(port) <= 65535):
        raise ValueError("dashboard_port must be 1..65535")
    params = str(Path(options["controllers"]).expanduser().resolve(strict=True))
    manager = Node(package="controller_manager", executable="ros2_control_node", namespace=namespace,
                   parameters=[params, {"robot_description": ParameterValue(text, value_type=str)}], output="screen")
    state_publisher = Node(package="robot_state_publisher", executable="robot_state_publisher", namespace=namespace,
                           parameters=[{"robot_description": ParameterValue(text, value_type=str),
                                        "frame_prefix": namespace.strip("/") + "/"}], output="screen")
    manager_path = namespace + "/controller_manager"
    spawners = [Node(package="controller_manager", executable="spawner", namespace=namespace,
                     arguments=[*names, "--controller-manager", manager_path, "--controller-manager-timeout", "30",
                                *extra], output="screen")
                for names, extra in [(["joint_state_broadcaster"], []),
                                     (["joint_trajectory_controller", "forward_position_controller"], ["--inactive"])]]
    supervisor = ExecuteProcess(cmd=[options["python"], "-m", "piper_control.ros2_runtime",
                                    "--namespace", namespace, "--config", options["config"],
                                    "--max-velocity", options["max_velocity"] or "0",
                                    "--kinematic-calibration", options["kinematic_calibration"],
                                    "--tcp-config-json", options["tcp_config_json"]],
                                name="piper_supervisor", output="screen", sigterm_timeout="10")

    def exit_required(event, launch_context):
        if not launch_context.is_shutdown:
            if event.returncode:
                raise RuntimeError(f"Required Piper process failed ({event.returncode})")
            return [EmitEvent(event=Shutdown(reason=f"Required Piper process exited ({event.returncode})"))]
        return []

    def spawned(event, launch_context):
        if event.returncode and not launch_context.is_shutdown:
            raise RuntimeError(f"Controller loading failed ({event.returncode})")
        return []

    actions = [RegisterEventHandler(OnProcessExit(target_action=process, on_exit=exit_required))
               for process in (manager, supervisor)]
    actions += [RegisterEventHandler(OnProcessExit(target_action=process, on_exit=spawned)) for process in spawners]
    actions += [manager, state_publisher, *spawners, supervisor]
    if port:
        actions.append(ExecuteProcess(cmd=[options["python"], "-m", "piper_control.dashboard", "--namespace", namespace,
                                           "--host", options["host"], "--port", port], name="piper_dashboard", output="screen"))
    return actions

def station_main():
    """Launch the same standard stack from the station's module/argv contract."""
    import argparse
    import sys
    import os
    from rclpy.utilities import remove_ros_args

    parser = argparse.ArgumentParser()
    parser.add_argument("--ros2-control", action="store_true", required=True)
    parser.add_argument("--ros", action="store_true", required=True)
    parser.add_argument("--backend", choices=("sim", "hardware"), default="sim")
    parser.add_argument("--config", required=True)
    parser.add_argument("--ros-namespace", dest="namespace", required=True)
    parser.add_argument("--max-velocity", default="")
    parser.add_argument("--control-profile", default="")
    parser.add_argument("--tcp-config-json", default="")
    args = parser.parse_args(remove_ros_args()[1:])
    # Use the ROS distribution interpreter for launch (lark/launch_ros);
    # the application supervisor keeps the caller's robot environment.
    options = [f"{k}:={v}" for k, v in vars(args).items()
               if k not in {"ros2_control", "ros"} and v]
    os.execvp("ros2", ["ros2", "launch", "piper_control", "control.launch.py",
                       f"python:={sys.executable}", *options])
