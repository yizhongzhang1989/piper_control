"""Explicit native driver startup (enables the selected arm; no automatic homing)."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from piper_control.launching import runtime_defaults
from piper_control.configuration import load_config
from piper_x_driver.configuration import FleetConfig


def start_driver(context):
    config_path, config = load_config(LaunchConfiguration("config").perform(context))
    fleet = FleetConfig(config_path)
    selected = fleet.arm(config["id"])
    startup_mode = LaunchConfiguration("startup_mode").perform(context)
    if startup_mode not in {"mit", "observe"}:
        raise ValueError("startup_mode must be mit or observe")
    driver = Node(
        package="piper_x_driver",
        executable="driver",
        namespace=selected.namespace,
        output="screen",
        parameters=[
            {
                "config_file": str(fleet.path),
                "arm_id": selected.id,
                "startup_mode": startup_mode,
            }
        ],
    )

    def failed(event, launch_context):
        if event.returncode != 0 and not launch_context.is_shutdown:
            raise RuntimeError(f"Piper driver exited ({event.returncode}); see driver error above")
        return []

    return [RegisterEventHandler(OnProcessExit(target_action=driver, on_exit=failed)), driver]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("config", default_value=runtime_defaults()["config"],
                                 description="Robot YAML file; defaults to config/piper.yaml"),
            DeclareLaunchArgument("startup_mode", default_value="mit",
                                 description="mit enables the arm; observe only receives feedback"),
            OpaqueFunction(function=start_driver),
        ]
    )
