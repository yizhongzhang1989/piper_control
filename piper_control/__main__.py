import argparse
import math
from pathlib import Path

from .configuration import config_directory, default_config, load_config


def load_control_profile(path, source_config=None):
    import yaml
    if path == "source":
        if source_config is None:
            return {}
        config = yaml.safe_load(Path(source_config).expanduser().read_text())
        return {"friction_scale": float(config.get("friction_scale", 0.0)),
                "gravity_scale": float(config.get("gravity_scale", 1.0))}
    profile = yaml.safe_load(Path(path).expanduser().read_text()) or {}
    if "precision_mit" in profile:
        raise ValueError("Precision MIT requires ros2_control control.launch.py; refusing partial gains")
    return {key: profile[key] for key in ("kp", "kd", "friction_scale", "gravity_scale", "tracking") if key in profile}


def main():
    import sys
    if "--ros2-control" in sys.argv[1:]:
        from .ros2_launch import station_main
        return station_main()
    from .runtime import startup_stop_signals

    with startup_stop_signals():
        try:
            _main()
        except KeyboardInterrupt:
            pass  # Startup cancellation has already unwound backend resources.


def _main():
    parser = argparse.ArgumentParser(description="Headless robot control service (dashboard runs separately)")
    parser.add_argument("--backend", choices=("sim", "hardware"), default="sim")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--http-port", "--port", dest="http_port", type=int,
                        help="optional legacy HTTP API; omitted starts ROS only")
    parser.add_argument("--rate", type=float, default=200.)
    parser.add_argument("--max-velocity", type=float, default=None,
                        help="optional joint reference speed cap, rad/s; omitted means no software cap")
    parser.add_argument("--stream-timeout", type=float, default=.2)
    parser.add_argument("--goal-tolerance", type=float, default=.01, help="measured terminal joint error tolerance, rad")
    parser.add_argument("--joint-goal-tolerances", type=float, nargs=6,
                        help="optional per-joint terminal tolerances in model order, rad; overrides --goal-tolerance")
    parser.add_argument("--goal-timeout", type=float, default=5., help="settling time allowed after trajectory end, s")
    parser.add_argument("--goal-velocity-tolerance", type=float, default=.02, help="maximum terminal joint speed, rad/s")
    parser.add_argument("--goal-velocity-window", type=float, default=0., help="terminal per-joint velocity RMS window, 0..5 s; 0 uses instantaneous feedback")
    parser.add_argument("--goal-settle-time", type=float, default=.15, help="continuous position and speed dwell before success, s")
    parser.add_argument("--tcp-position-tolerance", type=float, help="additional measured TCP position tolerance for movel/movec, m")
    parser.add_argument("--control-profile", default=str(config_directory()/"profiles/position_control.yaml"),
                        help="kp/kd and optional friction_scale YAML; 'source' restores original arm settings")
    parser.add_argument("--config", default=str(default_config()), help="robot YAML; default: config/piper.yaml")
    parser.add_argument("--launch-driver", action="store_true", help="start/reuse native CAN driver; a new driver auto-enables and exits with this controller")
    parser.add_argument("--monitor-motor-velocity", action="store_true",
                        help="hardware without tracking: expose a passive per-frame CAN velocity monitor; arming requires a lease")
    parser.add_argument("--ros", action="store_true", help="expose standard ROS2 interfaces")
    parser.add_argument("--ros-namespace", help="simulation namespace override; hardware uses config namespace")
    parser.add_argument("--freeze-startup-heap", action="store_true",
                        help="opt in to freezing initialized Python objects before command services; automatic GC and feedback guards remain enabled")
    parser.add_argument("--tcp-config-json", help="station-provided named TCP configuration JSON")
    parser.add_argument("--tcp-offset", type=float, nargs=3, default=None, metavar=("X", "Y", "Z"))
    parser.add_argument("--tcp-orientation", type=float, nargs=4, default=None, metavar=("QX", "QY", "QZ", "QW"))
    parser.add_argument("--end-effector", choices=("bare", "gripper", "gripper_with_wrench", "teaching_handle"), default=None)
    import sys
    cli_arguments = None
    if "--ros-args" in sys.argv:
        from rclpy.utilities import remove_ros_args
        cli_arguments = remove_ros_args()[1:]
    args = parser.parse_args(cli_arguments)
    source_config, config = load_config(args.config)
    namespace = args.ros_namespace or config["namespace"]
    if args.backend == "hardware" and namespace != config["namespace"]:
        parser.error("hardware namespace must match --config")
    if not 1 <= args.rate <= 200 or not all(math.isfinite(x) and x > 0 for x in (
            args.stream_timeout, args.goal_tolerance, args.goal_timeout,
            args.goal_velocity_tolerance, args.goal_settle_time)):
        parser.error("rate must be 1..200 Hz; velocity, timeout and tolerance must be positive and finite")
    if args.max_velocity is not None and (not math.isfinite(args.max_velocity) or args.max_velocity <= 0):
        parser.error("max-velocity must be positive and finite when specified")
    if args.goal_settle_time > args.goal_timeout:
        parser.error("goal-settle-time cannot exceed goal-timeout")
    if (not math.isfinite(args.goal_velocity_window) or not 0 <= args.goal_velocity_window <= 5
            or args.goal_velocity_window+args.goal_settle_time > args.goal_timeout):
        parser.error("goal-velocity-window must be within 0..5 s and fit the settling timeout")
    if args.joint_goal_tolerances is not None and not all(math.isfinite(x) and x > 0 for x in args.joint_goal_tolerances):
        parser.error("joint-goal-tolerances must be positive and finite")
    if args.tcp_position_tolerance is not None and (not math.isfinite(args.tcp_position_tolerance) or args.tcp_position_tolerance <= 0):
        parser.error("tcp-position-tolerance must be positive and finite")
    from .model import RobotModel
    from .controller import RobotController
    use_ros = args.ros or args.http_port is None
    if use_ros:
        try:
            from control_msgs.action import FollowJointTrajectory  # noqa: F401
        except ImportError:
            parser.error("ROS action messages missing: run scripts/install_ros_extras.sh, rebuild, and source install/setup.bash")
    # Reserve identity before constructing a backend or enabling a native driver.
    from .runtime import reserve_namespace
    identity = reserve_namespace(namespace) if use_ros else None
    backend = controller = bridge = None
    try:
        gains = load_control_profile(args.control_profile, source_config)
        tracking = gains.pop('tracking', None)
        if args.monitor_motor_velocity and (args.backend != 'hardware' or tracking is not None):
            parser.error("--monitor-motor-velocity requires hardware without a tracking profile (tracking already provides it)")
        end_effector = args.end_effector or config["end_effector"]
        from robot_application_toolkit.tcp_configuration import startup_configuration, verify_startup_bindings
        tcp_config, tcp_bindings = startup_configuration(args.tcp_config_json, config.get("tcp"),
            offset=args.tcp_offset, orientation=args.tcp_orientation)
        model = RobotModel(tcp_offset=args.tcp_offset, tcp_orientation=args.tcp_orientation, end_effector=end_effector,
                           tcp_config=tcp_config)
        verify_startup_bindings(model, tcp_bindings)
        if args.backend == "sim":
            from .backends.simulation import SimulationBackend
            backend = SimulationBackend(model, arm_config=source_config,
                                        reference_friction_scale=None if tracking is None else tracking.get('friction_scale', .88),
                                        reference_friction_factors=None if tracking is None else tracking.get('friction_factors'),
                                        reference_stiction_velocity_epsilon=None if tracking is None else tracking.get('stiction_velocity_epsilon'),
                                        reference_friction_velocity_margin=None if tracking is None else tracking.get('friction_velocity_margin'),
                                        reference_friction_position_margin=None if tracking is None else tracking.get('friction_position_margin'),
                                        reference_friction_rise_rate=None if tracking is None else tracking.get('friction_rise_rate'),
                                        moving_kd=None if tracking is None else tracking.get('moving_kd'),
                                        settling_kd_increment=None if tracking is None else tracking.get('settling_kd_increment'),
                                        position_integral=None if tracking is None else tracking.get('position_integral'),
                                        settling_brake=None if tracking is None else tracking.get('settling_brake'),
                                        dynamics=None if tracking is None else tracking.get('dynamics'),
                                        reference_torque_limits=None if tracking is None else tracking.get('torque_limits', [4, 4, 4, .8, .5, .5]),
                                        gain_ramp_rate=2. if tracking is None else tracking.get('gain_ramp_rate', 2.), **gains)
        else:
            from .backends.hardware import HardwareBackend
            backend = HardwareBackend(config=source_config, launch_driver=args.launch_driver,
                                      monitor_motor_velocity=args.monitor_motor_velocity, **gains)
            if tracking is not None:
                from .backends.tracking import TrackingBackend
                try:
                    backend = TrackingBackend(backend, tracking)
                except BaseException:
                    backend.hold()
                    backend.close()
                    raise
        controller = RobotController(backend, model, rate_hz=args.rate, max_velocity=args.max_velocity,
                                     stream_timeout=args.stream_timeout, goal_tolerance=args.goal_tolerance,
                                     goal_timeout=args.goal_timeout,
                                     goal_velocity_tolerance=args.goal_velocity_tolerance,
                                     goal_velocity_window=args.goal_velocity_window,
                                     goal_settle_time=args.goal_settle_time,
                                     tcp_position_tolerance=args.tcp_position_tolerance,
                                     joint_goal_tolerances=args.joint_goal_tolerances)
        if use_ros:
            from .ros_bridge import RosBridge
            bridge = RosBridge(controller, namespace=namespace, autostart=False)
        if args.freeze_startup_heap:
            import json
            from robot_application_toolkit.process_gc import freeze_startup_heap
            print(json.dumps({"process_gc": freeze_startup_heap()}), flush=True)
        if args.http_port is not None:
            import uvicorn
            from .server import create_app
            app = create_app(controller, ros_bridge=bridge)
            if bridge:
                bridge.start()
            uvicorn.run(app, host=args.host, port=args.http_port)
        else:
            from .runtime import serve_ros
            serve_ros(controller, bridge)
    finally:
        try:
            if bridge:
                bridge.close()
        finally:
            try:
                if controller:
                    controller.close()
                elif backend is not None:
                    backend.close()
            finally:
                if identity:
                    identity.close()


if __name__ == "__main__":
    main()
