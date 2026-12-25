"""Dashboard/application compatibility over standard ros2_control controllers.

This process never opens CAN and never executes a joint trajectory loop. Planning,
tool frames and browser leases remain application services; controller_manager
owns execution. Native ROS clients can use the same standard controllers directly.
"""

import argparse
import copy
import time
import signal
import threading

import numpy as np

from robot_application_toolkit.ros2_controller import Ros2ManagedControllerMixin
from .controller import RobotController
from .configuration import load_config
from .model import RobotModel


from robot_application_toolkit.ros2_control import Ros2ControlTransport as Ros2Transport


class ManagedController(Ros2ManagedControllerMixin, RobotController):
    """Piper settings/model bindings for the shared standard-controller lifecycle."""

    # Native state (including32 successful writes) updates at20Hz. Republishing
    # at the100Hz application watchdog cadence adds no new motor information.
    _state_publication_period_s = .05

    def __init__(self, transport, model, max_velocity=None):
        super().__init__(transport, model, max_velocity=max_velocity)
        self._action_handle = self._action_result = None
        self._action_succeeded = False
        self._q = np.asarray(transport.read()["positions"], dtype=float)
        self._mode = "idle"

    def trajectory(self, points, joint_names=None):
        # A fixed probe starts when the standard controller claims interfaces.
        # Its activation hold can differ by one encoder code from the earlier
        # enable target. Capture that actual native reference before submitting
        # the constant trajectory, instead of interpolating back to a stale seed.
        with self._lock:
            if not self.backend.read().get('fixed_target_torque_probe', {}).get('configured'):
                return super().trajectory(points, joint_names)
            from .fixed_probe_handoff import requested_fixed_target, captured_fixed_target
            requested = requested_fixed_target(points, joint_names, self.model.names)
            _, epoch = self._prepare()
            started_unix, started_monotonic = time.time(), time.monotonic()
            try:
                self.backend.select(self.backend.trajectory_controller)
                deadline = started_monotonic + .5
                while True:
                    if self._epoch != epoch:
                        raise RuntimeError('Fixed probe command state changed during handoff')
                    evidence = captured_fixed_target(
                        self.backend.read(), requested, self.model,
                        started_unix, started_monotonic, time.time())
                    if evidence is not None:
                        break
                    if time.monotonic() >= deadline:
                        raise RuntimeError('Fresh native fixed probe capture did not arrive before deadline')
                    time.sleep(.005)
                actual = evidence['captured_positions']
                fixed_points = [dict(time_from_start=t, positions=actual, velocities=[0.] * 6)
                                for t in (0., 18.)]
                plan = self.planner.trajectory(actual, fixed_points, self.model.names)
                result = self._submit(plan, 'trajectory', epoch)
                self._motion['fixed_target_probe_handoff'] = evidence
                result['fixed_target_probe_handoff'] = copy.deepcopy(evidence)
                return result
            except BaseException:
                self._cancel()
                self.backend.hold()
                raise

    def info(self):
        data = super().info()
        if hasattr(self, "sequence_provider"):
            data["capabilities"].append("moveit_sequence")
            data["moveit_sequence"] = self.sequence_provider.profile()
        measured = self.backend.read()
        data['precision_mit'] = 'precision_mit' in measured
        data['arm_id'] = measured.get('arm_id')
        data['actuation_mode'] = measured.get('actuation_mode', 'mit')
        if not measured.get('freedrive', {}).get('available', True):
            data['capabilities'] = [name for name in data['capabilities'] if name != 'freedrive']
        return data


    def settings(self):
        with self._lock:
            return self._ros2_settings()


    def _ros2_settings(self):
        # Only settings that this adapter actually applies are advertised.
        super().settings()
        for name in ("goal_velocity_window", "tcp_position_tolerance"):
            key = "motion." + name
            self._settings.fields.pop(key, None)
        hardware = self.backend.read()
        impedance = hardware.get('impedance') if hardware.get('actuation_mode', 'mit') == 'mit' and 'precision_mit' not in hardware else None
        if impedance is None:
            for name in ('impedance.stiffness', 'impedance.damping', 'freedrive.damping'):
                self._settings.fields.pop('driver.' + name, None)
        if impedance is not None:
            self._settings_impedance = copy.deepcopy(impedance)
            for name, state_key, label, maximum, unit in (
                    ('impedance.stiffness', 'stiffness', '关节刚度', max(impedance.get('stiffness_limits', [500.])), 'Nm/rad'),
                    ('impedance.damping', 'damping', '关节阻尼', 100., 'Nm/(rad/s)'),
                    ('freedrive.damping', 'freedrive_damping', '拖动阻尼', 100., 'Nm/(rad/s)')):
                self._settings.fields['driver.' + name] = dict(
                    label=label, group='电机增益', min=.0001, max=maximum, unit=unit,
                    mode='live', type='number', nullable=False, size=len(impedance[state_key]),
                    read=lambda key=state_key: copy.deepcopy(self._settings_impedance[key]), write=None)
            self._settings.fields['driver.impedance.stiffness']['element_max'] = copy.deepcopy(
                impedance.get('stiffness_limits', [500.] * len(impedance['stiffness'])))
            revision = impedance['revision']
            previous = getattr(self, '_hardware_settings_revision', revision)
            if revision != previous:
                self._settings.revision += 1
            self._hardware_settings_revision = revision
        return self._settings.snapshot()


    def configure_settings(self, changes, revision=None):
        with self._lock:
            if isinstance(changes, dict) and 'driver.impedance.stiffness' in changes:
                values = changes['driver.impedance.stiffness']
                limits = self.backend.read().get('impedance', {}).get('stiffness_limits', [500.]*6)
                if (not isinstance(values, list) or len(values) != len(limits) or
                        any(type(v) not in (int, float) or not np.isfinite(v) or not 0 < v <= limit
                            for v, limit in zip(values, limits))):
                    raise ValueError('Stiffness exceeds configured per-joint bounds')
            result = super().configure_settings(changes, revision)
            return {**result, **self.settings()}


    def restore_settings(self, name, revision=None, content_hash=None):
        with self._lock:
            result = super().restore_settings(name, revision, content_hash)
            return {**result, **self.settings()}


        # The hardware lifecycle latches its hold on shutdown. The supervisor
        # cannot change firmware mode or power during ROS teardown.


def _unsupported(self, *args, **kwargs):
    raise RuntimeError("This legacy experiment is not available in ros2_control; no hardware command was sent")


for _operation in ("firmware_mode", "firmware_joints", "holding_probe", "holding_damping", "holding_stiffness",
                   "holding_stiffness_reduction", "holding_gains_accept", "holding_derating_adopt",
                   "derate_holding_damping", "paired_holding_stiffness", "paired_holding_damping",
                   "holding_effort_reduction", "hold_reference", "start_calibration", "apply_calibration", "gripper"):
    setattr(ManagedController, _operation, _unsupported)


def main():
    from robot_application_toolkit.ros_control import RosControlServer
    from std_srvs.srv import SetBool, Trigger
    from .runtime import reserve_namespace, startup_stop_signals

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--namespace", default="/piper")
    parser.add_argument("--config", required=True)
    parser.add_argument("--max-velocity", type=float, default=0.)
    parser.add_argument("--kinematic-calibration", default="")
    parser.add_argument("--tcp-config-json", default="")
    from rclpy.utilities import remove_ros_args
    args = parser.parse_args(remove_ros_args()[1:])
    _, config = load_config(args.config)
    from robot_application_toolkit.tcp_configuration import startup_configuration, verify_startup_bindings
    tcp, bindings = startup_configuration(args.tcp_config_json or None, config.get("tcp"))
    model = RobotModel(end_effector=config["end_effector"], tcp_config=tcp,
                       calibration_file=args.kinematic_calibration, instance_id=config["id"])
    verify_startup_bindings(model, bindings)
    identity = reserve_namespace(args.namespace)
    transport = controller = sequence_server = None
    stopped = threading.Event()
    try:
        with startup_stop_signals():
            transport = Ros2Transport(args.namespace)
            transport.ready()
            controller = ManagedController(transport, model,
                                           max_velocity=args.max_velocity or None)
        signal.signal(signal.SIGINT, lambda *_: stopped.set())
        signal.signal(signal.SIGTERM, lambda *_: stopped.set())
        server = RosControlServer(transport.node, controller, callback_group=transport.group)
        import yaml
        from robot_application_toolkit.moveit_server import MoveItSequenceServer

        from .configuration import config_directory
        from .moveit_sequence import PiperSequenceProvider

        sequence_config = config.get("sequence_planning")
        if sequence_config is None:
            sequence_config = yaml.safe_load((config_directory() / "sequence_planning.yaml").read_text())
        controller.sequence_provider = PiperSequenceProvider(controller, sequence_config)
        sequence_server = MoveItSequenceServer(transport.node, controller.sequence_provider)

        def bool_call(method):
            def invoke(request, response):
                try:
                    method(request.data)
                    response.success = True
                except (RuntimeError, ValueError) as error:
                    response.success, response.message = False, str(error)
                return response
            return invoke

        services = [
            transport.node.create_service(SetBool, "enable", bool_call(lambda enabled: controller.enable() if enabled else controller.disable()), callback_group=transport.group),
            transport.node.create_service(SetBool, "freedrive", bool_call(controller.freedrive), callback_group=transport.group),
        ]
        def stop_call(request, response):
            try:
                controller.stop()
                response.success = True
            except (RuntimeError, ValueError) as error:
                response.success, response.message = False, str(error)
            return response
        services.append(transport.node.create_service(Trigger, "stop", stop_call, callback_group=transport.group))
        controller.start()
        print(f"Piper ros2_control application services ready at {args.namespace}", flush=True)
        stopped.wait()
        server.close()
    except KeyboardInterrupt:
        pass
    finally:
        try:
            if sequence_server:
                sequence_server.retire()
        finally:
            try:
                if controller:
                    controller.close()
            finally:
                try:
                    if transport:
                        try:
                            # Drain queued heartbeat callbacks before destroying
                            # their subscription on Humble's executor.
                            transport.executor.shutdown(timeout_sec=3.0)
                            transport.thread.join(timeout=3.0)
                            if transport.thread.is_alive():
                                raise RuntimeError("Piper callback executor did not retire")
                            if sequence_server:
                                sequence_server.close()
                        finally:
                            transport.close()
                finally:
                    identity.close()


if __name__ == "__main__":
    main()
