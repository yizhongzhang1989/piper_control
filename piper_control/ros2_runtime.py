"""Dashboard/application compatibility over standard ros2_control controllers.

This process never opens CAN and never executes a joint trajectory loop. Planning,
tool frames and browser leases remain application services; controller_manager
owns execution. Native ROS clients can use the same standard controllers directly.
"""

import argparse
import copy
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

    def __init__(self, transport, model, max_velocity=None):
        super().__init__(transport, model, max_velocity=max_velocity)
        self._action_handle = self._action_result = None
        self._action_succeeded = False
        self._q = np.asarray(transport.read()["positions"], dtype=float)
        self._mode = "idle"


    def settings(self):
        with self._lock:
            return self._ros2_settings()


    def _ros2_settings(self):
        # Only settings that this adapter actually applies are advertised.
        super().settings()
        for name in ("goal_velocity_window", "tcp_position_tolerance"):
            key = "motion." + name
            self._settings.fields.pop(key, None)
        impedance = self.backend.read().get('impedance')
        if impedance is not None:
            self._settings_impedance = copy.deepcopy(impedance)
            for name, state_key, label, maximum, unit in (
                    ('impedance.stiffness', 'stiffness', '关节刚度', 500., 'Nm/rad'),
                    ('impedance.damping', 'damping', '关节阻尼', 100., 'Nm/(rad/s)'),
                    ('freedrive.damping', 'freedrive_damping', '拖动阻尼', 100., 'Nm/(rad/s)')):
                self._settings.fields['driver.' + name] = dict(
                    label=label, group='电机增益', min=.0001, max=maximum, unit=unit,
                    mode='live', type='number', nullable=False, size=len(impedance[state_key]),
                    read=lambda key=state_key: copy.deepcopy(self._settings_impedance[key]), write=None)
            revision = impedance['revision']
            previous = getattr(self, '_hardware_settings_revision', revision)
            if revision != previous:
                self._settings.revision += 1
            self._hardware_settings_revision = revision
        return self._settings.snapshot()


    def configure_settings(self, changes, revision=None):
        with self._lock:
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
    args = parser.parse_args()
    _, config = load_config(args.config)
    model = RobotModel(end_effector=config["end_effector"],
                       calibration_file=args.kinematic_calibration, instance_id=config["id"])
    identity = reserve_namespace(args.namespace)
    transport = controller = None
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
        if controller:
            controller.close()
        if transport:
            transport.close()
        identity.close()


if __name__ == "__main__":
    main()
