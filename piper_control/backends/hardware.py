"""ROS boundary to the unchanged, calibrated Piper_workspace C++ driver.

No CAN protocol or compensation is duplicated here. Drivers started by this
backend are closed with it; externally managed drivers retain their own lifetime.
External drivers receive a hold handoff; owned drivers perform native firmware exit.
"""

from __future__ import annotations

import copy
import fcntl
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import threading
import time
import uuid

import yaml


def _startup_handoff_problem(control):
    if 'controlled_startup' not in control:
        return None  # Existing native drivers have no startup transaction.
    startup = control['controlled_startup']
    if (not isinstance(startup, dict) or startup.get('phase') != 'running'
            or startup.get('transferred') is not True or startup.get('interfaces_ready') is not True
            or startup.get('cancel_requested') is not False or startup.get('failure') != ''
            or any(not isinstance(startup.get(key), str) or not startup[key]
                   for key in ('instance_id', 'configuration_id', 'operation_id'))):
        return 'controlled startup handoff is incomplete or faulted'
    return None


class HardwareBackend:
    name = "hardware"

    @property
    def owns_driver(self):
        return self.driver_process is not None

    def __init__(self, config=None, launch_driver=False, timeout=12.0,
                 kp=None, kd=None, friction_scale=None, gravity_scale=None,
                 monitor_motor_velocity=False):
        if type(monitor_motor_velocity) is not bool:
            raise ValueError("monitor_motor_velocity must be boolean")
        from piper_control.configuration import load_config
        config_path, self.config = load_config(config)
        self.arm_id = self.config["id"]
        self.namespace = self.config["namespace"]
        from piper_control.hold_guardian import state_directory
        intent_path = state_directory() / f"tracking_{self.config['can_port']}_holding_damping.json"
        self._pending_damping_recovery = False
        self._damping_intent = None
        self._declared_gain_matcher = self._declared_gain_witness = None
        if intent_path.exists():
            try:
                from piper_control.holding_damping import read_intent
                identity = dict(namespace=self.namespace,can_port=self.config['can_port'])
                self._damping_intent = read_intent(intent_path,identity)
                self._pending_damping_recovery = self._damping_intent['requires_restore']
            except Exception:
                self._pending_damping_recovery = True
        self.config_path = config_path
        self.kp = list(map(float, self.config["kp"] if kp is None else kp))
        self.kd = list(map(float, self.config["kd"] if kd is None else kd))
        if len(self.kp) != 6 or not all(math.isfinite(v) and 0 <= v <= 500 for v in self.kp):
            raise ValueError("kp requires six finite values within the driver range 0..500 Nm/rad")
        if len(self.kd) != 6 or not all(math.isfinite(v) and (v == -1 or 0 <= v <= 100) for v in self.kd):
            raise ValueError("kd requires six finite values: -1 for automatic damping or 0..100 Nm/(rad/s)")
        self.friction_scale = None if friction_scale is None else float(friction_scale)
        if self.friction_scale is not None and not (math.isfinite(self.friction_scale) and 0 <= self.friction_scale <= 1):
            raise ValueError("friction_scale must be finite and within 0..1")
        self.gravity_scale = None if gravity_scale is None else float(gravity_scale)
        if self.gravity_scale is not None and not (math.isfinite(self.gravity_scale) and 0 <= self.gravity_scale <= 1):
            raise ValueError("gravity_scale must be finite and within 0..1")
        self._lock = threading.RLock()
        self._positions = None
        self._velocities = []
        self._efforts = []
        self._joint_received = 0.0
        self._status_received = 0.0
        self._control_received = 0.0
        self._ready_since = None
        self._status = None
        self._control = {}
        self._runtime_driver_parameters = {}
        self._closed = False
        self.driver_process = None
        self._writer_lock = None
        self._node = None
        self._context = None
        self._executor = None
        self._thread = None
        self._last_target = None
        self.initial_target = None
        self._motor_monitor = None
        self._command_generation = 0
        try:
            self._connect_ros()
            lock_path = Path(f"/tmp/piper_control_{self.config['can_port']}.lock")
            self._writer_lock = lock_path.open("a+")
            try:
                fcntl.flock(self._writer_lock.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError as exc:
                raise RuntimeError(f"Another piper_control owns {self.config['can_port']}") from exc
            if monitor_motor_velocity:
                # This receiver only observes CAN. It neither maps coordinates
                # nor changes gains, compensation, or the native held target.
                from .motor_feedback import MotorFeedbackReceiver
                self._motor_monitor = MotorFeedbackReceiver(self.config['can_port'])
            if launch_driver:
                # Discover before launch to avoid opening a second CAN writer.
                # Attaching never transfers an existing driver's process ownership.
                discovery_until = time.monotonic() + 1.0
                feedback_topic = f"{self.namespace}/joint_states_feedback"
                while (time.monotonic() < discovery_until and self._positions is None
                       and self._node.count_publishers(feedback_topic) == 0):
                    time.sleep(0.02)
                publisher_count = self._node.count_publishers(feedback_topic)
                if publisher_count > 1:
                    raise RuntimeError(f"Multiple driver publishers already exist at {feedback_topic}")
                if self._positions is None and publisher_count == 0:
                    self._launch_driver()
                else:
                    print(f"Using existing Piper driver at {self.namespace}", flush=True)
            deadline = time.monotonic() + timeout
            startup_issue = "waiting for feedback"
            while time.monotonic() < deadline:
                snapshot, startup_issue = self._initialization_snapshot()
                if snapshot is not None:
                    state, target = snapshot
                    # Establish the original target before any guardian command
                    # or configuration-service keepalive can publish a frame.
                    self.initial_target = target
                    self._command_generation = state.get('physical_teach', {}).get('generation', 0)
                    retained_gains = state['extra'].get('initial_retained_mit_gains')
                    if retained_gains is not None:
                        # Validated with this same target/feedback snapshot,
                        # before even the first guardian/configuration keepalive.
                        self.kp = list(retained_gains['kp'])
                        self.kd = list(retained_gains['kd'])
                    elif state['enabled'] and state['extra'].get('declared_gain_recovery'):
                        evidence=state['extra']['declared_gain_recovery']
                        self.kp,self.kd=list(evidence['kp']),list(evidence['kd'])
                    self._take_over_guardian()
                    if launch_driver and state["enabled"]:
                        self.command(self.initial_target)
                        if self._control.get("mode") != "mit":
                            self._set_mode("mit")
                    self._apply_gravity_scale()
                    self._apply_friction_scale()
                    break
                if self.driver_process and self.driver_process.poll() is not None:
                    raise RuntimeError(f"Driver exited; see {self.driver_log}")
                time.sleep(0.01)
            else:
                raise TimeoutError(
                    f"Cannot establish initial target at {self.namespace}: {startup_issue}"
                )
        except BaseException:
            self.close()
            raise

    def _initialization_snapshot(self):
        """Choose a target only from one coherent, fresh feedback snapshot."""
        with self._lock:
            state = self.read()
            if not state["connected"]:
                return None, "waiting for fresh joint and firmware feedback"
            status = self._status
            if (len(status.motor_enable_valid) != 6 or not all(status.motor_enable_valid)
                    or len(status.motor_enabled) != 6):
                return None, "waiting for valid motor-enable feedback"
            if any(status.motor_enabled) and not all(status.motor_enabled):
                return None, "motor-enable feedback is only partially enabled"
            control = self._control
            if (not isinstance(control, dict) or not control
                    or time.monotonic() - self._control_received >= .2):
                return None, "waiting for fresh driver control state"
            mode = control.get("mode")
            if not isinstance(mode, str) or not mode:
                return None, "waiting for driver control mode"
            if mode == "observe" or control.get("read_only", False) is not False:
                return None, "read-only driver cannot supply a control handoff"
            startup_problem = _startup_handoff_problem(control)
            if startup_problem:
                return None, startup_problem
            if not state["enabled"]:
                # All six motors are explicitly disabled, rather than merely
                # missing enable-valid feedback. A previous MIT target is stale.
                return (state, list(state["positions"])), None
            if mode == "joint_stream":
                return None, "explicit joint-stream handoff required; MIT startup cannot change its mode"
            firmware_mit = (status.ctrl_mode == 1 and status.mode_feedback == 6
                            and status.teach_status != 1)
            if mode == "mit":
                if not firmware_mit or not state["command_ready"] or not control.get("mit_ready"):
                    return None, "waiting for consistent ready MIT feedback"
                held = control.get("mit_target")
                if (isinstance(held, list) and len(held) == 6
                        and all(isinstance(v, (int, float)) and math.isfinite(v) for v in held)):
                    if self._pending_damping_recovery and not ('mit_target_kp' in control and 'mit_target_kd' in control):
                        evidence=(self._damping_intent or {}).get('gain_observation')
                        if evidence is None or 'mit_target_kp' in control or 'mit_target_kd' in control:
                            return None, 'pending damping recovery requires native retained gain telemetry'
                        try:
                            proof=self._recover_declared_gain_sample(state,evidence)
                        except (ValueError,RuntimeError,KeyError,OSError) as exc:
                            self._declared_gain_matcher=None
                            return None, 'pending declared gain recovery rejected: '+str(exc)
                        if proof is None:return None, 'waiting for a static declared gain recovery window'
                        state['extra']['declared_gain_recovery']=proof
                    if 'mit_target_kp' in control or 'mit_target_kd' in control:
                        for key, upper in (('mit_target_kp', 500.), ('mit_target_kd', 100.)):
                            gain = control.get(key)
                            if (not isinstance(gain, list) or len(gain) != 6
                                    or any(type(v) not in (int, float) or not math.isfinite(v)
                                           or not 0 <= v <= upper for v in gain)):
                                return None, 'waiting for valid retained MIT gains'
                        # Only an actual retained target has retained gains. The
                        # native startup/timeout state exposes all three as null.
                        state['extra']['initial_retained_mit_gains'] = {
                            'kp': list(control['mit_target_kp']),
                            'kd': list(control['mit_target_kd']),
                        }
                    if self._pending_damping_recovery:
                        for requested,key in ((self.gravity_scale,'gravity_scale_applied'),
                                              (self.friction_scale,'friction_scale_applied')):
                            if requested is not None and control.get(key)!=requested:
                                return None, 'pending damping recovery cannot change the native compensation profile'
                    return (state, list(held)), None
                if control.get("position_hold_on_timeout"):
                    return None, "enabled persistent MIT hold has no valid target"
            elif firmware_mit:
                return None, "driver and firmware control modes disagree"
            return (state, list(state["positions"])), None

    def _connect_ros(self):
        try:
            import rclpy
            from rclpy.context import Context
            from rclpy.executors import SingleThreadedExecutor
            from rclpy.qos import QoSProfile, ReliabilityPolicy
            from rclpy.signals import SignalHandlerOptions
            from sensor_msgs.msg import JointState
            from std_msgs.msg import String
            from piper_x_interfaces.msg import ArmStatus, MitCommand, GripperCommand, JointCommand
            from piper_x_interfaces.srv import ConfigureArm, Enable, SetMode, CalibrateEffector
            from rcl_interfaces.srv import SetParametersAtomically, GetParameters
        except ImportError as exc:
            raise RuntimeError(
                "Hardware requires ROS 2 Humble and piper_x_interfaces. "
                "Source scripts/env.sh before starting with Python 3.10."
            ) from exc
        self._rclpy = rclpy
        self._MitCommand, self._Enable, self._SetMode = MitCommand, Enable, SetMode
        self._GripperCommand = GripperCommand
        self._JointCommand = JointCommand
        self._gripper_feedback = None
        self._gripper_received = 0.
        self._gripper_target = None
        self._ConfigureArm = ConfigureArm
        self._CalibrateEffector = CalibrateEffector
        self._SetParametersAtomically, self._GetParameters = SetParametersAtomically, GetParameters
        self._context = Context()
        rclpy.init(context=self._context, signal_handler_options=SignalHandlerOptions.NO)
        self._node = rclpy.create_node("piper_control_hardware", namespace=self.namespace, context=self._context)
        topic = lambda name: f"{self.namespace}/{name}"
        self._node.create_subscription(JointState, topic("joint_states_feedback"), self._on_joints, 1)
        self._node.create_subscription(ArmStatus, topic("arm_status"), self._on_status, 1)
        self._node.create_subscription(String, topic("control_state"), self._on_control, 1)
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self._publisher = self._node.create_publisher(MitCommand, topic("command/mit"), qos)
        self._joint_publisher = self._node.create_publisher(JointCommand, topic('command/joints'), 1)
        self._gripper_publisher = self._node.create_publisher(GripperCommand, topic('command/gripper'), qos)
        self._enable_client = self._node.create_client(Enable, topic("enable_srv"))
        self._mode_client = self._node.create_client(SetMode, topic("set_mode"))
        self._configure_client = self._node.create_client(ConfigureArm, topic("configure_arm"))
        self._calibrate_client = self._node.create_client(CalibrateEffector, topic('calibrate_effector'))
        self._parameters_client = self._node.create_client(SetParametersAtomically, topic('piper_x_driver/set_parameters_atomically'))
        self._get_parameters_client = self._node.create_client(GetParameters, topic('piper_x_driver/get_parameters'))
        self._parameter_query = None
        self._node.create_timer(2., self._poll_driver_parameters)
        self._executor = SingleThreadedExecutor(context=self._context)
        self._executor.add_node(self._node)
        self._thread = threading.Thread(target=self._spin, name="piper-feedback", daemon=True)
        self._thread.start()

    def _poll_driver_parameters(self):
        if not self._get_parameters_client.service_is_ready():
            return
        if self._parameter_query is not None and not self._parameter_query.done():
            return
        request = self._GetParameters.Request()
        request.names = ['s_a','adaptive_stiffness_b','adaptive_stiffness_power','offset_ramp_s',
                         'friction_error_epsilon','friction_velocity_epsilon','target_velocity_cutoff_hz',
                         'wrench_estimation_enabled']
        self._parameter_query = self._get_parameters_client.call_async(request)
        def received(future):
            try:
                from rclpy.parameter import parameter_value_to_python
                values = {k:parameter_value_to_python(v) for k,v in zip(request.names,future.result().values)}
                with self._lock:
                    self._runtime_driver_parameters.update(values)
            except Exception:
                pass  # Telemetry freshness and command errors remain owned by read().
        self._parameter_query.add_done_callback(received)

    def _spin(self):
        while not self._closed and self._context.ok():
            self._executor.spin_once(timeout_sec=0.05)

    def _launch_driver(self):
        from ament_index_python.packages import get_package_prefix
        executable = Path(get_package_prefix("piper_x_driver")) / "lib/piper_x_driver/driver"
        if not executable.is_file():
            raise FileNotFoundError(f"Build and source install/setup.bash first: {executable}")
        log_dir = Path(os.environ.get("XDG_STATE_HOME", str(Path.home() / ".local/state"))) / "piper_control"
        log_dir.mkdir(parents=True, exist_ok=True)
        self.driver_log = log_dir / f"driver_{self.arm_id}.log"
        args = [str(executable), "--ros-args", "-r", f"__ns:={self.namespace}",
                "-p", f"arm_id:={self.arm_id}", "-p", f"config_file:={self.config_path}",
                "-p", "position_hold_on_timeout:=true"]
        with self.driver_log.open("a") as output:
            self.driver_process = subprocess.Popen(
                args, stdin=subprocess.DEVNULL, stdout=output, stderr=subprocess.STDOUT,
                start_new_session=True,
            )
        (log_dir / f"driver_{self.arm_id}.pid").write_text(str(self.driver_process.pid) + "\n")
        print(f"Started Piper driver PID {self.driver_process.pid} at {self.namespace}; "
              f"owned by controller, log: {self.driver_log}", flush=True)

    def _stop_owned_driver(self):
        process = self.driver_process
        if process is None:
            return  # An independently launched driver belongs to its original owner.
        was_running = process.poll() is None
        if was_running:
            print(f"Stopping owned Piper driver PID {process.pid}", flush=True)
            process.send_signal(signal.SIGINT)
        try:
            code = process.wait(timeout=8.0)
        except subprocess.TimeoutExpired as exc:
            raise RuntimeError(
                f"Piper driver PID {process.pid} did not finish shutdown; see {self.driver_log}"
            ) from exc
        if was_running and code != 0:
            raise RuntimeError(f"Piper driver shutdown failed ({code}); see {self.driver_log}")

    def _recover_declared_gain_sample(self,state,evidence):
        from .retained_gain_observation import NativeGainWitness,StaticGainMatcher
        state['extra']['driver_age']=time.monotonic()-self._control_received
        anchor=self._damping_intent['anchor'];d=state['extra']['driver']
        if (d['mit_target']!=anchor['actuator'] or d['configuration']!=anchor['driver_configuration']
                or [d[k] for k in ('gravity_scale_applied','friction_scale_applied','s_a_applied')]!=anchor['scales']):
            raise RuntimeError('Saved hold target or native configuration changed')
        self.require_exclusive_mit_publisher()
        if self._declared_gain_witness is None:
            self._declared_gain_witness=NativeGainWitness(evidence['native_identity'])
        self._declared_gain_witness.check()
        if self._declared_gain_matcher is None:
            self._declared_gain_matcher=StaticGainMatcher(evidence['candidates'])
        return self._declared_gain_matcher.feed(self._control_received,state)

    def observe_declared_gain_window(self,candidates,witness):
        """Explicit read-only preflight; ROS callbacks continue while it waits."""
        from .retained_gain_observation import StaticGainMatcher
        matcher=StaticGainMatcher(candidates);until=time.monotonic()+.6
        while time.monotonic()<until:
            witness.check();self.require_exclusive_mit_publisher()
            with self._lock:
                stamp,state=self._control_received,self.firmware_snapshot()
            result=matcher.feed(stamp,state)
            if result is not None:return result
            time.sleep(.005)
        raise RuntimeError('No fresh stationary native gain window before timeout')

    def _on_joints(self, msg):
        indexes = {name: index for index, name in enumerate(msg.name)}
        if any(f"joint{i}" not in indexes for i in range(1, 7)):
            return
        order = [indexes[f"joint{i}"] for i in range(1, 7)]
        if not msg.position or len(msg.position) <= max(order):
            return
        with self._lock:
            self._positions = [float(msg.position[i]) for i in order]
            self._velocities = [float(msg.velocity[i]) for i in order] if len(msg.velocity) > max(order) else []
            self._efforts = [float(msg.effort[i]) for i in order] if len(msg.effort) > max(order) else []
            self._joint_received = time.monotonic()
            if 'gripper' in indexes:
                i = indexes['gripper']
                if len(msg.position) > i:
                    self._gripper_feedback = dict(width=float(msg.position[i]),
                        velocity=float(msg.velocity[i]) if len(msg.velocity) > i else None,
                        effort=float(msg.effort[i]) if len(msg.effort) > i else None)
                    self._gripper_received = time.monotonic()

    def _on_status(self, msg):
        with self._lock:
            now = time.monotonic()
            ready = msg.ctrl_mode == 1 and msg.mode_feedback == 6 and msg.teach_status != 1
            if not ready:
                self._ready_since = None
            elif self._ready_since is None or now - self._status_received >= .2:
                self._ready_since = now
            self._status = msg
            self._status_received = now

    def _on_control(self, msg):
        try:
            payload = json.loads(msg.data)
        except ValueError:
            return
        with self._lock:
            self._control = payload
            self._control_received = time.monotonic()

    def read(self):
        with self._lock:
            now = time.monotonic()
            age = now - self._joint_received if self._joint_received else math.inf
            status_age = now - self._status_received if self._status_received else math.inf
            status = self._status
            errors = []
            if status is not None:
                segments = list(status.feedback_age[:3])
                can_age = max(segments) + status_age if all(v >= 0 for v in segments) else math.inf
                age = max(age, can_age)
                if status.err_code:
                    errors.append(f"Firmware error 0x{status.err_code:04x}")
                if status.arm_status:
                    errors.append(f"Firmware arm status {status.arm_status}")
                if status.last_error:
                    errors.append(status.last_error)
            enabled = bool(status and all(status.motor_enabled) and all(status.motor_enable_valid) and status_age < 1)
            # Match the existing driver's target/feedback watchdog at 0.2 s.
            # ROS float arrays can yield NumPy scalars. A stale CAN age must
            # still produce a Python bool for HTTP/WebSocket state encoding.
            connected = bool(self._positions is not None and age < 0.2 and status_age < 0.2)
            command_ready = bool(connected and enabled and self._ready_since is not None
                                 and now - self._ready_since >= .1)
            if 'controlled_startup' in self._control:
                problem = _startup_handoff_problem(self._control)
                if problem or now-self._control_received >= .2:
                    command_ready = False
                    errors.append(problem or 'controlled startup state is stale')
                elif not self._control.get('mit_ready'):
                    command_ready = False
            physical = dict(self._control.get('physical_teach') or {})
            physical['active'] = bool(physical.get('active') or (status and status.teach_status in (1, 3, 4, 5)))
            physical['pending'] = bool(physical.get('pending') or physical['active'])
            if physical['pending']:
                command_ready = False
                errors = [e for e in errors if not e.startswith('Physical teaching')]
            grip_ages = list(status.feedback_age) if status is not None else []
            gripper_fresh = len(grip_ages) > 3 and 0 <= grip_ages[3] and grip_ages[3]+status_age < .2
            grip = dict(getattr(self, '_gripper_feedback', None) or {})
            if now-self._control_received < .2:
                for key, source in (('velocity','gripper_velocity'),('effort','gripper_force')):
                    if grip.get(key) is None:
                        grip[key] = self._control.get(source)
            return {
                "positions": list(self._positions or []), "velocities": list(self._velocities),
                "efforts": list(self._efforts), "enabled": enabled, "connected": connected,
                "feedback_age": age if math.isfinite(age) else None, "errors": errors,
                "command_ready": command_ready,
                "physical_teach": physical,
                "freedrive_confirmed": bool(connected and now-self._control_received < .2
                    and self._control.get('mode') == 'mit'
                    and self._control.get('applied_kp') == [0.]*6),
                'gripper': dict(grip,
                    available=self.config['end_effector'] in ('gripper', 'gripper_with_wrench'),
                    connected=bool(gripper_fresh and status and getattr(status, 'gripper_valid', False)
                        and now-getattr(self, '_gripper_received', 0.) < .2),
                    enabled=bool(status and getattr(status, 'gripper_enabled', False)),
                    target=getattr(self, '_gripper_target', None), max_width=.07, max_effort=5.,
                    effort_unit='SDK effort scale (not certified contact force)'),
                "extra": {"can_port": self.config["can_port"], "namespace": self.namespace,
                          "firmware": None if status is None else {
                              "ctrl_mode": int(status.ctrl_mode), "mode_feedback": int(status.mode_feedback),
                              "teach_status": int(status.teach_status), "arm_status": int(status.arm_status),
                              "err_code": int(status.err_code), "command_ready": command_ready,
                          },
                          "command_gains": {"kp": list(self.kp), "kd": list(self.kd)},
                          "friction_scale": {"requested": self.friction_scale,
                                             "applied": self._control.get("friction_scale_applied")},
                          "driver": copy.deepcopy(self._control), "status_age": status_age if math.isfinite(status_age) else None,
                          "driver_pid": self.driver_process.pid if self.driver_process else None},
            }

    def require_disabled_tuning(self):
        state = self.read()
        if not state['connected'] or state['enabled']:
            raise RuntimeError('Driver tuning requires fresh feedback and disabled motors')
        if any(self._status.motor_enabled) or not all(self._status.motor_enable_valid):
            raise RuntimeError('All six motors must be confirmed disabled for driver tuning')

    def configure_driver_parameters(self, changes):
        """Reuse the vendor services; never stop the persistent CAN driver.

        These settings can change support torque. The disabled precondition is
        checked again at the hardware boundary, independently of the HTTP API.
        ROS/configure services are individually acknowledged, not a transaction
        across two services. Failure is reported and live values remain visible.
        """
        from rclpy.parameter import Parameter
        self.require_disabled_tuning()
        runtime = {k:v for k,v in changes.items() if k not in ('gravity_scale','friction_scale')}
        # ConfigureArm reloads its YAML and resets these live values. Preserve
        # the complete acknowledged runtime set before changing compensation.
        if any(k in changes for k in ('gravity_scale','friction_scale')):
            names = ['s_a','adaptive_stiffness_b','adaptive_stiffness_power','offset_ramp_s',
                     'friction_error_epsilon','friction_velocity_epsilon','target_velocity_cutoff_hz']
            config = self._control['configuration']
            preserved = {k:self._runtime_driver_parameters.get(k,config[k]) for k in names}
            runtime = dict(preserved,**runtime)
        if any(k in changes for k in ('gravity_scale','friction_scale')):
            old_gravity,old_friction = self.gravity_scale,self.friction_scale
            self.gravity_scale = float(changes.get('gravity_scale',old_gravity if old_gravity is not None else self._control['gravity_scale_applied']))
            self.friction_scale = float(changes.get('friction_scale',old_friction if old_friction is not None else self._control['friction_scale_applied']))
            try:
                if 'gravity_scale' in changes:
                    # This service sets both scales. A disabled drive may still
                    # show the old applied value even after a different request
                    # was accepted, so equality with applied is not a no-op test.
                    self._apply_gravity_scale(force=True)
                else:
                    self._apply_friction_scale(force=True)
            except Exception:
                self.gravity_scale,self.friction_scale = old_gravity,old_friction
                raise
        if runtime:
            request = self._SetParametersAtomically.Request()
            request.parameters = [Parameter(k,value=v if isinstance(v,bool) else float(v)).to_parameter_msg()
                                  for k,v in runtime.items()]
            response = self._call(self._parameters_client,request)
            if not response.result.successful:
                raise RuntimeError(response.result.reason)
            request = self._GetParameters.Request()
            request.names = list(runtime)
            reply = self._call(self._get_parameters_client,request)
            actual = {k:(p.bool_value if isinstance(runtime[k],bool) else p.double_value)
                      for k,p in zip(request.names,reply.values)}
            self._runtime_driver_parameters.update(actual)
            if actual != runtime:
                raise RuntimeError('Driver did not confirm all parameter values; refresh current settings')

    def command_gripper(self, width, effort):
        state = self.read()
        if not state['gripper']['available'] or not state['gripper']['connected']:
            raise RuntimeError('Fresh gripper feedback required')
        if not all(math.isfinite(v) for v in (width, effort)) or not 0 <= width <= .07 or not 0 <= effort <= 5:
            raise ValueError('Gripper command is outside device limits')
        message = self._GripperCommand()
        if state.get('physical_teach', {}).get('pending'):
            raise RuntimeError('Physical teaching button owns control')
        message.width, message.effort = float(width), float(effort)
        if hasattr(message, 'physical_teach_generation'):
            message.physical_teach_generation = getattr(self, '_command_generation', 0)
        self._gripper_publisher.publish(message)
        self._gripper_target = dict(width=width, effort=effort)

    def command_freedrive(self, actuator=None):
        """Reuse native gravity/friction compensation with zero position stiffness.

        Normal gains remain untouched. No firmware drag/teach or gripper command
        is sent; the same native MIT watchdog continues owning the CAN bus.
        """
        state = self.read()
        if not state['connected'] or not state['enabled'] or not state['command_ready']:
            raise RuntimeError('Fresh, enabled MIT feedback required for freedrive')
        target = list(state['positions'] if actuator is None else actuator)
        self.command(target, kp_override=[0.]*6)
        return list(state['positions'])

    def exit_freedrive(self, actuator=None):
        state = self.read()
        if not state['connected']:
            raise RuntimeError('Fresh feedback required to capture the freedrive hold pose')
        target = list(state['positions'] if actuator is None else actuator)
        if state['enabled']:
            self.command(target)
        return list(state['positions'])

    def capture_hold_position(self, actuator=None):
        return self.exit_freedrive(actuator)

    def command(self, q, dq=None, torque=None, *, kp_override=None):
        values = list(map(float, q))
        velocity = [0.0] * 6 if dq is None else list(map(float, dq))
        effort = [0.0] * 6 if torque is None else list(map(float, torque))
        if (any(len(v) != 6 for v in (values, velocity, effort))
                or not all(math.isfinite(v) for v in values + velocity + effort)):
            raise ValueError("command requires six finite positions, velocities and torques")
        if self._closed:
            raise RuntimeError("Hardware backend is closed")
        message = self._MitCommand()
        message.position, message.velocity = values, velocity
        message.kp, message.kd = self.kp if kp_override is None else kp_override, self.kd
        message.torque = effort
        if hasattr(message, 'physical_teach_generation'):
            message.physical_teach_generation = getattr(self, '_command_generation', 0)
        if getattr(self, '_control', {}).get('physical_teach', {}).get('pending'):
            raise RuntimeError('Physical teaching button owns control')
        self._publisher.publish(message)
        self._last_target = values

    def firmware_snapshot(self):
        with self._lock:
            state = self.read()
            state['enabled'] = bool(state['enabled'] and self._status is not None
                and len(self._status.motor_enabled) == 6 and len(self._status.motor_enable_valid) == 6)
            state['extra']['driver_age'] = time.monotonic() - self._control_received
            state['extra']['driver_last_error'] = getattr(self._status, 'last_error', None)
            return state

    def require_exclusive_mit_publisher(self):
        if any(self._node.count_publishers(f'{self.namespace}/{topic}') != 1
               for topic in ('command/mit', 'command/joints', 'control_state')):
            raise RuntimeError('Damping trial requires one discovered command/state producer')

    def firmware_request_mode(self, mode):
        if mode not in ('joint_stream', 'joint_stream_hold', 'mit'):
            raise ValueError('Unsupported experimental firmware mode')
        if mode == 'joint_stream' and any(self._node.count_publishers(f'{self.namespace}/{topic}') != 1
                for topic in ('command/mit', 'command/joints', 'control_state')):
            raise RuntimeError('Firmware entry requires one discovered publisher for each command and driver state topic')
        if not self._mode_client.wait_for_service(timeout_sec=.1):
            raise RuntimeError('Firmware mode service unavailable')
        request = self._SetMode.Request()
        request.mode = mode
        if hasattr(request, 'physical_teach_generation'):
            request.physical_teach_generation = getattr(self, '_command_generation', 0)
        return self._mode_client.call_async(request)

    def firmware_send_joints(self, target, speed_percent):
        if self._closed:
            raise RuntimeError('Hardware backend is closed')
        message = self._JointCommand()
        message.position, message.speed_percent = list(target), speed_percent
        if hasattr(message, 'physical_teach_generation'):
            message.physical_teach_generation = getattr(self, '_command_generation', 0)
        self._joint_publisher.publish(message)

    @staticmethod
    def _call(client, request, timeout=5.0, keepalive=None):
        deadline = time.monotonic() + timeout
        while not client.wait_for_service(timeout_sec=.005 if keepalive else timeout):
            if time.monotonic() >= deadline:
                raise TimeoutError(f"Driver service unavailable: {client.srv_name}")
            if keepalive:
                keepalive()
        done = threading.Event()
        future = client.call_async(request)
        future.add_done_callback(lambda _: done.set())
        deadline = time.monotonic() + timeout
        while not done.wait(.005 if keepalive else timeout):
            if time.monotonic() >= deadline:
                raise TimeoutError(f"Driver service timeout: {client.srv_name}")
            if keepalive:
                keepalive()
        return future.result()

    def _apply_friction_scale(self, force=False):
        if self.friction_scale is None:
            return

        def confirmed():
            with self._lock:
                applied = self._control.get("friction_scale_applied")
                return (time.monotonic() - self._control_received < .2
                        and isinstance(applied, (int, float))
                        and math.isfinite(applied) and abs(applied-self.friction_scale) < 1e-6)

        if confirmed() and not force:
            return
        state = self.read()
        target = list(self._last_target or self.initial_target)
        keepalive = (lambda: self.command(target)) if state["enabled"] and self._control.get("mode") == "mit" else None
        request = self._ConfigureArm.Request()
        request.end_effector = self.config["end_effector"]
        request.gravity_scale = float(self.config.get("gravity_scale", 1.0))
        # The restore branch reloads models and the source adaptive stiffness;
        # runtime editing reapplies the acknowledged parameter set afterwards.
        # -2.0 would turn stiffness off for calibration. Neither writes files.
        request.friction_scale = -4.0-self.friction_scale
        response = self._call(self._configure_client, request, keepalive=keepalive)
        if not response.success:
            raise RuntimeError(response.message)
        if not state['enabled']:
            return  # Service confirms the setpoint; no MIT output advances its applied ramp.
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline:
            if keepalive:
                keepalive()
            if confirmed():
                return
            time.sleep(.005)
        raise RuntimeError("Driver did not confirm the requested runtime friction_scale")

    def _apply_gravity_scale(self, force=False):
        if self.gravity_scale is None:
            return

        def confirmed():
            with self._lock:
                value = self._control.get('gravity_scale_applied')
                return (time.monotonic()-self._control_received < .2
                        and isinstance(value, (int, float)) and math.isfinite(value)
                        and abs(value-self.gravity_scale) < 1e-6)

        if confirmed() and not force:
            return
        state = self.read()
        target = list(self._last_target or self.initial_target)
        keepalive = (lambda: self.command(target)) if state['enabled'] and self._control.get('mode') == 'mit' else None
        request = self._ConfigureArm.Request()
        request.end_effector = self.config['end_effector']
        request.gravity_scale = self.gravity_scale
        # The vendor's negative friction sentinel ignores gravity entirely.
        # Its regular service applies gravity but also saves the source YAML.
        # Keep this profile a local override: retain the original source bytes.
        request.friction_scale = float(self.friction_scale if self.friction_scale is not None
                                       else self._control['friction_scale_applied'])
        original = self.config_path.read_bytes()
        try:
            response = self._call(self._configure_client, request, keepalive=keepalive)
            if not response.success:
                raise RuntimeError(response.message)
        finally:
            if self.config_path.read_bytes() != original:
                temporary = self.config_path.with_suffix('.profile-restore.tmp')
                temporary.write_bytes(original)
                temporary.replace(self.config_path)
        if not state['enabled']:
            return  # Do not enable or publish merely to observe the compensation ramp.
        deadline = time.monotonic()+5.
        while time.monotonic() < deadline:
            if keepalive:
                keepalive()
            if confirmed():
                return
            time.sleep(.005)
        raise RuntimeError('Driver did not confirm the requested runtime gravity_scale')

    def reload_calibration(self):
        self.require_disabled_tuning()
        names=['s_a','adaptive_stiffness_b','adaptive_stiffness_power','offset_ramp_s',
               'friction_error_epsilon','friction_velocity_epsilon','target_velocity_cutoff_hz']
        config=self._control['configuration']
        runtime={k:self._runtime_driver_parameters.get(k,config[k]) for k in names}
        self.gravity_scale=self.gravity_scale if self.gravity_scale is not None else self._control['gravity_scale_applied']
        self.friction_scale=self.friction_scale if self.friction_scale is not None else self._control['friction_scale_applied']
        self._apply_gravity_scale(force=True)
        self.configure_driver_parameters(runtime)

    def calibrate_gripper_zero(self):
        self.require_disabled_tuning()
        if not self.read()['gripper']['connected']:
            raise RuntimeError('Fresh gripper feedback is required')
        self._set_mode('standby')
        request=self._CalibrateEffector.Request()
        request.confirm_closed=True
        response=self._call(self._calibrate_client,request,timeout=6.)
        if not response.success:raise RuntimeError(response.message)

    def enable(self, enabled, hold_target=None):
        state = self.read()
        if enabled and state["connected"] and state["enabled"] and state["command_ready"]:
            return
        if hold_target is not None:
            hold_target = list(map(float, hold_target))
            if len(hold_target) != 6 or not all(math.isfinite(v) for v in hold_target):
                raise ValueError("hold_target requires six finite joint positions")
        request = self._Enable.Request()
        request.enable_request = bool(enabled)
        response = self._call(self._enable_client, request)
        if not response.enable_response:
            raise RuntimeError(getattr(response, "message", "Driver enable failed"))
        if enabled:
            state = self.read()
            target = list(state["positions"] if hold_target is None else hold_target)
            self.command(target)
            with self._lock:
                self._ready_since = None
            self._set_mode("mit")
            deadline = time.monotonic() + 2.0
            while time.monotonic() < deadline:
                self.command(target)
                if self.read()["command_ready"]:
                    return
                time.sleep(.005)
            firmware = self.read()["extra"]["firmware"]
            raise RuntimeError(
                f"Enabled but external MIT mode did not remain ready for 100 ms within 2 s: {firmware}"
            )

    def resume_physical_teach(self):
        state = self.read()
        physical = state.get('physical_teach', {})
        if (not state['connected'] or physical.get('active') or not physical.get('pending')
                or type(physical.get('generation')) is not int):
            raise RuntimeError('End physical teaching with the hardware button before controlling the arm')
        generation = physical['generation']
        request = self._SetMode.Request()
        request.mode = 'resume_physical_teach'
        request.physical_teach_generation = generation
        response = self._call(self._mode_client, request)
        if not response.success:
            raise RuntimeError(response.message)
        deadline = time.monotonic() + 2.
        while time.monotonic() < deadline:
            state = self.read()
            observed = state.get('physical_teach', {})
            if observed.get('generation') != generation or observed.get('active'):
                raise RuntimeError('Physical button interrupted control recovery')
            if state['command_ready'] and not observed.get('pending'):
                target = list(state['extra']['driver']['mit_target'])
                self._command_generation = generation
                self._last_target = self.initial_target = target
                return target
            time.sleep(.005)
        raise RuntimeError('Physical teaching recovery result is unconfirmed; inspect current state')

    def _set_mode(self, mode):
        request = self._SetMode.Request()
        request.mode = mode
        if hasattr(request, 'physical_teach_generation'):
            request.physical_teach_generation = getattr(self, '_command_generation', 0)
        response = self._call(self._mode_client, request)
        if not response.success:
            raise RuntimeError(response.message)

    def hold(self):
        """Hand off a fixed MIT target without changing firmware modes."""
        state = self.read()
        # Destruction of another DDS context can briefly delay this subscriber.
        # Await fresh feedback without publishing; keep the freshness threshold
        # and fail the handoff if feedback does not recover within this bound.
        deadline = time.monotonic() + .5
        while (state["enabled"] and not state["connected"]
               and not state.get('physical_teach', {}).get('pending')
               and time.monotonic() < deadline):
            time.sleep(.005)
            state = self.read()
        if state.get('physical_teach', {}).get('pending'):
            return  # The physical controller owns the hold; do not publish or start a guardian.
        if not state["enabled"]:
            return
        if not state["connected"]:
            raise RuntimeError("Cannot confirm MIT hold without fresh hardware feedback")
        target = self._last_target or self._control.get("mit_target") or state["positions"]
        if self._control.get("position_hold_on_timeout"):
            deadline = time.monotonic() + 2.0
            started = time.monotonic()
            while time.monotonic() < deadline:
                self.command(target)
                time.sleep(.005)
                with self._lock:
                    observed = self._control.get("mit_target")
                    if (self._control_received > started and self._control.get("mode") == "mit"
                            and observed and all(abs(a-b) < 1e-8 for a,b in zip(target, observed))):
                        return
            raise RuntimeError("Driver did not confirm persistent MIT hold")
        from piper_control.hold_guardian import state_directory
        session = state_directory() / "guardians" / uuid.uuid4().hex
        session.mkdir(parents=True)
        spec_path = session / "spec.json"
        spec_path.write_text(json.dumps({"namespace": self.namespace, "can_port": self.config["can_port"],
                                        "positions": target, "kp": self.kp, "kd": self.kd,
                                        "physical_teach_generation": getattr(self, '_command_generation', 0)}))
        with (session / "guardian.log").open("a") as output:
            process = subprocess.Popen([sys.executable, "-m", "piper_control.hold_guardian", "--spec", str(spec_path)],
                                       stdin=subprocess.DEVNULL, stdout=output, stderr=subprocess.STDOUT,
                                       start_new_session=True)
        deadline = time.monotonic() + 8.0
        while time.monotonic() < deadline:
            self.command(target)
            if (session / "ready").exists():
                return
            if process.poll() is not None:
                raise RuntimeError(f"MIT guardian exited; see {session / 'guardian.log'}")
            time.sleep(.005)
        raise RuntimeError(f"MIT guardian handoff unconfirmed; API must stay running: {session}")

    def _take_over_guardian(self):
        from piper_control.hold_guardian import active_path
        pointer = active_path(self.config["can_port"])
        if not pointer.exists():
            return
        spec_path = Path(json.loads(pointer.read_text())["spec"])
        session = spec_path.parent
        if (session / "done").exists():
            return
        spec = json.loads(spec_path.read_text())
        if spec["namespace"].rstrip("/") != self.namespace:
            raise RuntimeError("Guardian namespace differs from selected robot")
        target = spec["positions"]
        if (not isinstance(target, list) or len(target) != 6
                or self.initial_target is None
                or not all(isinstance(v, (int, float)) and math.isfinite(v) for v in target)
                or any(abs(a-b) > 1e-8 for a, b in zip(target, self.initial_target))):
            raise RuntimeError("Guardian target differs from confirmed driver target")
        # Both publishers send the identical desired position during handoff.
        for _ in range(10):
            self.command(target)
            time.sleep(.005)
        (session / "stop").touch()
        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline:
            self.command(target)
            if (session / "done").exists():
                return
            time.sleep(.005)
        raise RuntimeError(f"Previous MIT guardian did not acknowledge stop: {session}")

    def step(self, dt):
        pass

    @property
    def velocity_guard_available(self):
        return getattr(self, '_motor_monitor', None) is not None

    @property
    def motor_velocity_guard_limit(self):
        return self.velocity_guard_status()['limit_rad_s']

    def configure_velocity_guard(self, limit):
        if not self.velocity_guard_available:
            raise RuntimeError('Motor velocity observation was not explicitly enabled')
        self._motor_monitor.configure_velocity_guard(limit)

    def velocity_guard_status(self):
        if not self.velocity_guard_available:
            return dict(available=False, armed=False, limit_rad_s=None, event=None)
        return self._motor_monitor.velocity_guard_status()

    def close(self):
        if self._closed:
            return
        self._closed = True
        try:
            if self._motor_monitor is not None:
                self._motor_monitor.close()
            if self._thread:
                self._thread.join(timeout=1.0)
            if self._executor:
                self._executor.shutdown(timeout_sec=1.0)
            if self._node:
                self._node.destroy_node()
            if self._context and self._context.ok():
                self._context.shutdown()
        finally:
            try:
                self._stop_owned_driver()
            finally:
                if self._writer_lock:
                    self._writer_lock.close()


Hardware = HardwareBackend
