"""One controller shared by every transport and backend."""
import copy
from collections import deque
import math
import threading
import time
import uuid
import numpy as np
from robot_application_toolkit.control_lease import ControlLease, control_scope
from .planning import Planner, vector
from .model import matrix_from_pose, pose_from_matrix


class RobotController:
    def __init__(self, backend, model, rate_hz=200., max_velocity=None,
                 stream_timeout=.2, feedback_timeout=.2, goal_tolerance=.01,
                 goal_timeout=5., goal_velocity_tolerance=.02, goal_settle_time=.15,
                 tcp_position_tolerance=None, joint_goal_tolerances=None, goal_velocity_window=0.):
        for name, value in dict(rate_hz=rate_hz, stream_timeout=stream_timeout,
                                feedback_timeout=feedback_timeout, goal_tolerance=goal_tolerance,
                                goal_timeout=goal_timeout, goal_velocity_tolerance=goal_velocity_tolerance,
                                goal_settle_time=goal_settle_time).items():
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f"{name} must be positive and finite")
        if goal_settle_time > goal_timeout:
            raise ValueError("goal_settle_time cannot exceed goal_timeout")
        if (not math.isfinite(goal_velocity_window) or not 0 <= goal_velocity_window <= 5
                or goal_velocity_window+goal_settle_time > goal_timeout):
            raise ValueError('goal_velocity_window must be within 0..5 s and fit the settling timeout')
        if tcp_position_tolerance is not None and (not math.isfinite(tcp_position_tolerance) or tcp_position_tolerance <= 0):
            raise ValueError("tcp_position_tolerance must be positive and finite")
        self.backend, self.model = backend, model
        self.rate_hz = rate_hz
        self.stream_timeout, self.feedback_timeout = stream_timeout, feedback_timeout
        self.goal_tolerance, self.goal_timeout = goal_tolerance, goal_timeout
        self.joint_goal_tolerances = (np.full(len(model.names), goal_tolerance) if joint_goal_tolerances is None
                                      else vector(joint_goal_tolerances, len(model.names), 'joint_goal_tolerances'))
        if np.any(self.joint_goal_tolerances <= 0):
            raise ValueError('joint_goal_tolerances must be positive')
        self.goal_velocity_tolerance, self.goal_settle_time = goal_velocity_tolerance, goal_settle_time
        self.goal_velocity_window = goal_velocity_window
        self._goal_velocity_samples = deque()
        self.tcp_position_tolerance = tcp_position_tolerance
        self._tcp_goal = None
        self.planner = Planner(model, max_velocity)
        self._lock = threading.RLock()
        self.control_lease = ControlLease(lock=self._lock)
        self._closed = threading.Event()
        self._thread = None
        initial_target = getattr(backend, "initial_target", None)
        self._q = None if initial_target is None else np.asarray(initial_target, dtype=float)
        self._plan = None
        self._direct_target_active = False
        self._start = 0.
        self._settled_since = self._settled_last = None
        self._goal_position_reached = False
        self._goal_velocity_reached = False
        self._stream_time = None
        self._stream_goal = None
        self._twist = None
        self._freedrive = False
        self._physical_teach_generation = 0
        self._mode = "idle"
        self._motion = None
        self._history = {}
        self._error = None
        self._velocity_guard_event = None
        self._epoch = 0
        self._cycle_times = deque(maxlen=max(2, int(rate_hz*2)))
        self._reference_frame = np.eye(4)
        self._frame_revision = 0
        self._settings = None
        self._operation = None
        self._calibration = None
        self._tracking(False)
        self._holding_damping = None
        self._holding_probe = None
        if callable(getattr(backend, 'command_hold_probe', None)):
            from .holding_probe import HoldingProbe
            self._holding_probe = HoldingProbe(self)
        if callable(getattr(backend, 'holding_damping_path', None)):
            from .paired_holding_stiffness import PairedHoldingStiffness
            self._holding_damping = PairedHoldingStiffness(self)
        self._damping_recovery_unavailable = bool(self._holding_damping is None and
                                                 getattr(backend,'_pending_damping_recovery',False))

    def _physical_teach(self, data=None):
        data = self.backend.read() if data is None else data
        physical = data.get('physical_teach', {})
        generation = physical.get('generation', 0)
        if physical.get('pending') and (generation != self._physical_teach_generation
                                       or self._mode not in ('physical_teach', 'physical_teach_released')):
            self._physical_teach_generation = generation
            running = bool(self._motion and self._motion.get('status') == 'running')
            self._cancel()
            self._direct_target_active = False  # The physical controller owns the new pose.
            if running:
                self._record('aborted', 'Physical teaching button took control')
            self._freedrive = False
            with control_scope(None):
                self.control_lease.external_stop()
            if self._operation is not None:
                self._operation.cancel('Physical teaching button took control')
            if self._holding_damping is not None:
                self._holding_damping.physical_teach_interrupted(generation)
            if self._holding_probe is not None and self._holding_probe.locked:
                self._holding_probe.locked = False
                self._holding_probe.record.update(status='interrupted_by_physical_teach',
                                                  error='Physical teaching button took control')
            interrupt = getattr(self.backend, 'physical_teach_interrupted', None)
            if interrupt:
                interrupt(generation)
            self._velocity_guard_event = None
        if physical.get('pending'):
            self._mode = 'physical_teach' if physical.get('active') else 'physical_teach_released'
            self._error = None
            if len(data.get('positions', [])) == len(self.model.names):
                self._q = np.asarray(data['positions'], dtype=float)
        return physical

    def _resume_physical_teach(self):
        physical = self._physical_teach()
        if not physical.get('pending'):
            return
        if physical.get('active'):
            raise RuntimeError('物理按钮正在接管，请再次按按钮结束拖动后再控制')
        self.control_lease.require()
        self._q = np.asarray(self.backend.resume_physical_teach(), dtype=float)
        self._mode, self._error = 'idle', None
        self._epoch += 1

    def _firmware_phase(self):
        session = getattr(self.backend, 'firmware_session', None)
        return session()['phase'] if callable(session) else 'mit'

    def _require_mit(self):
        if self._holding_probe is not None:self._holding_probe.require_clear()
        if self._damping_recovery_unavailable:
            raise RuntimeError('Restart with the tracking profile to recover the pending damping experiment')
        session = getattr(self.backend, 'firmware_session', None)
        pending = callable(session) and session().get('request_unresolved', False)
        if self._firmware_phase() != 'mit' or pending:
            raise RuntimeError('Return explicitly to MIT before ordinary motion or configuration')

    def _require_idle(self, action, *, allow_firmware=False, allow_damping=False):
        physical = self._physical_teach()
        if physical.get('active'):
            raise RuntimeError('Physical teaching button owns control')
        if self._holding_probe is not None:self._holding_probe.require_clear()
        if self._holding_damping is not None and not allow_damping:
            self._holding_damping.require_clear()
        if not allow_firmware and not physical.get('pending'):
            self._require_mit()
        if self._freedrive:
            raise RuntimeError('Exit freedrive before '+action)
        if self._operation is not None:
            raise RuntimeError('An exclusive operation is active; stop it before '+action)
        if self._plan is not None or self._stream_time is not None:
            raise RuntimeError('Stop motion before '+action)

    def settings(self):
        from .settings import RuntimeSettings
        with self._lock:
            if self._settings is None:
                self._settings = RuntimeSettings(self)
            return self._settings.snapshot()

    def configure_settings(self, changes, revision=None):
        with self._lock:
            self.control_lease.require()
            if self._holding_damping is not None:self._holding_damping.require_clear()
            self._require_mit()
            self.settings()
            return self._settings.apply(changes, revision)

    def configure_settings_and_frames(self, changes, frames, revision=None):
        with self._lock:
            self.control_lease.require()
            if self._holding_damping is not None:self._holding_damping.require_clear()
            self._require_mit()
            self.settings()
            return self._settings.apply(changes, revision, frames=frames)

    def save_settings(self, name):
        with self._lock:
            self.control_lease.require()
            if self._holding_probe is not None:self._holding_probe.require_clear()
            if self._holding_damping is not None:self._holding_damping.require_clear()
            self.settings()
            return self._settings.save(name)

    def load_settings(self, name):
        with self._lock:
            self.settings()
            return self._settings.load(name)

    def restore_settings(self, name, revision=None, content_hash=None):
        with self._lock:
            self.control_lease.require()
            if self._holding_damping is not None:self._holding_damping.require_clear()
            self._require_mit()
            self.settings()
            return self._settings.restore(name, revision, content_hash)

    def _tracking(self, active, *, damping_active=None, settling_active=False):
        # Position arrival freezes ordinary integration. Explicit settling
        # release may only reduce existing bias until the speed dwell ends.
        update = getattr(self.backend, 'set_tracking_active', None)
        if update is not None:
            update(active)
        damping = getattr(self.backend, 'set_settling_damping_active', None)
        if callable(damping):
            damping(active if damping_active is None else damping_active)
        settling = getattr(self.backend, 'set_settling_integral_active', None)
        if callable(settling):
            settling(settling_active)

    def _velocity_guard_status(self):
        read = getattr(self.backend, 'velocity_guard_status', None)
        return read() if callable(read) else dict(available=False, armed=False, event=None)

    def _require_velocity_guard_disabled(self):
        if self._velocity_guard_status()['armed']:
            raise RuntimeError('Clear the velocity guard before entering a different control mode or calibration')

    def _require_no_hold_reference(self):
        status = getattr(self.backend, 'hold_reference_status', None)
        if callable(status) and status()['active']:
            raise RuntimeError('Clear the local hold reference before changing control mode or compensation')

    def _validate_reference_target(self, positions):
        validate = getattr(self.backend, 'validate_reference_target', None)
        if callable(validate):
            validate(positions)

    def hold_reference(self, action, native_identity, expected_actuator_target, excursion_limit_rad=.15,
                       *, recenter_integral=None):
        with self._lock:
            self._require_idle('capturing a hold reference')
            self._ready()
            self._require_velocity_guard_disabled()
            lease = self.control_lease.snapshot()
            if not lease['active'] or lease['remaining_s'] < 1.5:
                raise RuntimeError('Hold reference requires an exclusive lease with 1.5 seconds remaining')
            if self._error is not None:
                raise RuntimeError('Resolve the controller error before changing the hold reference')
            capture = getattr(self.backend, 'rebase_hold_reference', None)
            if not callable(capture):
                raise RuntimeError('This backend has no local hold reference')
            if recenter_integral is not None and not getattr(self.backend, 'supports_hold_reference_integral_recenter', False):
                raise RuntimeError('This backend has no integral recenter capability')
            options = {} if recenter_integral is None else dict(recenter_integral=recenter_integral)
            result = capture(action, native_identity, expected_actuator_target, excursion_limit_rad, **options)
            self._q = np.asarray(result['nominal_target'], dtype=float)
            self._epoch += 1
            # Existing motion history and physical feedback are unchanged.
            return result

    def _configure_velocity_guard(self, limit):
        # Called under the controller lock by the runtime settings transaction.
        self.control_lease.require()
        self._require_idle('configuring the velocity guard')
        self.backend.configure_velocity_guard(limit)
        self._velocity_guard_event = None
        if self._error and self._error.startswith('Motor velocity guard: '):
            self._error = None
            self._mode = 'idle' if self.backend.read().get('enabled') else 'disabled'

    def _check_velocity_guard(self):
        guard = self._velocity_guard_status()
        event = guard['event'] if guard['armed'] else None
        if event is None:
            return
        reason = 'Motor velocity guard: '+event['reason']
        if event != self._velocity_guard_event:
            if self._holding_probe is not None:self._holding_probe.stop(reason)
            if self._holding_damping is not None and self._holding_damping.locked:
                self._holding_damping.stop(reason)
            # Do not advance a bounded reference. A direct target must instead
            # capture measured position to end pursuit of its distant goal.
            if self._plan is not None:
                self._record('aborted', reason)
                self._motion['velocity_guard'] = copy.deepcopy(event)
                self._history[self._motion['id']] = copy.deepcopy(self._motion)
                self._plan = None
            self._cancel()
            self._tracking(False)
            if self._direct_target_active:
                self._capture_direct_hold()
            self._velocity_guard_event = copy.deepcopy(event)
        self._mode, self._error = 'fault', reason

    def _tracking_requested(self, now):
        if self._direct_target_active:
            return False  # A position step has no planned velocity/feedforward path.
        return ((self._plan is not None and
                 (now-self._start < self._plan.duration or not self._goal_position_reached)) or
                (self._stream_time is not None and now-self._stream_time <= self.stream_timeout) or
                (self._operation is not None and self._operation.phase in ('approach','sweep','return')))

    def _settling_integral_requested(self, now):
        # Includes the velocity dwell even when one speed sample is already low.
        # Stop, expiry, failure and successful completion clear the plan first.
        return not self._direct_target_active and self._plan is not None and now-self._start >= self._plan.duration

    def _settling_damping_requested(self, now):
        # Freeze position correction on arrival, but keep the optional damping
        # until the unchanged velocity criterion (including its window) passes.
        return not self._direct_target_active and (self._tracking_requested(now) or
                (self._plan is not None and not self._goal_velocity_reached))

    def _settling_damping_returned(self):
        ready = getattr(self.backend, 'settling_damping_returned', None)
        return bool(ready()) if callable(ready) else True

    def start(self):
        if self._thread is None:
            self._thread = threading.Thread(target=self._run, name="robot-control",
                                            daemon=not hasattr(self.backend, "hold"))
            self._thread.start()
        return self

    def _record(self, status, error=None):
        if self._motion:
            self._motion.update(status=status, error=error,
                                finished_timestamp=time.time(),
                                finished_monotonic_time=time.monotonic())
            self._history[self._motion["id"]] = copy.deepcopy(self._motion)
            if len(self._history) > 100:
                self._history.pop(next(iter(self._history)))

    def _cancel(self):
        if self._plan is not None:
            self._record("cancelled")
        self._plan = None
        self._tcp_goal = None
        self._settled_since = self._settled_last = None
        self._goal_position_reached = False
        self._goal_velocity_reached = False
        self._goal_velocity_samples.clear()
        self._stream_time = None
        self._stream_goal = self._twist = None
        self._epoch += 1

    def acquire_control(self, owner, ttl_s=3.0):
        with self._lock:
            if self.control_lease.take_expiration():
                self.stop()
            self._require_idle('acquiring exclusive control', allow_firmware=True, allow_damping=True)
            lease = self.control_lease.acquire(owner, ttl_s)
            self._epoch += 1
            return lease

    def renew_control(self, ttl_s=3.0):
        with self._lock:
            return self.control_lease.renew(ttl_s)

    def release_control(self):
        with self._lock:
            self.control_lease.require()
            self.stop()
            result = self.control_lease.release()
            self._epoch += 1
            return result

    def _ready(self):
        self._physical_teach()
        self.control_lease.require()
        self._resume_physical_teach()
        if self._holding_damping is not None:self._holding_damping.require_clear()
        self._require_mit()
        guard = self._velocity_guard_status()
        if guard['armed'] and guard['event'] is not None:
            raise RuntimeError('Motor velocity guard: '+guard['event']['reason'])
        if guard['armed'] and not guard['ready']:
            raise RuntimeError('Wait for a new frame from every motor after arming the velocity guard')
        if self._freedrive:
            raise RuntimeError('Exit freedrive before sending motion')
        if self._operation is not None:
            raise RuntimeError('Exclusive calibration is active; stop it before sending motion')
        state = self.backend.read()
        if not state.get("connected") or state.get("feedback_age", 0.) > self.feedback_timeout:
            raise RuntimeError("robot feedback is stale or disconnected")
        if not state.get("enabled"):
            raise RuntimeError("robot is disabled; enable it before motion")
        if not state.get("command_ready", True):
            raise RuntimeError("firmware has not confirmed external joint control; inspect extra.firmware")
        if state.get("errors"):
            raise RuntimeError("robot reports: " + str(state["errors"]))
        if self._direct_target_active and self._plan is None and self._stream_time is None:
            self._capture_direct_hold(state)
        return state

    def state(self):
        with self._lock:
            return self._state_from_feedback(self.backend.read())

    def _state_from_feedback(self, data):
        """Caller holds the controller lock; all feedback fields share one sample."""
        result = dict(data)
        q = data.get("positions")
        result.update(joint_names=list(self.model.names),
                      timestamp=time.time(), monotonic_time=time.monotonic(),
                      mode=self._mode, backend=getattr(self.backend, "name", "unknown"),
                      tcp_pose=self.model.pose(q) if q is not None and np.all(np.isfinite(q)) else None,
                      motion=copy.deepcopy(self._motion),
                      target_positions=None if self._q is None else self._q.tolist(),
                      target_tcp_pose=(self.model.pose(self._q)
                                       if self._q is not None and np.all(np.isfinite(self._q)) else None),
                      control_rate_hz=((len(self._cycle_times)-1)/max(.001, self._cycle_times[-1]-self._cycle_times[0])
                                       if len(self._cycle_times) > 1 else 0.))
        result["errors"] = list(data.get("errors", [])) + ([self._error] if self._error else [])
        result['control_lease'] = self.control_lease.snapshot()
        result['command_generation'] = self._epoch
        result['frames'] = self.frames()
        result['motor_velocity_guard'] = self._velocity_guard_status()
        result['tcp_pose_reference'] = (pose_from_matrix(np.linalg.inv(self._reference_frame) @ self.model.forward(q))
                                        if result['tcp_pose'] is not None else None)
        result['freedrive'] = dict(active=self._freedrive, available=callable(getattr(self.backend, 'command_freedrive', None)),
                                   confirmed=bool(self._freedrive and data.get('freedrive_confirmed', False)))
        result['operation'] = self._calibration.snapshot() if self._calibration else None
        result['holding_damping'] = self._holding_damping.snapshot() if self._holding_damping else None
        result['holding_probe'] = self._holding_probe.snapshot() if self._holding_probe else None
        if self._damping_recovery_unavailable:
            result['holding_damping'] = dict(available=False,active=False,requires_restore=True,
                                            status='tracking_profile_required')
        return result

    def holding_probe(self, joint, direction, baseline_s=10., pulse_s=10., recovery_s=10., *, native_identity):
        with self._lock:
            self._require_no_hold_reference()
            self._require_idle('starting a transient hold probe')
            self._ready()
            if self._holding_probe is None:
                raise RuntimeError('This backend has no transient hold probe')
            if self.control_lease.snapshot()['remaining_s'] < 1.5:
                raise RuntimeError('Probe requires 1.5 seconds of exclusive lease remaining')
            self._tracking(False)
            result=self._holding_probe.start(joint,direction,baseline_s,pulse_s,recovery_s,native_identity)
            self._velocity_guard_event=None
            self._mode,self._error='hold_probe',None
            return result

    def holding_damping(self, target_kd=None, duration_s=4., *, restore=False, disabled_reset=False, native_identity=None, target_kp=None, stiffness_reduction=False):
        with self._lock:
            self._require_no_hold_reference()
            self.control_lease.require()
            if not (restore and self._holding_damping is not None and self._holding_damping.monitored_recovery):
                self._require_velocity_guard_disabled()
            lease = self.control_lease.snapshot()
            if not lease['active'] or lease['remaining_s'] < 1.5:
                raise RuntimeError('Damping trial requires an exclusive lease with 1.5 seconds remaining')
            self._require_idle('starting holding damping transition', allow_damping=True)
            if self._holding_damping is None:
                raise RuntimeError('This backend has no holding damping experiment')
            self._tracking(False)
            if restore:
                if stiffness_reduction:raise ValueError('Restore uses the saved stiffness sequence')
                if native_identity is not None:raise ValueError('Restore uses the saved native identity')
                if target_kp is not None:raise ValueError('Restore uses the saved original stiffness')
                result = self._holding_damping.restore(duration_s,disabled_reset)
            else:
                if disabled_reset:raise ValueError('disabled_reset is only valid for explicit restore')
                result = self._holding_damping.start(target_kd,duration_s,native_identity,
                                                     target_kp=target_kp,stiffness_reduction=stiffness_reduction)
            self._error = None
            self._mode = ('gain_hold' if self._holding_damping.locked else
                          ('idle' if self.backend.read()['enabled'] else 'disabled'))
            return result

    def derate_holding_damping(self, target_kd, native_identity, effort_limits, duration_s=30., resume_id=None, velocity_limits=None, extend=False):
        """Explicit frozen-hold recovery; an existing reference is pinned unchanged."""
        with self._lock:
            if type(extend) is not bool or extend and resume_id is None:
                raise ValueError('Explicit downward extension requires a saved transaction id')
            self.control_lease.require()
            if self.control_lease.snapshot()['remaining_s'] < 1.5:
                raise RuntimeError('Derating requires an exclusive lease with 1.5 seconds remaining')
            self._require_idle('starting damping derating',allow_damping=True)
            if self._holding_damping is None:
                raise RuntimeError('This backend has no damping derating recovery')
            if resume_id is None:self._require_velocity_guard_disabled()
            self._tracking(False)
            operation=(self._holding_damping.extend_derating if extend else self._holding_damping.start_derating)
            result=operation(target_kd,duration_s,native_identity,effort_limits,resume_id,velocity_limits)
            self._mode,self._error='gain_hold',None
            return result

    def holding_stiffness(self, target_kp, duration_s=4., native_identity=None):
        with self._lock:
            if self._holding_damping is None:
                raise RuntimeError('This backend has no holding stiffness experiment')
            return self.holding_damping(list(self.backend.raw.kd),duration_s,
                                        native_identity=native_identity,target_kp=target_kp)

    def paired_holding_stiffness(self, target_kp, native_identity, effort_limits, reference_frames=None,
                                 duration_s=4., resume_id=None, restore=False):
        """Explicit small stiffness/reference pairs; no goal or measurement rebasing."""
        prepared=None
        if resume_id is None and restore is False:
            with self._lock:
                self.control_lease.require()
                if self.control_lease.snapshot()['remaining_s'] < 1.5:
                    raise RuntimeError('Paired stiffness requires an exclusive lease with 1.5 seconds remaining')
                self._require_idle('preparing paired holding stiffness',allow_damping=True)
                self._ready()
                if self._holding_damping is None:
                    raise RuntimeError('This backend has no paired holding stiffness')
                self._require_velocity_guard_disabled()
                request=self._holding_damping.stiffness_planning_request(
                    target_kp,native_identity,effort_limits,reference_frames,duration_s)
                epoch=self._epoch
            # State publication, normal fixed-hold ticks and stop remain live.
            # The worker is pure; cancellation invalidates its eventual result.
            prepared=self._holding_damping.compute_stiffness_plan(request)
        with self._lock:
            if prepared is not None and (epoch!=self._epoch or self._closed.is_set()):
                raise RuntimeError('Control changed during stiffness planning; discard the old plan')
            self.control_lease.require()
            if self.control_lease.snapshot()['remaining_s'] < 1.5:
                if prepared is not None:
                    raise RuntimeError('Renew the lease after paired planning before committing the intent')
                raise RuntimeError('Paired stiffness requires an exclusive lease with 1.5 seconds remaining')
            self._require_idle('starting paired holding stiffness',allow_damping=True)
            if resume_id is None:self._ready()
            if self._holding_damping is None:
                raise RuntimeError('This backend has no paired holding stiffness')
            if resume_id is None:self._require_velocity_guard_disabled()
            self._tracking(False)
            result=self._holding_damping.start_paired(target_kp,native_identity,effort_limits,reference_frames,
                                                       duration_s,resume_id,restore,prepared=prepared)
            self._mode,self._error='gain_hold',None
            return result

    def paired_holding_damping(self, target_kd, native_identity, effort_limits, reference_frames=None,
                                 duration_s=4., resume_id=None, restore=False):
        """Explicit small damping/reference pairs; no goal or measurement rebasing."""
        with self._lock:
            self.control_lease.require()
            if self.control_lease.snapshot()['remaining_s'] < 1.5:
                raise RuntimeError('Paired damping requires an exclusive lease with 1.5 seconds remaining')
            self._require_idle('starting paired holding damping',allow_damping=True)
            if resume_id is None:self._ready()
            if self._holding_damping is None:
                raise RuntimeError('This backend has no paired holding damping')
            if resume_id is None:self._require_velocity_guard_disabled()
            self._tracking(False)
            result=self._holding_damping.start_paired_damping(target_kd,native_identity,effort_limits,reference_frames,
                                                       duration_s,resume_id,restore)
            self._mode,self._error='gain_hold',None
            return result

    def holding_effort_reduction(self, joint, target_equivalent_nm, native_identity, effort_limits,
                                 reference_frames=None, duration_s=4., resume_id=None, restore=False):
        """Explicit fixed-gain retained-effort recovery; never a contact-force command."""
        with self._lock:
            self.control_lease.require()
            if self.control_lease.snapshot()['remaining_s'] < 1.5:
                raise RuntimeError('Effort recovery requires an exclusive lease with 1.5 seconds remaining')
            self._require_idle('starting holding effort recovery',allow_damping=True)
            if resume_id is None:self._ready()
            if self._holding_damping is None:
                raise RuntimeError('This backend has no holding effort recovery')
            if resume_id is None:self._require_velocity_guard_disabled()
            self._tracking(False)
            result=self._holding_damping.start_effort(joint,target_equivalent_nm,native_identity,effort_limits,
                                                       reference_frames,duration_s,resume_id,restore)
            self._mode,self._error='gain_hold',None
            return result

    def holding_stiffness_reduction(self, target_kp, duration_s=4., native_identity=None):
        with self._lock:
            if self._holding_damping is None:
                raise RuntimeError('This backend has no holding stiffness experiment')
            return self.holding_damping(list(self.backend.raw.kd),duration_s,
                                        native_identity=native_identity,target_kp=target_kp,
                                        stiffness_reduction=True)

    def holding_gains_accept(self, experiment_id, target_kp, target_kd, native_identity, observation_s=5.):
        with self._lock:
            self.control_lease.require()
            if self.control_lease.snapshot()['remaining_s'] < 1.5:
                raise RuntimeError('Gain acceptance requires an exclusive lease with 1.5 seconds remaining')
            self._require_idle('accepting completed holding gains',allow_damping=True)
            if self._holding_damping is None:
                raise RuntimeError('This backend has no holding gain acceptance')
            self._tracking(False)
            result = self._holding_damping.accept(experiment_id,target_kp,target_kd,
                                                  native_identity,observation_s)
            self._mode,self._error = 'gain_hold',None
            return result

    def holding_derating_adopt(self, experiment_id, target_kp, target_kd, native_identity, observation_s=300.):
        with self._lock:
            self.control_lease.require()
            if self.control_lease.snapshot()['remaining_s'] < 1.5:
                raise RuntimeError('Bounded adoption requires an exclusive lease with 1.5 seconds remaining')
            self._require_idle('adopting a bounded derating hold',allow_damping=True)
            if self._holding_damping is None:
                raise RuntimeError('This backend has no bounded derating adoption')
            self._tracking(False)
            result=self._holding_damping.adopt_bounded(experiment_id,target_kp,target_kd,native_identity,observation_s)
            self._mode,self._error='gain_hold',None
            return result

    def start_calibration(self, **config):
        from .calibration import CalibrationJob
        with self._lock:
            self._require_no_hold_reference()
            self.control_lease.require()
            self._require_velocity_guard_disabled()
            self._require_idle('starting calibration')
            if config.get('kind')!='gripper_zero':
                self._ready()
            else:
                data=self.backend.read()
                if not data.get('connected'):
                    raise RuntimeError('Fresh feedback required for calibration')
            job=CalibrationJob(self,**config)
            self._cancel()
            self._operation=self._calibration=job
            self._mode='calibration'
            if job.kind=='gripper_zero':job.start_zero()
            return job.snapshot()

    def calibration(self):
        with self._lock:
            return self._calibration.snapshot() if self._calibration else None

    def apply_calibration(self, job_id):
        with self._lock:
            self._require_no_hold_reference()
            self.control_lease.require()
            if self._holding_damping is not None:self._holding_damping.require_clear()
            if self._calibration is None or self._calibration.id!=job_id:raise KeyError(job_id)
            return self._calibration.apply()

    def calibration_file(self, job_id, name):
        with self._lock:
            if self._calibration is None or self._calibration.id!=job_id:raise KeyError(job_id)
            if name not in ('samples.csv','report.json','candidate.yaml','previous.yaml','curves.json'):raise KeyError(name)
            path=self._calibration.directory/name
            if not path.is_file():raise KeyError(name)
            return path

    def frames(self):
        with self._lock:
            result = dict(tool=pose_from_matrix(self.model.tool_transform),
                          reference=pose_from_matrix(self._reference_frame), revision=self._frame_revision,
                          tcp=self.model.tcp_configuration.snapshot())
            if getattr(self.model, "calibration", None):
                result["model_sha256"] = self.model.calibration["model_sha256"]
            return result

    def preview_cartesian_path(self, poses, speed=0.005, angular_speed=0.05):
        from robot_application_toolkit.cartesian_preview import preview
        return preview(self, poses, speed=speed, angular_speed=angular_speed)

    def validate_frames(self, tool=None, reference=None, tcp=None, revision=None):
        # Neither coordinate editing nor reading a new TCP commands the joints.
        tool_matrix = matrix_from_pose(tool) if tool is not None else None
        reference_matrix = matrix_from_pose(reference) if reference is not None else None
        if tool_matrix is not None and np.linalg.norm(tool_matrix[:3, 3]) > 1:
            raise ValueError('Tool offset must be within 1 m of its mounting frame')
        from robot_application_toolkit.tcp_configuration import require_stationary

        with self._lock:
            self.control_lease.require()
            if revision is not None and (type(revision) is not int or revision != self._frame_revision):
                raise RuntimeError('Coordinate revision changed; read frames before editing')
            if tcp is not None:
                if revision is None:
                    raise ValueError('Named TCP changes require the current coordinate revision')
            if tcp is not None or tool is not None or reference is not None:
                require_stationary(self.backend.read())
            candidate = self.model.tcp_configuration.changed(tool=tool, tcp=tcp)
            self._require_idle('changing tool or reference frames')
            return candidate, reference_matrix

    def _commit_frames(self, candidate, reference_matrix):
        from robot_application_toolkit.tcp_configuration import apply_model
        apply_model(self.model, candidate)
        if reference_matrix is not None:
            self._reference_frame = reference_matrix
        self._epoch += 1
        self._frame_revision += 1
        return self.frames()

    def configure_frames(self, tool=None, reference=None, tcp=None, revision=None):
        with self._lock:
            candidate, reference_matrix = self.validate_frames(tool, reference, tcp, revision)
            return self._commit_frames(candidate, reference_matrix)

    def _base_pose(self, pose, frame):
        if frame not in ('base', 'reference'):
            raise ValueError('Pose frame must be base or reference')
        matrix = matrix_from_pose(pose)
        return pose_from_matrix(self._reference_frame @ matrix if frame == 'reference' else matrix)

    def gripper(self, width, effort=1.):
        if not all(math.isfinite(v) and v >= 0 for v in (width, effort)):
            raise ValueError('Gripper width and effort must be finite and nonnegative')
        with self._lock:
            data = self._ready()
            gripper = data.get('gripper', {})
            if width > gripper.get('max_width', math.inf) or effort > gripper.get('max_effort', math.inf):
                raise ValueError('Gripper command exceeds advertised device limits')
            command = getattr(self.backend, 'command_gripper', None)
            if command is None:
                raise RuntimeError('This backend has no gripper')
            command(width, effort)
            return dict(accepted=True, width=width, effort=effort)

    def info(self):
        data = self.model.metadata()
        data.update(api_version="1.0", backend=getattr(self.backend, "name", "unknown"),
                    joint_names=list(self.model.names),
                    # Preserve finite v1 model metadata for generic clients;
                    # the separate optional field declares software enforcement.
                    joint_limits=[dict(lower=float(l), upper=float(u), velocity=float(v))
                                  for l,u,v in zip(self.model.lower, self.model.upper, self.model.velocity)],
                    joint_velocity_limits=self.planner.velocity_limits,
                    default_joint_duration=0.,
                    model_url=data.get("model_url", "/robot/model.urdf"), base_frame="base_link", tcp_frame="tcp",
                    control_rate_hz=self.rate_hz, stream_timeout=self.stream_timeout,
                    feedback_timeout=self.feedback_timeout, goal_tolerance=self.goal_tolerance,
                    joint_goal_tolerances=self.joint_goal_tolerances.tolist(),
                    goal_velocity_tolerance=self.goal_velocity_tolerance,
                    goal_velocity_window=self.goal_velocity_window,
                    goal_settle_time=self.goal_settle_time, goal_timeout=self.goal_timeout,
                    tcp_position_tolerance=self.tcp_position_tolerance,
                    units={"position":"m", "joint":"rad", "orientation":"quaternion_xyzw",
                           "time":"s", "effort":"Nm"},
                    capabilities=["cartesian_path_preview", "servo_joints", "servo_pose", "servo_twist", "trajectory", "movej", "movel", "movec",
                                  "commanded_tcp_state", "direct_joint_target", "optional_joint_velocity_limits"])
        if callable(getattr(self.backend, 'command_freedrive', None)):
            data['capabilities'].append('freedrive')
        available = getattr(self.backend, 'firmware_available', None)
        if callable(available) and available():
            data['capabilities'].append('experimental_firmware_joints')
        if self._holding_damping is not None and getattr(self.backend,'velocity_guard_available',False):
            data['capabilities'].append('experimental_holding_stiffness')
            data['capabilities'].append('experimental_holding_stiffness_reduction')
            data['capabilities'].append('experimental_holding_gains_accept')
            data['capabilities'].append('experimental_damping_derating')
            data['capabilities'].append('experimental_damping_derating_extension')
            data['capabilities'].append('experimental_bounded_derating_adoption')
            data['capabilities'].append('experimental_paired_holding_stiffness')
            data['capabilities'].append('experimental_paired_holding_damping')
            data['capabilities'].append('experimental_holding_effort_reduction')
        if self._holding_probe is not None and getattr(self.backend,'velocity_guard_available',False):
            data['capabilities'].append('experimental_holding_probe')
        if callable(getattr(self.backend, 'rebase_hold_reference', None)):
            data['capabilities'].append('experimental_hold_reference')
            if getattr(self.backend, 'supports_hold_reference_integral_recenter', False):
                data['capabilities'].append('experimental_hold_reference_integral_recenter')
        data['frames'] = self.frames()
        data['capabilities'] += ['tool_configuration', 'reference_frame', 'control_lease']
        gripper = self.backend.read().get('gripper', {})
        data['gripper'] = {k: gripper.get(k) for k in ('available', 'max_width', 'max_effort', 'effort_unit')}
        if gripper.get('available'):
            data['capabilities'].append('gripper')
        return data

    def _settling_speed(self, velocity, now):
        """Optional time-weighted per-axis RMS; raw backend feedback is untouched."""
        values = np.asarray(velocity, dtype=float)
        history = self._goal_velocity_samples
        if values.shape != (len(self.model.names),) or not np.all(np.isfinite(values)):
            history.clear()
            return math.inf
        if not self.goal_velocity_window:
            return float(np.max(np.abs(values)))
        if history and (now <= history[-1][0] or now-history[-1][0] > self.feedback_timeout):
            history.clear()
        history.append((now, values.copy()))
        begin = now-self.goal_velocity_window
        while len(history) > 2 and history[1][0] <= begin:
            history.popleft()
        if history[0][0] > begin+1e-9:
            return math.inf  # Never treat an incomplete window as zero speed.
        stamps = np.asarray([row[0] for row in history])
        weights = np.diff(np.maximum(stamps, begin))
        squared = np.asarray([row[1] for row in history])[:-1]**2
        return float(np.max(np.sqrt(np.sum(weights[:, None]*squared, axis=0)/self.goal_velocity_window)))

    def freedrive(self, enabled):
        """Gravity-supported manual guidance; stop/exit captures the current pose."""
        if type(enabled) is not bool:
            raise ValueError('freedrive enabled must be boolean')
        with self._lock:
            self._physical_teach()
            self.control_lease.require()
            if not enabled:
                return self.stop() if self._freedrive else self.state()
            if self._freedrive:
                return self.state()
            self._require_no_hold_reference()
            self._require_velocity_guard_disabled()
            self._require_idle('entering freedrive')
            self._ready()
            command = getattr(self.backend, 'command_freedrive', None)
            if command is None:
                raise RuntimeError('This backend does not support freedrive')
            self._tracking(False)
            self._q = np.asarray(command(), dtype=float)
            self._cancel()
            self._freedrive = True
            self._mode, self._error = 'freedrive', None
        return self.state()

    def enable(self):
        with self._lock:
            self._physical_teach()
            self.control_lease.require()
            self._resume_physical_teach()
            if self._holding_damping is not None:self._holding_damping.require_clear()
            self._require_mit()
            if self._operation is not None:
                raise RuntimeError('An exclusive calibration operation is active')
            data = self.backend.read()
            if not data.get("connected") or data.get("feedback_age", 0) > self.feedback_timeout:
                raise RuntimeError("fresh feedback required to enable")
            if data.get("enabled") and data.get("command_ready", True):
                return self.state()
            self._cancel()
            self._q = np.array(data["positions"], dtype=float)
            self.backend.enable(True)
            self._tracking(False)
            self._error = None
            self._mode = "idle"
        return self.state()

    def disable(self):
        with self._lock:
            self.control_lease.require()
            if self._holding_probe is not None:self._holding_probe.stop('disabled')
            if self._holding_damping is not None:self._holding_damping.stop('disabled')
            if self._operation is not None:
                if self._operation.kind=='gripper_zero':
                    raise RuntimeError('Gripper zero write is in progress; motors are already disabled')
                self._operation.cancel()
            self._cancel()
            self.backend.enable(False)
            self._direct_target_active = False
            if self._freedrive:
                self._q = np.asarray(self.backend.exit_freedrive(), dtype=float)
                self._freedrive = False
            self._tracking(False)
            self._mode = "disabled"
        return self.state()

    def _capture_direct_hold(self, data=None):
        """Cancel pursuit of a step target using measured position, never the old goal."""
        data = self.backend.read() if data is None else data
        if (not data.get('connected') or data.get('feedback_age', 0.) > self.feedback_timeout
                or data.get('errors') or (data.get('enabled') and not data.get('command_ready', True))):
            raise RuntimeError('Fresh ready feedback required to stop a direct target; hold is unconfirmed')
        self._tracking(False)
        if data.get('enabled'):
            capture = getattr(self.backend, 'capture_hold_position', None)
            if callable(capture):
                q = capture()
            else:
                q = self.planner.joints(data['positions'])
                self.backend.command(q.tolist(), [0.]*len(q))
        else:
            q = data['positions']
        self._q = np.asarray(q, dtype=float)
        self._direct_target_active = False

    def stop(self):
        with self._lock:
            if self._physical_teach().get('pending'):
                return self.state()
            self.control_lease.external_stop()
            if self._holding_probe is not None:self._holding_probe.stop()
            if self._holding_damping is not None:self._holding_damping.stop()
            if self._firmware_phase() != 'mit':
                self._cancel()
                self._tracking(False)
                try:
                    self._q = np.asarray(self.backend.switch_firmware_mode('hold'), dtype=float)
                    self._mode, self._error = 'idle', None
                except Exception as exc:
                    self._mode, self._error = 'fault', str(exc)
                    raise
                return self.state()
            if self._freedrive:
                self._q = np.asarray(self.backend.exit_freedrive(), dtype=float)
                self._freedrive = False
            if self._operation is not None:
                if self._operation.kind=='gripper_zero':
                    raise RuntimeError('Device zero write is atomic and cannot be cancelled after submission; motors remain disabled')
                self._operation.cancel()
            self._cancel()
            self._tracking(False)
            data = self.backend.read()
            if self._direct_target_active:
                self._capture_direct_hold(data)
            if self._holding_probe is not None and self._holding_probe.locked:
                self._mode='hold_probe_withdrawing'
                return self.state()
            if data.get("positions") is not None:
                self._q = self._command_start(data)
            self._mode = "idle" if data.get("enabled") else "disabled"
        return self.state()

    def firmware_mode(self, mode):
        if mode not in ('joint_stream', 'hold', 'mit'):
            raise ValueError('Experimental mode must be joint_stream, hold or mit')
        with self._lock:
            self._require_no_hold_reference()
            self.control_lease.require()
            self._require_velocity_guard_disabled()
            lease = self.control_lease.snapshot()
            if not lease['active'] or (mode != 'hold' and lease['remaining_s'] < 1.5):
                raise RuntimeError('Firmware handoff requires an exclusive lease with at least 1.5 seconds remaining')
            self._require_idle('switching firmware mode', allow_firmware=True)
            switch = getattr(self.backend, 'switch_firmware_mode', None)
            if not callable(switch):
                raise RuntimeError('This backend has no experimental firmware joint mode')
            self._cancel()
            self._tracking(False)
            try:
                self._q = np.asarray(switch(mode), dtype=float)
                # A scheduling delay must not let an expired owner retain an
                # active experiment after the synchronous service completes.
                try:
                    self.control_lease.require()
                except RuntimeError:
                    self.stop()
                    raise
                self._mode, self._error = 'idle', None
            except Exception as exc:
                self._mode, self._error = 'fault', str(exc)
                raise
            return self.state()

    def firmware_joints(self, positions, speed_percent=1):
        with self._lock:
            self.control_lease.require()
            if not self.control_lease.snapshot()['active']:
                raise RuntimeError('An exclusive control lease is required for firmware experiments')
            if self._firmware_phase() != 'joint_stream':
                raise RuntimeError('Enter the firmware joint experiment before sending targets')
            self._q = np.asarray(self.backend.firmware_target(positions, speed_percent), dtype=float)
            self._epoch += 1
            return dict(accepted=True, target=self._q.tolist(),
                        acknowledgement='published; inspect native target and measured feedback')

    def _command_start(self, data):
        # A following error must not become a position step at a command boundary.
        if (self._q is not None and self._q.shape == (len(self.model.names),)
                and np.all(np.isfinite(self._q))):
            return self._q.copy()
        return np.array(data["positions"], dtype=float)

    def _prepare(self):
        with self._lock:
            data = self._ready()
            if self._plan is not None or self._stream_time is not None:
                raise RuntimeError("robot is executing; stop before submitting a new planned motion")
            return self._command_start(data), self._epoch

    def _submit(self, plan, kind, epoch):
        with self._lock:
            self._ready()
            if epoch != self._epoch:
                raise RuntimeError("robot command changed while planning; submit again")
            for t in plan.extrema_times():
                self._validate_reference_target(plan.sample(t)[0])
            if plan.duration == 0:
                self._require_no_hold_reference()
            self._cancel()
            self._plan, self._start = plan, time.monotonic()
            self._direct_target_active = plan.duration == 0
            self._tcp_goal = (self.model.forward(plan.positions[-1])[:3, 3]
                              if kind in ('movel', 'movec') and self.tcp_position_tolerance is not None else None)
            self._motion = dict(id=uuid.uuid4().hex, kind=kind, status="running", progress=0.,
                                duration=plan.duration, direct_target=plan.duration == 0, error=None)
            self._mode, self._error = kind, None
            return copy.deepcopy(self._motion)

    def movej(self, positions, duration=0.):
        start, epoch = self._prepare()
        return self._submit(self.planner.movej(start, positions, duration), "movej", epoch)

    def trajectory(self, points, joint_names=None):
        start, epoch = self._prepare()
        return self._submit(self.planner.trajectory(start, points, joint_names), "trajectory", epoch)

    def movel(self, pose, duration=None, speed=.03, angular_speed=.3, frame='base'):
        with self._lock:
            start, epoch = self._prepare()
            pose = self._base_pose(pose, frame)
        return self._submit(self.planner.cartesian(start, pose, duration=duration, speed=speed,
                                                  angular_speed=angular_speed), "movel", epoch)

    def movec(self, via, pose, duration=None, speed=.03, angular_speed=.3, frame='base'):
        with self._lock:
            start, epoch = self._prepare()
            via, pose = self._base_pose(via, frame), self._base_pose(pose, frame)
        return self._submit(self.planner.cartesian(start, pose, via, duration, speed, angular_speed), "movec", epoch)

    def motion(self, motion_id, *, cursor=None):
        provider = getattr(self, "sequence_provider", None)
        if provider is not None and (evidence := provider.evidence.get(motion_id, cursor=cursor)) is not None:
            return evidence
        if cursor is not None:
            raise ValueError("No sequence evidence for this UUID")
        with self._lock:
            if self._motion and self._motion["id"] == motion_id:
                return copy.deepcopy(self._motion)
            if motion_id not in self._history:
                raise KeyError(motion_id)
            return copy.deepcopy(self._history[motion_id])

    def servo_joints(self, positions):
        q = self.planner.joints(positions)
        with self._lock:
            if self._physical_teach().get('pending'):
                raise RuntimeError('Start a new explicit control session after physical teaching before streaming')
            data = self._ready()
            self._validate_reference_target(q)
            direct = bool(np.any(~np.isfinite(self.planner.velocity)))
            if direct:
                self._require_no_hold_reference()
            if self._stream_time is None:
                self._q = self._command_start(data)
            self._cancel()
            self._direct_target_active = direct
            self._stream_goal = q
            self._stream_time = time.monotonic()
            self._mode, self._error = "servo_joints", None
        return {"accepted": True}

    def servo_pose(self, pose, frame='base'):
        from .planning import pose_matrix
        with self._lock:
            if self._physical_teach().get('pending'):
                raise RuntimeError('Start a new explicit control session after physical teaching before streaming')
            data = self._ready()
            seed = self._command_start(data)
            epoch = self._epoch
            pose = self._base_pose(pose, frame)
        q = self.model.inverse(pose_matrix(pose), seed)
        with self._lock:
            if epoch != self._epoch:
                raise RuntimeError("robot command changed while solving TCP target; send the latest target again")
            result = self.servo_joints(q)
            self._mode = "servo_pose"
            return result

    def servo_twist(self, linear, angular, frame="base"):
        if frame not in ("base", "tool", "reference"):
            raise ValueError("twist frame must be base, tool or reference")
        v, w = vector(linear, 3, "linear"), vector(angular, 3, "angular")
        with self._lock:
            if self._physical_teach().get('pending'):
                raise RuntimeError('Start a new explicit control session after physical teaching before streaming')
            data = self._ready()
            self._require_no_hold_reference()
            if frame == 'reference':
                v, w = self._reference_frame[:3, :3] @ v, self._reference_frame[:3, :3] @ w
                frame = 'base'
            if self._stream_time is None:
                self._q = self._command_start(data)
            self._cancel()
            self._direct_target_active = False
            self._twist = (v, w, frame)
            self._stream_time = time.monotonic()
            self._mode, self._error = "servo_twist", None
        return {"accepted": True}

    def _tick(self, now, dt):
        with self._lock:
            if self._physical_teach().get('pending'):
                return
            if self.control_lease.take_expiration():
                self.stop()
            self._cycle_times.append(now)
            self._check_velocity_guard()
            if self._firmware_phase() != 'mit':
                self._tracking(False)
                self._q = np.asarray(self.backend.firmware_tick(), dtype=float)
                phase = self._firmware_phase()
                self._mode = 'firmware_joint' if phase == 'joint_stream' else ('idle' if phase == 'held' else 'fault')
                return
            self._tracking(self._tracking_requested(now),
                           damping_active=self._settling_damping_requested(now),
                           settling_active=self._settling_integral_requested(now))
            self.backend.step(dt)
            data = self.backend.read()
            if self._holding_probe is not None and self._holding_probe.locked:
                self._tracking(False)
                # The scheduler's timestamp can precede an HTTP start that held
                # this lock. Evaluate the probe with time sampled after acquiring
                # ownership, not the timestamp from before that wait.
                self._holding_probe.tick(self._holding_probe.clock())
                probe=self._holding_probe.snapshot()
                self._error=probe['error']
                self._mode=('disabled' if probe.get('disabled_confirmed') else
                            'fault' if self._error else 'hold_probe' if self._holding_probe.locked else 'idle')
                return
            if self._holding_damping is not None and self._holding_damping.locked:
                self._tracking(False)
                if data.get('connected') and not data.get('enabled'):
                    self._holding_damping.stop('disabled during trial')
                    self._mode = 'disabled'
                    return
                try:
                    published = self._holding_damping.tick(now)
                    if (not data.get('connected') or not data.get('command_ready')
                            or not data.get('enabled') or data.get('errors')):
                        raise RuntimeError('Damping hold feedback unavailable; native watchdog retains output')
                    if not published:self.backend.command_holding_damping()
                    guard = self._velocity_guard_status()
                    if guard['armed'] and guard['event'] is not None:
                        self._mode,self._error = 'fault','Motor velocity guard: '+guard['event']['reason']
                    else:
                        self._mode = 'gain_hold' if self._holding_damping.locked else 'idle'
                except Exception as exc:
                    self._holding_damping.stop(str(exc))
                    self._mode,self._error = 'fault',str(exc)
                return
            fresh = data.get("connected") and data.get("feedback_age", 0) <= self.feedback_timeout
            if not fresh or data.get("errors"):
                if self._operation is not None and self._operation.kind!='gripper_zero':
                    self._operation.cancel('feedback lost or hardware fault')
                self._tracking(False)
                if self._plan is not None:
                    self._record("aborted", "feedback lost or hardware fault")
                self._plan = None
                self._stream_time = None
                # Feedback outages do not invalidate the commanded hold target.
                # The hardware watchdog holds this same target while feedback is
                # unavailable. Replacing it with measured position on recovery
                # would turn the following error into an unrequested motion.
                self._mode = "fault"
                self._epoch += 1
                return
            measured = np.asarray(data["positions"])
            if self._operation is not None and self._operation.kind=='gripper_zero':
                return  # Device service owns an atomic zero write; never publish or enable.
            if not data.get("enabled"):
                self._direct_target_active = False
                if self._operation is not None:self._operation.cancel('robot disabled during calibration')
                self._tracking(False)
                if self._plan is not None:
                    self._record("aborted", "robot disabled during motion")
                self._plan = None
                self._stream_time = None
                self._q = measured.copy()
                if self._freedrive:
                    self.backend.exit_freedrive()
                    self._freedrive = False
                self._mode = "disabled"
                self._epoch += 1
                return
            if self._freedrive:
                if not data.get('command_ready', True):
                    self._mode = 'fault'
                    self._error = 'firmware has not confirmed external joint control'
                    return
                self._q = np.asarray(self.backend.command_freedrive(), dtype=float)
                self._mode, self._error = 'freedrive', None
                return
            if self._q is None:
                self._q = measured.copy()
            if self._mode == "fault" and self._error is None:
                self._mode = "idle"
            dq = np.zeros(len(measured))
            if not data.get("command_ready", True):
                if self._operation is not None:self._operation.cancel('firmware left external control')
                self._tracking(False)
                if self._plan is not None:
                    self._record("aborted", "firmware left external joint control")
                self._plan = None
                self._stream_time = None
                self._epoch += 1
                self._mode = "fault"
                self._error = "firmware has not confirmed external joint control"
                # Maintain only the last fixed hold target; never advance a
                # trajectory on merely fresh telemetry without control authority.
                self.backend.command(self._q.tolist(), dq.tolist())
                return
            if self._error == "firmware has not confirmed external joint control":
                self._error = None
                self._mode = "idle"
            if self._direct_target_active and self._plan is None and self._stream_time is None:
                self._capture_direct_hold(data)
            if self._operation is not None:
                try:
                    self._q,dq=self._operation.tick(now,data)
                except Exception as exc:
                    self._operation.cancel(str(exc))
                    dq=np.zeros(len(measured))
                self.backend.command(self._q.tolist(),dq.tolist())
                return
            if self._plan is not None:
                elapsed = now-self._start
                self._q, dq = self._plan.sample(elapsed)
                self._motion["progress"] = (1. if self._plan.duration == 0 else min(1., elapsed/self._plan.duration))
                if elapsed >= self._plan.duration:
                    errors = np.abs(measured-self._q)
                    joints_within = bool(np.all(errors <= self.joint_goal_tolerances))
                    tcp_error = (float(np.linalg.norm(self.model.forward(measured)[:3, 3]-self._tcp_goal))
                                 if self._tcp_goal is not None else None)
                    tcp_within = tcp_error is None or tcp_error <= self.tcp_position_tolerance
                    self._goal_position_reached = joints_within and tcp_within
                    if tcp_error is not None:
                        self._motion['tcp_position_error'] = tcp_error
                    speed = self._settling_speed(data.get("velocities", []), now)
                    self._motion['settling_speed'] = speed if math.isfinite(speed) else None
                    self._goal_velocity_reached = speed <= self.goal_velocity_tolerance
                    damping_returned = self._settling_damping_returned()
                    self._motion['settling_damping_returned'] = damping_returned
                    within = self._goal_position_reached and self._goal_velocity_reached and damping_returned
                    if within:
                        if (self._settled_since is None or
                                now-self._settled_last > self.feedback_timeout):
                            self._settled_since = now
                        self._settled_last = now
                    else:
                        self._settled_since = self._settled_last = None
                    if within and now-self._settled_since >= self.goal_settle_time:
                        self._record("succeeded")
                        self._plan = None
                        self._direct_target_active = False
                        self._mode = "idle"
                    elif elapsed > self._plan.duration+self.goal_timeout:
                        if not joints_within:
                            axis = int(np.argmax(errors/self.joint_goal_tolerances))
                            reason = (f"goal tracking error {errors[axis]:.4f} rad on {self.model.names[axis]} "
                                      f"exceeds tolerance {self.joint_goal_tolerances[axis]:.4f} rad")
                        elif not tcp_within:
                            reason = f"TCP position error {tcp_error:.6f} m exceeds tolerance"
                        elif not math.isfinite(speed):
                            reason = "goal velocity feedback unavailable, invalid or incomplete"
                        elif not damping_returned and self._goal_velocity_reached:
                            reason = "goal settling damping has not returned to its original hold output"
                        else:
                            reason = (f"goal did not settle below {self.goal_velocity_tolerance:.4f} rad/s "
                                      f"for {self.goal_settle_time:.3f} s; last speed {speed:.4f} rad/s")
                            if self.goal_velocity_window:
                                reason += f" ({self.goal_velocity_window:.3f} s RMS)"
                        self._record("aborted", reason)
                        self._plan = None
                        if self._direct_target_active:
                            self._capture_direct_hold(data)
                        dq.fill(0.)
                        self._mode = "idle"
            elif self._stream_time is not None:
                if now-self._stream_time > self.stream_timeout:
                    if self._direct_target_active:
                        self._capture_direct_hold(data)
                    self._stream_time = None
                    self._stream_goal = self._twist = None
                    self._mode = "idle"
                else:
                    goal = self._stream_goal
                    if self._twist is not None:
                        v, w, frame = self._twist
                        T = self.model.forward(self._q)
                        R = T[:3, :3]
                        twist = np.r_[R@v, R@w] if frame == "tool" else np.r_[v, w]
                        jacobian = self.model.jacobian(self._q)
                        velocity = jacobian.T @ np.linalg.solve(jacobian@jacobian.T+1e-6*np.eye(6), twist)
                        goal = self.planner.joints(self._q+velocity*dt)
                    delta = np.asarray(goal)-self._q
                    scale = max(1., float(np.max(np.abs(delta)/(self.planner.velocity*dt))))
                    dq = delta/(scale*dt)
                    self._q = self._q+delta/scale
                    if self._twist is None:
                        dq = np.where(np.isfinite(self.planner.velocity), dq, 0.)
            self._tracking(self._tracking_requested(now),
                           damping_active=self._settling_damping_requested(now),
                           settling_active=self._settling_integral_requested(now))
            self.backend.command(self._q.tolist(), dq.tolist())

    def _run(self):
        period, previous = 1/self.rate_hz, time.monotonic()
        deadline = previous
        while not self._closed.is_set():
            now = time.monotonic()
            try:
                self._tick(now, min(max(now-previous, .00001), period*4))
            except Exception as exc:
                with self._lock:
                    if self._holding_probe is not None:self._holding_probe.stop(str(exc))
                    if self._holding_damping is not None:self._holding_damping.stop(str(exc))
                    if self._operation is not None and self._operation.kind!='gripper_zero':
                        self._operation.cancel(str(exc))
                    self._tracking(False)
                    if self._plan is not None:
                        self._record("aborted", str(exc))
                    self._plan = None
                    self._stream_time = None
                    self._error = str(exc)
                    self._mode = "fault"
                    self._epoch += 1
            previous = now
            deadline += period
            if deadline < time.monotonic()-period:
                deadline = time.monotonic()
            self._closed.wait(max(0., deadline-time.monotonic()))

    def close(self):
        if self._closed.is_set():
            return
        owned = getattr(self.backend, "owns_driver", False)
        close_resources = owned
        try:
            if self.backend.read().get('physical_teach', {}).get('pending'):
                with self._lock:
                    self._physical_teach()
                close_resources = True
                return
            with self._lock:
                if self._holding_probe is not None:self._holding_probe.stop('API closing')
                if self._holding_probe is not None:self._holding_probe.prepare_close()
                if self._holding_damping is not None:self._holding_damping.stop('API closing')
                if self._freedrive or self._direct_target_active:
                    self.stop()
                operation=self._operation
                if operation is not None and operation.kind!='gripper_zero':operation.cancel()
            if operation is not None and operation.kind=='gripper_zero' and operation._thread:
                operation._thread.join(timeout=8.)
            if hasattr(self.backend, "hold"):
                with self._lock:
                    self._cancel()
                    self._mode = "idle"
                # External drivers outlive this client and need an acknowledged
                # hold. Owned drivers finish their own native shutdown hold.
                if not owned:
                    try:
                        self.backend.hold()
                    except Exception:
                        self.start()
                        raise
            close_resources = True
        finally:
            # A failed direct-target capture must still reap an owned driver.
            # Propagate the original error; never report an unconfirmed hold as
            # success or leave the driver orphaned because preparation failed.
            if close_resources:
                self._closed.set()
                if self._thread:
                    self._thread.join(timeout=3)
                self.backend.close()
