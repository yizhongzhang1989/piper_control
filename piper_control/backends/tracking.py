"""Opt-in PiPER tracking adapter; the upstream driver remains the CAN writer.

Public targets use output-joint coordinates. Only this boundary converts them
to motor coordinates. Reference feedforward vanishes at rest; optional settling
braking vanishes when tracking stops. The persistent driver hold retains the
same actuator target after API shutdown and clears additive effort on timeout.
"""
from __future__ import annotations

import copy
import json
import math
import os
from pathlib import Path
import threading
import time

from .motor_feedback import CoordinateMapper, MotorFeedbackReceiver, MotorPhaseEstimator, ZeroBandReconstructor, _six
from .position_integral import PositionIntegral
from .settling_brake import SettlingBrake
from .friction_rise import FrictionRiseLimiter, friction_rise_rates
from .reference_friction import (attenuate_reference_friction, reference_friction,
                                 validate_velocity_feedback, velocity_epsilons, velocity_margins,
                                 position_margins, validate_position_feedback,
                                 attenuate_reference_friction_position)
from .paired_hold_backend import PairedHoldBackend, recover_pending_pair


class ReferenceFeedforward:
    """Reuse the fitted vendor friction model with desired, not noisy measured, velocity."""

    def __init__(self, arm_config, config_path, settings):
        from piper_x_driver import _core
        from piper_x_driver.protocol import MIT_GAIN_SCALE
        from piper_x_driver.friction import load_friction_model, SpatialHarmonic
        from piper_x_driver.gravity import load_gravity_model

        allowed = {"friction_scale", "friction_factors", "velocity_remainder", "spatial_harmonics",
                   "spatial_prediction", "spatial_decay", "torque_limits", "phase_filter_hz", "dynamics",
                   "stiction_velocity_epsilon", "friction_velocity_margin", "friction_position_margin",
                   "friction_rise_rate"}
        if set(settings) - allowed:
            raise ValueError(f"Unknown tracking settings: {sorted(set(settings)-allowed)}")
        self.scale = float(settings.get("friction_scale", .88))
        self.friction_factors = _six(settings.get('friction_factors', [1.]*6))
        self.stiction_velocity_epsilon = velocity_epsilons(settings.get('stiction_velocity_epsilon'))
        self.friction_velocity_margin = velocity_margins(settings.get('friction_velocity_margin'))
        self.friction_position_margin = position_margins(settings.get('friction_position_margin'))
        self.friction_rise_rate = friction_rise_rates(settings.get('friction_rise_rate'))
        self._friction_rise = FrictionRiseLimiter()
        self.prediction = float(settings.get("spatial_prediction", .005))
        self.decay = float(settings.get("spatial_decay", .2))
        self.remainder = settings.get("velocity_remainder", True)
        cutoff = float(settings.get('phase_filter_hz', 0.))
        self.phase = None if cutoff == 0 else MotorPhaseEstimator(cutoff)
        self.limits = _six(settings.get("torque_limits", [4, 4, 4, .8, .5, .5]))
        if (not isinstance(self.remainder, bool) or not 0 <= self.scale <= 1
                or any(not 0 <= x <= 2 for x in self.friction_factors)
                or not 0 <= self.prediction <= .02 or not .01 <= self.decay <= 1
                or any(not 0 < x <= 4 for x in self.limits)):
            raise ValueError("Invalid tracking feedforward bounds")
        resolve = lambda key: str((Path(config_path).parent / arm_config[key]).resolve())
        self.friction = load_friction_model(resolve("friction_config"))
        gravity = load_gravity_model(resolve("gravity_config"))
        self.static = [gravity.joint(j).static_friction for j in range(1, 7)]
        self.harmonics = []
        amplitudes = [0.] * 6
        for entry in settings.get("spatial_harmonics", []):
            if set(entry) - {"joint", "omega", "a", "b", "c", "d"}:
                raise ValueError("Unknown spatial harmonic setting")
            joint = entry["joint"]
            if type(joint) is not int or joint not in range(1, 7):
                raise ValueError("Spatial harmonic joint must be an integer in 1..6")
            values = {key: float(entry.get(key, 0)) for key in ("omega", "a", "b", "c", "d")}
            if not all(math.isfinite(x) for x in values.values()) or not 0 < values["omega"] <= 2000:
                raise ValueError("Invalid spatial harmonic")
            amplitudes[joint-1] += math.hypot(values["a"], values["b"]) + math.hypot(values["c"], values["d"])
            self.harmonics.append((joint-1, SpatialHarmonic.from_dict(values)))
        if max(amplitudes) > .8:
            raise ValueError("Spatial harmonic amplitude bound exceeds 0.8 Nm")
        self.encode = _core.encode_mit_command
        self.gain_scale = MIT_GAIN_SCALE
        self.last = {"torque": [0.]*6, "spatial_torque": [0.]*6, "clipped": [False]*6}
        self.dynamics = None
        if settings.get('dynamics') is not None:
            from piper_control.model import RobotModel
            from .dynamics import DynamicsFeedforward
            self.dynamics = DynamicsFeedforward(
                RobotModel(end_effector=arm_config.get('end_effector', 'gripper_with_wrench')),
                **settings['dynamics'])

    def evaluate(self, target, velocity, state, sample, kp, kd, dt=.005, reference=None):
        target, velocity, kp, kd = map(_six, (target, velocity, kp, kd))
        validate_velocity_feedback(sample, velocity, self.friction_velocity_margin)
        margins = getattr(self, 'friction_position_margin', (0.,)*6)
        validate_position_feedback(sample, velocity, margins, reference)
        phase = self.phase.update(sample, dt) if self.phase else None
        desired = [v if abs(v) > 1e-6 else 0. for v in velocity]
        gravity = _six(state["extra"]["driver"]["gravity_torque"])
        ff = list(reference_friction(
            self.friction, state["positions"], desired, self.stiction_velocity_epsilon, gravity_torques=gravity,
            static_frictions=self.static, active_impedances=[True]*6,
            friction_scale=self.scale, cogging_scale=self.scale,
        ))
        ff = [factor*f for factor, f in zip(self.friction_factors, ff)]
        raw_friction = ff[:]
        ff, velocity_gain = attenuate_reference_friction(ff, desired, sample.velocity,
                                                       self.friction_velocity_margin)
        ff, position_gain = attenuate_reference_friction_position(
            ff, desired, reference, sample.joints, margins)
        gated_friction = [f if v else 0. for f, v in zip(ff, desired)]
        ff = self._friction_rise.evaluate(ff, desired, self.friction_rise_rate, dt)
        friction = [f if v else 0. for f, v in zip(ff, desired)]
        if self.remainder:
            # Use the vendor's encoder as a pure calculation, never to transmit.
            # Preserve the legacy zero-velocity wire bias, including during hold.
            frames = self.encode(list(target), list(velocity), list(kp), list(kd), [0.]*6)
            for i, frame in enumerate(frames):
                data = frame["data"]
                wire_v = ((data[2] << 4) | (data[3] >> 4)) * 90/4095 - 45
                wire_d = (((data[5] << 4) | (data[6] >> 4)) * 10/4095 - 5) * self.gain_scale[i]
                ff[i] += wire_d * (velocity[i] - wire_v - 45/4095)
        spatial = [0.]*6
        for i, harmonic in self.harmonics:
            if not desired[i]:
                continue
            theta = (phase[i] + velocity[i]*self.prediction if phase is not None else
                     sample.motor[i] + velocity[i]*(sample.age+self.prediction))
            direction = math.tanh(velocity[i]/.008)
            spatial[i] += ((harmonic.cogging(theta) + direction*harmonic.modulation(theta))
                           * abs(direction) * math.exp(-(velocity[i]/self.decay)**2))
        requested = [f+s if v else 0. for f, s, v in zip(ff, spatial, desired)]
        if self.dynamics:
            if reference is None:
                raise ValueError('Dynamics feedforward requires output-joint reference positions')
            dynamic = self.dynamics.evaluate(reference, velocity, dt)
            requested = [f+d for f, d in zip(requested, dynamic.tolist())]
        if not all(math.isfinite(x) for x in requested):
            raise RuntimeError("Nonfinite tracking feedforward")
        torque = [max(-limit, min(limit, f)) for f, limit in zip(requested, self.limits)]
        self.last = {"torque": torque, "spatial_torque": spatial,
                     "friction_torque": friction, "friction_factors": self.friction_factors,
                     "stiction_velocity_epsilon": list(self.stiction_velocity_epsilon),
                     "friction_velocity_margin": list(self.friction_velocity_margin),
                     "friction_velocity_gain": velocity_gain,
                     "friction_position_margin": list(margins),
                     "friction_position_gain": position_gain,
                     "friction_rise_rate": list(self.friction_rise_rate),
                     "gated_friction_torque": gated_friction,
                     "friction_rise_limited": [a != b for a, b in zip(gated_friction, friction)],
                     "raw_friction_torque": [f if v else 0. for f, v in zip(raw_friction, desired)],
                     "clipped": [a != b for a, b in zip(requested, torque)],
                     "motor_phase": phase, "phase_filter_hz": self.phase.cutoff_hz if self.phase else 0.}
        if self.dynamics:
            self.last['dynamics'] = self.dynamics.last.copy()
        return torque

    def reset_friction_rise(self):
        self._friction_rise.reset()

    def close(self):
        self.reset_friction_rise()
        if self.dynamics:
            self.dynamics.close()


class TrackingBackend(PairedHoldBackend):
    """Coordinate conversion, reference feedforward and restart continuity.

    A checkpoint retains public coordinates across API restarts. The native
    driver's held target is always authoritative; a missing checkpoint can
    change the displayed nominal target but cannot change the actuator target.
    """

    supports_hold_reference_integral_recenter = True

    @property
    def owns_driver(self):
        return getattr(self.raw, "owns_driver", False)

    def __init__(self, raw, settings, *, receiver=None, feedforward=None, state_path=None):
        from piper_control.hold_guardian import state_directory

        self.raw = raw
        self._command_lock = threading.RLock()
        self._holding = False
        self._tracking_active = True
        self._settling_damping_active = True
        self._settling_integral_active = False
        from .firmware_joint import FirmwareJointTransport
        self._firmware_transport = FirmwareJointTransport(raw)
        self._firmware_phase = 'mit'
        self._firmware_error = None
        self._firmware_anchor = None
        self._firmware_speed = 1
        settings = dict(settings)
        zero_band = float(settings.pop('feedback_zero_band', 0.))
        self._reconstruction = None if zero_band == 0 else ZeroBandReconstructor(zero_band)
        mapping = dict(settings.pop('coordinate_mapping', {}))
        if set(mapping)-{'time_aligned', 'rate', 'cutoff_hz', 'learning_enabled'}:
            raise ValueError('Unknown coordinate mapping setting')
        self._aligned_mapping = mapping.pop('time_aligned', False)
        self._mapping_learning_enabled = mapping.pop('learning_enabled', True)
        if (type(self._aligned_mapping) is not bool
                or type(self._mapping_learning_enabled) is not bool
                or not .001 <= mapping.get('rate', .005) <= .2
                or not 1 <= mapping.get('cutoff_hz', 1.) <= 10):
            raise ValueError('Invalid coordinate mapping bounds')
        self._mapping_options = mapping
        integral_settings = settings.pop('position_integral', {})
        self.integral = PositionIntegral(**integral_settings)
        self.settling_brake = SettlingBrake(**settings.pop('settling_brake', {}))
        self._hold_kd = _six(raw.kd)
        self._moving_kd = _six(settings.pop('moving_kd', self._hold_kd))
        self._settling_kd_increment = _six(settings.pop('settling_kd_increment', [0.]*6))
        self._gain_rate = float(settings.pop('gain_ramp_rate', 2.))
        if (not math.isfinite(self._gain_rate) or not .1 <= self._gain_rate <= 5
                or any(not 0 <= x <= 100 for x in self._hold_kd + self._moving_kd)
                or any(not 0 <= x <= 1 for x in self._settling_kd_increment)
                or any(h+s > 100 or s > 2*self._gain_rate
                       for h, s in zip(self._hold_kd, self._settling_kd_increment))
                or max(abs(h-m) for h, m in zip(self._hold_kd, self._moving_kd)) > 2*self._gain_rate):
            raise ValueError('Tracking damping requires gains in 0..100 and a 0.1..5 ramp reaching hold within 2 s')
        self._dt = .005
        self._feedforward_dt = .005
        self._last_velocity = (0.,)*6
        self._mapping_active = (False,)*6
        self.receiver = receiver or MotorFeedbackReceiver(raw.config["can_port"])
        self._done = threading.Event()
        self._file_lock = threading.Lock()
        self._checkpoint_error = None
        self._hold_reference = None
        self._hold_reference_revision = 0
        self._hold_reference_context = None
        self._pending = None
        self._thread = None
        self._path = Path(state_path) if state_path else state_directory() / f"tracking_{raw.config['can_port']}.json"
        self._identity = {"version": 1, "namespace": raw.namespace, "can_port": raw.config["can_port"],
                          "boot_id": Path('/proc/sys/kernel/random/boot_id').read_text().strip()}
        try:
            until = time.monotonic() + 1.
            while True:
                sample = self.receiver.sample()
                try:
                    sample.validate()
                    break
                except RuntimeError:
                    if time.monotonic() >= until:
                        raise
                    time.sleep(.005)
            initial = _six(raw.initial_target)
            offset = tuple(m-q for m, q in zip(sample.motor, sample.joints))
            saved = {}
            try:
                saved = json.loads(self._path.read_text())
                saved = recover_pending_pair(self, saved)
                if not isinstance(saved, dict):
                    raise RuntimeError('Invalid tracking checkpoint; retained native hold is unchanged')
                if (all(saved.get(k) == v for k, v in self._identity.items())
                        and max(abs(a-b) for a, b in zip(_six(saved['actuator_target']), initial)) < 1e-8):
                    candidate = CoordinateMapper(saved['offset'], **self._mapping_options)
                    integral = PositionIntegral(**dict(integral_settings, bias=saved.get('tracking_bias', [0.]*6)))
                    from .hold_reference import HoldReference
                    reference = (HoldReference.from_dict(saved['hold_reference'])
                                 if saved.get('hold_reference') is not None else None)
                    revision = saved.get('hold_reference_revision', 0)
                    if type(revision) is not int or revision < 0 or (reference is not None and revision == 0):
                        raise ValueError('Invalid hold reference revision')
                    restored = (reference.apply(saved['nominal_target'], candidate.offset, integral.bias)
                                if reference else integral.apply(candidate.to_motor(saved['nominal_target'])))
                    if max(abs(a-b) for a, b in zip(restored, initial)) < 1e-8:
                        offset = candidate.offset
                        self.integral = integral
                        self._hold_reference = reference
                        self._hold_reference_revision = revision
                        self._hold_reference_context = saved.get('hold_reference_context')
                        if reference is not None:
                            from .retained_gain_observation import NativeGainWitness
                            context = self._hold_reference_context
                            if not isinstance(context, dict) or context.get('action') != 'capture':
                                raise ValueError('Invalid captured reference context')
                            NativeGainWitness(context['native_identity']).check()
                        if self._reconstruction and 'zero_feedback' in saved:
                            self._reconstruction.restore(saved['zero_feedback'])
                if (saved.get('hold_reference') is not None or saved.get('hold_reference_revision', 0)):
                    if self._hold_reference_revision != saved.get('hold_reference_revision'):
                        raise RuntimeError('Tracking reference does not match the retained native hold')
            except FileNotFoundError:
                # A missing checkpoint cannot silently abandon a paired intent.
                recover_pending_pair(self, {})
                if saved:
                    raise RuntimeError("Tracking reference evidence is missing")
            except json.JSONDecodeError as exc:
                raise RuntimeError('Unreadable tracking checkpoint; retained native hold is unchanged') from exc
            except (OSError, KeyError, ValueError, TypeError) as exc:
                if saved.get('hold_reference') is not None or saved.get('hold_reference_revision', 0):
                    raise RuntimeError('Invalid tracking reference checkpoint; retained native hold is unchanged') from exc
            self.mapper = CoordinateMapper(offset, **self._mapping_options)
            if self._reconstruction:
                self._reconstruction.observe(sample)
            enabled = raw.read()['enabled']
            corrected = tuple(q-b for q, b in zip(initial, self.integral.bias))
            self.initial_target = list(self.mapper.to_joints(corrected) if enabled else sample.joints)
            if self._hold_reference is not None:
                if enabled:
                    self.initial_target = list(_six(saved['nominal_target']))
                else:
                    self._hold_reference = None
                    self._hold_reference_revision += 1
                    self._hold_reference_context = {'action': 'disabled_restart_clear'}
            self._nominal = list(self.initial_target)
            self._actuator = list(initial)
            self.feedforward = feedforward or ReferenceFeedforward(
                raw.config, raw.config_path, settings)
            if self._hold_reference and (self._mapping_learning_enabled or self._reconstruction is not None
                                         or getattr(self.feedforward, 'dynamics', None) is not None):
                raise RuntimeError('Restored reference requires fixed mapping and raw output without dynamics')
            self._freeze_until = time.monotonic() + 6.
            self._observer_frozen = True
            self._queue_checkpoint()
            self._thread = threading.Thread(target=self._checkpoint_loop, name='piper-tracking-checkpoint', daemon=True)
            self._thread.start()
        except Exception:
            self.receiver.close()
            raise

    def __getattr__(self, name):
        return getattr(self.raw, name)

    def _queue_checkpoint(self):
        self._pending = dict(self._identity, offset=list(self.mapper.offset),
                             tracking_bias=list(self.integral.bias),
                             nominal_target=list(self._nominal), actuator_target=list(self._actuator),
                             hold_reference=(self._hold_reference.to_dict() if self._hold_reference else None),
                             hold_reference_revision=self._hold_reference_revision,
                             hold_reference_context=self._hold_reference_context)
        if self._reconstruction:
            self._pending['zero_feedback'] = self._reconstruction.checkpoint()

    def _checkpoint(self):
        with self._file_lock:
            payload = self._pending
            self._path.parent.mkdir(parents=True, exist_ok=True)
            temporary = self._path.with_suffix('.tmp')
            temporary.write_text(json.dumps(payload))
            temporary.replace(self._path)

    def _checkpoint_loop(self):
        while not self._done.wait(.1):
            try:
                self._checkpoint()
                self._checkpoint_error = None
            except OSError as exc:
                self._checkpoint_error = str(exc)

    def step(self, dt):
        if self.raw.read().get('physical_teach', {}).get('pending'):
            return
        self.raw.step(dt)
        with self._command_lock:
            if self._firmware_phase != 'mit':
                return
            if self._holding:
                return
            self._dt = min(.02, max(.00001, dt))
            self._feedforward_dt = dt
            # IK spline roundoff can produce a few microradians/s on a nominally
            # stationary axis. Do not let it unlock the faster aligned mapper.
            threshold = 1e-4 if self._aligned_mapping else 1e-6
            active = tuple(abs(v) > threshold for v in self._last_velocity)
            warming = time.monotonic() < self._freeze_until
            align = (self._mapping_learning_enabled and self._aligned_mapping
                     and any(active) and not warming)
            sample = self.receiver.sample_aligned() if align else self.receiver.sample()
            sample.validate()
            if self._reconstruction:
                if align or max(map(abs, sample.velocity)) <= .02:
                    self._reconstruction.observe(sample)
                inferred = self._reconstruction.affected(sample)
                active = tuple(moving and not estimated for moving, estimated in zip(active, inferred))
                # Censored interpolation is excluded from offset learning.
                # Reconstruct only raw samples in read()/command(); an aligned
                # value spanning zero need not itself lie inside the zero band.
            # The legacy estimate freezes at high speed. Aligned histories can
            # follow coordinate changes without learning packet arrival skew.
            self._observer_frozen = (warming
                                    or not self._mapping_learning_enabled
                                    or (not self._aligned_mapping and max(map(abs, sample.velocity)) > .2)
                                    or not any(active))
            self._mapping_active = (False,)*6 if self._observer_frozen else active
            if not self._observer_frozen or not self._mapping_learning_enabled:
                # Following a stationary motor's quantized motion would move
                # its target again and cancel part of the inner position loop.
                # Keep the last load-dependent conversion during static hold.
                # An explicit learning freeze still checks encoder discrepancy;
                # an all-false mask retains every existing conversion value.
                self.mapper.advance(sample, dt, self._mapping_active)

    def command(self, q, dq=None):
        with self._command_lock:
            return self._command(q, dq)

    @property
    def velocity_guard_available(self):
        return callable(getattr(self.receiver, 'configure_velocity_guard', None))

    @property
    def motor_velocity_guard_limit(self):
        return self.velocity_guard_status()['limit_rad_s']

    def configure_velocity_guard(self, limit):
        with self._command_lock:
            self.receiver.configure_velocity_guard(limit)

    def velocity_guard_status(self):
        if not self.velocity_guard_available:
            return dict(available=False, armed=False, limit_rad_s=None, event=None)
        return self.receiver.velocity_guard_status()

    def set_tracking_active(self, active):
        with self._command_lock:
            self._tracking_active = bool(active)
            self._settling_damping_active = bool(active)
            if not active:
                self._settling_integral_active = False
                self._last_velocity = (0.,)*6
                self.settling_brake.reset()
                reset = getattr(self.feedforward, 'reset_friction_rise', None)
                if reset:
                    reset()

    def set_settling_damping_active(self, active):
        with self._command_lock:
            self._settling_damping_active = bool(active)

    def set_settling_integral_active(self, active):
        with self._command_lock:
            self._settling_integral_active = bool(active)

    def settling_damping_returned(self):
        if not any(self._settling_kd_increment):
            return True  # Preserve the original zero-increment behavior.
        with self._command_lock:
            if (self._settling_damping_active or
                    any(abs(a-b) > 1e-10 for a,b in zip(self.raw.kd, self._hold_kd))):
                return False
            # Native computed-output telemetry, not measured mechanical torque.
            # A local ramp reaching its endpoint alone does not confirm output.
            try:
                d = self.raw.read()['extra']['driver']
                kp, kd = _six(d['applied_kp']), _six(d['applied_kd'])
                if any(a <= 0 or b <= 0 for a,b in zip(kp,self.raw.kp)):
                    return False
                expected = [k*math.sqrt(a/b) for k,a,b in zip(self._hold_kd,kp,self.raw.kp)]
                return all(abs(a-b) <= 1e-6 for a,b in zip(kd,expected))
            except (KeyError, TypeError, ValueError):
                return False

    def holding_damping_path(self):
        return self._path.with_name(self._path.stem + '_holding_damping.json')

    def holding_damping_observation(self):
        return self.frozen_hold_observation()

    def frozen_hold_observation(self, timeout=.05):
        with self._command_lock:
            if self._holding or self._tracking_active or self._firmware_phase != 'mit':
                raise RuntimeError('Damping experiment requires an ordinary frozen MIT hold')
            self.raw.require_exclusive_mit_publisher()
            sample = self.receiver.sample()
            sample.validate(timeout=timeout)
            # Use only native output samples. Keep the entire 0.01-rad trial
            # envelope plus 1 mrad outside any configured reconstruction band.
            if self._reconstruction and any(abs(q)<=self._reconstruction.band+.011 for q in sample.joints):
                raise RuntimeError('Damping hold requires raw output clear of the reconstruction band')
            return dict(state=self.raw.firmware_snapshot(), motor_positions=list(sample.motor),
                        output_positions=list(sample.joints),
                        motor_velocity=list(sample.velocity), nominal=list(self._nominal),
                        actuator=list(self._actuator), offset=list(self.mapper.offset),
                        bias=list(self.integral.bias), hold_kd=list(self._hold_kd))

    def hold_reference_status(self):
        return dict(active=self._hold_reference is not None, revision=self._hold_reference_revision,
                    reference=self._hold_reference.to_dict() if self._hold_reference else None,
                    compensation_rad=(list(self._hold_reference.compensation) if self._hold_reference else [0.]*6),
                    context=copy.deepcopy(self._hold_reference_context),
                    scope='local command reference and retained support compensation; not reached-goal or physical accuracy evidence')

    def validate_reference_target(self, positions):
        if self._hold_reference:
            self._hold_reference.apply(_six(positions), self.mapper.offset, self.integral.bias)

    def rebase_hold_reference(self, action, native_identity, expected_actuator_target, excursion_limit_rad=.15,
                             *, recenter_integral=None):
        """Explicit metadata-only capture/clear, serialized by the owning controller.

        The actuator anchor is authoritative. No raw command, gain, frame or
        encoder mapping changes. Optional selected integral recentering transfers
        its existing support into the reference in the same durable transaction.
        """
        from .hold_reference import HoldReference
        from .hold_gain_preflight import _six as strict_six
        from .retained_gain_observation import NativeGainWitness, identify_retained_gains
        if action not in ('capture', 'clear'):
            raise ValueError('Hold reference action must be capture or clear')
        axes = [False]*6 if recenter_integral is None else recenter_integral
        if (not isinstance(axes, (list, tuple)) or len(axes) != 6
                or any(type(value) is not bool for value in axes)):
            raise ValueError('Integral recenter axes require six booleans')
        if any(axes) and action != 'capture':
            raise ValueError('Integral recentering requires reference capture')
        expected = strict_six(expected_actuator_target)
        with self._command_lock:
            if any(axes) and self._hold_reference is not None:
                raise RuntimeError('Clear the local hold reference before recentering integral support')
            witness = NativeGainWitness(native_identity)
            observation = self.frozen_hold_observation()
            state = observation['state']
            extra = state.get('extra', {})
            driver = extra.get('driver', {})
            if (not state.get('connected') or not state.get('enabled') or not state.get('command_ready')
                    or state.get('errors') or extra.get('driver_pid') not in (None, native_identity['pid'])
                    or not 0 <= state.get('feedback_age', math.inf) < .05
                    or not 0 <= extra.get('driver_age', math.inf) < .05
                    or driver.get('mode') != 'mit' or not driver.get('mit_ready')
                    or not driver.get('position_hold_on_timeout') or driver.get('read_only')
                    or driver.get('cartesian_mit_active') or driver.get('last_error')
                    or driver.get('mit_target') != list(self._actuator)
                    or driver.get('mit_target_velocity') != [0.]*6
                    or driver.get('mit_target_torque') != [0.]*6
                    or tuple(self._actuator) != expected):
                raise RuntimeError('Fresh matching native MIT hold required for reference capture')
            confirmation = driver.get('can_tx_confirmation', {})
            if not confirmation.get('supported') or confirmation.get('failed'):
                raise RuntimeError('Native CAN output health required for reference capture')
            kp, kd = strict_six(self.raw.kp), strict_six(self.raw.kd)
            if (any(not 0 < k < 500 for k in kp) or any(not 0 < k < 100 for k in kd)
                    or any(not 0 < k < 500 for k in strict_six(driver['applied_kp']))
                    or any(not 0 < k < 100 for k in strict_six(driver['applied_kd']))):
                raise RuntimeError('Positive unsaturated holding gains required for reference capture')
            if 'mit_target_kp' in driver and 'mit_target_kd' in driver:
                if strict_six(driver['mit_target_kp']) != kp or strict_six(driver['mit_target_kd']) != kd:
                    raise RuntimeError('Native holding gains disagree with the current command')
            else:
                identify_retained_gains(driver, state['positions'], [dict(kp=list(kp), kd=list(kd))])
            if (self._reconstruction is not None or self._mapping_learning_enabled
                    or getattr(self.feedforward, 'dynamics', None) is not None
                    or any(self._last_velocity) or not self.settling_damping_returned()
                    or max(map(abs, _six(state['velocities']))) > .005
                    or max(map(abs, _six(observation['motor_velocity']))) > .005):
                raise RuntimeError('Reference capture requires stationary raw output, fixed mapping and returned damping')
            output = _six(observation['output_positions'])
            if max(abs(a-b) for a,b in zip(output, _six(state['positions']))) > .0003:
                raise RuntimeError('Native and passive output observations disagree')
            integral = self.integral
            if any(axes):
                integral = self.integral.recentered(axes)
            reference = (HoldReference(output_origin=output, actuator_origin=self._actuator,
                                       mapping_origin=self.mapper.offset, integral_origin=integral.bias,
                                       excursion_limit=excursion_limit_rad) if action == 'capture' else None)
            if any(axes) and any(selected and abs(value)+integral.limit > .2
                                 for selected, value in zip(axes, reference.compensation)):
                raise ValueError('Recentered support plus full residual integral must remain within 0.2 rad')
            nominal = (list(output) if reference else
                       list(self.mapper.to_joints([a-b for a,b in zip(self._actuator, self.integral.bias)])))
            revision = self._hold_reference_revision + 1
            context = dict(action=action, native_identity=dict(native_identity), captured_unix=time.time(),
                           previous_nominal=list(self._nominal), output_positions=list(output),
                           actuator_target=list(self._actuator))
            if any(axes):
                context['integral_recenter'] = dict(axes=list(axes), before_bias=list(self.integral.bias),
                                                   after_bias=list(integral.bias), support_limit_rad=.2)
            payload = dict(self._pending, nominal_target=nominal, actuator_target=list(self._actuator),
                           offset=list(self.mapper.offset), tracking_bias=list(integral.bias),
                           hold_reference=reference.to_dict() if reference else None,
                           hold_reference_revision=revision, hold_reference_context=context)
            witness.check()
            # Publish the durable reference and pending state under the same file
            # lock, so the background writer cannot restore an older checkpoint.
            with self._file_lock:
                self._path.parent.mkdir(parents=True, exist_ok=True)
                temporary = self._path.with_suffix('.tmp')
                with temporary.open('w') as stream:
                    json.dump(payload, stream, allow_nan=False)
                    stream.flush()
                    os.fsync(stream.fileno())
                temporary.replace(self._path)
                # Runtime settings retain this integrator's identity. Adopt only
                # the prepared residual state after durable replacement; do not
                # leave settings bound to a discarded integrator.
                self.integral.bias = integral.bias
                self.integral.motor_lead = integral.motor_lead
                self.integral._anchors = integral._anchors
                self.integral.unwinding = integral.unwinding
                self._hold_reference = reference
                self._hold_reference_revision = revision
                self._hold_reference_context = context
                self._nominal = nominal
                self._pending = payload
            return dict(nominal_target=list(nominal), actuator_target=list(self._actuator),
                        motion_commands_sent=False, motion_accuracy_verified=False,
                        **self.hold_reference_status())

    def command_hold_probe(self, torque):
        """One bounded transient effort; no target, gain or observer update."""
        values = list(_six(torque))
        if sum(v != 0 for v in values) > 1 or max(map(abs, values)) > .01:
            raise ValueError('Hold probe permits at most one axis and 0.01 Nm')
        with self._command_lock:
            self.frozen_hold_observation(timeout=.03)
            state = self.raw.read()
            if not state['enabled'] or not state['connected'] or not state['command_ready'] or state['errors']:
                raise RuntimeError('Fresh ready hold required for transient effort')
            if any(values):
                guard = self.velocity_guard_status()
                if not guard['ready'] or guard['limit_rad_s'] != .02 or guard['event'] is not None:
                    raise RuntimeError('Fresh armed 0.02 rad/s monitor required for transient effort')
            self._hold_probe_torque = values[:]
            self.raw.command(self._actuator, [0.]*6, torque=values)

    def _set_holding_damping(self, values):
        with self._command_lock:
            values = list(_six(values))
            if any(not .0001 <= v <= 100 for v in values):
                raise ValueError('Invalid stationary damping')
            self.raw.kd = list(values)
            self._hold_kd = list(values)

    def _set_holding_stiffness(self, values):
        with self._command_lock:
            values = list(_six(values))
            if any(not 0 < v <= 500 for v in values):
                raise ValueError('Invalid stationary stiffness')
            self.raw.kp = values

    def command_holding_damping(self, values=None, *, kp_values=None):
        with self._command_lock:
            # Validate the entire pair before replacing either local gain.
            if values is not None:
                values = list(_six(values))
                if any(not .0001 <= v <= 100 for v in values):
                    raise ValueError('Invalid stationary damping')
            if kp_values is not None:
                kp_values = list(_six(kp_values))
                if any(not 0 < v <= 500 for v in kp_values):
                    raise ValueError('Invalid stationary stiffness')
            if self._holding or self._tracking_active or self._firmware_phase != 'mit':
                raise RuntimeError('Frozen MIT ownership required for damping command')
            self.receiver.sample().validate(timeout=.05)
            state = self.raw.read()
            if not state['enabled'] or not state['connected'] or not state['command_ready'] or state['errors']:
                raise RuntimeError('Fresh ready hold required before damping publication')
            if kp_values is not None:
                guard = self.velocity_guard_status()
                if (not guard.get('ready') or guard['limit_rad_s'] != .02 or guard['event'] is not None):
                    raise RuntimeError('Fresh armed 0.02 rad/s monitor required before stiffness increment')
                self._set_holding_stiffness(kp_values)
            if values is not None:
                self._set_holding_damping(values)
            # Keep the actuator reference, bypassing adaptive tracking/feedforward.
            # Native gravity and its persistent hold remain responsible for support.
            self.raw.command(self._actuator, [0.]*6, torque=[0.]*6)

    def _command(self, q, dq=None):
        q, dq = _six(q), _six([0.]*6 if dq is None else dq)
        if self._firmware_phase != 'mit':
            raise RuntimeError('Normal MIT publication is blocked during the firmware experiment')
        if self._holding:
            if max(abs(a-b) for a, b in zip(q, self._nominal)) > 1e-10 or any(dq):
                raise RuntimeError('Hardware hold handoff is in progress')
            self.raw.command(self._actuator, [0.]*6, torque=[0.]*6)
            return
        sample = self.receiver.sample()
        validate_velocity_feedback(sample, dq, getattr(self.feedforward, 'friction_velocity_margin', ()))
        validate_position_feedback(sample, dq, getattr(self.feedforward, 'friction_position_margin', ()), q)
        if self._reconstruction:
            sample = self._reconstruction.correct(sample, self.mapper.offset)
        state = self.raw.read()
        # Optional tighter feedback-age gates must run before any integral
        # or gain mutation; a rejected sample cannot alter the next held target.
        self.validate_reference_target(q)
        active = (self._tracking_active and time.monotonic() >= self._freeze_until
                  and state.get('command_ready', False) and state.get('connected', True) and state['enabled'])
        braking = self.settling_brake.evaluate(sample, dq, self._feedforward_dt, active=active)
        # Optional native damping outlives position correction while the
        # controller still awaits its original velocity criterion. Its value
        # does not follow individual measured speed samples. Stop/idle returns
        # to ordinary hold; zero increment preserves the original schedule.
        damping_active = (self._settling_damping_active and time.monotonic() >= self._freeze_until
                          and state.get('command_ready', False) and state.get('connected', True) and state['enabled'])
        base = [h+s if damping_active else h for h, s in zip(self._hold_kd, self._settling_kd_increment)]
        wanted = [b+(m-b)*math.tanh(abs(v)/.003)
                  for b, m, v in zip(base, self._moving_kd, dq)]
        self._ramp_damping(wanted, self._dt)
        if self._reconstruction:
            state['positions'] = list(sample.joints)
        bias_before = self.integral.bias
        release_only = (self.integral.settling_unwind and self._settling_integral_active
                        and not self._tracking_active and time.monotonic() >= self._freeze_until
                        and state.get('command_ready', False) and state.get('connected', True) and state['enabled'])
        if active or release_only:
            self.integral.advance(q, sample.joints, self._dt, dq, sample.motor, sample.velocity,
                                  integrate=active,
                                  retained_support=(self._hold_reference.compensation
                                                    if self._hold_reference else (0.,)*6))
        target = (self._hold_reference.apply(q, self.mapper.offset, self.integral.bias)
                  if self._hold_reference else self.integral.apply(self.mapper.to_motor(q)))
        if (self._hold_reference_revision and not self._tracking_active and q == tuple(self._nominal)
                and self.integral.bias == bias_before):
            # Also preserve exact actuator floats after explicit clear. Repeated
            # inverse/forward arithmetic must not cross a native encoding boundary.
            target = tuple(self._actuator)
        kd = state['extra']['driver'].get('applied_kd', self.raw.kd)
        torque = self.feedforward.evaluate(target, dq, state, sample, self.raw.kp, kd, self._feedforward_dt, q)
        torque = [a+b for a, b in zip(torque, braking)]
        self.raw.command(target, dq, torque=torque)
        self._last_velocity = dq
        self._nominal, self._actuator = list(q), list(target)
        self._queue_checkpoint()

    def _ramp_damping(self, wanted, dt):
        step = self._gain_rate*min(.02, max(0., dt))
        self.raw.kd = [g+max(-step, min(step, w-g)) for g, w in zip(self.raw.kd, wanted)]

    def read(self):
        state = self.raw.read()
        state['extra']['hold_reference'] = self.hold_reference_status()
        state['extra']['firmware_joint_session'] = self.firmware_session()
        if state.get('physical_teach', {}).get('pending') or self._firmware_phase != 'mit':
            return state  # Keep raw output feedback, never reconstruct a zero-band value here.
        sample = self.receiver.sample()
        raw_joints = sample.joints
        try:
            sample.validate()
            if self._reconstruction:
                inferred = self._reconstruction.affected(sample)
                sample = self._reconstruction.correct(sample, self.mapper.offset)
                state['positions'] = list(sample.joints)
                state['extra']['feedback_reconstruction'] = dict(
                    zero_band_rad=self._reconstruction.band, raw_positions=list(raw_joints),
                    inferred=list(inferred), positions=list(sample.joints),
                    anchored=list(self._reconstruction.anchored),
                    offset=list(self._reconstruction.offset), motor_resolution_rad=.001,
                    note='Inside firmware zero band: motor-based estimate. Unanchored axes use the saved mapping until a nonzero output is observed. Not independent output metrology.',
                )
        except RuntimeError as exc:
            state['connected'] = False
            state.setdefault('errors', []).append(str(exc))
        state['extra']['motor_mapping'] = dict(
            enabled=True, motor_positions=sample.motor, joint_positions=sample.joints,
            feedback_age=sample.age if math.isfinite(sample.age) else None,
            offset=list(self.mapper.offset), nominal_target=list(self._nominal),
            actuator_target=list(self._actuator), observer_frozen=self._observer_frozen,
            checkpoint_error=self._checkpoint_error, handoff_in_progress=self._holding,
            observer_active_joints=list(self._mapping_active),
            time_aligned=self._aligned_mapping, rate=self.mapper.rate, cutoff_hz=self.mapper.cutoff_hz,
            learning_enabled=self._mapping_learning_enabled,
        )
        state['extra']['tracking_feedforward'] = self.feedforward.last.copy()
        state['extra']['tracking_feedforward']['friction_scale'] = getattr(self.feedforward, 'scale', None)
        state['extra']['tracking_damping'] = dict(hold=self._hold_kd, moving=self._moving_kd,
                                                 settling_increment=self._settling_kd_increment,
                                                 active=self._settling_damping_active,
                                                 command=list(self.raw.kd), ramp_rate=self._gain_rate)
        state['extra']['settling_brake'] = dict(self.settling_brake.last,
            gains=self.settling_brake.gains, limits=self.settling_brake.limits, rate=self.settling_brake.rate)
        state['extra']['position_integral'] = dict(gains=self.integral.gains, bias=self.integral.bias,
                                                  limit=self.integral.limit, rate=self.integral.rate,
                                                  deadband=self.integral.deadband, active=self._tracking_active,
                                                  max_velocity=self.integral.max_velocity,
                                                  motor_lead_limit=self.integral.motor_lead_limit,
                                                  motor_lead_time=self.integral.motor_lead_time,
                                                  motor_lead=self.integral.motor_lead,
                                                  unwind_gains=self.integral.unwind_gains,
                                                  unwind_rate=self.integral.unwind_rate,
                                                  unwind_lead_time=self.integral.unwind_lead_time,
                                                  reference_unwind=self.integral.reference_unwind,
                                                  unwind_updates=self.integral.unwind_updates,
                                                  unwind_travel_rad=self.integral.unwind_travel,
                                                  unwind_counter_scope='integrator lifetime since construction or explicit reset; not persisted or physical motion',
                                                  settling_unwind=self.integral.settling_unwind,
                                                  settling_unwind_active=(self.integral.settling_unwind
                                                                         and self._settling_integral_active
                                                                         and not self._tracking_active),
                                                  unwinding=tuple((self._tracking_active or (self.integral.settling_unwind
                                                                                            and self._settling_integral_active)) and value
                                                                  for value in self.integral.unwinding),
                                                  velocity_gated=self._tracking_active and self.integral.velocity_gated)
        return state

    def physical_teach_interrupted(self, generation):
        with self._command_lock:
            self._tracking_active = self._settling_damping_active = self._settling_integral_active = False
            self._last_velocity = (0.,)*6
            self._hold_reference = None
            self._hold_reference_revision += 1
            self._hold_reference_context = dict(action='physical_teach_interrupted', generation=generation,
                                                captured_unix=time.time())
            self.integral.reset()
            if self.velocity_guard_available:
                self.configure_velocity_guard(None)
            if hasattr(self.feedforward, 'reset_friction_rise'):
                self.feedforward.reset_friction_rise()
            self._queue_checkpoint()
            self._checkpoint()

    def resume_physical_teach(self):
        with self._command_lock:
            # Resolve the prior service before recovery; a late response must not
            # leave software bookkeeping half-recovered after the native handoff.
            self._firmware_transport.clear_completed_request()
            sample = self.receiver.sample()
            sample.validate()
            # Validate the new mapping before any mode request; retain its existing bound.
            mapping = CoordinateMapper(tuple(m-q for m,q in zip(sample.motor, sample.joints)),
                                       **self._mapping_options)
            self.raw.resume_physical_teach()
            sample = self.receiver.sample()
            sample.validate()
            mapping = CoordinateMapper(tuple(m-q for m,q in zip(sample.motor, sample.joints)),
                                       **self._mapping_options)
            self.mapper = mapping
            self.integral.reset()
            self._hold_reference = None
            self._actuator = list(self.raw.initial_target)
            self._nominal = list(mapping.to_joints(self._actuator))
            self._last_velocity = (0.,)*6
            self._freeze_until = time.monotonic()+6.
            self._firmware_phase, self._firmware_error = 'mit', None
            self._observer_frozen = True
            self._mapping_active = (False,)*6
            self._holding = False
            if getattr(self.feedforward, 'dynamics', None):
                self.feedforward.dynamics.reset()
            self._queue_checkpoint()
            self._checkpoint()
            return list(self._nominal)

    def command_freedrive(self):
        with self._command_lock:
            if self._hold_reference is not None:
                raise RuntimeError('Clear the local hold reference before freedrive')
            if self._holding:
                raise RuntimeError('Hardware hold handoff is in progress')
            sample = self.receiver.sample()
            sample.validate()
            if self._reconstruction:
                sample = self._reconstruction.correct(sample, self.mapper.offset)
            self.raw.kd = list(self._hold_kd)
            self.raw.command_freedrive(sample.motor)
            self._nominal, self._actuator = list(sample.joints), list(sample.motor)
            self._last_velocity = (0.,)*6
            # Rebase the coordinate map for a consistent restart checkpoint.
            # Old integral corrections must not pull toward the pre-drag pose.
            self.mapper = CoordinateMapper(tuple(m-q for m,q in zip(sample.motor, sample.joints)), **self._mapping_options)
            self.integral.bias = (0.,)*6
            self._queue_checkpoint()
            return list(sample.joints)

    def exit_freedrive(self):
        return self.capture_hold_position()

    def capture_hold_position(self):
        with self._command_lock:
            sample = self.receiver.sample()
            sample.validate()
            if self._reconstruction:
                sample = self._reconstruction.correct(sample, self.mapper.offset)
            self.mapper = CoordinateMapper(tuple(m-q for m,q in zip(sample.motor, sample.joints)), **self._mapping_options)
            self.integral.reset()
            self._freeze_until = time.monotonic()+6.
            self._last_velocity = (0.,)*6
            self._nominal, self._actuator = list(sample.joints), list(sample.motor)
            self.raw.kd = list(self._hold_kd)
            self.raw.command(sample.motor, [0.]*6, torque=[0.]*6)
            if getattr(self.feedforward, 'dynamics', None):
                self.feedforward.dynamics.reset()
            self._queue_checkpoint()
            return list(sample.joints)

    def enable(self, enabled):
        if enabled and self._firmware_phase != 'mit':
            raise RuntimeError('Explicit firmware recovery required before enable')
        if enabled:
            self._firmware_transport.clear_completed_request()
        state = self.raw.read()
        if enabled and state['enabled'] and state['command_ready']:
            return
        if enabled and self._hold_reference is not None:
            self.raw.require_disabled_tuning()
            self._reset_disabled_hold_reference()
        if enabled:
            sample = self.receiver.sample()
            sample.validate()
            self.mapper = CoordinateMapper(tuple(m-q for m, q in zip(sample.motor, sample.joints)), **self._mapping_options)
            self.integral.bias = (0.,)*6
            self._freeze_until = time.monotonic()+6.
            # The controller chose this same public joint snapshot before enable.
            target = self.mapper.to_motor(state['positions'])
            self.raw.enable(True, hold_target=target)
            self._nominal, self._actuator = list(state['positions']), list(target)
            self._queue_checkpoint()
        else:
            self.raw.enable(False)
            if self._hold_reference is not None:
                self.raw.require_disabled_tuning()
                self._reset_disabled_hold_reference()
            self._firmware_phase = 'mit'  # Explicitly confirmed power-off; next enable captures a new target.
            self._firmware_error = None

    def _reset_disabled_hold_reference(self):
        self._hold_reference = None
        self._hold_reference_revision += 1
        self._hold_reference_context = dict(action='confirmed_disabled_clear', captured_unix=time.time())
        self._nominal = list(self.mapper.to_joints([a-b for a,b in zip(self._actuator, self.integral.bias)]))
        self._queue_checkpoint()

    def hold(self):
        if self.raw.read().get('physical_teach', {}).get('pending'):
            return
        if self._firmware_phase != 'mit':
            raise RuntimeError('Return explicitly to MIT before closing the API; native joint hold remains active')
        if self.retain_native_pair_on_close():
            return
        # Raw backend owns the actuator hold; never apply the offset twice.
        # The controller's keepalive thread is still running during handoff.
        # Freeze observers/integrators first; both publishers must send the same
        # actuator target even when the public target has a residual error.
        with self._command_lock:
            self._holding = True
            braking = any(self.settling_brake.last['torque']) or any(getattr(self,'_hold_probe_torque',()))
            self._hold_probe_torque = [0.]*6
            self.settling_brake.reset('hold handoff')
            if braking:
                # Clear dynamic effort before potentially slow checkpoint I/O.
                self.raw.command(self._actuator, [0.]*6, torque=[0.]*6)
            self._observer_frozen = True
            self._mapping_active = (False,)*6
            self._queue_checkpoint()
        try:
            self._checkpoint()
        except OSError as exc:
            self._checkpoint_error = str(exc)
        if not self.raw.read()['enabled']:
            self.raw.kd = list(self._hold_kd)
        while max(abs(a-b) for a, b in zip(self.raw.kd, self._hold_kd)) > 1e-10:
            with self._command_lock:
                self._ramp_damping(self._hold_kd, .005)
                self.raw.command(self._actuator, [0.]*6, torque=[0.]*6)
            time.sleep(.005)
        # A failed handoff may still have started another hold owner. Continue
        # the identical frozen keepalive until handoff can be retried.
        self.raw.hold()

    def firmware_session(self):
        pending = self._firmware_transport.pending
        return dict(phase=self._firmware_phase, error=self._firmware_error,
                    pending_mode=self._firmware_transport.pending_mode,
                    request_unresolved=bool(pending is not None and not pending.done()),
                    target=list(self._nominal), speed_percent=self._firmware_speed,
                    max_step_rad=.003, max_excursion_rad=.03)

    def firmware_available(self):
        if not callable(getattr(self.raw, 'firmware_snapshot', None)):
            return False
        try:
            state = self.raw.firmware_snapshot()
            driver = state['extra']['driver']
            return (driver.get('can_tx_confirmation', {}).get('supported') is True
                    and type(driver.get('mit_target_revision')) is int)
        except (KeyError, RuntimeError):
            return False

    def _stationary_encoder_sample(self):
        sample = self.receiver.sample()
        sample.validate()
        state, _, _, q, _ = self._firmware_transport.stationary(recovery=True)
        if (max(map(abs, sample.velocity)) > .01
                or max(abs(a-b) for a, b in zip(sample.joints, q)) > .001):
            raise RuntimeError('Fresh stationary coherent motor/output feedback required')
        return sample

    def switch_firmware_mode(self, mode):
        if self._hold_reference is not None:
            raise RuntimeError('Clear the local hold reference before firmware handoff')
        if mode not in ('joint_stream', 'hold', 'mit'):
            raise ValueError('Experimental mode must be joint_stream, hold or mit')
        with self._command_lock:
            if self._holding:
                raise RuntimeError('API hold handoff is already in progress')
            if mode == 'joint_stream' and self._firmware_phase != 'mit':
                raise RuntimeError('Return to MIT before starting another experiment')
            if mode == 'mit' and self._firmware_phase == 'mit':
                return list(self._nominal)  # Never send same-mode MIT release.
            if mode == 'hold' and self._firmware_phase == 'mit':
                return list(self._nominal)
            sample = self._stationary_encoder_sample() if mode != 'hold' else None
            self._tracking_active = False
            self._last_velocity = (0.,)*6
            self._observer_frozen = True
            self._mapping_active = (False,)*6
            self._firmware_phase = {'joint_stream':'entering', 'hold':'held', 'mit':'returning'}[mode]
            try:
                if mode == 'joint_stream':
                    self._nominal = self._firmware_transport.enter(self._actuator)
                    self._firmware_anchor = tuple(self._nominal)
                    self._firmware_phase = 'joint_stream'
                elif mode == 'hold':
                    self._nominal = self._firmware_transport.hold()
                else:
                    actuator = self._firmware_transport.restore(sample.motor)
                    self.mapper = CoordinateMapper(tuple(m-q for m, q in zip(sample.motor, sample.joints)),
                                                   **self._mapping_options)
                    self.integral.reset()
                    self._actuator = list(actuator)
                    self._nominal = list(self.mapper.to_joints(actuator))
                    self._freeze_until = time.monotonic() + 6.
                    if getattr(self.feedforward, 'dynamics', None):
                        self.feedforward.dynamics.reset()
                    self._queue_checkpoint()
                    self._firmware_phase = 'mit'
                self._firmware_error = None
                return list(self._nominal)
            except Exception as exc:
                self._firmware_phase, self._firmware_error = 'fault', str(exc)
                raise

    def firmware_target(self, target, speed_percent=1):
        with self._command_lock:
            if self._firmware_phase != 'joint_stream':
                raise RuntimeError('A ready firmware experiment is required')
            target = _six(target)
            if (max(abs(a-b) for a, b in zip(target, self._nominal)) > .003
                    or max(abs(a-b) for a, b in zip(target, self._firmware_anchor)) > .03):
                raise ValueError('Firmware probe exceeds step or total excursion bound')
            self._firmware_transport.send(target, speed_percent)
            self._nominal, self._firmware_speed = list(target), speed_percent
            return list(self._nominal)

    def firmware_tick(self):
        with self._command_lock:
            if self._firmware_phase == 'joint_stream':
                try:
                    self._firmware_transport.send(self._nominal, self._firmware_speed)
                except Exception as exc:
                    self._firmware_phase, self._firmware_error = 'fault', str(exc)
                    raise
            return list(self._nominal)

    def close(self):
        self._done.set()
        if self._thread:
            self._thread.join(timeout=.5)
        try:
            self._checkpoint()
        finally:
            self.receiver.close()
            try:
                close = getattr(self.feedforward, 'close', None)
                if close:
                    close()
            finally:
                self.raw.close()
