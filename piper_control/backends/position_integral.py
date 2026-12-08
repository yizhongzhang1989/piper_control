"""Bounded slow position-error correction for residual load/friction bias."""
import copy
import math

from .motor_feedback import _six


class PositionIntegral:
    def __init__(self, gains=(0.,)*6, limit=.02, rate=.005, deadband=.001, bias=(0.,)*6,
                 max_velocity=None, motor_lead_limit=0., motor_lead_time=.5,
                 unwind_gains=(0.,)*6, unwind_rate=.05, unwind_lead_time=0., settling_unwind=False,
                 reference_unwind=False):
        if type(settling_unwind) is not bool:
            raise ValueError("settling_unwind must be boolean")
        self.settling_unwind = settling_unwind
        if type(reference_unwind) is not bool:
            raise ValueError("reference_unwind must be boolean")
        self.reference_unwind = reference_unwind
        self.gains, self.bias = _six(gains), _six(bias)
        self.limit, self.rate, self.deadband = map(float, (limit, rate, deadband))
        self.max_velocity = None if max_velocity is None else float(max_velocity)
        self.velocity_gated = False
        self.motor_lead_limit = float(motor_lead_limit)
        self.motor_lead_time = float(motor_lead_time)
        self.motor_lead = (0.,)*6
        self.unwind_gains = _six(unwind_gains)
        self.unwind_rate = float(unwind_rate)
        self.unwind_lead_time = float(unwind_lead_time)
        self.unwinding = (False,)*6
        self.unwind_updates = (0,)*6
        self.unwind_travel = (0.,)*6
        self._anchors = [None]*6
        if (any(not 0 <= k <= 2 for k in self.gains)
                or not 0 < self.limit <= .03 or not 0 < self.rate <= .01
                or not .0001 <= self.deadband <= .01
                or max(map(abs, self.bias)) > self.limit
                or (self.max_velocity is not None and not 0 < self.max_velocity <= .5)
                or not 0 <= self.motor_lead_limit <= .005
                or not .05 <= self.motor_lead_time <= 2.
                or any(not 0 <= k <= 1 for k in self.unwind_gains)
                or not .0001 <= self.unwind_rate <= .1
                or not 0 <= self.unwind_lead_time <= .1):
            raise ValueError('Invalid bounded position integral configuration')

    def advance(self, desired, measured, dt, velocity=None, motor=None, motor_velocity=None, *,
                integrate=True, retained_support=(0.,)*6):
        if type(integrate) is not bool:
            raise ValueError("integrate must be boolean")
        desired, measured = _six(desired), _six(measured)
        support = _six(retained_support)
        if max(map(abs, support)) > .2:
            raise ValueError('Retained support exceeds the hold reference bound')
        if not math.isfinite(dt) or dt <= 0:
            raise ValueError('Integral timestep must be positive and finite')
        dt = min(dt, .02)
        unwind_enabled = any(k > 0 and g > 0 for k, g in zip(self.unwind_gains, self.gains))
        if unwind_enabled:
            if velocity is None or motor_velocity is None:
                raise ValueError('Integral unwinding requires reference and measured motor velocity')
            velocity, motor_velocity = _six(velocity), _six(motor_velocity)
        if self.motor_lead_limit:
            if motor is None:
                raise ValueError('Motor lead requires motor position feedback')
            motor = _six(motor)
        if self.max_velocity is not None:
            if velocity is None:
                raise ValueError('Velocity-gated integral requires reference velocity')
            self.velocity_gated = max(map(abs, _six(velocity))) > self.max_velocity
            if self.velocity_gated:
                self._anchors = [None]*6
                self.motor_lead = (0.,)*6
                self.unwinding = (False,)*6
                return
        if self.motor_lead_limit:
            lead = []
            for j, (q, m) in enumerate(zip(measured, motor)):
                anchor = self._anchors[j]
                if anchor is None or abs(q-anchor[0]) > 1e-10:
                    value = 0.
                else:
                    value = (self.motor_lead[j]+m-anchor[1])*math.exp(-dt/self.motor_lead_time)
                self._anchors[j] = (q, m)
                lead.append(max(-self.motor_lead_limit, min(self.motor_lead_limit, value)))
            # Output-angle packets can remain unchanged after the motor moves.
            # Account for that motion only inside the slow integral; the public
            # feedback and completion measurements remain untouched. Every new
            # output value reanchors the estimate, and its excursion is bounded.
            # Decay prevents stale output or elastic motor movement from leaving
            # a permanent correction that hides an unresolved output error.
            self.motor_lead = tuple(lead)
            measured = tuple(q+d for q, d in zip(measured, lead))
        error = [a-b for a, b in zip(desired, measured)]
        # A deadband avoids chasing encoder resolution/static breakaway. Both
        # the correction and its rate are bounded, including after an outage.
        residual = [math.copysign(max(0., abs(e)-self.deadband), e) for e in error]
        step = self.rate*dt
        updated, unwinding = [], []
        for j, (b, k, e) in enumerate(zip(self.bias, self.gains, residual)):
            change = max(-step, min(step, k*e*dt)) if integrate else 0.
            active = False
            total = b + support[j] if self.reference_unwind else b
            if unwind_enabled and k > 0 and self.unwind_gains[j] > 0 and total != 0:
                # Opt-in reference release also sees compensation previously
                # transferred out of the residual integral. It changes only
                # this bounded residual, never the captured reference, mapping,
                # measurement, or a frozen axis. A counter-bias can therefore
                # release support even when the residual started at zero.
                sign = math.copysign(1., total)
                excess = max(0., sign*(motor_velocity[j]-velocity[j]))
                # Optional short look-ahead releases bias during breakaway
                # before the output crosses the target. It predicts only this
                # release condition, never a public position or goal result.
                crossing = sign*e < self.unwind_lead_time*excess
                if crossing and sign*motor_velocity[j] > 0 and excess > 0:
                    release = min(abs(total), self.unwind_rate*dt,
                                  self.unwind_gains[j]*excess*dt)
                    released = -sign*release
                    if self.reference_unwind and support[j] != 0:
                        released = max(-self.limit, min(self.limit, b+released))-b
                    if abs(released) > abs(change):
                        change = released
                        active = True
            updated.append(max(-self.limit, min(self.limit, b+change)))
            unwinding.append(active)
        # Publication can be slower than this loop. Retain counts and absolute
        # applied travel so a brief release is not hidden by the next inactive
        # sample. These diagnostics never feed back into the correction.
        self.unwind_updates = tuple(n+int(active) for n, active in zip(self.unwind_updates, unwinding))
        self.unwind_travel = tuple(total+(abs(after-before) if active else 0.)
                                   for total, before, after, active in zip(
                                       self.unwind_travel, self.bias, updated, unwinding))
        self.bias, self.unwinding = tuple(updated), tuple(unwinding)

    def reset(self):
        """Explicit coordinate handoff invalidates old bias and motor lead history."""
        self.bias = self.motor_lead = (0.,)*6
        self._anchors = [None]*6
        self.velocity_gated = False
        self.unwinding = (False,)*6
        self.unwind_updates = (0,)*6
        self.unwind_travel = (0.,)*6

    def recentered(self, axes):
        """Return a detached copy with selected residual state cleared.

        The caller must transfer the selected bias into a durable hold reference
        before adopting the returned copy. The current integrator is unchanged.
        """
        if (not isinstance(axes, (list, tuple)) or len(axes) != 6
                or any(type(value) is not bool for value in axes)):
            raise ValueError('Integral recenter axes require six booleans')
        result = copy.deepcopy(self)
        result.bias = tuple(0. if selected else value for selected, value in zip(axes, self.bias))
        result.motor_lead = tuple(0. if selected else value for selected, value in zip(axes, self.motor_lead))
        result._anchors = [None if selected else value for selected, value in zip(axes, self._anchors)]
        result.unwinding = tuple(False if selected else value for selected, value in zip(axes, self.unwinding))
        return result

    def apply(self, positions):
        return tuple(q+b for q, b in zip(_six(positions), self.bias))
