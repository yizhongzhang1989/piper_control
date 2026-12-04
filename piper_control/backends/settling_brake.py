"""Optional bounded effort opposing fresh motor motion at a stationary reference.

This is sampled velocity feedback, not a change to native MIT gains. Its power
is non-positive relative to the measured sample; sensor/command delay means this
is not a proof of physical passivity or stability. Defaults preserve old output.
"""
import math

from .motor_feedback import _six


class SettlingBrake:
    def __init__(self, gains=(0.,)*6, limits=(.08,)*6, rate=1.):
        self.gains, self.limits = _six(gains), _six(limits)
        self.rate = float(rate)
        if (any(not 0 <= v <= 1 for v in self.gains)
                or any(not 0 < v <= .1 for v in self.limits)
                or not math.isfinite(self.rate) or not .1 <= self.rate <= 2.):
            raise ValueError('Invalid bounded settling brake configuration')
        self.reset()

    def reset(self, reason='inactive'):
        self.last = dict(torque=[0.]*6, active=False, reason=reason,
                         scope='computed additive effort; not measured or acknowledged torque')

    def evaluate(self, sample, reference_velocity, dt, *, active):
        reference = _six(reference_velocity)
        if not active or not any(self.gains):
            self.reset()
            return self.last['torque'][:]
        if max(map(abs, reference)) > 1e-6:
            self.reset('moving reference')
            return self.last['torque'][:]
        # A stale velocity must not become a retained open-loop force. Raising
        # enters the controller's existing fault/hold path; the native 0.2 s
        # command watchdog independently clears velocity and additive torque.
        sample.validate(timeout=.03)
        if not math.isfinite(dt) or not .0001 <= dt <= .02:
            self.reset('scheduler discontinuity')
            return self.last['torque'][:]
        result = []
        for gain, limit, velocity, previous in zip(
                self.gains, self.limits, sample.velocity, self.last['torque']):
            if gain == 0 or abs(velocity) <= .002:
                result.append(0.)
                continue
            # Limit magnitude growth. Release immediately on falling velocity
            # or reversal; never slew through effort in the new motion direction.
            retained = abs(previous) if previous*velocity < 0 else 0.
            magnitude = min(limit, gain*(abs(velocity)-.002), retained+self.rate*dt)
            result.append(-math.copysign(magnitude, velocity))
        self.last = dict(torque=result, active=True, reason='stationary reference',
                         sample_age_s=sample.age,
                         measured_power_w=sum(t*v for t, v in zip(result, sample.velocity)),
                         scope='computed additive effort; not measured or acknowledged torque')
        return result[:]
