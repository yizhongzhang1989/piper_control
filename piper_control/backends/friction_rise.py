"""Optional driving-friction rise limit; reductions and opposing effort are immediate."""
import math

from .motor_feedback import _six


def friction_rise_rates(values=None):
    values = (0.,)*6 if values is None else values
    if (not isinstance(values, (list, tuple)) or len(values) != 6
            or any(type(v) not in (int, float) or not math.isfinite(v)
                   or (v != 0 and not .01 <= v <= 4.) for v in values)):
        raise ValueError('Friction rise rate requires six zeros or values in 0.01..4 Nm/s')
    return tuple(map(float, values))


class FrictionRiseLimiter:
    """Never exceed the instantaneous gated request or retain effort at rest.

    A zero rate preserves legacy behavior. Direction/configuration changes start
    the selected axis from zero. A delayed tick earns at most 20 ms of rise;
    this is a command-shaping bound, not a physical force or stopping guarantee.
    """

    def __init__(self):
        self.reset()

    def reset(self):
        self.previous = (0.,)*6
        self.rates = (0.,)*6

    def evaluate(self, torques, desired, rates, dt):
        torques, desired = _six(torques), _six(desired)
        rates = friction_rise_rates(rates)
        if any(rates) and (type(dt) not in (int, float) or not math.isfinite(dt) or dt <= 0):
            raise ValueError('Friction rise timestep must be positive and finite')
        result, retained = [], []
        for i, (torque, velocity, rate) in enumerate(zip(torques, desired, rates)):
            driving = abs(velocity) > 1e-6 and torque*velocity > 0
            value = torque if abs(velocity) > 1e-6 else 0.
            if rate and driving:
                previous = self.previous[i] if rate == self.rates[i] and torque*self.previous[i] > 0 else 0.
                magnitude = min(abs(torque), abs(previous)+rate*min(dt, .02))
                value = math.copysign(magnitude, torque)
            result.append(value)
            retained.append(value if rate and driving else 0.)
        self.previous, self.rates = tuple(retained), rates
        return result
