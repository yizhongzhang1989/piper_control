"""Latch one signed raw-position crossing for an external observation consumer.

This module has no device access, threads, clocks or control commands. A crossing
is an observation, not a stop acknowledgement or physical displacement proof.
"""
from dataclasses import asdict, dataclass
import math
from numbers import Real


def _finite(value, name):
    if isinstance(value, bool) or not isinstance(value, Real) or not math.isfinite(value):
        raise ValueError(f'{name} must be a finite real number')
    return float(value)


@dataclass(frozen=True)
class DisplacementObservation:
    axis_index: int
    origin_rad: float
    threshold_rad: float
    position_rad: float
    delta_rad: float
    received_monotonic: float
    kernel_unix: float

    def as_dict(self):
        return asdict(self)


class DisplacementObservationLatch:
    """Report the first strict crossing of a signed threshold on one Piper axis.

    ``observe`` returns the event exactly once so a receiver can publish promptly
    without publishing on every frame. ``event`` retains it even if position
    returns before the consumer polls. Times are supplied by the receiver, in
    separate clock domains; they are not exposure times. There is no reset or
    implicit rearming: a new finite observation requires a new instance.

    The caller still owns frame freshness, bounds, publication and control. This
    class neither schedules publication nor promises a notification deadline.
    """

    def __init__(self, axis_index, origin_rad, threshold_rad):
        if type(axis_index) is not int or not 0 <= axis_index < 6:
            raise ValueError('axis_index must be an integer from 0 through 5')
        self._axis_index = axis_index
        self._origin_rad = _finite(origin_rad, 'origin_rad')
        self._threshold_rad = _finite(threshold_rad, 'threshold_rad')
        if self.threshold_rad == 0:
            raise ValueError('threshold_rad must be nonzero')
        self._last_received = None
        self._event = None

    @property
    def event(self):
        return self._event

    @property
    def axis_index(self):
        return self._axis_index

    @property
    def origin_rad(self):
        return self._origin_rad

    @property
    def threshold_rad(self):
        return self._threshold_rad

    def observe(self, axis_index, position_rad, *, received_monotonic, kernel_unix):
        if type(axis_index) is not int or not 0 <= axis_index < 6:
            raise ValueError('axis_index must be an integer from 0 through 5')
        if axis_index != self.axis_index:
            return None
        position = _finite(position_rad, 'position_rad')
        received = _finite(received_monotonic, 'received_monotonic')
        kernel = _finite(kernel_unix, 'kernel_unix')
        if self._last_received is not None and received <= self._last_received:
            raise ValueError('selected-axis receive times must strictly increase')
        self._last_received = received
        if self._event is not None:
            return None
        delta = position - self.origin_rad
        crossed = delta > self.threshold_rad if self.threshold_rad > 0 else delta < self.threshold_rad
        if not crossed:
            return None
        self._event = DisplacementObservation(
            self.axis_index, self.origin_rad, self.threshold_rad,
            position, delta, received, kernel,
        )
        return self._event
