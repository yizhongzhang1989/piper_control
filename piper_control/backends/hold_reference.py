"""An explicit local command reference captured from an unchanged actuator hold.

This changes neither measured coordinates nor the actuator command at capture.
It is a load/friction compensation hypothesis, not a completed motion or a tool
calibration. The controller must serialize capture with ownership and publication.
"""
from __future__ import annotations

import math

from .hold_gain_preflight import _six


class HoldReference:
    """Preserve an exact held command while expressing small moves from measured joints."""

    def __init__(self, *, output_origin, actuator_origin, mapping_origin, integral_origin,
                 excursion_limit=.15):
        self.output_origin = _six(output_origin)
        self.actuator_origin = _six(actuator_origin)
        self.mapping_origin = _six(mapping_origin)
        self.integral_origin = _six(integral_origin)
        if (type(excursion_limit) not in (int, float)
                or not math.isfinite(excursion_limit) or not .001 <= excursion_limit <= .15):
            raise ValueError('Hold reference excursion must be within .001..0.15 rad')
        self.excursion_limit = float(excursion_limit)
        self.compensation = tuple(a-q-m-b for a,q,m,b in zip(
            self.actuator_origin, self.output_origin, self.mapping_origin, self.integral_origin))
        if max(map(abs, self.compensation)) > .2:
            raise ValueError('Captured hold compensation exceeds 0.2 rad')

    def apply(self, positions, mapping, integral):
        q, offset, bias = map(_six, (positions, mapping, integral))
        delta = tuple(v-o for v,o in zip(q, self.output_origin))
        if max(map(abs, delta)) > self.excursion_limit + 1e-12:
            raise ValueError('Command exceeds the captured hold reference excursion')
        # Sum changes before adding the anchor: a zero change returns the exact
        # original actuator float, including near a native encoding boundary.
        return tuple(a + (d + (m-m0) + (b-b0)) for a,d,m,m0,b,b0 in zip(
            self.actuator_origin, delta, offset, self.mapping_origin, bias, self.integral_origin))

    def to_dict(self):
        return dict(version=1, output_origin=list(self.output_origin),
                    actuator_origin=list(self.actuator_origin), mapping_origin=list(self.mapping_origin),
                    integral_origin=list(self.integral_origin), excursion_limit=self.excursion_limit)

    @classmethod
    def from_dict(cls, value):
        expected = {'version', 'output_origin', 'actuator_origin', 'mapping_origin',
                    'integral_origin', 'excursion_limit'}
        if not isinstance(value, dict) or set(value) != expected or type(value['version']) is not int or value['version'] != 1:
            raise ValueError('Invalid captured hold reference checkpoint')
        return cls(**{k:v for k,v in value.items() if k != 'version'})
