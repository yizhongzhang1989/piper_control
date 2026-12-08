"""Pure reference arithmetic; no devices, sockets or physical accuracy claims."""
import copy
import math

import pytest

from piper_control.backends.hold_reference import HoldReference


def reference():
    return HoldReference(output_origin=[.1, 1.4, -.9, 1.1, -.02, .13],
                         actuator_origin=[.11, 1.52, -.95, 1.15, -.03, .15],
                         mapping_origin=[.001, .002, -.008, .003, 0., -.001],
                         integral_origin=[-.02, 0., .01, .03, 0., 0.])


def test_capture_round_trip_retains_exact_actuator_target_and_small_displacements():
    r = reference()
    loaded = HoldReference.from_dict(r.to_dict())
    for candidate in (r, loaded):
        assert candidate.apply(candidate.output_origin, candidate.mapping_origin,
                               candidate.integral_origin) == candidate.actuator_origin
        q = list(candidate.output_origin)
        q[1] += .002
        result = candidate.apply(q, candidate.mapping_origin, candidate.integral_origin)
        assert result[1] == candidate.actuator_origin[1] + (q[1]-candidate.output_origin[1])
        assert result[:1] + result[2:] == candidate.actuator_origin[:1] + candidate.actuator_origin[2:]


def test_integral_and_mapping_changes_are_explicit_and_never_reanchor_measurements():
    r = reference()
    before = copy.deepcopy(r.to_dict())
    mapping, integral = list(r.mapping_origin), list(r.integral_origin)
    mapping[0] += .0005
    integral[2] -= .001
    result = r.apply(r.output_origin, mapping, integral)
    assert result[0] == pytest.approx(r.actuator_origin[0] + .0005)
    assert result[2] == pytest.approx(r.actuator_origin[2] - .001)
    assert r.to_dict() == before
    outside = list(r.output_origin)
    outside[3] += .151
    with pytest.raises(ValueError, match='excursion'):
        r.apply(outside, mapping, integral)


@pytest.mark.parametrize('bad', [True, math.nan, math.inf, 0., .151])
def test_invalid_excursion_and_unbounded_compensation_are_rejected(bad):
    value = reference().to_dict()
    value['excursion_limit'] = bad
    with pytest.raises(ValueError, match='excursion'):
        HoldReference.from_dict(value)
    value = reference().to_dict()
    value['actuator_origin'][0] += .3
    with pytest.raises(ValueError, match='compensation'):
        HoldReference.from_dict(value)


@pytest.mark.parametrize('key,value', [('version', True), ('unexpected', 1), ('output_origin', [0.]*5)])
def test_malformed_checkpoint_does_not_restore(key, value):
    record = reference().to_dict()
    record[key] = value
    with pytest.raises((ValueError, TypeError)):
        HoldReference.from_dict(record)


@pytest.mark.parametrize('bad', [True, '0.1', math.nan, math.inf])
def test_reference_checkpoint_does_not_coerce_non_numeric_or_non_finite_coordinates(bad):
    record = reference().to_dict()
    record['output_origin'][0] = bad
    with pytest.raises(ValueError, match='finite numeric'):
        HoldReference.from_dict(record)
