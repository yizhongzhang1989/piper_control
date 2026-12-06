"""A one-frame crossing must survive a slower consumer and position reversal."""
from dataclasses import FrozenInstanceError

import pytest

from piper_control.backends.displacement_observation import DisplacementObservationLatch


@pytest.mark.parametrize('direction', [-1, 1])
def test_crossing_is_published_once_and_survives_return(direction):
    latch = DisplacementObservationLatch(3, 0., direction * .0005)
    assert latch.observe(3, direction * .0005, received_monotonic=1., kernel_unix=1001.) is None
    event = latch.observe(3, direction * .001, received_monotonic=1.01, kernel_unix=1001.01)
    assert event.delta_rad == direction * .001
    assert event.threshold_rad == direction * .0005
    assert event.received_monotonic == 1.01
    assert event.kernel_unix == 1001.01
    # The consumer polls after the next packet has already returned to origin.
    assert latch.observe(3, 0., received_monotonic=1.02, kernel_unix=1001.02) is None
    assert latch.event is event
    assert latch.observe(3, direction * .002, received_monotonic=1.03, kernel_unix=1001.03) is None
    assert latch.event is event
    payload = event.as_dict()
    payload['delta_rad'] = 99.
    assert latch.event.delta_rad == direction * .001
    with pytest.raises(FrozenInstanceError):
        event.delta_rad = 99.


def test_other_axis_and_opposite_direction_do_not_trigger():
    latch = DisplacementObservationLatch(1, 1.2, .0005)
    assert latch.observe(3, 2., received_monotonic=1., kernel_unix=1001.) is None
    assert latch.observe(1, 1.199, received_monotonic=1., kernel_unix=1001.) is None
    assert latch.event is None


def test_configuration_cannot_be_rearmed_by_assigning_public_fields():
    latch = DisplacementObservationLatch(1, 1.2, .0005)
    for name, value in [('axis_index', 3), ('origin_rad', 0.), ('threshold_rad', -.001), ('event', None)]:
        with pytest.raises(AttributeError):
            setattr(latch, name, value)


@pytest.mark.parametrize('stamp', [1., .99])
def test_duplicate_or_reordered_selected_frame_rejected_without_event(stamp):
    latch = DisplacementObservationLatch(1, 0., .0005)
    latch.observe(1, 0., received_monotonic=1., kernel_unix=1001.)
    with pytest.raises(ValueError, match='strictly increase'):
        latch.observe(1, .001, received_monotonic=stamp, kernel_unix=1001.01)
    assert latch.event is None
    assert latch.observe(1, .001, received_monotonic=1.01, kernel_unix=1001.01) is not None


@pytest.mark.parametrize('args', [
    (True, 0., .001), (-1, 0., .001), (6, 0., .001),
    (1, float('nan'), .001), (1, 0., 0.), (1, 0., float('inf')),
])
def test_invalid_configuration(args):
    with pytest.raises(ValueError):
        DisplacementObservationLatch(*args)


@pytest.mark.parametrize('field', ['position_rad', 'received_monotonic', 'kernel_unix'])
def test_invalid_selected_sample_does_not_consume_timestamp(field):
    latch = DisplacementObservationLatch(1, 0., .0005)
    args = dict(position_rad=.001, received_monotonic=1., kernel_unix=1001.)
    args[field] = float('nan')
    with pytest.raises(ValueError):
        latch.observe(1, **args)
    assert latch.event is None
    assert latch.observe(1, .001, received_monotonic=1., kernel_unix=1001.) is not None
