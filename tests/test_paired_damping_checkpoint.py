"""Pure damping checkpoint identity and bounded worker transport."""
import copy

import pytest

from piper_control.backends.load_preserving_stiffness import encode_supported_hold
from piper_control.backends.paired_hold_checkpoint import (
    prepare_damping_checkpoint_set, validate_checkpoint_set, identify_pair, reconcile_checkpoint,
)
from piper_control.backends.paired_hold_worker import prepare_damping_checkpoint_set_isolated
from test_paired_hold_checkpoint import original, identity, retained, TRANSACTION, IDENTITY


def inputs():
    args, checkpoint = original()
    del args['target_kp']
    args['kp'][3] = 25.; args['kd'][3] = .3
    args['target_kd'] = list(args['kd']); args['target_kd'][3] = .9
    args['reference_frames'] = encode_supported_hold(args['kp'], args['kd'], args['actuator'], args['gravity'])
    args['candidate_limit'] = 201
    return args, checkpoint


@pytest.fixture(scope='module')
def record():
    args, checkpoint = inputs()
    return prepare_damping_checkpoint_set(args, checkpoint, IDENTITY, TRANSACTION, integral_limit=.03)


def test_all_logical_gain_pairs_are_unambiguous_even_when_wire_position_is_unchanged(record):
    assert validate_checkpoint_set(record) is record
    before = record['checkpoint_before']
    for i, row in enumerate(record['candidates']):
        assert identify_pair(record, *retained(row)) == i
        assert row['kp'] == record['inputs']['kp']
        saved = row['checkpoint']
        for key in ('nominal_target', 'offset', 'tracking_bias'):
            assert saved[key] == before[key]
        assert saved['hold_reference']['output_origin'] == before['hold_reference']['output_origin']
        assert saved['hold_reference_revision'] == before['hold_reference_revision'] + i
        if i:
            assert saved['hold_reference_context']['paired_damping']['candidate_index'] == i
    assert record['candidates'][-1]['checkpoint']['actuator_target'] != before['actuator_target']


@pytest.mark.parametrize('saved_index,native_index', [(0, 200), (200, 0), (70, 160), (160, 70)])
def test_readonly_restart_selects_actual_damping_and_position_pair(record, saved_index, native_index):
    selected, index = reconcile_checkpoint(record, record['candidates'][saved_index]['checkpoint'],
                                            *retained(record['candidates'][native_index]), identity(record))
    assert index == native_index and selected == record['candidates'][native_index]['checkpoint']


def test_cross_paired_endpoint_is_rejected(record):
    kp, kd, _ = retained(record['candidates'][-1])
    with pytest.raises(ValueError):
        identify_pair(record, kp, kd, record['checkpoint_before']['actuator_target'])


@pytest.mark.parametrize('fault', ['version', 'omitted', 'extra', 'fixed_gain', 'reference'])
def test_complete_set_is_recomputed_before_recovery(record, fault):
    bad = copy.deepcopy(record)
    if fault == 'version': bad['version'] = 1
    elif fault == 'omitted': bad['candidates'].pop(60)
    elif fault == 'extra': bad['inputs']['target_kp'] = bad['inputs']['kp']
    elif fault == 'fixed_gain': bad['candidates'][60]['kp'][3] += .1
    else: bad['candidates'][60]['checkpoint']['hold_reference']['output_origin'][3] += .001
    with pytest.raises((KeyError, ValueError)):
        validate_checkpoint_set(bad)


def test_isolated_worker_preserves_explicit_operation_and_complete_candidates(record):
    args, checkpoint = inputs()
    actual = prepare_damping_checkpoint_set_isolated(args, checkpoint, IDENTITY, TRANSACTION, integral_limit=.03)
    assert actual == record
