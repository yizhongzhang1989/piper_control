"""Crash boundaries for paired commands; no robot or ROS objects are created."""
import copy
import json

import pytest

from piper_control.backends.hold_reference import HoldReference
from piper_control.backends.paired_hold_checkpoint import (
    prepare_checkpoint_set, validate_checkpoint_set, identify_pair, reconcile_checkpoint,
)
from test_declared_holding_damping import IDENTITY
from test_load_preserving_stiffness import basis


TRANSACTION = '12345678-1234-5678-1234-567812345678'


def original():
    args = basis()
    # Preserve a failed nominal goal separately from the captured output origin.
    output = list(args['actuator']); output[2] -= .06
    nominal = list(output); nominal[2] -= .004
    origin = list(args['actuator']); origin[2] += .004
    reference = HoldReference(output_origin=output, actuator_origin=origin,
                              mapping_origin=[0.]*6, integral_origin=[0.]*6)
    checkpoint = dict(version=1, namespace='/pair_test', can_port='fake_pair', boot_id='test_boot',
                      offset=[0.]*6, tracking_bias=[0.]*6, nominal_target=nominal,
                      actuator_target=args['actuator'], hold_reference=reference.to_dict(),
                      hold_reference_revision=26,
                      hold_reference_context=dict(action='capture', native_identity=IDENTITY))
    return args, checkpoint


@pytest.fixture(scope='module')
def record():
    args, checkpoint = original()
    return prepare_checkpoint_set(args, checkpoint, IDENTITY, TRANSACTION, integral_limit=.03)


def identity(record):
    return {key:record['checkpoint_before'][key] for key in ('version','namespace','can_port','boot_id')}


def retained(row):
    return row['kp'], row['kd'], row['checkpoint']['actuator_target']


def test_all_pairs_preserve_failed_goal_mapping_integral_and_output_origin(record):
    before = record['checkpoint_before']
    assert validate_checkpoint_set(json.loads(json.dumps(record))) == record
    assert record['candidates'][0]['checkpoint'] == before
    assert record['candidates'][-1]['checkpoint']['actuator_target'] != before['actuator_target']
    for index, row in enumerate(record['candidates']):
        saved = row['checkpoint']
        for key in ('nominal_target', 'offset', 'tracking_bias'):
            assert saved[key] == before[key]
        for key in ('output_origin', 'mapping_origin', 'integral_origin', 'excursion_limit'):
            assert saved['hold_reference'][key] == before['hold_reference'][key]
        reference = HoldReference.from_dict(saved['hold_reference'])
        assert reference.apply(saved['nominal_target'], saved['offset'], saved['tracking_bias']) == pytest.approx(saved['actuator_target'], abs=1e-12)
        assert saved['hold_reference_revision'] == before['hold_reference_revision']+index
        assert identify_pair(record, *retained(row)) == index
        assert not record['physical_precision_verified']


@pytest.mark.parametrize('saved_index,native_index', [(0,0), (0,1), (1,0), (0,200), (200,0), (125,126), (126,125), (200,200)])
def test_restart_chooses_actual_pair_before_or_after_either_checkpoint_boundary(record,saved_index,native_index):
    previous = copy.deepcopy(record)
    saved = record['candidates'][saved_index]['checkpoint']
    result,index = reconcile_checkpoint(record,saved,*retained(record['candidates'][native_index]),identity(record))
    assert index == native_index and result == record['candidates'][native_index]['checkpoint']
    assert record == previous
    result['nominal_target'][0] += 1
    assert record == previous


@pytest.mark.parametrize('fault',['cross_pair','unknown_kp','unknown_kd','unknown_actuator','nan','short','bool'])
def test_unknown_or_cross_paired_native_state_is_never_reconciled(record,fault):
    kp,kd,actuator = copy.deepcopy(retained(record['candidates'][-1]))
    if fault == 'cross_pair':actuator = record['checkpoint_before']['actuator_target']
    elif fault == 'unknown_kp':kp[0] += .1
    elif fault == 'unknown_kd':kd[0] += .1
    elif fault == 'unknown_actuator':actuator[0] += .001
    elif fault == 'nan':actuator[0] = float('nan')
    elif fault == 'short':actuator.pop()
    else:kp[0] = True
    with pytest.raises(ValueError):identify_pair(record,kp,kd,actuator)


@pytest.mark.parametrize('fault',['missing_pair','edited_pair','edited_reference','foreign_id','foreign_checkpoint','new_boot','extra_field','precision_flag'])
def test_corrupt_or_foreign_journal_does_not_replace_tracking_state(record,fault):
    altered = copy.deepcopy(record)
    saved = copy.deepcopy(record['checkpoint_before'])
    current_identity = identity(record)
    if fault == 'missing_pair':altered['candidates'].pop(20)
    elif fault == 'edited_pair':altered['candidates'][20]['kp'][2] += .0001
    elif fault == 'edited_reference':altered['candidates'][20]['checkpoint']['hold_reference']['output_origin'][0] += .001
    elif fault == 'foreign_id':altered['native_identity']['pid'] += 1
    elif fault == 'foreign_checkpoint':saved['hold_reference_context']['unrelated_transaction'] = True
    elif fault == 'new_boot':current_identity['boot_id'] = 'another_boot'
    elif fault == 'extra_field':altered['unused'] = 'not accepted'
    else:altered['physical_precision_verified'] = True
    before = copy.deepcopy(saved)
    with pytest.raises(ValueError):reconcile_checkpoint(altered,saved,*retained(record['candidates'][-1]),current_identity)
    assert saved == before


@pytest.mark.parametrize('fault',['no_reference','reconstruction','bad_revision','nan_limit','large_limit','different_keeper','nominal_edit','actuator_edit'])
def test_plan_requires_a_valid_existing_raw_reference(fault):
    args, saved = original(); keeper = dict(IDENTITY); limit = .03
    if fault == 'no_reference':saved['hold_reference'] = None
    elif fault == 'reconstruction':saved['zero_feedback'] = {}
    elif fault == 'bad_revision':saved['hold_reference_revision'] = True
    elif fault == 'nan_limit':limit = float('nan')
    elif fault == 'large_limit':limit = .031
    elif fault == 'different_keeper':keeper['pid'] += 1
    elif fault == 'nominal_edit':saved['nominal_target'][2] += .001
    else:args['actuator'] = list(args['actuator']);args['actuator'][2] += .001
    with pytest.raises((ValueError,TypeError)):
        prepare_checkpoint_set(args,saved,keeper,TRANSACTION,integral_limit=limit)
