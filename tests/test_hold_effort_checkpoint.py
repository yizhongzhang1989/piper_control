"""Pure finite recovery evidence, including publication/checkpoint ordering."""
import copy
import json

import pytest

from piper_control.backends.hold_effort_checkpoint import prepare_effort_checkpoint_set
from piper_control.backends.hold_reference import HoldReference
from piper_control.backends.paired_hold_checkpoint import (
    identify_pair, reconcile_checkpoint, validate_checkpoint_set,
)
from test_declared_holding_damping import IDENTITY
from test_hold_effort_reduction import basis


TRANSACTION = '12345678-1234-5678-1234-567812345678'


def original(joint=1):
    args = basis(joint)
    axis = joint - 1
    output = list(args['actuator'])
    output[axis] -= .06
    nominal = output[:]
    nominal[axis] -= .004
    anchor = args['actuator'][:]
    anchor[axis] += .004
    reference = HoldReference(output_origin=output, actuator_origin=anchor,
                              mapping_origin=[0.] * 6, integral_origin=[0.] * 6)
    checkpoint = dict(version=1, namespace='/effort_test', can_port='fake_effort', boot_id='test_boot',
                      offset=[0.] * 6, tracking_bias=[0.] * 6, nominal_target=nominal,
                      actuator_target=args['actuator'], hold_reference=reference.to_dict(),
                      hold_reference_revision=30,
                      hold_reference_context=dict(action='capture', native_identity=IDENTITY))
    return args, checkpoint


@pytest.fixture(scope='module', params=[1, 2])
def record(request):
    args, checkpoint = original(request.param)
    return prepare_effort_checkpoint_set(args, checkpoint, IDENTITY, TRANSACTION, integral_limit=.03)


def retained(row):
    return row['kp'], row['kd'], row['checkpoint']['actuator_target']


def identity(record):
    return {key: record['checkpoint_before'][key] for key in ('version', 'namespace', 'can_port', 'boot_id')}


def test_unique_references_preserve_every_failed_goal_and_measurement_coordinate(record):
    assert validate_checkpoint_set(json.loads(json.dumps(record))) == record
    before = record['checkpoint_before']
    assert len(record['protocol_plan']['candidates']) == 201
    assert 2 <= len(record['candidates']) < 201
    references = [tuple(row['checkpoint']['actuator_target']) for row in record['candidates']]
    assert len(references) == len(set(references))
    assert record['candidates'][0]['checkpoint'] == before
    for index, row in enumerate(record['candidates']):
        saved = row['checkpoint']
        assert row['kp'] == record['inputs']['kp'] and row['kd'] == record['inputs']['kd']
        for key in ('nominal_target', 'offset', 'tracking_bias'):
            assert saved[key] == before[key]
        for key in ('output_origin', 'mapping_origin', 'integral_origin', 'excursion_limit'):
            assert saved['hold_reference'][key] == before['hold_reference'][key]
        reference = HoldReference.from_dict(saved['hold_reference'])
        assert reference.apply(saved['nominal_target'], saved['offset'], saved['tracking_bias']) == pytest.approx(saved['actuator_target'], abs=1e-12)
        assert saved['hold_reference_revision'] == before['hold_reference_revision'] + index
        assert identify_pair(record, *retained(row)) == index
    assert record['candidates'][-1]['time_s'] == record['inputs']['duration_s']
    assert not record['physical_stopping_verified'] and not record['physical_precision_verified']


@pytest.mark.parametrize('saved_position,native_position', [(0, 0), (0, 1), (1, 0), (0, -1), (-1, 0), (-1, -1)])
def test_crash_reconciliation_uses_native_retention_on_both_sides_of_checkpoint(record, saved_position, native_position):
    original_record = copy.deepcopy(record)
    saved = record['candidates'][saved_position]['checkpoint']
    wanted = record['candidates'][native_position]
    result, index = reconcile_checkpoint(record, saved, *retained(wanted), identity(record))
    assert result == wanted['checkpoint']
    assert record['candidates'][index] == wanted
    assert record == original_record
    result['nominal_target'][0] += 1
    assert record == original_record


@pytest.mark.parametrize('fault', ['plan_byte', 'missing_pair', 'duplicate_pair', 'edited_goal',
                                  'edited_time', 'native_identity', 'precision_flag', 'extra_field'])
def test_corrupt_recovery_records_are_not_accepted(record, fault):
    altered = copy.deepcopy(record)
    if fault == 'plan_byte': altered['protocol_plan']['candidates'][70]['frames'][0]['data'][1] ^= 1
    elif fault == 'missing_pair': altered['candidates'].pop(1)
    elif fault == 'duplicate_pair': altered['candidates'].insert(1, copy.deepcopy(altered['candidates'][0]))
    elif fault == 'edited_goal': altered['candidates'][1]['checkpoint']['nominal_target'][0] += .001
    elif fault == 'edited_time': altered['candidates'][-1]['time_s'] = 1.
    elif fault == 'native_identity': altered['native_identity']['pid'] += 1
    elif fault == 'precision_flag': altered['physical_stopping_verified'] = True
    else: altered['unrecognized'] = True
    with pytest.raises(ValueError):
        validate_checkpoint_set(altered)


@pytest.mark.parametrize('fault', ['gain', 'other_reference', 'between_references', 'nan', 'bool'])
def test_native_state_outside_the_saved_set_cannot_be_adopted(record, fault):
    kp, kd, actuator = copy.deepcopy(retained(record['candidates'][-1]))
    axis = record['inputs']['joint'] - 1
    if fault == 'gain': kp[axis] += .01
    elif fault == 'other_reference': actuator[(axis + 1) % 6] += .001
    elif fault == 'between_references':
        actuator[axis] = (actuator[axis] + record['candidates'][-2]['checkpoint']['actuator_target'][axis]) / 2
    elif fault == 'nan': actuator[axis] = float('nan')
    else: actuator[axis] = False
    with pytest.raises(ValueError):
        identify_pair(record, kp, kd, actuator)


def test_sub_lsb_proposal_has_no_recovery_transaction():
    args, checkpoint = original()
    from piper_control.backends.hold_gain_preflight import equivalent_effort
    force = equivalent_effort(args['reference_frames'], args['motor_positions'], [0.] * 6)[0]
    args['target_equivalent_nm'] = force - 1e-5
    with pytest.raises(ValueError, match='change native output'):
        prepare_effort_checkpoint_set(args, checkpoint, IDENTITY, TRANSACTION, integral_limit=.03)
