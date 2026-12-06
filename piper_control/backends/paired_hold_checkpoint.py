"""Finite stiffness/reference checkpoint sets and read-only crash reconciliation.

No command is published here. A caller must durably record the entire command
set before sending a pair. Native retained position AND gains select the saved
candidate after a crash; neither the last requested index nor a checkpoint alone
proves which command reached the native keeper.
"""
from __future__ import annotations

import copy
import math
import uuid

from .hold_gain_preflight import _six
from .hold_reference import HoldReference
from .load_preserving_stiffness import plan_load_preserving_stiffness
from .retained_gain_observation import validate_native_identity


CHECKPOINT_KEYS = frozenset((
    'version', 'namespace', 'can_port', 'boot_id', 'offset', 'tracking_bias',
    'nominal_target', 'actuator_target', 'hold_reference',
    'hold_reference_revision', 'hold_reference_context',
))


def _validate_checkpoint(value):
    if not isinstance(value, dict) or set(value) != CHECKPOINT_KEYS:
        raise ValueError('Paired hold requires a complete raw-feedback checkpoint')
    if type(value['version']) is not int or value['version'] != 1:
        raise ValueError('Unsupported tracking checkpoint version')
    for key in ('namespace', 'can_port', 'boot_id'):
        if not isinstance(value[key], str) or not value[key]:
            raise ValueError('Tracking checkpoint identity is incomplete')
    for key in ('offset', 'tracking_bias', 'nominal_target', 'actuator_target'):
        _six(value[key])
    revision = value['hold_reference_revision']
    if type(revision) is not int or revision < 1:
        raise ValueError('Paired hold requires an existing reference revision')
    context = value['hold_reference_context']
    if not isinstance(context, dict) or context.get('action') != 'capture':
        raise ValueError('Paired hold requires a captured reference context')
    validate_native_identity(context['native_identity'])
    reference = HoldReference.from_dict(value['hold_reference'])
    target = reference.apply(value['nominal_target'], value['offset'], value['tracking_bias'])
    if max(abs(a-b) for a,b in zip(target, value['actuator_target'])) > 1e-12:
        raise ValueError('Tracking checkpoint does not reproduce its actuator target')
    return reference


def prepare_checkpoint_set(inputs, checkpoint, native_identity, transaction_id, *, integral_limit):
    """Create every recoverable pair, preserving nominal/measurement coordinates.

    A reference revision records each requested pair even when wire quantization
    leaves its actuator position unchanged. This does not recapture measured
    joints, recenter the integral, mark a goal reached, or verify physical force.
    """
    return _prepare_gain_checkpoint_set(inputs, checkpoint, native_identity, transaction_id,
                                        integral_limit=integral_limit, damping=False)


def prepare_damping_checkpoint_set(inputs, checkpoint, native_identity, transaction_id, *, integral_limit):
    """Version 3: fixed stiffness and paired damping/reference candidates."""
    return _prepare_gain_checkpoint_set(inputs, checkpoint, native_identity, transaction_id,
                                        integral_limit=integral_limit, damping=True)


def _prepare_gain_checkpoint_set(inputs, checkpoint, native_identity, transaction_id, *, integral_limit, damping):
    uuid.UUID(transaction_id)
    validate_native_identity(native_identity)
    inputs = copy.deepcopy(inputs)
    target_key = 'target_kd' if damping else 'target_kp'
    if damping and set(inputs) - {'kp', 'kd', 'actuator', 'gravity', 'motor_positions',
                                  'reference_frames', 'target_kd', 'duration_s', 'candidate_limit'}:
        raise ValueError('Unknown paired damping input')
    for key in ('kp', 'kd', 'actuator', 'gravity', 'motor_positions', target_key):
        inputs[key] = list(_six(inputs[key]))
    inputs['reference_frames'] = [dict(can_id=f['can_id'], data=list(f['data']))
                                  for f in inputs['reference_frames']]
    inputs.setdefault('duration_s', 4.)
    original = _validate_checkpoint(checkpoint)
    if checkpoint['hold_reference_context']['native_identity'] != native_identity:
        raise ValueError('Reference and paired transaction require the same native keeper')
    if (type(integral_limit) not in (int, float) or not math.isfinite(integral_limit)
            or not 0 <= integral_limit <= .03):
        raise ValueError('Integral residual limit must be within 0..0.03 rad')
    if list(inputs['actuator']) != checkpoint['actuator_target']:
        raise ValueError('Plan and checkpoint actuator anchors disagree')
    if damping:
        from .load_preserving_damping import plan_load_preserving_damping
        plan = plan_load_preserving_damping(**inputs)
    else:
        plan = plan_load_preserving_stiffness(**inputs)
    if not plan['protocol_bounds_passed']:
        raise ValueError('Paired candidates exceed protocol effort bounds')
    candidates = []
    for row in plan['candidates']:
        saved = copy.deepcopy(checkpoint)
        index = row['index']
        if index:
            reference = original.to_dict()
            reference['actuator_origin'] = [
                a+(b-c) for a,b,c in zip(original.actuator_origin, row['actuator'], inputs['actuator'])]
            adjusted = HoldReference.from_dict(reference)
            # Reserve the full allowed residual range on the modified axis.
            joint = plan['joint']-1
            if abs(adjusted.compensation[joint])+integral_limit > .2:
                raise ValueError('Paired reference plus residual integral exceeds 0.2 rad')
            saved.update(actuator_target=list(row['actuator']), hold_reference=reference,
                         hold_reference_revision=checkpoint['hold_reference_revision']+index)
            saved['hold_reference_context']['paired_damping' if damping else 'paired_stiffness'] = dict(
                transaction_id=transaction_id, candidate_index=index,
                origin_revision=checkpoint['hold_reference_revision'],
                actuator_delta_rad=list(b-a for a,b in zip(inputs['actuator'], row['actuator'])),
                physical_precision_verified=False)
        _validate_checkpoint(saved)
        candidates.append(dict(kp=list(row['kp']), kd=list(row['kd']), checkpoint=saved))
    return dict(version=3 if damping else 1, transaction_id=transaction_id, native_identity=copy.deepcopy(native_identity),
                inputs=copy.deepcopy(inputs), integral_limit=integral_limit,
                checkpoint_before=copy.deepcopy(checkpoint), candidates=candidates,
                physical_precision_verified=False)


def validate_checkpoint_set(record):
    """Recompute the complete finite set; reject edited, omitted or extra pairs."""
    if type(record.get('version')) is int and record['version'] == 2:
        from .hold_effort_checkpoint import validate_effort_checkpoint_set
        return validate_effort_checkpoint_set(record)
    if type(record.get('version')) is not int or record['version'] not in (1, 3):
        raise ValueError('Unsupported paired checkpoint set')
    prepare = prepare_damping_checkpoint_set if record['version'] == 3 else prepare_checkpoint_set
    expected = prepare(record['inputs'], record['checkpoint_before'],
                                      record['native_identity'], record['transaction_id'],
                                      integral_limit=record['integral_limit'])
    if record != expected:
        raise ValueError('Paired checkpoint set differs from its complete derived candidates')
    return record


def identify_pair(record, native_kp, native_kd, native_actuator):
    """Recognize a retained native pair, rejecting cross-paired position/gains.

    The caller must first validate the record, freshness, process identity and
    exclusive ownership. A match is command retention evidence only.
    """
    if type(record.get('version')) is int and record['version'] == 2:
        from .hold_effort_checkpoint import identify_effort_pair
        return identify_effort_pair(record, native_kp, native_kd, native_actuator)
    kp, kd, actuator = map(_six, (native_kp, native_kd, native_actuator))
    # A validated set is a uniformly spaced, one-axis positive gain sequence.
    # Identify in constant time: repeated full scans would consume the control
    # loop budget while holding a 1001-candidate, 20-second transaction.
    first, last = record['candidates'][0], record['candidates'][-1]
    gain = 'kd' if record['version'] == 3 else 'kp'
    actual_gain = kd if gain == 'kd' else kp
    joint = next(i for i,(a,b) in enumerate(zip(first[gain],last[gain])) if a != b)
    low, high = first[gain][joint], last[gain][joint]
    if not low-1e-8 <= actual_gain[joint] <= high+1e-8:
        raise ValueError('Native gains and actuator must match exactly one saved pair')
    index = round((actual_gain[joint]-low)/(high-low)*(len(record['candidates'])-1))
    row = record['candidates'][index]
    expected = (row['kp'], row['kd'], row['checkpoint']['actuator_target'])
    if not all(max(abs(a-b) for a,b in zip(actual, wanted)) <= 1e-8
               for actual,wanted in zip((kp,kd,actuator), expected)):
        raise ValueError('Native gains and actuator must match exactly one saved pair')
    return index


def reconcile_checkpoint(record, saved, native_kp, native_kd, native_actuator, identity):
    """Read-only selection, allowing a checkpoint ahead of or behind native IO.

    Every accepted checkpoint must belong to this transaction, including its
    original checkpoint. Unknown settings, measured-coordinate edits, native
    restarts and unrelated later checkpoints are never silently overwritten.
    Caller performs the live native-process witness check separately.
    """
    validate_checkpoint_set(record)
    _validate_checkpoint(saved)
    if set(identity) != {'version', 'namespace', 'can_port', 'boot_id'}:
        raise ValueError('Complete tracking identity required for reconciliation')
    if any(saved[k] != value for k,value in identity.items()):
        raise ValueError('Tracking identity changed during paired recovery')
    if not any(saved == row['checkpoint'] for row in record['candidates']):
        raise ValueError('Saved checkpoint is outside the durable paired transaction')
    index = identify_pair(record, native_kp, native_kd, native_actuator)
    return copy.deepcopy(record['candidates'][index]['checkpoint']), index
