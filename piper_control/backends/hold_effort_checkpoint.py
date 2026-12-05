"""Pure recovery records for a finite fixed-gain effort reduction.

The complete protocol calculation is retained, while identical consecutive
native commands are collapsed into unambiguous retained-reference candidates.
This module neither persists a journal nor publishes a command.
"""
from __future__ import annotations

import bisect
import copy
import math
import uuid

from .hold_effort_reduction import plan_hold_effort_reduction
from .hold_gain_preflight import _six
from .hold_reference import HoldReference
from .paired_hold_checkpoint import _validate_checkpoint
from .retained_gain_observation import validate_native_identity


def prepare_effort_checkpoint_set(inputs, checkpoint, native_identity, transaction_id,
                                  *, integral_limit):
    """Prepare unique command/checkpoint pairs without recapturing any joints."""
    uuid.UUID(transaction_id)
    validate_native_identity(native_identity)
    inputs = copy.deepcopy(inputs)
    inputs.setdefault('duration_s', 4.)
    if set(inputs) != {'kp', 'kd', 'actuator', 'gravity', 'motor_positions',
                       'reference_frames', 'joint', 'target_equivalent_nm', 'duration_s'}:
        raise ValueError('Complete fixed-gain effort inputs required without extra fields')
    for key in ('kp', 'kd', 'actuator', 'gravity', 'motor_positions'):
        inputs[key] = list(_six(inputs[key]))
    inputs['reference_frames'] = [dict(can_id=f['can_id'], data=list(f['data']))
                                  for f in inputs['reference_frames']]
    original = _validate_checkpoint(checkpoint)
    if checkpoint['hold_reference_context']['native_identity'] != native_identity:
        raise ValueError('Effort reduction requires the captured native keeper identity')
    if (type(integral_limit) not in (int, float) or not math.isfinite(integral_limit)
            or not 0 <= integral_limit <= .03):
        raise ValueError('Integral residual limit must be within 0..0.03 rad')
    if inputs['actuator'] != checkpoint['actuator_target']:
        raise ValueError('Effort plan and checkpoint actuator anchors disagree')
    plan = plan_hold_effort_reduction(**inputs)
    if not plan['candidate_usable']:
        raise ValueError('Effort candidates must change native output within protocol bounds')
    unique = []
    for row in plan['candidates']:
        if not unique or row['frames'] != unique[-1]['frames']:
            unique.append(row)
    if not 2 <= len(unique) <= 201:
        raise ValueError('Effort reduction requires a finite distinct command sequence')
    candidates = []
    for index, row in enumerate(unique):
        saved = copy.deepcopy(checkpoint)
        if index:
            reference = original.to_dict()
            reference['actuator_origin'] = [
                a + (b - c) for a, b, c in
                zip(original.actuator_origin, row['actuator'], inputs['actuator'])]
            adjusted = HoldReference.from_dict(reference)
            if abs(adjusted.compensation[plan['joint'] - 1]) + integral_limit > .2:
                raise ValueError('Effort reference plus residual integral exceeds 0.2 rad')
            saved.update(actuator_target=list(row['actuator']), hold_reference=reference,
                         hold_reference_revision=checkpoint['hold_reference_revision'] + index)
            saved['hold_reference_context']['effort_reduction'] = dict(
                transaction_id=transaction_id, candidate_index=index,
                source_plan_index=row['index'], origin_revision=checkpoint['hold_reference_revision'],
                requested_equivalent_nm=inputs['target_equivalent_nm'],
                physical_stopping_verified=False)
        _validate_checkpoint(saved)
        candidates.append(dict(kp=list(row['kp']), kd=list(row['kd']), checkpoint=saved,
                               source_plan_index=row['index'],
                               time_s=inputs['duration_s'] * index / (len(unique) - 1)))
    return dict(version=2, kind='fixed_gain_effort_reduction', transaction_id=transaction_id,
                native_identity=copy.deepcopy(native_identity), inputs=inputs,
                integral_limit=integral_limit, checkpoint_before=copy.deepcopy(checkpoint),
                protocol_plan=plan, candidates=candidates, physical_precision_verified=False,
                physical_stopping_verified=False)


def validate_effort_checkpoint_set(record):
    if (type(record.get('version')) is not int or record['version'] != 2
            or record.get('kind') != 'fixed_gain_effort_reduction'):
        raise ValueError('Unsupported effort reduction checkpoint set')
    expected = prepare_effort_checkpoint_set(
        record['inputs'], record['checkpoint_before'], record['native_identity'],
        record['transaction_id'], integral_limit=record['integral_limit'])
    if record != expected:
        raise ValueError('Effort checkpoint set differs from its complete derived candidates')
    return record


def identify_effort_pair(record, native_kp, native_kd, native_actuator):
    """Identify one retained logical reference after full record validation.

    Matching wire bytes alone is insufficient. The persistent keeper's fresh
    logical reference and gains are required; publication is never inferred
    from the requested index or the last checkpoint saved by the host.
    """
    kp, kd, actuator = map(_six, (native_kp, native_kd, native_actuator))
    rows = record['candidates']
    axis = record['inputs']['joint'] - 1
    first = rows[0]['checkpoint']['actuator_target'][axis]
    last = rows[-1]['checkpoint']['actuator_target'][axis]
    sign = 1 if last > first else -1
    positions = [sign * r['checkpoint']['actuator_target'][axis] for r in rows]
    point = bisect.bisect_left(positions, sign * actuator[axis])
    for index in (point - 1, point):
        if not 0 <= index < len(rows):
            continue
        row = rows[index]
        expected = (row['kp'], row['kd'], row['checkpoint']['actuator_target'])
        if all(max(abs(a - b) for a, b in zip(actual, wanted)) <= 1e-8
               for actual, wanted in zip((kp, kd, actuator), expected)):
            return index
    raise ValueError('Native gains and actuator must match one saved effort reference')
