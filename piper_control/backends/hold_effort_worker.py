"""Explicit isolated pure planning for fixed-gain effort recovery records."""
from __future__ import annotations

import copy
import json
import sys

from .paired_hold_worker import run_planning_worker


def prepare_effort_checkpoint_set_isolated(inputs, checkpoint, native_identity,
                                          transaction_id, *, integral_limit):
    inputs = copy.deepcopy(inputs)
    inputs['reference_frames'] = [dict(can_id=f['can_id'], data=list(f['data']))
                                  for f in inputs['reference_frames']]
    inputs.setdefault('duration_s', 4.)
    request = dict(inputs=inputs, checkpoint=copy.deepcopy(checkpoint),
                   native_identity=copy.deepcopy(native_identity),
                   transaction_id=transaction_id, integral_limit=integral_limit)
    result = run_planning_worker('piper_control.backends.hold_effort_worker', request)
    if (result.get('version') != 2 or result.get('kind') != 'fixed_gain_effort_reduction'
            or result.get('inputs') != inputs or result.get('checkpoint_before') != checkpoint
            or result.get('native_identity') != native_identity
            or result.get('transaction_id') != transaction_id
            or result.get('integral_limit') != integral_limit
            or result.get('physical_precision_verified') is not False
            or result.get('physical_stopping_verified') is not False
            or not 2 <= len(result.get('candidates', [])) <= 201):
        raise RuntimeError('Isolated effort planning result does not match its request')
    return result


def main():
    from .hold_effort_checkpoint import prepare_effort_checkpoint_set, validate_effort_checkpoint_set
    payload = sys.stdin.read(128_001)
    if len(payload) > 128_000:
        raise ValueError('Effort planning input exceeds its finite budget')
    request = json.loads(payload)
    if set(request) != {'inputs', 'checkpoint', 'native_identity', 'transaction_id', 'integral_limit'}:
        raise ValueError('Unknown effort planning worker fields')
    result = prepare_effort_checkpoint_set(
        request['inputs'], request['checkpoint'], request['native_identity'],
        request['transaction_id'], integral_limit=request['integral_limit'])
    validate_effort_checkpoint_set(result)
    sys.stdout.write(json.dumps(result, allow_nan=False))


if __name__ == '__main__':
    main()
