"""Bounded pure planning subprocess, isolated from live Python CAN receivers.

The worker imports no hardware backend, creates no ROS node/socket and publishes
no commands. It prepares and fully revalidates a finite checkpoint set, then
returns JSON. The parent rechecks fresh feedback/ownership before any intent or
hardware mutation. Importing this module never starts a subprocess.
"""
from __future__ import annotations

import copy
import json
import subprocess
import sys


def prepare_checkpoint_set_isolated(inputs, checkpoint, native_identity, transaction_id, *, integral_limit):
    return _prepare_isolated(inputs, checkpoint, native_identity, transaction_id,
                             integral_limit=integral_limit, damping=False)


def prepare_damping_checkpoint_set_isolated(inputs, checkpoint, native_identity, transaction_id, *, integral_limit):
    return _prepare_isolated(inputs, checkpoint, native_identity, transaction_id,
                             integral_limit=integral_limit, damping=True)


def _prepare_isolated(inputs, checkpoint, native_identity, transaction_id, *, integral_limit, damping):
    inputs=copy.deepcopy(inputs)
    inputs['reference_frames']=[dict(can_id=f['can_id'],data=list(f['data'])) for f in inputs['reference_frames']]
    inputs.setdefault('duration_s',4.)
    inputs['candidate_limit']=201
    request=dict(inputs=inputs,checkpoint=copy.deepcopy(checkpoint),native_identity=copy.deepcopy(native_identity),
                 transaction_id=transaction_id,integral_limit=integral_limit)
    if damping:request['kind']='paired_damping'
    result=run_planning_worker('piper_control.backends.paired_hold_worker',request)
    # The deterministic child performs full numerical validation. Confirm its
    # input identity here without repeating CPU work in the feedback process.
    if (result.get('version')!=(3 if damping else 1) or result.get('inputs')!=inputs
            or result.get('checkpoint_before')!=checkpoint or result.get('native_identity')!=native_identity
            or result.get('transaction_id')!=transaction_id or result.get('integral_limit')!=integral_limit
            or result.get('physical_precision_verified') is not False
            or not 2<=len(result.get('candidates',[]))<=201):
        raise RuntimeError('Isolated paired planning result does not match its request')
    return result


def run_planning_worker(module, request):
    """Internal bounded transport; public wrappers select the fixed pure worker."""
    if module not in ('piper_control.backends.paired_hold_worker',
                      'piper_control.backends.hold_effort_worker'):
        raise ValueError('Unknown pure holding planner')
    payload=json.dumps(request,allow_nan=False)
    if len(payload)>128_000:raise ValueError('Paired planning input exceeds its finite budget')
    try:
        completed=subprocess.run([sys.executable,'-m',module],
                                 input=payload,text=True,capture_output=True,timeout=1.,check=False,close_fds=True)
    except subprocess.TimeoutExpired as exc:
        raise RuntimeError('Isolated paired planning timed out; no command was sent') from exc
    if completed.returncode:
        raise ValueError('Isolated paired planning rejected the input: '+completed.stderr[-1000:])
    if len(completed.stdout)>2_000_000:
        raise RuntimeError('Isolated paired planning returned an oversized result')
    return json.loads(completed.stdout)


def main():
    from .paired_hold_checkpoint import prepare_checkpoint_set, prepare_damping_checkpoint_set, validate_checkpoint_set
    payload=sys.stdin.read(128_001)
    if len(payload)>128_000:raise ValueError('Paired planning input exceeds its finite budget')
    request=json.loads(payload)
    kind=request.pop('kind', 'paired_stiffness')
    if kind not in ('paired_stiffness', 'paired_damping'):
        raise ValueError('Unknown paired planning operation')
    if set(request)!={'inputs','checkpoint','native_identity','transaction_id','integral_limit'}:
        raise ValueError('Unknown paired planning worker fields')
    if request['inputs'].get('candidate_limit')!=201:
        raise ValueError('Worker requires a bounded candidate set')
    prepare=prepare_damping_checkpoint_set if kind=='paired_damping' else prepare_checkpoint_set
    result=prepare(request['inputs'],request['checkpoint'],request['native_identity'],
                                  request['transaction_id'],integral_limit=request['integral_limit'])
    validate_checkpoint_set(result)
    sys.stdout.write(json.dumps(result,allow_nan=False))


if __name__=='__main__':
    main()
