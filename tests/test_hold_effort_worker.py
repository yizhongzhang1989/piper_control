"""Fixed-gain planning remains an isolated, bounded, hardware-free process."""
import copy
import json
import subprocess
from types import SimpleNamespace

import pytest

from piper_control.backends.hold_effort_checkpoint import prepare_effort_checkpoint_set
from piper_control.backends.hold_effort_worker import prepare_effort_checkpoint_set_isolated
from test_hold_effort_checkpoint import original, IDENTITY, TRANSACTION


def test_real_worker_returns_the_complete_same_finite_set():
    inputs, checkpoint = original()
    before = copy.deepcopy((inputs, checkpoint))
    actual = prepare_effort_checkpoint_set_isolated(inputs, checkpoint, IDENTITY, TRANSACTION, integral_limit=.03)
    expected = prepare_effort_checkpoint_set(inputs, checkpoint, IDENTITY, TRANSACTION, integral_limit=.03)
    assert actual == expected and (inputs, checkpoint) == before


@pytest.mark.parametrize('fault', ['timeout','exit','wrong_target','wrong_checkpoint','wrong_identity',
                                   'wrong_kind','wrong_version','physical_claim','oversized'])
def test_worker_failure_or_mismatched_request_never_produces_publishable_pairs(monkeypatch, fault):
    inputs, checkpoint = original()
    def run(command, **kwargs):
        assert command[1:] == ['-m','piper_control.backends.hold_effort_worker']
        assert kwargs['timeout'] == 1. and kwargs['capture_output'] and kwargs['close_fds']
        if fault == 'timeout':raise subprocess.TimeoutExpired(command, 1.)
        if fault == 'exit':return SimpleNamespace(returncode=1, stdout='', stderr='rejected')
        result = prepare_effort_checkpoint_set(**json.loads(kwargs['input']))
        if fault == 'wrong_target':result['inputs']['target_equivalent_nm'] += .01
        elif fault == 'wrong_checkpoint':result['checkpoint_before']['nominal_target'][0] += .001
        elif fault == 'wrong_identity':result['native_identity']['pid'] += 1
        elif fault == 'wrong_kind':result['kind'] = 'stiffness'
        elif fault == 'wrong_version':result['version'] = 1
        elif fault == 'physical_claim':result['physical_stopping_verified'] = True
        else:return SimpleNamespace(returncode=0, stdout=' '*2_000_001, stderr='')
        return SimpleNamespace(returncode=0, stdout=json.dumps(result), stderr='')
    monkeypatch.setattr(subprocess, 'run', run)
    with pytest.raises((RuntimeError, ValueError)):
        prepare_effort_checkpoint_set_isolated(inputs, checkpoint, IDENTITY, TRANSACTION, integral_limit=.03)


def test_oversized_input_never_spawns(monkeypatch):
    inputs, checkpoint = original()
    checkpoint['hold_reference_context']['oversized'] = 'x'*128_001
    monkeypatch.setattr(subprocess, 'run', lambda *a,**k: pytest.fail('oversized worker spawned'))
    with pytest.raises(ValueError, match='finite budget'):
        prepare_effort_checkpoint_set_isolated(inputs, checkpoint, IDENTITY, TRANSACTION, integral_limit=.03)
