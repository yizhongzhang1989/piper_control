"""Planning process isolation and fail-closed handoff; never constructs hardware."""
import copy
import json
import subprocess
from types import SimpleNamespace

import pytest

from piper_control.backends.paired_hold_checkpoint import prepare_checkpoint_set
from piper_control.backends.paired_hold_worker import prepare_checkpoint_set_isolated
from test_paired_hold_checkpoint import original, IDENTITY, TRANSACTION


def test_real_worker_returns_the_fully_validated_same_finite_set():
    inputs,checkpoint=original();before=copy.deepcopy((inputs,checkpoint))
    actual=prepare_checkpoint_set_isolated(inputs,checkpoint,IDENTITY,TRANSACTION,integral_limit=.03)
    expected=prepare_checkpoint_set(dict(inputs,candidate_limit=201,duration_s=4.),checkpoint,
                                     IDENTITY,TRANSACTION,integral_limit=.03)
    assert actual==expected and (inputs,checkpoint)==before


@pytest.mark.parametrize('fault',['timeout','exit','wrong_target','wrong_checkpoint','wrong_identity','oversized'])
def test_failed_or_mismatched_worker_never_returns_a_publishable_plan(monkeypatch,fault):
    inputs,checkpoint=original()
    def run(command,**kwargs):
        assert command[1:]==['-m','piper_control.backends.paired_hold_worker']
        assert kwargs['timeout']==1. and kwargs['capture_output'] and kwargs['close_fds']
        if fault=='timeout':raise subprocess.TimeoutExpired(command,1.)
        if fault=='exit':return SimpleNamespace(returncode=1,stdout='',stderr='rejected')
        request=json.loads(kwargs['input'])
        value=prepare_checkpoint_set(**request)
        if fault=='wrong_target':value['inputs']['target_kp'][2]+=.1
        elif fault=='wrong_checkpoint':value['checkpoint_before']['nominal_target'][2]+=.001
        elif fault=='wrong_identity':value['native_identity']['pid']+=1
        else:return SimpleNamespace(returncode=0,stdout=' '*2_000_001,stderr='')
        return SimpleNamespace(returncode=0,stdout=json.dumps(value),stderr='')
    monkeypatch.setattr(subprocess,'run',run)
    with pytest.raises((RuntimeError,ValueError)):
        prepare_checkpoint_set_isolated(inputs,checkpoint,IDENTITY,TRANSACTION,integral_limit=.03)


def test_oversized_input_does_not_spawn(monkeypatch):
    inputs,checkpoint=original();checkpoint['hold_reference_context']['oversized']='x'*128_001
    monkeypatch.setattr(subprocess,'run',lambda *a,**k:pytest.fail('oversized input spawned worker'))
    with pytest.raises(ValueError,match='finite budget'):
        prepare_checkpoint_set_isolated(inputs,checkpoint,IDENTITY,TRANSACTION,integral_limit=.03)
