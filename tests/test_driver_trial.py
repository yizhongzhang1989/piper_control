"""Rollback ordering tests with disposable children; no ROS, CAN or real driver."""
import copy
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import pytest

from piper_control.backends import driver_trial as trial


def wait_for(predicate, timeout=2.):
    deadline = time.monotonic()+timeout
    while time.monotonic() < deadline:
        if predicate(): return
        time.sleep(.0005)
    raise AssertionError('Disposable process did not reach expected state')


def stopped(child):
    return any(state == 'T' for _, state in trial._states(child.pid))


@pytest.fixture
def children():
    values = []
    try:
        for _ in range(2):
            child = subprocess.Popen([sys.executable, '-u', '-c',
                'import time; print("ready",flush=True); time.sleep(30)'],
                stdout=subprocess.PIPE, text=True)
            values.append(child)
            assert child.stdout.readline().strip() == 'ready'
        yield values
    finally:
        for child in values:
            if child.poll() is None: child.kill()
            child.wait(timeout=2.)
            child.stdout.close()


def prepared(children, duration=.025):
    return trial.ReversibleDriverTrial(*(trial.process_identity(c.pid) for c in children), duration)


def assert_restored(children, context):
    old, new = children
    assert new.wait(timeout=2.) == -signal.SIGKILL
    wait_for(lambda: not stopped(old))
    assert old.poll() is None
    assert context.report['replacement_exited'] and context.report['original_running']
    cleanup = context.report['fallback']
    if not cleanup.get('retired'):
        cleanup = next(e for e in context.events if e['event'] == 'result')
    assert cleanup['retired'] and cleanup['resumed']
    assert cleanup['replacement_exit_observed_at'] < cleanup['original_continue_at']


@pytest.mark.parametrize('finish', ['early', 'deadline', 'replacement_exit'])
def test_replacement_exit_is_observed_before_original_continue(children, finish):
    context = prepared(children)
    with context:
        event = context.begin()
        assert event['deadline']-event['stopped_at'] > .01
        assert stopped(children[0]) and children[1].poll() is None
        if finish == 'deadline': time.sleep(.035)
        elif finish == 'replacement_exit':
            children[1].kill()
            wait_for(lambda: not stopped(children[0]))
    assert context.report['accepted']
    result = next(e for e in context.events if e['event'] == 'result')
    assert result['reason'] == {'early':'finished','deadline':'deadline',
                              'replacement_exit':'replacement_exited'}[finish]
    assert_restored(children, context)


def test_constructor_has_no_process_effect_and_no_begin_never_stops_original(children, monkeypatch):
    context = prepared(children)
    assert context.process is None and context.oldfd is None
    assert all(c.poll() is None and not stopped(c) for c in children)
    with pytest.raises(trial.DriverTrialError):
        with context: pass
    assert children[1].wait(timeout=2.) == -signal.SIGKILL
    assert children[0].poll() is None and not stopped(children[0])
    cleanup = next(e for e in context.events if e['event'] == 'result')
    assert cleanup['retired'] and not cleanup['resumed'] and cleanup['original_continue_at'] is None


def test_preexisting_stop_is_rejected_without_resuming_or_retiring(children):
    children[0].send_signal(signal.SIGSTOP)
    wait_for(lambda: stopped(children[0]))
    context = prepared(children)
    with pytest.raises(RuntimeError, match='disconnected'):
        with context: pytest.fail('A stopped original was accepted')
    assert stopped(children[0]) and children[1].poll() is None
    assert not context.report['fallback']['action']


@pytest.mark.parametrize('field', ['old_identity', 'new_identity', 'same_process', 'nonchild'])
def test_invalid_identity_or_ownership_does_not_signal(children, monkeypatch, field):
    old, new = [trial.process_identity(c.pid) for c in children]
    old, new = copy.deepcopy(old), copy.deepcopy(new)
    if field == 'old_identity': old['start_ticks'] += 1
    if field == 'new_identity': new['start_ticks'] += 1
    if field == 'same_process': new = old
    if field == 'nonchild': monkeypatch.setattr(trial, '_parent', lambda _: -1)
    with pytest.raises(ValueError):
        with trial.ReversibleDriverTrial(old, new): pytest.fail('Invalid process accepted')
    assert all(c.poll() is None and not stopped(c) for c in children)


@pytest.mark.parametrize('duration', [0., -.1, .026, float('nan'), float('inf'), True])
def test_invalid_duration_has_no_process_effect(children, duration):
    with pytest.raises(ValueError): prepared(children, duration)
    assert all(c.poll() is None and not stopped(c) for c in children)


def test_body_exception_rolls_back_and_preserves_exception(children):
    context = prepared(children)
    with pytest.raises(LookupError, match='injected body fault'):
        with context:
            context.begin()
            raise LookupError('injected body fault')
    assert_restored(children, context)


def test_killed_guardian_is_reaped_then_replacement_retired_before_resume(children):
    context = prepared(children)
    with pytest.raises(trial.DriverTrialError):
        with context:
            context.begin()
            context.process.kill()
    assert context.report['guardian_exit_code'] == -signal.SIGKILL
    assert context.report['fallback']['action']
    assert_restored(children, context)


@pytest.mark.parametrize('fault', ['timeout', 'interrupt'])
def test_communication_fault_still_cleans_up_in_order(children, monkeypatch, fault):
    context = prepared(children)
    expected = KeyboardInterrupt if fault == 'interrupt' else trial.DriverTrialError
    with pytest.raises(expected):
        with context:
            context.begin()
            communicate = context.process.communicate
            first = True

            def faulty(*args, **kwargs):
                nonlocal first
                if first:
                    first = False
                    if fault == 'interrupt': raise KeyboardInterrupt('injected communication fault')
                    raise subprocess.TimeoutExpired(context.process.args, 2.)
                return communicate(*args, **kwargs)

            monkeypatch.setattr(context.process, 'communicate', faulty)
    assert context.process.returncode is not None
    assert not context.report['accepted']
    assert_restored(children, context)


def test_supervisor_death_retires_its_replacement_before_resuming_original(children, tmp_path):
    # Only the disposable supervisor/new writer/guardian share this process
    # group. The original dummy belongs to pytest's group and is not killed.
    identity_path = tmp_path/'replacement.json'
    code = '''
import json,sys,time,subprocess
from pathlib import Path
from piper_control.backends.driver_trial import ReversibleDriverTrial,process_identity
replacement=subprocess.Popen([sys.executable,'-u','-c','import time; print("ready",flush=True); time.sleep(30)'],stdout=subprocess.PIPE,text=True)
assert replacement.stdout.readline().strip()=='ready'
identity=process_identity(replacement.pid)
Path(sys.argv[2]).write_text(json.dumps(identity))
with ReversibleDriverTrial(json.loads(sys.argv[1]),identity,.025) as context:
    context.begin()
    time.sleep(1)
'''
    with (tmp_path/'supervisor.log').open('w') as log:
        supervisor = subprocess.Popen([sys.executable, '-c', code,
            json.dumps(trial.process_identity(children[0].pid)), str(identity_path)],
            stdout=log, stderr=log, start_new_session=True)
        newfd = None
        try:
            wait_for(lambda: identity_path.exists() and identity_path.stat().st_size > 0)
            identity = json.loads(identity_path.read_text())
            newfd = os.pidfd_open(identity['pid'])
            wait_for(lambda: stopped(children[0]))
            supervisor.kill(); supervisor.wait(timeout=2.)
            wait_for(lambda: not stopped(children[0]))
            assert not trial._alive(newfd)
            assert children[0].poll() is None
        finally:
            try: os.killpg(supervisor.pid, signal.SIGKILL)
            except ProcessLookupError: pass
            supervisor.wait(timeout=2.)
            if newfd is not None: os.close(newfd)


def persistent(children):
    return trial.SupervisedDriverHandoff(*(trial.process_identity(c.pid) for c in children), .025)


def test_persistent_commit_retires_original_and_keeps_replacement(children):
    context = persistent(children)
    with context:
        context.begin()
        context.commit() # Dummy processes: tests ordering, not native authorization.
    assert children[0].wait(timeout=2.) == -signal.SIGKILL
    assert children[1].poll() is None and not stopped(children[1])
    assert context.report['accepted'] and context.report['commit_decided']
    assert context.report['original_retired'] and context.report['replacement_retained']


def test_handoff_cancel_before_commit_uses_reversible_order(children):
    context = persistent(children)
    with context: context.begin()
    assert not context.report['commit_decided']
    assert_restored(children, context)


def test_no_commit_before_begin_or_duplicate_commit(children):
    context = persistent(children)
    with context:
        with pytest.raises(RuntimeError, match='begun'): context.commit()
        context.begin(); context.commit()
        with pytest.raises(RuntimeError, match='cannot be retried'): context.commit()
    assert context.report['accepted']


@pytest.mark.parametrize('persistent_commit', [False, True])
def test_lost_final_packet_preserves_cleanup_evidence_and_commit_decision(children, persistent_commit):
    context = persistent(children) if persistent_commit else prepared(children)

    class DropFinalPacket:
        def __init__(self, connection): self.connection=connection
        def fileno(self): return self.connection.fileno()
        def send(self, value): return self.connection.send(value)
        def close(self): return self.connection.close()
        def recv(self, size):
            self.connection.recv(size)
            return b''

    def run():
        with context:
            context.begin()
            context.connection=DropFinalPacket(context.connection)
            if persistent_commit: context.commit()
    if persistent_commit:
        with pytest.raises(RuntimeError, match='disconnected'): run()
    else: run()
    assert context.report['accepted']
    result=next(e for e in context.events if e['event']=='result')
    assert result['reporting_source']=='shared_cleanup'
    if persistent_commit:
        assert context.report['commit_decided']
        assert children[0].wait(timeout=2.) == -signal.SIGKILL
        assert children[1].poll() is None
    else: assert_restored(children, context)


def test_reversible_guardian_rejects_raw_commit_command(children):
    context = prepared(children)
    with pytest.raises(trial.DriverTrialError):
        with context:
            context.begin()
            context.connection.send(b'COMMIT')
    assert not context.report['commit_decided']
    assert_restored(children, context)


@pytest.mark.parametrize('phase', [b'C', b'c'])
def test_guardian_loss_after_durable_commit_never_rolls_back(children, phase):
    context = persistent(children)
    with pytest.raises(trial.DriverTrialError):
        with context:
            context.begin()
            # Stop the disposable guardian, then inject loss at the two durable
            # commit boundaries. No production fault flag/API exists.
            context.process.send_signal(signal.SIGSTOP)
            wait_for(lambda: stopped(context.process))
            os.pwrite(context.marker.fileno(), phase, 0)
            if phase == b'c': children[0].kill();children[0].wait(timeout=2.)
            context.process.kill()
    assert children[0].wait(timeout=2.) == -signal.SIGKILL
    assert children[1].poll() is None and not stopped(children[1])
    assert context.report['commit_decided'] and context.report['fallback']['original_retired']
    assert not context.report['accepted'] # Recovery is reported, not disguised as normal success.


def test_commit_recovery_with_dead_replacement_does_not_kill_original(children):
    context = persistent(children)
    with pytest.raises(trial.DriverTrialError):
        with context:
            context.begin()
            context.process.send_signal(signal.SIGSTOP)
            wait_for(lambda: stopped(context.process))
            os.pwrite(context.marker.fileno(), b'C', 0)
            children[1].kill();children[1].wait(timeout=2.)
            context.process.kill()
    assert children[0].poll() is None and stopped(children[0])
    assert not context.report['fallback']['original_retired']
    assert not context.report['replacement_retained']
    # Fault remains explicit: do not automatically resume a possibly retiring writer.


def test_supervisor_death_after_commit_does_not_retire_new_writer(children, tmp_path):
    identity_path = tmp_path/'committed.json'
    code = '''
import json,sys,time,subprocess
from pathlib import Path
from piper_control.backends.driver_trial import SupervisedDriverHandoff,process_identity
replacement=subprocess.Popen([sys.executable,'-u','-c','import time; print("ready",flush=True); time.sleep(30)'],stdout=subprocess.PIPE,text=True)
assert replacement.stdout.readline().strip()=='ready'
identity=process_identity(replacement.pid)
with SupervisedDriverHandoff(json.loads(sys.argv[1]),identity,.025) as context:
    context.begin()
    context.commit()
    Path(sys.argv[2]).write_text(json.dumps(identity))
    time.sleep(1)
'''
    with (tmp_path/'committed-supervisor.log').open('w') as log:
        supervisor = subprocess.Popen([sys.executable,'-c',code,
            json.dumps(trial.process_identity(children[0].pid)),str(identity_path)],
            stdout=log,stderr=log,start_new_session=True)
        newfd = None
        try:
            wait_for(lambda: identity_path.exists() and identity_path.stat().st_size>0)
            identity=json.loads(identity_path.read_text())
            newfd=os.pidfd_open(identity['pid'])
            supervisor.kill();supervisor.wait(timeout=2.)
            assert children[0].wait(timeout=2.) == -signal.SIGKILL
            time.sleep(.04)
            assert trial._alive(newfd) and trial._running(identity['pid'])
        finally:
            try: os.killpg(supervisor.pid,signal.SIGKILL)
            except ProcessLookupError: pass
            supervisor.wait(timeout=2.)
            if newfd is not None: os.close(newfd)
