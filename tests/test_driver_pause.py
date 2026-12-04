"""Process-signal fault tests use disposable Python children, never a driver."""
import copy
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import threading
import time

import pytest

from piper_control.backends import driver_pause as pause


def wait_for(predicate, timeout=2.):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return
        time.sleep(.0005)
    raise AssertionError('Disposable process did not reach expected state')


@pytest.fixture
def target():
    child = subprocess.Popen([sys.executable, '-u', '-c',
                              'import time; print("ready",flush=True); time.sleep(30)'],
                             stdout=subprocess.PIPE, text=True)
    assert child.stdout.readline().strip() == 'ready'
    try:
        yield child
    finally:
        # Only the disposable test child is touched during cleanup.
        if child.poll() is None:
            child.kill()
        child.wait(timeout=2.)
        child.stdout.close()


def stopped(child):
    return pause._stat(child.pid)[0] == 'T'


def test_real_child_is_paused_then_resumed_with_measured_interval(target):
    result = pause.bounded_process_pause(pause.process_identity(target.pid), .015)
    assert result['accepted'] and not result['fallback_continue']
    assert not stopped(target) and target.poll() is None
    event = next(e for e in result['events'] if e['event'] == 'result')
    assert event['requested_s'] == .015
    assert event['stop_to_continue_s'] >= .015
    assert event['target_alive'] and event['stopped'] and event['resumed']


def test_preexisting_stop_is_rejected_without_resuming_someone_elses_target(target):
    target.send_signal(signal.SIGSTOP)
    wait_for(lambda: stopped(target))
    with pytest.raises(pause.ProcessPauseError) as error:
        pause.bounded_process_pause(pause.process_identity(target.pid), .015)
    assert not error.value.report['fallback_continue']
    assert error.value.report['events'] == []
    assert stopped(target)


def test_changed_prepared_identity_cannot_signal_child(target):
    identity = pause.process_identity(target.pid)
    wrong = copy.deepcopy(identity)
    wrong['start_ticks'] += 1
    with pytest.raises(RuntimeError, match='identity'):
        pause.bounded_process_pause(wrong, .015)
    assert not stopped(target)


@pytest.mark.parametrize('duration', [0., -.1, .026, float('nan'), True])
def test_invalid_duration_has_no_process_effect(target, duration):
    with pytest.raises(ValueError):
        pause.bounded_process_pause(pause.process_identity(target.pid), duration)
    assert not stopped(target)


def test_killed_guardian_is_reaped_before_fallback_continues_child(target, monkeypatch):
    original = subprocess.Popen
    threads = []
    faults = []

    def create(*args, **kwargs):
        guardian = original(*args, **kwargs)

        def fault():
            try:
                wait_for(lambda: stopped(target))
                guardian.kill()
            except BaseException as error:
                faults.append(error)
        thread = threading.Thread(target=fault)
        threads.append(thread)
        thread.start()
        return guardian

    monkeypatch.setattr(pause.subprocess, 'Popen', create)
    with pytest.raises(pause.ProcessPauseError) as error:
        pause.bounded_process_pause(pause.process_identity(target.pid), .025)
    for thread in threads:
        thread.join(3.)
        assert not thread.is_alive()
    assert not faults
    report = error.value.report
    assert report['guardian_exit_code'] == -signal.SIGKILL
    assert report['fallback_continue']
    wait_for(lambda: not stopped(target))
    assert target.poll() is None


def test_supervisor_death_does_not_leave_child_stopped(target, tmp_path):
    # Put only this supervisor/guardian pair in a private process group for
    # cleanup. The disposable target belongs to the test's separate group.
    code = ('import json,sys; from piper_control.backends.driver_pause import '
            'bounded_process_pause; bounded_process_pause(json.loads(sys.argv[1]),.025)')
    with (tmp_path/'supervisor.log').open('w') as log:
        supervisor = subprocess.Popen([sys.executable, '-c', code,
                                       json.dumps(pause.process_identity(target.pid))],
                                      stdout=log, stderr=log, start_new_session=True)
        try:
            wait_for(lambda: stopped(target))
            supervisor.kill()
            supervisor.wait(timeout=2.)
            wait_for(lambda: not stopped(target))
            assert target.poll() is None
        finally:
            try:
                os.killpg(supervisor.pid, signal.SIGTERM)
            except ProcessLookupError:
                pass
            supervisor.wait(timeout=2.)


@pytest.mark.parametrize('fault', ['timeout', 'interrupt'])
def test_supervisor_communication_failure_still_reaps_guardian_and_resumes(target, monkeypatch, fault):
    original = subprocess.Popen
    guardians = []

    def create(*args, **kwargs):
        guardian = original(*args, **kwargs)
        communicate = guardian.communicate
        first = True

        def faulty_communicate(input=None, timeout=None):
            nonlocal first
            if first:
                first = False
                guardian.stdin.write(input)
                guardian.stdin.flush()
                wait_for(lambda: stopped(target))
                if fault == 'interrupt':
                    raise KeyboardInterrupt()
                raise subprocess.TimeoutExpired(guardian.args, timeout)
            return communicate(input, timeout)

        guardian.communicate = faulty_communicate
        guardians.append(guardian)
        return guardian

    monkeypatch.setattr(pause.subprocess, 'Popen', create)
    expected = KeyboardInterrupt if fault == 'interrupt' else pause.ProcessPauseError
    with pytest.raises(expected) as error:
        pause.bounded_process_pause(pause.process_identity(target.pid), .025)
    wait_for(lambda: not stopped(target))
    assert target.poll() is None
    assert len(guardians) == 1 and guardians[0].returncode is not None
    if fault == 'timeout':
        assert error.value.report['timed_out']
        assert error.value.report['fallback_continue']
