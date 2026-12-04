"""Explicit driver trial/handoff with independently supervised process ordering.

The caller supplies a disposable prepared replacement child. After validation
the guardian owns its retirement, even if the caller dies. It ALWAYS confirms
replacement exit before resuming the original writer. The reversible variant
never commits or kills the original; SupervisedDriverHandoff additionally
supports an explicit irreversible commit. Import/construction has no action.
"""
import json
import os
from pathlib import Path
import select
import signal
import socket
import subprocess
import sys
import tempfile
import time

if __package__:
    from .driver_pause import process_identity, _alive, _states
else:  # Private guardian execution by absolute module filename.
    from driver_pause import process_identity, _alive, _states


class DriverTrialError(RuntimeError):
    def __init__(self, report):
        super().__init__('Reversible driver trial did not complete successfully')
        self.report = report


def _parent(pid):
    text = (Path('/proc')/str(pid)/'stat').read_text()
    return int(text[text.rfind(')')+2:].split()[1])


def _running(pid):
    states = _states(pid)
    return bool(states) and all(state in ('R', 'S') for _, state in states)


def _record_cleanup(markerfd, phase, result):
    # Survives a lost final socket packet. Reader waits for guardian exit before
    # reading; publish the terminal marker only after the complete JSON record.
    payload = json.dumps(result).encode()
    os.pwrite(markerfd, payload, 1)
    os.ftruncate(markerfd, len(payload)+1)
    os.pwrite(markerfd, phase, 0)


def _completed_cleanup(markerfd):
    payload = os.pread(markerfd, 65536, 1)
    if not payload: return dict(action=False)
    return dict(json.loads(payload), action=False, already_completed=True)


def _retire_then_resume(oldfd, newfd, markerfd, original_pid):
    """No concurrent STOP producer may remain when the caller uses this fallback.

    Linux scheduling/process exit is not hard realtime. Never resume the old
    writer merely because a timeout elapsed while replacement exit is unproven.
    """
    phase = os.pread(markerfd, 1, 0)
    if phase == b'2':
        return _completed_cleanup(markerfd)
    if phase not in (b'v', b'1'):
        return dict(retired=False, resumed=False, action=False)
    if _alive(newfd):
        try: signal.pidfd_send_signal(newfd, signal.SIGKILL)
        except ProcessLookupError: pass
    while _alive(newfd):
        select.select([newfd], [], [], .01)
    retired_at = time.monotonic()
    # Allow already queued CAN datagrams to drain before another writer resumes.
    # A caller must separately measure actual bus continuity; this is not an ACK.
    time.sleep(.002)
    resumed = False
    continued_at = None
    if phase == b'1' and _alive(oldfd):
        try:
            signal.pidfd_send_signal(oldfd, signal.SIGCONT)
            continued_at = time.monotonic()
        except ProcessLookupError: pass
        until = time.monotonic()+.1
        while _alive(oldfd) and time.monotonic() < until:
            if _running(original_pid): resumed = True; break
            time.sleep(.0005)
    result = dict(retired=True, resumed=resumed, action=True,
                  replacement_exit_observed_at=retired_at, original_continue_at=continued_at)
    _record_cleanup(markerfd, b'2', result)
    return result


def _finish_commit(oldfd, newfd, markerfd):
    """After durable COMMIT intent, never kill replacement or resume original.

    The native replacement must already have acknowledged arm_commit. Its own
    loop completes control-interface activation on old pidfd exit. A dead new
    writer is a fault, not permission to restart or to kill the remaining old
    process. This reports process retirement, not native activation acceptance.
    """
    if os.pread(markerfd, 1, 0) == b'c' and not _alive(oldfd):
        return dict(_completed_cleanup(markerfd), commit_decided=True,
                    original_retired=True,replacement_retained=_alive(newfd))
    if not _alive(newfd):
        return dict(commit_decided=True, original_retired=not _alive(oldfd),
                    replacement_retained=False, action=False)
    if _alive(oldfd):
        try: signal.pidfd_send_signal(oldfd, signal.SIGKILL)
        except ProcessLookupError: pass
    while _alive(oldfd): select.select([oldfd], [], [], .01)
    result = dict(commit_decided=True, original_retired=True,
                  replacement_retained=_alive(newfd), action=True,
                  original_exit_observed_at=time.monotonic())
    _record_cleanup(markerfd, b'c', result)
    return result


def _cleanup(oldfd, newfd, markerfd, original_pid):
    if os.pread(markerfd, 1, 0) in (b'C', b'c'):
        return _finish_commit(oldfd, newfd, markerfd)
    return _retire_then_resume(oldfd,newfd,markerfd,original_pid)


def _guardian(oldfd, newfd, markerfd, connectionfd, request):
    connection = socket.socket(fileno=connectionfd)
    old, new = request['original'], request['replacement']
    duration = request['duration_s']
    if not 0 < duration <= .025:
        raise ValueError('Trial interval must be in (0, 0.025] seconds')
    if (not _alive(oldfd) or not _alive(newfd) or
            process_identity(old['pid']) != old or process_identity(new['pid']) != new or
            old['pid'] == new['pid'] or _parent(new['pid']) != request['supervisor_pid'] or
            not _running(old['pid']) or not _running(new['pid'])):
        raise RuntimeError('Prepared process identities/ownership/running states do not match')

    def send(event, **fields):
        connection.send(json.dumps(dict(event=event, **fields)).encode())

    def interrupted(*_):
        raise InterruptedError('Trial guardian interrupted')
    signal.signal(signal.SIGTERM, interrupted)
    signal.signal(signal.SIGINT, interrupted)
    started = None
    stopped = False
    reason = 'not_started'
    os.pwrite(markerfd, b'v', 0)
    try:
        send('ready', guardian_pid=os.getpid())
        if not select.select([connection], [], [], 2.)[0]:
            raise TimeoutError('Supervisor did not begin its prepared trial')
        if connection.recv(64) != b'BEGIN':
            return  # Still retire the owned replacement, without touching old.
        if not _running(old['pid']) or not _running(new['pid']):
            raise RuntimeError('Process state changed before trial')
        started = time.monotonic()
        os.pwrite(markerfd, b'1', 0)  # Durable ownership before the only STOP call.
        signal.pidfd_send_signal(oldfd, signal.SIGSTOP)
        deadline = started+duration
        while time.monotonic() < deadline:
            states = _states(old['pid'])
            if not stopped and states and all(state == 'T' for _, state in states):
                stopped = True
                send('stopped', stopped_at=time.monotonic(), deadline=deadline)
            if not _alive(newfd):
                reason = 'replacement_exited'; break
            if select.select([connection], [], [], min(.0005, max(0., deadline-time.monotonic())))[0]:
                command = connection.recv(64)
                if command == b'COMMIT':
                    stopped_states = _states(old['pid'])
                    if (not request.get('allow_commit', False) or not stopped or
                            not _alive(oldfd) or not stopped_states or
                            not _running(new['pid']) or
                            not all(state == 'T' for _, state in stopped_states) or
                            time.monotonic() >= deadline):
                        raise RuntimeError('Commit unavailable or prepared interval expired')
                    # Durable decision BEFORE the only original-retirement call.
                    # The native arm_commit acknowledgement is a caller precondition.
                    os.pwrite(markerfd, b'C', 0)
                    reason = 'commit_decided'
                    break
                reason = 'finished' if command == b'FINISH' else 'supervisor_disconnected'
                break
        else:
            reason = 'deadline'
    finally:
        signal.pthread_sigmask(signal.SIG_BLOCK, {signal.SIGINT, signal.SIGTERM})
        cleanup = _cleanup(oldfd, newfd, markerfd, old['pid'])
        result = dict(event='result',reason=reason,stopped=stopped,**cleanup,
                      stop_to_continue_s=(None if started is None or cleanup.get('original_continue_at') is None
                                          else cleanup['original_continue_at']-started))
        _record_cleanup(markerfd, os.pread(markerfd, 1, 0), result)
        # A dead supervisor cannot prevent cleanup: reporting happens last.
        try:
            connection.send(json.dumps(result).encode())
        except (BrokenPipeError, ConnectionResetError):
            pass
        connection.close()


class ReversibleDriverTrial:
    """Context owns a disposable replacement; begin() explicitly pauses original.

    The replacement MUST already be a passive child of this caller. The caller
    may invoke its prepared adoption endpoint only after begin() returns a fresh
    stopped event, and must never commit a lasting takeover inside this trial.
    Exiting always retires the replacement. Durations are measured, not hard
    realtime guarantees. No automatic retry, original kill, restart or enable.
    """
    _allow_commit = False

    def __init__(self, original, replacement, duration_s=.020):
        if (type(duration_s) not in (int, float) or not 0 < duration_s <= .025):
            raise ValueError('Trial interval must be in (0, 0.025] seconds')
        self.original, self.replacement, self.duration = original, replacement, duration_s
        self.process = self.connection = self.marker = None
        self.oldfd = self.newfd = None
        self.events = []
        self.report = None
        self.begun = False
        self.commit_requested = False

    def __enter__(self):
        if self.process is not None:
            raise RuntimeError('Trial context cannot be reused')
        if (self.original['pid'] == self.replacement['pid'] or
                process_identity(self.original['pid']) != self.original or
                process_identity(self.replacement['pid']) != self.replacement or
                _parent(self.replacement['pid']) != os.getpid()):
            raise ValueError('Replacement must be this caller\'s distinct prepared child')
        child_connection = None
        try:
            self.oldfd = os.pidfd_open(self.original['pid'])
            self.newfd = os.pidfd_open(self.replacement['pid'])
            self.marker = tempfile.TemporaryFile()
            self.marker.write(b'0'); self.marker.flush()
            self.connection, child_connection = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
            request = dict(original=self.original,replacement=self.replacement,
                           duration_s=self.duration,supervisor_pid=os.getpid(),allow_commit=self._allow_commit)
            self.process = subprocess.Popen([sys.executable,str(Path(__file__).resolve()),'--guardian',
                str(self.oldfd),str(self.newfd),str(self.marker.fileno()),str(child_connection.fileno()),
                json.dumps(request)],pass_fds=(self.oldfd,self.newfd,self.marker.fileno(),child_connection.fileno()),
                stdin=subprocess.DEVNULL,stdout=subprocess.DEVNULL,stderr=subprocess.PIPE,text=True)
            child_connection.close(); child_connection = None
            event = self._receive(2.)
            if event.get('event') != 'ready':
                raise RuntimeError('Guardian did not validate the trial')
            return self
        except BaseException:
            if child_connection is not None: child_connection.close()
            self._close()
            raise

    def _receive(self, timeout):
        if not select.select([self.connection], [], [], timeout)[0]:
            raise TimeoutError('Trial guardian response timed out')
        data = self.connection.recv(65536)
        if not data: raise RuntimeError('Trial guardian disconnected')
        event = json.loads(data)
        self.events.append(event)
        return event

    def begin(self):
        if self.process is None or self.begun:
            raise RuntimeError('Trial is not prepared or was already begun')
        self.begun = True
        self.connection.send(b'BEGIN')
        event = self._receive(.1)
        if event.get('event') != 'stopped' or event['deadline']-time.monotonic() < .010:
            raise RuntimeError('No fresh stopped interval remains for adoption')
        return event

    def _close(self):
        fallback = None
        stderr = ''
        communication_error = None
        timed_out = False
        try:
            if self.process is not None:
                try: self.connection.send(b'FINISH')
                except (BrokenPipeError, ConnectionResetError, OSError): pass
                try:
                    try:
                        _, stderr = self.process.communicate(timeout=2.)
                    except subprocess.TimeoutExpired:
                        timed_out = True
                        self.process.kill()
                        _, stderr = self.process.communicate()
                except BaseException as error:
                    communication_error = error
                finally:
                    if self.process.poll() is None: self.process.kill()
                    # communicate() may already have closed stderr (including
                    # its no-timeout fast path); reaping must not depend on a
                    # second read from that pipe succeeding.
                    self.process.wait()
                    # The sole STOP producer is now reaped. Any fallback retires
                    # replacement before CONT, even if communication failed.
                    fallback = _cleanup(self.oldfd,self.newfd,self.marker.fileno(),self.original['pid'])
                while select.select([self.connection], [], [], 0)[0]:
                    try: data = self.connection.recv(65536)
                    except (ConnectionResetError, OSError): break
                    if not data: break
                    self.events.append(json.loads(data))
            result = next((e for e in reversed(self.events) if e['event']=='result'), {})
            if not result and fallback and fallback.get('event') == 'result':
                result = dict(fallback, reporting_source='shared_cleanup')
                self.events.append(result)
            committed = os.pread(self.marker.fileno(), 1, 0) in (b'C', b'c') if self.marker else False
            processes_ok = self.oldfd is not None and self.newfd is not None and (
                            not _alive(self.oldfd) and _alive(self.newfd) and _running(self.replacement['pid'])
                            if committed else not _alive(self.newfd) and _alive(self.oldfd) and _running(self.original['pid']))
            cleanup_ok = (result.get('original_retired') and result.get('replacement_retained')
                          if committed else result.get('stopped') and result.get('retired') and result.get('resumed'))
            self.report = dict(events=self.events, guardian_pid=None if self.process is None else self.process.pid,
                guardian_exit_code=None if self.process is None else self.process.returncode,
                stderr=stderr,fallback=fallback,timed_out=timed_out,
                communication_error=None if communication_error is None else repr(communication_error),
                commit_decided=committed,
                original_retired=self.oldfd is not None and not _alive(self.oldfd),
                replacement_retained=self.newfd is not None and _alive(self.newfd),
                replacement_exited=self.newfd is not None and not _alive(self.newfd),
                original_running=self.oldfd is not None and _alive(self.oldfd) and _running(self.original['pid']),
                accepted=bool(not timed_out and communication_error is None and
                    self.process is not None and self.process.returncode==0 and
                    cleanup_ok and processes_ok))
        finally:
            if self.process is not None and self.process.stderr is not None:
                self.process.stderr.close()
            if self.connection is not None: self.connection.close()
            if self.marker is not None: self.marker.close()
            for fd in (self.oldfd,self.newfd):
                if fd is not None: os.close(fd)
            self.oldfd = self.newfd = None
        if communication_error is not None:
            raise communication_error

    def __exit__(self, exc_type, exc_value, traceback):
        self._close()
        if exc_type is None and not self.report['accepted']:
            raise DriverTrialError(self.report)
        return False


class SupervisedDriverHandoff(ReversibleDriverTrial):
    """Explicit persistent handoff; requires native arm_commit before commit().

    Until COMMIT is recorded, rollback has the reversible trial's ordering.
    Afterward recovery only retires the original and keeps replacement alive.
    The caller must separately verify native public interfaces and robot state.
    """
    _allow_commit = True

    def commit(self):
        if not self.begun or self.commit_requested:
            raise RuntimeError('Commit requires one begun handoff and cannot be retried')
        self.commit_requested = True
        self.connection.send(b'COMMIT')
        event = self._receive(.2)
        if (event.get('event') != 'result' or not event.get('original_retired') or
                not event.get('replacement_retained')):
            raise RuntimeError('Original retirement was not confirmed')
        return event


if __name__ == '__main__':
    if len(sys.argv) != 7 or sys.argv[1] != '--guardian':
        raise SystemExit('Internal trial guardian entry only')
    _guardian(*(int(v) for v in sys.argv[2:6]),json.loads(sys.argv[6]))
