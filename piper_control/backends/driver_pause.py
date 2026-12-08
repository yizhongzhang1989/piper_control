"""Explicit, bounded Linux process pause for supervised driver experiments.

No action at import. This is not a robot stop API or a hardware handoff: the
caller must prepare an exclusive experiment and independently observe hardware.
A separate guardian owns both STOP and CONT. The caller resumes a possibly
paused target only after terminating the guardian, preventing a late STOP race.
"""
import hashlib
import json
import os
from pathlib import Path
import select
import signal
import subprocess
import sys
import tempfile
import time


class ProcessPauseError(RuntimeError):
    def __init__(self, report):
        super().__init__('Bounded process pause did not complete successfully')
        self.report = report


def _stat(pid):
    text = (Path('/proc')/str(pid)/'stat').read_text()
    fields = text[text.rfind(')')+2:].split()
    return fields[0], int(fields[19])


def process_identity(pid):
    """Capture identity for a later explicit request; does not signal a process."""
    if type(pid) is not int or pid <= 1 or pid in (os.getpid(), os.getppid()):
        raise ValueError('Target must be a distinct non-parent process')
    root = Path('/proc')/str(pid)
    _, birth = _stat(pid)
    uid = root.stat().st_uid
    if uid != os.getuid():
        raise ValueError('Only a process owned by the current user is supported')
    return dict(pid=pid, start_ticks=birth, uid=uid,
                executable_sha256=hashlib.sha256((root/'exe').read_bytes()).hexdigest())


def _states(pid):
    return [(path.parent.name, path.read_text().rsplit(')', 1)[-1].strip().split()[0])
            for path in (Path('/proc')/str(pid)/'task').glob('*/stat')]


def _alive(pidfd):
    return not select.select([pidfd], [], [], 0)[0]


def _emit(event, **fields):
    print(json.dumps(dict(event=event, **fields)), flush=True)


def _guardian(pidfd, markerfd, request):
    identity, duration = request['identity'], request['duration_s']
    if not 0 < duration <= .025:
        raise ValueError('Guardian duration must be in (0, 0.025] seconds')
    if not _alive(pidfd) or process_identity(identity['pid']) != identity:
        raise RuntimeError('Target identity changed before pause')
    states = _states(identity['pid'])
    if not states or any(state not in ('R', 'S') for _, state in states):
        raise RuntimeError('Target is not an active running/sleeping process')

    def interrupted(*_):
        raise InterruptedError('Guardian interrupted')
    signal.signal(signal.SIGTERM, interrupted)
    signal.signal(signal.SIGINT, interrupted)
    armed, stopped, resumed = False, False, False
    started = time.monotonic()
    elapsed = None
    try:
        # This flushed event precedes the only STOP syscall. If the caller dies,
        # a broken pipe prevents STOP or immediately reaches the finally block.
        _emit('arming', guardian_pid=os.getpid(), monotonic=started)
        # A separate shared marker survives lost/malformed stdout and supervisor
        # exceptions. Set it before STOP; only confirmed CONT clears ownership.
        os.pwrite(markerfd, b'1', 0)
        armed = True
        signal.pidfd_send_signal(pidfd, signal.SIGSTOP)
        deadline = started + duration
        while time.monotonic() < deadline:
            states = _states(identity['pid'])
            if not stopped and states and all(state == 'T' for _, state in states):
                stopped = True
                _emit('stopped', monotonic=time.monotonic(), threads=len(states))
            time.sleep(min(.0005, max(0., deadline-time.monotonic())))
    finally:
        # Repeated terminal signals cannot interrupt the CONT cleanup. SIGKILL
        # remains the supervisor's fallback and is handled via the shared marker.
        signal.pthread_sigmask(signal.SIG_BLOCK, {signal.SIGTERM, signal.SIGINT})
        if armed and _alive(pidfd):
            signal.pidfd_send_signal(pidfd, signal.SIGCONT)
            elapsed = time.monotonic()-started
            until = time.monotonic()+.1
            while time.monotonic() < until and _alive(pidfd):
                states = _states(identity['pid'])
                if states and all(state not in ('T', 't', 'Z') for _, state in states):
                    resumed = True
                    os.pwrite(markerfd, b'2', 0)
                    break
                time.sleep(.001)
        _emit('result', stopped=stopped, resumed=resumed, requested_s=duration,
              stop_to_continue_s=elapsed, target_alive=_alive(pidfd))


def bounded_process_pause(identity, duration_s, *, supervisor_timeout_s=2.):
    """Explicit action. Durations are measured, not a hard real-time guarantee.

    Rejects an already stopped target. No automatic retry or restart. The
    returned interval includes SIGSTOP confirmation overhead; inspect it before
    accepting a timing experiment. A failed operation raises with its report.
    """
    if (isinstance(duration_s, bool) or not isinstance(duration_s, (int, float))
            or not 0 < duration_s <= .025):
        raise ValueError('Pause duration must be in (0, 0.025] seconds')
    if not .1 <= supervisor_timeout_s <= 5.:
        raise ValueError('Supervisor timeout must be in [0.1, 5] seconds')
    if process_identity(identity['pid']) != identity:
        raise RuntimeError('Target identity does not match prepared identity')
    pidfd = os.pidfd_open(identity['pid'])
    process = None
    stdout, stderr, timed_out = '', '', False
    marker = tempfile.TemporaryFile()
    marker.write(b'0')
    marker.flush()
    fallback = False

    def finish_guardian():
        nonlocal stdout, stderr, fallback
        if process is not None:
            if process.poll() is None:
                process.kill()  # Never kill the target.
            # Wait for the sole STOP producer to exit before sending fallback CONT.
            stdout, stderr = process.communicate()
            if os.pread(marker.fileno(), 1, 0) == b'1' and _alive(pidfd):
                signal.pidfd_send_signal(pidfd, signal.SIGCONT)
                fallback = True
                os.pwrite(marker.fileno(), b'2', 0)

    try:
        process = subprocess.Popen([sys.executable, str(Path(__file__).resolve()), '--guardian', str(pidfd), str(marker.fileno())],
                                   pass_fds=(pidfd, marker.fileno()), stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                   stderr=subprocess.PIPE, text=True)
        try:
            stdout, stderr = process.communicate(json.dumps(dict(identity=identity, duration_s=duration_s))+'\n',
                                                 timeout=supervisor_timeout_s)
        except subprocess.TimeoutExpired:
            timed_out = True
        finally:
            finish_guardian()
        events = [json.loads(line) for line in stdout.splitlines()]
        result = next((event for event in reversed(events) if event['event']=='result'), {})
        report = dict(identity=identity, guardian_pid=process.pid, guardian_exit_code=process.returncode,
                      timed_out=timed_out, events=events, stderr=stderr, fallback_continue=fallback,
                      accepted=bool(process.returncode==0 and result.get('stopped') and result.get('resumed')))
        if not report['accepted']:
            raise ProcessPauseError(report)
        return report
    finally:
        finish_guardian()
        marker.close()
        os.close(pidfd)


if __name__ == '__main__':
    if len(sys.argv) != 4 or sys.argv[1] != '--guardian':
        raise SystemExit('Internal guardian entry only; use an explicitly prepared process identity')
    _guardian(int(sys.argv[2]), int(sys.argv[3]), json.loads(sys.stdin.readline()))
