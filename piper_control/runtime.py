"""Headless lifetime and local controller identity, independent of dashboard HTTP."""

import hashlib
import os
import signal
import socket
import threading
from contextlib import contextmanager


@contextmanager
def startup_stop_signals():
    """Unwind startup on either stop signal; repeats must not interrupt cleanup.

    serve_ros installs its event-based handlers once the controller is ready.
    """
    interrupted = False

    def stop(*_):
        nonlocal interrupted
        if not interrupted:
            interrupted = True
            raise KeyboardInterrupt

    previous = {sig: signal.signal(sig, stop) for sig in (signal.SIGINT, signal.SIGTERM)}
    try:
        yield
    finally:
        for sig, handler in previous.items():
            signal.signal(sig, handler)


def reserve_namespace(namespace):
    identity = f"{os.getenv('ROS_DOMAIN_ID', '0')}:{namespace}"
    listener = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
    try:
        listener.bind("\0piper_control_" + hashlib.sha256(identity.encode()).hexdigest())
    except OSError as exc:
        listener.close()
        raise RuntimeError(f"Piper controller already owns ROS namespace {namespace}") from exc
    return listener


def serve_ros(controller, bridge):
    stopped = threading.Event()
    previous = {
        sig: signal.signal(sig, lambda *_: stopped.set()) for sig in (signal.SIGINT, signal.SIGTERM)
    }
    try:
        controller.start()
        bridge.start()
        print(f"Piper ROS controller ready at {bridge.node.get_namespace()}", flush=True)
        stopped.wait()
    finally:
        # A terminal SIGINT can reach us directly and again via ros2 launch.
        # Keep stop handlers installed throughout teardown so the second signal
        # cannot interrupt DDS destruction or the native hold handoff.
        try:
            try:
                bridge.close()
            finally:
                controller.close()
        finally:
            for sig, handler in previous.items():
                signal.signal(sig, handler)
