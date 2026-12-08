"""Run the actual control API and independent dashboard on separate listeners."""
from contextlib import contextmanager
import uuid
import socket
import threading
import time

import uvicorn

from piper_control.dashboard import create_dashboard
from piper_control.ros_bridge import RosBridge


@contextmanager
def serve(app):
    listener = socket.socket(); listener.bind(('127.0.0.1', 0))
    server = uvicorn.Server(uvicorn.Config(app, log_level='error', timeout_graceful_shutdown=2))
    thread = threading.Thread(target=lambda: server.run(sockets=[listener]), daemon=True)
    thread.start()
    try:
        end = time.monotonic()+5
        while not server.started:
            assert thread.is_alive() and time.monotonic()<end
            time.sleep(.01)
        yield f'http://127.0.0.1:{listener.getsockname()[1]}'
    finally:
        server.should_exit = True; thread.join(timeout=5); listener.close()
        assert not thread.is_alive()


@contextmanager
def dashboard(controller):
    namespace = '/browser_' + uuid.uuid4().hex
    controller.start()
    bridge = RosBridge(controller, namespace=namespace)
    try:
        with serve(create_dashboard(namespace)) as url:
            yield url
    finally:
        bridge.close()
        controller.close()
