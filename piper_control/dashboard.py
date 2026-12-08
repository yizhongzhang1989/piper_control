"""Browser HTTP/WebSocket gateway to the controller's ROS interfaces only."""

import argparse
import base64
import signal
from contextlib import asynccontextmanager, contextmanager
from contextvars import ContextVar
from pathlib import Path
from tempfile import TemporaryDirectory

import uvicorn

from robot_application_toolkit.control_transport import OPERATIONS, READS
from robot_application_toolkit.ros_state import RosRobotClient

# Positional arguments used by the existing browser API routes. The controller
# remains the only owner of motion, lease, validation, and recovery semantics.
POSITIONAL = {
    "acquire_control": ("owner", "ttl_s"),
    "renew_control": ("ttl_s",),
    "freedrive": ("enabled",),
    "firmware_mode": ("mode",),
    "save_settings": ("name",),
    "load_settings": ("name",),
    "motion": ("motion_id",),
    "apply_calibration": ("job_id",),
    "calibration_file": ("job_id", "name"),
}


class RosDashboard:
    def __init__(self, namespace):
        self.client = RosRobotClient(
            namespace=namespace, node_name="dashboard", node_namespace=namespace, timeout=5.0
        )
        self.session = ContextVar("piper_dashboard_request", default=None)
        self.downloads = TemporaryDirectory(prefix="piper-dashboard-")

    @contextmanager
    def scope(self, token):
        scoped = self.client.scoped(token)
        reset = self.session.set(scoped)
        try:
            yield
        finally:
            self.session.reset(reset)
            scoped.close()

    def state(self):
        return self.client.state()  # Fresh subscribed topic, never a polling RPC.

    def _call(self, operation, payload):
        client = self.session.get()
        if client is None:
            with self.scope(None):
                return self._call(operation, payload)
        if operation not in READS and client.server_instance is None:
            client._rpc("info")  # Pin this transaction before sending a command.
        return client._rpc(operation, payload)

    def calibration_file(self, job_id, name):
        import uuid

        data = self._call("calibration_file", dict(job_id=job_id, name=name))
        path = Path(self.downloads.name) / uuid.uuid4().hex
        path.write_bytes(base64.b64decode(data["base64"], validate=True))
        return path

    def __getattr__(self, operation):
        if operation not in OPERATIONS:
            raise AttributeError(operation)

        def invoke(*args, **kwargs):
            names = POSITIONAL.get(operation, ())
            if len(args) > len(names) or set(names[: len(args)]) & kwargs.keys():
                raise TypeError("invalid ROS operation arguments")
            return self._call(operation, dict(zip(names, args), **kwargs))

        return invoke

    def close(self):
        self.client.close()
        self.downloads.cleanup()


def create_dashboard(namespace="/piper"):
    from fastapi.responses import FileResponse
    from fastapi.staticfiles import StaticFiles

    from .model import ASSET_DIR
    from .server import create_app

    proxy = RosDashboard(namespace)
    app = create_app(proxy, request_scope=proxy.scope, manage_controller=False, assets=False)

    @asynccontextmanager
    async def lifespan(app):
        try:
            yield
        finally:
            proxy.close()  # Disconnecting never stops or releases another producer's lease.

    app.router.lifespan_context = lifespan
    app.state.ros_client = proxy.client

    @app.get("/robot/model.urdf")
    def model():
        information = proxy.info()
        effector = information.get("end_effector", "gripper_with_wrench")
        if effector not in {"bare", "gripper", "gripper_with_wrench", "teaching_handle"}:
            raise ValueError("unsupported Piper model")
        return FileResponse(ASSET_DIR / f"{effector}.urdf", media_type="application/xml")

    app.mount("/robot", StaticFiles(directory=ASSET_DIR), name="robot_assets")
    app.mount(
        "/",
        StaticFiles(directory=Path(__file__).resolve().parent / "web", html=True),
        name="dashboard",
    )
    return app


class DashboardServer(uvicorn.Server):
    def handle_exit(self, sig, frame):
        # Terminal Ctrl+C and launch forwarding represent the same shutdown.
        # A duplicate SIGINT must not skip the lifespan that closes ROS clients.
        if self.should_exit and sig == signal.SIGINT:
            return
        super().handle_exit(sig, frame)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--namespace", default="/piper")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8090)
    args = parser.parse_args()
    server = DashboardServer(uvicorn.Config(create_dashboard(args.namespace),
                                           host=args.host, port=args.port))
    try:
        server.run()
    except KeyboardInterrupt:
        pass  # Uvicorn re-raises the captured signal after graceful cleanup.


if __name__ == "__main__":
    main()
