"""Browser HTTP/WebSocket gateway to the controller's ROS interfaces only."""

import argparse
from contextlib import asynccontextmanager
from pathlib import Path

import uvicorn

from robot_application_toolkit.dashboard_gateway import mount_dashboard_web, mount_shared_web
from robot_application_toolkit.dashboard_spacemouse import SpaceMouseInput
from robot_application_toolkit.ros_dashboard import DashboardServer, RosDashboard


def create_dashboard(namespace="/piper"):
    from fastapi.responses import FileResponse, JSONResponse, Response
    from fastapi.staticfiles import StaticFiles

    from .model import ASSET_DIR
    from .server import create_app

    proxy = RosDashboard(namespace)
    spacemouse = SpaceMouseInput(proxy.client._node)
    app = create_app(proxy, request_scope=proxy.scope, manage_controller=False, assets=False)

    from std_msgs.msg import String
    from .precision_calibration import Capture, fit, fit_gravity

    recorder = Capture()
    proxy.client._node.create_subscription(String, "hardware/state", recorder.observe, 1)

    @app.post("/api/precision/start")
    def precision_start():
        return recorder.start(proxy.info()["end_effector"])

    @app.post("/api/precision/finish")
    def precision_finish(body: dict):
        return recorder.finish(body["run_id"])

    @app.post("/api/precision/gravity")
    def precision_gravity(body: dict):
        try:
            return fit_gravity(body["runs"])
        except (TypeError, IndexError, OverflowError) as exc:
            raise ValueError("Invalid gravity data") from exc

    @app.post("/api/precision/fit")
    def precision_fit(body: dict):
        try:
            return fit(body["train"], body["validation"])
        except (TypeError, IndexError, OverflowError) as exc:
            raise ValueError("Invalid commissioning data") from exc

    @app.get("/api/input/spacemouse")
    def spacemouse_input():
        return JSONResponse(spacemouse.snapshot(), headers={"Cache-Control": "no-store"})

    @asynccontextmanager
    async def lifespan(app):
        try:
            yield
        finally:
            proxy.close()  # Disconnecting never stops or releases another producer's lease.

    app.router.lifespan_context = lifespan
    app.state.ros_client = proxy.client
    mount_shared_web(app)

    @app.get("/robot/model.urdf")
    def model():
        information = proxy.info()
        effector = information.get("end_effector", "gripper")
        if effector not in {"bare", "gripper", "gripper_with_wrench", "teaching_handle"}:
            raise ValueError("unsupported Piper model")
        if information.get("model_calibration"):
            from robot_application_toolkit.model_calibration import corrected_description

            return Response(corrected_description(ASSET_DIR / f"{effector}.urdf", information["model_calibration"]),
                            media_type="application/xml", headers={"Cache-Control": "no-store"})
        return FileResponse(ASSET_DIR / f"{effector}.urdf", media_type="application/xml")

    app.mount("/robot", StaticFiles(directory=ASSET_DIR), name="robot_assets")
    mount_dashboard_web(app, Path(__file__).resolve().parent / "web")
    return app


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
