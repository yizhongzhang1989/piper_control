"""Versioned-schema REST and bidirectional WebSocket transports."""
import asyncio
from contextlib import asynccontextmanager
from typing import Annotated, Literal

from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.responses import JSONResponse, FileResponse, Response
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel, ConfigDict, Field, StrictBool
from starlette.concurrency import run_in_threadpool
from robot_application_toolkit.control_lease import control_scope

Finite = Annotated[float, Field(allow_inf_nan=False)]
Positive = Annotated[float, Field(gt=0, allow_inf_nan=False)]


class AcquireControl(BaseModel):
    model_config = ConfigDict(extra="forbid")
    owner: Annotated[str, Field(min_length=1, max_length=128)]
    ttl_s: Annotated[float, Field(ge=0.5, le=30, allow_inf_nan=False)] = 3.0


class RenewControl(BaseModel):
    model_config = ConfigDict(extra="forbid")
    ttl_s: Annotated[float, Field(ge=0.5, le=30, allow_inf_nan=False)] = 3.0


class Request(BaseModel):
    model_config = ConfigDict(extra="forbid")


class Pose(Request):
    position: Annotated[list[Finite], Field(min_length=3, max_length=3)]
    orientation: Annotated[list[Finite], Field(min_length=4, max_length=4)]


class Freedrive(Request):
    enabled: StrictBool


class Joints(Request):
    positions: list[Finite]


class MoveJ(Joints):
    joint_goal_tolerances: list[Annotated[Finite, Field(gt=0, le=.1)]] | None = None
    duration: Annotated[float, Field(ge=0, allow_inf_nan=False, strict=True)] | None = 0.


class FirmwareMode(Request):
    mode: Literal['joint_stream', 'hold', 'mit']


class FirmwareJoints(Joints):
    positions: Annotated[list[Finite], Field(min_length=6, max_length=6)]
    speed_percent: Annotated[int, Field(strict=True, ge=1, le=5)] = 1


class HoldingDamping(Request):
    target_kd: Annotated[list[Positive], Field(min_length=6, max_length=6)]
    duration_s: Annotated[float, Field(ge=2, le=20, allow_inf_nan=False)] = 4.
    native_identity: dict | None = None


class RestoreDamping(Request):
    duration_s: Annotated[float, Field(ge=2, le=20, allow_inf_nan=False)] = 4.
    disabled_reset: StrictBool = False


class DerateDamping(Request):
    target_kd: Annotated[list[Positive], Field(min_length=6, max_length=6)]
    native_identity: dict
    effort_limits: Annotated[list[Positive], Field(min_length=6, max_length=6)]
    duration_s: Annotated[float, Field(ge=2, le=30, allow_inf_nan=False)] = 30.
    resume_id: str | None = None
    velocity_limits: Annotated[list[Positive], Field(min_length=6, max_length=6)] | None = None
    extend: StrictBool = False


class HoldingStiffness(Request):
    target_kp: Annotated[list[Positive], Field(min_length=6, max_length=6)]
    duration_s: Annotated[float, Field(ge=2, le=20, allow_inf_nan=False)] = 4.
    native_identity: dict


class NativeHoldFrame(Request):
    can_id: Annotated[int, Field(strict=True,ge=0,le=0x7ff)]
    data: Annotated[list[Annotated[int, Field(strict=True,ge=0,le=255)]], Field(min_length=8,max_length=8)]


class PairedHoldingStiffness(HoldingStiffness):
    target_kp: Annotated[list[Annotated[float, Field(strict=True,gt=0,allow_inf_nan=False)]], Field(min_length=6,max_length=6)]
    effort_limits: Annotated[list[Annotated[float, Field(strict=True,gt=0,allow_inf_nan=False)]], Field(min_length=6,max_length=6)]
    reference_frames: Annotated[list[NativeHoldFrame], Field(min_length=6,max_length=6)] | None = None
    resume_id: str | None = None
    restore: StrictBool = False


class PairedHoldingDamping(Request):
    target_kd: Annotated[list[Annotated[float, Field(strict=True,gt=0,allow_inf_nan=False)]], Field(min_length=6,max_length=6)]
    effort_limits: Annotated[list[Annotated[float, Field(strict=True,gt=0,allow_inf_nan=False)]], Field(min_length=6,max_length=6)]
    reference_frames: Annotated[list[NativeHoldFrame], Field(min_length=6,max_length=6)] | None = None
    resume_id: str | None = None
    restore: StrictBool = False

    native_identity: dict
    duration_s: Annotated[float, Field(ge=2, le=20, allow_inf_nan=False)] = 4.


class AcceptHoldingGains(Request):
    experiment_id: str
    target_kp: Annotated[list[Positive], Field(min_length=6, max_length=6)]
    target_kd: Annotated[list[Positive], Field(min_length=6, max_length=6)]
    native_identity: dict
    observation_s: Annotated[float, Field(ge=5, le=20, allow_inf_nan=False)] = 5.


class AdoptBoundedDerating(AcceptHoldingGains):
    observation_s: Annotated[float, Field(strict=True, ge=300, le=360, allow_inf_nan=False)] = 300.


class HoldingEffortReduction(Request):
    joint: Annotated[int, Field(strict=True,ge=1,le=6)]
    target_equivalent_nm: Annotated[float, Field(strict=True,allow_inf_nan=False)]
    native_identity: dict
    effort_limits: Annotated[list[Annotated[float, Field(strict=True,gt=0,allow_inf_nan=False)]], Field(min_length=6,max_length=6)]
    reference_frames: Annotated[list[NativeHoldFrame], Field(min_length=6,max_length=6)] | None = None
    duration_s: Annotated[float, Field(strict=True,ge=4,le=20,allow_inf_nan=False)] = 4.
    resume_id: str | None = None
    restore: StrictBool = False


class HoldReference(Request):
    action: Literal['capture', 'clear']
    native_identity: dict
    expected_actuator_target: Annotated[list[Annotated[float, Field(strict=True, allow_inf_nan=False)]], Field(min_length=6, max_length=6)]
    excursion_limit_rad: Annotated[float, Field(strict=True, ge=.001, le=.15, allow_inf_nan=False)] = .15
    recenter_integral: Annotated[list[StrictBool], Field(min_length=6, max_length=6)] | None = None


class HoldingProbe(Request):
    joint: Annotated[int, Field(strict=True,ge=1,le=6)]
    direction: Annotated[int, Field(strict=True,ge=-1,le=1)]
    baseline_s: Annotated[float, Field(ge=5,le=30,allow_inf_nan=False)] = 10.
    pulse_s: Annotated[float, Field(ge=1,le=20,allow_inf_nan=False)] = 10.
    recovery_s: Annotated[float, Field(ge=3,le=30,allow_inf_nan=False)] = 10.
    native_identity: dict


class MoveL(Request):
    pose: Pose
    duration: Positive | None = None
    speed: Positive = .03
    angular_speed: Positive = .3
    frame: Literal['base', 'reference'] = 'base'


class MoveC(MoveL):
    via: Pose


class ServoPose(Request):
    pose: Pose
    frame: Literal['base', 'reference'] = 'base'


class Frames(Request):
    tool: Pose | None = None
    reference: Pose | None = None
    tcp: dict | None = None
    revision: int | None = None


class Gripper(Request):
    width: Annotated[float, Field(ge=0, allow_inf_nan=False)]
    effort: Annotated[float, Field(ge=0, allow_inf_nan=False)] = 1.


class Settings(Request):
    changes: dict
    revision: int | None = None


class Profile(Request):
    name: str
    revision: int | None = None
    content_hash: str | None = None


class Calibration(Request):
    kind: Literal['gravity','friction','gripper_zero']
    joint: Annotated[int,Field(ge=1,le=6)] = 2
    q_min: Finite | None = None
    q_max: Finite | None = None
    num_points: Annotated[int,Field(ge=3,le=31)] = 7
    speeds: Annotated[list[Positive],Field(min_length=2,max_length=8)] = [.03,.06,.12]
    settle_time: Positive = 1.
    approach_speed: Positive = .05
    confirm_supported: bool = False
    confirm_closed_unloaded: bool = False


class Twist(Request):
    linear: Annotated[list[Finite], Field(min_length=3, max_length=3)]
    angular: Annotated[list[Finite], Field(min_length=3, max_length=3)]
    frame: Literal["base", "tool", "reference"] = "base"


class Point(Request):
    positions: list[Finite]
    time_from_start: Annotated[float, Field(ge=0, allow_inf_nan=False)]
    velocities: list[Finite] | None = None


class Trajectory(Request):
    points: Annotated[list[Point], Field(min_length=1, max_length=10000)]
    joint_names: list[str] | None = None


def create_app(controller, ros_bridge=None, *, request_scope=control_scope, manage_controller=True,
               assets=True):
    @asynccontextmanager
    async def lifespan(app):
        if manage_controller:
            controller.start()
        yield
        if app.state.ros_bridge:
            app.state.ros_bridge.close()
        if manage_controller:
            controller.close()

    app = FastAPI(title="Common Robot Control", version="1.0.0", lifespan=lifespan,
                  description="SI units; quaternion xyzw; pose in base_link; common sim/hardware contract.")
    app.state.controller = controller
    app.state.ros_bridge = ros_bridge

    @app.middleware("http")
    async def control_identity(request, call_next):
        with request_scope(request.headers.get("X-Control-Token")):
            return await call_next(request)

    @app.post("/api/control/acquire")
    def acquire_control(req: AcquireControl):
        return controller.acquire_control(**req.model_dump())

    @app.post("/api/control/renew")
    def renew_control(req: RenewControl):
        return controller.renew_control(**req.model_dump())

    @app.post("/api/control/release")
    def release_control():
        return controller.release_control()

    @app.exception_handler(ValueError)
    async def invalid(request, exc):
        return JSONResponse({"detail": str(exc)}, status_code=422)

    @app.exception_handler(RuntimeError)
    async def conflict(request, exc):
        return JSONResponse({"detail": str(exc)}, status_code=409)

    @app.exception_handler(TimeoutError)
    async def service_timeout(request, exc):
        return JSONResponse({"detail": str(exc)}, status_code=504)

    @app.exception_handler(KeyError)
    async def missing(request, exc):
        return JSONResponse({"detail": f"not found: {exc}"}, status_code=404)

    @app.get("/api/info")
    def info():
        return controller.info()

    @app.get("/api/state")
    def state():
        return controller.state()

    @app.post("/api/enable")
    def enable():
        return controller.enable()

    @app.post("/api/disable")
    def disable():
        return controller.disable()

    @app.post("/api/freedrive")
    def freedrive(req: Freedrive):
        return controller.freedrive(req.enabled)

    @app.post("/api/stop")
    def stop():
        return controller.stop()

    @app.post('/api/experimental/firmware-mode')
    def firmware_mode(req: FirmwareMode):
        return controller.firmware_mode(req.mode)

    @app.post('/api/experimental/firmware-joints')
    def firmware_joints(req: FirmwareJoints):
        return controller.firmware_joints(**req.model_dump())

    @app.post('/api/experimental/hold-reference')
    def hold_reference(req: HoldReference):
        return controller.hold_reference(**req.model_dump())

    @app.post('/api/experimental/holding-damping')
    def holding_damping(req: HoldingDamping):
        return controller.holding_damping(**req.model_dump())

    @app.post('/api/experimental/holding-probe')
    def holding_probe(req: HoldingProbe):
        return controller.holding_probe(**req.model_dump())

    @app.post('/api/experimental/holding-damping/derate')
    def derate_damping(req: DerateDamping):
        return controller.derate_holding_damping(**req.model_dump())

    @app.post('/api/experimental/holding-stiffness/paired')
    def paired_stiffness(req: PairedHoldingStiffness):
        return controller.paired_holding_stiffness(**req.model_dump())

    @app.post('/api/experimental/holding-damping/paired')
    def paired_damping(req: PairedHoldingDamping):
        return controller.paired_holding_damping(**req.model_dump())

    @app.post('/api/experimental/holding-effort-reduction')
    def holding_effort_reduction(req: HoldingEffortReduction):
        return controller.holding_effort_reduction(**req.model_dump())

    @app.post('/api/experimental/holding-damping/restore')
    def restore_damping(req: RestoreDamping):
        return controller.holding_damping(restore=True, **req.model_dump())

    @app.post('/api/experimental/holding-stiffness')
    def holding_stiffness(req: HoldingStiffness):
        return controller.holding_stiffness(**req.model_dump())

    @app.post('/api/experimental/holding-stiffness-reduction')
    def holding_stiffness_reduction(req: HoldingStiffness):
        return controller.holding_stiffness_reduction(**req.model_dump())

    @app.post('/api/experimental/holding-gains/accept')
    def holding_gains_accept(req: AcceptHoldingGains):
        return controller.holding_gains_accept(**req.model_dump())

    @app.post('/api/experimental/holding-damping/adopt-bounded')
    def holding_derating_adopt(req: AdoptBoundedDerating):
        return controller.holding_derating_adopt(**req.model_dump())

    @app.post("/api/movej")
    def movej(req: MoveJ):
        values = req.model_dump()
        if values["joint_goal_tolerances"] is None:
            values.pop("joint_goal_tolerances")
        elif "per_motion_joint_tolerance" not in controller.info()["capabilities"]:
            raise ValueError("Per-motion joint tolerances require the ros2_control backend")
        return controller.movej(**values)

    @app.get('/api/frames')
    def frames():
        return controller.frames()

    @app.post('/api/frames')
    def configure_frames(req: Frames):
        if not getattr(controller, 'configuration_via_parameters', False):
            raise RuntimeError('Configuration writes use ROS set_parameters_atomically; use the ROS dashboard or parameter client')
        return controller.configure_frames(**req.model_dump())

    @app.post('/api/gripper')
    def gripper(req: Gripper):
        return controller.gripper(**req.model_dump())

    @app.get('/api/settings')
    def settings():
        return controller.settings()

    @app.post('/api/settings')
    def configure_settings(req: Settings):
        if not getattr(controller, 'configuration_via_parameters', False):
            raise RuntimeError('Configuration writes use ROS set_parameters_atomically; use the ROS dashboard or parameter client')
        return controller.configure_settings(**req.model_dump())

    @app.post('/api/settings/save')
    def save_settings(req: Profile):
        return controller.save_settings(req.name)

    @app.get('/api/settings/profiles/{name}')
    def load_settings(name: str):
        return controller.load_settings(name)

    @app.post('/api/settings/restore')
    def restore_settings(req: Profile):
        if not getattr(controller, 'configuration_via_parameters', False):
            raise RuntimeError('Configuration writes use ROS set_parameters_atomically; use the ROS dashboard or parameter client')
        return controller.restore_settings(**req.model_dump())

    @app.get('/api/calibration')
    def calibration():
        return controller.calibration()

    @app.post('/api/calibration/start')
    def start_calibration(req: Calibration):
        return controller.start_calibration(**req.model_dump())

    @app.post('/api/calibration/stop')
    def stop_calibration():
        controller.stop()
        return controller.calibration()

    @app.post('/api/calibration/{job_id}/apply')
    def apply_calibration(job_id: str):
        return controller.apply_calibration(job_id)

    @app.get('/api/calibration/{job_id}/files/{name}')
    def calibration_file(job_id: str,name: str):
        return FileResponse(controller.calibration_file(job_id,name),filename=name)

    @app.post("/api/movel")
    def movel(req: MoveL):
        return controller.movel(**req.model_dump())

    @app.post("/api/movec")
    def movec(req: MoveC):
        return controller.movec(**req.model_dump())

    @app.post("/api/trajectory")
    def trajectory(req: Trajectory):
        return controller.trajectory(**req.model_dump())

    @app.get("/api/motions/{motion_id}")
    def motion(motion_id: str):
        return controller.motion(motion_id)

    @app.post("/api/stream/joints")
    def joints(req: Joints):
        return controller.servo_joints(**req.model_dump())

    @app.post("/api/stream/tcp")
    def tcp(req: ServoPose):
        return controller.servo_pose(**req.model_dump())

    @app.post("/api/stream/twist")
    def twist(req: Twist):
        return controller.servo_twist(**req.model_dump())

    @app.websocket("/ws/state")
    async def state_stream(ws: WebSocket):
        await ws.accept()
        try:
            while True:
                # ROS may wait briefly for its first sample. Never stall other
                # browser connections or HTTP requests on the ASGI event loop.
                try:
                    state = await run_in_threadpool(controller.state)
                except RuntimeError:
                    # Returning without a close leaves an accepted but silent
                    # socket, so the browser cannot reconnect after startup.
                    await ws.close(code=1013, reason="Robot feedback unavailable")
                    return
                await ws.send_json(state)
                await asyncio.sleep(.02)
        except (WebSocketDisconnect, RuntimeError):
            pass

    @app.websocket("/ws/control")
    async def control_stream(ws: WebSocket):
        await ws.accept()
        handlers = {"joints": (Joints, controller.servo_joints),
                    "tcp": (ServoPose, controller.servo_pose),
                    "twist": (Twist, controller.servo_twist)}
        try:
            while True:
                data = await ws.receive_json()
                try:
                    kind = data.pop("type")
                    schema, handler = handlers[kind]
                    with request_scope(ws.headers.get("X-Control-Token")):
                        result = await run_in_threadpool(handler, **schema.model_validate(data).model_dump())
                    await ws.send_json(result)
                except (ValueError, KeyError, TypeError, RuntimeError) as exc:
                    await ws.send_json({"accepted": False, "error": str(exc)})
        except WebSocketDisconnect:
            pass  # The controller watchdog owns the stream timeout on all transports.

    if not assets:
        return app

    @app.get("/robot/model.urdf")
    def urdf():
        return Response(controller.model.description, media_type="application/xml")

    app.mount("/robot", StaticFiles(directory=controller.model.asset_dir), name="robot_assets")
    # The dashboard is a separate client process; this service owns only control APIs/assets.
    return app
