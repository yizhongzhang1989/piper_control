"""Startup policy must run before ROS command services and the control loop."""
import sys
from types import SimpleNamespace

import pytest

from piper_control import __main__
from piper_control.runtime import startup_stop_signals
from robot_application_toolkit import process_gc


@pytest.mark.parametrize("enabled", [False, True])
@pytest.mark.parametrize("http", [False, True])
def test_gc_policy_is_explicit_and_precedes_command_services(monkeypatch, enabled, http):
    events = []
    controller = SimpleNamespace(close=lambda: events.append("closed"))
    bridge = SimpleNamespace(close=lambda: events.append("bridge_closed"),
                             start=lambda: events.append("bridge_started"))
    app = SimpleNamespace(state=SimpleNamespace(ros_bridge=None))

    def make_bridge(*args, **kwargs):
        assert kwargs["autostart"] is False
        events.append("bridge")
        return bridge

    modules = {
        "piper_control.model": SimpleNamespace(RobotModel=lambda **kwargs: object()),
        "piper_control.controller": SimpleNamespace(RobotController=lambda *a, **kw: controller),
        "piper_control.backends.simulation": SimpleNamespace(SimulationBackend=lambda *a, **kw: object()),
        "piper_control.server": SimpleNamespace(create_app=lambda *a, **kw: (events.append("app"), app)[1]),
        "piper_control.runtime": SimpleNamespace(
            startup_stop_signals=startup_stop_signals,
            reserve_namespace=lambda ns: SimpleNamespace(close=lambda: events.append("identity_closed")),
            serve_ros=lambda c, b: (b.start(), events.append("serve"))),
        "piper_control.ros_bridge": SimpleNamespace(RosBridge=make_bridge),
        "control_msgs.action": SimpleNamespace(FollowJointTrajectory=object()),
        "uvicorn": SimpleNamespace(run=lambda *a, **kw: events.append("serve")),
    }
    for name, module in modules.items():
        monkeypatch.setitem(sys.modules, name, module)
    monkeypatch.setattr(__main__, "load_control_profile", lambda *a: {})
    monkeypatch.setattr(process_gc, "freeze_startup_heap", lambda: (events.append("freeze"), {})[1])
    monkeypatch.setattr(sys, "argv", ["piper_control", "--ros"]
                        + (["--http-port", "8088"] if http else [])
                        + (["--freeze-startup-heap"] if enabled else []))
    __main__.main()
    assert events == (["bridge"] + (["freeze"] if enabled else [])
                      + (["app"] if http else [])
                      + ["bridge_started", "serve", "bridge_closed", "closed", "identity_closed"])


@pytest.mark.parametrize("deferred", [False, True])
def test_application_closes_bridge_before_controller(deferred, tmp_path):
    import asyncio
    from piper_control.server import create_app

    events = []
    controller = SimpleNamespace(start=lambda: events.append("start"),
                                 close=lambda: events.append("close"),
                                 model=SimpleNamespace(asset_dir=tmp_path))
    bridge = SimpleNamespace(close=lambda: events.append("bridge_close"))
    app = create_app(controller, None if deferred else bridge)
    if deferred:
        app.state.ros_bridge = bridge

    async def serve():
        async with app.router.lifespan_context(app):
            assert events == ["start"]

    asyncio.run(serve())
    assert events == ["start", "bridge_close", "close"]


@pytest.mark.parametrize("start", [False, True])
def test_deferred_bridge_can_close_without_starting_and_cannot_restart(start):
    import threading
    from piper_control.ros_bridge import RosBridge

    ran = threading.Event()
    bridge = RosBridge.__new__(RosBridge)
    bridge._closed = bridge._started = False
    bridge._lifecycle_lock = threading.Lock()
    bridge._thread = threading.Thread(target=ran.set)
    bridge._executor = SimpleNamespace(shutdown=lambda **kw: None)
    bridge._server = SimpleNamespace(destroy=lambda: None)
    bridge._control_server = SimpleNamespace(close=lambda: None)
    bridge._state_mirror = None
    bridge._parameters = SimpleNamespace(close=lambda: None)
    bridge.node = SimpleNamespace(destroy_node=lambda: None)
    bridge._context = SimpleNamespace(ok=lambda: False)
    if start:
        bridge.start()
        bridge.start()
    bridge.close()
    bridge.close()
    assert ran.is_set() is start
    assert not bridge._thread.is_alive()
    with pytest.raises(RuntimeError, match="closed"):
        bridge.start()
