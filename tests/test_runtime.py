"""Repeated launch/terminal signals must not interrupt shutdown handoff."""

import signal
from types import SimpleNamespace

import pytest

from piper_control.runtime import serve_ros, startup_stop_signals


@pytest.mark.parametrize("stop_signal", [signal.SIGINT, signal.SIGTERM])
def test_startup_stop_unwinds_once_and_keeps_cleanup_uninterrupted(stop_signal):
    previous = {sig: signal.getsignal(sig) for sig in (signal.SIGINT, signal.SIGTERM)}
    events = []
    with startup_stop_signals():
        with pytest.raises(KeyboardInterrupt):
            try:
                signal.raise_signal(stop_signal)
            finally:
                signal.raise_signal(signal.SIGINT)
                signal.raise_signal(signal.SIGTERM)
                events.append("cleanup_complete")
    assert events == ["cleanup_complete"]
    assert {sig: signal.getsignal(sig) for sig in previous} == previous


@pytest.mark.parametrize("second_signal", [signal.SIGINT, signal.SIGTERM])
def test_shutdown_completes_before_signal_handlers_are_restored(second_signal):
    events = []
    previous = {sig: signal.getsignal(sig) for sig in (signal.SIGINT, signal.SIGTERM)}

    def close_bridge():
        signal.raise_signal(second_signal)
        events.append("bridge_closed")

    controller = SimpleNamespace(start=lambda: events.append("started"),
                                 close=lambda: events.append("hold_handed_off"))
    bridge = SimpleNamespace(start=lambda: signal.raise_signal(signal.SIGINT),
                             close=close_bridge,
                             node=SimpleNamespace(get_namespace=lambda: "/test_shutdown"))
    serve_ros(controller, bridge)
    assert events == ["started", "bridge_closed", "hold_handed_off"]
    assert {sig: signal.getsignal(sig) for sig in previous} == previous


def test_dashboard_duplicate_sigint_keeps_graceful_lifespan_shutdown():
    import uvicorn
    from piper_control.dashboard import DashboardServer

    server = DashboardServer(uvicorn.Config(app=None))
    server.handle_exit(signal.SIGINT, None)
    server.handle_exit(signal.SIGINT, None)
    assert server.should_exit
    assert not server.force_exit
