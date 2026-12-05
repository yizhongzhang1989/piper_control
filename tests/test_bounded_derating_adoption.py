"""Received-frame bounded adoption tests; injected encoders, no hardware IO."""

import copy
import json
import math
import struct

import pytest
from fastapi.testclient import TestClient
from piper_control.holding_damping import read_intent
from piper_control.server import create_app
from robot_application_toolkit.control_lease import control_scope
from test_damping_derating import EFFORT, DeratingRaw
from test_declared_holding_damping import IDENTITY
from test_declared_holding_damping import witness as witness
from test_holding_stiffness import build


@pytest.fixture
def endpoint(tmp_path, request):
    request.getfixturevalue("witness")
    e = build(tmp_path, DeratingRaw())
    e.raw.velocity = [0.0] * 6
    e.receiver.refresh()
    token = e.c.acquire_control("bounded-test", 30)["token"]
    target = list(e.raw.kd)
    target[3] -= 0.1
    with control_scope(token):
        result = e.c.derate_holding_damping(target, IDENTITY, EFFORT, duration_s=2.0)
    e.tick(800)
    assert not e.c._holding_damping.active and e.raw.kd == target
    e.token, e.experiment, e.target = token, result["id"], target
    try:
        yield e
    finally:
        e.c.close()


def adopt(e, **kwargs):
    with control_scope(e.token):
        return e.c.holding_derating_adopt(e.experiment, e.raw.kp, e.target, IDENTITY, **kwargs)


def window(e, seconds, pulse=False, current=False):
    """Feed all raw frames; sparse controller ticks also exercise between-tick peaks."""
    for i in range(round(seconds * 100)):
        e.now[0] = math.nextafter(e.now[0] + 0.01, math.inf)
        if pulse:
            e.raw.velocity[3] = 0.1 if i % 500 == 10 else 0.0
        e.receiver.refresh()
        if current:
            # A second, monotonically ordered motor frame only on the selected
            # axis; AC RMS is based on actual raw current units.
            e.receiver.cache.update(
                0x254,
                struct.pack(">hhi", 0, 50 if i % 2 else -50, round(e.raw.q[3] * 1000)),
                e.now[0] + 0.0001,
                e.now[0] + 0.0001,
            )
            e.now[0] += 0.0002
        if i % 100 == 99:
            with control_scope(e.token):
                e.c.renew_control(30)
            e.c._tick(e.now[0], 0.01)
    e.tick()


def test_full_fresh_window_adopts_only_configuration_with_raw_pulses(endpoint, tmp_path):
    e = endpoint
    source = json.loads(e.raw.path.read_text())
    before = (copy.deepcopy(e.c.frames()), list(e.b.integral.bias), list(e.b.mapper.offset))
    result = adopt(e)
    assert result["status"] == "verifying_bounded_hold" and result["requires_restore"]
    window(e, 299, pulse=True)
    assert e.c._holding_damping.locked
    window(e, 2, pulse=True)
    state = e.c.state()
    assert state["holding_damping"]["status"] == "adopted_bounded_hold"
    assert not state["holding_damping"]["requires_restore"]
    record = read_intent(e.raw.path, e.c._holding_damping.identity())
    assert record["bounded_source"] == source
    result = record["bounded_adoption"]
    assert result["stationary_verified"] is result["physical_accuracy_verified"] is False
    assert result["monitor"]["peak_abs_velocity_rad_s"][3] == 0.1
    assert 0 < result["monitor"]["statistics"]["speed_rms_rad_s"][3] < 0.01
    assert (e.c.frames(), list(e.b.integral.bias), list(e.b.mapper.offset)) == before
    assert e.raw.kd == e.target and not state["motor_velocity_guard"]["armed"]
    assert e.c._plan is None
    payload = e.raw.path.read_bytes()
    for mutate in (
        lambda r: r["bounded_adoption"].update(stationary_verified=True),
        lambda r: r["bounded_adoption"]["monitor"]["statistics"]["speed_rms_rad_s"].__setitem__(
            3, 0.011
        ),
        lambda r: r["bounded_adoption"]["monitor"]["statistics"]["current_ac_rms_a"].__setitem__(
            3, 0.021
        ),
        lambda r: r["bounded_adoption"]["monitor"]["received_counts"].__setitem__(3, 1),
        lambda r: r["bounded_adoption"]["monitor"].update(generation=999),
        lambda r: r["bounded_adoption"]["monitor"]["statistics"]["output_min_rad"].__setitem__(
            3, 0.0
        ),
    ):
        bad = copy.deepcopy(record)
        mutate(bad)
        e.raw.path.write_text(json.dumps(bad))
        with pytest.raises((ValueError, RuntimeError)):
            read_intent(e.raw.path, e.c._holding_damping.identity())
    e.raw.path.write_bytes(payload)
    e.c.close()
    restarted = build(tmp_path, e.raw)
    try:
        assert not restarted.c._holding_damping.locked
        assert restarted.c._holding_damping.status == "adopted_bounded_hold"
        assert not restarted.c.state()["motor_velocity_guard"]["armed"]
    finally:
        restarted.c.close()


@pytest.mark.parametrize(
    "kind", ["motor_position", "output_position", "selected_peak", "other_peak", "output_gap"]
)
def test_between_tick_raw_excursions_cannot_hide_in_latest_feedback(endpoint, kind):
    e = endpoint
    adopt(e)
    window(e, 0.1)
    t = e.now[0]
    if kind in ("motor_position", "selected_peak", "other_peak"):
        i = 2 if kind == "other_peak" else 3
        q = round(e.raw.q[i] * 1000)
        velocity = 181 if kind == "selected_peak" else 21 if kind == "other_peak" else 0
        e.receiver.cache.update(
            0x251 + i,
            struct.pack(">hhi", velocity, 0, q + (2 if kind == "motor_position" else 0)),
            t + 0.001,
            t + 0.001,
        )
        e.receiver.cache.update(0x251 + i, struct.pack(">hhi", 0, 0, q), t + 0.002, t + 0.002)
    elif kind == "output_position":
        q = [round(math.degrees(v) * 1000) for v in e.raw.q[2:4]]
        e.receiver.cache.update(0x2A6, struct.pack(">ii", q[0], q[1] + 40), t + 0.001, t + 0.001)
        e.receiver.cache.update(0x2A6, struct.pack(">ii", *q), t + 0.002, t + 0.002)
    else:
        e.now[0] += 0.04
        # Motor frames stay fresh while an output frame group is missing.
        for i in range(6):
            e.receiver.cache.velocity_guard.stamps[i] = e.now[0] - 0.01
        e.receiver.refresh()
    e.tick(2)
    assert e.c._holding_damping.locked and not e.c._holding_damping.active
    assert e.raw.kd == e.target
    assert json.loads(e.raw.path.read_text())["requires_restore"]


@pytest.mark.parametrize("kind", ["rms", "current"])
def test_full_window_rms_and_current_are_not_replaced_by_latest_zero(endpoint, kind):
    e = endpoint
    adopt(e)
    if kind == "rms":
        e.raw.velocity[3] = 0.011
    window(e, 301, current=kind == "current")
    assert e.c._holding_damping.locked and not e.c._holding_damping.active
    assert ("speed_rms" if kind == "rms" else "current_ac_rms") in e.c._holding_damping.error


@pytest.mark.parametrize("boundary", ["stop", "release", "expiry", "restart"])
def test_interruption_never_reuses_previous_window_or_resumes_automatically(
    endpoint, tmp_path, boundary
):
    e = endpoint
    adopt(e)
    window(e, 1)
    if boundary == "stop":
        e.c.stop()
    elif boundary == "release":
        with control_scope(e.token):
            e.c.release_control()
    elif boundary == "expiry":
        e.now[0] += 31
        e.receiver.refresh()
        e.tick()
    else:
        e.c.close()
        e = build(tmp_path, e.raw)
        e.experiment, e.target = endpoint.experiment, endpoint.target
    try:
        assert e.c._holding_damping.locked and not e.c._holding_damping.active
        e.tick(2)
        assert not e.c._holding_damping.active and e.raw.kd == e.target
        e.token = e.c.acquire_control("fresh-bounded-observation", 30)["token"]
        adopt(e)
        window(e, 1)
        assert e.c._holding_damping.acceptance["observed_s"] < 2
        assert e.c._holding_damping.locked
    finally:
        if boundary == "restart":
            e.c.close()


def test_owned_peak_fault_is_preserved_before_explicit_new_observation(endpoint):
    e = endpoint
    adopt(e)
    e.raw.velocity[3] = 0.181
    e.tick()
    event = copy.deepcopy(e.c.state()["motor_velocity_guard"]["event"])
    assert event and not e.c._holding_damping.active
    e.raw.velocity[3] = 0.0
    e.tick()
    adopt(e)
    request = json.loads(e.raw.path.read_text())["bounded_adoption_request"]
    assert request["previous_monitor"]["event"] == event
    assert request["monitor_generation"] > event["generation"]
    assert len(json.loads(e.raw.path.read_text())["bounded_adoption_history"]) == 1


@pytest.mark.parametrize("bad", [299.0, 361.0, True, float("nan")])
def test_short_or_invalid_window_cannot_change_record(endpoint, bad):
    before = endpoint.raw.path.read_bytes()
    with pytest.raises(ValueError):
        adopt(endpoint, observation_s=bad)
    assert endpoint.raw.path.read_bytes() == before


def test_request_and_completion_persistence_failures_leave_original_hold_locked(
    endpoint, monkeypatch
):
    e = endpoint
    original = e.raw.path.read_bytes()
    persist = e.c._holding_damping._persist
    monkeypatch.setattr(
        e.c._holding_damping, "_persist", lambda r: (_ for _ in ()).throw(OSError("disk failure"))
    )
    with pytest.raises(OSError):
        adopt(e)
    assert e.raw.path.read_bytes() == original and e.c._holding_damping.locked
    monkeypatch.setattr(e.c._holding_damping, "_persist", persist)
    adopt(e)
    monkeypatch.setattr(
        e.c._holding_damping, "_persist", lambda r: (_ for _ in ()).throw(OSError("disk failure"))
    )
    window(e, 301)
    assert e.c._holding_damping.locked and not e.c._holding_damping.active
    assert json.loads(e.raw.path.read_text())["requires_restore"]


def test_saved_unlock_without_new_evidence_is_rejected(endpoint):
    e = endpoint
    adopt(e)
    record = json.loads(e.raw.path.read_text())
    for mutate in (
        lambda r: r.update(requires_restore=False),
        lambda r: r["bounded_adoption_request"].update(observation_s=5.0),
        lambda r: r["bounded_adoption_request"]["limits"].update(motor_range_rad=0.1),
        lambda r: r["anchor"]["actuator"].__setitem__(3, 0.0),
    ):
        bad = copy.deepcopy(record)
        mutate(bad)
        e.raw.path.write_text(json.dumps(bad))
        with pytest.raises((RuntimeError, ValueError)):
            read_intent(e.raw.path, e.c._holding_damping.identity())
    e.raw.path.write_text(json.dumps(record))


def test_http_stays_explicit_and_standard_stationary_acceptance_is_unchanged(endpoint):
    e = endpoint
    client = TestClient(create_app(e.c))
    payload = dict(
        experiment_id=e.experiment, target_kp=e.raw.kp, target_kd=e.target, native_identity=IDENTITY
    )
    assert (
        client.post("/api/experimental/holding-damping/adopt-bounded", json=payload).status_code
        == 409
    )
    payload["observation_s"] = 5.0
    assert (
        client.post("/api/experimental/holding-damping/adopt-bounded", json=payload).status_code
        == 422
    )
    e.raw.velocity[3] = 0.03
    e.tick()
    with control_scope(e.token), pytest.raises(RuntimeError, match="stationary"):
        e.c.holding_gains_accept(e.experiment, e.raw.kp, e.target, IDENTITY)
    adopt(e)
    with control_scope(e.token), pytest.raises(RuntimeError):
        e.c.movej(list(e.raw.q))


def test_received_frames_after_cycle_start_use_the_atomic_receiver_snapshot(endpoint):
    e = endpoint
    adopt(e)
    cycle_start = e.now[0]
    e.now[0] += 0.01
    e.receiver.refresh()
    # The RX thread can advance between the controller's initial timestamp and
    # its locked statistics read. Fresh frames must not become "future" data.
    e.c._holding_damping._acceptance_tick(cycle_start)
    assert e.c._holding_damping.active and e.c._holding_damping.error is None
    monitor = e.b.velocity_guard_status()
    assert monitor["sampled_monotonic"] == e.now[0]
    assert min(monitor["statistics"]["motor_last_monotonic"]) > cycle_start


@pytest.mark.parametrize("offset", [-0.001, 0.031])
def test_statistics_still_reject_genuinely_future_or_stale_snapshot_frames(endpoint, offset):
    from piper_control.bounded_derating_adoption import check_statistics

    e = endpoint
    adopt(e)
    window(e, 0.1)
    monitor = e.b.velocity_guard_status()
    monitor["sampled_monotonic"] = max(monitor["statistics"]["motor_last_monotonic"]) + offset
    with pytest.raises(RuntimeError, match="raw feedback stale"):
        check_statistics(monitor, e.c._holding_damping.acceptance)
