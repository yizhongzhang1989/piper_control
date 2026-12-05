"""Explicit bounded-hold adoption, separate from stationary gain acceptance.

This consumes fresh, unfiltered received-frame statistics. It never commands a
gain or position and does not certify stopping, positioning or contact accuracy.
The original derating intent, including failed predecessors, remains embedded.
"""

from __future__ import annotations

import copy
import math
import time

from . import holding_damping as holding
from .backends.hold_gain_preflight import _six

KIND = "bounded_derating_hold_v1"
SCOPE = "runtime gain adoption; not stationary, physical accuracy or contact acceptance"


def limits(axis):
    peak = [0.02] * 6
    peak[axis] = 0.18
    return dict(
        peak_velocity_rad_s=peak,
        speed_rms_rad_s=0.01,
        current_ac_rms_a=0.02,
        motor_range_rad=0.0015,
        output_range_rad=0.0005,
        motor_excursion_rad=0.002,
        output_excursion_rad=0.0005,
        minimum_rate_hz=80.0,
    )


def check_statistics(monitor, request, *, complete=False):
    """Validate every frame's accumulated extrema; RMS uses the entire window."""
    if (
        monitor.get("armed") is not True
        or monitor.get("ready") is not True
        or monitor.get("limit_rad_s") != 0.18
        or monitor.get("event") is not None
        or monitor.get("generation") != request.get("monitor_generation")
    ):
        raise RuntimeError("Bounded adoption received-frame monitor failed")
    s = monitor["statistics"]
    if s.get("version") != 1 or s.get("error") is not None:
        raise RuntimeError("Bounded adoption requires complete raw motor/output statistics")
    bound = request["limits"]
    # Capture time and frame extrema share the receiver lock. The controller's
    # cycle start can precede newly received frames and is not their age clock.
    sampled = monitor.get("sampled_monotonic")
    if type(sampled) not in (int, float) or not math.isfinite(sampled):
        raise RuntimeError("Bounded adoption requires the receiver snapshot time")
    if (
        type(monitor.get("generation")) is not int
        or monitor["generation"] < 1
        or type(request.get("monitor_generation")) is not int
    ):
        raise RuntimeError("Bounded adoption monitor generation invalid")
    counts = monitor["received_counts"]
    output_counts = s["output_counts"]
    if (
        len(counts) != 6
        or len(output_counts) != 6
        or any(type(n) is not int or n < 1 for n in counts + output_counts)
    ):
        raise RuntimeError("Bounded adoption requires all six motor and output frame groups")
    peaks = _six(monitor["peak_abs_velocity_rad_s"])
    for v, limit in zip(peaks, bound["peak_velocity_rad_s"]):
        if not 0 <= v <= limit:
            raise RuntimeError("Bounded adoption per-axis peak velocity exceeded")
    spans = []
    for name, baseline, range_key, excursion_key, numbers in (
        ("motor", request["motor_positions"], "motor_range_rad", "motor_excursion_rad", counts),
        (
            "output",
            request["output_positions"],
            "output_range_rad",
            "output_excursion_rad",
            output_counts,
        ),
    ):
        low, high = _six(s[name + "_min_rad"]), _six(s[name + "_max_rad"])
        first, last = _six(s[name + "_first_monotonic"]), _six(s[name + "_last_monotonic"])
        for lo, hi, origin, start, end, count in zip(low, high, baseline, first, last, numbers):
            if (
                hi < lo
                or hi - lo > bound[range_key]
                or max(abs(lo - origin), abs(hi - origin)) > bound[excursion_key]
            ):
                raise RuntimeError("Bounded adoption " + name + " position envelope exceeded")
            if start <= monitor["armed_monotonic"] or end < start:
                raise RuntimeError("Bounded adoption frame timestamps invalid")
            if not 0 <= sampled - end <= 0.03:
                raise RuntimeError("Bounded adoption raw feedback stale")
            span = end - start
            spans.append(span)
            if complete and (
                span < request["observation_s"] or count < bound["minimum_rate_hz"] * span
            ):
                raise RuntimeError("Bounded adoption duration or frame coverage insufficient")
    for key, limit in (
        ("speed_rms_rad_s", bound["speed_rms_rad_s"]),
        ("current_ac_rms_a", bound["current_ac_rms_a"]),
    ):
        values = _six(s[key])
        if any(v < 0 or complete and v > limit for v in values):
            raise RuntimeError("Bounded adoption " + key + " exceeded")
    return min(spans)


def validate_record(record):
    original = record["bounded_source"]
    if original["schema_version"] not in (5, 6, 10) or original["requires_restore"] is not True:
        raise ValueError("Bounded adoption requires an original locked derating record")
    holding.validate_intent_record(original, record["identity"])
    for key in original:
        if key not in ("schema_version", "requires_restore") and record.get(key) != original[key]:
            raise ValueError("Bounded adoption changed its original derating evidence")
    request = record["bounded_adoption_request"]
    completed = original.get("completed_transition")
    if (
        not isinstance(completed, dict)
        or completed.get("restoring") is not False
        or request["kind"] != KIND
        or request["scope"] != SCOPE
        or request["experiment_id"] != original["id"]
        or any(request[k] != completed[k] for k in ("kp", "kd"))
        or request["native_identity"] != original["gain_observation"]["native_identity"]
        or type(request["observation_s"]) not in (int, float)
        or not math.isfinite(request["observation_s"])
        or not 300 <= request["observation_s"] <= 360
        or request["limits"] != limits(original["derating_limits"]["axis"])
    ):
        raise ValueError("Invalid bounded adoption request")
    for key in ("motor_positions", "output_positions", "efforts"):
        _six(request[key])
    for key in ("motor_positions", "output_positions"):
        if not holding.near(request[key], original["physical_anchor"][key], 0.005):
            raise ValueError("Bounded adoption baseline left the original physical envelope")
    if (
        not isinstance(record.get("bounded_adoption_history", []), list)
        or len(record.get("bounded_adoption_history", [])) > 8
    ):
        raise ValueError("Invalid bounded adoption observation history")
    adopted = record.get("bounded_adoption")
    if adopted is not None:
        if (
            record["requires_restore"]
            or any(adopted.get(k) != v for k, v in request.items())
            or adopted.get("stationary_verified") is not False
            or adopted.get("physical_accuracy_verified") is not False
            or type(adopted.get("observed_s")) not in (int, float)
            or not math.isfinite(adopted["observed_s"])
            or adopted["observed_s"] < request["observation_s"]
        ):
            raise ValueError("Invalid bounded adoption result")
        check_statistics(adopted["monitor"], request, complete=True)
    elif not record["requires_restore"]:
        raise ValueError("Bounded adoption cannot unlock without full received-frame evidence")


def start(owner, experiment_id, target_kp, target_kd, native_identity, observation_s):
    if (
        not owner.locked
        or owner.active
        or not owner.derating
        or owner.record is None
        or owner.record["id"] != experiment_id
    ):
        raise RuntimeError("Bounded adoption requires this inactive locked derating endpoint")
    if (
        type(observation_s) not in (int, float)
        or not math.isfinite(observation_s)
        or not 300 <= observation_s <= 360
        or not owner.b.velocity_guard_available
    ):
        raise ValueError("Bounded adoption requires 300..360 seconds of received frames")
    source = copy.deepcopy(owner.record.get("bounded_source", owner.record))
    selected = dict(kp=list(_six(target_kp)), kd=list(_six(target_kd)))
    completed = source.get("completed_transition")
    if (
        not isinstance(completed, dict)
        or completed.get("restoring") is not False
        or any(completed[k] != v for k, v in selected.items())
        or native_identity != source["gain_observation"]["native_identity"]
    ):
        raise RuntimeError(
            "Bounded adoption requires the exact completed endpoint and native identity"
        )
    witness = holding.NativeGainWitness(native_identity)
    witness.check()
    value = owner._observe()
    owner._check_anchor(value)
    if (
        not owner._acknowledged(value)
        or selected["kp"] != list(owner.b.raw.kp)
        or selected["kd"] != list(owner.b.raw.kd)
    ):
        raise RuntimeError("Bounded adoption native gains are not confirmed")
    monitor = owner.b.velocity_guard_status()
    if monitor.get("statistics", {}).get("version") != 1:
        raise RuntimeError("Bounded adoption raw frame statistics unavailable")
    # A new explicit request can reobserve only its own interrupted monitor;
    # preserve its complete event below before starting a fresh generation.
    own_previous = (
        owner.record["schema_version"] == 11
        and monitor["armed"]
        and monitor["limit_rad_s"] == 0.18
        and monitor["generation"]
        == owner.record["bounded_adoption_request"].get("monitor_generation")
    )
    if (
        monitor.get("event") is not None
        and not own_previous
        or monitor["armed"]
        and monitor["limit_rad_s"] != owner.monitor_limit
        and not own_previous
    ):
        raise RuntimeError("Bounded adoption cannot clear an unrelated or faulted monitor")
    request = dict(
        kind=KIND,
        scope=SCOPE,
        experiment_id=experiment_id,
        **selected,
        native_identity=copy.deepcopy(native_identity),
        observation_s=float(observation_s),
        requested_unix=time.time(),
        limits=limits(source["derating_limits"]["axis"]),
        monitor_generation=None,
        motor_positions=list(value["motor_positions"]),
        output_positions=list(value["output_positions"]),
        efforts=list(value["state"]["efforts"]),
        previous_monitor=copy.deepcopy(monitor),
        previous_error=owner.error,
    )
    if any(
        abs(v) > limit
        for v, limit in zip(value["motor_velocity"], request["limits"]["peak_velocity_rad_s"])
    ):
        raise RuntimeError("Bounded adoption initial velocity exceeds its declared envelope")
    record = dict(
        source, schema_version=11, bounded_source=source, bounded_adoption_request=request
    )
    # Keep the previous request/result when explicitly reobserving after stop or
    # lease loss. No replayed statistics contribute to the fresh observation.
    history = copy.deepcopy(owner.record.get("bounded_adoption_history", []))
    if owner.record["schema_version"] == 11:
        history.append(
            dict(
                request=owner.record["bounded_adoption_request"],
                last_observation=copy.deepcopy(owner.acceptance),
                error=owner.error,
            )
        )
    if len(history) > 8:
        raise RuntimeError("Bounded adoption requires review after eight interrupted observations")
    record["bounded_adoption_history"] = history
    validate_record(record)
    owner._persist(record)
    owner.record = record
    owner.acceptance = copy.deepcopy(request)
    owner.acceptance_witness = witness
    owner.acceptance_requested_at = owner.clock()
    owner.active = owner.accepting = True
    owner.bounded_monitoring = True
    owner.status, owner.error = "verifying_bounded_hold", None
    try:
        if monitor["armed"]:
            owner.b.configure_velocity_guard(None)
        owner.b.configure_velocity_guard(0.18)
        owner.acceptance_generation = owner.b.velocity_guard_status()["generation"]
        request["monitor_generation"] = owner.acceptance_generation
        owner.acceptance["monitor_generation"] = owner.acceptance_generation
        owner._persist(record)
    except Exception as exc:
        owner.stop(str(exc))
        raise
    owner._invalidate_settings()
    return owner.snapshot()


def tick(owner, now):
    try:
        owner.acceptance_witness.check()
        monitor = owner.b.velocity_guard_status()
        if (
            not monitor["armed"]
            or monitor["limit_rad_s"] != 0.18
            or monitor["generation"] != owner.acceptance_generation
            or monitor["event"] is not None
        ):
            raise RuntimeError("Bounded adoption monitor changed or faulted")
        if not monitor["ready"] or not all(monitor["statistics"]["output_counts"]):
            if now - owner.acceptance_requested_at > 1:
                raise RuntimeError("Bounded adoption feedback acknowledgement timed out")
            return
        value = owner._observe()
        owner._check_anchor(value)
        if (
            not owner._acknowledged(value)
            or list(owner.b.raw.kp) != owner.acceptance["kp"]
            or list(owner.b.raw.kd) != owner.acceptance["kd"]
            or not holding.near(
                value["state"]["positions"], owner.acceptance["output_positions"], 0.0005
            )
            or not holding.near(value["state"]["efforts"], owner.acceptance["efforts"], 0.3)
        ):
            raise RuntimeError("Bounded adoption held endpoint or measured output/effort changed")
        monitor = owner.b.velocity_guard_status()
        elapsed = check_statistics(monitor, owner.acceptance)
        owner.acceptance["observed_s"] = elapsed
        if elapsed < owner.acceptance["observation_s"]:
            return
        check_statistics(monitor, owner.acceptance, complete=True)
        adopted = dict(
            owner.record["bounded_adoption_request"],
            observed_s=elapsed,
            completed_unix=time.time(),
            monitor=copy.deepcopy(monitor),
            stationary_verified=False,
            physical_accuracy_verified=False,
        )
        record = dict(owner.record, requires_restore=False, bounded_adoption=adopted)
        validate_record(record)
        # No gain or target changes. Failure to persist keeps the recovery lock.
        owner.b.configure_velocity_guard(None)
        owner._persist(record)
        owner.record = record
        owner.c._velocity_guard_event = None
        owner.active = owner.accepting = owner.locked = False
        owner.status, owner.error = "adopted_bounded_hold", None
        owner._invalidate_settings()
    except Exception as exc:
        owner.stop(str(exc))
        raise
