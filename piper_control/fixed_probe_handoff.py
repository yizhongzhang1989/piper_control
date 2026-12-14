"""Fixed-target diagnostic handoff; never weakens native reference immutability."""
import copy

import numpy as np


def requested_fixed_target(points, joint_names, expected_names):
    if joint_names is not None and list(joint_names) != list(expected_names):
        raise ValueError("Fixed probe requires the configured joint order")
    if not isinstance(points, list) or len(points) != 2:
        raise ValueError("Fixed probe requires two constant 0/18 s points")
    if [p.get("time_from_start") for p in points] != [0., 18.]:
        raise ValueError("Fixed probe requires two constant 0/18 s points")
    q = np.asarray([p.get("positions") for p in points], dtype=float)
    v = np.asarray([p.get("velocities") for p in points], dtype=float)
    if q.shape != (2, 6) or v.shape != (2, 6) or not np.isfinite(q).all() or not np.isfinite(v).all():
        raise ValueError("Fixed probe requires finite six-axis position/velocity")
    if np.max(np.abs(q[1] - q[0])) > 1e-9 or np.max(np.abs(v)) > 1e-9:
        raise ValueError("Fixed probe request must be a constant zero-velocity target")
    for point in points:
        if "accelerations" in point:
            acceleration = np.asarray(point["accelerations"], dtype=float)
            if acceleration.shape != (6,) or not np.isfinite(acceleration).all() or np.max(np.abs(acceleration)) > 1e-9:
                raise ValueError("Fixed probe request must have finite zero acceleration")
    return q[0].copy()


def captured_fixed_target(state, requested, model, started_unix, started_monotonic, now_unix):
    """Return fresh native capture evidence, or None while waiting before torque onset."""
    if not state.get("connected") or not state.get("enabled") or state.get("errors"):
        raise RuntimeError("Fixed probe handoff requires fresh healthy enabled feedback")
    age = state.get("feedback_age", float("inf"))
    if not np.isfinite(age) or not 0 <= age < .2:
        raise RuntimeError("Fixed probe handoff feedback is stale")
    control = state.get("ros2_control", {})
    if not control.get("armed") or control.get("stopping"):
        raise RuntimeError("Fixed probe handoff lost the command gate")
    probe = state.get("fixed_target_torque_probe", {})
    if not probe.get("configured") or probe.get("last_rejection"):
        raise RuntimeError("Fixed probe handoff configuration or fault changed")
    if not control.get("claimed") or not probe.get("active"):
        return None
    start = probe.get("started_monotonic_s", 0.)
    elapsed = probe.get("elapsed_s", float("inf"))
    if not np.isfinite([start, elapsed]).all() or start < started_monotonic or not 0 <= elapsed < .5:
        raise RuntimeError("Fixed probe capture is not from this initial ownership interval")
    if probe.get("request_nm") != [0.] * 6 or probe.get("position_offset_rad", [0.] * 6) != [0.] * 6:
        raise RuntimeError("Fixed probe handoff must finish before torque onset")
    q = np.asarray(probe.get("reference_positions"), dtype=float)
    measured = np.asarray(state.get("positions"), dtype=float)
    if q.shape != (6,) or measured.shape != (6,) or not np.isfinite([q, measured]).all():
        raise RuntimeError("Invalid native fixed probe capture")
    if np.max(np.abs(q - requested)) > .00101 or np.max(np.abs(measured - q)) > .00101:
        raise RuntimeError("Fixed probe capture moved beyond one motor position code")
    tcp_delta = float(np.linalg.norm(model.forward(q)[:3, 3] - model.forward(requested)[:3, 3]))
    if tcp_delta > .00075:
        raise RuntimeError("Fixed probe capture exceeds the combined TCP handoff budget")
    timing = state.get("feedback_timing", {})
    published = timing.get("published_unix_s", 0.)
    if not started_unix <= timing.get("sample_unix_s", 0.) <= published <= now_unix + 1e-6:
        return None
    records = [r for r in state.get("tracking_reference_history", {}).get("records", [])
               if r.get("reference_monotonic_s", 0.) >= start]
    if len(records) < 2:
        return None
    a, b = records[-2:]
    for record in (a, b):
        if np.max(np.abs(np.asarray(record["target_positions"]) - q)) > 1e-9 or np.max(np.abs(record["target_velocities"])) > 1e-9:
            raise RuntimeError("Native capture and successful write reference disagree")
        if record.get("control_cycle", {}).get("fixed_target_probe_torque_nm") != [0.] * 6:
            raise RuntimeError("Fixed probe successful write already contains excitation")
    if b["sequence"] != a["sequence"] + 1 or not 0 < b["reference_unix_s"] - a["reference_unix_s"] <= .02:
        raise RuntimeError("Fixed probe capture write history is discontinuous")
    if a["control_cycle"]["epoch_first_sequence"] != b["control_cycle"]["epoch_first_sequence"]:
        raise RuntimeError("Fixed probe capture changed ownership epoch")
    if not 0 <= now_unix - b["reference_unix_s"] < .2:
        raise RuntimeError("Fixed probe capture successful write is stale")
    return dict(requested_positions=np.asarray(requested).tolist(), captured_positions=q.tolist(),
                capture_started_monotonic_s=start, published_unix_s=published,
                successful_reference_records=copy.deepcopy([a, b]), tcp_delta_m=tcp_delta,
                joint_delta_rad=(q - requested).tolist(),
                scope="Single bounded capture after controller activation, before excitation; native immutable-reference check unchanged")
