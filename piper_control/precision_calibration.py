"""Read-only commissioning from successful ros2_control write histories."""

import hashlib
import json
import time
import uuid
from collections import deque
from threading import Lock

import numpy as np
import yaml
from robot_application_toolkit.tracking_identification import fit_residual, impedance_shadow
from scipy.interpolate import BSpline


class Capture:
    """One bounded recorder per Dashboard. Never owns a control lease."""

    def __init__(self):
        self.lock = Lock()
        self.recording = None
        self.latest = None
        self.last_sequence = 0
        self.rows = deque(maxlen=60000)

    def observe(self, msg):
        state = json.loads(msg.data)
        history = state.get("tracking_reference_history", {})
        with self.lock:
            self.latest = time.monotonic(), state
            if self.recording is None or self.recording.get("error"):
                return
            meta = self.recording
            if (
                not state.get("connected")
                or state.get("errors")
                or state.get("arm_id") != meta["arm_id"]
                or state.get("gravity_sha256") != meta["gravity_sha256"]
                or state["backend"] != meta["backend"]
                or state.get("position_source") != meta["source"]
                or state.get("actuation_mode") != "mit"
                or state["impedance"]["revision"] != meta["revision"]
            ):
                meta["error"] = "控制器状态、设备或参数已改变"
                return
            records = history.get("records", [])
            if records and records[-1]["sequence"] < self.last_sequence:
                meta["error"] = "控制周期序号回退"
            for r in records:
                seq = r["sequence"]
                if seq <= self.last_sequence:
                    continue
                if seq != self.last_sequence + 1 or len(self.rows) == self.rows.maxlen:
                    meta["error"] = "反馈记录不连续或采样容量已满"
                    return
                c = r["control_cycle"]
                self.rows.append(
                    [
                        r["reference_monotonic_s"],
                        c["epoch_first_sequence"],
                        r["target_positions"],
                        r["target_velocities"],
                        c["output_rad"],
                        c["motor_rad"],
                        c["gravity_nm"],
                        c["effort_nm"],
                        c["velocities"],
                    ]
                )
                self.last_sequence = seq

    def start(self, tool):
        with self.lock:
            if self.recording is not None:
                raise ValueError("已有记录进行中")
            if not self.latest or time.monotonic() - self.latest[0] > 0.5:
                raise ValueError("等待新的 ros2_control 硬件状态")
            state = self.latest[1]
            if (
                not state.get("connected")
                or state.get("errors")
                or state.get("actuation_mode") != "mit"
                or not state.get("arm_id")
                or state["ros2_control"]["claimed"]
            ):
                raise ValueError("需要空闲、已连接的 MIT 控制器")
            records = state["tracking_reference_history"]["records"]
            self.last_sequence = records[-1]["sequence"] if records else 0
            imp = state["impedance"]
            self.rows.clear()
            self.recording = dict(
                run_id=uuid.uuid4().hex,
                arm_id=state["arm_id"],
                backend=state["backend"],
                gravity_sha256=state.get("gravity_sha256"),
                source=state["position_source"],
                end_effector=tool,
                revision=imp["revision"],
                kp=imp["stiffness"],
                kd=imp["damping"],
            )
            return dict(self.recording)

    def finish(self, run_id):
        with self.lock:
            if self.recording is None or self.recording["run_id"] != run_id:
                raise ValueError("请在开始记录的页面结束采样")
            if self.latest[1]["ros2_control"]["claimed"] and not self.recording.get("error"):
                raise ValueError("请先停止运动并等待控制器释放，再结束记录")
            result, self.recording = self.recording, None
            if time.monotonic() - self.latest[0] > 0.5:
                result["error"] = "记录结束时未收到新反馈"
            return dict(result, rows=list(self.rows))


def _samples(run):
    rows = run["rows"]
    if run.get("error") or not isinstance(rows, list) or not 120 <= len(rows) <= 60000:
        raise ValueError("记录不完整或采样量不足")
    t, epoch, q, v, output, motor, gravity, effort, measured_speed = [
        np.asarray(x) for x in zip(*rows, strict=True)
    ]
    for i, a in enumerate((t, epoch, q, v, output, motor, gravity, effort, measured_speed)):
        if (
            a.dtype.kind not in "fiu"
            or not np.isfinite(a).all()
            or a.shape != ((len(rows),) if i < 2 else (len(rows), 6))
        ):
            raise ValueError("采样字段必须包含有限数值及完整六轴数据")
    dt = np.diff(t)
    same = np.diff(epoch) == 0
    if np.any(dt <= 0) or np.any(dt[same] > 0.02):
        raise ValueError("参考时间回退或同段周期超过 20 ms")
    # Do not differentiate controller changes or interpolate across a stop.
    mask = np.r_[False, same] & (np.linalg.norm(v, axis=1) > 0.005)
    # Mask by elapsed time rather than a count of samples: jitter or a
    # different update rate must not let a lag search reach a previous epoch.
    first = np.maximum.accumulate(np.where(np.r_[True, ~same], np.arange(len(t)), 0))
    mask &= t - t[first] >= 0.025
    a = np.vstack([np.zeros(6), np.diff(v, axis=0) / dt[:, None]])
    mask &= np.max(abs(a), axis=1) <= 2.5
    if mask.sum() < 100:
        raise ValueError("需要至少 100 个连续的有界运动周期")
    return dict(
        run_id=run["run_id"],
        time=t,
        q=q,
        output=output,
        motor=motor,
        measured_speed=measured_speed,
        mask=mask,
        velocity=v[mask],
        acceleration=a[mask],
        gravity=gravity[mask],
        effort=effort[mask],
    )


def _encoder(train, test):
    # Fit only the observable interval; never extrapolate a new arm's map.
    q = train["output"][:, 1]
    keep = q != 0
    if keep.sum() < 100 or np.ptp(q[keep]) < 0.08:
        raise ValueError("J2 有效覆盖不足 0.08 rad，需双向分段采样")
    lo, hi = q[keep].min(), q[keep].max()
    knots = np.r_[
        [lo] * 3, np.linspace(lo, hi, min(60, max(4, int((hi - lo) / 0.05) + 1))), [hi] * 3
    ]
    n = len(knots) - 4
    basis = BSpline(knots, np.eye(n), 3, extrapolate=False)

    def design(data):
        x = data["output"][:, 1]
        v = data["measured_speed"][:, 1]
        ok = (x != 0) & (x >= lo) & (x <= hi) & data["mask"]
        if ok.sum() < 100 or min((v[ok] > 0.01).sum(), (v[ok] < -0.01).sum()) < 10:
            raise ValueError("J2 需要覆盖拟合区间的正反向运动")
        return np.c_[basis(x[ok]), v[ok]], (data["motor"][:, 1] - x)[ok]

    x, y = design(train)
    penalty = np.c_[np.diff(np.eye(n), n=2, axis=0), np.zeros(n - 2)]
    c = np.linalg.lstsq(np.vstack([x, penalty]), np.r_[y, np.zeros(n - 2)], rcond=None)[0]
    z, expected = design(test)
    if (
        max(abs(c[:-1])) > 0.03
        or abs(c[-1]) > 0.02
        or max(abs(3 * np.diff(c[:-1]) / (knots[4 : n + 3] - knots[1:n]))) > 0.2
    ):
        raise ValueError("J2 曲线超出偏置或单调性边界，需补采")
    return (
        dict(
            knots=knots.tolist(),
            degree=3,
            coefficients=c[:-1].tolist(),
            velocity_coefficient_s=float(c[-1]),
        ),
        dict(
            domain_rad=[lo, hi],
            validation_samples=len(z),
            validation_rms_mrad=float(1000 * np.sqrt(np.mean((z @ c - expected) ** 2))),
        ),
    )


def fit(train, validation):
    for run in (train, validation):
        for key, limit in (("kp", [500.0] * 6), ("kd", [100.0, 100.0, 100.0, 10.5, 6.8, 5.0])):
            values = np.asarray(run[key])
            if (
                values.shape != (6,)
                or values.dtype.kind not in "fiu"
                or not np.isfinite(values).all()
                or np.any(values <= 0)
                or np.any(values > limit)
            ):
                raise ValueError("增益不在 MIT 六轴可用范围")
    for field in ("arm_id", "end_effector", "backend", "source", "gravity_sha256", "kp", "kd"):
        if not train[field] or train[field] != validation[field]:
            raise ValueError("两份记录的机器人、工具、反馈源和增益必须一致")
    if train["run_id"] == validation["run_id"] or train["rows"] == validation["rows"]:
        raise ValueError("请使用独立采集的验证轮")
    a, b = _samples(train), _samples(validation)
    encoder, report = _encoder(a, b)

    def error(d, delay):
        times = d["time"][d["mask"]] - delay
        reference = np.column_stack([np.interp(times, d["time"], q) for q in d["q"].T])
        return reference - d["output"][d["mask"]]

    delay = min(np.arange(0, 0.0251, 0.0005), key=lambda s: np.mean(error(a, s) ** 2))
    for d in (a, b):
        d["error"] = error(d, delay)
    screen = fit_residual(a, b)
    lead, friction, acceleration = np.array(screen["fixed"]["coefficients"]).T
    candidate = dict(
        actuation_mode="mit",
        kp=train["kp"],
        kd=train["kd"],
        precision_mit=dict(
            version=1,
            arm_id=train["arm_id"],
            end_effector=train["end_effector"],
            integral_gain=[150, 500, 500, 100, 25, 12],
            integral_limit_nm=[1, 2, 2, 0.6, 0.4, 0.3],
            integral_rate_nm_s=[0.5, 1.5, 1.5, 0.3, 0.15, 0.08],
            integral_reference_delay_s=float(delay),
            j2_static_encoder_map=encoder,
            dynamic_position_lead_s=lead.tolist(),
            outer_correction=dict(
                gain=[1, 1, 1, 1, 1.75, 1.75],
                cutoff_hz=[5, 5, 5, 1, 2.5, 1],
                max_position_rad=[0.0025] * 4 + [0.004] * 2,
                max_torque_rate_nm_s=[15, 15, 15, 3, 3, 2],
                total_torque_limit_nm=[2.5, 2.5, 2.5, 0.6, 0.3, 0.2],
                friction_position_rad=friction.tolist(),
                friction_velocity_scale_rad_s=0.04,
                acceleration_position_s2=acceleration.tolist(),
                position_deadband_rad=[0, 0, 0, 0.0002, 0, 0.0002],
            ),
        ),
    )
    # Replay only continuous raw intervals. A missing interval resets the
    # hypothetical scheduler; it must never inherit the previous trajectory.
    g = np.asarray([row[6] for row in validation["rows"]])
    epochs = np.asarray([row[1] for row in validation["rows"]])
    cuts = np.flatnonzero(np.diff(epochs)) + 1
    ranges = np.split(np.arange(len(g)), cuts)
    steps = [
        impedance_shadow(
            g[idx],
            np.r_[0.005, np.diff(b["time"][idx])],
            train["kp"],
            train["kd"],
            [500.0] * 6,
            screen["load_center_nm"],
            screen["load_span_nm"],
        )
        for idx in ranges
    ]
    for label, arrays in zip(("kp", "kd"), zip(*steps)):
        history = np.concatenate(arrays)
        screen["shadow_" + label] = dict(
            min=history.min(axis=0).tolist(), max=history.max(axis=0).tolist()
        )
    if train["backend"] == "ros2_control_hardware" and len(train["gravity_sha256"]) == 64:
        candidate["precision_mit"]["gravity_sha256"] = train["gravity_sha256"]
    text = yaml.safe_dump(candidate, sort_keys=False, default_flow_style=None)
    return dict(
        encoder=report,
        delay_ms=float(delay * 1000),
        screening=screen,
        gravity_residual_rms_nm=np.sqrt(
            np.mean((b["effort"] - b["gravity"]) ** 2, axis=0)
        ).tolist(),
        profile=text,
        sha256=hashlib.sha256(text.encode()).hexdigest(),
        backend=train["backend"],
        arm_id=train["arm_id"],
        accepted=False,
    )


def fit_gravity(runs):
    """Identify gravity/stiction from separate slow, single-axis, reversed sweeps."""
    from .calibration import vendor_modules

    gravity, _, models, _ = vendor_modules()
    if not isinstance(runs, list) or not 1 <= len(runs) <= 6:
        raise ValueError("请提供 1–6 个单轴双向记录")
    first = runs[0]
    model = models.ArmGravityModel(arm_id=first["arm_id"], effector_model=first["end_effector"])
    cad = model
    reports = {}
    for run in runs:
        if any(run[k] != first[k] for k in ("arm_id", "end_effector", "source", "backend")):
            raise ValueError("单轴记录的设备、附件或反馈来源不一致")
        data = _samples(run)
        positions = data["output"]
        width = np.ptp(positions, axis=0)
        j = int(width.argmax())
        if width[j] < 0.08 or np.max(np.delete(width, j)) > 0.015 or j + 1 in reports:
            raise ValueError("每个轴需单独双向扫描，其他关节必须保持固定，不得重复")
        probes = []
        for row in run["rows"]:
            t, _, q, v, output, _, _, effort, measured_speed = row
            if (
                not 0.01 <= abs(v[j]) <= 0.12
                or abs(measured_speed[j]) > 0.15
                or abs(measured_speed[j] - v[j]) > 0.03
                or output[j] == 0
            ):
                continue
            probes.append(
                gravity.ProbeSample(
                    t,
                    j + 1,
                    1 if v[j] > 0 else -1,
                    q[j],
                    output[j],
                    measured_speed[j],
                    effort[j],
                    0.0,
                    cad.torques(output)[j],
                    tuple(output),
                )
            )
        if min(sum(s.direction == d for s in probes) for d in (-1, 1)) < 25:
            raise ValueError("需要正反各至少 25 个低速实测样本")
        report = gravity.identify_joint_gravity(probes, torque_source="motor_torque")
        model = model.with_joint(j + 1, report.model)
        reports[j + 1] = dict(
            samples=len(probes),
            rms_before_nm=report.rmse_cad,
            rms_fit_nm=report.rmse_calibrated,
            stiction_nm=report.static_friction_mean,
        )
    return dict(
        model=yaml.safe_dump(model.to_dict(), sort_keys=False),
        axes=reports,
        backend=first["backend"],
        arm_id=first["arm_id"],
        accepted=False,
    )
