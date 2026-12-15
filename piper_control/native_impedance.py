"""Piper MIT gains in native 12-bit codes. Pure planning; never opens CAN."""

import math
from dataclasses import dataclass
from pathlib import Path


@dataclass(frozen=True)
class NativeImpedance:
    """A reviewed wire baseline, not inferred physical motor constants.

    Keep damping codes fixed. Use either relative scale/trim or a native
    offset and a bilateral span about the reference inertia.
    """

    kp_codes: tuple
    kd_codes: tuple
    inertia_ref: tuple
    stiffness_scale: float = 1.0
    inertia_trim: float = 0.0
    slew_per_s: float = 0.02
    kp_delta: float = 0.0
    kp_span: float = 0.0

    def __post_init__(self):
        for key in ("kp_codes", "kd_codes", "inertia_ref"):
            a = tuple(getattr(self, key))
            if len(a) != 6:
                raise ValueError("Six axes required")
            object.__setattr__(self, key, a)
        if any(type(x) is not int or not 1 <= x < 4095 for x in self.kp_codes):
            raise ValueError("Invalid native stiffness code")
        if any(type(x) is not int or not 2048 < x < 4095 for x in self.kd_codes):
            raise ValueError("Expected positive native damping codes")
        for value, lo, hi in [
            (self.stiffness_scale, 0.75, 1.25),
            (self.kp_delta, -5.0, 5.0),
            (self.kp_span, 0.0, 5.0),
            (self.inertia_trim, 0.0, 0.02),
            (self.slew_per_s, 0.001, 0.02),
            *((x, 1e-6, 10.0) for x in self.inertia_ref),
        ]:
            if type(value) not in (int, float) or not lo <= value <= hi:
                raise ValueError("Native schedule outside commissioning envelope")

        if abs(self.kp_delta) + self.kp_span > 5 or (
            (self.kp_delta or self.kp_span) and (self.stiffness_scale != 1 or self.inertia_trim)
        ):
            raise ValueError("Native Kp offset/span cannot stack with scale or trim")
        scales = (24.75, 24.75, 28.41, 2.10, 1.36, 1.0)
        ceilings = (750.0, 750.0, 750.0, 500.0, 500.0, 500.0)
        for base, kd, scale, limit in zip(self.kp_codes, self.kd_codes, scales, ceilings):
            low, high = self.code_bounds(base)
            if (
                low < 1
                or high >= 4095
                or base * 500 / 4095 * scale > 500
                or high * 500 / 4095 * scale > limit
                or (kd * 10 / 4095 - 5) * scale > 100
            ):
                raise ValueError("Native gain exceeds the configured joint envelope")

    def _factor(self, base, ratio):
        if self.kp_delta or self.kp_span:
            shift = self.kp_delta + self.kp_span * min(1.0, max(-1.0, (ratio - 1.0) / 0.20))
            return 1.0 + shift * 4095 / (500 * base)
        return max(
            0.75,
            self.stiffness_scale - self.inertia_trim * min(1.0, max(0.0, (1.0 - ratio) / 0.30)),
        )

    def code_bounds(self, base):
        """Steady-state endpoints, excluding the ramp from the nominal code."""
        return tuple(math.floor(base * self._factor(base, ratio) + 0.5) for ratio in (0.5, 1.8))

    @classmethod
    def from_profile(cls, profile):
        if not isinstance(profile, dict) or profile.get("actuation_mode") != "mit":
            raise ValueError("Expected an MIT profile")
        if set(profile) != {"actuation_mode", "precision_mit", "native_mit"}:
            raise ValueError("Use a calibrated native profile without equivalent gains")
        raw = dict(profile["native_mit"])
        outer = raw.pop("outer_stiffness", ())
        if len(outer) != 6 or any(
            type(x) not in (int, float) or not 0.01 <= x <= 500 for x in outer
        ):
            raise ValueError("Invalid outer calibration")
        if (set(raw) | {"kp_delta", "kp_span"}) != set(cls.__dataclass_fields__):
            raise ValueError("Invalid native gain fields")
        return cls(**raw)

    def step(self, previous, inertia, dt):
        if not 0.0005 <= dt <= 0.020 or len(previous) != 6 or len(inertia) != 6:
            raise ValueError("Invalid sample interval or joint count")
        factors, codes = [], []
        for base, old, measured, ref in zip(self.kp_codes, previous, inertia, self.inertia_ref):
            # Permit a return from any previously valid schedule without
            # snapping to the new profile's narrower target interval.
            span = max(0.25, 5 * 4095 / (500 * base))
            low, high = 1.0 - span, 1.0 + span
            if not low <= old <= high or not math.isfinite(measured) or measured <= 0:
                raise ValueError("Invalid stiffness or inertia")
            ratio = measured / ref
            if not 0.5 <= ratio <= 1.8:
                raise ValueError("Inertia outside screened workspace")
            desired = self._factor(base, ratio)
            step = dt * self.slew_per_s
            value = old + min(step, max(-step, desired - old))
            factors.append(value)
            code = math.floor(base * value + 0.5)
            if not 1 <= code < 4095:
                raise ValueError("Unrepresentable prior stiffness")
            codes.append(code)
        return tuple(factors), tuple(codes)

    def raw_gains(self, kp_codes=None):
        """Exact decoded Kp/Kd for reporting, *not* the SDK floor inputs."""
        codes = self.kp_codes if kp_codes is None else kp_codes
        return tuple(x * 500 / 4095 for x in codes), tuple(x * 10 / 4095 - 5 for x in self.kd_codes)


def qualify_stiffness(reference, trial, *, rms_margin_mm, limits_mm, required_segments):
    """Compare complete, frozen replicates. Never extrapolate to untested scales.

    The caller computes clocked TCP errors against the original reference, and
    supplies one summary per independent run. An invalid or incomplete run
    cannot silently disappear into an average.
    """
    if type(required_segments) is not int or required_segments < 1:
        raise ValueError("Positive segment count required")
    if (
        type(rms_margin_mm) not in (int, float)
        or not math.isfinite(rms_margin_mm)
        or rms_margin_mm < 0
    ):
        raise ValueError("Invalid RMS margin")
    metrics = ("rms_mm", "p95_mm", "peak_mm")
    if set(limits_mm) != set(metrics) or any(
        type(x) not in (float, int) or not math.isfinite(x) or x <= 0 for x in limits_mm.values()
    ):
        raise ValueError("Positive finite tracking budgets required")
    if len(reference) < 2 or len(trial) < 2:
        raise ValueError("Two or more independent measurements required per setting")
    seen = set()
    issues = []
    for group in (reference, trial):
        for run in group:
            key = run["run_id"]
            if not key or key in seen:
                raise ValueError("Duplicate or missing run identity")
            seen.add(key)
            if not run["profile_id"] or run["profile_id"] != group[0]["profile_id"]:
                raise ValueError("Freeze the profile within each group")
            if not run["comparison_id"] or run["comparison_id"] != reference[0]["comparison_id"]:
                raise ValueError("Path, timing, model, tool and measurement must match")
            if run["segments"] != required_segments or run["complete"] is not True:
                issues.append(f"{key}: incomplete")
            for check in ("coverage_ok", "wire_ok", "hold_ok", "path_ok"):
                if run[check] is not True:
                    issues.append(f"{key}: {check}")
            for metric in metrics:
                x = run[metric]
                if type(x) not in (int, float) or not math.isfinite(x) or x < 0:
                    raise ValueError("Invalid measured error")
                if x > limits_mm[metric]:
                    issues.append(f"{key}: {metric}")
    worst = max(r["rms_mm"] for r in reference)
    ceiling = min(limits_mm["rms_mm"], worst + rms_margin_mm)
    if max(r["rms_mm"] for r in trial) > ceiling:
        issues.append("Trial exceeds reference RMS budget")
    return {"within_budget": not issues, "rms_ceiling_mm": ceiling, "issues": issues}


def candidate_profile(source, stiffness_scale=1.0, inertia_trim=0.0, *, kp_delta=0.0, kp_span=0.0):
    """Change only the scheduling knobs in a calibrated native profile."""
    import copy

    profile = copy.deepcopy(source)
    NativeImpedance.from_profile(profile)
    native = profile["native_mit"]
    native.update(stiffness_scale=stiffness_scale, inertia_trim=inertia_trim)
    for key, value in (("kp_delta", kp_delta), ("kp_span", kp_span)):
        if value == 0 and type(value) in (int, float):
            native.pop(key, None)
        else:
            native[key] = value
    NativeImpedance.from_profile(profile)
    return profile


def main():
    import argparse

    import yaml

    parser = argparse.ArgumentParser(
        description="Write an offline Piper stiffness candidate. No ROS or CAN access."
    )
    parser.add_argument("source", type=Path)
    parser.add_argument(
        "--scale", type=float, default=1.0, help="Whole-arm multiplier: 0.75 to 1.25"
    )
    parser.add_argument("--trim", type=float, default=0.0, help="Low-inertia reduction: 0 to 0.02")
    parser.add_argument(
        "--kp-delta", type=float, default=0.0, help="Signed offset in native Kp units"
    )
    parser.add_argument(
        "--kp-span", type=float, default=0.0, help="Bilateral native Kp span, up to 5"
    )
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    candidate = candidate_profile(
        yaml.safe_load(args.source.read_text()),
        args.scale,
        args.trim,
        kp_delta=args.kp_delta,
        kp_span=args.kp_span,
    )
    schedule = NativeImpedance.from_profile(candidate)
    for i, base in enumerate(schedule.kp_codes, 1):
        lo, hi = schedule.code_bounds(base)
        print(
            f"J{i}: Kp {base * 500 / 4095:.4f} -> [{lo * 500 / 4095:.4f}, {hi * 500 / 4095:.4f}] (codes {lo}..{hi})"
        )
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open("x") as out:
        out.write("# Offline candidate. Validate both complete trials before selection.\n")
        yaml.safe_dump(candidate, out, sort_keys=False, default_flow_style=None)


if __name__ == "__main__":
    main()
