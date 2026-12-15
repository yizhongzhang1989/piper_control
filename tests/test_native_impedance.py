"""Offline stiffness decisions, separate from virtual CAN encoding checks."""

import copy
import math
from pathlib import Path

import pytest
import yaml
from piper_control.native_impedance import NativeImpedance, qualify_stiffness


def schedule(**updates):
    cfg = yaml.safe_load(
        (Path(__file__).parents[1] / "config/profiles/arm_2_native.yaml").read_text()
    )
    raw = cfg["native_mit"]
    raw.pop("outer_stiffness")
    return NativeImpedance(**{**raw, **updates})


def test_lower_inertia_reduces_codes_and_retains_damping():
    m = schedule()
    factors = (1.0,) * 6
    previous = m.kp_codes
    inertia = tuple(x * (0.7 if i == 0 else 1.0) for i, x in enumerate(m.inertia_ref))
    for _ in range(400):
        factors, codes = m.step(factors, inertia, 0.005)
        assert all(0 <= a - b <= 1 for a, b in zip(previous, codes))
        previous = codes
    assert factors == pytest.approx([0.97, 0.98, 0.98, 0.98, 0.98, 0.98])
    assert codes == (160, 162, 141, 382, 266, 193)
    assert m.raw_gains(codes)[1] == m.raw_gains()[1]
    with pytest.raises(ValueError):
        m.step(factors, inertia, 0.04)
    with pytest.raises(ValueError):
        m.step(factors, [math.nan] * 6, 0.005)


@pytest.mark.parametrize(
    "invalid",
    [
        {"stiffness_scale": 1.01},
        {"stiffness_scale": 0},
        {"inertia_trim": 0.03},
        {"kd_codes": [2047] * 6},
        {"kp_codes": [12.5] * 6},
        {"inertia_ref": [0.0] * 6},
    ],
)
def test_invalid_settings(invalid):
    with pytest.raises(ValueError):
        schedule(**invalid)


def test_qualify_rejects_one_bad_replicate_and_changed_experiment():
    run = dict(
        comparison_id="A",
        segments=100,
        complete=True,
        coverage_ok=True,
        wire_ok=True,
        hold_ok=True,
        path_ok=True,
        rms_mm=0.54,
        p95_mm=1.0,
        peak_mm=2.7,
    )
    fixed = [dict(run, run_id=i, profile_id="fixed") for i in ("a", "b")]
    trial = [dict(run, run_id=i, profile_id="trial") for i in ("c", "d")]

    def check(group):
        return qualify_stiffness(
            fixed,
            group,
            rms_margin_mm=0.05,
            required_segments=100,
            limits_mm=dict(rms_mm=0.9, p95_mm=1.6, peak_mm=3.08),
        )

    assert check(trial)["within_budget"]
    for change in (dict(rms_mm=0.61), dict(peak_mm=3.1), dict(hold_ok=False), dict(segments=99)):
        changed = copy.deepcopy(trial)
        changed[1].update(change)
        assert not check(changed)["within_budget"]
    for change in (
        dict(profile_id="other"),
        dict(comparison_id="B"),
        dict(rms_mm=math.nan),
        dict(run_id="b"),
    ):
        with pytest.raises(ValueError):
            check([trial[0], dict(trial[1], **change)])


def test_native_candidate_changes_only_scale_and_trim():
    from piper_control.native_impedance import candidate_profile

    folder = Path(__file__).parents[1] / "config/profiles"
    configured = yaml.safe_load((folder / "arm_2_native.yaml").read_text())
    fixed = yaml.safe_load((folder / "arm_2_native_fixed.yaml").read_text())
    assert candidate_profile(fixed, 0.98, 0.01) == configured
    assert fixed["native_mit"]["stiffness_scale"] == 1.0
    for bad in (dict(kp=[1] * 6), dict(kd=[1] * 6)):
        with pytest.raises(ValueError):
            candidate_profile(dict(fixed, **bad), 0.98, 0.01)
    for bad in (dict(kp_codes=[4094] * 6), dict(outer_stiffness=[1]), dict(unknown=1)):
        broken = copy.deepcopy(fixed)
        broken["native_mit"].update(bad)
        with pytest.raises(ValueError):
            candidate_profile(broken, 0.98, 0.01)
