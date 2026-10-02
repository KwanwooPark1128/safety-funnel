from __future__ import annotations

from hashlib import sha256
from pathlib import Path

import numpy as np
import pytest
import yaml

from src.funnel.margin import (
    ConstantMargin,
    MeasuredMargin,
    NoMargin,
    policy_for_arm,
)
from src.planner.candidates import Candidate, make_path, make_speed
from src.planner.search import plan
from src.road import MergeRoad
from src.traffic.actors import TrafficActor

ROOT = Path(__file__).resolve().parents[1]
ROAD = MergeRoad()


def _sample(T: float = 7.0, dt: float = 1.0):
    candidate = Candidate(
        path=make_path(ROAD, ROAD.through[0], s0=40.0, d0=-3.5,
                       dd0=0.0, ddd0=0.0, L=60.0),
        speed=make_speed(40.0, 18.0, 0.0, 18.0, T),
    )
    return candidate.sample(ROAD, dt=dt, T=T)


def test_arm_a_adds_no_margin_on_either_axis():
    profile = NoMargin().profile(_sample())

    np.testing.assert_array_equal(profile.longitudinal_m, 0.0)
    np.testing.assert_array_equal(profile.lateral_m, 0.0)


def test_arm_b_uses_one_positive_constant_on_every_side():
    profile = ConstantMargin(2.5).profile(_sample())

    np.testing.assert_array_equal(profile.longitudinal_m, 2.5)
    np.testing.assert_array_equal(profile.lateral_m, 2.5)


@pytest.mark.parametrize("value", [0.0, -1.0, np.nan, np.inf])
def test_arm_b_refuses_an_unusable_constant(value):
    with pytest.raises(ValueError):
        ConstantMargin(value)


def test_measured_margin_interpolates_time_but_not_epsilon():
    policy = MeasuredMargin(
        time_s=[0.0, 1.0, 2.0],
        longitudinal_m=[0.0, 1.0, 3.0],
        lateral_m=[0.0, 0.4, 0.2],
        epsilon=0.05,
        source="synthetic unit-test table",
    )
    profile = policy.profile(_sample(T=2.0, dt=0.5))

    np.testing.assert_allclose(profile.longitudinal_m, [0.0, 0.5, 1.0, 2.0, 3.0])
    np.testing.assert_allclose(profile.lateral_m, [0.0, 0.2, 0.4, 0.3, 0.2])


def test_measured_margin_refuses_extrapolation_past_its_evidence():
    policy = MeasuredMargin(
        time_s=[0.0, 1.0], longitudinal_m=[0.0, 1.0],
        lateral_m=[0.0, 0.2], epsilon=0.05, source="unit test",
    )

    with pytest.raises(ValueError, match="exceeds measured margin table"):
        policy.profile(_sample(T=2.0))


def test_measured_margin_copies_and_freezes_validated_arrays():
    times = np.array([0.0, 1.0])
    longitudinal = np.array([0.0, 1.0])
    lateral = np.array([0.0, 0.2])
    policy = MeasuredMargin(
        time_s=times, longitudinal_m=longitudinal, lateral_m=lateral,
        epsilon=0.05, source="unit test",
    )

    times[1] = 2.0
    longitudinal[1] = -1.0
    lateral[1] = np.nan
    np.testing.assert_array_equal(policy.time_s, [0.0, 1.0])
    np.testing.assert_array_equal(policy.longitudinal_m, [0.0, 1.0])
    np.testing.assert_array_equal(policy.lateral_m, [0.0, 0.2])
    with pytest.raises(ValueError, match="read-only"):
        policy.longitudinal_m[1] = 2.0


def test_generated_budget_loads_the_declared_pointwise_profile():
    policy = MeasuredMargin.from_yaml(ROOT / "config" / "margin_budget.yaml", 0.05)
    profile = policy.profile(_sample())

    np.testing.assert_allclose(
        profile.longitudinal_m,
        [0.0, 0.59, 2.31, 4.70, 7.86, 11.66, 16.02, 21.06],
        atol=0.011,
    )
    assert policy.arm == "C"
    assert policy.status == "provisional_time_indexed_budget_not_frozen"
    assert policy.budget_path == str((ROOT / "config" / "margin_budget.yaml").resolve())
    assert policy.budget_sha256 == sha256(
        (ROOT / "config" / "margin_budget.yaml").read_bytes()
    ).hexdigest()
    assert "joint longitudinal-lateral union budget 1.5*epsilon" in policy.coverage_scope


@pytest.mark.parametrize("corruption", ["predictor", "sum"])
def test_budget_loader_rejects_wrong_predictor_or_component_sum(tmp_path, corruption):
    document = yaml.safe_load((ROOT / "config" / "margin_budget.yaml").read_text())
    if corruption == "predictor":
        document["predictor"] = "idm"
    else:
        document["budgets"][0]["longitudinal_margin_m"][1] += 1.0
    path = tmp_path / "corrupt.yaml"
    path.write_text(yaml.safe_dump(document, sort_keys=False), encoding="utf-8")

    with pytest.raises(ValueError):
        MeasuredMargin.from_yaml(path, 0.05)


def test_arm_factory_requires_the_unresolved_choices_to_be_explicit():
    assert policy_for_arm("A").arm == "A"
    assert policy_for_arm("B", fixed_margin_m=2.0).arm == "B"
    assert policy_for_arm("C", epsilon=0.10).arm == "C"

    with pytest.raises(ValueError, match="requires a fixed_margin_m"):
        policy_for_arm("B")
    with pytest.raises(ValueError, match="requires an explicit epsilon"):
        policy_for_arm("C")
    with pytest.raises(ValueError, match="unavailable"):
        policy_for_arm("C", epsilon=0.03)


def test_planner_records_and_applies_the_selected_arm_policy():
    actor = TrafficActor("leader", lane_index=0, s0_m=52.0,
                         v0_mps=18.0, length_m=4.5)
    common = dict(road=ROAD, s0=40.0, d0=-3.5, v0=18.0, acc0=0.0,
                  v_ref=18.0, traffic=[actor])

    arm_a = plan(**common, margin_policy=policy_for_arm("A"))
    arm_b = plan(**common, margin_policy=policy_for_arm("B", fixed_margin_m=2.0))
    arm_c = plan(**common, margin_policy=policy_for_arm("C", epsilon=0.05))

    assert arm_a.diagnostics.margin_policy == "A"
    assert arm_b.diagnostics.margin_policy == "B"
    assert arm_b.diagnostics.margin_constant_m == pytest.approx(2.0)
    assert arm_c.diagnostics.margin_policy == "C"
    assert arm_c.diagnostics.margin_epsilon == pytest.approx(0.05)
    assert arm_c.diagnostics.margin_status == "provisional_time_indexed_budget_not_frozen"
    assert arm_c.diagnostics.margin_budget_path is not None
    assert arm_c.diagnostics.margin_budget_sha256 == sha256(
        (ROOT / "config" / "margin_budget.yaml").read_bytes()
    ).hexdigest()
    assert "joint longitudinal-lateral union budget 1.5*epsilon" in arm_c.diagnostics.margin_coverage_scope
    assert arm_c.diagnostics.required_clearance_peak_m == pytest.approx(21.06, abs=0.02)
    assert arm_c.diagnostics.lateral_margin_peak_m > 0.0
    assert arm_c.diagnostics.gap_rejections >= arm_a.diagnostics.gap_rejections


def test_policy_and_raw_clearance_cannot_be_mixed():
    with pytest.raises(ValueError, match="either margin_policy"):
        plan(
            ROAD, s0=40.0, d0=-3.5, v0=18.0, acc0=0.0, v_ref=18.0,
            margin_policy=NoMargin(), required_clearance_m=0.0,
        )


def test_default_policy_logs_as_arm_a_and_custom_policy_cannot_spoof_arm_c():
    common = dict(road=ROAD, s0=40.0, d0=-3.5, v0=18.0, acc0=0.0, v_ref=18.0)
    default = plan(**common)

    class SpoofedPolicy:
        arm = "C"

        def profile(self, sampled):
            return NoMargin().profile(sampled)

    spoofed = plan(**common, margin_policy=SpoofedPolicy())

    assert default.diagnostics.margin_policy == "A"
    assert spoofed.diagnostics.margin_policy == "custom"
