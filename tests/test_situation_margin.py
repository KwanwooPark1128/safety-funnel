"""Stage 5 opt-in margin wiring and provenance checks."""
from __future__ import annotations

from hashlib import sha256
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
import yaml

from src.funnel.margin import MeasuredMargin, policy_for_arm
from src.funnel.situation_margin import SituationMargin
from src.eval.batch import DesignCase, run_design_case
from src.planner.candidates import Candidate, make_path, make_speed
from src.planner.search import plan
from src.road import MergeRoad
from src.traffic.actors import TrafficActor


ROOT = Path(__file__).resolve().parents[1]
MAP = ROOT / "config" / "funnel_map.yaml"
PREDICTION = ROOT / "config" / "prediction_cv_stage5.yaml"
ROAD = MergeRoad()


def _sample(speed: float = 18.0, duration: float = 4.1):
    candidate = Candidate(
        make_path(ROAD, ROAD.through[0], 40.0, -3.5, 0.0, 0.0,
                  speed * duration),
        make_speed(40.0, speed, 0.0, speed, 7.0),
    )
    return candidate.sample(ROAD, dt=0.02, T=7.0)


def test_new_c_map_is_opt_in_and_keeps_legacy_default():
    legacy = policy_for_arm("C", epsilon=0.05)
    stage5 = policy_for_arm(
        "C", epsilon=0.05, budget_path=MAP,
        prediction_budget_path=PREDICTION,
    )
    assert isinstance(legacy, MeasuredMargin)
    assert isinstance(stage5, SituationMargin)
    assert stage5.status == "experimental_tracking_and_cv_undercoverage_observed"
    assert stage5.budget_sha256 == sha256(MAP.read_bytes()).hexdigest()
    assert stage5.prediction_budget_sha256 == sha256(PREDICTION.read_bytes()).hexdigest()


def test_candidate_specific_profile_carries_its_own_internal_knots():
    policy = SituationMargin.from_yaml(MAP, PREDICTION, 0.05)
    slow = policy.profile(_sample(speed=18.0, duration=4.1))
    fast = policy.profile(_sample(speed=24.0, duration=2.5))
    assert slow.knots is not None and fast.knots is not None
    np.testing.assert_array_equal(slow.knots[0], np.arange(8.0))
    np.testing.assert_allclose(slow.longitudinal_m[150], slow.knots[1][3], atol=1e-10)
    assert not np.array_equal(slow.knots[1], fast.knots[1])
    assert np.all(slow.longitudinal_m >= 0.0)
    assert np.all(slow.lateral_m >= 0.0)


def test_cv_budget_undercoverage_status_and_recording_split_are_required(tmp_path):
    doc = yaml.safe_load(PREDICTION.read_text(encoding="utf-8"))
    doc["validation_status"] = "passed"
    wrong = tmp_path / "wrong.yaml"
    wrong.write_text(yaml.safe_dump(doc, sort_keys=False), encoding="utf-8")
    with pytest.raises(ValueError, match="validation status"):
        SituationMargin.from_yaml(MAP, wrong, 0.05)

    doc["validation_status"] = "observed_undercoverage_against_epsilon_div_3"
    doc["validation_recordings"][0] = doc["calibration_recordings"][0]
    wrong.write_text(yaml.safe_dump(doc, sort_keys=False), encoding="utf-8")
    with pytest.raises(ValueError, match="disjoint"):
        SituationMargin.from_yaml(MAP, wrong, 0.05)

    doc = yaml.safe_load(PREDICTION.read_text(encoding="utf-8"))
    doc["calibration_recordings"][0] = 5
    wrong.write_text(yaml.safe_dump(doc, sort_keys=False), encoding="utf-8")
    with pytest.raises(ValueError, match="preregistered"):
        SituationMargin.from_yaml(MAP, wrong, 0.05)


def test_tracking_map_fitter_hash_must_match_current_code(tmp_path):
    doc = yaml.safe_load(MAP.read_text(encoding="utf-8"))
    doc["provenance"]["fit_module_sha256"] = "0" * 64
    wrong = tmp_path / "wrong-map.yaml"
    wrong.write_text(yaml.safe_dump(doc, sort_keys=False), encoding="utf-8")
    with pytest.raises(ValueError, match="fit code hash"):
        SituationMargin.from_yaml(wrong, PREDICTION, 0.05)


def test_batch_stage5_status_and_support_summary_agree_with_selected_policy():
    def backend(*args, margin_policy, **kwargs):
        return SimpleNamespace(
            summary=lambda: {"outcome": "merged", "void": False, "t_end": 9.0},
            collision_actor_id=None,
            plans=[{
                "margin_status": margin_policy.status,
                "margin_out_of_support_candidates": 3,
                "margin_selected_out_of_support": True,
            }],
        )

    row = run_design_case(
        DesignCase(0, "reactive", "C", c_epsilon=0.05),
        budget_path=MAP, prediction_budget_path=PREDICTION, backend=backend,
    )
    assert row["c_margin_status"] == row["margin_status"]
    assert row["c_margin_status"] == "experimental_tracking_and_cv_undercoverage_observed"
    assert row["margin_out_of_support_candidate_evaluations_total"] == 3
    assert row["margin_selected_out_of_support_plan_count"] == 1


def test_batch_stage5_cv_budget_is_applied_only_to_arm_c():
    policies = []

    def backend(*args, margin_policy, **kwargs):
        policies.append(margin_policy)
        return SimpleNamespace(
            summary=lambda: {"outcome": "merged", "void": False, "t_end": 9.0},
            collision_actor_id=None, plans=[],
        )

    cases = (
        DesignCase(0, "reactive", "A"),
        DesignCase(0, "reactive", "B", b_margin_m=2.0),
        DesignCase(0, "reactive", "C", c_epsilon=0.05),
    )
    for case in cases:
        run_design_case(case, budget_path=MAP,
                        prediction_budget_path=PREDICTION, backend=backend)
    assert [policy.arm for policy in policies] == ["A", "B", "C"]
    assert isinstance(policies[2], SituationMargin)


def test_planner_logs_dynamic_map_and_empirical_support_fallback():
    policy = SituationMargin.from_yaml(MAP, PREDICTION, 0.05)
    result = plan(
        ROAD, s0=40.0, d0=-3.5, v0=18.0, acc0=0.0, v_ref=18.0,
        traffic=[TrafficActor("lead", 0, 65.0, 18.0, 4.5)],
        margin_policy=policy,
    )
    row = result.diagnostics.as_row()
    assert row["margin_policy"] == "C"
    assert row["margin_status"] == "experimental_tracking_and_cv_undercoverage_observed"
    assert row["margin_budget_sha256"] == policy.budget_sha256
    assert row["margin_prediction_budget_sha256"] == policy.prediction_budget_sha256
    assert row["margin_out_of_support_candidates"] >= 0
    assert isinstance(row["margin_selected_out_of_support"], bool)
