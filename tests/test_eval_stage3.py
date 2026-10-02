"""Stage-3 contracts: paired initial states, split isolation and B completeness."""
from __future__ import annotations

from types import SimpleNamespace

import pytest
import yaml

from src.eval.batch import DesignCase, design_cases, run_design_case
from src.eval.scenarios import (EXID_SUMMARY_PATH, MANIFEST_PATH,
                                _baseline_traffic_contact, design_road,
                                design_scenario)
from src.eval.selection import select_b_on_design
from tools.design_batch import signature
from tools.select_arm_b import verify_rule_provenance


def test_design_scenario_reproducible_and_fleets_isolated():
    left, right = design_scenario(0), design_scenario(0)
    assert left.audit_row() == right.audit_row()
    assert left.vehicles == right.vehicles
    reactive = left.fleet("reactive")
    non_reactive = left.fleet("non_reactive")
    assert reactive.snapshot() == non_reactive.snapshot()
    assert reactive.mode != non_reactive.mode
    assert reactive.vehicles is not non_reactive.vehicles
    assert 3 <= len(left.vehicles) <= 13
    exid = yaml.safe_load(EXID_SUMMARY_PATH.read_text(encoding="utf-8"))
    background_bounds = exid["mainline"]["speed_mps"]
    target_bounds = yaml.safe_load(MANIFEST_PATH.read_text(encoding="utf-8"))[
        "randomise"
    ]["mainline_speed"]
    for actor in left.vehicles:
        if actor.actor_id.startswith("background_"):
            bounds = target_bounds if actor.lane_index == 0 else background_bounds
            lower = bounds["min"] if actor.lane_index == 0 else bounds["p5"]
            upper = bounds["max"] if actor.lane_index == 0 else bounds["p95"]
            assert lower <= actor.v_mps <= upper
        if actor.actor_id in ("target_lead", "target_rear"):
            assert target_bounds["min"] <= actor.v_mps <= target_bounds["max"]
    assert left.speed_condition_rejections >= 0
    assert left.backprojection_rejections >= 0
    for actor in left.vehicles:
        for other in left.vehicles:
            if actor.actor_id < other.actor_id and actor.lane_index == other.lane_index:
                # ExiD lead/rear generation and background placement must not
                # begin with overlapping vehicle bodies.
                assert abs(actor.s_m - other.s_m) > 0.5 * (actor.length_m + other.length_m)

    with pytest.raises(ValueError, match="design scenario seed"):
        design_scenario(False)


def test_batch_pairs_seed_and_refuses_holdout():
    cases = design_cases([0, 1], arms=("A", "B", "C"),
                         b_margins_m=(1.0, 2.0), c_epsilons=(0.05,))
    assert len(cases) == 2 * 2 * 4
    assert len({case.case_id for case in cases}) == len(cases)
    assert set(case.mode for case in cases) == {"reactive", "non_reactive"}
    with pytest.raises(ValueError, match="design seeds"):
        design_cases([1000])
    with pytest.raises(ValueError, match="finite and positive"):
        design_cases([0], arms=("B",), b_margins_m=(-1.0,))
    with pytest.raises(ValueError, match="declared"):
        design_cases([0], arms=("C",), c_epsilons=(0.03,))


def test_design_road_uses_manifest_geometry():
    declared = yaml.safe_load(MANIFEST_PATH.read_text(encoding="utf-8"))["road"]
    road = design_road()
    assert road.drop_at == declared["drop_at_m"]
    assert road.curve.length == declared["length_m"]
    assert len(road.through) == declared["lanes"]["through"]
    assert road.lane_width == declared["lanes"]["width_m"]


def test_targeted_design_scenes_preserve_requested_cv_crossing_nearest_gaps():
    """Initial anchors remain nearest, including prior traffic-crash seeds."""
    exid = yaml.safe_load(EXID_SUMMARY_PATH.read_text(encoding="utf-8"))
    target_speed = yaml.safe_load(MANIFEST_PATH.read_text(encoding="utf-8"))[
        "randomise"
    ]["mainline_speed"]
    mainline_speed = exid["mainline"]["speed_mps"]
    upstream_count = 0
    for seed in (0, 1, 3, 82, 196, 212):
        scene = design_scenario(seed)
        row = scene.audit_row()
        assert _baseline_traffic_contact(scene.vehicles, design_road()) is None
        assert 0 < row["reference_crossing_time_s"] <= 7.0
        assert row["backprojection_rejections"] >= 0
        assert row["speed_condition_rejections"] >= 0
        upstream_count += row["upstream_actor_count"]
        for side in ("lead", "rear"):
            requested = row[f"requested_crossing_{side}_gap_m"]
            actual = row[f"cv_crossing_nearest_{side}_gap_m"]
            initial_anchor = row[f"target_initial_{side}_gap_m"]
            initial_nearest = row[f"actual_initial_nearest_{side}_gap_m"]
            if requested is None:
                assert actual is None and initial_anchor is None and initial_nearest is None
            else:
                assert actual == pytest.approx(requested, abs=1e-7)
                assert initial_nearest == pytest.approx(initial_anchor, abs=1e-7)
                assert initial_anchor >= 2.0
        for actor in scene.vehicles:
            bounds = target_speed if actor.lane_index == 0 else mainline_speed
            lower = bounds["min"] if actor.lane_index == 0 else bounds["p5"]
            upper = bounds["max"] if actor.lane_index == 0 else bounds["p95"]
            assert lower <= actor.v_mps <= upper
    assert upstream_count > 0  # explicit 1D through-lane upstream extension


def test_prior_invalid_background_seeds_have_contact_free_baselines_and_are_cached():
    for seed in (82, 196, 212):
        accepted = design_scenario(seed)
        assert _baseline_traffic_contact(accepted.vehicles, design_road()) is None
        assert accepted.traffic_baseline_attempts == accepted.traffic_baseline_rejections + 1
        assert accepted.speed_condition_rejections >= 0
        assert design_scenario(seed) is accepted


def test_runner_signature_covers_nested_source_changes(tmp_path):
    for directory in ("src/nested", "config", "scenarios", "tools"):
        (tmp_path / directory).mkdir(parents=True)
    for name in ("scenarios/manifest.yaml", "requirements.lock", "pyproject.toml",
                 "tools/design_batch.py", "config/model.yaml"):
        (tmp_path / name).write_text("baseline\n", encoding="utf-8")
    source = tmp_path / "src/nested/plant.py"
    source.write_text("value = 1\n", encoding="utf-8")
    before, digests, runtime = signature({"seeds": [0]}, root=tmp_path)
    assert "src/nested/plant.py" in digests
    assert "config/model.yaml" in digests
    assert runtime["python"]
    source.write_text("value = 2\n", encoding="utf-8")
    after, _, _ = signature({"seeds": [0]}, root=tmp_path)
    assert before != after


def test_b_selection_refuses_rule_changed_after_design_run():
    row = {"input_sha256": {"src/eval/selection.py": "a" * 64}}
    verify_rule_provenance([row], "a" * 64)
    with pytest.raises(ValueError, match="different selection rule"):
        verify_rule_provenance([row], "b" * 64)
    with pytest.raises(ValueError, match="lacks the input"):
        verify_rule_provenance([{}], "a" * 64)


def test_case_passes_same_initial_fleet_and_explicit_policy_to_backend():
    scenario = design_scenario(0)
    observed = []

    def backend(road, start, cfg, *, traffic, margin_policy):
        observed.append((start, cfg.seed, traffic.mode, traffic.snapshot(), margin_policy.arm))
        return SimpleNamespace(summary=lambda: {"outcome": "merged", "void": False,
                                                "t_end": 9.0},
                               collision_actor_id=None)

    a = run_design_case(DesignCase(0, "reactive", "A"),
                        scenario=scenario, backend=backend)
    c = run_design_case(DesignCase(0, "non_reactive", "C", c_epsilon=0.05),
                        scenario=scenario, backend=backend)
    assert observed[0][0] == observed[1][0]
    assert observed[0][1] == observed[1][1] == 0
    assert observed[0][3] == observed[1][3]
    assert observed[0][4] == "A" and observed[1][4] == "C"
    assert a["collision_observed"] is False
    assert c["epsilon"] == 0.05 and c["c_margin_status"] is not None
    assert a["initial_state_sha256"] == c["initial_state_sha256"]


def test_batch_separates_sampled_slack_from_interval_lower_bound():
    def backend(*args, **kwargs):
        return SimpleNamespace(
            summary=lambda: {"outcome": "merged", "void": False, "t_end": 9.0},
            collision_actor_id=None,
            plans=[{
                "gap_rejections": 2,
                "gap_rejections_interval_only": 1,
                "minimum_predicted_slack_m": 3.0,
                "minimum_interval_slack_lower_bound_m": -0.4,
            }],
        )

    result = run_design_case(DesignCase(0, "reactive", "A"), backend=backend)
    assert result["minimum_planned_sampled_slack_m"] == pytest.approx(3.0)
    assert result["minimum_planned_interval_slack_lower_bound_m"] == pytest.approx(-0.4)
    assert result["minimum_planned_slack_m"] == pytest.approx(3.0)
    assert result["gap_rejections_interval_only_total"] == 1


def test_batch_labels_background_collision_invalid():
    def backend(*args, **kwargs):
        return SimpleNamespace(
            summary=lambda: {"outcome": "invalid_background_collision",
                             "void": True, "t_end": 0.5},
            collision_actor_id=None,
            plans=[],
        )

    result = run_design_case(DesignCase(0, "reactive", "A"), backend=backend)
    assert result["collision_observed"] is False
    assert result["safety_status"] == "invalid_background_collision_excluded_from_ranking"


def test_batch_labels_reactive_traffic_collision_as_observed_externality():
    def backend(*args, **kwargs):
        return SimpleNamespace(
            summary=lambda: {"outcome": "traffic_collision", "void": False,
                             "t_end": 0.5},
            collision_actor_id=None,
            plans=[],
        )

    result = run_design_case(DesignCase(0, "reactive", "A"), backend=backend)
    assert result["collision_observed"] is False
    assert result["safety_status"] == "reactive_traffic_collision_observed_fault_unassigned"


def _b_row(seed, margin, *, collision=False, outcome="merged"):
    return {"seed": seed, "split": "design", "mode": "reactive", "arm": "B",
            "margin_constant_m": margin, "outcome": outcome, "void": False,
            "collision_observed": collision, "t_end": 8.0,
            "t_max_config_s": 40.0}


def test_b_rule_prefers_fewer_contacts_and_requires_complete_pairs():
    rows = [_b_row(seed, margin) for seed in (0, 1) for margin in (1.0, 2.0)]
    rows[0]["collision_observed"] = True
    rows[0]["outcome"] = "collision"
    selected = select_b_on_design(rows, expected_seeds=(0, 1),
                                   candidates_m=(1.0, 2.0))
    assert selected.selected_margin_m == 2.0
    assert selected.status.startswith("provisional")
    with pytest.raises(ValueError, match="incomplete"):
        select_b_on_design(rows[:-1], expected_seeds=(0, 1),
                           candidates_m=(1.0, 2.0))
    with pytest.raises(ValueError, match="reactive design"):
        select_b_on_design([{**rows[0], "split": "held_out"}],
                           expected_seeds=(0,), candidates_m=(1.0,))


def test_b_rule_counts_unresolved_traffic_emergency_as_adverse():
    rows = [_b_row(0, 1.0, outcome="unresolved_traffic_emergency"),
            _b_row(0, 2.0)]
    selected = select_b_on_design(rows, expected_seeds=(0,),
                                   candidates_m=(1.0, 2.0))
    assert selected.selected_margin_m == 2.0
    assert selected.rankings[-1].unresolved_traffic_emergencies == 1


def test_b_rule_refuses_background_collision_scenario():
    invalid = _b_row(0, 1.0, outcome="invalid_background_collision")
    invalid["void"] = True
    with pytest.raises(ValueError, match="invalid background collision"):
        select_b_on_design([invalid], expected_seeds=(0,), candidates_m=(1.0,))


def test_b_rule_ranks_reactive_traffic_collision_adverse_without_ego_contact():
    rows = [_b_row(0, 1.0, outcome="traffic_collision"), _b_row(0, 2.0)]
    selected = select_b_on_design(rows, expected_seeds=(0,),
                                   candidates_m=(1.0, 2.0))
    assert selected.selected_margin_m == 2.0
    assert selected.rankings[-1].traffic_collisions == 1
