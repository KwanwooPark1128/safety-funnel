"""Paired A/B/C closed-loop design runs.

The batch never opens the held-out or funnel-holdout seed ranges.  C's status
comes from the selected policy; observed contacts have no fault attribution.
"""
from __future__ import annotations

from dataclasses import asdict, dataclass, replace
from hashlib import sha256
import json
from math import isfinite
from pathlib import Path
from typing import Callable, Iterable

from ..funnel.margin import DEFAULT_BUDGET_PATH, MarginPolicy, policy_for_arm
from ..sim.loop import LoopConfig, LoopLog, run
from ..model.params import REFERENCE_CAR
from .actual_constraints import audit_actual_constraints
from .scenarios import Scenario, design_road, design_scenario


@dataclass(frozen=True)
class DesignCase:
    seed: int
    mode: str
    arm: str
    b_margin_m: float | None = None
    c_epsilon: float | None = None

    @property
    def case_id(self) -> str:
        suffix = (f"_{self.b_margin_m:g}m" if self.arm == "B"
                  else f"_eps{self.c_epsilon:g}" if self.arm == "C" else "")
        return f"design_{self.seed:03d}_{self.mode}_{self.arm}{suffix}"


def common_evaluation_contract(cfg: LoopConfig) -> dict:
    """Shared execution settings, excluding arm implementation and telemetry.

    This checks declared settings, not semantic equivalence of different source
    versions. Sensor seed is checked against the paired scenario separately.
    """
    shared = asdict(cfg)
    for key in ("seed", "planner_method", "nlp_config", "nlp_cached",
                "record_gap_candidate_events", "record_tracking_coverage"):
        shared.pop(key, None)
    latency = cfg.latency
    shared["latency"] = {"mode": latency.mode}
    if latency.mode == "work":
        shared["latency"].update(seconds_fixed=latency.seconds_fixed,
                                 seconds_per_unit=latency.seconds_per_unit)
    elif latency.mode == "profile":
        # Exclude backend/family identifiers; coefficients affect the release
        # schedule and therefore must match for automatically verified pairing.
        shared["latency"].update(status=latency.profile_status,
            seconds_fixed=latency.seconds_fixed,
            feature_coefficients=dict(latency.feature_coefficients))
    # JSON normalization gives the same contract before/after JSONL storage.
    return json.loads(json.dumps({"schema": "common_evaluation_contract_v1",
        "settings": shared, "vehicle_params": asdict(REFERENCE_CAR)}, sort_keys=True))


def initial_state_sha256(scenario: Scenario) -> str:
    """Hash the full paired ego/fleet state, including hidden driver properties.

    Only the digest is exported in batch rows.  The ego planner still receives
    observable actor snapshots without IDM or courtesy parameters.
    """
    payload = {
        "seed": scenario.seed, "split": scenario.split,
        "ego": asdict(scenario.start),
        "vehicles": [asdict(vehicle) for vehicle in sorted(
            scenario.vehicles, key=lambda value: value.actor_id
        )],
    }
    raw = json.dumps(payload, sort_keys=True, separators=(",", ":"),
                     allow_nan=False).encode("utf-8")
    return sha256(raw).hexdigest()


def design_cases(
    seeds: Iterable[int], *,
    arms: Iterable[str] = ("A", "C"),
    modes: Iterable[str] = ("reactive", "non_reactive"),
    b_margins_m: Iterable[float] = (),
    c_epsilons: Iterable[float] = (0.20, 0.10, 0.05, 0.01),
) -> tuple[DesignCase, ...]:
    """Create paired cases in seed, mode, arm, policy order."""
    seeds = tuple(seeds)
    arms = tuple(str(arm).upper() for arm in arms)
    modes = tuple(modes)
    margins = tuple(float(value) for value in b_margins_m)
    epsilons = tuple(float(value) for value in c_epsilons)
    if not seeds or len(seeds) != len(set(seeds)) or any(
        isinstance(seed, bool) or not isinstance(seed, int) or not 0 <= seed <= 249
        for seed in seeds
    ):
        raise ValueError("seeds must be unique design seeds 0..249.")
    if not arms or len(arms) != len(set(arms)) or any(arm not in ("A", "B", "C", "D") for arm in arms):
        raise ValueError("arms must be unique members of A, B, C, D.")
    if not modes or len(modes) != len(set(modes)) or any(
        mode not in ("reactive", "non_reactive") for mode in modes
    ):
        raise ValueError("modes must be unique reactive/non_reactive values.")
    if "B" in arms and not margins:
        raise ValueError("arm B requires an explicit candidate margin list.")
    if "C" in arms and not epsilons:
        raise ValueError("arm C requires an explicit epsilon list.")
    if len(margins) != len(set(margins)) or len(epsilons) != len(set(epsilons)):
        raise ValueError("duplicate margin/epsilon values are not allowed.")
    if any(not isfinite(value) or value <= 0.0 for value in margins):
        raise ValueError("B margins must be finite and positive.")
    if any(value not in (0.20, 0.10, 0.05, 0.01) for value in epsilons):
        raise ValueError("C epsilon must be in the declared 0.20/0.10/0.05/0.01 sweep.")

    cases: list[DesignCase] = []
    for seed in seeds:
        for mode in modes:
            for arm in arms:
                if arm in ("A", "D"):
                    cases.append(DesignCase(seed, mode, arm))
                elif arm == "B":
                    cases.extend(DesignCase(seed, mode, arm, b_margin_m=value)
                                 for value in margins)
                else:
                    cases.extend(DesignCase(seed, mode, arm, c_epsilon=value)
                                 for value in epsilons)
    return tuple(cases)


def run_design_case(
    case: DesignCase,
    *,
    scenario: Scenario | None = None,
    cfg: LoopConfig | None = None,
    budget_path: str | Path = DEFAULT_BUDGET_PATH,
    prediction_budget_path: str | Path | None = None,
    margin_policy: MarginPolicy | None = None,
    include_interaction_trace: bool = False,
    include_interaction_summary: bool = False,
    backend: Callable[..., LoopLog] = run,
) -> dict[str, object]:
    """Run one paired case and return a compact, provenance-aware result row."""
    if case.mode not in ("reactive", "non_reactive"):
        raise ValueError("unsupported traffic mode.")
    if not 0 <= case.seed <= 249:
        raise ValueError("held-out seeds are unavailable in this runner.")
    scenario = design_scenario(case.seed) if scenario is None else scenario
    if scenario.seed != case.seed or scenario.split != "design":
        raise ValueError("scenario does not match the design case seed/split.")
    if case.arm == "D" and margin_policy is None:
        raise ValueError("D requires an explicit own-margin or labelled prototype policy")
    policy = margin_policy if margin_policy is not None else policy_for_arm(case.arm, fixed_margin_m=case.b_margin_m,
                            epsilon=case.c_epsilon, budget_path=budget_path,
                            prediction_budget_path=(prediction_budget_path
                                                    if case.arm == "C" else None))
    road = design_road()
    cfg = LoopConfig(seed=case.seed) if cfg is None else cfg
    if (case.arm == "D") != (cfg.planner_method == "nlp"):
        raise ValueError("D must use NLP; A/B/C must use the grid planner")
    if cfg.seed != case.seed:
        raise ValueError("loop sensor seed must equal scenario seed for pairing.")
    if include_interaction_trace and not cfg.record_gap_candidate_events:
        cfg = replace(cfg, record_gap_candidate_events=True)
    log = backend(road, scenario.start, cfg, traffic=scenario.fleet(case.mode),
                  margin_policy=policy)
    result = {
        "case_id": case.case_id,
        "seed": case.seed,
        "split": "design",
        "mode": case.mode,
        "arm": case.arm,
        "margin_constant_m": case.b_margin_m,
        "epsilon": getattr(policy, "epsilon", case.c_epsilon),
        "t_max_config_s": cfg.t_max,
        "initial_state_sha256": initial_state_sha256(scenario),
        "candidate_gap_logging_enabled": cfg.record_gap_candidate_events,
        "common_evaluation_contract": common_evaluation_contract(cfg),
        **scenario.audit_row(),
        **log.summary(),
    }
    result["collision_observed"] = bool(log.collision_actor_id is not None)
    # Post-run truth diagnostic only: never changes planning or outcome. Older
    # compact logs/backends without truth must remain explicitly unevaluated.
    result["actual_constraint_audit"] = audit_actual_constraints(
        getattr(log, "frames", {}), road)
    plan_rows = getattr(log, "plans", ())
    result["planning_timing_samples"] = [{
        name: row.get(name) for name in ("t_obs", "t_release", "release_status", "wall_s",
        "latency_s", "latency_ticks", "planner_fallback", "forced_fallback", "planner_family",
        "nlp_backend", "n_candidates", "work_units", "interaction_work_units", "interval_work_units")
    } for row in [*plan_rows, *getattr(log, "unreleased_plans", ())]]
    result["gap_rejections_total"] = sum(
        int(row.get("gap_rejections", 0)) for row in plan_rows
    )
    result["unreleased_gap_rejections_total"] = sum(
        int(row.get("gap_rejections", 0)) for row in getattr(log, "unreleased_plans", ())
    )
    result["gap_rejections_interval_only_total"] = sum(
        int(row.get("gap_rejections_interval_only", 0)) for row in plan_rows
    )
    result["margin_out_of_support_candidate_evaluations_total"] = sum(
        int(row.get("margin_out_of_support_candidates", 0)) for row in plan_rows
    )
    result["margin_selected_out_of_support_plan_count"] = sum(
        int(bool(row.get("margin_selected_out_of_support", False)))
        for row in plan_rows
    )
    slacks = [float(row["minimum_predicted_slack_m"]) for row in plan_rows
              if row.get("minimum_predicted_slack_m") is not None]
    interval_bounds = [
        float(row["minimum_interval_slack_lower_bound_m"]) for row in plan_rows
        if row.get("minimum_interval_slack_lower_bound_m") is not None
    ]
    result["minimum_planned_sampled_slack_m"] = min(slacks) if slacks else None
    result["minimum_planned_interval_slack_lower_bound_m"] = (
        min(interval_bounds) if interval_bounds else None
    )
    # Keep the historical key for existing readers; it has always referred
    # only to sampled times and must not be read as the interval certificate.
    result["minimum_planned_slack_m"] = min(slacks) if slacks else None
    if plan_rows:
        for name in ("margin_source", "margin_status", "margin_budget_path",
                     "margin_budget_sha256", "margin_coverage_scope",
                     "margin_prediction_budget_path",
                     "margin_prediction_budget_sha256"):
            result[name] = plan_rows[0].get(name)
    if result["outcome"] == "invalid_background_collision":
        result["safety_status"] = "invalid_background_collision_excluded_from_ranking"
    elif result["outcome"] == "traffic_collision":
        result["safety_status"] = "reactive_traffic_collision_observed_fault_unassigned"
    else:
        result["safety_status"] = "observed_contact_only_fault_unassigned"
    result["c_margin_status"] = getattr(policy, "status", None) if case.arm == "C" else None
    result["d_margin_status"] = getattr(policy, "status", "prototype_no_D_tracking_calibration") if case.arm == "D" else None
    if cfg.record_tracking_coverage:
        coverage = log.tracking_coverage_frames
        result["tracking_coverage_trace"] = coverage
        valid = [r for r in coverage if r["tracking_longitudinal_bound_m"] is not None]
        result["tracking_execution_prefix_diagnostic"] = {
            "observed_frames": len(coverage), "available_bound_frames": len(valid),
            "longitudinal_exceeded_frames": sum(r["longitudinal_exceeded"] for r in valid) if valid else None,
            "lateral_exceeded_frames": sum(r["lateral_exceeded"] for r in valid) if valid else None,
            "observed_plan_count": len({r["plan_id"] for r in valid}),
            "longitudinal_exceeded_plan_count": len({r["plan_id"] for r in valid if r["longitudinal_exceeded"]}) if valid else None,
            "lateral_exceeded_plan_count": len({r["plan_id"] for r in valid if r["lateral_exceeded"]}) if valid else None,
            "scope": "correlated executed prefixes; not full plan or independent validation",
        }
    if include_interaction_trace or include_interaction_summary:
        from .interaction_events import summarize_run_interaction

        result["interaction_summary"] = summarize_run_interaction(log, road)
        if not include_interaction_trace:
            # Keep scalar interaction outcomes without large derived event
            # tables. Missing candidate telemetry is explicitly unavailable.
            result["interaction_summary"] = {
                key: value for key, value in result["interaction_summary"].items()
                if not isinstance(value, (list, tuple))
            }
            if not cfg.record_gap_candidate_events:
                for key in tuple(result["interaction_summary"]):
                    if any(token in key for token in (
                        "candidate_gap", "finite_pair_candidate", "evaluated_replan_pair",
                        "selected_released_lane_change_pair", "one_sided_sample_checks",
                        "one_sided_interval_checks", "ambiguous_pair_interval_checks",
                        "rejected_candidates_without", "finite_entry_pair", "predicted_entry_pair",
                    )):
                        result["interaction_summary"][key] = None
                result["interaction_summary"]["interaction_candidate_pair_attribution_status"] = "candidate_trace_disabled"
    if include_interaction_trace:
        result["interaction_trace"] = {
            "plans": log.plans,
            "unreleased_plans": getattr(log, "unreleased_plans", ()),
            "traffic_frames": log.traffic_frames,
            "ego_frames": {
                name: log.frames[name].tolist()
                for name in ("t", "s", "d", "psi", "vx", "vy")
            },
        }
    return result
