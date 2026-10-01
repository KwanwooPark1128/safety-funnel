"""Audit a Stage 6 JSONL file and recompute every saved interaction summary.

Use --require-current to require byte-identical runner source/config. This is
an evidence consistency check, not a safety, latency, or exiD validation.
"""
from __future__ import annotations

import argparse
from collections import Counter, defaultdict
from hashlib import sha256
import json
from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from src.eval.interaction_events import summarize_run_interaction  # noqa: E402
from src.eval.scenarios import design_road  # noqa: E402


def require(condition, message):
    if not condition:
        raise ValueError(message)


def canonical(value):
    return json.dumps(value, sort_keys=True, separators=(",", ":"), allow_nan=False)


def quantiles(values):
    if not values:
        return {"n": 0, "minimum_m": None, "median_m": None, "maximum_m": None}
    return {"n": len(values), "minimum_m": min(values),
            "median_m": float(np.median(values)), "maximum_m": max(values)}


def verify_trace(row):
    trace = row["interaction_trace"]
    log = SimpleNamespace(
        traffic_mode=row["mode"], traffic_actor_count=row["traffic_actor_count"],
        traffic_frames=trace["traffic_frames"], plans=trace["plans"],
        unreleased_plans=trace["unreleased_plans"],
        frames={key: np.asarray(value) for key, value in trace["ego_frames"].items()},
        first_target_lane_entry=row["first_target_lane_entry"],
        outcome=row["outcome"], void=row["void"],
    )
    derived = summarize_run_interaction(log, design_road())
    require(canonical(derived) == canonical(row["interaction_summary"]),
            f"{row['case_id']}: recomputed interaction summary differs")
    candidate_count = 0
    for plan in [*log.plans, *log.unreleased_plans]:
        if "n_candidates" not in plan:  # forced fallback is separately labelled
            continue
        events = plan["gap_candidate_events"]
        require(len(events) + plan["gap_not_evaluated_count"] == plan["n_candidates"],
                "candidate/envelope evaluation counts do not reconcile")
        require(sum(not event["accepted"] for event in events) == plan["gap_rejections"],
                "candidate rejection count does not reconcile")
        selected = plan["selected_gap_candidate_index"]
        if isinstance(selected, int):
            selected_events = [event for event in events if event["candidate_index"] == selected]
            require(len(selected_events) == 1 and selected_events[0]["accepted"],
                    "selected candidate is absent or rejected")
        for event in events:
            audit = event["checked_gaps"]
            require(audit["version"] == "checker_gap_audit_v1", "unknown checker audit version")
            actor_rows = audit["actor_checks"]
            require(sum(item["sample_check_count"] for item in actor_rows) == event["checked_samples"],
                    "sample actor counts do not reconcile")
            require(sum(item["interval_check_count"] for item in actor_rows) == event["checked_intervals"],
                    "interval actor counts do not reconcile")
            failures = sum(item["sample_rejection_count"] + item["interval_rejection_count"]
                           for item in actor_rows)
            require(event["accepted"] == (failures == 0), "actor failures disagree with candidate verdict")
            for pair in audit["pair_checks"]:
                require((pair["minimum_slack_m"] < 0.0) == (pair["rejected_check_count"] > 0),
                        "pair rejection disagrees with minimum slack")
                if pair["pair_status"] == "finite_pair":
                    require(pair["front_actor_id"] is not None and pair["rear_actor_id"] is not None,
                            "finite pair is missing a bounding actor")
                    require(pair["minimum_gap_m"] <= pair["maximum_gap_m"], "invalid gap range")
            candidate_count += 1
    observed_induced = sum(
        item["ego_induced_decel_mps2"] * (item["t"] - item["update_start_t_s"])
        for item in log.traffic_frames if item["update_start_t_s"] is not None
    )
    require(np.isclose(observed_induced, row["induced_braking_mps"], rtol=1e-10, atol=1e-10),
            "induced braking does not equal the observed traffic integral")
    if row["mode"] == "non_reactive":
        for item in log.traffic_frames:
            require(item["s_m"] == item["counterfactual_no_ego_s_m"]
                    and item["v_mps"] == item["counterfactual_no_ego_v_mps"],
                    "non-reactive traffic differs from its no-ego shadow")
            require(not item["anticipatory_yield"] and not item["ego_as_leader"],
                    "ego affected non-reactive traffic")
    return derived, candidate_count


def audit_file(path: Path, *, require_current=False):
    cases = set()
    signatures = set()
    paired_hashes = defaultdict(set)
    paired_modes = defaultdict(set)
    shadow_by_seed = defaultdict(dict)
    verified_shadow_samples = 0
    candidate_count = 0
    run_rows = []
    source_mismatches = set()
    for line in path.read_text(encoding="utf-8").splitlines():
        row = json.loads(line)
        require(row["case_id"] not in cases, "duplicate case_id")
        require(row["split"] == "design" and 0 <= row["seed"] <= 249, "non-design seed in Stage 6 evidence")
        cases.add(row["case_id"])
        signatures.add(row["run_signature"])
        paired_hashes[row["seed"]].add(row["initial_state_sha256"])
        paired_modes[(row["seed"], row["arm"], row["margin_constant_m"], row["epsilon"])].add(row["mode"])
        for name, expected in row["input_sha256"].items():
            location = ROOT / name
            if not location.is_file() or sha256(location.read_bytes()).hexdigest() != expected:
                source_mismatches.add(name)
        summary = row.get("interaction_summary", {})
        if "interaction_trace" in row:
            summary, verified = verify_trace(row)
            candidate_count += verified
            for item in row["interaction_trace"]["traffic_frames"]:
                key = (item["t"], item["actor_id"])
                state = (item["counterfactual_no_ego_s_m"], item["counterfactual_no_ego_v_mps"])
                reference = shadow_by_seed[row["seed"]]
                if key in reference:
                    require(reference[key] == state, "paired arms/modes have different no-ego traffic")
                    verified_shadow_samples += 1
                else:
                    reference[key] = state
        finite = summary.get("interaction_evaluated_finite_pairs", ())
        compact = {key: value for key, value in summary.items()
                   if not isinstance(value, (list, tuple))}
        run_rows.append({
            "case_id": row["case_id"], "seed": row["seed"], "arm": row["arm"], "mode": row["mode"],
            "outcome": row["outcome"], "collision_observed": row["collision_observed"],
            "background_collision": row["background_collision"], "void": row["void"],
            "initial_state_sha256": row["initial_state_sha256"],
            "induced_braking_mps": row["induced_braking_mps"],
            "anticipatory_yield_steps": row["anticipatory_yield_steps"],
            "latency_model_status": row["latency_model_status"],
            "wall_s_p99": row["wall_s_p99"],
            "candidate_gap_logging_enabled": row["candidate_gap_logging_enabled"],
            "trace_recomputed": "interaction_trace" in row,
            "interaction": compact,
            "available_snapshot_gap_m": (quantiles([item["available_gap_m"] for item in
                                                     summary["interaction_available_gap_events"]])
                                         if "interaction_available_gap_events" in summary else None),
            "accepted_candidate_min_checked_gap_m": (quantiles([item["minimum_checked_gap_m"] for item in finite
                                                                if item["candidate_accepted"]])
                                                      if "interaction_evaluated_finite_pairs" in summary else None),
            "rejected_pair_min_checked_gap_m": (quantiles([item["minimum_checked_gap_m"] for item in finite
                                                          if item["pair_check_rejected"]])
                                                if "interaction_evaluated_finite_pairs" in summary else None),
        })
    require(cases, "empty evidence file")
    require(len(signatures) == 1, "mixed run signatures")
    require(all(len(values) == 1 for values in paired_hashes.values()), "paired initial states differ")
    require(all(values == {"reactive", "non_reactive"} for values in paired_modes.values()), "missing paired mode")
    require(not require_current or not source_mismatches, f"source differs: {sorted(source_mismatches)}")
    return {
        "status": "pass", "input_file": str(path.resolve()),
        "input_sha256": sha256(path.read_bytes()).hexdigest(),
        "audit_tool_sha256": sha256(Path(__file__).read_bytes()).hexdigest(),
        "case_count": len(cases), "seed_count": len(paired_hashes),
        "candidate_evaluations_verified": candidate_count,
        "paired_shadow_samples_verified": verified_shadow_samples,
        "source_mismatches": sorted(source_mismatches),
        "outcomes": dict(Counter(row["outcome"] for row in run_rows)),
        "gap_statistics_scope": "available: replan snapshots; accepted/rejected: candidate-pair occupancy minima; repeated observations, not drivers",
        "rows": run_rows,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--require-current", action="store_true")
    args = parser.parse_args()
    report = audit_file(args.input, require_current=args.require_current)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open("x", encoding="utf-8") as stream:
        json.dump(report, stream, ensure_ascii=False, indent=2, allow_nan=False)
        stream.write("\n")
    print(f"Stage 6 audit PASS: {report['case_count']} cases, "
          f"{report['candidate_evaluations_verified']} candidate evaluations")


if __name__ == "__main__":
    main()
