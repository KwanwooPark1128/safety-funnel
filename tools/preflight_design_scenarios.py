"""Audit every design scene before running paired traffic experiments.

The generator itself checks a 40 s ego-invisible IDM baseline at 50 Hz. This
tool records all 250 accepted scenes and independently checks their initial
geometry, requested CV crossing gaps, and deterministic spot regeneration.
It never opens held-out seeds or overwrites an earlier evidence file.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import sys
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from src.eval.scenarios import EXID_SUMMARY_PATH, MANIFEST_PATH, design_scenario  # noqa: E402
from tools.design_batch import signature  # noqa: E402


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()

    settings = {"purpose": "design_250_scene_preflight", "seeds": list(range(250))}
    before, inputs, runtime = signature(settings)
    tool_hash = hashlib.sha256(Path(__file__).read_bytes()).hexdigest()
    rows = []
    scenes = []
    exid = yaml.safe_load(EXID_SUMMARY_PATH.read_text(encoding="utf-8"))
    target_speed = yaml.safe_load(MANIFEST_PATH.read_text(encoding="utf-8"))[
        "randomise"
    ]["mainline_speed"]
    mainline_speed = exid["mainline"]["speed_mps"]
    named_target_speeds = []
    for seed in range(250):
        scene = design_scenario(seed)
        audit = scene.audit_row()
        if scene.seed != seed or scene.split != "design":
            raise AssertionError(f"seed/split mismatch at {seed}")
        if audit["traffic_baseline_attempts"] != audit["traffic_baseline_rejections"] + 1:
            raise AssertionError(f"baseline attempt count mismatch at {seed}")
        if not (3 <= len(scene.vehicles) <= 13):
            raise AssertionError(f"mainline count outside manifest at {seed}")
        if audit["speed_condition_rejections"] < 0:
            raise AssertionError(f"negative speed-conditioning rejection count at {seed}")
        if not (0.0 < scene.reference_crossing_time_s <= 7.0):
            raise AssertionError(f"reference crossing outside planner horizon at {seed}")
        for side in ("lead", "rear"):
            requested = audit[f"requested_crossing_{side}_gap_m"]
            observed = audit[f"cv_crossing_nearest_{side}_gap_m"]
            if requested is None:
                if observed is not None:
                    raise AssertionError(f"unexpected {side} at crossing in seed {seed}")
            elif observed is None or not math.isclose(requested, observed, abs_tol=1e-7):
                raise AssertionError(f"{side} crossing gap mismatch in seed {seed}")
        for i, left in enumerate(scene.vehicles):
            bounds = target_speed if left.lane_index == 0 else mainline_speed
            lower = bounds["min"] if left.lane_index == 0 else bounds["p5"]
            upper = bounds["max"] if left.lane_index == 0 else bounds["p95"]
            if not lower <= left.v_mps <= upper:
                raise AssertionError(
                    f"actor {left.actor_id} speed outside lane marginal at seed {seed}"
                )
            if left.actor_id in ("target_lead", "target_rear"):
                named_target_speeds.append(left.v_mps)
            for right in scene.vehicles[i + 1:]:
                if (left.lane_index == right.lane_index
                        and abs(left.s_m - right.s_m)
                        <= 0.5 * (left.length_m + right.length_m)):
                    raise AssertionError(f"initial mainline body contact in seed {seed}")
        rows.append(audit)
        scenes.append(scene)
        if (seed + 1) % 50 == 0:
            print(f"preflight {seed + 1}/250", flush=True)

    spot = (0, 82, 196, 212)
    originals = {seed: scenes[seed] for seed in spot}
    design_scenario.cache_clear()
    for seed in spot:
        if design_scenario(seed) != originals[seed]:
            raise AssertionError(f"seed {seed} changed after cache clear")

    after, _, _ = signature(settings)
    if before != after or tool_hash != hashlib.sha256(Path(__file__).read_bytes()).hexdigest():
        raise RuntimeError("preflight inputs changed during execution; discard this run")

    report = {
        "status": "passed_provisional_design_scene_preflight",
        "n_scenes": len(rows),
        "design_seed_range": [0, 249],
        "n_reference_rejections": sum(row["reference_rejections"] for row in rows),
        "n_backprojection_rejections": sum(row["backprojection_rejections"] for row in rows),
        "n_speed_condition_rejections": sum(
            row["speed_condition_rejections"] for row in rows
        ),
        "n_named_target_actors": len(named_target_speeds),
        "named_target_speed_range_mps": [
            min(named_target_speeds), max(named_target_speeds)
        ],
        "n_traffic_baseline_rejections": sum(
            row["traffic_baseline_rejections"] for row in rows
        ),
        "n_scenes_with_traffic_resampling": sum(
            row["traffic_baseline_rejections"] > 0 for row in rows
        ),
        "n_upstream_actors": sum(row["upstream_actor_count"] for row in rows),
        "minimum_initial_actor_s_m": min(row["minimum_actor_initial_s_m"] for row in rows),
        "reference_crossing_time_range_s": [
            min(row["reference_crossing_time_s"] for row in rows),
            max(row["reference_crossing_time_s"] for row in rows),
        ],
        "mainline_count_range": [
            min(row["n_mainline"] for row in rows),
            max(row["n_mainline"] for row in rows),
        ],
        "determinism_spot_seeds_after_cache_clear": list(spot),
        "input_signature": before,
        "input_sha256": inputs,
        "preflight_tool_sha256": tool_hash,
        "runtime_versions": runtime,
        "scenes": rows,
    }
    output = args.output.resolve()
    output.parent.mkdir(parents=True, exist_ok=True)
    with output.open("x", encoding="utf-8") as stream:
        json.dump(report, stream, ensure_ascii=False, indent=2)
        stream.write("\n")
    print(f"PASS: {len(rows)} design scenes; report={output}", flush=True)


if __name__ == "__main__":
    main()
