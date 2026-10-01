"""Portable, short transfer check for the team laptop (Windows or Linux).

This checks imports, source/config bytes, and A/B/experimental-C wiring for a
single design seed.  It is not a performance, coverage, CARLA, or ML result.
"""
from __future__ import annotations

import argparse
from hashlib import sha256
from importlib.metadata import PackageNotFoundError, version
import json
import platform
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from src.eval.batch import DesignCase, run_design_case  # noqa: E402
from src.sim.loop import LoopConfig  # noqa: E402


REQUIRED_INPUTS = (
    "requirements.lock", "pyproject.toml", "scenarios/manifest.yaml",
    "tools/laptop_smoke.py", "tools/design_batch.py",
)


def input_paths() -> tuple[str, ...]:
    """Hash all runner source and configuration, independent of checkout path."""
    files = {ROOT / name for name in REQUIRED_INPUTS}
    files.update((ROOT / "src").rglob("*.py"))
    files.update((ROOT / "config").rglob("*.yaml"))
    missing = [str(path) for path in files if not path.is_file()]
    if missing:
        raise FileNotFoundError(f"portable smoke input missing: {missing}")
    return tuple(sorted(path.relative_to(ROOT).as_posix() for path in files))


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", required=True, type=Path,
                        help="new JSON file; existing evidence is never overwritten")
    args = parser.parse_args()
    digests = {name: sha256((ROOT / name).read_bytes()).hexdigest()
               for name in input_paths()}
    packages = {}
    for name in ("numpy", "scipy", "casadi", "osqp", "PyYAML", "pytest"):
        try:
            packages[name] = version(name)
        except PackageNotFoundError:
            packages[name] = None
    rows = []
    map_path = ROOT / "config" / "funnel_map.yaml"
    cv_path = ROOT / "config" / "prediction_cv_stage5.yaml"
    for mode in ("reactive", "non_reactive"):
        for arm in ("A", "B", "C"):
            case = DesignCase(0, mode, arm,
                              b_margin_m=2.0 if arm == "B" else None,
                              c_epsilon=0.05 if arm == "C" else None)
            row = run_design_case(
                case, cfg=LoopConfig(seed=0, t_max=0.2),
                budget_path=map_path, prediction_budget_path=cv_path,
                include_interaction_trace=arm == "C" and mode == "reactive",
            )
            item = {key: row[key] for key in (
                "case_id", "outcome", "collision_observed",
                "initial_state_sha256", "latency_model_status",
                "c_margin_status",
            )}
            if "interaction_summary" in row:
                item["interaction_status"] = row["interaction_summary"]["interaction_status"]
                item["candidate_event_count"] = len(
                    row["interaction_summary"]["interaction_candidate_gap_events"]
                )
            rows.append(item)
    if len({row["initial_state_sha256"] for row in rows}) != 1:
        raise RuntimeError("paired arms/modes do not share one initial-state hash")
    document = {
        "status": "portable_smoke_pass",
        "scope": "seed0 A/B/experimental-C x two modes, t_max=0.2 s",
        "python": platform.python_version(),
        "python_executable": sys.executable,
        "platform": platform.platform(),
        "packages": packages,
        "input_sha256": digests,
        "rows": rows,
        "limitations": (
            "No coverage, final outcome, calibrated latency, ML, CARLA, "
            "or cross-platform equivalence is inferred from this smoke check."
        ),
    }
    output = args.output.resolve()
    output.parent.mkdir(parents=True, exist_ok=True)
    with output.open("x", encoding="utf-8") as stream:
        json.dump(document, stream, indent=2, ensure_ascii=False, allow_nan=False)
        stream.write("\n")
    print(f"portable smoke: {len(rows)} cases, one initial-state hash, output={output}")


if __name__ == "__main__":
    main()
