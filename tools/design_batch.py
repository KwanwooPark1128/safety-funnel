"""Run resumable, design-only paired traffic cases to a JSONL evidence file.

Examples (from repository root):
  python tools/design_batch.py --seeds 0 --arms A B C --b-margins 2 \
      --c-epsilons 0.05 --output results/stage3_seed0_pilot.jsonl
  python tools/design_batch.py --all-design --arms B --modes reactive \
      --b-margins 0.5 1 2 4 8 --output results/b_design.jsonl

The second command is the complete input for tools/select_arm_b.py.  Results
remain provisional until contact fault attribution and the margin holdout exist.
"""
from __future__ import annotations

import argparse
import hashlib
from importlib.metadata import PackageNotFoundError, version
import json
import platform
import sys
from dataclasses import replace
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from src.eval.batch import design_cases, run_design_case  # noqa: E402
from src.funnel.margin import DEFAULT_BUDGET_PATH  # noqa: E402
from src.sim.loop import LoopConfig  # noqa: E402
from src.sim.latency import LatencyModel  # noqa: E402
from src.sim.sensor import NOISE_LEVELS  # noqa: E402


REQUIRED_INPUTS = (
    "scenarios/manifest.yaml", "requirements.lock", "pyproject.toml",
    "tools/design_batch.py",
)


def input_paths(root: Path = ROOT) -> tuple[str, ...]:
    """Every source/config file that can change the local runner's behaviour."""
    required = [root / name for name in REQUIRED_INPUTS]
    missing = [str(path) for path in required if not path.is_file()]
    if missing:
        raise FileNotFoundError(f"required runner input missing: {missing}")
    files = set(required)
    files.update((root / "src").rglob("*.py"))
    files.update((root / "config").rglob("*.yaml"))
    files.update((root / "config").rglob("*.json"))
    return tuple(sorted(path.relative_to(root).as_posix() for path in files))


def runtime_versions() -> dict[str, str | None]:
    packages = ("numpy", "scipy", "casadi", "osqp", "PyYAML", "pytest")
    resolved: dict[str, str | None] = {}
    for package in packages:
        try:
            resolved[package] = version(package)
        except PackageNotFoundError:
            resolved[package] = None
    return {"python": platform.python_version(),
            "python_executable": sys.executable,
            "platform": platform.platform(),
            "machine": platform.machine(), **resolved}


def signature(settings: dict[str, object], *, root: Path = ROOT
              ) -> tuple[str, dict[str, str], dict[str, str | None]]:
    digests = {name: hashlib.sha256((root / name).read_bytes()).hexdigest()
               for name in input_paths(root)}
    runtime = runtime_versions()
    payload = json.dumps({"settings": settings, "sha256": digests,
                          "runtime": runtime},
                         sort_keys=True, separators=(",", ":"))
    return hashlib.sha256(payload.encode()).hexdigest(), digests, runtime


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    seed_choice = parser.add_mutually_exclusive_group(required=True)
    seed_choice.add_argument("--seeds", nargs="+", type=int)
    seed_choice.add_argument("--all-design", action="store_true")
    parser.add_argument("--arms", nargs="+", choices=("A", "B", "C", "D"), default=("A", "C"))
    parser.add_argument("--modes", nargs="+", choices=("reactive", "non_reactive"),
                        default=("reactive", "non_reactive"))
    parser.add_argument("--b-margins", nargs="+", type=float, default=())
    parser.add_argument("--c-epsilons", nargs="+", type=float,
                        default=(0.20, 0.10, 0.05, 0.01))
    parser.add_argument("--t-max", type=float, default=40.0)
    parser.add_argument("--latency", choices=("work", "zero", "wall", "profile"), default="work")
    parser.add_argument("--latency-profile", type=Path)
    parser.add_argument("--stage7-c-map", type=Path)
    parser.add_argument("--d-prototype", action="store_true",
                        help="explicitly allow D without its own measured margin")
    parser.add_argument("--nlp-cached", action="store_true")
    parser.add_argument("--tracking-coverage", action="store_true")
    parser.add_argument("--noise", choices=tuple(NOISE_LEVELS), default="none")
    parser.add_argument("--traffic-carry-endpoint", action="store_true")
    parser.add_argument("--route-lanes", nargs="+", type=int)
    parser.add_argument("--d-tracking-map", type=Path)
    parser.add_argument("--d-prediction-cv-budget", type=Path)
    parser.add_argument("--deadline-completion-path", action="store_true",
                        help="offer a road-end completion candidate to all grid arms")
    parser.add_argument("--margin-map", type=Path,
                        help="opt-in Stage 5 situation tracking map under config/")
    parser.add_argument("--prediction-cv-budget", type=Path,
                        help="opt-in Stage 5 CV quantile budget under config/")
    parser.add_argument("--interaction-trace", action="store_true",
                        help="include Stage 6 raw synthetic traffic and candidate event logs")
    parser.add_argument("--interaction-summary", action="store_true",
                        help="include compact Stage 6 outcome/courtesy counters without candidate telemetry")
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--resume", action="store_true",
                        help="append only after verifying identical input/config hashes")
    args = parser.parse_args()

    if (args.d_tracking_map is None) != (args.d_prediction_cv_budget is None):
        parser.error("D measured policy requires both own tracking map and common CV budget")
    if args.d_prototype and args.d_tracking_map is not None:
        parser.error("choose D prototype OR own measured policy")
    if "D" in args.arms and (not (args.d_prototype or args.d_tracking_map) or args.latency == "work"):
        parser.error("D requires explicit prototype/own-margin policy and zero/wall/profile latency")
    if (args.latency == "profile") != (args.latency_profile is not None):
        parser.error("profile mode requires --latency-profile and vice versa")
    if args.stage7_c_map is not None and (args.margin_map is not None or args.prediction_cv_budget is not None):
        parser.error("Stage 7 combined map cannot be mixed with Stage 5 margin inputs")
    for location in (args.stage7_c_map, args.latency_profile, args.d_tracking_map, args.d_prediction_cv_budget):
        if location is not None and (location.resolve().parent != ROOT / "config" or not location.is_file()):
            parser.error("Stage 7 inputs must be existing files under config/")
    latency = LatencyModel.from_profile(args.latency_profile) if args.latency_profile else LatencyModel(mode=args.latency)
    c_policy = None
    d_policy = None
    if args.d_tracking_map is not None:
        from src.funnel.stage7_d_margin import Stage7DMeasuredMargin
        d_policy = Stage7DMeasuredMargin.from_yaml(args.d_tracking_map, args.d_prediction_cv_budget)
    if args.stage7_c_map is not None:
        from src.funnel.stage7_residual import Stage7ResidualMargin
        c_policy = Stage7ResidualMargin.from_yaml(args.stage7_c_map)
        if tuple(args.c_epsilons) != (.05,):
            parser.error("Stage 7 C map requires --c-epsilons 0.05")

    seeds = tuple(range(250)) if args.all_design else tuple(args.seeds)
    cases = design_cases(seeds, arms=args.arms, modes=args.modes,
                         b_margins_m=args.b_margins, c_epsilons=args.c_epsilons)
    if args.t_max <= 0:
        parser.error("--t-max must be positive")
    if (args.margin_map is None) != (args.prediction_cv_budget is None):
        parser.error("Stage 5 C requires both --margin-map and --prediction-cv-budget")
    map_path = (DEFAULT_BUDGET_PATH if args.margin_map is None
                else args.margin_map.resolve())
    prediction_path = (None if args.prediction_cv_budget is None
                       else args.prediction_cv_budget.resolve())
    if prediction_path is not None:
        for location in (map_path, prediction_path):
            if location.parent != ROOT / "config" or not location.is_file():
                parser.error("Stage 5 margin inputs must be existing files under config/")
    settings = {"seeds": seeds, "arms": tuple(args.arms), "modes": tuple(args.modes),
                "b_margins_m": tuple(args.b_margins),
                "latency": args.latency,
                "latency_profile": str(args.latency_profile) if args.latency_profile else None,
                "stage7_c_map": str(args.stage7_c_map) if args.stage7_c_map else None,
                "d_prototype": args.d_prototype,
                "nlp_cached": args.nlp_cached,
                "tracking_coverage": args.tracking_coverage,
                "noise": args.noise,
                "traffic_carry_endpoint": args.traffic_carry_endpoint,
                "route_lanes": args.route_lanes,
                "d_tracking_map": str(args.d_tracking_map) if args.d_tracking_map else None,
                "d_prediction_cv_budget": str(args.d_prediction_cv_budget) if args.d_prediction_cv_budget else None,
                "deadline_completion_path": args.deadline_completion_path,
                "c_epsilons": tuple(args.c_epsilons), "t_max": args.t_max,
                "margin_map": str(map_path.relative_to(ROOT)),
                "interaction_trace": args.interaction_trace,
                "interaction_summary": args.interaction_summary,
                "prediction_cv_budget": (
                    str(prediction_path.relative_to(ROOT)) if prediction_path else None
                )}
    run_signature, digests, runtime = signature(settings)
    output = args.output.resolve()
    output.parent.mkdir(parents=True, exist_ok=True)

    finished: set[str] = set()
    if args.resume:
        if not output.is_file():
            parser.error("--resume requires an existing output file")
        for line_no, line in enumerate(output.read_text(encoding="utf-8").splitlines(), 1):
            row = json.loads(line)
            if row["run_signature"] != run_signature:
                parser.error(f"resume signature differs on line {line_no}")
            if row["case_id"] in finished:
                parser.error(f"duplicate existing case_id on line {line_no}")
            finished.add(row["case_id"])
        unknown = finished - {case.case_id for case in cases}
        if unknown:
            parser.error(f"existing file has cases outside this run: {sorted(unknown)[:3]}")
        mode = "a"
    else:
        mode = "x"  # protect any earlier evidence

    print(f"design cases={len(cases)} completed={len(finished)} output={output}", flush=True)
    with output.open(mode, encoding="utf-8") as stream:
        for index, case in enumerate(cases, 1):
            if case.case_id in finished:
                continue
            if signature(settings)[0] != run_signature:
                raise RuntimeError(
                    "runner inputs/runtime changed before a case; stop and start a new evidence file."
                )
            from src.funnel.margin import NoMargin
            cfg = replace(LoopConfig(seed=case.seed), t_max=args.t_max, latency=latency,
                          planner_method="nlp" if case.arm == "D" else "grid",
                          nlp_cached=args.nlp_cached, record_tracking_coverage=args.tracking_coverage,
                          noise=NOISE_LEVELS[args.noise], traffic_carry_endpoint=args.traffic_carry_endpoint)
            if args.deadline_completion_path:
                cfg = replace(cfg, grid=replace(cfg.grid, deadline_completion_path=True))
            if args.route_lanes is not None:
                cfg = replace(cfg, grid=replace(cfg.grid, allowed_target_lane_indices=tuple(args.route_lanes)))
            policy = (d_policy or NoMargin()) if case.arm == "D" else c_policy if case.arm == "C" else None
            row = run_design_case(
                case, cfg=cfg, budget_path=map_path,
                margin_policy=policy,
                prediction_budget_path=prediction_path,
                include_interaction_trace=args.interaction_trace,
                include_interaction_summary=args.interaction_summary,
            )
            if signature(settings)[0] != run_signature:
                raise RuntimeError(
                    f"runner inputs/runtime changed during {case.case_id}; result was not appended."
                )
            row.update({"run_signature": run_signature, "input_sha256": digests,
                        "runtime_versions": runtime})
            stream.write(json.dumps(row, ensure_ascii=False, sort_keys=True, allow_nan=False) + "\n")
            stream.flush()
            print(f"[{index}/{len(cases)}] {case.case_id} {row['outcome']} "
                  f"collision={row['collision_observed']}", flush=True)


if __name__ == "__main__":
    main()
