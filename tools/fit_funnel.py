"""Fit a candidate-conditioned ego tracking margin from design seeds only.

This tool does not open the 60 reserved funnel-holdout seeds or raw exiD tracks.
It writes a new schema-2 tracking map at an explicitly supplied path.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import platform
import sys
from concurrent.futures import ProcessPoolExecutor
from datetime import date
from pathlib import Path

import numpy as np
import scipy
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from src.funnel.fit import (  # noqa: E402
    fit_tracking_map,
    observe_tracking,
    plan_features,
    sample_tracking_case,
)


ROOT = Path(__file__).resolve().parents[1]


def _sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _one_design_seed(seed: int) -> tuple[int, dict, np.ndarray, np.ndarray, dict]:
    case = sample_tracking_case(seed, "design")
    lon, lat = observe_tracking(case)
    return (
        seed, plan_features(case.sampled), lon, lat,
        {
            "seed": seed,
            "v0_mps": case.v0_mps,
            "speed_offset_mps": case.speed_offset_mps,
            "transition_s": case.transition_s,
            "noise": case.noise_name,
        },
    )


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--output", type=Path, required=True,
                        help="new schema-2 YAML path; existing files are not overwritten")
    parser.add_argument("--workers", type=int, default=6)
    args = parser.parse_args(argv)
    if args.workers < 1:
        parser.error("--workers must be positive")
    output = args.output.resolve()
    if output.exists():
        parser.error(f"output already exists: {output}")
    if not output.parent.is_dir():
        parser.error(f"output parent directory does not exist: {output.parent}")

    seeds = tuple(range(250))
    if args.workers == 1:
        rows = [_one_design_seed(seed) for seed in seeds]
    else:
        with ProcessPoolExecutor(max_workers=args.workers) as pool:
            rows = list(pool.map(_one_design_seed, seeds, chunksize=2))
    if tuple(row[0] for row in rows) != seeds:
        raise RuntimeError("design rows were not returned in seed order")
    features = [row[1] for row in rows]
    lon = np.stack([row[2] for row in rows])
    lat = np.stack([row[3] for row in rows])
    document = fit_tracking_map(seeds, features, lon, lat)
    parameters = [row[4] for row in rows]
    parameter_json = json.dumps(parameters, sort_keys=True, separators=(",", ":"),
                                allow_nan=False).encode("utf-8")
    document["generated_on"] = date.today().isoformat()
    document["provenance"] = {
        "summary_path": "config/exid_merge.yaml",
        "summary_sha256": _sha256(ROOT / "config" / "exid_merge.yaml"),
        "fit_module_path": "src/funnel/fit.py",
        "fit_module_sha256": _sha256(ROOT / "src" / "funnel" / "fit.py"),
        "fit_cli_path": "tools/fit_funnel.py",
        "fit_cli_sha256": _sha256(Path(__file__)),
        "requirements_lock_sha256": _sha256(ROOT / "requirements.lock"),
        "design_plan_parameters_sha256": hashlib.sha256(parameter_json).hexdigest(),
        "python": platform.python_version(),
        "numpy": np.__version__,
        "scipy": scipy.__version__,
    }
    # Exclusive creation protects a prior fitted map and the Stage-4 budget.
    with output.open("x", encoding="utf-8") as stream:
        yaml.safe_dump(document, stream, sort_keys=False, allow_unicode=True)
    print(f"wrote {output}")
    print(f"design plans={len(rows)}; observed feature support={document['feature_support']}")
    print("holdout seeds 7000..7059 were not accessed")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
