"""Evaluate a fixed fitted tracking map on 60 synthetic holdout plans.

    python tools/validate_funnel.py --map config/funnel_map.yaml \
        --output results/funnel_holdout_60.json

The output path must be new.  This tool does not fit, refit, tune, or edit the
map, and it does not read raw exiD trajectories.
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from src.funnel.validate import validate_tracking_holdout  # noqa: E402


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--map", required=True, type=Path, help="fitted design-split map YAML")
    parser.add_argument("--output", required=True, type=Path, help="new JSON evidence path")
    args = parser.parse_args(argv)
    map_path = args.map.resolve(strict=True)
    output_path = args.output.resolve()
    if output_path.suffix.lower() != ".json":
        parser.error("--output must end in .json")
    if output_path == map_path or output_path.exists():
        parser.error("--output must be a new path distinct from --map")
    report = validate_tracking_holdout(map_path)
    output_path.parent.mkdir(parents=True, exist_ok=True)
    with output_path.open("x", encoding="utf-8", newline="\n") as stream:
        json.dump(report, stream, ensure_ascii=False, indent=2, allow_nan=False)
        stream.write("\n")
    print(f"wrote {output_path}")
    print(f"source_map_sha256={report['source_map_sha256']}")
    print(f"status={report['status']} cases={report['seed_count']}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
