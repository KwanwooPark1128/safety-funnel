"""Select a *provisional* arm-B constant from a complete reactive design sweep.

The fixed 250-seed, 5-margin rule lives in src/eval/selection.py.  This tool
never reads held-out results and never modifies config/frozen_v1.yaml.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import sys
from dataclasses import asdict
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from src.eval.selection import select_b_on_design  # noqa: E402


def verify_rule_provenance(rows: list[dict], rule_sha256: str) -> None:
    """Refuse to apply a selection rule changed since the design sweep."""
    for index, row in enumerate(rows, 1):
        inputs = row.get("input_sha256")
        if not isinstance(inputs, dict):
            raise ValueError(f"B row {index} lacks the input SHA-256 manifest")
        if inputs.get("src/eval/selection.py") != rule_sha256:
            raise ValueError(
                f"B row {index} used a different selection rule; rerun the design sweep"
            )


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    source = args.input.resolve()
    rows = []
    signatures = set()
    for line in source.read_text(encoding="utf-8").splitlines():
        row = json.loads(line)
        if row.get("arm") == "B" and row.get("mode") == "reactive":
            rows.append(row)
            signatures.add(row["run_signature"])
    if len(signatures) != 1:
        parser.error("B rows must come from one identical-input batch signature")
    rule_sha256 = hashlib.sha256((ROOT / "src/eval/selection.py").read_bytes()).hexdigest()
    try:
        verify_rule_provenance(rows, rule_sha256)
        selected = select_b_on_design(rows)
    except (KeyError, TypeError, ValueError) as exc:
        parser.error(str(exc))
    result = {
        "status": selected.status,
        "selected_margin_m": selected.selected_margin_m,
        "rankings": [asdict(item) for item in selected.rankings],
        "source_jsonl": str(source),
        "source_sha256": hashlib.sha256(source.read_bytes()).hexdigest(),
        "run_signature": next(iter(signatures)),
        "selection_rule_sha256": rule_sha256,
        "limitation": (
            "observed ego/traffic contact and unresolved traffic emergencies are adverse; "
            "ego-at-fault attribution is unavailable"
        ),
    }
    output = args.output.resolve()
    output.parent.mkdir(parents=True, exist_ok=True)
    with output.open("x", encoding="utf-8") as stream:
        json.dump(result, stream, ensure_ascii=False, indent=2)
        stream.write("\n")
    print(f"provisional arm B = {selected.selected_margin_m:g} m; {output}")


if __name__ == "__main__":
    main()
