"""tools/reproduce.py: its batch list is exactly the archived held-out batches,
and report comparison ignores only the provenance header. Nothing is run."""
from __future__ import annotations

import json
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "tools"))
import reproduce as rp  # noqa: E402


def _settings(args: list[str]) -> dict:
    s = {"arms": ["A", "B", "C"], "epsilon": 0.05, "latency": "work", "noise": "large"}
    i = 0
    while i < len(args):
        key, val = args[i].lstrip("-"), args[i + 1]
        s[key] = [val] if key == "arms" else (float(val) if key == "epsilon" else val)
        i += 2
    return s


def test_batches_are_the_archived_held_out_batches():
    archived = sorted(p.name for p in (REPO / "results" / "runs").glob("heldout-*"))
    assert sorted(f"heldout-{suffix}" for suffix, _ in rp.BATCHES) == archived
    for suffix, args in rp.BATCHES:
        run = json.loads((REPO / "results" / "runs" / f"heldout-{suffix}" / "run.json").read_text())
        want = _settings(args)
        assert run["arms"] == want["arms"]
        assert float(run["epsilon"]) == want["epsilon"]
        assert run["latency"] == want["latency"] and run["noise"] == want["noise"]
        assert (run["seeds"]["first"], run["seeds"]["last"]) == (1000, 1299)


def test_batch_commands_never_touch_the_archive():
    for cmd in rp.batch_commands(jobs=4):
        name = cmd[cmd.index("--name") + 1]
        assert name.startswith("reproduce-") and "--force" not in cmd


def test_body_drops_only_the_header():
    a = "# T `reproduce`\n- commit: x\n## One\nreproduce-abc row\n## Two\n"
    b = "# T `heldout`\n- commit: y\n## One\nheldout-abc row\n## Two\n"
    assert rp.body(a, "reproduce") == rp.body(b, "heldout")
    assert rp.body(a, "reproduce") != rp.body(b.replace("row", "other"), "heldout")
