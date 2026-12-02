"""Batch episodes and the runner: the row an episode leaves, which seeds may
run, and the provenance every run file starts with (AGENTS.md rule 7)."""
from __future__ import annotations

import importlib.util
import json
from pathlib import Path

import pytest

from src.sim.batch import Episode, check_seeds, split_of
from src.sim.loop import OUTCOMES

REPO = Path(__file__).resolve().parents[1]


def _runner():
    spec = importlib.util.spec_from_file_location("run_batch", REPO / "tools" / "run_batch.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def test_seeds_run_only_where_the_manifest_lets_them(monkeypatch):
    import src.sim.batch as batch
    assert check_seeds([0, 249]) == "design"
    assert split_of(1000) == "held_out" and split_of(7000) == "funnel_holdout"
    # Held-out seeds wait for the freeze (config/frozen_v1.yaml), and then run.
    monkeypatch.setattr(batch, "frozen", lambda: False)
    with pytest.raises(ValueError, match="frozen"):
        check_seeds([1000])
    monkeypatch.setattr(batch, "frozen", lambda: True)
    assert check_seeds([1000, 1299]) == "held_out"
    with pytest.raises(ValueError, match="open-loop"):
        check_seeds([7000])
    with pytest.raises(ValueError, match="no split"):
        check_seeds([500])
    with pytest.raises(ValueError, match="one split"):
        check_seeds([0, 1000])


def test_an_episode_refuses_what_it_cannot_run():
    with pytest.raises(ValueError, match="arm"):
        Episode(seed=0, arm="E", mode="reactive")
    with pytest.raises(ValueError, match="epsilon"):
        Episode(seed=0, arm="C", mode="reactive", epsilon=0.07)
    with pytest.raises(ValueError, match="mode"):
        Episode(seed=0, arm="C", mode="replay")


def test_the_seed_list_reads_ranges_and_lists():
    parse = _runner().parse_seeds
    assert parse("0-3") == [0, 1, 2, 3]
    assert parse("5,0-1, 9") == [0, 1, 5, 9]


def test_a_run_writes_its_provenance_and_one_row_per_episode(tmp_path):
    """One episode through the runner (src/sim/batch.py, run_episode): its row
    and the provenance every run file starts with."""
    out = tmp_path / "run"
    code = _runner().main(["--name", "test", "--seeds", "0", "--arms", "A",
                           "--modes", "non_reactive", "--jobs", "1", "--out", str(out),
                           "--allow-dirty"])
    assert code == 0
    prov = json.loads((out / "run.json").read_text())
    assert len(prov["commit"]) == 40 and prov["seeds"] == {"first": 0, "last": 0, "n": 1,
                                                          "split": "design"}
    assert prov["command"].startswith("python tools/run_batch.py --name test")
    assert set(prov["config_sha256"]) >= {"config/margins.yaml", "scenarios/manifest.yaml"}
    assert prov["numpy"] and prov["casadi"]               # the solver build arm D depends on
    assert prov["blas_threads"] == "1"                   # one planner, one core

    rows = (out / "episodes.jsonl").read_text().splitlines()
    assert len(rows) == 1
    row = json.loads(rows[0])
    assert (row["seed"], row["arm"], row["mode"]) == (0, "A", "non_reactive")
    assert row["outcome"] in OUTCOMES
    assert row["scene"]["seed"] == 0 and sum(row["scene"]["cars_per_lane"]) >= 1
    assert row["n_plans"] > 0 and row["planner"]["wall_ms_p99"] > 0.0
    assert row["noise"] == "large"                       # the declared condition
    assert set(row["rss"]) == {"ego_frames", "ego_time_s", "ego_events", "other_frames", "calibrated",
                               "max_deficit_m", "collision_fault"}

    summary = (out / "summary.md").read_text().splitlines()
    assert summary[0] == "# Batch `test`"
    assert any(line.startswith(f"- commit: `{prov['commit']}`") for line in summary)
    if not prov["reportable"]:
        assert "NOT REPORTABLE" in summary[2]
