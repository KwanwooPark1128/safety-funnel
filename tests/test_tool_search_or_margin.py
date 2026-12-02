"""tools/search_or_margin.py (DESIGN.md section 9.6, diagnostic 3): which
episodes it looks at, the order of its verdict, C's grid at a state, and a
replay of D that reproduces the run file."""
from __future__ import annotations

import importlib.util
import json
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]


def _tool():
    spec = importlib.util.spec_from_file_location("search_or_margin", REPO / "tools" / "search_or_margin.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def test_it_looks_where_d_merged_and_c_did_not():
    som = _tool()
    c = [{"seed": 1, "mode": "reactive", "arm": "C", "outcome": "stopped"},
         {"seed": 2, "mode": "reactive", "arm": "C", "outcome": "merged"},
         {"seed": 3, "mode": "reactive", "arm": "C", "outcome": "off_road"}]
    d = [{"seed": 1, "mode": "reactive", "arm": "D", "outcome": "merged"},
         {"seed": 2, "mode": "reactive", "arm": "D", "outcome": "merged"},
         {"seed": 3, "mode": "reactive", "arm": "D", "outcome": "collision"}]
    assert som.only_d_merged(c, d) == [(1, "reactive")]


def test_the_verdict_asks_c_s_grid_first():
    som = _tool()
    assert som.verdict(d_passes=False, grid_lane0_passing=2) == "earlier"
    assert som.verdict(d_passes=True, grid_lane0_passing=1) == "earlier"
    assert som.verdict(d_passes=True, grid_lane0_passing=0) == "search"
    assert som.verdict(d_passes=False, grid_lane0_passing=0) == "margin"


def test_on_a_free_road_c_s_grid_has_lane_change_candidates_that_pass():
    som = _tool()
    road = som.MergeRoad()
    kw = dict(s0=75.0, d0=road.dropping.d_center, v0=21.0, acc0=0.0, v_ref=24.0, actors=())
    assert som.grid_lane0_passing(kw, road, 0.05) > 0


def test_a_replay_of_d_reproduces_the_run_file():
    """Design seed 13, reactive, eps 0.05, latency work: D merged, C stopped."""
    som = _tool()
    run = json.loads((REPO / "results/runs/design-d-eps0.05/run.json").read_text())
    file_row = next(r for r in map(json.loads, (REPO / "results/runs/design-d-eps0.05/episodes.jsonl")
                                   .read_text().splitlines())
                    if (r["seed"], r["mode"]) == (13, "reactive"))
    x = som.replay((13, "reactive", run["epsilon"], run["latency"], run["noise"]))
    assert x["row"]["outcome"] == file_row["outcome"] == "merged"
    assert x["row"]["rss"]["calibrated"] == file_row["rss"]["calibrated"]
    assert x["verdict"] in som.VERDICTS
