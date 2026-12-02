"""tools/fault_diagnosis.py: the causes it reads off the calibrated verdict, the
pairing across arms, and a replay that reproduces the run file exactly."""
from __future__ import annotations

import importlib.util
import json
from pathlib import Path

from src.eval.rss import HumanBaseline

REPO = Path(__file__).resolve().parents[1]
HUMAN = HumanBaseline(cut_in_follower=12.0, cut_in_leader=8.0, following=6.0)


def _tool():
    spec = importlib.util.spec_from_file_location("fault_diagnosis", REPO / "tools" / "fault_diagnosis.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _row(seed, arm, mode="reactive", at_fault=True, u_lead=None, u_rear=None, following=0,
         collision=None, outcome="merged"):
    return {"seed": seed, "arm": arm, "mode": mode, "outcome": outcome,
            "scene": {"entry": {"lead_gap": 10.0, "lead_dv": 0.0, "rear_gap": None, "rear_dv": None}},
            "rss": {"calibrated": {"u_lead": u_lead, "u_rear": u_rear, "ego_at_fault": at_fault,
                                   "unsafe_following_frames": following,
                                   "collision_fault": collision}}}


def test_causes_are_read_against_the_human_thresholds():
    fd = _tool()
    assert fd.causes(_row(0, "C", u_lead=9.0), HUMAN) == ("leader",)
    assert fd.causes(_row(0, "C", u_rear=13.0, collision="ego"), HUMAN) == ("follower", "collision")
    assert fd.causes(_row(0, "C", u_lead=7.9, following=3), HUMAN) == ("following",)
    assert fd.causes(_row(0, "C", at_fault=False, u_lead=20.0), HUMAN) == ()


def test_at_fault_episodes_pair_with_the_same_seed_and_mode():
    fd = _tool()
    rows = [_row(1, "C", u_lead=9.0), _row(2, "C", at_fault=False),
            _row(1, "B", at_fault=False, u_lead=1.0), _row(1, "B", mode="non_reactive", at_fault=False)]
    pairs = fd.paired(rows, "C", "B", HUMAN)
    assert [(c["seed"], b["mode"], b["rss"]["calibrated"]["u_lead"]) for c, b in pairs] == [(1, "reactive", 1.0)]
    counts = fd.breakdown(rows, HUMAN)
    assert counts[("C", "reactive")]["at_fault"] == 1 and counts[("C", "reactive")]["leader"] == 1
    assert counts[("B", "reactive")]["at_fault"] == 0


def test_a_replay_reproduces_the_run_file_and_measures_the_cut_in():
    """Design seed 6, C, reactive, eps 0.05: at fault for cutting in close
    behind the target-lane leader. The replay goes through the batch runner's
    own code, so its row is the run file's row."""
    fd = _tool()
    run = json.loads((REPO / "results/runs/design-abc-eps0.05/run.json").read_text())
    file_row = next(r for r in map(json.loads, (REPO / "results/runs/design-abc-eps0.05/episodes.jsonl")
                                   .read_text().splitlines())
                    if (r["seed"], r["arm"], r["mode"]) == (6, "C", "reactive"))
    x = fd._replay_one((6, "C", "reactive", run["epsilon"], run["latency"], run["noise"]))
    assert x["row"]["outcome"] == file_row["outcome"]
    assert x["row"]["rss"]["calibrated"] == file_row["rss"]["calibrated"]
    assert x["crossed"] and 0.0 < x["leader"]["gap"] < x["leader"]["need"] / HumanBaseline.from_config().cut_in_leader
