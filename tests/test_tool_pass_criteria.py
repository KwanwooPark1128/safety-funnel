"""tools/pass_criteria.py: the exact tests, Holm, the verdicts as the criteria are
worded, and a whole report from run files it is handed."""
from __future__ import annotations

import importlib.util
import json
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[1]


def _tool():
    spec = importlib.util.spec_from_file_location("pass_criteria", REPO / "tools" / "pass_criteria.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _row(seed, arm, mode="reactive", outcome="merged", fault=False, frames=0, collision_fault=None,
         wall_ms=20.0, delay_s=0.02):
    return {"seed": seed, "arm": arm, "mode": mode, "outcome": outcome, "latency_s_max": delay_s,
            "planner": {"wall_ms_p99": wall_ms},
            "rss": {"calibrated": {"ego_at_fault": fault, "frames": frames, "collision_fault": collision_fault}}}


def _rows(n=20):
    """A at fault in 5 seeds; B never; C merges more than B but is at fault once; D slow, merges 85%."""
    rows = []
    for s in range(n):
        for m in ("reactive", "non_reactive"):
            rows.append(_row(s, "A", m, fault=s < 5, frames=3 if s < 5 else 0))
            rows.append(_row(s, "B", m, outcome="merged" if s < 18 else "stopped"))
            rows.append(_row(s, "C", m, fault=(s == 0 and m == "reactive"), frames=2 if s == 0 else 0))
            rows.append(_row(s, "D", m, outcome="merged" if s < 17 else "collision",
                             wall_ms=900.0, delay_s=0.5))
    return rows


def test_the_sign_test_is_exact_and_two_sided():
    pc = _tool()
    assert pc.sign_test(np.array([1, 1, 1, 1, 1, 1, 0, 0])) == (6, 0, 2 / 64)
    assert pc.sign_test(np.array([2, -1, 0])) == (1, 1, 1.0)
    assert pc.sign_test(np.zeros(5)) == (0, 0, 1.0)


def test_holm_adjusts_in_order_and_stays_monotone():
    pc = _tool()
    assert np.allclose(pc.holm([0.01, 0.04, 0.03]), [0.03, 0.06, 0.06])
    assert pc.holm([0.5, 0.9]) == [1.0, 1.0]


def test_a_bootstrap_of_a_constant_is_that_constant():
    pc = _tool()
    draws = pc.bootstrap(np.ones((2, 30)), 200, np.random.default_rng(0))
    assert draws.shape == (200,) and np.all(draws == 1.0)


def test_verdicts_follow_the_wording_of_the_criteria():
    pc = _tool()
    verdicts = {i: (m, v) for i, m, v in pc.criteria(pc.Runs(_rows()), 200, np.random.default_rng(0))}
    assert verdicts["S1"][1] == "pass"
    assert verdicts["S2"][1] == "**fail** (more often at fault)"
    assert verdicts["S3"][1] == "pass"
    assert verdicts["S4"][1] == "pass"
    assert verdicts["S6"][1] == "**fail** (D below 90%)"
    assert "C 20/20" in verdicts["S6"][0] and "D 17/20" in verdicts["S6"][0]


def test_a_seed_counts_once_in_the_paired_tests():
    pc = _tool()
    tests = {(t["pair"], t["what"]): t for t in pc.primary_tests(pc.Runs(_rows()))}
    ab = tests[(("A", "B"), "at fault")]
    assert (ab["pos"], ab["neg"]) == (5, 0) and ab["p"] == 2 / 32
    cd = tests[(("C", "D"), "collision")]
    assert (cd["pos"], cd["neg"]) == (0, 3)
    assert all(t["p_holm"] >= t["p"] for t in tests.values())


def test_the_frontier_keeps_each_curve_within_the_allowed_fault_rate():
    pc = _tool()
    rows = _rows()
    runs = {("abc", 0.05, ""): pc.Runs([r for r in rows if r["arm"] in "ABC"]),
            ("d", 0.05, ""): pc.Runs([r for r in rows if r["arm"] == "D"])}
    table = {line.split(" | ")[0].strip("| "): line.split(" | ")[1:] for line in pc.frontier(runs)[2:]}
    b, c, d_on, d_off = table["0%"]
    assert b.startswith("90.0% (eps 0.05") and c == "—" and d_on.startswith("85.0%") and d_off.strip(" |") == "—"
    assert table["5%"][1].startswith("100.0% (eps 0.05, at fault 2.5%)")


def test_a_report_is_written_from_the_run_files(tmp_path, monkeypatch):
    pc = _tool()
    monkeypatch.setattr(pc, "REPO", tmp_path)
    rows = _rows()
    for name, arms in (("check-abc-eps0.05", "ABC"), ("check-d-eps0.05", "D")):
        folder = tmp_path / "results" / "runs" / name
        folder.mkdir(parents=True)
        (folder / "episodes.jsonl").write_text("".join(json.dumps(r) + "\n" for r in rows if r["arm"] in arms))
        (folder / "run.json").write_text(json.dumps(
            {"commit": "0" * 40, "reportable": True, "seeds": {"first": 0, "last": 19, "split": "design"},
             "epsilon": 0.05, "latency": "work", "noise": "large"}))
    out = tmp_path / "report.md"
    assert pc.main(["--prefix", "check", "--resamples", "100", "--out", str(out)]) == 0
    text = out.read_text()
    assert "| S2 |" in text and "| C | 0.05 | both | 100.0% |" in text
    (tmp_path / "results" / "runs" / "check-d-eps0.05" / "run.json").write_text(json.dumps(
        {"commit": "0" * 40, "reportable": False, "seeds": {}, "epsilon": 0.05}))
    assert pc.main(["--prefix", "check", "--resamples", "100"]) == 2
