"""Diagnostic 3 (DESIGN.md section 9.6): where only D merged, did C lose on search or on its margin?

Exploratory, not a result. For every seed and traffic mode where arm D merged
and arm C did not, D's episode is run again through the batch runner's own
code (src/sim/batch.py, run_episode; design seeds only) and checked against
its run file. D's plan in force when the ego's CoG crossed into lane 0 -- the
plan that made the merge -- is then put through C's filter, at the state and
with the cars D planned from:

  envelope   Envelope.check, the same code both arms pass
  C margin   conflicts() with C's margin at the run's eps, against the cars
             the ego is responsible for (planner/conflict.py)

and C's own grid is asked, at that same state, how many lane-0 candidates pass
the same filter. The verdict, in this order:

  earlier    at D's state some lane-0 grid candidate passes C's filter: C
             would have merged there, so it lost earlier, on the way to
             another state
  search     none does, but D's plan passes: the merge existed for C's checks
             and C's search did not offer it
  margin     neither passes: at that state C's margin forbids merging

Where D's plan fails C's filter, the binding axis is named: it is checked
again with C's margin on one axis and D's on the other.

    python tools/search_or_margin.py [--c-run design-abc-eps0.05] [--d-run design-d-eps0.05]
        [--jobs N] [--out results/<date>-search-or-margin.md]
"""
from __future__ import annotations

import argparse
import json
import os
import shlex
import subprocess
import sys
from collections import Counter
from multiprocessing import Pool
from pathlib import Path

# One planner, one core, as every run (tools/run_batch.py).
os.environ["OPENBLAS_NUM_THREADS"] = os.environ["OMP_NUM_THREADS"] = "1"

import numpy as np  # noqa: E402

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO))

import src.planner.nlp as nlp  # noqa: E402
import src.sim.batch as batch  # noqa: E402
from src.funnel.margins import margin  # noqa: E402
from src.model.params import REFERENCE_CAR as P  # noqa: E402
from src.planner.candidates import CandidateGrid, generate as grid_candidates  # noqa: E402
from src.planner.conflict import MarginProfile, conflicts, responsible_for  # noqa: E402
from src.planner.envelope import Envelope  # noqa: E402
from src.road import MergeRoad  # noqa: E402

VERDICTS = ("earlier", "search", "margin")


def only_d_merged(c_rows: list[dict], d_rows: list[dict]) -> list[tuple[int, str]]:
    """(seed, mode) where D merged and C did not, in order."""
    c = {(r["seed"], r["mode"]): r for r in c_rows if r["arm"] == "C"}
    return sorted((r["seed"], r["mode"]) for r in d_rows
                  if r["arm"] == "D" and r["outcome"] == "merged"
                  and c.get((r["seed"], r["mode"]), {}).get("outcome", "merged") != "merged")


def verdict(d_passes: bool, grid_lane0_passing: int) -> str:
    if grid_lane0_passing > 0:
        return "earlier"
    return "search" if d_passes else "margin"


def c_filter(sam, kw: dict, road: MergeRoad, eps: float,
             profile: MarginProfile | None = None) -> tuple[bool, list[int]]:
    """C's checks on one trajectory: the envelope, and the traffic check with C's margin."""
    cars = responsible_for(kw.get("actors", ()), road, kw["s0"], kw["d0"], kw.get("dd0", 0.0), P)
    hit = conflicts(sam, cars, road, P, profile or margin("C", eps))
    return bool(Envelope(P, road).check(sam).feasible and not hit), hit


def binding_axis(sam, kw: dict, road: MergeRoad, eps: float) -> str:
    """Which of C's two margins stops a trajectory: C's on one axis, D's on the other."""
    mc, md = margin("C", eps), margin("D", eps)
    lon_only = c_filter(sam, kw, road, eps, MarginProfile(tau=mc.tau, lon=mc.lon, lat=md.lat))[0]
    lat_only = c_filter(sam, kw, road, eps, MarginProfile(tau=mc.tau, lon=md.lon, lat=mc.lat))[0]
    return {(True, False): "lateral", (False, True): "longitudinal",
            (False, False): "both"}.get((lon_only, lat_only), "neither alone")


def grid_lane0_passing(kw: dict, road: MergeRoad, eps: float) -> int:
    """How many of C's grid candidates into lane 0 pass C's filter at this state."""
    grid = CandidateGrid()
    n = 0
    for cand in grid_candidates(road, s0=kw["s0"], d0=kw["d0"], v0=kw["v0"], acc0=kw["acc0"],
                                v_ref=kw["v_ref"], dd0=kw.get("dd0", 0.0),
                                ddd0=kw.get("ddd0", 0.0), grid=grid):
        if cand.path.target_lane is not road.through[0]:
            continue
        n += c_filter(cand.sample(road, dt=0.02, T=grid.horizon), kw, road, eps)[0]
    return n


def replay(job: tuple) -> dict:
    """D's episode again, its plans kept; the plan in force at the crossing, through C's filter."""
    seed, mode, eps, latency, noise = job
    calls, captured = [], {}
    real_plan, real_run = nlp.NlpPlanner.plan, batch.run

    def keep_plan(self, road, *a, **k):
        pl = real_plan(self, road, *a, **k)
        calls.append((dict(zip(("s0", "d0", "v0", "acc0"), a)) | k, pl))
        return pl

    def keep_run(*a, **k):
        captured["log"] = log = real_run(*a, **k)
        return log

    nlp.NlpPlanner.plan, batch.run = keep_plan, keep_run
    try:
        row = batch.run_episode(batch.Episode(seed=seed, arm="D", mode=mode, epsilon=eps,
                                              latency=latency, noise=noise))
    finally:
        nlp.NlpPlanner.plan, batch.run = real_plan, real_run
    road, log = MergeRoad(), captured["log"]
    lane0 = road.through[0]
    crossed = np.nonzero(np.asarray(log.frames["d"]) >= lane0.d_center - 0.5 * lane0.width)[0]
    out = {"seed": seed, "mode": mode, "row": row}
    if not crossed.size:
        return out
    k = int(crossed[0])
    pid = int(log.frames["plan_id"][k])
    out["t_cross"] = float(log.frames["t"][k])
    if pid < 0 or pid >= len(calls):
        out["fallback_at_cross"] = True
        return out
    kw, pl = calls[pid]
    passes, hit = c_filter(pl.trajectory, kw, road, eps)
    own_hit = conflicts(pl.trajectory, responsible_for(kw.get("actors", ()), road, kw["s0"],
                                                       kw["d0"], kw.get("dd0", 0.0), P),
                        road, P, margin("D", eps))
    n_grid = grid_lane0_passing(kw, road, eps)
    axis = "—" if passes else binding_axis(pl.trajectory, kw, road, eps)
    out.update(plan_id=pid, s0=kw["s0"], v0=kw["v0"], d_passes=passes, conflicts=hit, axis=axis,
               d_own_margin_ok=not own_hit, grid_lane0_passing=n_grid,
               verdict=verdict(passes, n_grid))
    return out


def _git(*a: str) -> str:
    return subprocess.run(["git", *a], cwd=REPO, capture_output=True, text=True).stdout.strip()


def report(argv, c_name: str, d_name: str, c_run: dict, d_run: dict, c_rows: list[dict],
           d_rows: list[dict], results: list[dict]) -> str:
    dirty = bool(_git("status", "--porcelain", "--untracked-files=no"))
    c = {(r["seed"], r["mode"]): r for r in c_rows if r["arm"] == "C"}
    d = {(r["seed"], r["mode"]): r for r in d_rows if r["arm"] == "D"}
    L = [f"# Search or margin: where only D merged (`{d_name}` against `{c_name}`)", "",
         f"- commit: `{_git('rev-parse', 'HEAD')}`{' (UNCOMMITTED CHANGES: not reportable)' if dirty else ''}",
         f"- command: `python tools/search_or_margin.py {shlex.join(argv)}`",
         f"- run files: `{c_name}` at `{c_run['commit'][:7]}`, `{d_name}` at `{d_run['commit'][:7]}`; "
         f"seeds {d_run['seeds']['first']}-{d_run['seeds']['last']} ({d_run['seeds']['split']}); "
         f"eps {d_run['epsilon']}, D latency {d_run['latency']}, C latency {c_run['latency']}, noise {d_run['noise']}",
         "", "Exploratory diagnostics (DESIGN.md section 9.6, diagnostic 3), not a result. "
         "D's plan in force when the ego crossed into lane 0, put through C's filter at D's state; "
         "C's grid asked at the same state.", "",
         "| seed | mode | C outcome | D crossed at [s] | D plan passes C's filter | cars in conflict "
         "under C's margin | binding axis | passes D's own margin | lane-0 grid candidates passing | "
         "verdict | replay = run file |", "|---|---|---|---|---|---|---|---|---|---|---|"]
    for x in results:
        key = (x["seed"], x["mode"])
        same = (x["row"]["outcome"] == d[key]["outcome"]
                and x["row"]["rss"]["calibrated"] == d[key]["rss"]["calibrated"])
        if "verdict" not in x:
            note = "fallback in force at the crossing" if x.get("fallback_at_cross") else "never crossed"
            L.append(f"| {x['seed']} | {x['mode']} | {c[key]['outcome']} | {x.get('t_cross', float('nan')):.2f} | "
                     f"— | — | — | — | — | {note} | {'yes' if same else '**NO**'} |")
            continue
        L.append(f"| {x['seed']} | {x['mode']} | {c[key]['outcome']} | {x['t_cross']:.2f} | "
                 f"{'yes' if x['d_passes'] else 'no'} | {x['conflicts'] or '—'} | {x['axis']} | "
                 f"{'yes' if x['d_own_margin_ok'] else 'no'} | {x['grid_lane0_passing']} | "
                 f"**{x['verdict']}** | {'yes' if same else '**NO**'} |")
    tally = Counter(x.get("verdict", "unclassified") for x in results)
    L += ["", "Verdicts: " + ", ".join(f"{k} {tally[k]}" for k in (*VERDICTS, "unclassified") if tally[k]),
          "", "- **earlier**: at D's state C's grid would merge too; C lost on the way, in another state.",
          "- **search**: D's merge passes C's checks; no lane-0 grid candidate does at that state.",
          "- **margin**: neither D's merge nor any lane-0 grid candidate passes C's checks at that state.",
          "- binding axis: where D's plan fails C's filter, the axis on which C's margin "
          "(D's on the other) still stops it."]
    return "\n".join(L) + "\n"


def main(argv: list[str] | None = None) -> int:
    argv = sys.argv[1:] if argv is None else argv
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--c-run", default="design-abc-eps0.05")
    ap.add_argument("--d-run", default="design-d-eps0.05")
    ap.add_argument("--jobs", type=int, default=max(1, (os.cpu_count() or 2) - 2))
    ap.add_argument("--out", default=None)
    a = ap.parse_args(argv)
    runs = REPO / "results" / "runs"
    load = lambda n: [json.loads(x) for x in (runs / n / "episodes.jsonl").read_text().splitlines()]  # noqa: E731
    c_rows, d_rows = load(a.c_run), load(a.d_run)
    c_run = json.loads((runs / a.c_run / "run.json").read_text())
    d_run = json.loads((runs / a.d_run / "run.json").read_text())
    if d_run["seeds"]["split"] != "design" or c_run["seeds"]["split"] != "design":
        sys.exit("replays run design seeds only")
    if float(c_run["epsilon"]) != float(d_run["epsilon"]) or c_run["noise"] != d_run["noise"]:
        sys.exit("the two runs differ in eps or noise")
    jobs = [(s, m, float(d_run["epsilon"]), d_run["latency"], d_run["noise"])
            for s, m in only_d_merged(c_rows, d_rows)]
    with Pool(a.jobs) as pool:
        results = pool.map(replay, jobs)
    text = report(argv, a.c_run, a.d_run, c_run, d_run, c_rows, d_rows, results)
    if a.out:
        Path(a.out).write_text(text)
        print(f"wrote {a.out}")
    else:
        print(text)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
