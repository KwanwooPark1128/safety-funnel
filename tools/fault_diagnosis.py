"""Why an arm ends up at fault -- a diagnosis of the calibrated RSS verdict.

Exploratory (DESIGN.md section 9.6), not a result. Reads one run folder and,
for every episode the calibrated yardstick puts at fault (src/eval/rss.py,
DESIGN.md section 9.2), says what triggered it:

  leader     at the lane change, closer behind the target-lane car ahead than
             95% of exiD's drivers (u_lead above the human p95)
  follower   at the lane change, closer ahead of the target-lane car behind
             than 95% of exiD's drivers (u_rear above the human p95)
  following  after merging, following closer than 95% of exiD's drivers
  collision  a collision that is the ego's fault on the same yardstick

Then it pairs each at-fault episode of one arm with the same seed and traffic
mode of another (default C against B), and compares the entry scenes of the
at-fault episodes with the rest. With --replay, those episodes are run again
through the batch runner's own code (src/sim/batch.py, run_episode; design
seeds only) to measure the lane change in metres, and each replay is checked
against the run file.

    python tools/fault_diagnosis.py --run design-abc-eps0.05 [--arm C] [--against B]
        [--replay] [--jobs N] [--out results/<date>-fault-diagnosis.md]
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

import src.sim.batch as batch  # noqa: E402
from src.eval.rss import HumanBaseline, RSSParams, safe_distance  # noqa: E402
from src.funnel.margins import margin  # noqa: E402
from src.model.frames import body_extents  # noqa: E402
from src.model.params import REFERENCE_CAR as P  # noqa: E402
from src.road import MergeRoad  # noqa: E402
from src.sim.scene import generate  # noqa: E402

CAUSES = ("leader", "follower", "following", "collision")


def causes(row: dict, human: HumanBaseline) -> tuple[str, ...]:
    """What put this episode at fault, in CAUSES order; empty if it is not."""
    c = row["rss"]["calibrated"]
    if not c.get("ego_at_fault"):
        return ()
    found = {"leader": (c.get("u_lead") or 0.0) > human.cut_in_leader,
             "follower": (c.get("u_rear") or 0.0) > human.cut_in_follower,
             "following": (c.get("unsafe_following_frames") or 0) > 0,
             "collision": c.get("collision_fault") == "ego"}
    return tuple(k for k in CAUSES if found[k])


def breakdown(rows: list[dict], human: HumanBaseline) -> dict:
    """(arm, mode) -> counts: n, at fault, and each cause (an episode can have several)."""
    out: dict = {}
    for r in rows:
        k = out.setdefault((r["arm"], r["mode"]), Counter())
        k["n"] += 1
        found = causes(r, human)
        k["at_fault"] += bool(found)
        for c in found:
            k[c] += 1
    return out


def paired(rows: list[dict], arm: str, against: str, human: HumanBaseline) -> list[tuple]:
    """Each at-fault episode of `arm` with the episode of `against` on the same seed and mode."""
    other = {(r["seed"], r["mode"]): r for r in rows if r["arm"] == against}
    return [(r, other.get((r["seed"], r["mode"])))
            for r in sorted(rows, key=lambda r: (r["mode"], r["seed"]))
            if r["arm"] == arm and causes(r, human)]


def _median(values: list) -> str:
    v = [x for x in values if x is not None]
    return f"{np.median(v):.1f} (n {len(v)})" if v else "—"


def scene_features(rows: list[dict], arm: str, human: HumanBaseline) -> dict:
    """Median entry gaps and speed differences (exiD-drawn, sim/scene.py), at fault or not."""
    groups = {True: [], False: []}
    for r in rows:
        if r["arm"] == arm:
            groups[bool(causes(r, human))].append(r["scene"]["entry"])
    return {fault: {k: _median([e.get(k) for e in entries])
                    for k in ("lead_gap", "lead_dv", "rear_gap", "rear_dv")}
            for fault, entries in groups.items()}


# --------------------------------------------------------------------------- #
def _replay_one(job: tuple) -> dict:
    """Run one episode again exactly as the batch runner does, keep its log,
    and measure the lane change (the frame rss.assess reads it at)."""
    seed, arm, mode, eps, latency, noise = job
    captured = {}
    real_run = batch.run

    def keep(*a, **k):
        captured["log"] = log = real_run(*a, **k)
        return log

    batch.run = keep
    try:
        row = batch.run_episode(batch.Episode(seed=seed, arm=arm, mode=mode, epsilon=eps,
                                              latency=latency, noise=noise))
    finally:
        batch.run = real_run
    log, road = captured["log"], MergeRoad()
    lengths = {c.id: c.length for c in generate(seed, road).cars}
    fr, tr = log.frames, log.traffic
    lane0 = road.through[0]
    crossed = np.nonzero(np.asarray(fr["d"]) >= lane0.d_center - 0.5 * lane0.width)[0]
    out = {"seed": seed, "mode": mode, "row": row, "crossed": bool(crossed.size)}
    if not crossed.size or tr is None:
        return out
    k = int(crossed[0])
    fore, aft, _ = body_extents(P)
    s_e, v_e = float(fr["s"][k]), float(np.hypot(fr["vx"][k], fr["vy"][k]))
    S, V = np.asarray(tr["s"], float)[k], np.asarray(tr["v"], float)[k]
    lanes, ids = np.asarray(tr["lane"]), list(tr["ids"])
    prm = RSSParams.from_config()
    rel = np.where(lanes == 0, S - s_e, np.nan)
    out.update(t=float(fr["t"][k]), s=s_e, v=v_e)
    if np.any(rel > 0):
        j = int(np.nanargmin(np.where(rel > 0, rel, np.nan)))
        gap = (S[j] - 0.5 * lengths[ids[j]]) - (s_e + fore)
        out["leader"] = dict(gap=gap, v=float(V[j]),
                             need=float(safe_distance(v_e, V[j], prm.rho_ego, prm)))
    if np.any(rel < 0):
        j = int(np.nanargmax(np.where(rel < 0, rel, np.nan)))
        gap = (s_e - aft) - (S[j] + 0.5 * lengths[ids[j]])
        out["follower"] = dict(gap=gap, v=float(V[j]),
                               need=float(safe_distance(V[j], v_e, prm.rho_other, prm)))
    return out


def _git(*args: str) -> str:
    return subprocess.run(["git", *args], cwd=REPO, capture_output=True, text=True).stdout.strip()


def report(args, rows: list[dict], run: dict, human: HumanBaseline, replays: list[dict]) -> str:
    L = [f"# Fault diagnosis: `{args.run}`, arm {args.arm} against {args.against}", "",
         f"- commit: `{_git('rev-parse', 'HEAD')}`{' (uncommitted changes)' if _git('status', '--porcelain', '--untracked-files=no') else ''}",
         f"- command: `python tools/fault_diagnosis.py {shlex.join(args.argv)}`",
         f"- run file: `results/runs/{args.run}/` at commit `{run['commit'][:7]}`; seeds "
         f"{run['seeds']['first']}-{run['seeds']['last']} ({run['seeds']['split']}); eps {run['epsilon']}, "
         f"latency {run['latency']}, noise {run['noise']}",
         f"- human thresholds (config/exid_scenes.yaml, training p95): leader {human.cut_in_leader}, "
         f"follower {human.cut_in_follower}, following {human.following}",
         "", "Exploratory diagnostics (DESIGN.md section 9.6), not a result.", "",
         "## What put the ego at fault", "",
         "An episode can have more than one cause.", "",
         "| arm | mode | n | at fault | " + " | ".join(CAUSES) + " |",
         "|---|---|---|---|" + "---|" * len(CAUSES)]
    for (arm, mode), k in sorted(breakdown(rows, human).items()):
        L.append(f"| {arm} | {mode} | {k['n']} | {k['at_fault']} | "
                 + " | ".join(str(k[c]) for c in CAUSES) + " |")
    pairs = paired(rows, args.arm, args.against, human)
    L += ["", f"## {args.arm}'s at-fault episodes, and {args.against} on the same seed and mode", "",
          f"| seed | mode | {args.arm}: causes | u_lead | u_rear | {args.against}: outcome | "
          f"{args.against}: at fault | {args.against}: u_lead |", "|---|---|---|---|---|---|---|---|"]
    for r, o in pairs:
        c = r["rss"]["calibrated"]
        oc = o["rss"]["calibrated"] if o else {}
        L.append(f"| {r['seed']} | {r['mode']} | {', '.join(causes(r, human))} | {c.get('u_lead')} | "
                 f"{c.get('u_rear')} | {o['outcome'] if o else '—'} | "
                 f"{', '.join(causes(o, human)) or 'no' if o else '—'} | {oc.get('u_lead')} |")
    tally = Counter((o["outcome"], bool(causes(o, human))) for _, o in pairs if o)
    L += ["", f"{args.against} on those episodes: " + ", ".join(
        f"{n} {out}{' at fault' if f else ''}" for (out, f), n in sorted(tally.items()))]
    feats = scene_features(rows, args.arm, human)
    L += ["", f"## Entry scenes of {args.arm} (exiD-drawn, medians)", "",
          "| | lead_gap [m] | lead_dv [m/s] | rear_gap [m] | rear_dv [m/s] |", "|---|---|---|---|---|"]
    for fault in (True, False):
        f = feats[fault]
        L.append(f"| {'at fault' if fault else 'not at fault'} | {f['lead_gap']} | {f['lead_dv']} | "
                 f"{f['rear_gap']} | {f['rear_dv']} |")
    taus = np.array([0.5, 1.0, 2.0])
    L += ["", "Longitudinal margins at look-ahead 0.5 / 1 / 2 s: " + "; ".join(
        f"{a} {' / '.join(f'{x:.2f}' for x in margin(a, run['epsilon']).at(taus)[0])} m"
        for a in sorted({args.arm, args.against}) if a != "A")]
    if replays:
        L += ["", "## The lane change in metres (replayed)", "",
              "At the frame the ego's CoG crosses into lane 0 (where rss.assess and exiD read it). "
              "`need` is the RSS safe distance; `need/gap` is u.", "",
              "| seed | mode | t [s] | ego v | leader gap | leader v | need | need/gap | follower gap | "
              "follower v | need | need/gap | replay = run file |",
              "|---|---|---|---|---|---|---|---|---|---|---|---|---|"]
        for x in replays:
            lead, fol = x.get("leader"), x.get("follower")

            def cells(c):
                return (f"{c['gap']:.1f} | {c['v']:.1f} | {c['need']:.1f} | "
                        f"{c['need'] / c['gap'] if c['gap'] > 0 else float('inf'):.1f}") if c else "— | — | — | —"
            file_row = next(r for r in rows if (r["seed"], r["mode"], r["arm"]) == (x["seed"], x["mode"], args.arm))
            same = (x["row"]["outcome"] == file_row["outcome"]
                    and x["row"]["rss"]["calibrated"] == file_row["rss"]["calibrated"])
            L.append(f"| {x['seed']} | {x['mode']} | {x.get('t', float('nan')):.2f} | {x.get('v', float('nan')):.1f} | "
                     f"{cells(lead)} | {cells(fol)} | {'yes' if same else '**NO**'} |")
    return "\n".join(L) + "\n"


def main(argv: list[str] | None = None) -> int:
    argv = sys.argv[1:] if argv is None else argv
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--run", required=True, help="a folder under results/runs/")
    ap.add_argument("--arm", default="C")
    ap.add_argument("--against", default="B")
    ap.add_argument("--replay", action="store_true", help="run the at-fault episodes again (design seeds)")
    ap.add_argument("--jobs", type=int, default=max(1, (os.cpu_count() or 2) - 2))
    ap.add_argument("--out", default=None, help="write the report here (default: print)")
    args = ap.parse_args(argv)
    args.argv = argv
    folder = REPO / "results" / "runs" / args.run
    rows = [json.loads(line) for line in (folder / "episodes.jsonl").read_text().splitlines()]
    run = json.loads((folder / "run.json").read_text())
    human = HumanBaseline.from_config()
    replays = []
    if args.replay:
        if run["seeds"]["split"] != "design":
            print("--replay runs design seeds only", file=sys.stderr)
            return 2
        jobs = [(r["seed"], r["arm"], r["mode"], run["epsilon"], run["latency"], run["noise"])
                for r, _ in paired(rows, args.arm, args.against, human)]
        with Pool(args.jobs) as pool:
            replays = pool.map(_replay_one, jobs)
    text = report(args, rows, run, human, replays)
    if args.out:
        Path(args.out).write_text(text)
        print(f"wrote {args.out}")
    else:
        print(text)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
