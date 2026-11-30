"""Run a batch of closed-loop episodes and write it where the analysis reads it.

    python tools/run_batch.py --name design-abc --seeds 0-249
        [--arms A B C | D] [--modes reactive non_reactive] [--epsilon 0.05]
        [--latency work] [--noise none] [--jobs N] [--out DIR] [--force]

writes results/runs/<name>/ (or --out):
    run.json        what produced it: commit, command, seeds, settings, config hashes
    episodes.jsonl  one row per episode (src/sim/batch.py), in (arm, mode, seed) order
    summary.md      outcome counts per arm and mode, under the same provenance

Seeds are checked against scenarios/manifest.yaml (src/sim/batch.py,
check_seeds). A tree with uncommitted changes to tracked files refuses to run:
numbers come only from committed code (AGENTS.md rule 7). --allow-dirty runs
anyway and stamps every file NOT REPORTABLE.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import os
import platform
import shlex
import subprocess
import sys
from collections import Counter
from datetime import datetime, timezone
from multiprocessing import Pool
from pathlib import Path

# One planner, one core, set before NumPy, SciPy or CasADi load OpenBLAS
# (config/constants.md, section 5b): threaded, an arm-D plan ran 3.6x slower
# on 13.5 cores, and its iteration counts -- its delay -- need not repeat.
os.environ["OPENBLAS_NUM_THREADS"] = os.environ["OMP_NUM_THREADS"] = "1"

import casadi  # noqa: E402
import numpy as np  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from src.funnel.margins import ARMS  # noqa: E402
from src.sim.batch import LATENCY_MODES, Episode, check_seeds, run_episode  # noqa: E402
from src.sim.loop import OUTCOMES  # noqa: E402
from src.sim.sensor import NOISE_LEVELS  # noqa: E402
from src.traffic.fleet import MODES  # noqa: E402

REPO = Path(__file__).resolve().parents[1]
CONFIG_FILES = ("config/exid_merge.yaml", "config/idm_params.yaml", "config/margins.yaml",
                "config/prediction_error.yaml", "config/rss.yaml", "config/exid_scenes.yaml",
                "config/frozen_v1.yaml",
                "scenarios/manifest.yaml")


def parse_seeds(text: str) -> list[int]:
    """'0-249', '0-9,20-29' or '3' -> sorted unique seeds."""
    seeds: set[int] = set()
    for part in text.split(","):
        lo, _, hi = part.strip().partition("-")
        seeds.update(range(int(lo), int(hi or lo) + 1))
    return sorted(seeds)


def git(*args: str) -> str:
    return subprocess.run(["git", *args], cwd=REPO, capture_output=True, text=True,
                          check=True).stdout.strip()


def provenance(args: argparse.Namespace, argv: list[str], seeds: list[int], split: str,
               dirty: bool) -> dict:
    return {
        "commit": git("rev-parse", "HEAD"),
        "reportable": not dirty,
        "command": "python tools/run_batch.py " + shlex.join(argv),
        "seeds": {"first": seeds[0], "last": seeds[-1], "n": len(seeds), "split": split},
        "arms": args.arms, "modes": args.modes, "epsilon": args.epsilon,
        "latency": args.latency, "noise": args.noise,
        "config_sha256": {f: hashlib.sha256((REPO / f).read_bytes()).hexdigest()
                          for f in CONFIG_FILES},
        # Arm D's iteration counts, and so its delay, depend on the CasADi / IPOPT build.
        "python": platform.python_version(), "numpy": np.__version__,
        "casadi": casadi.__version__, "blas_threads": os.environ["OPENBLAS_NUM_THREADS"],
        "platform": platform.platform(), "jobs": args.jobs,
        "started": datetime.now(timezone.utc).isoformat(timespec="seconds"),
    }


def summary_md(name: str, prov: dict, rows: list[dict]) -> str:
    seeds = prov["seeds"]
    lines = [f"# Batch `{name}`", ""]
    if not prov["reportable"]:
        lines += ["**NOT REPORTABLE: run with uncommitted changes (`--allow-dirty`).**", ""]
    lines += [f"- commit: `{prov['commit']}`",
              f"- command: `{prov['command']}`",
              f"- seeds: {seeds['first']}-{seeds['last']} ({seeds['n']}, split `{seeds['split']}`)",
              f"- epsilon {prov['epsilon']}, latency `{prov['latency']}`, noise `{prov['noise']}`",
              "- config: " + ", ".join(f"`{f}` {h[:12]}" for f, h in prov["config_sha256"].items()),
              f"- started {prov['started']}, finished {prov['finished']}", "",
              "Outcomes per arm and traffic mode (DESIGN.md section 9.1). `induced`: traffic-"
              "traffic crashes in reactive runs. Fault (eval/rss.py, DESIGN.md section 9.2): "
              "`ego at fault` = runs where the ego was less safe than 95% of exiD's drivers "
              "in the same role (unsafe cut-in, unsafe following, or a collision that is its "
              "fault); `collision, ego at fault` on the same yardstick; `raw RSS` = runs with "
              "any danger the ego made on raw RSS, which flags most human merges too.",
              "",
              "| arm | mode | n | " + " | ".join(OUTCOMES) + " | induced | ego at fault "
              "| collision, ego at fault | raw RSS, runs | void "
              "| planner fallbacks, median | planner wall p99, median [ms] |",
              "|---|---|---|" + "---|" * (len(OUTCOMES) + 7)]
    for arm in prov["arms"]:
        for mode in prov["modes"]:
            sel = [r for r in rows if r["arm"] == arm and r["mode"] == mode]
            n = Counter(r["outcome"] for r in sel)
            induced = sum(bool(r["collision"] and r["collision"]["induced"]) for r in sel)
            at_fault = sum(r["rss"]["calibrated"]["ego_at_fault"] for r in sel)
            hit = sum(r["rss"]["calibrated"]["collision_fault"] == "ego" for r in sel)
            raw = sum(r["rss"]["ego_frames"] > 0 for r in sel)
            fb = np.median([r["planner_fallbacks"] for r in sel])
            p99 = np.median([r["planner"]["wall_ms_p99"] for r in sel])
            lines.append(f"| {arm} | {mode} | {len(sel)} | "
                         + " | ".join(str(n[o]) for o in OUTCOMES)
                         + f" | {induced} | {at_fault} | {hit} | {raw} "
                         f"| {sum(r['void'] for r in sel)} | {fb:.0f} | {p99:.1f} |")
    redraws = Counter()
    for r in rows:
        redraws.update(r["scene"]["redraws"])
    lines += ["", "Scenes redrawn before acceptance, summed over episodes (sim/scene.py): "
              + ", ".join(f"{k} {v}" for k, v in sorted(redraws.items())) + ".",
              "", "Wall times were taken under parallel load and are indicative only; the "
              "loop runs on counted work (src/sim/latency.py)."]
    return "\n".join(lines) + "\n"


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--name", required=True)
    ap.add_argument("--seeds", required=True, help="e.g. 0-249 or 0-9,20-29")
    # A, B and C unless asked: arm D is far slower and runs as its own batch.
    ap.add_argument("--arms", nargs="+", default=["A", "B", "C"], choices=ARMS)
    ap.add_argument("--modes", nargs="+", default=list(MODES), choices=MODES)
    ap.add_argument("--epsilon", type=float, default=0.05)
    ap.add_argument("--latency", default="work", choices=LATENCY_MODES)
    ap.add_argument("--noise", default="large", choices=tuple(NOISE_LEVELS))
    ap.add_argument("--jobs", type=int, default=os.cpu_count() or 1)
    ap.add_argument("--out", type=Path, default=None)
    ap.add_argument("--force", action="store_true", help="overwrite an existing run")
    ap.add_argument("--allow-dirty", action="store_true")
    argv = sys.argv[1:] if argv is None else list(argv)
    args = ap.parse_args(argv)

    seeds = parse_seeds(args.seeds)
    split = check_seeds(seeds)
    episodes = [Episode(seed=s, arm=a, mode=m, epsilon=args.epsilon, latency=args.latency,
                        noise=args.noise)
                for a in args.arms for m in args.modes for s in seeds]
    dirty = bool(git("status", "--porcelain", "--untracked-files=no"))
    if dirty and not args.allow_dirty:
        print("uncommitted changes to tracked files: commit first, or --allow-dirty "
              "for a run that is NOT REPORTABLE", file=sys.stderr)
        return 2

    out = args.out or REPO / "results" / "runs" / args.name
    if out.exists() and any(out.iterdir()) and not args.force:
        print(f"{out} already holds a run; --force to overwrite", file=sys.stderr)
        return 2
    out.mkdir(parents=True, exist_ok=True)
    prov = provenance(args, argv, seeds, split, dirty)

    rows: list[dict] = []
    with open(out / "episodes.jsonl", "w") as fh:
        pool = Pool(args.jobs) if args.jobs > 1 else None
        results = pool.imap(run_episode, episodes) if pool else map(run_episode, episodes)
        for k, row in enumerate(results, 1):
            fh.write(json.dumps(row) + "\n")
            rows.append(row)
            print(f"\r{k}/{len(episodes)}", end="", flush=True)
        if pool:
            pool.close()
            pool.join()
    print()

    prov["finished"] = datetime.now(timezone.utc).isoformat(timespec="seconds")
    (out / "run.json").write_text(json.dumps(prov, indent=2) + "\n")
    (out / "summary.md").write_text(summary_md(args.name, prov, rows))
    print(f"wrote {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
