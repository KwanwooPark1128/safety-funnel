"""One command for the report's tables and GIFs: `make reproduce`.

Full (the default). About 7 hours with 30 parallel jobs, 200 core-hours, most
of it arm D without delay:
  1. the 14 held-out batches exactly as they were run once after the freeze
     (docs/tasks/2026-12-02-held-out-batches.md), into results/runs/reproduce-*;
     the archived results/runs/heldout-* are never touched, and a finished
     batch is skipped, so an interrupted run resumes;
  2. every terminal outcome compared with the archived batch, keyed by
     (seed, arm, traffic mode) -- the comparison S7 uses;
  3. the S1-S8 report and conclusion tables (tools/pass_criteria.py) and the
     fault diagnoses (tools/fault_diagnosis.py) from the reproduced runs;
  4. the closed-loop GIFs (tools/render_gif.py --cases; design seeds).

`--quick` skips 1-2 and computes 3 from the archived held-out runs (minutes).

Each regenerated report is compared, below its provenance header, with the
file the report cites. Everything lands in results/reproduce/, with check.md
listing each step and whether it matched; the exit status is 0 only if all
did. S5's recording-level check needs the licensed exiD data and runs only
when EXID_ROOT names it (tools/margin_exceedance.py).

    python tools/reproduce.py [--quick] [--jobs N]
"""
from __future__ import annotations

import argparse
import json
import os
import shlex
import subprocess
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
OUT = REPO / "results" / "reproduce"
SEEDS = "1000-1299"

# (suffix, run_batch arguments): the held-out list of docs/tasks/2026-12-02-held-out-batches.md.
BATCHES = (
    ("abc-eps0.05", ["--epsilon", "0.05"]),
    ("d-eps0.05", ["--arms", "D", "--epsilon", "0.05"]),
    ("abc-eps0.20", ["--epsilon", "0.2"]),
    ("abc-eps0.10", ["--epsilon", "0.1"]),
    ("abc-eps0.01", ["--epsilon", "0.01"]),
    ("d-eps0.20", ["--arms", "D", "--epsilon", "0.2"]),
    ("d-eps0.10", ["--arms", "D", "--epsilon", "0.1"]),
    ("d-eps0.01", ["--arms", "D", "--epsilon", "0.01"]),
    ("abc-eps0.05-noise-none", ["--noise", "none"]),
    ("abc-eps0.05-noise-small", ["--noise", "small"]),
    ("d-eps0.05-noise-none", ["--arms", "D", "--noise", "none"]),
    ("d-eps0.05-noise-small", ["--arms", "D", "--noise", "small"]),
    ("abc-eps0.05-latency-zero", ["--latency", "zero"]),
    ("d-eps0.05-latency-zero", ["--arms", "D", "--latency", "zero"]),
)

# (output name, the archived file the report cites, tool arguments with {p} = run prefix)
REPORTS = (
    ("pass-criteria.md", "results/2026-12-03-pass-criteria.md",
     ["tools/pass_criteria.py", "--prefix", "{p}"]),
    ("c-fault-diagnosis.md", "results/2026-12-03-c-fault-diagnosis-heldout.md",
     ["tools/fault_diagnosis.py", "--run", "{p}-abc-eps0.05", "--arm", "C", "--against", "B"]),
    ("d-fault-diagnosis.md", "results/2026-12-03-d-fault-diagnosis-heldout.md",
     ["tools/fault_diagnosis.py", "--run", "{p}-d-eps0.05", "--arm", "D", "--against", "D"]),
    ("d-fault-diagnosis-latency-zero.md",
     "results/2026-12-03-d-fault-diagnosis-heldout-latency-zero.md",
     ["tools/fault_diagnosis.py", "--run", "{p}-d-eps0.05-latency-zero", "--arm", "D",
      "--against", "D"]),
)


def batch_commands(jobs: int) -> list[list[str]]:
    return [[sys.executable, "tools/run_batch.py", "--name", f"reproduce-{suffix}",
             "--seeds", SEEDS, *args, "--jobs", str(jobs)] for suffix, args in BATCHES]


def report_commands(prefix: str) -> list[tuple[str, str, list[str]]]:
    return [(name, cited, [sys.executable, *[a.format(p=prefix) for a in args],
                           "--out", str(OUT / name)])
            for name, cited, args in REPORTS]


def body(text: str, prefix: str) -> list[str]:
    """The lines below the provenance header, with run names made comparable."""
    lines = text.replace(f"{prefix}-", "heldout-").splitlines()
    first = next((i for i, ln in enumerate(lines) if ln.startswith("## ")), len(lines))
    return lines[first:]


def outcomes(folder: Path) -> dict[tuple, str]:
    with open(folder / "episodes.jsonl") as fh:
        return {(r["seed"], r["arm"], r["mode"]): r["outcome"] for r in map(json.loads, fh)}


def run(cmd: list[str], log: list[str]) -> bool:
    shown = " ".join(shlex.quote(c) for c in [Path(cmd[0]).name, *cmd[1:]])
    print(f"$ {shown}", flush=True)
    ok = subprocess.run(cmd, cwd=REPO).returncode == 0
    log.append(f"- `{shown}`: {'ok' if ok else 'FAILED'}")
    return ok


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--quick", action="store_true",
                    help="tables from the archived held-out runs and the GIFs; no new batches")
    ap.add_argument("--jobs", type=int, default=max(1, (os.cpu_count() or 2) - 2))
    a = ap.parse_args(argv)
    OUT.mkdir(parents=True, exist_ok=True)
    commit = subprocess.run(["git", "rev-parse", "HEAD"], cwd=REPO, capture_output=True,
                            text=True).stdout.strip() or "unknown"
    log = [f"# Reproduction check ({'quick' if a.quick else 'full'})", "",
           f"- commit: `{commit}`",
           f"- command: `python tools/reproduce.py{' --quick' if a.quick else ''}`",
           f"- held-out seeds {SEEDS}; configuration as frozen in config/frozen_v1.yaml", "",
           "## Steps", ""]
    ok = True
    prefix = "heldout"
    if not a.quick:
        prefix = "reproduce"
        for (suffix, _), cmd in zip(BATCHES, batch_commands(a.jobs)):
            if (REPO / "results" / "runs" / f"reproduce-{suffix}" / "summary.md").exists():
                log.append(f"- reproduce-{suffix}: finished earlier, kept")
                continue
            ok &= run(cmd, log)
        log += ["", "## Terminal outcomes against the archived batches", ""]
        for suffix, _ in BATCHES:
            mine = outcomes(REPO / "results" / "runs" / f"reproduce-{suffix}")
            ref = outcomes(REPO / "results" / "runs" / f"heldout-{suffix}")
            same = sum(mine.get(k) == v for k, v in ref.items())
            ok &= same == len(ref) == len(mine)
            log.append(f"- heldout-{suffix}: {same} / {len(ref)} match")
        log += ["", "## Reports", ""]
    for name, cited, cmd in report_commands(prefix):
        if not run(cmd, log):
            ok = False
            continue
        same = (body((OUT / name).read_text(encoding="utf-8"), prefix)
                == body((REPO / cited).read_text(encoding="utf-8"), "heldout"))
        ok &= same
        log.append(f"  - {name} {'matches' if same else 'DIFFERS from'} {cited} "
                   "below its header")
    if os.environ.get("EXID_ROOT"):
        cmd = [sys.executable, "tools/margin_exceedance.py", "--root", os.environ["EXID_ROOT"],
               "--out", str(OUT / "s5-margin-exceedance.md")]
        ok &= run(cmd, log)
    else:
        log.append("- S5 recording check skipped: set EXID_ROOT to the licensed exiD data")
    ok &= run([sys.executable, "tools/render_gif.py", "--cases"], log)
    log += ["", f"**{'All steps matched.' if ok else 'Something differed or failed; see above.'}**"]
    (OUT / "check.md").write_text("\n".join(log) + "\n", encoding="utf-8")
    print("\n".join(log))
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
