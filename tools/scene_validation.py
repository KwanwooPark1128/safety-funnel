"""Do the drawn scenes look like the exiD recordings they were NOT drawn from?

The scene generator (src/sim/scene.py) reads exiD's TRAINING recordings; this
compares what it draws on the design seeds with the HELD-OUT recordings
(config/exid_scenes.yaml, held_out), quantile by quantile:

  what a merging car meets   entry speed; whether a target-lane car is ahead and
                             behind; their gaps and speed differences
  lanes                      density, and the speed difference between consecutive
                             cars the generator placed (lane 0 and the others)
  bookkeeping                redraws by reason; speeds held inside their range

It also states the one limit the window leaves: how far a car closing at the
largest speed difference drawn (p99) travels in t_max, against the half-window.

    python tools/scene_validation.py [--seeds 0-249]   -> results/scene_validation.md
"""
from __future__ import annotations

import argparse
import hashlib
import subprocess
import sys
from collections import Counter
from pathlib import Path

import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from src.road import MergeRoad  # noqa: E402
from src.sim.loop import LoopConfig  # noqa: E402
from src.sim.scene import generate  # noqa: E402

REPO = Path(__file__).resolve().parents[1]
P = ("p1", "p5", "p25", "p50", "p75", "p95", "p99")


def git(*args: str) -> str:
    return subprocess.run(["git", *args], cwd=REPO, capture_output=True, text=True).stdout.strip()


def row(name: str, sim, exid: dict, digits: int = 1) -> str:
    sim = np.asarray([x for x in sim if x is not None], dtype=float)
    s = " / ".join(f"{np.percentile(sim, int(k[1:])):.{digits}f}" for k in P) if sim.size else "-"
    e = " / ".join(f"{exid[k]:.{digits}f}" for k in P)
    return f"| {name} | {s} | {e} | {sim.size} | {exid['n']} |"


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--seeds", default="0-249")
    a = ap.parse_args()
    lo, hi = (int(x) for x in a.seeds.split("-"))
    road, cfg = MergeRoad(), LoopConfig()
    held = yaml.safe_load((REPO / "config" / "exid_scenes.yaml").read_text())["held_out"]
    train = yaml.safe_load((REPO / "config" / "exid_scenes.yaml").read_text())["training"]
    he, hf = held["entry"], held["following"]

    scenes = [generate(s, road) for s in range(lo, hi + 1)]
    span = road.curve.length
    dens0, dens_o, dv0, dv_o = [], [], [], []
    for sc in scenes:
        for i in range(len(road.through)):
            cars = sorted((c for c in sc.cars if c.lane == i), key=lambda c: -c.s)
            # Density on the 0.4 km centred on the ego, where every lane has cars.
            inside = [c for c in cars if abs(c.s - sc.start.s0) <= 0.5 * span]
            (dens0 if i == 0 else dens_o).append(len(inside) / (span / 1000.0))
            for leader, follower in zip(cars, cars[1:]):
                if i == 0 and leader.s > sc.start.s0 > follower.s:
                    continue                       # the ego is between them
                (dv0 if i == 0 else dv_o).append(follower.v - leader.v)
    redraws = Counter()
    for sc in scenes:
        redraws.update(sc.redraws)
    n_cars = sum(len(sc.cars) for sc in scenes)
    clipped = sum(sc.clipped_speeds for sc in scenes)
    reach = float(train["entry"]["rear_dv_mps"]["p99"]) * cfg.t_max

    config = ("config/exid_scenes.yaml", "config/exid_merge.yaml", "config/idm_params.yaml")
    lines = [
        "# Scene validation: drawn scenes against held-out exiD", "",
        f"- commit: `{git('rev-parse', 'HEAD')}`"
        + ("" if not git("status", "--porcelain", "--untracked-files=no")
           else " (uncommitted changes: NOT REPORTABLE)"),
        f"- command: `python tools/scene_validation.py --seeds {a.seeds}`",
        f"- seeds: {lo}-{hi} ({len(scenes)}, design split)",
        "- config: " + ", ".join(f"`{f}` {hashlib.sha256((REPO / f).read_bytes()).hexdigest()[:12]}"
                                 for f in config), "",
        "The generator reads the TRAINING recordings; the right-hand column is the "
        f"{held['entry']['n']} merges and following samples of the held-out recordings it "
        "never saw. Columns are p1 / p5 / p25 / p50 / p75 / p95 / p99. Traffic values are "
        "drawn within the training recordings' p1-p99, so their own p1 and p99 sit inside "
        "those; the tails are where a too-narrow draw shows.", "",
        "| quantity | drawn scenes | held-out exiD | n drawn | n exiD |",
        "|---|---|---|---|---|",
        row("entry speed [m/s]", [sc.start.v0 for sc in scenes], he["v_entry_mps"], 2),
        row("gap to the target-lane car ahead [m]", [sc.entry["lead_gap"] for sc in scenes],
            he["lead_gap_m"]),
        row("its speed - ego's [m/s]", [sc.entry["lead_dv"] for sc in scenes], he["lead_dv_mps"], 2),
        row("gap to the target-lane car behind [m]", [sc.entry["rear_gap"] for sc in scenes],
            he["rear_gap_m"]),
        row("its speed - ego's [m/s]", [sc.entry["rear_dv"] for sc in scenes], he["rear_dv_mps"], 2),
        row("lane 0 density [veh/km]", dens0, hf["target_lane"]["density_veh_per_km_per_lane"]),
        row("other lanes' density [veh/km]", dens_o,
            hf["other_lanes"]["density_veh_per_km_per_lane"]),
        row("lane 0, follower - leader speed [m/s]", dv0, hf["target_lane"]["dv_mps"], 2),
        row("other lanes, follower - leader speed [m/s]", dv_o, hf["other_lanes"]["dv_mps"], 2),
        "",
        "| presence | drawn scenes | held-out exiD |", "|---|---|---|",
        f"| a target-lane car ahead | {np.mean([sc.entry['lead_gap'] is not None for sc in scenes]):.3f} "
        f"| {he['lead_present']:.3f} |",
        f"| a target-lane car behind | {np.mean([sc.entry['rear_gap'] is not None for sc in scenes]):.3f} "
        f"| {he['rear_present']:.3f} |", "",
        f"Redraws before acceptance over {len(scenes)} scenes: "
        + ", ".join(f"{k} {v}" for k, v in sorted(redraws.items()))
        + f". Speeds held inside their lane's p1-p99: {clipped} of {n_cars} cars "
        f"({100.0 * clipped / max(n_cars, 1):.1f}%).", "",
        f"Density is counted on the 0.4 km stretch, so it moves in steps of "
        f"{1000.0 / span:.1f} veh/km.", "",
        f"**The window.** No car enters during a run, so lane 0 reaches back as far as a "
        f"car closing at the largest speed difference drawn behind a merging car (p99, "
        f"{train['entry']['rear_dv_mps']['p99']:.1f} m/s) comes from in t_max = "
        f"{cfg.t_max:g} s: {reach:.0f} m. The other lanes keep {0.5 * span:.0f} m each way; "
        "a fast arrival from farther back in them is missing, which matters only once the "
        "ego is in lane 1 (DESIGN.md section 12).",
    ]
    out = REPO / "results" / "scene_validation.md"
    out.write_text("\n".join(lines) + "\n")
    print("\n".join(lines))
    print(f"\nwrote {out.relative_to(REPO)}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
