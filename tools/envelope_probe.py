"""Which constraint actually does the rejecting, and where on the road.

Design doc v5.0 Section 3.2b. The envelope has six checks; the docstring in
src/planner/envelope.py predicts that the lateral-acceleration bound will do
almost all the work and the friction circle almost none. This tool measures
that instead of asserting it, and prints enough detail to argue with.

It also exists to answer a question the unit tests cannot: is the SCENARIO
solvable? A state where every candidate is rejected is not a planner bug -- it
is a road and a speed that were never compatible. Those states have to be found
now, not at week 12 when the fallback rate fails its pass criterion.

Run:  make probe
  or  python tools/envelope_probe.py
      python tools/envelope_probe.py --drop 330     # move the drop downstream
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from src.model.params import REFERENCE_CAR as P  # noqa: E402
from src.planner.candidates import CandidateGrid, generate  # noqa: E402
from src.planner.envelope import CONSTRAINTS, Envelope, rejection_histogram  # noqa: E402
from src.road import MergeRoad, Segment  # noqa: E402

BAR = "=" * 78


def road_map(road: MergeRoad, width: int = 62) -> str:
    """An ASCII elevation of the road: where the bends are and where the lane ends."""
    total = road.curve.length
    marks = [" "] * width
    labels: list[tuple[int, str]] = []

    s = 0.0
    for seg in road.curve.segments:
        col = int(width * s / total)
        kind = "straight" if seg.radius is None else f"arc R={abs(seg.radius):.0f}"
        labels.append((col, kind))
        for c in range(col, min(width, int(width * (s + seg.length) / total))):
            marks[c] = "-" if seg.radius is None else "~"
        s += seg.length

    drop_col = min(width - 1, int(width * road.drop_at / total))
    marks[drop_col] = "X"

    line = "".join(marks)
    ruler = [" "] * width
    for col, _ in labels + [(drop_col, "")]:
        for i, ch in enumerate(f"{col / width * total:.0f}"):
            if col + i < width:
                ruler[col + i] = ch

    legend = "   ".join(f"{k}" for _, k in labels)
    return (
        f"  {line}\n"
        f"  {''.join(ruler)}   [m]\n"
        f"  '-' straight   '~' curve   'X' dropping lane ends (s = {road.drop_at:.0f} m)\n"
        f"  segments: {legend}"
    )


def probe(road: MergeRoad, env: Envelope, grid: CandidateGrid,
          label: str, s0: float, d0: float, v0: float) -> dict:
    cands = generate(road, s0=s0, d0=d0, v0=v0, acc0=0.0, v_ref=v0, grid=grid)
    sampled = [c.sample(road, dt=0.02) for c in cands]
    survivors, verdicts = env.filter(sampled)

    hist = rejection_histogram(verdicts)
    # Tightest margin seen per constraint across all candidates -- says how close
    # the whole candidate set came to each wall, not just which one it hit.
    tightest = {
        name: min((v.margins[name] for v in verdicts), default=float("nan"))
        for name in CONSTRAINTS
    }

    where = "curve" if abs(float(road.driven_curvature(s0, d0))) > 1e-6 else "straight"
    to_drop = float(road.distance_to_drop(s0))

    print(f"\n{label}")
    print(f"  s = {s0:.0f} m ({where}), lane d = {d0:+.1f} m, "
          f"v = {v0:.0f} m/s, {to_drop:+.0f} m to the drop")
    print(f"  survivors: {len(survivors):3d} / {len(cands):3d}"
          + ("   <-- FALLBACK WOULD FIRE" if not survivors else ""))

    if any(hist.values()):
        killed = "  ".join(f"{k}={n}" for k, n in hist.items() if n)
        print(f"  rejected by: {killed}")
    print("  tightest margin per check (negative = violated by some candidate):")
    for name in CONSTRAINTS:
        m = tightest[name]
        flag = "  VIOLATED" if m < 0 else ""
        print(f"      {name:<15s} {m:+7.3f}{flag}")

    return {"label": label, "n": len(cands), "survivors": len(survivors), "hist": hist}


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--drop", type=float, default=None,
                    help="move the lane drop to this arc length [m]")
    ap.add_argument("--straight", action="store_true",
                    help="use a fully straight road instead of the default bend")
    args = ap.parse_args()

    segments = [Segment(400.0)] if args.straight else None
    road = MergeRoad(drop_at=args.drop if args.drop else 260.0, segments=segments)
    env = Envelope(P, road)
    grid = CandidateGrid()

    print(BAR)
    print("ENVELOPE PROBE -- which check rejects, and is the scenario solvable?")
    print(BAR)
    print(f"\nroad: {road!r}\n")
    print(road_map(road))

    print(f"\nlanes: dropping d={road.dropping.d_center:+.1f} (ends at s="
          f"{road.drop_at:.0f}), through "
          + ", ".join(f"d={l.d_center:+.1f}" for l in road.through))
    print(f"limits: |kappa| <= {P.kappa_max:.3f} 1/m   |a_lat| <= {P.a_lat_max:.2f} m/s^2   "
          f"|a| <= {P.mu * P.g:.2f} m/s^2   |dkappa/dt| <= {P.kappa_rate_max:.3f} 1/m/s")
    print(f"candidate grid: L in {grid.transition_lengths} m, "
          f"dv in {grid.speed_offsets} m/s, T = {grid.horizon} s"
          f"{', + stop' if grid.include_stop else ''}")

    print(f"\n{BAR}")
    print("PROBE STATES -- ego starts in the dropping lane and must get out")
    print(BAR)

    d_drop = road.dropping.d_center
    rows = [
        probe(road, env, grid, "1. early, straight section, cruising", 60.0, d_drop, 18.0),
        probe(road, env, grid, "2. early, straight section, slow", 60.0, d_drop, 9.0),
        probe(road, env, grid, "3. mid curve, fast", 190.0, d_drop, 22.0),
        probe(road, env, grid, "4. close to the drop", road.drop_at - 45.0, d_drop, 20.0),
    ]

    print(f"\n{BAR}")
    print("SUMMARY")
    print(BAR)
    total_hist = {name: 0 for name in CONSTRAINTS}
    for r in rows:
        for k, n in r["hist"].items():
            total_hist[k] += n
        status = "ok" if r["survivors"] else "NO FEASIBLE CANDIDATE"
        print(f"  {r['label']:<42s} {r['survivors']:3d}/{r['n']:3d}   {status}")

    total_rejected = sum(total_hist.values())
    print(f"\n  rejections by constraint, all states ({total_rejected} total):")
    for name, n in sorted(total_hist.items(), key=lambda kv: -kv[1]):
        share = 100.0 * n / total_rejected if total_rejected else 0.0
        print(f"      {name:<15s} {n:4d}  {share:5.1f}%")

    dead = [r for r in rows if not r["survivors"]]
    if dead:
        print(f"\n  {len(dead)} state(s) with no feasible candidate. That is a SCENARIO")
        print("  problem, not a planner problem: entry speed, remaining distance and")
        print("  road curvature were sampled independently and are not compatible.")
        print("  Try:  python tools/envelope_probe.py --drop 330")
        print("        python tools/envelope_probe.py --straight")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
