"""Which constraint actually does the rejecting, and where on the road.

Design doc v6.0 Section 3.2b. The envelope has six checks. This tool measures
which of them actually rejects rather than asserting it, and prints enough
detail to argue with. It has already overturned the prediction that used to
stand in src/planner/envelope.py: the lateral-acceleration bound rejects
nothing at all, and road bounds, friction and the steering rate do the work.

It also exists to answer a question the unit tests cannot: is the SCENARIO
solvable? A state where every candidate is rejected is not a planner bug -- it
is a road and a speed that were never compatible. Those states have to be found
now, not at week 12 when the fallback rate fails its pass criterion.

Run:  make probe
  or  python tools/envelope_probe.py
      python tools/envelope_probe.py --drop 330     # move the lane end downstream
      python tools/envelope_probe.py --bend 450     # opt into a highway-radius bend
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from src.model.params import REFERENCE_CAR as P  # noqa: E402
from src.planner.candidates import CandidateGrid, generate  # noqa: E402
from src.planner.envelope import (  # noqa: E402
    CONSTRAINTS,
    CURVATURE,
    FRICTION,
    LATERAL_ACCEL,
    ROAD_BOUNDS,
    SPEED_RANGE,
    STEER_RATE,
    Envelope,
    rejection_histogram,
)
from src.road import MergeRoad, Segment  # noqa: E402

BAR = "=" * 78

# The six checks in words. The constant names are for code; a reader of the
# report should not have to learn them to know what was rejected and why.
PLAIN = {
    CURVATURE: "turning tighter than the steering allows",
    LATERAL_ACCEL: "cornering harder than the tyres allow",
    FRICTION: "braking hard and steering hard at the same time",
    STEER_RATE: "turning the wheel faster than the rack can move",
    SPEED_RANGE: "reversing, or going faster than we allow",
    ROAD_BOUNDS: "running off the road",
}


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

    where = "in the bend" if abs(float(road.driven_curvature(s0, d0))) > 1e-6 else "on the straight"
    to_drop = float(road.distance_to_drop(s0))

    print(f"\n{label}")
    print(f"   {where.capitalize()}, {to_drop:.0f} m of lane left, doing {v0:.0f} m/s.")

    n_out = len(cands) - len(survivors)
    if survivors:
        print(f"   {len(survivors)} of the {len(cands)} moves it drew are drivable.")
    else:
        print(f"   NONE of the {len(cands)} moves it drew are drivable."
              f"  The car would have to brake and hope.")

    if n_out:
        print(f"\n   {n_out} thrown out:")
        for name in sorted(CONSTRAINTS, key=lambda c: -hist[c]):
            if not hist[name]:
                continue
            # Worst demand among the candidates this check actually killed.
            killed = [v for v in verdicts if not v.feasible and v.binding == name]
            m = min(v.margins[name] for v in killed)
            if name == ROAD_BOUNDS:
                detail = f"worst ends up {-m * road.lane_width:.1f} m off the road"
            else:
                detail = f"worst asks for {1.0 - m:.1f}x what the car has"
            print(f"     {hist[name]:3d}  {PLAIN[name]:<48s} {detail}")

    if survivors:
        keep = [v for v in verdicts if v.feasible]
        tight = min(keep, key=lambda v: v.worst_margin)
        pct = 100.0 * (1.0 - tight.worst_margin)
        print(f"\n   Closest call among the {len(survivors)} that survived:"
              f" {PLAIN[tight.binding]}, at {pct:.0f}% of the limit.")

    return {"label": label, "n": len(cands), "survivors": len(survivors), "hist": hist}


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--drop", type=float, default=None,
                    help="move the lane drop to this arc length [m]")
    ap.add_argument("--bend", type=float, default=None, metavar="R",
                    help="add a bend of this radius [m]; highway geometry wants R >= 400")
    args = ap.parse_args()

    segments = None
    if args.bend:
        segments = [Segment(120.0), Segment(180.0, radius=args.bend), Segment(200.0)]
    road = MergeRoad(drop_at=args.drop if args.drop else 260.0, segments=segments)
    env = Envelope(P, road)
    grid = CandidateGrid()

    arc = next((seg for seg in road.curve.segments if seg.radius is not None), None)

    print(BAR)
    print("THE SITUATION")
    print(BAR)
    shape = (f"It is {road.curve.length:.0f} m long and straight."
             if arc is None else
             f"It is {road.curve.length:.0f} m long and BENDS -- the drawing below is the\n"
             f"road unrolled flat, so the bend shows as '~' rather than as a curve.")
    print(f"""
The car is in a lane that runs out. It has {road.drop_at:.0f} m to get into the lane on
its left. `s` is how far it has driven, measured ALONG the road.

{shape}
""")
    print(road_map(road))
    if arc is not None:
        cost = 20.0 ** 2 / abs(arc.radius)
        print(f"\n  The bend has radius {abs(arc.radius):.0f} m. Cornering there costs"
              f" {cost:.2f} m/s^2 at 20 m/s, which is")
        print(f"  {100.0 * cost / P.a_lat_max:.0f}% of the {P.a_lat_max:.2f} m/s^2 the tyres"
              f" allow -- before any lane change.")
    else:
        print("\n  No bend. Lateral acceleration on this scenario comes from the lane")
        print("  change itself, which is where it comes from on a real lane drop too.")

    print(f"\nEvery 0.1 s the planner draws up to {len(road.lanes)} lanes x "
          f"{len(grid.transition_times)} lane-change durations x "
          f"{len(grid.speed_offsets) + int(grid.include_stop)} speeds of possible moves,")
    print("then throws out the ones the car physically cannot do. Below: how many")
    print("survive, at four moments of the same drive.")

    print(f"\n{BAR}")
    print("FOUR MOMENTS")
    print(BAR)

    d_drop = road.dropping.d_center
    rows = [
        probe(road, env, grid, "1. Early on, cruising", 60.0, d_drop, 18.0),
        probe(road, env, grid, "2. Same spot, but slow", 60.0, d_drop, 9.0),
        probe(road, env, grid, "3. Running out of room", 190.0, d_drop, 22.0),
        probe(road, env, grid, "4. Almost at the end of the lane", road.drop_at - 45.0,
              d_drop, 20.0),
    ]

    print(f"\n{BAR}")
    print("WHAT THE FOUR MOMENTS ADD UP TO")
    print(BAR)
    total_hist = {name: 0 for name in CONSTRAINTS}
    for r in rows:
        for k, n in r["hist"].items():
            total_hist[k] += n
        verdict = "ok" if r["survivors"] else "STUCK -- nothing works"
        print(f"  {r['label']:<38s} {r['survivors']:3d} of {r['n']:3d} drivable   {verdict}")

    total_rejected = sum(total_hist.values())
    print(f"\n  Of the {total_rejected} moves thrown out across all four, the reason was:")
    for name, n in sorted(total_hist.items(), key=lambda kv: -kv[1]):
        if not n:
            continue
        share = 100.0 * n / total_rejected if total_rejected else 0.0
        print(f"    {n:4d}  ({share:4.1f}%)  {PLAIN[name]}")
    unused = [PLAIN[n] for n, c in total_hist.items() if not c]
    if unused:
        print(f"\n  Never the reason: {'; '.join(unused)}.")

    dead = [r for r in rows if not r["survivors"]]
    if dead:
        stuck = ", ".join(r["label"].split(".")[0] for r in dead)
        print(f"\n  Moment {stuck} has no way out, and that is NOT a bug in the planner.")
        print("  It is a road and a speed that never fitted together: the bend already")
        print("  eats most of the cornering budget, and the lane runs out at the exact")
        print("  point the bend ends -- so there is nowhere left to do the lane change.")
        print("\n  See for yourself what fixes it:")
        print('    make probe ARGS="--drop 330"    end the lane after the bend, not at it')
        print('    make probe ARGS=--straight      take the bend out altogether')
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
