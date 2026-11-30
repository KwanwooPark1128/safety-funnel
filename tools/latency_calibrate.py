"""Measure seconds per planner work unit -- the one number that turns work into delay.

src/sim/latency.py applies delay = work_units * SECONDS_PER_WORK_UNIT so that a
run reproduces on any machine. That constant is measured here, on the
reference machine, with nothing else running, and then frozen by hand into
latency.py and config/constants.md.

Probe states span the dropping lane and exiD's entry speeds. Each state is
planned once to warm up and then timed `--repeats` times; the per-state median
wall time is divided by the state's work units.

    python tools/latency_calibrate.py [--repeats 7] [--scenes 40]
"""
from __future__ import annotations

import argparse
import platform
import sys
import time
from dataclasses import replace
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from src.planner.candidates import CandidateGrid  # noqa: E402
from src.planner.envelope import Envelope  # noqa: E402
from src.funnel.margins import margin  # noqa: E402
from src.planner.search import plan  # noqa: E402
from src.road import MergeRoad  # noqa: E402
from src.sim.scene import generate  # noqa: E402
from src.model.params import REFERENCE_CAR as P  # noqa: E402


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--repeats", type=int, default=7)
    ap.add_argument("--scenes", type=int, default=40, help="design seeds whose starts are timed")
    a = ap.parse_args()

    road = MergeRoad()
    env = Envelope(P, road)
    rows = []
    # Two horizons, so work varies at fixed candidate count and the fixed cost
    # separates from the per-unit one.
    for horizon in (4.0, 7.0):
        grid = replace(CandidateGrid(), horizon=horizon)
        for s0 in (20.0, 80.0, 140.0, 200.0, 240.0):
            for v in (14.0, 18.0, 22.0, 26.0):
                for d0 in (road.dropping.d_center, -1.75, 0.0):
                    kw = dict(s0=s0, d0=d0, v0=v, acc0=0.0, v_ref=v, envelope=env, grid=grid)
                    plan(road, **kw)
                    times = []
                    for _ in range(a.repeats):
                        t0 = time.perf_counter()
                        p = plan(road, **kw)
                        times.append(time.perf_counter() - t0)
                    rows.append((p.diagnostics.work_units, p.diagnostics.traffic_work,
                                 float(np.median(times)), max(times)))

    # States with traffic: the starts of design-split scenes (sim/scene.py),
    # so the traffic check's work spans the cars the comparison actually meets.
    # Arm C's margin; the check's cost does not depend on the margin's size.
    for horizon in (4.0, 7.0):
        grid = replace(CandidateGrid(), horizon=horizon)
        for seed in range(a.scenes):
            sc = generate(seed, road)
            kw = dict(s0=sc.start.s0, d0=sc.start.d0, v0=sc.start.v0, acc0=0.0,
                      v_ref=sc.start.v_ref, envelope=env, grid=grid,
                      actors=sc.fleet(road, "reactive").observe(), margin=margin("C"))
            plan(road, **kw)
            times = []
            for _ in range(a.repeats):
                t0 = time.perf_counter()
                p = plan(road, **kw)
                times.append(time.perf_counter() - t0)
            rows.append((p.diagnostics.work_units, p.diagnostics.traffic_work,
                         float(np.median(times)), max(times)))

    r = np.array(rows, dtype=float)
    A = np.c_[np.ones(len(r)), r[:, 0], r[:, 1]]
    (fixed, per_unit, per_traffic), *_ = np.linalg.lstsq(A, r[:, 2], rcond=None)
    resid = r[:, 2] - A @ np.array([fixed, per_unit, per_traffic])
    alone, with_cars = r[:, 1] == 0, r[:, 1] > 0
    print(f"fit       {fixed * 1e3:.3f} ms + {per_unit:.3e} s/unit + {per_traffic:.3e} s/traffic unit")
    for name, sel in (("no traffic", alone), ("traffic", with_cars)):
        print(f"residual  {name:10s} p95 {1e3 * np.percentile(np.abs(resid[sel]), 95):.2f} ms"
              f"   wall median {1e3 * np.median(r[sel, 2]):.1f} ms, p99 "
              f"{1e3 * np.percentile(r[sel, 3], 99):.1f} ms")
    print(f"machine   {platform.processor() or platform.machine()} | {platform.platform()}")
    print(f"python    {platform.python_version()}")
    print(f"states    {int(alone.sum())} without traffic, {int(with_cars.sum())} with; work units "
          f"{int(r[:, 0].min())}-{int(r[:, 0].max())}, traffic units "
          f"{int(r[with_cars, 1].min())}-{int(r[with_cars, 1].max())}")
    print("\nFreeze the fit into src/sim/latency.py (SECONDS_FIXED, SECONDS_PER_WORK_UNIT, "
          "SECONDS_PER_TRAFFIC_UNIT) and config/constants.md.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
