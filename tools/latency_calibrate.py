"""Measure the legacy no-traffic affine planner delay on an idle machine.

src/sim/latency.py applies delay = SECONDS_FIXED + work_units *
SECONDS_PER_WORK_UNIT so that a run reproduces on any machine. This script
does not exercise traffic actors or interval-gap checking and cannot calibrate
their new work components. Do not use its fit for a traffic real-time claim.

Probe states span the dropping lane and exiD's entry speeds. Each state is
planned once to warm up and then timed `--repeats` times; the per-state median
wall time is divided by the state's work units.

    python tools/latency_calibrate.py [--repeats 7]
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
from src.planner.search import plan  # noqa: E402
from src.road import MergeRoad  # noqa: E402
from src.model.params import REFERENCE_CAR as P  # noqa: E402


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--repeats", type=int, default=7)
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
                    rows.append((p.diagnostics.work_units, float(np.median(times)), max(times)))

    r = np.array(rows)
    A = np.c_[np.ones(len(r)), r[:, 0]]
    (fixed, per_unit), *_ = np.linalg.lstsq(A, r[:, 1], rcond=None)
    resid = r[:, 1] - A @ np.array([fixed, per_unit])
    print(f"affine    {fixed * 1e3:.3f} ms + {per_unit:.3e} s/unit   "
          f"residual p95 {1e3 * np.percentile(np.abs(resid), 95):.2f} ms")
    spu = r[:, 1] / r[:, 0]
    print(f"machine   {platform.processor() or platform.machine()} | {platform.platform()}")
    print(f"python    {platform.python_version()}")
    print(f"states    {len(r)}, work units {int(r[:, 0].min())}-{int(r[:, 0].max())}")
    print(f"s / unit  median {np.median(spu):.3e}   p90 {np.percentile(spu, 90):.3e}"
          f"   max {spu.max():.3e}")
    print(f"wall      median {1e3 * np.median(r[:, 1]):.1f} ms   "
          f"p99 {1e3 * np.percentile(r[:, 2], 99):.1f} ms   max {1e3 * r[:, 2].max():.1f} ms")
    print("\nFreeze the affine fit into src/sim/latency.py (SECONDS_FIXED, SECONDS_PER_WORK_UNIT).")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
