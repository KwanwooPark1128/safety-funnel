"""How long a plan takes to arrive -- decided deterministically, applied physically.

Why apply it at all: at 20 m/s a 0.2 s solve means the plan is 4 m stale when
it is issued. A slow planner is not merely slow, it acts on the past, and the
comparison between arms is only fair if that cost is paid in the loop rather
than written in a table (Lecture 2/3 p.6: the eps_lat term).

Why not wall-clock: the same run must give the same result on another machine
(the reproducibility criterion). Measured wall time is different on every
machine and every run, so it cannot decide when a plan arrives. Instead:

    delay = SECONDS_FIXED + work_units * SECONDS_PER_WORK_UNIT, rounded UP to ticks

(affine, not proportional: a plan has a fixed cost -- building the envelope
inputs, sorting, bookkeeping -- that does not grow with the horizon. With the
proportional model a 7 s plan would have been charged 19 ms against a measured
11 ms.)

`work_units` is counted by the planner itself (src/planner/search.py:
candidates evaluated x samples each), identical everywhere. The conversion
factor was measured once on the reference machine below with
tools/latency_calibrate.py and is frozen here; the wall-clock of every call is
still logged, and its p99 is what the report quotes as real-time performance.

Arm D (week 9) counts its work differently (IPOPT iterations); it gets its own
factor, measured the same way.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

# Measured by tools/latency_calibrate.py on the reference machine, idle:
#   AMD Ryzen AI 7 350, WSL2 Ubuntu 24.04, Python 3.12.3, single process.
# Affine least-squares fit over plans at the 4 s and 7 s horizons (so the two
# terms are separable); the tool prints the fit and its residual. A first,
# proportional-only measurement taken while another job loaded the CPU gave
# 2.34e-6 s/unit -- which is why this is measured once, idle, and frozen,
# rather than read off each run.
#   120 states, 3,618-18,954 work units: 2.689 ms + 4.905e-7 s/unit, residual
#   p95 2.86 ms. Planning wall time median 7.4 ms, p99 16.1 ms.
SECONDS_FIXED = 2.689e-3
SECONDS_PER_WORK_UNIT = 4.905e-7


@dataclass(frozen=True)
class LatencyModel:
    """mode 'work' (the default, deterministic) or 'zero' (idealised reference)."""

    mode: str = "work"
    seconds_per_unit: float = SECONDS_PER_WORK_UNIT
    seconds_fixed: float = SECONDS_FIXED

    def __post_init__(self) -> None:
        if self.mode not in ("work", "zero"):
            raise ValueError(f"latency mode must be 'work' or 'zero', got {self.mode!r}")

    def seconds(self, work_units: int) -> float:
        if self.mode == "zero":
            return 0.0
        return self.seconds_fixed + float(work_units) * self.seconds_per_unit

    def ticks(self, work_units: int, tick: float) -> int:
        """Plant ticks until the plan is available. Never zero unless mode='zero'."""
        if self.mode == "zero":
            return 0
        return max(1, math.ceil(self.seconds(work_units) / tick - 1e-9))
