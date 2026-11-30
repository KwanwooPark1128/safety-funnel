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

The traffic check is counted apart (`traffic_work`: survivors x samples x cars
checked, planner/search.py) because it scales with the cars, not with the
candidates, and it costs a different amount per unit. It has its own factor,
fitted jointly with the other two on states with and without traffic. Without
it the delay a run applied was the no-traffic one: 15 ms where planning with
traffic took several times that.

Arm D counts its work differently (IPOPT iterations); it gets its own factors,
measured on the same machine and fitted on relative error (below).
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
#   2026-09-27, no traffic, 120 states: 2.689 ms + 4.905e-7 s/unit.
#   2026-11-30, refitted jointly with the traffic check on the same machine,
#   idle (WSL2 kernel 6.18, Python 3.12.3): the 120 states without traffic
#   plus the starts of design seeds 0-39 at the 4 s and 7 s horizons, 3,618-
#   18,954 work units and 7,035-138,996 traffic units. Residual p95 2.55 ms
#   without traffic, 2.28 ms with. Planning wall time median 7.3 / 10.9 ms,
#   p99 14.2 / 16.8 ms, without / with traffic. Code: 932b702 plus this file's
#   traffic term, src/sim/loop.py passing it, and the tool's traffic states.
SECONDS_FIXED = 3.786e-3
SECONDS_PER_WORK_UNIT = 3.824e-7
SECONDS_PER_TRAFFIC_UNIT: float | None = 5.570e-8

# Arm D (planner/nlp.py): work is IPOPT iterations, traffic work iterations x
# the cars in the NLP. Measured by `make latency ARGS="--arm D --repeats 3
# --scenes 40"` at 11d370b, clean tree, on the same machine idle, one thread
# (Makefile), 2026-11-30: 32 states without traffic plus the starts of design
# seeds 0-39, IPOPT run to its own limit (31-9,044 iterations, 0.08-31 s a
# plan). Least squares on the relative error, no fixed term (the tool says
# why): error median 8.8%, p95 49.5%, max 87.8%. Planning wall time median
# 0.60 s; p99 25.3 s without the loop's deadline, which these factors set.
ARM_D_SECONDS_FIXED: float | None = 0.0
ARM_D_SECONDS_PER_ITERATION: float | None = 2.4192e-3
ARM_D_SECONDS_PER_CAR_ITERATION: float | None = 1.3706e-4


@dataclass(frozen=True)
class LatencyModel:
    """mode 'work' (the default, deterministic) or 'zero' (idealised reference).

    'zero' is zero ticks: the plan is taken up at the next plant tick, 5 ms
    after its observation (sim/loop.py releases at the top of a tick)."""

    mode: str = "work"
    seconds_per_unit: float = SECONDS_PER_WORK_UNIT
    seconds_fixed: float = SECONDS_FIXED
    seconds_per_traffic_unit: float | None = SECONDS_PER_TRAFFIC_UNIT

    def __post_init__(self) -> None:
        if self.mode not in ("work", "zero"):
            raise ValueError(f"latency mode must be 'work' or 'zero', got {self.mode!r}")

    def seconds(self, work_units: int, traffic_work: int = 0) -> float:
        if self.mode == "zero":
            return 0.0
        if traffic_work and self.seconds_per_traffic_unit is None:
            raise RuntimeError("the traffic check's delay is not calibrated yet: run "
                               "tools/latency_calibrate.py on the idle reference machine")
        return (self.seconds_fixed + float(work_units) * self.seconds_per_unit
                + float(traffic_work) * (self.seconds_per_traffic_unit or 0.0))

    @classmethod
    def arm_d(cls, mode: str = "work") -> "LatencyModel":
        """Arm D's delay: the same rule with D's own measured factors."""
        if mode == "zero":
            return cls(mode="zero")
        if None in (ARM_D_SECONDS_FIXED, ARM_D_SECONDS_PER_ITERATION,
                    ARM_D_SECONDS_PER_CAR_ITERATION):
            raise RuntimeError("arm D's delay is not calibrated yet: run "
                               "tools/latency_calibrate.py --arm D on the idle reference machine")
        return cls(mode=mode, seconds_fixed=ARM_D_SECONDS_FIXED,
                   seconds_per_unit=ARM_D_SECONDS_PER_ITERATION,
                   seconds_per_traffic_unit=ARM_D_SECONDS_PER_CAR_ITERATION)

    def ticks(self, work_units: int, tick: float, traffic_work: int = 0) -> int:
        """Plant ticks until the plan is available. Never zero unless mode='zero'."""
        if self.mode == "zero":
            return 0
        return max(1, math.ceil(self.seconds(work_units, traffic_work) / tick - 1e-9))
