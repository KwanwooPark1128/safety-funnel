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
factor was measured on the no-traffic WSL reference below with
tools/latency_calibrate.py. Traffic-gap and interval-enclosure work was added
later. Its deterministic work count is logged, but this conversion is not yet
calibrated for traffic runs or this Windows environment; those loop outcomes
must not be presented as a latency-validated real-time comparison. Wall-clock
time is logged separately.

Arm D (week 9) counts its work differently (IPOPT iterations); it gets its own
factor, measured the same way.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from hashlib import sha256
import json
from pathlib import Path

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
    """Legacy work, idealized zero, observed wall, or an explicit fitted profile.

    Wall mode is an experiment on the current host, not deterministic replay.
    A profile is tied to a planner family; grid coefficients cannot time NLP.
    """

    mode: str = "work"
    seconds_per_unit: float = SECONDS_PER_WORK_UNIT
    seconds_fixed: float = SECONDS_FIXED
    feature_coefficients: tuple[tuple[str, float], ...] = ()
    planner_family: str | None = None
    profile_status: str | None = None
    profile_sha256: str | None = None
    planner_backend: str | None = None

    def __post_init__(self) -> None:
        if self.mode not in ("work", "zero", "wall", "profile"):
            raise ValueError(f"unsupported latency mode {self.mode!r}")
        for value in (self.seconds_per_unit, self.seconds_fixed):
            if not math.isfinite(value) or value < 0:
                raise ValueError("latency coefficients must be finite and non-negative")
        if self.mode == "profile":
            if self.planner_family not in ("grid", "nlp") or not self.profile_status:
                raise ValueError("profile requires planner family and evidence status")
            if self.planner_family == "nlp" and not self.planner_backend:
                raise ValueError("NLP timing profile requires an explicit backend")
            keys = [key for key, _ in self.feature_coefficients]
            if not keys or len(keys) != len(set(keys)):
                raise ValueError("profile features must be nonempty and unique")
            for key, value in self.feature_coefficients:
                if not isinstance(key, str) or not key or not math.isfinite(value) or value < 0:
                    raise ValueError("profile features require named non-negative coefficients")

    @classmethod
    def from_profile(cls, path: str | Path) -> "LatencyModel":
        payload = Path(path).read_bytes()
        document = json.loads(payload)
        if document.get("schema") != "stage7_latency_profile_v1":
            raise ValueError("unknown latency profile schema")
        return cls(mode="profile", seconds_fixed=float(document["seconds_fixed"]),
                   feature_coefficients=tuple((name, float(value)) for name, value in
                                              document["feature_coefficients"].items()),
                   planner_family=document["planner_family"],
                   profile_status=document["status"],
                   planner_backend=document.get("planner_backend"),
                   profile_sha256=sha256(payload).hexdigest())

    def seconds(self, work_units: int) -> float:
        if self.mode == "zero":
            return 0.0
        if self.mode in ("wall", "profile"):
            raise ValueError("wall/profile latency requires planning_seconds with diagnostics")
        return self.seconds_fixed + float(work_units) * self.seconds_per_unit

    def planning_seconds(self, diagnostics, wall_s: float, *, planner_family: str) -> float:
        if not math.isfinite(wall_s) or wall_s < 0:
            raise ValueError("planner wall time must be finite and non-negative")
        if self.mode == "wall":
            return wall_s
        if self.mode == "profile":
            if planner_family != self.planner_family:
                raise ValueError("latency profile belongs to a different planner family")
            row = diagnostics.as_row()
            if self.planner_family == "nlp" and row.get("nlp_backend") != self.planner_backend:
                raise ValueError("NLP latency profile backend mismatch")
            total = self.seconds_fixed
            for name, coefficient in self.feature_coefficients:
                if name not in row or not math.isfinite(float(row[name])) or float(row[name]) < 0:
                    raise ValueError(f"missing or invalid latency work feature: {name}")
                total += coefficient * float(row[name])
            return total
        if self.mode == "work" and planner_family != "grid":
            raise ValueError("legacy grid-work latency cannot be applied to NLP; use zero/wall/profile")
        return self.seconds(diagnostics.work_units)

    def planning_ticks(self, diagnostics, wall_s: float, tick: float, *, planner_family: str) -> int:
        if not math.isfinite(tick) or tick <= 0:
            raise ValueError("plant tick must be finite and positive")
        seconds = self.planning_seconds(diagnostics, wall_s, planner_family=planner_family)
        return 0 if self.mode == "zero" else max(1, math.ceil(seconds / tick - 1e-9))

    def evidence_status(self, *, with_traffic: bool) -> str:
        if self.mode == "zero":
            return "zero_latency_experiment"
        if self.mode == "wall":
            return "observed_wall_time_injected_host_specific_non_deterministic"
        if self.mode == "profile":
            return str(self.profile_status)
        return ("uncalibrated_traffic_interval_work_proxy" if with_traffic
                else "legacy_no_traffic_wsl_fit")

    def ticks(self, work_units: int, tick: float) -> int:
        """Plant ticks until the plan is available. Never zero unless mode='zero'."""
        if self.mode == "zero":
            return 0
        return max(1, math.ceil(self.seconds(work_units) / tick - 1e-9))
