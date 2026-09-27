"""Candidate search: generate -> envelope filter -> cost -> argmin, else fallback.

No solver and no iteration. The fallback holds the current lateral position and
sheds speed; its rate is a reported diagnostic, so it is measured rather than
tuned away. Diagnostics are returned on every call.
"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from ..model.params import REFERENCE_CAR, VehicleParams
from ..road.road import MergeRoad
from .candidates import Candidate, CandidateGrid, Sampled, generate, make_path, make_speed
from .cost import CostBreakdown, CostWeights, evaluate
from .envelope import Envelope, Verdict, rejection_histogram

# Fallback deceleration. Comfortable maximum rather than emergency braking: the
# fallback means "no plan is available", not "something is about to hit us".
FALLBACK_DECEL = -4.0


@dataclass(frozen=True)
class Diagnostics:
    """What happened during one planning call. Logged every cycle."""

    n_candidates: int
    n_survivors: int
    rejections: dict[str, int]
    cost: CostBreakdown | None
    fallback: bool
    method: str
    # Deterministic compute proxy: candidates actually sampled and checked.
    # Wall-clock is logged separately by the loop; this is what stays identical
    # on another machine, which the reproducibility criterion needs.
    work_units: int

    def as_row(self) -> dict:
        row = {"n_candidates": self.n_candidates, "n_survivors": self.n_survivors,
               "fallback": self.fallback, "method": self.method,
               "work_units": self.work_units}
        row.update({f"rej_{k}": v for k, v in self.rejections.items()})
        if self.cost is not None:
            row.update({f"cost_{k}": v for k, v in self.cost.as_dict().items()})
        return row


@dataclass(frozen=True)
class Plan:
    """The chosen trajectory and how it was chosen. `trajectory` is never None."""

    trajectory: Sampled
    diagnostics: Diagnostics = field(repr=False)

    @property
    def is_fallback(self) -> bool:
        return self.diagnostics.fallback


def fallback_plan(road: MergeRoad, s0: float, d0: float, v0: float, acc0: float,
                  horizon: float, dt: float) -> Sampled:
    """Hold the current lateral position and shed speed."""
    here = min(road.lanes, key=lambda lane: abs(lane.d_center - d0))
    v_end = max(0.0, v0 + FALLBACK_DECEL * horizon)

    # A long transition to the current lane centre: the path barely moves
    # laterally, which is what "hold position" means in this parameterisation.
    path = make_path(road, here, s0=s0, d0=d0, dd0=0.0, ddd0=0.0,
                     L=max(horizon * max(v0, 1.0), 1.0))
    speed = make_speed(s0=s0, v0=v0, acc0=acc0, v_target=v_end, T=horizon)
    return Candidate(path=path, speed=speed).sample(road, dt=dt, T=horizon)


def plan(
    road: MergeRoad,
    s0: float,
    d0: float,
    v0: float,
    acc0: float,
    *,
    v_ref: float,
    envelope: Envelope | None = None,
    grid: CandidateGrid | None = None,
    weights: CostWeights | None = None,
    params: VehicleParams = REFERENCE_CAR,
    dd0: float = 0.0,
    ddd0: float = 0.0,
    dt: float = 0.02,
    method: str = "grid",
    carry: tuple | None = None,
) -> Plan:
    """One planning cycle. Lower cost wins; nothing survives means fallback.

    `carry` is the lane change under way, if any (candidates.generate).
    """
    if method != "grid":
        raise NotImplementedError(f"search method {method!r} lands in week 7")

    grid = grid or CandidateGrid()
    envelope = envelope or Envelope(params, road)

    candidates = generate(road, s0=s0, d0=d0, v0=v0, acc0=acc0,
                          dd0=dd0, ddd0=ddd0, v_ref=v_ref, grid=grid, carry=carry)
    sampled = [c.sample(road, dt=dt, T=grid.horizon) for c in candidates]
    survivors, verdicts = envelope.filter(sampled)

    # Work is what the planner actually evaluated, not what it kept.
    work_units = len(sampled) * (len(sampled[0].t) if sampled else 0)

    if not survivors:
        return Plan(
            trajectory=fallback_plan(road, s0, d0, v0, acc0, grid.horizon, dt),
            diagnostics=Diagnostics(
                n_candidates=len(sampled), n_survivors=0,
                rejections=rejection_histogram(verdicts), cost=None,
                fallback=True, method=method, work_units=work_units),
        )

    scored = [(evaluate(s, road, v_ref, params.a_lat_max, weights), s) for s in survivors]
    best_cost, best = min(scored, key=lambda pair: pair[0].total)

    return Plan(
        trajectory=best,
        diagnostics=Diagnostics(
            n_candidates=len(sampled), n_survivors=len(survivors),
            rejections=rejection_histogram(verdicts), cost=best_cost,
            fallback=False, method=method, work_units=work_units),
    )
