"""Feasibility envelope -- the dynamics the point mass threw away, put back as
constraints (design doc v5.0 Section 3.2b).

The planning model is a point mass: it will happily emit a trajectory that turns
through 90 degrees in a metre, because nothing in a double integrator says
otherwise. This module is where the discarded physics comes back. Each check is
a statement about the vehicle or the road that the planning model cannot make
for itself:

    CURVATURE       the steering stop exists            |kappa| <= tan(d_max)/L
    LATERAL_ACCEL   the kinematic model has a domain    |kappa| v^2 <= 0.5 mu g
    FRICTION        one tyre patch, two jobs            a_x^2 + a_y^2 <= (mu g)^2
    STEER_RATE      the rack has a slew rate            |d kappa/dt| <= kr_max
    SPEED_RANGE     no reversing, no absurd speed       0 <= v <= v_max_abs
    ROAD_BOUNDS     the carriageway has edges           d stays on the road

This is NOT the funnel. The funnel (week 6-7) asks a different question -- "can
the real car TRACK this plan, and how far off will it be?" -- and its answer
inflates the ego footprint rather than rejecting candidates. The envelope asks
"can the car DO this at all?". Arm A of the experiment turns the funnel off; it
does not turn the envelope off, because a planner with no envelope is not a
baseline, it is a bug.

Verdicts carry a normalised margin per constraint,

    margin = 1 - peak|g| / g_max        (positive feasible, negative violated)

so the checks are comparable and the report can answer "which constraint
actually did the work?" rather than guessing. That question matters: the design
doc's own critique notes that with |a_y| capped at 0.5 mu g = 3.92 the friction
circle only binds once |a_x| exceeds 6.80 m/s^2, which our speed profiles rarely
demand. We keep the check -- it is cheap and it is real -- but we expect the
lateral-acceleration bound to be the one that does the rejecting, and we report
the counts instead of asserting it.
"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from ..model.params import REFERENCE_CAR, VehicleParams
from ..road.road import MergeRoad
from .candidates import Sampled

CURVATURE = "curvature"
LATERAL_ACCEL = "lateral_accel"
FRICTION = "friction"
STEER_RATE = "steer_rate"
SPEED_RANGE = "speed_range"
ROAD_BOUNDS = "road_bounds"

CONSTRAINTS = (CURVATURE, LATERAL_ACCEL, FRICTION, STEER_RATE, SPEED_RANGE, ROAD_BOUNDS)


@dataclass(frozen=True)
class Verdict:
    """Why a candidate lives or dies, with enough detail to argue about it."""

    feasible: bool
    binding: str | None
    margins: dict[str, float] = field(default_factory=dict)

    @property
    def worst_margin(self) -> float:
        return min(self.margins.values()) if self.margins else 0.0

    def __repr__(self) -> str:  # pragma: no cover - debugging aid
        if self.feasible:
            return f"<Verdict feasible, tightest={self.binding} margin={self.worst_margin:+.3f}>"
        return f"<Verdict INFEASIBLE on {self.binding} margin={self.worst_margin:+.3f}>"


def _margin(peak: float, limit: float) -> float:
    """Normalised slack. 1.0 = untouched, 0.0 = exactly on the limit, <0 = violated."""
    if limit <= 0.0:
        raise ValueError(f"constraint limit must be positive, got {limit}")
    return 1.0 - float(peak) / limit


class Envelope:
    """The feasibility checks, bound to one vehicle and one road.

    Vectorised over trajectory samples: each check reduces a whole sampled
    trajectory to one peak, so the cost is linear in samples with a small
    constant. That matters -- this runs on every candidate of every cycle, and
    the candidate count is the planner's compute knob.
    """

    def __init__(self, params: VehicleParams = REFERENCE_CAR, road: MergeRoad | None = None) -> None:
        self.p = params
        self.road = road

        self.kappa_max = params.kappa_max
        self.a_lat_max = params.a_lat_max
        self.a_total_max = params.mu * params.g
        self.kappa_rate_max = params.kappa_rate_max
        self.v_max_abs = params.v_max_abs
        self.half_width = 0.5 * params.width

    # ------------------------------------------------------------------ #
    def check(self, sam: Sampled) -> Verdict:
        """Evaluate every constraint on a sampled trajectory."""
        m: dict[str, float] = {}

        m[CURVATURE] = _margin(np.max(np.abs(sam.kappa)), self.kappa_max)
        m[LATERAL_ACCEL] = _margin(np.max(np.abs(sam.a_lat)), self.a_lat_max)

        # One tyre patch does longitudinal and lateral work at the same time.
        total = np.hypot(sam.a_lon, sam.a_lat)
        m[FRICTION] = _margin(np.max(total), self.a_total_max)

        m[STEER_RATE] = _margin(np.max(np.abs(sam.kappa_rate)), self.kappa_rate_max)

        # Speed is two-sided: reversing is not a manoeuvre we plan, and a profile
        # that overshoots the cap is a generation error we would rather see than
        # silently drive. Scale the negative side by the cap so the margin stays
        # comparable with the others.
        v_min = float(np.min(sam.v))
        v_peak = float(np.max(sam.v))
        m[SPEED_RANGE] = min(
            _margin(v_peak, self.v_max_abs),
            v_min / self.v_max_abs if v_min < 0.0 else 1.0,
        )

        m[ROAD_BOUNDS] = self._road_margin(sam)

        worst = min(m, key=m.get)
        feasible = m[worst] >= 0.0
        return Verdict(feasible=feasible, binding=worst, margins=m)

    # ------------------------------------------------------------------ #
    def _road_margin(self, sam: Sampled) -> float:
        """How close the vehicle body comes to a road edge, normalised by a lane width.

        The right edge steps left when the dropping lane ends, so this is a
        function of s and not a constant -- a candidate that loiters in the
        dropping lane past the drop is off the road, which is exactly the
        deadline the scenario is built around.
        """
        if self.road is None:
            return 1.0

        left_edge = self.road.d_left_edge
        right_edge = np.asarray(self.road.right_edge_at(sam.s), dtype=float)

        # Signed clearance of the body's outer edges to each boundary.
        clearance_left = left_edge - (sam.d + self.half_width)
        clearance_right = (sam.d - self.half_width) - right_edge
        worst = float(np.min(np.minimum(clearance_left, clearance_right)))

        # Normalise by lane width so the number is comparable with the others and
        # reads as "fraction of a lane of room to spare".
        return worst / self.road.lane_width

    # ------------------------------------------------------------------ #
    def filter(self, sampled: list[Sampled]) -> tuple[list[Sampled], list[Verdict]]:
        """Keep the feasible candidates. Returns survivors and ALL verdicts.

        Every verdict comes back, not just the survivors', because the rejection
        histogram is a reported diagnostic: if one constraint is doing all the
        rejecting, either the candidate grid is badly placed or that constraint
        is mis-scaled, and both are things we want to see rather than infer from
        a fallback rate.
        """
        verdicts = [self.check(s) for s in sampled]
        survivors = [s for s, v in zip(sampled, verdicts) if v.feasible]
        return survivors, verdicts


def rejection_histogram(verdicts: list[Verdict]) -> dict[str, int]:
    """How many candidates each constraint killed. Feasible ones are not counted."""
    counts = {name: 0 for name in CONSTRAINTS}
    for v in verdicts:
        if not v.feasible and v.binding is not None:
            counts[v.binding] += 1
    return counts
