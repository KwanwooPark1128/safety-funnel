"""Feasibility checks the point-mass planner cannot make for itself.

    CURVATURE       |kappa| <= tan(delta_max)/L
    LATERAL_ACCEL   |kappa|*v^2 <= 0.5*mu*g
    FRICTION        a_x^2 + a_y^2 <= (mu*g)^2
    STEER_RATE      |d kappa/dt| <= kappa_rate_max
    SPEED_RANGE     0 <= v <= v_max_abs
    ROAD_BOUNDS     the body stays on the road; the right edge moves at the drop

    margin = 1 - peak|g| / g_max     (positive feasible, negative violated)

`binding` is the check with the smallest margin, so `rejection_histogram` counts
the WORST constraint per candidate, not every violated one. Which check actually
rejects is measured: tools/envelope_probe.py, DESIGN_NOTES.md section 5.2.
"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from ..model.frames import lateral_half_extent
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

# Speeds above -1 mm/s are rounding, not reversing. Numerical, not a choice.
REVERSING_TOL = 1e-3  # m/s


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
    """The feasibility checks, bound to one vehicle and one road. Vectorised over samples."""

    def __init__(self, params: VehicleParams = REFERENCE_CAR, road: MergeRoad | None = None) -> None:
        self.p = params
        self.road = road

        self.kappa_max = params.kappa_max
        self.a_lat_max = params.a_lat_max
        self.a_total_max = params.mu * params.g
        self.kappa_rate_max = params.kappa_rate_max
        self.v_max_abs = params.v_max_abs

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
        # A profile that stops ends at v = 0 exactly in theory and at -1e-16 in
        # floating point; without the tolerance every stop candidate was
        # "reversing" (measured: 12.3% of all rejections at the 7 s horizon).
        v_min = float(np.min(sam.v))
        v_peak = float(np.max(sam.v))
        m[SPEED_RANGE] = min(
            _margin(v_peak, self.v_max_abs),
            v_min / self.v_max_abs if v_min < -REVERSING_TOL else 1.0,
        )

        m[ROAD_BOUNDS] = self._road_margin(sam)

        worst = min(m, key=m.get)
        feasible = m[worst] >= 0.0
        return Verdict(feasible=feasible, binding=worst, margins=m)

    # ------------------------------------------------------------------ #
    def _road_margin(self, sam: Sampled) -> float:
        """Clearance from the vehicle body to the nearest road edge, in lane widths.

        The body is a 4.5 x 1.8 m rectangle, not a point with width: slewed by
        the 8.3 degrees an ordinary lane change reaches, its rear corner sits
        0.34 m outside its own half width (src/model/frames.py).
        """
        if self.road is None:
            return 1.0

        left_edge = self.road.d_left_edge
        right_edge = np.asarray(self.road.right_edge_at(sam.s), dtype=float)
        half = lateral_half_extent(sam.psi_rel, self.p)

        # Signed clearance of the body's outer edges to each boundary.
        clearance_left = left_edge - (sam.d + half)
        clearance_right = (sam.d - half) - right_edge
        worst = float(np.min(np.minimum(clearance_left, clearance_right)))

        # Normalise by lane width so the number is comparable with the others and
        # reads as "fraction of a lane of room to spare".
        return worst / self.road.lane_width

    # ------------------------------------------------------------------ #
    def filter(self, sampled: list[Sampled]) -> tuple[list[Sampled], list[Verdict]]:
        """Keep the feasible candidates. Returns survivors and ALL verdicts."""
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
