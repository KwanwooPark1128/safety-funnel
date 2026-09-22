"""Cost function: how the planner chooses among surviving candidates.

    merge     still in the lane that ends; amplified as it runs out
    speed     squared relative deviation of the end speed from target
    comfort   RMS longitudinal jerk plus peak lateral demand
    time      fraction of the horizon before the lane change completes

Each term is normalised to roughly [0, 1] BEFORE weighting, so the weights read
as relative importance. Tuned on the design split, then frozen.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from ..road.road import MergeRoad
from .candidates import Sampled

# Reference values used to normalise. These set the SCALE of each term, not its
# importance -- importance is the weight. Picked so a typical comfortable
# manoeuvre scores near the middle of [0, 1] rather than in a corner.
JERK_REF = 2.0          # m/s^3, a brisk but unremarkable longitudinal jerk
URGENCY_CAP = 20.0      # stops the merge term diverging as remaining -> 0


@dataclass(frozen=True)
class CostWeights:
    """Relative importance of the four terms. Tuned on the design split only."""

    merge: float = 4.0
    speed: float = 1.0
    comfort: float = 1.0
    time: float = 0.5

    def as_dict(self) -> dict[str, float]:
        return {"merge": self.merge, "speed": self.speed,
                "comfort": self.comfort, "time": self.time}


@dataclass(frozen=True)
class CostBreakdown:
    """The four normalised terms and the weighted total, kept per candidate."""

    merge: float
    speed: float
    comfort: float
    time: float
    total: float

    def as_dict(self) -> dict[str, float]:
        return {"merge": self.merge, "speed": self.speed, "comfort": self.comfort,
                "time": self.time, "total": self.total}


def merge_term(sam: Sampled, road: MergeRoad) -> float:
    """Cost of ending in the lane that dies; climbs as the remaining distance shrinks."""
    if not bool(road.dropping.contains(sam.d[-1])):
        return 0.0

    remaining = float(road.distance_to_drop(sam.s[-1]))
    if remaining <= 0.0:
        return URGENCY_CAP

    fraction_left = remaining / road.drop_at
    return float(min(1.0 / max(fraction_left, 1e-6), URGENCY_CAP))


def speed_term(sam: Sampled, v_target: float) -> float:
    """Squared relative deviation of the end speed from the target."""
    if v_target <= 0.0:
        return 0.0
    return float(((sam.v[-1] - v_target) / v_target) ** 2)


def comfort_term(sam: Sampled, a_lat_max: float) -> float:
    """RMS longitudinal jerk plus peak lateral demand, both normalised."""
    jerk_rms = float(np.sqrt(np.mean(sam.jerk ** 2))) / JERK_REF
    lateral = sam.peak_a_lat / a_lat_max if a_lat_max > 0.0 else 0.0
    return float(jerk_rms + lateral)


def time_term(sam: Sampled, road: MergeRoad) -> float:
    """Fraction of the horizon spent before the lane change completes."""
    horizon = float(sam.t[-1])
    if horizon <= 0.0:
        return 0.0

    s_done = sam.candidate.path.s_complete
    beyond = np.nonzero(sam.s >= s_done)[0]
    t_done = float(sam.t[beyond[0]]) if beyond.size else horizon
    return t_done / horizon


def evaluate(sam: Sampled, road: MergeRoad, v_target: float, a_lat_max: float,
             weights: CostWeights | None = None) -> CostBreakdown:
    """Score one sampled candidate. Lower is better."""
    w = weights or CostWeights()

    m = merge_term(sam, road)
    s = speed_term(sam, v_target)
    c = comfort_term(sam, a_lat_max)
    t = time_term(sam, road)

    total = w.merge * m + w.speed * s + w.comfort * c + w.time * t
    return CostBreakdown(merge=m, speed=s, comfort=c, time=t, total=float(total))
