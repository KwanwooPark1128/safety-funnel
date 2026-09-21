"""Cost function -- how the planner chooses among the candidates that survive.

Design doc v6.0 Section 3.2. Week 3, module 4 of the closed loop.

Every arm uses THIS cost, unchanged. A, B, C and D differ in their planning
model and their margin, not in what they want, and letting the cost drift
between arms would turn the comparison into a comparison of objectives.

Four terms, each NORMALISED to roughly [0, 1] before weighting:

    merge     still in the lane that ends?  Amplified as the lane runs out.
    speed     how far the end speed sits from the target.
    comfort   jerk and peak lateral demand.
    time      how long the manoeuvre occupies.

Normalising first is what makes the weights mean something. Raw terms carry
different units and wildly different magnitudes -- squared jerk in m^2/s^6
against a lane index -- so a weight tuned against raw values encodes the unit
choice as much as the preference, and cannot be read or argued about. After
normalisation `w_merge = 4 * w_comfort` says exactly what it looks like.

THE WEIGHTS ARE NOT DERIVED. They are tuned on the design split and nowhere
else, then frozen (config/frozen_v1.yaml) before held-out runs. config/constants.md
records them as CHOSEN. The structure above is the defensible part; the numbers
are a tuning outcome and the report says so.

A gap/risk term joins this in week 6, once traffic exists. It is deliberately
absent rather than stubbed: a zero-weight term that nobody has exercised is a
place for a bug to hide.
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
    """The four normalised terms and the weighted total.

    Kept per candidate so the report can answer "what was this planner actually
    trading off?" rather than showing a single opaque number.
    """

    merge: float
    speed: float
    comfort: float
    time: float
    total: float

    def as_dict(self) -> dict[str, float]:
        return {"merge": self.merge, "speed": self.speed, "comfort": self.comfort,
                "time": self.time, "total": self.total}


def merge_term(sam: Sampled, road: MergeRoad) -> float:
    """Cost of still being in the lane that ends, amplified as it runs out.

    Zero once the candidate finishes in a through lane. Otherwise it starts at
    1 with the whole lane ahead and climbs as the remaining distance shrinks,
    so waiting is cheap early and expensive late -- which is the pressure the
    deadline should apply. The envelope separately REJECTS candidates that run
    past the end of the lane; this term is what makes the planner act before
    that becomes the only option.
    """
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
    """RMS longitudinal jerk plus peak lateral demand, both normalised.

    Two distinct discomforts: being jerked forwards and backwards, and being
    pushed sideways. A passenger notices both, and a candidate can be gentle in
    one while being unpleasant in the other.
    """
    jerk_rms = float(np.sqrt(np.mean(sam.jerk ** 2))) / JERK_REF
    lateral = sam.peak_a_lat / a_lat_max if a_lat_max > 0.0 else 0.0
    return float(jerk_rms + lateral)


def time_term(sam: Sampled, road: MergeRoad) -> float:
    """Fraction of the horizon spent before the lane change completes.

    A candidate that merges early scores better than one that merges at the end
    of the horizon, even when both succeed: finishing early leaves room to react
    to whatever the traffic does next.
    """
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
