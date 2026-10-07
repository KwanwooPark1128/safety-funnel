"""The traffic check: would this candidate, inflated by the margin, touch a car?

Every other car is predicted at constant velocity in its lane (decided: it
predicts exiD better than IDM at every horizon, DESIGN_NOTES.md section 8). At
every sample of a candidate the ego's body is a rectangle turned by its
heading, grown by the margin, and a car's body is a lane-aligned rectangle;
the candidate conflicts if they overlap at any sample (separating-axis test,
the same geometry as the loop's contact check, src/sim/contact.py).

The margin is the ONLY thing that differs between arms A, B and C:
  lon(tau)  added in front of and behind the body: own tracking error plus how
            far other cars end up from where constant velocity put them
  lat(tau)  added to each side: own tracking error only (traffic keeps lane)
tau is the look-ahead along the plan. Arm A is zero, B a constant `lon` with
the measured `lat`, C both measured (src/funnel/).

Responsibility, as RSS assigns it (Shalev-Shwartz et al. 2017): a car that is
already BEHIND the ego in the lane the ego's whole body occupies is the one
that must keep its distance, so its predicted run into the ego's back is not
the ego's to avoid. Any other car -- in particular the follower in a lane the
ego is cutting into -- is checked over the whole horizon: cutting in with too
little room is the ego's doing.

Other cars are seen exactly (position and speed), the whole road: sensing error
of other cars is centimetres, prediction error metres, and the latter is in
the margin. A limitation, stated as such.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from ..model.frames import body_extents, lateral_half_extent
from ..model.params import VehicleParams
from ..road.road import MergeRoad
from .candidates import Sampled


@dataclass(frozen=True)
class MarginProfile:
    """Clearance added to the ego body as a function of look-ahead tau [s].

    Piecewise linear through the knots; held constant past the last one.
    """

    tau: tuple[float, ...]
    lon: tuple[float, ...]
    lat: tuple[float, ...]

    def __post_init__(self):
        if not (len(self.tau) == len(self.lon) == len(self.lat)) or not self.tau:
            raise ValueError("tau, lon and lat need the same, nonzero length")
        if any(b <= a for a, b in zip(self.tau, self.tau[1:])):
            raise ValueError("tau must increase")
        if min(self.lon) < 0.0 or min(self.lat) < 0.0:
            raise ValueError("a margin cannot be negative")

    def at(self, t: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        return np.interp(t, self.tau, self.lon), np.interp(t, self.tau, self.lat)

    @staticmethod
    def zero() -> "MarginProfile":
        return MarginProfile(tau=(0.0,), lon=(0.0,), lat=(0.0,))


@dataclass(frozen=True)
class Actor:
    """What the planner knows about a car: lane, centre, speed, size."""

    id: int
    lane: int
    s: float
    v: float
    length: float
    width: float


def responsible_for(actors, road: MergeRoad, s0: float, d0: float, dd0: float,
                    p: VehicleParams) -> list[Actor]:
    """The cars the ego must keep clear of: all but those already behind it
    in the lane its whole body occupies."""
    _, aft, _ = body_extents(p)
    ext = float(lateral_half_extent(np.arctan(dd0), p))
    own = None
    for lane in road.through:
        if abs(d0 - lane.d_center) + ext <= 0.5 * lane.width:
            own = lane.index
    return [a for a in actors
            if not (a.lane == own and a.s + 0.5 * a.length <= s0 - aft)]


def conflicts(sam: Sampled, actors, road: MergeRoad, p: VehicleParams,
              margin: MarginProfile) -> list[int]:
    """Ids of the cars this candidate would touch, margin included."""
    if not actors:
        return []
    fore, aft, half_w = body_extents(p)
    t = sam.t
    m_lon, m_lat = margin.at(t)
    c, s_ = np.cos(sam.psi_rel), np.sin(sam.psi_rel)
    # Ego rectangle per sample: centre, axes, half extents grown by the margin.
    ex = sam.s + 0.5 * (fore - aft) * c
    ey = sam.d + 0.5 * (fore - aft) * s_
    h_len = 0.5 * (fore + aft) + m_lon
    h_wid = half_w + m_lat
    lane_d = {lane.index: lane.d_center for lane in road.through}

    hits = []
    for a in actors:
        ax = a.s + a.v * t                      # constant velocity, own lane
        ay = np.full_like(t, lane_d[a.lane])
        hl, hw = 0.5 * a.length, 0.5 * a.width
        dx, dy = ax - ex, ay - ey
        # The four candidate separating axes: the ego's two, the car's two.
        apart = (
            np.abs(dx * c + dy * s_) > h_len + hl * np.abs(c) + hw * np.abs(s_),
            np.abs(-dx * s_ + dy * c) > h_wid + hl * np.abs(s_) + hw * np.abs(c),
            np.abs(dx) > hl + h_len * np.abs(c) + h_wid * np.abs(s_),
            np.abs(dy) > hw + h_len * np.abs(s_) + h_wid * np.abs(c),
        )
        if not np.all(apart[0] | apart[1] | apart[2] | apart[3]):
            hits.append(a.id)
    return hits
