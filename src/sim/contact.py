"""Contact: do two TRUE bodies overlap? This is what "collision" means.

The ego is a rectangle around its body (src/model/frames.py: fore, aft, half
width from the CoG), turned by its heading relative to the lane; a traffic car
is a lane-aligned rectangle. Both live in road coordinates (s, d). Overlap is
the separating-axis test: two convex shapes are apart exactly when some edge
normal separates their projections.

Road coordinates bend with the road; on the merge road's gentle bend the
distortion over one car length is negligible, and every check here is between
bodies a car length apart at most.

Checked at 50 Hz (the tracker clock). In 0.02 s two cars close by at most
~0.2 m at the closing speeds of a merge, far less than a body.
"""
from __future__ import annotations

import math

import numpy as np

from ..model.frames import body_extents, lateral_half_extent
from ..model.params import VehicleParams
from ..traffic.fleet import Car, EgoView


def _separated(c1, axes1, half1, c2, axes2, half2) -> bool:
    delta = np.asarray(c2, dtype=float) - np.asarray(c1, dtype=float)
    for a in (*axes1, *axes2):
        r1 = sum(h * abs(float(np.dot(u, a))) for u, h in zip(axes1, half1))
        r2 = sum(h * abs(float(np.dot(u, a))) for u, h in zip(axes2, half2))
        if abs(float(np.dot(delta, a))) > r1 + r2:
            return True
    return False


def ego_rectangle(s: float, d: float, psi_rel: float, p: VehicleParams):
    """(centre, (long axis, lat axis), (half length, half width)) of the ego body."""
    fore, aft, half_w = body_extents(p)
    long_ = np.array([math.cos(psi_rel), math.sin(psi_rel)])
    lat = np.array([-math.sin(psi_rel), math.cos(psi_rel)])
    centre = np.array([s, d]) + 0.5 * (fore - aft) * long_
    return centre, (long_, lat), (0.5 * (fore + aft), half_w)


def car_rectangle(car: Car, d_lane: float):
    return (np.array([car.s, d_lane]), (np.array([1.0, 0.0]), np.array([0.0, 1.0])),
            (0.5 * car.length, 0.5 * car.width))


def ego_hits(s: float, d: float, psi_rel: float, p: VehicleParams, car: Car, d_lane: float) -> bool:
    return not _separated(*ego_rectangle(s, d, psi_rel, p), *car_rectangle(car, d_lane))


def side_hit(s: float, car: Car) -> str:
    """Which part of the ego the car is against: 'front', 'rear' or 'side'.

    Along the lane: the whole car ahead of the ego's CoG is a car it ran into
    ('front'), the whole car behind it is one that ran into the ego ('rear'),
    anything else is beside it. A fact for the log; who was at fault is the
    evaluation's question, not this one.
    """
    if car.rear > s:
        return "front"
    if car.front < s:
        return "rear"
    return "side"


def ego_view(s: float, d: float, v: float, psi_rel: float, p: VehicleParams) -> EgoView:
    """The ego's true body as traffic sees it: extents projected on the lane."""
    fore, aft, half_w = body_extents(p)
    c, sn = abs(math.cos(psi_rel)), abs(math.sin(psi_rel))
    return EgoView(s=s, d=d, v=v, fore=fore * c + half_w * sn, aft=aft * c + half_w * sn,
                   half_lat=float(lateral_half_extent(psi_rel, p)))
