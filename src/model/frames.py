"""Which point on the car every (x, y) and every (s, d) refers to.

THE CONTRACT: the reference point is the CENTRE OF GRAVITY.

    road coordinates (s, d)      the CoG's arc length and lateral offset
    global pose (x, y, psi)      the CoG's position and the body heading
    plan, plant state, margin    all CoG

Three points matter and they are 1.5 m apart, so leaving this implicit is not a
style question. Before this module existed the tree already mixed two of them:

    kinematic_bicycle   X_dot = v*cos(psi), no slip term   -> REAR AXLE
    dynamic_bicycle     moments about lf/lr, vy*r terms    -> CoG

Feeding one to the other silently costs, during an ordinary 2.5 s lane change,
0.22 m of lateral offset at 18 m/s and 0.38 m at 10 m/s, plus a standing 1.5 m
longitudinally. The margin this project measures is expected to be centimetres
laterally, so an undeclared frame would have been five to fifteen times the
signal it is trying to measure -- and it would have looked like vehicle
behaviour, not like a bug.

CoG rather than rear axle because the plant is CoG-native: the 200 Hz loop needs
no conversion, and the funnel reads deviation straight off the plant state with
no transform in between. The two conversions below are for the models that are
not CoG-native, and they are the only place the offsets appear.

Sign convention follows src/road/curve.py: psi is the body heading, positive d
is left, and a positive longitudinal shift moves toward the front of the car.
"""
from __future__ import annotations

import numpy as np

REFERENCE_POINT = "cog"


def shift_along_heading(x, y, psi, distance):
    """Move a pose `distance` metres along its own heading. Negative moves back."""
    x = np.asarray(x, dtype=float)
    y = np.asarray(y, dtype=float)
    psi = np.asarray(psi, dtype=float)
    return x + distance * np.cos(psi), y + distance * np.sin(psi)


# --------------------------------------------------------------------------- #
# Conversions. The CoG is the reference; these exist for the models that are not.
# --------------------------------------------------------------------------- #
def rear_axle_to_cog(x, y, psi, p):
    """Rear-axle pose -> CoG pose. The kinematic bicycle's state is rear-axle."""
    return shift_along_heading(x, y, psi, p.lr)


def cog_to_rear_axle(x, y, psi, p):
    """CoG pose -> rear-axle pose, for handing a plan to the kinematic bicycle."""
    return shift_along_heading(x, y, psi, -p.lr)


def cog_to_front_axle(x, y, psi, p):
    """CoG pose -> front-axle pose. Stanley steers about the front axle."""
    return shift_along_heading(x, y, psi, p.lf)


# --------------------------------------------------------------------------- #
# The body. `length` was declared in params.py and used nowhere until now.
# --------------------------------------------------------------------------- #
def body_extents(p) -> tuple[float, float, float]:
    """(fore, aft, half_width) of the body measured from the CoG. Metres.

    Asymmetric: the CoG sits nearer the front axle, so the car reaches further
    backwards than forwards.
    """
    return p.lf + p.overhang_front, p.lr + p.overhang_rear, 0.5 * p.width


def footprint_corners(x, y, psi, p):
    """The four body corners of a CoG pose. Returns (..., 4, 2), vectorised.

    Order is front-left, front-right, rear-right, rear-left.
    """
    fore, aft, half_w = body_extents(p)
    x = np.asarray(x, dtype=float)
    y = np.asarray(y, dtype=float)
    psi = np.asarray(psi, dtype=float)
    c, s = np.cos(psi), np.sin(psi)

    local = np.array([[fore, half_w], [fore, -half_w], [-aft, -half_w], [-aft, half_w]])
    out = np.empty(np.shape(x) + (4, 2))
    for k, (lx, ly) in enumerate(local):
        out[..., k, 0] = x + lx * c - ly * s
        out[..., k, 1] = y + lx * s + ly * c
    return out


def lateral_half_extent(psi_rel, p):
    """How far the body reaches either side of its own CoG, across the lane.

    `psi_rel` is the body heading MINUS the lane heading. At zero this is just
    the half width; as the car slews during a lane change its corners swing
    wider, which is the term the road-bounds check was missing. The projection
    of a rectangle onto the lane normal is

        half_extent = |fore_or_aft * sin(psi_rel)| + |half_width * cos(psi_rel)|

    and the longer of the two ends governs, so `aft` is used.
    """
    fore, aft, half_w = body_extents(p)
    psi_rel = np.asarray(psi_rel, dtype=float)
    longest = max(fore, aft)
    return np.abs(longest * np.sin(psi_rel)) + np.abs(half_w * np.cos(psi_rel))


def longitudinal_extents(psi_rel, p):
    """Return the body's fore/aft reach along the lane tangent from the CoG.

    ``psi_rel`` is body heading minus lane heading.  The four rectangle corners
    are projected onto the lane tangent.  Keeping separate fore and aft values
    preserves the CoG asymmetry and includes the extra longitudinal reach of a
    slewed body during a lane change.
    """
    fore, aft, half_w = body_extents(p)
    psi_rel = np.asarray(psi_rel, dtype=float)
    c = np.cos(psi_rel)
    s = np.sin(psi_rel)
    projections = np.stack(
        (
            fore * c - half_w * s,
            fore * c + half_w * s,
            -aft * c + half_w * s,
            -aft * c - half_w * s,
        ),
        axis=0,
    )
    return np.max(projections, axis=0), -np.min(projections, axis=0)
