"""The coordinate contract: every (x, y) and every (s, d) is the CoG.

Before src/model/frames.py the tree mixed two reference points without saying so
-- the kinematic bicycle integrates the REAR AXLE, the dynamic bicycle the CoG,
and they are lr = 1.5 m apart. These tests pin the conversions between them and
the body that hangs off the reference point.

The second half of the file guards against the opposite mistake. The two models
do NOT agree even after the frames are reconciled, because the dynamic bicycle
understeers and the kinematic one cannot. That gap is physics, not a bug, and it
is asserted here so nobody "fixes" it later by breaking the frames.
"""
from __future__ import annotations

import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from src.model import REFERENCE_CAR as P  # noqa: E402
from src.model import DynamicBicycle, KinematicBicycle  # noqa: E402
from src.model.frames import (  # noqa: E402
    body_extents,
    cog_to_front_axle,
    cog_to_rear_axle,
    footprint_corners,
    lateral_half_extent,
    longitudinal_extents,
    rear_axle_to_cog,
    shift_along_heading,
)

HEADINGS = [0.0, 0.3, -0.7, np.pi / 2, np.pi, -2.5]


# --------------------------------------------------------------------------- #
# Conversions are rigid and exactly invertible
# --------------------------------------------------------------------------- #
@pytest.mark.parametrize("psi", HEADINGS)
def test_rear_axle_round_trip_is_exact(psi):
    x0, y0 = 12.3, -4.5
    x1, y1 = rear_axle_to_cog(x0, y0, psi, P)
    x2, y2 = cog_to_rear_axle(x1, y1, psi, P)
    assert (float(x2), float(y2)) == pytest.approx((x0, y0), abs=1e-12)


@pytest.mark.parametrize("psi", HEADINGS)
def test_conversions_move_exactly_the_wheelbase_offsets(psi):
    """The shift is lr backwards and lf forwards, whatever the heading."""
    x, y = 0.0, 0.0
    xc, yc = rear_axle_to_cog(x, y, psi, P)
    assert float(np.hypot(xc - x, yc - y)) == pytest.approx(P.lr, abs=1e-12)

    xf, yf = cog_to_front_axle(xc, yc, psi, P)
    assert float(np.hypot(xf - xc, yf - yc)) == pytest.approx(P.lf, abs=1e-12)
    # front axle to rear axle is the wheelbase
    assert float(np.hypot(xf - x, yf - y)) == pytest.approx(P.L, abs=1e-12)


def test_shift_is_along_the_heading_not_the_axes():
    """At psi = 90 degrees a forward shift moves in +y, not +x."""
    x, y = shift_along_heading(0.0, 0.0, np.pi / 2, 2.0)
    assert (float(x), float(y)) == pytest.approx((0.0, 2.0), abs=1e-12)


def test_conversions_are_vectorised():
    psi = np.linspace(-np.pi, np.pi, 7)
    x, y = rear_axle_to_cog(np.zeros(7), np.zeros(7), psi, P)
    assert x.shape == y.shape == (7,)
    assert np.allclose(np.hypot(x, y), P.lr)


# --------------------------------------------------------------------------- #
# The conversion against independent geometry
# --------------------------------------------------------------------------- #
@pytest.mark.parametrize("delta", [0.02, 0.05, 0.10])
def test_steady_turn_radii_match_the_geometry(delta):
    """In a steady turn the rear axle rides R = L/tan(delta); the CoG rides
    sqrt(R^2 + lr^2) about the SAME centre.

    This validates the conversion against a relation derived from the geometry
    rather than from the conversion itself, which is the only way a coordinate
    contract can be checked without restating it.
    """
    kb = KinematicBicycle(P)
    R = P.L / np.tan(delta)
    centre = np.array([0.0, R])              # left turn from the origin, psi = 0

    h, n = 0.001, 3000
    x = kb.rollout([0.0, 0.0, 0.0, 12.0], [0.0, delta], h, n)
    rx, ry, psi = float(x[0]), float(x[1]), float(x[2])

    assert np.hypot(rx - centre[0], ry - centre[1]) == pytest.approx(R, rel=1e-6)

    cx, cy = rear_axle_to_cog(rx, ry, psi, P)
    assert float(np.hypot(cx - centre[0], cy - centre[1])) == pytest.approx(
        np.hypot(R, P.lr), rel=1e-6)


# --------------------------------------------------------------------------- #
# The body
# --------------------------------------------------------------------------- #
def test_body_extents_sum_to_the_declared_length():
    fore, aft, half_w = body_extents(P)
    assert fore + aft == pytest.approx(P.length, abs=1e-12)
    assert 2.0 * half_w == pytest.approx(P.width, abs=1e-12)
    assert aft > fore                      # CoG sits nearer the front axle


@pytest.mark.parametrize("psi", HEADINGS)
def test_footprint_is_a_rigid_rectangle(psi):
    """Whatever the heading, the corners stay a `length` x `width` rectangle."""
    c = footprint_corners(3.0, -2.0, psi, P)
    assert c.shape == (4, 2)

    side_a = np.hypot(*(c[0] - c[1]))       # front edge -> width
    side_b = np.hypot(*(c[1] - c[2]))       # side edge  -> length
    assert side_a == pytest.approx(P.width, abs=1e-9)
    assert side_b == pytest.approx(P.length, abs=1e-9)

    # opposite corners share a midpoint, i.e. it is a parallelogram
    assert np.allclose(0.5 * (c[0] + c[2]), 0.5 * (c[1] + c[3]), atol=1e-9)


def test_footprint_at_zero_heading_is_axis_aligned():
    fore, aft, half_w = body_extents(P)
    c = footprint_corners(0.0, 0.0, 0.0, P)
    assert c[:, 0].max() == pytest.approx(fore, abs=1e-12)
    assert c[:, 0].min() == pytest.approx(-aft, abs=1e-12)
    assert c[:, 1].max() == pytest.approx(half_w, abs=1e-12)
    assert c[:, 1].min() == pytest.approx(-half_w, abs=1e-12)


def test_footprint_is_vectorised():
    n = 5
    c = footprint_corners(np.arange(n, dtype=float), np.zeros(n), np.zeros(n), P)
    assert c.shape == (n, 4, 2)


# --------------------------------------------------------------------------- #
# Lateral extent -- the term the road-bounds check is missing
# --------------------------------------------------------------------------- #
def test_lateral_extent_reduces_to_half_width_when_aligned():
    """Straight down the lane, the body reaches exactly half a width either side."""
    assert float(lateral_half_extent(0.0, P)) == pytest.approx(0.5 * P.width, abs=1e-12)


def test_lateral_extent_grows_with_heading_error():
    """A slewing car reaches further across the lane than its width suggests.

    At the 8.3 degrees an ordinary 2.5 s lane change reaches at 18 m/s, the rear
    corner sits 0.34 m wider than the half width the envelope currently uses --
    more than a third of the width again, from a 4.5 m body that until now was
    modelled as having no length at all.
    """
    aligned = float(lateral_half_extent(0.0, P))
    slewed = float(lateral_half_extent(np.radians(8.3), P))
    assert slewed > aligned
    assert slewed - aligned == pytest.approx(0.34, abs=0.02)


def test_lateral_extent_is_governed_by_the_longer_end():
    """The CoG is nearer the front, so the REAR corner is the one that swings out.

    Using the longer end for both sides is deliberately conservative: the body
    really reaches fore*sin + w/2*cos on one side and aft*sin + w/2*cos on the
    other, and taking the larger for both keeps the road check on the safe side
    of a check it is currently not doing at all.
    """
    fore, aft, half_w = body_extents(P)
    psi = 0.2
    assert float(lateral_half_extent(psi, P)) == pytest.approx(
        aft * np.sin(psi) + half_w * np.cos(psi), abs=1e-12)
    assert aft * np.sin(psi) > fore * np.sin(psi)


def test_lateral_extent_is_symmetric_in_sign():
    for psi in [0.1, 0.4, 1.0]:
        assert float(lateral_half_extent(psi, P)) == pytest.approx(
            float(lateral_half_extent(-psi, P)), abs=1e-12)


def test_longitudinal_extents_preserve_cog_asymmetry_when_aligned():
    fore, aft, _ = body_extents(P)
    projected_fore, projected_aft = longitudinal_extents(0.0, P)

    assert float(projected_fore) == pytest.approx(fore, abs=1e-12)
    assert float(projected_aft) == pytest.approx(aft, abs=1e-12)
    assert float(projected_aft) > float(projected_fore)


def test_longitudinal_extents_include_slewed_corner_projection():
    psi = np.array([0.0, 0.2, -0.2])
    fore, aft, half_w = body_extents(P)
    projected_fore, projected_aft = longitudinal_extents(psi, P)

    np.testing.assert_allclose(
        projected_fore,
        fore * np.cos(psi) + half_w * np.abs(np.sin(psi)),
        atol=1e-12,
    )
    np.testing.assert_allclose(
        projected_aft,
        aft * np.cos(psi) + half_w * np.abs(np.sin(psi)),
        atol=1e-12,
    )


# --------------------------------------------------------------------------- #
# The models still differ, and that difference is understeer
# --------------------------------------------------------------------------- #
@pytest.mark.parametrize("v", [10.0, 15.0, 22.0])
def test_the_two_models_disagree_by_understeer_not_by_frame(v):
    """Reconciling the frames does NOT make the models agree, and must not.

    The dynamic bicycle understeers: its steady yaw rate is L/(L + K*v^2) of the
    kinematic one, with K the understeer gradient (Rajamani Ch. 2). At 22 m/s
    that is 0.60 -- the plant turns 40% less than the planning model for the same
    steer. That gap is exactly the model error this project sets out to measure,
    so it is asserted rather than tolerated: if someone later "fixes" it by
    shifting a reference point, this test says no.
    """
    delta = 0.01
    K = (P.m / P.L) * (P.lr / (2 * P.Cf) - P.lf / (2 * P.Cr))
    assert K > 0.0                                  # the reference car understeers

    r_kin = v * np.tan(delta) / P.L
    steady = DynamicBicycle(P).rollout([0, 0, 0, v, 0, 0], [0.0, delta], 0.001, 8000)
    r_dyn = float(steady[5])

    assert r_dyn / r_kin == pytest.approx(P.L / (P.L + K * v**2), rel=2e-3)
