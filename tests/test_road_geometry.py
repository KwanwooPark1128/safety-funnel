"""Road geometry -- the (s, d) chart every other module is written against.

Week 3 (design doc v5.0 Section 3.2a). The planner, the tracker, the traffic
model and the evaluator all express positions as (s, d) on one shared reference
curve, so an error here is an error everywhere and none of it would be visible
in a closed-loop plot. Hence: exact properties, checked against closed forms.

Three layers:
  1. Closed-form geometry -- a straight and a circular arc have arc length,
     heading and curvature we can write down, so we check against those rather
     than against a previous run.
  2. Chart round-trip -- to_global then to_frenet must return what went in, to
     the sampling accuracy. This is the property the whole project leans on.
  3. The offset-regularity contract -- the lecture's "the offset curve collapses
     at the centre of curvature" failure must be refused at construction, not
     discovered at runtime.
"""
from __future__ import annotations

import numpy as np
import pytest

from src.model.params import REFERENCE_CAR
from src.road import MergeRoad, ReferenceCurve, Segment

# Sampling error of the polyline against the true arc is the chord sagitta,
# ds^2 / (8R). At ds = 0.25 and R = 150 that is 5.2e-5 m; 1e-3 m is a slack but
# still meaningful bound that will catch a real regression.
GEOM_TOL = 1e-3


# --------------------------------------------------------------------- #
# 1. Closed-form geometry
# --------------------------------------------------------------------- #
def test_straight_has_zero_curvature_and_exact_length():
    curve = ReferenceCurve([Segment(100.0)], ds=0.25)

    assert curve.length == pytest.approx(100.0)
    assert curve.max_abs_kappa == 0.0
    # Heading never changes, so the curve is the x axis.
    assert np.allclose(curve.psi, 0.0)
    assert np.allclose(curve.y, 0.0, atol=GEOM_TOL)
    assert curve.x[-1] == pytest.approx(100.0, abs=GEOM_TOL)


@pytest.mark.parametrize("radius", [150.0, -150.0, 400.0])
def test_arc_matches_the_circle_it_is(radius):
    """An arc of length L on radius R turns L/R rad and stays |R| from its centre."""
    length = 140.0
    curve = ReferenceCurve([Segment(length, radius=radius)], ds=0.25)

    # Curvature is 1/R everywhere, with the sign of the turn.
    assert np.allclose(curve.kappa, 1.0 / radius)
    # Total heading change is the arc angle.
    assert curve.psi[-1] - curve.psi[0] == pytest.approx(length / radius, abs=1e-9)

    # Centre is one radius to the left of the start (left normal, signed R).
    cx, cy = curve.x[0] - np.sin(curve.psi[0]) * radius, curve.y[0] + np.cos(curve.psi[0]) * radius
    r = np.hypot(curve.x - cx, curve.y - cy)
    assert np.allclose(r, abs(radius), atol=GEOM_TOL)


def test_heading_is_unwrapped_across_a_full_turn():
    """psi accumulates past +/-pi instead of wrapping -- downstream code differences it."""
    curve = ReferenceCurve([Segment(2 * np.pi * 50.0, radius=50.0)], ds=0.25)
    assert curve.psi[-1] == pytest.approx(2 * np.pi, abs=1e-9)
    assert np.all(np.diff(curve.psi) >= 0.0)


def test_offset_curvature_is_the_textbook_expression():
    """A left offset on a left turn drives a tighter circle: kappa/(1 - kappa*d)."""
    R = 200.0
    curve = ReferenceCurve([Segment(100.0, radius=R)], ds=0.25)
    for d in (-3.5, 0.0, 3.5):
        expected = (1.0 / R) / (1.0 - d / R)
        assert float(curve.offset_curvature(50.0, d)) == pytest.approx(expected, rel=1e-12)


# --------------------------------------------------------------------- #
# 2. Chart round-trip
# --------------------------------------------------------------------- #
@pytest.mark.parametrize("d", [-5.25, -3.5, 0.0, 1.75, 5.25])
def test_round_trip_on_a_straight_arc_straight_road(d):
    """(s, d) -> global -> (s, d) is the identity to sampling accuracy."""
    curve = ReferenceCurve(
        [Segment(120.0), Segment(140.0, radius=150.0), Segment(140.0)], ds=0.25
    )
    s_in = np.linspace(5.0, curve.length - 5.0, 61)

    x, y = curve.offset_point(s_in, d)
    s_out, d_out = curve.project(x, y)

    assert np.allclose(s_out, s_in, atol=5e-3)
    assert np.allclose(d_out, d, atol=GEOM_TOL)


def test_projection_sign_is_left_positive():
    """A point to the left of a straight heading +x has positive d."""
    curve = ReferenceCurve([Segment(100.0)], ds=0.25)
    s, d = curve.project(50.0, 2.0)
    assert s == pytest.approx(50.0, abs=GEOM_TOL)
    assert d == pytest.approx(2.0, abs=GEOM_TOL)


def test_project_is_vectorised_and_scalar_consistent():
    curve = ReferenceCurve([Segment(60.0, radius=-250.0)], ds=0.25)
    xs, ys = curve.offset_point(np.array([10.0, 30.0, 50.0]), np.array([1.0, -2.0, 0.5]))

    s_vec, d_vec = curve.project(xs, ys)
    for i, (x, y) in enumerate(zip(xs, ys)):
        s_one, d_one = curve.project(x, y)
        assert s_one == pytest.approx(float(s_vec[i]), abs=1e-9)
        assert d_one == pytest.approx(float(d_vec[i]), abs=1e-9)


# --------------------------------------------------------------------- #
# 3. The offset-regularity contract
# --------------------------------------------------------------------- #
def test_tight_radius_road_is_refused_at_construction():
    """1 - kappa*d below the floor is a bad road spec, not a runtime condition."""
    with pytest.raises(ValueError, match="offset curve is not regular"):
        MergeRoad(n_through=3, lane_width=3.5, drop_at=30.0,
                  segments=[Segment(60.0, radius=12.0)])


def test_default_merge_road_is_comfortably_regular():
    road = MergeRoad()
    d_max = road.d_left_edge + 0.5 * road.lane_width
    worst = 1.0 - road.curve.max_abs_kappa * d_max
    assert worst > 0.9, f"default road is closer to the singularity than intended: {worst:.3f}"


# --------------------------------------------------------------------- #
# 4. Lane-drop semantics
# --------------------------------------------------------------------- #
def test_dropping_lane_ends_and_the_right_edge_steps_left():
    road = MergeRoad(drop_at=260.0, lane_width=3.5)

    assert road.dropping.exists_at(100.0)
    assert not road.dropping.exists_at(300.0)

    # Before the drop the shoulder is at the dropping lane's right edge; after it
    # the road is one lane narrower.
    assert float(road.right_edge_at(100.0)) == pytest.approx(-3.5 - 1.75)
    assert float(road.right_edge_at(300.0)) == pytest.approx(-1.75)

    assert float(road.distance_to_drop(200.0)) == pytest.approx(60.0)
    assert float(road.distance_to_drop(300.0)) < 0.0


def test_lane_lookup_rejects_the_dropped_lane_past_its_end():
    road = MergeRoad(drop_at=260.0)
    assert road.lane_at(-3.5, s=100.0) is road.dropping
    assert road.lane_at(-3.5, s=300.0) is None
    assert road.lane_at(0.0, s=300.0) is road.through[0]
    assert road.lane_at(99.0) is None


def test_drop_past_the_end_of_the_road_is_refused():
    with pytest.raises(ValueError, match="past the end of the road"):
        MergeRoad(drop_at=10_000.0)


# --------------------------------------------------------------------- #
# 5. The speed ceiling the lateral bound implies
# --------------------------------------------------------------------- #
def test_speed_ceiling_matches_the_lateral_validity_bound():
    """v_max = sqrt(a_lat_max / kappa) on a bend we opt into explicitly."""
    a_lat_max = REFERENCE_CAR.a_lat_max

    # R = 450 m is inside the range highway geometry actually uses at these
    # speeds. The default road is straight; curvature is opt-in.
    road = MergeRoad(segments=[Segment(120.0), Segment(180.0, radius=450.0), Segment(200.0)],
                     drop_at=380.0)
    s_arc = 200.0
    kappa = abs(float(road.driven_curvature(s_arc, 0.0)))
    assert kappa > 1e-6

    v_max = float(road.max_speed_at(s_arc, 0.0, a_lat_max))
    assert v_max == pytest.approx(np.sqrt(a_lat_max / kappa), rel=1e-12)

    # A realistic bend does NOT cap the operating range on its own: the ceiling
    # sits above 24 m/s, so what rejects candidates is the lane change, not the
    # road. That is the whole reason the default road is straight.
    assert v_max > 24.0, f"R = 450 m should not cap the speed range: v_max={v_max:.2f}"


def test_the_default_road_is_straight():
    """A lane drop is sited on a straight. Curvature is a parameter, not a default."""
    road = MergeRoad()
    assert road.curve.max_abs_kappa == 0.0
    assert np.isinf(float(road.max_speed_at(10.0, 0.0, REFERENCE_CAR.a_lat_max)))
    assert "straight" in repr(road)
