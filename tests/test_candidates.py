"""Candidate generation -- the closed forms the cheap planner is built on.

Week 3 (design doc v6.0 Section 3.2a). These are polynomials with prescribed
boundary conditions, so every property here is checkable against the definition
rather than against a previous run. If a boundary condition silently stops
holding, every trajectory the planner emits is subtly wrong and the closed-loop
plots still look plausible -- exactly the failure the lecture warns AI-written
code will not notice.
"""
from __future__ import annotations

import numpy as np
import pytest

from src.model.params import REFERENCE_CAR
from src.planner.candidates import (
    Candidate,
    CandidateGrid,
    generate,
    lateral_quintic,
    longitudinal_quartic,
    make_path,
    make_speed,
    _poly,
)
from src.road import MergeRoad, ReferenceCurve, Segment


# --------------------------------------------------------------------- #
# 1. Boundary conditions -- the entire contract of the closed forms
# --------------------------------------------------------------------- #
@pytest.mark.parametrize("d0,dd0,ddd0,d_f,L", [
    (0.0, 0.0, 0.0, 3.5, 60.0),
    (-3.5, 0.02, 0.0, 0.0, 40.0),
    (1.2, -0.03, 0.005, -3.5, 80.0),
])
def test_lateral_quintic_hits_both_ends(d0, dd0, ddd0, d_f, L):
    c = lateral_quintic(d0, dd0, ddd0, d_f, L)

    assert _poly(c, 0.0) == pytest.approx(d0, abs=1e-12)
    assert _poly(c, 0.0, 1) == pytest.approx(dd0, abs=1e-12)
    assert _poly(c, 0.0, 2) == pytest.approx(ddd0, abs=1e-12)

    assert _poly(c, L) == pytest.approx(d_f, abs=1e-9)
    assert _poly(c, L, 1) == pytest.approx(0.0, abs=1e-11)
    assert _poly(c, L, 2) == pytest.approx(0.0, abs=1e-12)


@pytest.mark.parametrize("v0,acc0,v_f,T", [
    (20.0, 0.0, 16.0, 4.0),
    (8.0, 1.5, 20.0, 4.0),
    (18.0, -2.0, 0.0, 4.0),
])
def test_longitudinal_quartic_hits_both_ends(v0, acc0, v_f, T):
    c = longitudinal_quartic(v0, acc0, v_f, T)

    assert _poly(c, 0.0) == pytest.approx(0.0, abs=1e-12)
    assert _poly(c, 0.0, 1) == pytest.approx(v0, abs=1e-12)
    assert _poly(c, 0.0, 2) == pytest.approx(acc0, abs=1e-12)

    assert _poly(c, T, 1) == pytest.approx(v_f, abs=1e-9)
    assert _poly(c, T, 2) == pytest.approx(0.0, abs=1e-10)


def test_zero_length_transition_is_refused():
    with pytest.raises(ValueError, match="transition length must be positive"):
        lateral_quintic(0.0, 0.0, 0.0, 3.5, 0.0)
    with pytest.raises(ValueError, match="horizon must be positive"):
        longitudinal_quartic(20.0, 0.0, 18.0, 0.0)


def test_peak_lateral_acceleration_matches_the_min_jerk_closed_form():
    """A rest-to-rest quintic has peak |d''| = 10/sqrt(3)/... -- check the known 5.7735 dd/L^2.

    This is the number the design doc uses to argue that a 3.5 m lane change in
    2 s at highway speed would violate the 0.5*mu*g bound. If it drifts, that
    argument stops being true.
    """
    dd, L = 3.5, 1.0
    c = lateral_quintic(0.0, 0.0, 0.0, dd, L)
    u = np.linspace(0.0, L, 20001)
    peak = np.max(np.abs(_poly(c, u, 2)))
    assert peak == pytest.approx(5.7735 * dd / L**2, rel=1e-4)


# --------------------------------------------------------------------- #
# 2. Path curvature -- must collapse to the offset-curve formula
# --------------------------------------------------------------------- #
def test_flat_path_curvature_equals_the_offset_curve_formula():
    """With d' = d'' = 0 the composed formula must give kappa_r / (1 - kappa_r d)."""
    road = MergeRoad()
    lane = road.through[1]
    # A transition that finished long ago: sample past s0 + L.
    path = make_path(road, lane, s0=0.0, d0=lane.d_center, dd0=0.0, ddd0=0.0, L=40.0)

    s = np.linspace(150.0, 250.0, 51)  # inside the arc, past the transition
    got = path.curvature(s, road)
    want = road.driven_curvature(s, lane.d_center)
    assert np.allclose(got, want, rtol=1e-12, atol=1e-14)


def test_lane_change_adds_curvature_on_a_straight():
    """On a straight road the driven curvature is purely the lateral profile."""
    road = MergeRoad(segments=[Segment(400.0)])
    path = make_path(road, road.through[0], s0=10.0, d0=-3.5, dd0=0.0, ddd0=0.0, L=60.0)

    s = np.linspace(10.0, 70.0, 601)
    kappa = path.curvature(s, road)
    dd = path.slope_of(s)
    ddd = path.curvature_rate_of(s)
    want = ddd / (1.0 + dd**2) ** 1.5  # sigma = 1 when kappa_r = 0
    assert np.allclose(kappa, want, rtol=1e-12, atol=1e-14)
    assert np.max(np.abs(kappa)) > 0.0


def test_path_is_held_after_the_transition_completes():
    road = MergeRoad(segments=[Segment(400.0)])
    path = make_path(road, road.through[0], s0=10.0, d0=-3.5, dd0=0.0, ddd0=0.0, L=60.0)

    assert float(path.d_of(200.0)) == pytest.approx(road.through[0].d_center, abs=1e-9)
    assert float(path.slope_of(200.0)) == pytest.approx(0.0, abs=1e-12)
    assert float(path.curvature_rate_of(200.0)) == pytest.approx(0.0, abs=1e-12)
    assert path.s_complete == pytest.approx(70.0)


# --------------------------------------------------------------------- #
# 3. Sampling
# --------------------------------------------------------------------- #
def test_sampled_trajectory_is_self_consistent():
    road = MergeRoad(segments=[Segment(500.0)])
    cand = Candidate(
        path=make_path(road, road.through[0], s0=20.0, d0=-3.5, dd0=0.0, ddd0=0.0, L=60.0),
        speed=make_speed(s0=20.0, v0=18.0, acc0=0.0, v_target=20.0, T=4.0),
    )
    sam = cand.sample(road, dt=0.02)

    # Speed is ds/dt of the sampled arc length.
    assert np.allclose(np.gradient(sam.s, sam.t), sam.v, rtol=1e-3, atol=1e-3)
    # Lateral acceleration is v^2 kappa by definition.
    assert np.allclose(sam.a_lat, sam.v**2 * sam.kappa, rtol=1e-12, atol=1e-14)
    # Global position agrees with the (s, d) chart it came from.
    x, y = road.to_global(sam.s, sam.d)
    assert np.allclose(sam.x, x) and np.allclose(sam.y, y)
    # A 3.5 m change over 60 m at 18-20 m/s is a gentle manoeuvre.
    assert sam.peak_a_lat < 3.92, f"unexpectedly aggressive: {sam.peak_a_lat:.2f} m/s^2"


def test_a_short_fast_lane_change_exceeds_the_validity_bound():
    """The argument the design doc makes, as an executable check.

    3.5 m in ~2 s at 20 m/s demands more lateral acceleration than the 0.5*mu*g
    kinematic-validity rule allows. If this ever passes the bound, the claim that
    the envelope filter rules out evasive steering is no longer true.
    """
    road = MergeRoad(segments=[Segment(500.0)])
    L = 40.0  # ~2 s at 20 m/s
    cand = Candidate(
        path=make_path(road, road.through[0], s0=20.0, d0=-3.5, dd0=0.0, ddd0=0.0, L=L),
        speed=make_speed(s0=20.0, v0=20.0, acc0=0.0, v_target=20.0, T=4.0),
    )
    sam = cand.sample(road, dt=0.01)
    assert sam.peak_a_lat > 3.92


# --------------------------------------------------------------------- #
# 4. Generation -- availability is a road question
# --------------------------------------------------------------------- #
def test_generator_offers_only_the_current_lane_and_its_neighbours():
    """A lane change is a one-lane primitive -- no jumping across a lane."""
    road = MergeRoad()
    grid = CandidateGrid(transition_times=(2.5, 3.5), speed_offsets=(-2.0, 0.0),
                         include_stop=False)
    cands = generate(road, s0=20.0, d0=-3.5, v0=18.0, acc0=0.0, v_ref=20.0, grid=grid)

    # From the dropping lane (index -1) only itself and lane 0 are reachable.
    assert {c.path.target_lane.index for c in cands} == {-1, 0}
    assert len(cands) == 2 * 2 * 2

    # Lanes 1 and 2 exist on this road but must not be offered: reaching them
    # means crossing lane 0 first.
    assert {lane.index for lane in road.through} == {0, 1, 2}


def test_neighbours_move_with_the_ego():
    """Once in lane 0, lane 1 becomes reachable and the dropping lane still is."""
    road = MergeRoad()
    grid = CandidateGrid(transition_times=(3.5,), speed_offsets=(0.0,), include_stop=False)
    cands = generate(road, s0=20.0, d0=0.0, v0=18.0, acc0=0.0, v_ref=20.0, grid=grid)
    assert {c.path.target_lane.index for c in cands} == {-1, 0, 1}


def test_a_two_lane_jump_is_never_offered_from_anywhere():
    road = MergeRoad()
    for d0 in (-3.5, 0.0, 3.5, 7.0):
        cands = generate(road, s0=20.0, d0=d0, v0=18.0, acc0=0.0, v_ref=20.0)
        here = min(road.lanes, key=lambda lane: abs(lane.d_center - d0))
        for c in cands:
            assert abs(c.path.target_lane.index - here.index) <= 1, (
                f"from d={d0} the planner offered lane {c.path.target_lane.index}"
            )


def test_generator_drops_a_lane_change_that_would_finish_past_the_drop():
    """Leaving the dropping lane must complete while that lane still exists."""
    road = MergeRoad(drop_at=260.0)
    grid = CandidateGrid(transition_times=(2.5, 5.0), speed_offsets=(0.0,),
                         include_stop=False)

    # At s = 200 the 80 m transition would end at 280 > 260, so it is not offered
    # for any through lane -- but staying in the dropping lane still is.
    cands = generate(road, s0=200.0, d0=-3.5, v0=18.0, acc0=0.0, v_ref=20.0, grid=grid)
    for c in cands:
        if c.path.target_lane is not road.dropping:
            assert c.path.s_complete <= road.drop_at


def test_generator_does_not_offer_a_lane_that_has_ended():
    road = MergeRoad(drop_at=260.0)
    cands = generate(road, s0=300.0, d0=0.0, v0=18.0, acc0=0.0, v_ref=20.0)
    assert all(c.path.target_lane is not road.dropping for c in cands)


def test_stop_candidate_is_included_when_asked():
    road = MergeRoad()
    grid = CandidateGrid(transition_times=(3.5,), speed_offsets=(0.0,), include_stop=True)
    cands = generate(road, s0=20.0, d0=-3.5, v0=18.0, acc0=0.0, v_ref=20.0, grid=grid)
    assert any(c.speed.v_target == 0.0 for c in cands)


# --------------------------------------------------------------------- #
# 5. The grid is in TIME, and that is what makes it speed-independent
# --------------------------------------------------------------------- #
def test_a_duration_grid_costs_the_same_lateral_acceleration_at_every_speed():
    """a_lat = 5.7735 * dd / T^2 once L = v*T -- the speed cancels.

    This is the property that makes the grid mean the same thing at 8 m/s and at
    24 m/s. A distance grid does not have it: the same 40 m is a relaxed change
    at walking pace and an impossible one on the motorway.
    """
    road = MergeRoad(segments=[Segment(900.0)])
    grid = CandidateGrid()
    T = grid.transition_times[0]

    peaks = []
    for v in (8.0, 14.0, 20.0, 24.0):
        L = grid.lengths_at(v)[0]
        assert L == pytest.approx(v * T)
        cand = Candidate(
            path=make_path(road, road.through[0], s0=20.0, d0=-3.5, dd0=0.0, ddd0=0.0, L=L),
            speed=make_speed(s0=20.0, v0=v, acc0=0.0, v_target=v, T=6.0),
        )
        peaks.append(cand.sample(road, dt=0.01).peak_a_lat)

    # Not exactly constant: the cancellation is exact for the d'' term, but the
    # composed curvature divides by (1 + d'^2)^1.5, and a slower car gets a
    # shorter L and therefore a larger d'. The residual spread is a few percent
    # and always in the safe direction (slower = slightly less demanding).
    assert max(peaks) - min(peaks) < 0.10, f"should be near speed-independent, got {peaks}"
    ideal = 5.7735 * 3.5 / T**2
    assert all(p == pytest.approx(ideal, rel=0.05) for p in peaks)
    assert peaks == sorted(peaks), "the d' correction should grow with speed, not shrink"


def test_every_rung_of_the_default_grid_is_feasible():
    """No rung may be dead. A distance grid wasted a third of the budget at speed."""
    road = MergeRoad(segments=[Segment(900.0)])
    env_limit = REFERENCE_CAR.a_lat_max
    grid = CandidateGrid()

    for v in (8.0, 16.0, 24.0):
        for L in grid.lengths_at(v):
            cand = Candidate(
                path=make_path(road, road.through[0], s0=20.0, d0=-3.5, dd0=0.0, ddd0=0.0, L=L),
                speed=make_speed(s0=20.0, v0=v, acc0=0.0, v_target=v, T=6.0),
            )
            peak = cand.sample(road, dt=0.01).peak_a_lat
            assert peak <= env_limit, (
                f"rung L={L:.1f} m at v={v} m/s is dead on arrival: "
                f"{peak:.2f} > {env_limit:.2f}"
            )


def test_the_speed_floor_keeps_the_quintic_well_posed():
    """At a crawl, L = v*T would collapse; the floor stops that."""
    grid = CandidateGrid()
    assert grid.lengths_at(0.0) == grid.lengths_at(grid.v_floor)
    assert min(grid.lengths_at(0.0)) > 0.0


def test_a_path_resumed_mid_lane_change_starts_with_its_own_slope_and_curvature():
    """Regression: the first sample used to report zero slope and curvature.

    Harmless from rest, wrong for a resumed lane change -- the envelope then saw
    a curvature step at t = 0 and rejected, on steering rate, the same curve it
    had accepted one cycle earlier.
    """
    road = MergeRoad(segments=[Segment(900.0)])
    full = make_path(road, road.through[0], s0=20.0, d0=-3.5, dd0=0.0, ddd0=0.0, L=50.0)
    s_mid = 30.0
    rest = make_path(road, road.through[0], s0=s_mid, d0=float(full.d_of(s_mid)),
                     dd0=float(full.slope_of(s_mid)), ddd0=float(full.curvature_rate_of(s_mid)),
                     L=20.0 + 50.0 - s_mid)
    s = np.linspace(s_mid, 70.0, 81)
    np.testing.assert_allclose(rest.d_of(s), full.d_of(s), atol=1e-9)
    np.testing.assert_allclose(rest.slope_of(s), full.slope_of(s), atol=1e-9)
    np.testing.assert_allclose(rest.curvature_rate_of(s), full.curvature_rate_of(s), atol=1e-9)
