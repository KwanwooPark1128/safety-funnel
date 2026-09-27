"""Feasibility envelope -- the discarded dynamics, as constraints.

Week 3 (design doc v6.0 Section 3.2b). Each check is tested by CONSTRUCTING a
trajectory that violates exactly that constraint and nothing else, so a verdict
naming the wrong binding constraint fails here rather than showing up later as
an unexplained fallback rate.

The one thing these tests must not do is pin the peak values to whatever the
code currently produces. Every limit below is derived from params, so a change
to mu or delta_max moves the tests with the vehicle instead of breaking them.
"""
from __future__ import annotations

import numpy as np
import pytest

from src.model.params import REFERENCE_CAR
from src.planner.candidates import Candidate, Sampled, make_path, make_speed
from src.planner.envelope import (
    CURVATURE,
    FRICTION,
    LATERAL_ACCEL,
    ROAD_BOUNDS,
    SPEED_RANGE,
    STEER_RATE,
    Envelope,
    rejection_histogram,
)
from src.road import MergeRoad, Segment

P = REFERENCE_CAR


def synthetic(n=41, T=4.0, **overrides) -> Sampled:
    """A trajectory with every channel at rest, so a test can perturb exactly one."""
    t = np.linspace(0.0, T, n)
    zeros = np.zeros_like(t)
    fields = dict(
        t=t, s=np.linspace(0.0, 80.0, n), d=zeros.copy(), v=np.full_like(t, 20.0),
        a_lon=zeros.copy(), jerk=zeros.copy(), kappa=zeros.copy(),
        kappa_rate=zeros.copy(), a_lat=zeros.copy(), a_lat_rate=zeros.copy(),
        x=np.linspace(0.0, 80.0, n), y=zeros.copy(), psi=zeros.copy(),
        psi_rel=zeros.copy(), candidate=None,
    )
    fields.update({k: np.asarray(v, dtype=float) if np.ndim(v) else np.full_like(t, v)
                   for k, v in overrides.items()})
    return Sampled(**fields)


# --------------------------------------------------------------------- #
# 1. A clean trajectory passes, and the margins mean what they say
# --------------------------------------------------------------------- #
def test_a_trajectory_at_rest_is_feasible_with_full_margin():
    env = Envelope(P)
    v = env.check(synthetic())
    assert v.feasible
    assert all(m > 0.0 for m in v.margins.values())
    assert v.margins[CURVATURE] == pytest.approx(1.0)


def test_margin_is_zero_exactly_on_the_limit():
    """margin = 1 - peak/limit, so sitting on the limit reads 0 and still passes."""
    env = Envelope(P)
    v = env.check(synthetic(kappa=P.kappa_max))
    assert v.margins[CURVATURE] == pytest.approx(0.0, abs=1e-12)
    assert v.feasible, "on the limit is feasible; past it is not"


# --------------------------------------------------------------------- #
# 2. One constraint at a time -- and the verdict must name the right one
# --------------------------------------------------------------------- #
def test_curvature_stop_binds_alone():
    env = Envelope(P)
    # Tight curvature at a crawl: kappa over the stop, but v^2 kappa still small.
    v = env.check(synthetic(kappa=1.2 * P.kappa_max, v=1.0))
    assert not v.feasible and v.binding == CURVATURE


def test_lateral_acceleration_bound_binds_alone():
    env = Envelope(P)
    # Curvature well inside the steering stop, but 20 m/s makes it bite.
    kappa = 1.3 * P.a_lat_max / 20.0**2
    assert kappa < P.kappa_max
    v = env.check(synthetic(kappa=kappa, a_lat=kappa * 20.0**2, v=20.0))
    assert not v.feasible and v.binding == LATERAL_ACCEL


def test_friction_circle_binds_alone():
    env = Envelope(P)
    # Hard braking plus lateral demand inside 0.5*mu*g -- only the circle fails.
    a_lat = 0.9 * P.a_lat_max
    a_lon = -np.sqrt((P.mu * P.g) ** 2 - a_lat**2) - 0.6
    kappa = a_lat / 20.0**2
    v = env.check(synthetic(kappa=kappa, a_lat=a_lat, a_lon=a_lon, v=20.0))
    assert not v.feasible and v.binding == FRICTION


def test_steer_rate_binds_alone():
    env = Envelope(P)
    v = env.check(synthetic(kappa_rate=1.5 * P.kappa_rate_max))
    assert not v.feasible and v.binding == STEER_RATE


def test_reversing_is_rejected():
    env = Envelope(P)
    t = np.linspace(0.0, 4.0, 41)
    v = env.check(synthetic(v=np.linspace(10.0, -2.0, 41)))
    assert not v.feasible and v.binding == SPEED_RANGE


def test_stopping_exactly_is_not_reversing():
    """Regression: a stop profile ending at -1e-16 m/s was rejected as reversing."""
    env = Envelope(P)
    v = env.check(synthetic(v=np.r_[np.linspace(10.0, 0.0, 40), -1e-16]))
    assert v.margins[SPEED_RANGE] > 0.0


def test_overspeed_is_rejected():
    env = Envelope(P)
    v = env.check(synthetic(v=1.1 * P.v_max_abs))
    assert not v.feasible and v.binding == SPEED_RANGE


# --------------------------------------------------------------------- #
# 3. Road bounds -- including the lane drop
# --------------------------------------------------------------------- #
def test_staying_in_a_through_lane_is_on_the_road():
    road = MergeRoad(segments=[Segment(500.0)], drop_at=260.0)
    env = Envelope(P, road)
    v = env.check(synthetic(d=road.through[0].d_center, s=np.linspace(0.0, 80.0, 41)))
    assert v.feasible and v.margins[ROAD_BOUNDS] > 0.0


def test_loitering_in_the_dropping_lane_past_the_drop_is_off_the_road():
    """The deadline the whole scenario is built on, as a constraint violation."""
    road = MergeRoad(segments=[Segment(500.0)], drop_at=260.0)
    env = Envelope(P, road)
    sam = synthetic(d=road.dropping.d_center, s=np.linspace(240.0, 320.0, 41))
    v = env.check(sam)
    assert not v.feasible and v.binding == ROAD_BOUNDS


def test_the_same_lane_is_fine_before_the_drop():
    road = MergeRoad(segments=[Segment(500.0)], drop_at=260.0)
    env = Envelope(P, road)
    sam = synthetic(d=road.dropping.d_center, s=np.linspace(100.0, 200.0, 41))
    assert env.check(sam).feasible


def test_running_off_the_left_edge_is_rejected():
    road = MergeRoad(segments=[Segment(500.0)])
    env = Envelope(P, road)
    v = env.check(synthetic(d=road.d_left_edge + 1.0))
    assert not v.feasible and v.binding == ROAD_BOUNDS


def test_an_aligned_body_reduces_to_its_half_width():
    """psi_rel = 0 must give exactly the point-with-width answer.

    The body model has to be a strict extension of what it replaced, otherwise
    every road-bounds number recorded before it went in becomes incomparable.
    """
    env = Envelope(P, MergeRoad())
    road = MergeRoad()
    d = -3.0
    sam = synthetic(d=d, psi_rel=0.0)
    v = env.check(sam)

    # synthetic() runs s = 0..80 m, all of it before the drop, so the right edge
    # is the dropping lane's outer edge rather than the through-lane one.
    left = road.d_left_edge
    right = float(np.max(road.right_edge_at(sam.s)))
    expected = min(left - (d + 0.5 * P.width), (d - 0.5 * P.width) - right) / road.lane_width
    assert v.margins[ROAD_BOUNDS] == pytest.approx(expected, abs=1e-9)


def test_a_slewed_body_has_less_room_than_an_aligned_one():
    """A 4.5 m car turned across the lane reaches further than its width."""
    env = Envelope(P, MergeRoad())
    aligned = env.check(synthetic(d=-3.0, psi_rel=0.0)).margins[ROAD_BOUNDS]
    slewed = env.check(synthetic(d=-3.0, psi_rel=np.radians(8.3))).margins[ROAD_BOUNDS]
    assert slewed < aligned
    # 0.34 m of extra reach, normalised by a 3.5 m lane
    assert aligned - slewed == pytest.approx(0.34 / 3.5, abs=0.01)


def test_the_body_length_can_reject_a_candidate_a_point_would_pass():
    """The check must be able to bite, or it is decoration.

    It does not bite anywhere in the current scenario -- across 33,635 swept
    candidates the body changed no verdict, because the car is closest to an
    edge where it is NOT slewed and is slewed where it has metres of room. That
    is a property of a wide straight road, not of the check, and it will stop
    holding once the body is checked against other vehicles rather than kerbs.
    So the biting case is constructed here explicitly.
    """
    env = Envelope(P, MergeRoad())
    road = MergeRoad()
    # Right against the road edge, aligned, with 5 cm to spare. s = 0..80 m is
    # before the drop, so the edge here is the dropping lane's.
    edge = float(np.max(road.right_edge_at(synthetic().s)))
    d_edge = edge + 0.5 * P.width + 0.05

    assert env.check(synthetic(d=d_edge, psi_rel=0.0)).margins[ROAD_BOUNDS] > 0.0
    assert env.check(synthetic(d=d_edge, psi_rel=0.3)).margins[ROAD_BOUNDS] < 0.0


def test_road_bounds_are_skipped_when_no_road_is_given():
    env = Envelope(P)
    assert env.check(synthetic(d=999.0)).margins[ROAD_BOUNDS] == 1.0


# --------------------------------------------------------------------- #
# 4. Against real candidates -- the design doc's claim, end to end
# --------------------------------------------------------------------- #
def test_the_fast_short_lane_change_is_rejected_by_the_lateral_bound():
    """3.5 m in ~2 s at 20 m/s: the manoeuvre the design doc says gets filtered.

    This is the executable form of the claim that the envelope rules out evasive
    steering at highway speed. If it ever passes, that argument is dead and the
    report has to change.
    """
    road = MergeRoad(segments=[Segment(500.0)])
    env = Envelope(P, road)
    cand = Candidate(
        path=make_path(road, road.through[0], s0=20.0, d0=-3.5, dd0=0.0, ddd0=0.0, L=40.0),
        speed=make_speed(s0=20.0, v0=20.0, acc0=0.0, v_target=20.0, T=4.0),
    )
    v = env.check(cand.sample(road, dt=0.02))
    assert not v.feasible and v.binding == LATERAL_ACCEL


def test_the_same_change_over_a_longer_distance_is_accepted():
    """The planner is not simply refusing to change lanes -- give it room and it does."""
    road = MergeRoad(segments=[Segment(500.0)])
    env = Envelope(P, road)
    cand = Candidate(
        path=make_path(road, road.through[0], s0=20.0, d0=-3.5, dd0=0.0, ddd0=0.0, L=80.0),
        speed=make_speed(s0=20.0, v0=20.0, acc0=0.0, v_target=20.0, T=4.0),
    )
    assert env.check(cand.sample(road, dt=0.02)).feasible


# --------------------------------------------------------------------- #
# 5. Filtering and the diagnostic histogram
# --------------------------------------------------------------------- #
def test_filter_returns_survivors_and_every_verdict():
    env = Envelope(P)
    good, bad = synthetic(), synthetic(kappa=2.0 * P.kappa_max, v=1.0)
    survivors, verdicts = env.filter([good, bad, good])

    assert len(survivors) == 2
    assert len(verdicts) == 3
    assert [v.feasible for v in verdicts] == [True, False, True]


def test_rejection_histogram_counts_only_the_rejected():
    env = Envelope(P)
    _, verdicts = env.filter([
        synthetic(),
        synthetic(kappa=2.0 * P.kappa_max, v=1.0),
        synthetic(kappa_rate=2.0 * P.kappa_rate_max),
    ])
    hist = rejection_histogram(verdicts)

    assert hist[CURVATURE] == 1
    assert hist[STEER_RATE] == 1
    assert sum(hist.values()) == 2, "feasible candidates must not appear in the histogram"


def test_limits_track_the_vehicle_parameters():
    """A different car gets a different envelope -- no hard-coded numbers."""
    from dataclasses import replace

    slippery = replace(P, mu=0.4)
    env = Envelope(slippery)
    assert env.a_lat_max == pytest.approx(0.5 * 0.4 * P.g)
    assert env.a_total_max == pytest.approx(0.4 * P.g)

    # A trajectory fine on dry tarmac fails on the slippery car.
    kappa = 0.9 * P.a_lat_max / 20.0**2
    sam = synthetic(kappa=kappa, a_lat=kappa * 20.0**2, v=20.0)
    assert Envelope(P).check(sam).feasible
    assert not env.check(sam).feasible
