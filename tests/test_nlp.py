"""Arm D (planner/nlp.py): the kinematic-bicycle NLP, held to the same checks,
the same cost and the same lanes as the grid.

What has to hold for C vs D to compare the model and the search and nothing
else: D's model is the repository's kinematic bicycle, not a copy; what D
hands the loop passes the very Envelope.check and conflicts() a grid candidate
passes; and on the cost they share, D's continuous optimum is never worse than
the grid's best for the same state, since it searches a superset of smooth
lane changes.
"""
from __future__ import annotations

import numpy as np
import pytest

from src.model import KinematicBicycle, KinematicBicycleRates, REFERENCE_CAR as P
from src.planner.candidates import Candidate, CandidateGrid, make_path, make_speed
from src.planner.conflict import Actor, MarginProfile, conflicts
from src.planner.cost import time_term
from src.planner.envelope import Envelope
from src.planner.nlp import NlpPlanner, kinematics, rear_axle_state
from src.planner.search import plan as grid_plan
from src.road import MergeRoad

ROAD = MergeRoad()
START = dict(s0=75.0, d0=ROAD.dropping.d_center, v0=21.0, acc0=0.0, v_ref=24.0)


def test_d_plans_with_the_repository_bicycle_not_a_copy():
    """The first four rates are KinematicBicycle's; acceleration and steering
    integrate jerk and steering rate."""
    rates, base = KinematicBicycleRates(P), KinematicBicycle(P)
    rng = np.random.default_rng(0)
    for _ in range(20):
        x = rng.normal(size=6) * [10, 2, 0.1, 5, 1, 0.1] + [50, 0, 0, 20, 0, 0]
        u = rng.normal(size=2)
        got = np.asarray(rates.f(x, u)).ravel()
        np.testing.assert_allclose(got[:4], np.asarray(base.f(x[:4], x[4:6])).ravel())
        np.testing.assert_allclose(got[4:], u)


def test_the_rear_axle_state_reproduces_the_cog_it_was_built_from():
    for dd0, ddd0 in ((0.0, 0.0), (0.05, 0.002), (-0.08, -0.003)):
        x = rear_axle_state(100.0, -2.0, 22.0, 0.3, dd0, ddd0, P)
        c = kinematics(x, 0.0, P)
        assert c["s"] == pytest.approx(100.0) and c["d"] == pytest.approx(-2.0)
        assert c["V"] == pytest.approx(22.0)
        assert c["course"] == pytest.approx(np.arctan(dd0))


def test_the_time_term_stand_in_equals_the_grids_on_a_quintic():
    """Twice the normalised time away from the target lane is the time a
    quintic lane change takes at constant speed: its offset averages exactly
    half the width. On every grid rung, to the sampling step."""
    lane0, v = ROAD.through[0], 21.0
    for T in CandidateGrid().transition_times:
        c = Candidate(make_path(ROAD, lane0, 60.0, ROAD.dropping.d_center, 0.0, 0.0, v * T),
                      make_speed(60.0, v, 0.0, v, 7.0))
        sam = c.sample(ROAD, dt=0.02, T=7.0)
        away = (lane0.d_center - sam.d) / (lane0.d_center - ROAD.dropping.d_center)
        assert 2.0 * np.trapezoid(away, sam.t) / sam.t[-1] == pytest.approx(time_term(sam, ROAD),
                                                                           abs=0.02 / 7.0)


@pytest.fixture(scope="module")
def free():
    planner = NlpPlanner(node_dt=0.1)
    return planner.plan(ROAD, **START), grid_plan(ROAD, **START)


def test_d_merges_and_passes_the_grids_own_envelope(free):
    d, _ = free
    assert not d.is_fallback
    sam = d.trajectory
    assert sam.candidate.path.target_lane is ROAD.through[0]
    assert sam.d[-1] == pytest.approx(ROAD.through[0].d_center, abs=1e-3)
    assert Envelope(P, ROAD).check(sam).feasible
    assert d.diagnostics.work_units == sum(d.diagnostics.iterations) > 0


def test_on_the_shared_cost_d_is_no_worse_than_the_grid(free):
    d, grid = free
    assert d.diagnostics.cost.total <= grid.diagnostics.cost.total


def test_d_keeps_clear_of_a_slow_car_with_the_arms_margin():
    """10 m/s slower in the gap the ego is heading for: D's chosen trajectory
    passes the same conflict check, margin included, as any grid candidate."""
    slow = (Actor(1, 0, 95.0, 15.0, 4.5, 1.8),)
    m = MarginProfile(tau=(0.0, 7.0), lon=(0.5, 5.0), lat=(0.2, 0.2))
    d = NlpPlanner(node_dt=0.1).plan(ROAD, **START, actors=slow, margin=m)
    grid = grid_plan(ROAD, **START, actors=slow, margin=m)
    assert not d.is_fallback
    assert conflicts(d.trajectory, slow, ROAD, P, m) == []
    # Staying in the ending lane never meets the lane-0 car, so only the
    # lane-change option carries it: traffic work counts per option.
    assert 0 < d.diagnostics.traffic_work < d.diagnostics.work_units * len(slow)
    assert d.diagnostics.cost.total <= grid.diagnostics.cost.total


def test_d_falls_back_as_declared_when_nothing_survives():
    """26 m/s, 2 m before the lane ends: no lane change fits, and braking at
    the friction limit cannot stop it in time -- that option is not even
    handed to IPOPT, which cannot prove it and would run to its limit."""
    d = NlpPlanner(node_dt=0.1).plan(ROAD, s0=258.0, d0=ROAD.dropping.d_center, v0=26.0,
                                     acc0=0.0, v_ref=26.0)
    assert d.is_fallback and d.diagnostics.n_survivors == 0
    assert d.diagnostics.rejections["road_bounds"] == 1         # staying: skipped
    assert len(d.diagnostics.iterations) == 1                    # lane 0: solved, failed


def test_d_seeds_each_lane_with_its_last_solution():
    """Planned again from the same state, the seed is the last solution."""
    planner = NlpPlanner(node_dt=0.1)
    planner.plan(ROAD, **START)
    lane0 = ROAD.through[0]
    nodes, _, _ = planner.previous[lane0.index]
    x0 = rear_axle_state(START["s0"], START["d0"], START["v0"], 0.0, 0.0, 0.0, P)
    n = nodes.shape[0] - 1
    seed = planner._guess(lane0, x0, n, 7.0 / n, P)
    np.testing.assert_allclose(seed[:6 * (n + 1)].reshape(n + 1, 6), nodes, atol=1e-6)
