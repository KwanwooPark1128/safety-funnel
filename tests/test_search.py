"""Cost and selection -- the planner's preferences, as behaviour.

Week 3 (design doc v6.0 Section 3.2). A cost function is only defensible if what
it PREFERS can be stated and checked. These tests do not pin weights or cost
values; they pin the orderings the structure is supposed to produce, so tuning
on the design split can move the numbers without silently reversing a
preference.

The fallback gets its own tests because its rate is a reported pass criterion, and a
fallback that quietly never fires would look like success.
"""
from __future__ import annotations

import numpy as np
import pytest

from src.model.params import REFERENCE_CAR as P
from src.planner.candidates import Candidate, CandidateGrid, make_path, make_speed
from src.planner.cost import (
    URGENCY_CAP,
    CostWeights,
    comfort_term,
    evaluate,
    merge_term,
    speed_term,
    time_term,
)
from src.planner.envelope import Envelope
from src.planner.search import FALLBACK_DECEL, fallback_plan, plan
from src.road import MergeRoad, Segment

ROAD = MergeRoad(segments=[Segment(900.0)], drop_at=260.0)


def sample_at(s0, d0, v0, lane, L=60.0, v_target=None, T=4.0, dt=0.02):
    cand = Candidate(
        path=make_path(ROAD, lane, s0=s0, d0=d0, dd0=0.0, ddd0=0.0, L=L),
        speed=make_speed(s0=s0, v0=v0, acc0=0.0, v_target=v_target or v0, T=T),
    )
    return cand.sample(ROAD, dt=dt, T=T)


# --------------------------------------------------------------------- #
# 1. Each term prefers what it claims to prefer
# --------------------------------------------------------------------- #
def test_merge_term_is_zero_once_out_of_the_dropping_lane():
    out = sample_at(20.0, -3.5, 18.0, ROAD.through[0], L=50.0)
    assert merge_term(out, ROAD) == 0.0


def test_merge_term_grows_as_the_lane_runs_out():
    """Waiting is cheap with room ahead and expensive near the end."""
    early = sample_at(20.0, -3.5, 12.0, ROAD.dropping)
    late = sample_at(200.0, -3.5, 12.0, ROAD.dropping)
    assert merge_term(late, ROAD) > merge_term(early, ROAD)
    assert merge_term(early, ROAD) >= 1.0


def test_merge_term_is_capped_past_the_end():
    past = sample_at(255.0, -3.5, 18.0, ROAD.dropping)
    assert merge_term(past, ROAD) == pytest.approx(URGENCY_CAP)


def test_speed_term_is_zero_at_the_target_and_grows_away_from_it():
    on = sample_at(20.0, 0.0, 20.0, ROAD.through[0], v_target=20.0)
    off = sample_at(20.0, 0.0, 20.0, ROAD.through[0], v_target=14.0)
    assert speed_term(on, 20.0) == pytest.approx(0.0, abs=1e-6)
    assert speed_term(off, 20.0) > speed_term(on, 20.0)


def test_comfort_term_prefers_the_gentler_lane_change():
    brisk = sample_at(20.0, -3.5, 20.0, ROAD.through[0], L=50.0)
    gentle = sample_at(20.0, -3.5, 20.0, ROAD.through[0], L=100.0)
    assert comfort_term(gentle, P.a_lat_max) < comfort_term(brisk, P.a_lat_max)


def test_time_term_prefers_finishing_earlier():
    early = sample_at(20.0, -3.5, 20.0, ROAD.through[0], L=40.0)
    later = sample_at(20.0, -3.5, 20.0, ROAD.through[0], L=80.0)
    assert time_term(early, ROAD) < time_term(later, ROAD)


# --------------------------------------------------------------------- #
# 2. The weighted cost orders candidates the way the design says
# --------------------------------------------------------------------- #
def test_merging_beats_staying_when_the_lane_is_running_out():
    """The whole scenario in one assertion."""
    staying = sample_at(200.0, -3.5, 16.0, ROAD.dropping)
    merging = sample_at(200.0, -3.5, 16.0, ROAD.through[0], L=50.0)

    c_stay = evaluate(staying, ROAD, 16.0, P.a_lat_max)
    c_merge = evaluate(merging, ROAD, 16.0, P.a_lat_max)
    assert c_merge.total < c_stay.total


def test_early_on_a_gentle_merge_beats_a_harsh_one():
    gentle = sample_at(20.0, -3.5, 18.0, ROAD.through[0], L=90.0)
    harsh = sample_at(20.0, -3.5, 18.0, ROAD.through[0], L=45.0)
    assert evaluate(gentle, ROAD, 18.0, P.a_lat_max).total < \
           evaluate(harsh, ROAD, 18.0, P.a_lat_max).total


def test_breakdown_sums_to_the_total_under_its_weights():
    w = CostWeights(merge=3.0, speed=2.0, comfort=1.5, time=0.25)
    sam = sample_at(120.0, -3.5, 18.0, ROAD.through[0])
    c = evaluate(sam, ROAD, 18.0, P.a_lat_max, w)
    assert c.total == pytest.approx(
        w.merge * c.merge + w.speed * c.speed + w.comfort * c.comfort + w.time * c.time)


# --------------------------------------------------------------------- #
# 3. Selection
# --------------------------------------------------------------------- #
def test_plan_returns_a_survivor_and_full_diagnostics():
    p = plan(ROAD, s0=40.0, d0=-3.5, v0=18.0, acc0=0.0, v_ref=18.0)

    assert not p.is_fallback
    d = p.diagnostics
    assert d.n_survivors > 0 and d.n_candidates >= d.n_survivors
    assert d.cost is not None and np.isfinite(d.cost.total)
    assert d.work_units > 0
    assert set(d.as_row()) >= {"n_candidates", "n_survivors", "fallback", "work_units"}


def test_the_chosen_plan_is_the_cheapest_survivor():
    env = Envelope(P, ROAD)
    grid = CandidateGrid()
    p = plan(ROAD, s0=40.0, d0=-3.5, v0=18.0, acc0=0.0, v_ref=18.0,
             envelope=env, grid=grid)

    from src.planner.candidates import generate
    survivors, _ = env.filter([
        c.sample(ROAD, dt=0.02, T=grid.horizon)
        for c in generate(ROAD, s0=40.0, d0=-3.5, v0=18.0, acc0=0.0,
                          v_ref=18.0, grid=grid)
    ])
    best = min(evaluate(s, ROAD, 18.0, P.a_lat_max).total for s in survivors)
    assert p.diagnostics.cost.total == pytest.approx(best)


def test_the_planner_leaves_the_dropping_lane_when_it_can():
    p = plan(ROAD, s0=120.0, d0=-3.5, v0=16.0, acc0=0.0, v_ref=16.0)
    assert p.trajectory.candidate.path.target_lane is ROAD.through[0]


# --------------------------------------------------------------------- #
# 4. Fallback -- its rate is a pass criterion, so it must be observable
# --------------------------------------------------------------------- #
def test_fallback_fires_when_nothing_survives_and_says_so():
    """Past the end of the lane every candidate is off the road."""
    p = plan(ROAD, s0=290.0, d0=-3.5, v0=20.0, acc0=0.0, v_ref=20.0)

    assert p.is_fallback
    assert p.diagnostics.n_survivors == 0
    assert p.diagnostics.cost is None
    assert sum(p.diagnostics.rejections.values()) == p.diagnostics.n_candidates
    assert not p.requires_traffic_emergency_action


def test_fallback_decelerates_and_holds_its_lane():
    fb = fallback_plan(ROAD, s0=200.0, d0=-3.5, v0=18.0, acc0=0.0, horizon=4.0, dt=0.02)

    assert fb.v[-1] < fb.v[0], "the fallback must shed speed"
    assert fb.v[-1] == pytest.approx(max(0.0, 18.0 + FALLBACK_DECEL * 4.0), abs=1e-6)
    assert np.max(np.abs(fb.d - (-3.5))) < 0.5, "it must not wander out of the lane"


def test_fallback_speed_never_goes_negative():
    fb = fallback_plan(ROAD, s0=200.0, d0=-3.5, v0=6.0, acc0=0.0, horizon=4.0, dt=0.02)
    assert fb.v[-1] >= 0.0


def test_a_plan_always_carries_a_trajectory():
    """The tracker downstream must never need a special case."""
    for s0 in (40.0, 200.0, 290.0):
        p = plan(ROAD, s0=s0, d0=-3.5, v0=18.0, acc0=0.0, v_ref=18.0)
        assert p.trajectory is not None and len(p.trajectory.t) > 1


def test_an_unimplemented_search_method_is_refused_loudly():
    with pytest.raises(NotImplementedError, match="week 7"):
        plan(ROAD, s0=40.0, d0=-3.5, v0=18.0, acc0=0.0, v_ref=18.0, method="cem")



# --------------------------------------------------------------------- #
# 5. Under replanning -- the failure a single plan cannot show
# --------------------------------------------------------------------- #
MERGED = 0.3  # |d| below this counts as settled in the through lane


def _drive(carry_lateral_state: bool, n_steps: int = 14):
    """Replan once a second, execute one second, report where the merge finished.

    Returns (s_merged or None, d_final, fell_back).
    """
    s, d, v, dd, ddd = 20.0, -3.5, 18.0, 0.0, 0.0
    s_merged = None
    for _ in range(n_steps):
        p = plan(ROAD, s0=s, d0=d, v0=v, acc0=0.0, v_ref=18.0, dd0=dd, ddd0=ddd)
        tr = p.trajectory
        if p.is_fallback:
            return s_merged, d, True
        i = min(len(tr.t) - 1, int(round(1.0 / (tr.t[1] - tr.t[0]))))
        s, d, v = float(tr.s[i]), float(tr.d[i]), float(tr.v[i])
        if carry_lateral_state:
            dd = float(tr.candidate.path.slope_of(s))
            ddd = float(tr.candidate.path.curvature_rate_of(s))
        if s_merged is None and abs(d) < MERGED:
            s_merged = s
    return s_merged, d, False


def test_replanning_completes_the_merge_when_lateral_state_is_carried():
    """The closed loop MUST hand back the lateral slope, not just the position.

    Every individual plan is a correct quintic that begins with zero lateral
    slope. Replanning from d alone therefore restarts the S-curve each cycle,
    the ego only ever executes the flat opening of one, and it drifts sideways
    at a fraction of the intended rate -- every plan valid, the sequence wrong.
    Nothing about a single call reveals this; it needs plans chained together,
    which is why it is pinned here rather than left for module 7 to rediscover.
    """
    s_merged, d_final, fell_back = _drive(carry_lateral_state=True)

    assert not fell_back
    assert s_merged is not None, f"never settled in the lane; ended at d={d_final:.2f}"
    assert s_merged < 0.6 * ROAD.drop_at, (
        f"merged at s={s_merged:.0f}, uncomfortably close to the end at "
        f"{ROAD.drop_at:.0f}"
    )


def test_dropping_the_lateral_state_visibly_delays_the_merge():
    """The same drive without the carried slope must be clearly worse."""
    s_ok, _, _ = _drive(carry_lateral_state=True)
    s_bad, d_bad, _ = _drive(carry_lateral_state=False)

    if s_bad is None:
        return  # never settled at all -- the failure this test is about
    assert s_bad > s_ok + 50.0, (
        "dropping the derivatives should cost real distance; "
        f"settled at s={s_bad:.0f} against s={s_ok:.0f}"
    )
