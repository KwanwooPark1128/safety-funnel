"""Conservative checks between planner sample times."""
from __future__ import annotations

import numpy as np
import pytest

from src.planner.candidates import Candidate, make_path, make_speed
from src.planner.interactions import check_candidate_clearance
from src.road import MergeRoad
from src.traffic.actors import TrafficActor


ROAD = MergeRoad()


def _sample(*, s0=40.0, d0=0.0, lane=0, v=20.0, T=1.0,
            transition_m=20.0, slope=0.0):
    candidate = Candidate(
        make_path(ROAD, ROAD.lanes[lane + 1], s0=s0, d0=d0,
                  dd0=slope, ddd0=0.0, L=transition_m),
        make_speed(s0, v, 0.0, v, T),
    )
    return candidate.sample(ROAD, dt=T, T=T)


def _actor(s0, v=20.0, lane=0, length=4.5):
    return TrafficActor("other", lane_index=lane, s0_m=s0,
                        v0_mps=v, length_m=length)


def test_mid_interval_pass_through_is_rejected_despite_safe_endpoints():
    sample = _sample()
    result = check_candidate_clearance(sample, ROAD, [_actor(50.0, v=0.0)])

    assert result.minimum_slack_m is not None and result.minimum_slack_m > 0.0
    assert not result.accepted
    assert result.interval_rejections == 1
    assert result.minimum_interval_slack_lower_bound_m < 0.0
    assert result.limiting_interval_start_s == 0.0
    assert result.limiting_interval_end_s == 1.0


def test_constant_relative_open_gap_remains_accepted():
    sample = _sample()
    result = check_candidate_clearance(
        sample, ROAD, [_actor(50.0)], required_clearance_m=2.0
    )

    assert result.accepted
    assert result.checked_intervals == 1
    assert result.minimum_interval_slack_lower_bound_m > 0.0


def test_profile_end_plateau_cannot_hide_mid_interval_contact():
    candidate = Candidate(
        make_path(ROAD, ROAD.through[0], s0=40.0, d0=0.0,
                  dd0=0.0, ddd0=0.0, L=20.0),
        make_speed(40.0, 22.0, 0.0, 22.0, 1.0),
    )
    sample = candidate.sample(ROAD, dt=1.2, T=1.2)
    result = check_candidate_clearance(sample, ROAD,
                                       [_actor(46.2, v=20.0)])

    assert result.minimum_slack_m is not None and result.minimum_slack_m > 0.0
    assert not result.accepted
    assert result.minimum_interval_slack_lower_bound_m < 0.0


def test_one_sample_cannot_certify_the_whole_candidate_horizon():
    candidate = Candidate(
        make_path(ROAD, ROAD.through[0], s0=40.0, d0=0.0,
                  dd0=0.0, ddd0=0.0, L=20.0),
        make_speed(40.0, 20.0, 0.0, 20.0, 0.1),
    )
    sample = candidate.sample(ROAD, dt=1.0, T=0.1)
    assert len(sample.t) == 1
    with pytest.raises(ValueError, match="covering"):
        check_candidate_clearance(sample, ROAD, [_actor(46.0, v=0.0)])


def test_truncated_sample_grid_cannot_certify_the_whole_candidate_horizon():
    candidate = Candidate(
        make_path(ROAD, ROAD.through[0], s0=40.0, d0=0.0,
                  dd0=0.0, ddd0=0.0, L=20.0),
        make_speed(40.0, 20.0, 0.0, 20.0, 1.0),
    )
    sample = candidate.sample(ROAD, dt=0.5, T=0.5)
    with pytest.raises(ValueError, match="covering"):
        check_candidate_clearance(sample, ROAD, [_actor(50.0, v=0.0)])


def test_internal_margin_knot_controls_interval_acceptance():
    sample = _sample()
    actor = _actor(50.0)
    endpoint_only = check_candidate_clearance(sample, ROAD, [actor])
    with_knot = check_candidate_clearance(
        sample, ROAD, [actor],
        margin_knots=(np.array([0.5]), np.array([10.0]), np.array([0.0])),
    )

    assert endpoint_only.accepted
    assert with_knot.minimum_slack_m > 0.0
    assert not with_knot.accepted
    assert with_knot.interval_rejections == 1


def test_lane_occupancy_can_arise_only_between_samples():
    # A carried quintic can bulge into a neighbouring lane and return while
    # the two sampled endpoints remain in its departure lane.
    sample = _sample(d0=-3.5, lane=-1, slope=0.4)
    actor = _actor(40.0, lane=0)
    result = check_candidate_clearance(sample, ROAD, [actor])

    assert result.checked_samples == 0
    assert result.checked_intervals == 1
    assert not result.accepted
    assert result.limiting_interval_lane_index == 0


def test_dropping_lane_body_straddle_is_checked_after_cog_crossing():
    sample = _sample(s0=262.0, d0=-3.5, lane=-1, v=0.0)
    result = check_candidate_clearance(sample, ROAD,
                                       [_actor(262.0, v=0.0, lane=-1)])

    assert result.checked_samples == 0
    assert result.checked_intervals == 1
    assert not result.accepted


def test_bodies_fully_past_dropping_lane_are_not_checked():
    sample = _sample(s0=270.0, d0=-3.5, lane=-1, v=0.0)
    result = check_candidate_clearance(sample, ROAD,
                                       [_actor(270.0, v=0.0, lane=-1)])

    assert result.checked_samples == 0
    assert result.checked_intervals == 0
    assert result.accepted


def test_cog_asymmetric_front_and_rear_extents_change_interval_result():
    sample = _sample(v=0.0)
    ahead = check_candidate_clearance(sample, ROAD, [_actor(44.5, v=0.0)])
    behind = check_candidate_clearance(sample, ROAD, [_actor(35.5, v=0.0)])

    assert ahead.accepted
    assert ahead.minimum_interval_slack_lower_bound_m > 0.0
    assert not behind.accepted
    assert behind.minimum_interval_slack_lower_bound_m < 0.0
