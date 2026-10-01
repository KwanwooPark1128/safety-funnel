from __future__ import annotations

import numpy as np
import pytest

from src.model.params import REFERENCE_CAR as P
from src.planner.candidates import Candidate, make_path, make_speed
from src.planner.interactions import check_candidate_clearance
from src.planner.search import plan
from src.road import MergeRoad
from src.traffic.actors import TrafficActor

ROAD = MergeRoad()


def _merge_sample():
    candidate = Candidate(
        path=make_path(ROAD, ROAD.through[0], s0=40.0, d0=-3.5,
                       dd0=0.0, ddd0=0.0, L=60.0),
        speed=make_speed(40.0, 18.0, 0.0, 18.0, 4.0),
    )
    return candidate.sample(ROAD, dt=0.1, T=4.0)


def test_traffic_actor_uses_constant_velocity_at_requested_times():
    actor = TrafficActor("target-lane-1", lane_index=0, s0_m=20.0,
                         v0_mps=10.0, length_m=4.7)

    np.testing.assert_allclose(actor.predict_s([0.0, 1.0, 2.0]), [20.0, 30.0, 40.0])


@pytest.mark.parametrize(
    "kwargs",
    [
        {"actor_id": "", "lane_index": 0, "s0_m": 0.0, "v0_mps": 1.0, "length_m": 4.0},
        {"actor_id": "v", "lane_index": 0, "s0_m": np.nan, "v0_mps": 1.0, "length_m": 4.0},
        {"actor_id": "v", "lane_index": 0, "s0_m": 0.0, "v0_mps": -1.0, "length_m": 4.0},
        {"actor_id": "v", "lane_index": 0, "s0_m": 0.0, "v0_mps": 1.0, "length_m": 0.0},
    ],
)
def test_traffic_actor_rejects_invalid_state(kwargs):
    with pytest.raises(ValueError):
        TrafficActor(**kwargs)


def test_clearance_ignores_an_actor_in_another_lane():
    verdict = check_candidate_clearance(
        _merge_sample(), ROAD,
        [TrafficActor("other-lane", lane_index=1, s0_m=40.0,
                      v0_mps=18.0, length_m=4.5)],
        required_clearance_m=0.0,
    )

    assert verdict.accepted
    assert verdict.minimum_clearance_m is None
    assert verdict.checked_samples == 0


def test_same_lane_actor_with_matching_motion_is_rejected_on_lane_overlap():
    sample = _merge_sample()
    verdict = check_candidate_clearance(
        sample, ROAD,
        [TrafficActor("same-speed", lane_index=0, s0_m=40.0,
                      v0_mps=18.0, length_m=4.5)],
        required_clearance_m=0.0,
    )

    assert not verdict.accepted
    assert verdict.limiting_actor_id == "same-speed"
    assert verdict.checked_samples > 0
    assert verdict.minimum_clearance_m is not None
    assert verdict.minimum_clearance_m < 0.0


def test_departure_lane_actor_is_checked_during_a_lane_change():
    verdict = check_candidate_clearance(
        _merge_sample(), ROAD,
        [TrafficActor("departure-lane", lane_index=-1, s0_m=40.0,
                      v0_mps=18.0, length_m=4.5)],
        required_clearance_m=0.0,
    )

    assert not verdict.accepted
    assert verdict.limiting_actor_id == "departure-lane"
    assert verdict.checked_samples > 0


def test_lateral_margin_expands_when_an_actor_lane_is_considered_occupied():
    sample = _merge_sample()
    actor = TrafficActor("target-lane", lane_index=0, s0_m=200.0,
                         v0_mps=18.0, length_m=4.5)

    geometric = check_candidate_clearance(
        sample, ROAD, [actor], required_clearance_m=0.0, lateral_margin_m=0.0
    )
    inflated = check_candidate_clearance(
        sample, ROAD, [actor], required_clearance_m=0.0, lateral_margin_m=1.0
    )

    assert inflated.checked_samples > geometric.checked_samples


def test_actor_lane_must_exist_on_the_road():
    with pytest.raises(ValueError, match="not on this road"):
        check_candidate_clearance(
            _merge_sample(), ROAD,
            [TrafficActor("bad-lane", lane_index=99, s0_m=40.0,
                          v0_mps=18.0, length_m=4.5)],
        )


def test_actor_ids_must_be_unique_within_one_snapshot():
    with pytest.raises(ValueError, match="unique"):
        check_candidate_clearance(
            _merge_sample(), ROAD,
            [
                TrafficActor("duplicate", lane_index=0, s0_m=40.0,
                             v0_mps=18.0, length_m=4.5),
                TrafficActor("duplicate", lane_index=-1, s0_m=60.0,
                             v0_mps=18.0, length_m=4.5),
            ],
        )


def test_lateral_margin_validation_names_the_lateral_input():
    with pytest.raises(ValueError, match="lateral_margin_m"):
        check_candidate_clearance(
            _merge_sample(), ROAD, [], lateral_margin_m=-1.0
        )


def test_limiting_sample_is_selected_by_margin_slack_not_raw_clearance():
    sample = _merge_sample()
    required = np.linspace(0.0, 20.0, len(sample.t))
    verdict = check_candidate_clearance(
        sample, ROAD,
        [TrafficActor("leader", lane_index=0, s0_m=60.0,
                      v0_mps=18.0, length_m=4.5)],
        required_clearance_m=required,
    )

    assert verdict.limiting_actor_id == "leader"
    assert verdict.limiting_lane_index == 0
    assert verdict.limiting_time_s == pytest.approx(float(sample.t[-1]))
    assert verdict.required_at_limit_m == pytest.approx(20.0)
    assert verdict.clearance_at_limit_m is not None
    assert verdict.minimum_slack_m is not None
    assert verdict.minimum_slack_m == pytest.approx(
        verdict.clearance_at_limit_m - verdict.required_at_limit_m
    )
    assert verdict.minimum_slack_m < 0.0


def test_margin_changes_acceptance_without_changing_predicted_trajectory():
    sample = _merge_sample()
    actor = TrafficActor("leader", lane_index=0, s0_m=60.0,
                         v0_mps=18.0, length_m=4.5)

    no_added_margin = check_candidate_clearance(
        sample, ROAD, [actor], required_clearance_m=0.0
    )
    large_margin = check_candidate_clearance(
        sample, ROAD, [actor], required_clearance_m=16.0
    )

    assert no_added_margin.accepted
    assert not large_margin.accepted
    assert no_added_margin.minimum_clearance_m == pytest.approx(
        large_margin.minimum_clearance_m
    )


def test_planner_reports_gap_rejections_and_unsafe_fallback():
    actors = [
        TrafficActor(f"lane-{lane}", lane_index=lane, s0_m=40.0,
                     v0_mps=18.0, length_m=4.5)
        for lane in (-1, 0, 1)
    ]

    result = plan(
        ROAD, s0=40.0, d0=0.0, v0=18.0, acc0=0.0, v_ref=18.0,
        traffic=actors,
    )

    assert result.is_fallback
    assert result.diagnostics.gap_rejections > 0
    assert result.diagnostics.fallback_gap_safe is False
    assert result.requires_traffic_emergency_action
    assert result.diagnostics.traffic_emergency_required
    assert result.diagnostics.minimum_predicted_slack_m is not None
    assert result.diagnostics.limiting_actor_id is not None
    assert result.diagnostics.rejections["gap_clearance"] == result.diagnostics.gap_rejections
    rows = result.diagnostics.as_row()
    events = rows["gap_candidate_events"]
    assert len(events) + rows["gap_not_evaluated_count"] == rows["n_candidates"]
    assert sum(not event["accepted"] for event in events) == rows["gap_rejections"]
    assert rows["selected_gap_candidate_index"] == "fallback"
    assert all(event["reason"] != "accepted" for event in events if not event["accepted"])
    assert any(event["limiting_actor_id"] or event["limiting_interval_actor_id"]
               for event in events if not event["accepted"])
    assert all("predicted_entry_pair" in event for event in events)
    assert all(event["predicted_entry_pair"]["status"] in (
        "finite_pair", "one_sided", "no_sampled_target_lane_entry"
    ) for event in events)


def test_gap_candidate_pair_telemetry_can_be_disabled_without_changing_verdict():
    actors = [TrafficActor("target", lane_index=0, s0_m=40.0,
                           v0_mps=18.0, length_m=4.5)]
    common = dict(road=ROAD, s0=40.0, d0=-3.5, v0=18.0,
                  acc0=0.0, v_ref=18.0, traffic=actors)
    traced = plan(**common)
    untraced = plan(**common, record_gap_candidate_events=False)
    assert traced.diagnostics.gap_candidate_events
    assert untraced.diagnostics.gap_candidate_events == ()
    assert traced.diagnostics.gap_rejections == untraced.diagnostics.gap_rejections
    assert traced.is_fallback == untraced.is_fallback
    assert traced.trajectory.candidate.path.target_lane.index == (
        untraced.trajectory.candidate.path.target_lane.index
    )


def test_planner_avoids_an_occupied_target_lane_when_a_safe_lane_remains():
    common = dict(road=ROAD, s0=40.0, d0=-3.5, v0=18.0, acc0=0.0, v_ref=18.0)
    open_plan = plan(**common)
    blocked_plan = plan(
        **common,
        traffic=[TrafficActor("target-lane-vehicle", lane_index=0, s0_m=40.0,
                              v0_mps=18.0, length_m=4.5)],
    )

    assert open_plan.trajectory.candidate.path.target_lane.index == 0
    assert not blocked_plan.is_fallback
    assert blocked_plan.trajectory.candidate.path.target_lane.index == -1
    assert blocked_plan.diagnostics.gap_rejections > 0
    selected_index = blocked_plan.diagnostics.selected_gap_candidate_index
    assert isinstance(selected_index, int)
    selected = next(event for event in blocked_plan.diagnostics.gap_candidate_events
                    if event["candidate_index"] == selected_index)
    assert selected["accepted"] is True
