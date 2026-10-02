from __future__ import annotations

from dataclasses import replace
import json

import numpy as np
import pytest

from src.planner.candidates import Candidate, make_path, make_speed
from src.planner.interactions import check_candidate_clearance
from src.road import MergeRoad
from src.traffic.actors import TrafficActor

ROAD = MergeRoad()


def sample(*, start_d=0.0, dt=0.1, horizon=2.0):
    return Candidate(
        make_path(ROAD, ROAD.through[0], 40.0, start_d, 0.0, 0.0, 30.0),
        make_speed(40.0, 18.0, 0.0, 18.0, horizon),
    ).sample(ROAD, dt=dt, T=horizon)


def check(candidate, actors, **kwargs):
    return check_candidate_clearance(candidate, ROAD, actors,
                                     record_gap_audit=True, **kwargs)


def test_finite_pair_uses_actual_checker_masks_and_counts():
    candidate = sample()
    actors = [TrafficActor("front", 0, 80.0, 18.0, 4.0),
              TrafficActor("rear", 0, 10.0, 18.0, 6.0)]
    verdict = check(candidate, actors, required_clearance_m=2.0)
    audit = verdict.gap_audit
    json.dumps(audit, allow_nan=False)
    assert verdict.accepted
    assert sum(row["sample_check_count"] for row in audit["actor_checks"]) == verdict.checked_samples
    assert sum(row["interval_check_count"] for row in audit["actor_checks"]) == verdict.checked_intervals
    for method, count in (("sample", 21), ("interval", 20)):
        events = [row for row in audit["pair_checks"] if row["method"] == method]
        assert len(events) == 1
        event = events[0]
        assert event["pair_status"] == "finite_pair"
        assert (event["front_actor_id"], event["rear_actor_id"]) == ("front", "rear")
        assert event["minimum_gap_m"] == pytest.approx(65.0)
        assert event["maximum_gap_m"] == pytest.approx(65.0)
        assert event["check_count"] == count
        assert event["rejected_check_count"] == 0


def test_trace_does_not_change_any_checker_verdict_or_work_count():
    candidate = sample(start_d=-3.5)
    actors = [TrafficActor("blocked", 0, 42.0, 18.0, 4.5)]
    traced = check(candidate, actors)
    plain = check_candidate_clearance(candidate, ROAD, actors)
    assert replace(traced, gap_audit=None) == plain
    assert not traced.accepted


def test_departure_lane_rejection_is_not_attributed_to_a_safe_target_pair():
    actors = [TrafficActor("departure", -1, 40.0, 18.0, 4.5),
              TrafficActor("front", 0, 90.0, 18.0, 4.5),
              TrafficActor("rear", 0, 0.0, 18.0, 4.5)]
    verdict = check(sample(start_d=-3.5), actors)
    assert not verdict.accepted
    departure = next(row for row in verdict.gap_audit["actor_checks"]
                     if row["actor_id"] == "departure")
    assert departure["sample_rejection_count"] > 0
    assert verdict.gap_audit["pair_checks"]
    assert all(row["rejected_check_count"] == 0
               for row in verdict.gap_audit["pair_checks"])


def test_interval_only_failure_names_the_checked_pair_and_keeps_bound_semantics():
    actors = [TrafficActor("front", 0, 80.0, 18.0, 4.5),
              TrafficActor("rear", 0, 10.0, 18.0, 4.5)]
    verdict = check(sample(dt=1.0), actors, margin_knots=(
        np.array([0.0, 0.5, 2.0]), np.array([0.0, 100.0, 0.0]), np.zeros(3)
    ))
    assert not verdict.accepted
    rows = verdict.gap_audit["pair_checks"]
    assert all(row["rejected_check_count"] == 0 for row in rows if row["method"] == "sample")
    rejected = [row for row in rows if row["method"] == "interval"
                and row["rejected_check_count"]]
    assert rejected and rejected[0]["pair_status"] == "finite_pair"
    assert rejected[0]["required_at_limit_m"] == 100.0
    assert rejected[0]["value_kind"] == "interval_lower_bound"


def test_crossing_actor_does_not_get_a_false_stable_interval_pair():
    actors = [TrafficActor("crosses_ego", 0, 45.0, 0.0, 4.5),
              TrafficActor("rear", 0, 10.0, 18.0, 4.5)]
    verdict = check(sample(dt=1.0), actors)
    ambiguous = [row for row in verdict.gap_audit["pair_checks"]
                 if row["pair_status"] == "ambiguous_interval_pair"]
    assert ambiguous
    assert ambiguous[0]["front_actor_id"] is None
    assert ambiguous[0]["rear_actor_id"] is None
    assert ambiguous[0]["rejected_check_count"] > 0
    assert sum(row["interval_rejection_count"] for row in verdict.gap_audit["actor_checks"]) == verdict.interval_rejections


def test_one_sided_and_empty_lane_are_not_finite_gap_measurements():
    verdict = check(sample(), [TrafficActor("front", 0, 80.0, 18.0, 4.5)])
    assert all(row["pair_status"] == "one_sided" for row in verdict.gap_audit["pair_checks"])
    assert all(row["minimum_gap_m"] is None for row in verdict.gap_audit["pair_checks"])
    empty = check(sample(), [])
    assert empty.gap_audit["pair_checks"] == []


def test_pair_changes_are_recorded_as_separate_evaluations():
    actors = [TrafficActor("slow_front", 0, 65.0, 5.0, 4.5),
              TrafficActor("far_front", 0, 100.0, 18.0, 4.5),
              TrafficActor("rear", 0, 10.0, 18.0, 4.5)]
    verdict = check(sample(), actors)
    sample_rows = [row for row in verdict.gap_audit["pair_checks"] if row["method"] == "sample"]
    pairs = {(row["front_actor_id"], row["rear_actor_id"]) for row in sample_rows}
    assert ("slow_front", "rear") in pairs
    assert ("far_front", "slow_front") in pairs
