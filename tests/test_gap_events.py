"""Known-answer CV target-lane entry gap descriptions for Stage 6."""
from __future__ import annotations

import json

import numpy as np
import pytest

from src.model.frames import longitudinal_extents
from src.model.params import REFERENCE_CAR
from src.planner.candidates import Candidate, make_path, make_speed
from src.planner.gap_events import candidate_target_lane_gap
from src.road import MergeRoad
from src.traffic.actors import TrafficActor


ROAD = MergeRoad()


def _sample(*, target_index: int = 0, s0: float = 40.0,
            d0: float = -3.5, length: float = 20.0,
            horizon: float = 4.0, dt: float = 0.25):
    lane = next(lane for lane in ROAD.lanes if lane.index == target_index)
    candidate = Candidate(
        path=make_path(ROAD, lane, s0=s0, d0=d0,
                       dd0=0.0, ddd0=0.0, L=length),
        speed=make_speed(s0, 10.0, 0.0, 10.0, 4.0),
    )
    return candidate.sample(ROAD, dt=dt, T=horizon)


def test_finite_pair_uses_cv_at_first_entry_and_directional_cog_extents():
    sampled = _sample()
    actors = (
        TrafficActor("rear", 0, 20.0, 10.0, 4.0),
        TrafficActor("lead", 0, 70.0, 10.0, 4.0),
        TrafficActor("other-lane", 1, 49.0, 10.0, 4.0),
    )
    row = candidate_target_lane_gap(sampled, ROAD, actors)

    # Quintic halfway point is d=-1.75 at s=50: the target-lane boundary.
    assert row["entry_time_s"] == pytest.approx(1.0, abs=1e-9)
    assert row["entry_ego_s_m"] == pytest.approx(50.0)
    assert row["target_lane_index"] == 0
    assert (row["rear_actor_id"], row["front_actor_id"]) == ("rear", "lead")
    psi_rel = np.arctan2(sampled.candidate.path.slope_of(50.0), 1.0)
    fore, aft = longitudinal_extents(psi_rel, REFERENCE_CAR)
    assert row["front_clearance_m"] == pytest.approx(80.0 - 2.0 - 50.0 - fore)
    assert row["rear_clearance_m"] == pytest.approx(50.0 - aft - 30.0 - 2.0)
    assert row["pair_gap_m"] == pytest.approx(46.0)
    assert row["status"] == "finite_pair" and row["one_sided_reason"] is None
    json.dumps(row, allow_nan=False)


def test_initial_same_lane_reports_time_zero_and_one_sided_bounds():
    row = candidate_target_lane_gap(
        _sample(d0=0.0), ROAD,
        (TrafficActor("lead", 0, 55.0, 0.0, 4.0),),
    )
    assert row["entry_time_s"] == 0.0
    assert row["entry_ego_s_m"] == pytest.approx(40.0)
    assert row["front_actor_id"] == "lead"
    assert row["front_clearance_m"] == pytest.approx(55.0 - 2.0 - 40.0 - 2.1)
    assert row["rear_actor_id"] is None and row["rear_clearance_m"] is None
    assert row["pair_gap_m"] is None
    assert row["status"] == "one_sided"
    assert row["one_sided_reason"] == "no_rear_actor"


def test_no_target_lane_actors_is_distinct_from_an_infinite_gap():
    row = candidate_target_lane_gap(_sample(), ROAD, ())
    assert row["status"] == "one_sided"
    assert row["one_sided_reason"] == "no_target_lane_actors"
    assert row["front_clearance_m"] is None
    assert row["rear_clearance_m"] is None
    assert row["pair_gap_m"] is None
    json.dumps(row, allow_nan=False)


def test_no_crossing_within_horizon_has_no_entry_or_fabricated_pair():
    row = candidate_target_lane_gap(
        _sample(length=60.0, horizon=1.0), ROAD,
        (TrafficActor("lead", 0, 55.0, 0.0, 4.0),),
    )
    assert row["status"] == "no_sampled_target_lane_entry"
    assert row["entry_time_s"] is None
    assert row["front_actor_id"] is None
    assert row["pair_gap_m"] is None


def test_pair_is_reselected_by_predicted_position_when_nearest_front_swaps():
    # At planning time 'close' is nearest; by t=1 s 'far' is nearest.
    actors = (
        TrafficActor("close", 0, 55.0, 20.0, 4.0),
        TrafficActor("far", 0, 65.0, 0.0, 4.0),
        TrafficActor("rear", 0, 20.0, 10.0, 4.0),
    )
    row = candidate_target_lane_gap(_sample(), ROAD, actors)
    assert row["front_actor_id"] == "far"
    assert row["rear_actor_id"] == "rear"
    assert row["pair_gap_m"] == pytest.approx((65.0 - 2.0) - (30.0 + 2.0))


def test_front_and_rear_can_exchange_sides_before_entry():
    # The CV model may reorder actors relative to ego during the approach.
    # The entry pair must reflect t=1 s, not the observed t=0 ordering.
    row = candidate_target_lane_gap(
        _sample(), ROAD,
        (TrafficActor("initially_rear", 0, 35.0, 20.0, 4.0),
         TrafficActor("initially_front", 0, 45.0, 0.0, 4.0)),
    )
    assert row["front_actor_id"] == "initially_rear"
    assert row["rear_actor_id"] == "initially_front"
    assert row["pair_gap_m"] == pytest.approx((55.0 - 2.0) - (45.0 + 2.0))


def test_actor_predicted_past_dropping_lane_end_does_not_bound_pair():
    row = candidate_target_lane_gap(
        _sample(target_index=-1, s0=250.0, d0=0.0, length=10.0), ROAD,
        (
            TrafficActor("past-drop", -1, 259.0, 10.0, 4.0),
            TrafficActor("rear", -1, 245.0, 0.0, 4.0),
        ),
    )
    assert row["entry_time_s"] == pytest.approx(0.5, abs=1e-12)
    assert row["front_actor_id"] is None
    assert row["rear_actor_id"] == "rear"
    assert row["one_sided_reason"] == "no_front_actor"


def test_duplicate_ids_and_off_road_lanes_are_rejected():
    sampled = _sample()
    with pytest.raises(ValueError, match="unique"):
        candidate_target_lane_gap(
            sampled, ROAD,
            (TrafficActor("same", 0, 60.0, 0.0, 4.0),
             TrafficActor("same", 1, 70.0, 0.0, 4.0)),
        )
    with pytest.raises(ValueError, match="not on this road"):
        candidate_target_lane_gap(
            sampled, ROAD, (TrafficActor("bad", 99, 60.0, 0.0, 4.0),),
        )


def test_nonfinite_pair_gap_is_rejected_instead_of_leaking_json_infinity():
    with pytest.raises(ValueError, match="non-finite"):
        candidate_target_lane_gap(
            _sample(d0=0.0), ROAD,
            (TrafficActor("front", 0, 1e308, 0.0, 4.0),
             TrafficActor("rear", 0, -1e308, 0.0, 4.0)),
        )
