"""Same-lane traffic contact invalidates a scenario before outcome scoring."""
from __future__ import annotations

import pytest

from src.road import MergeRoad
from src.sim.loop import LoopConfig, OUTCOMES, Start, run
from src.traffic.fleet import (TrafficFleet, TrafficVehicle,
                               first_vehicle_contact, minimum_same_lane_clearance)
from src.traffic.idm import IDMParams

ROAD = MergeRoad()
DRIVER = IDMParams(v0=33.152, T=0.76, s0=2.0, a=0.701, b=2.285)


def car(actor_id: str, lane: int, s: float) -> TrafficVehicle:
    return TrafficVehicle(actor_id, lane, s, 20.0, 4.5, DRIVER)


def test_exact_bumper_touch_is_contact_only_for_same_through_lane():
    touching = (car("a", 1, 100.0), car("b", 1, 104.5))
    separate_lanes = (car("a", 1, 100.0), car("b", 2, 100.0))

    clearance, pair = minimum_same_lane_clearance(touching)
    assert clearance == pytest.approx(0.0)
    assert pair == ("a", "b")
    assert first_vehicle_contact(touching) == ("a", "b")
    assert minimum_same_lane_clearance(separate_lanes) is None
    assert first_vehicle_contact(separate_lanes) is None
    assert "invalid_background_collision" in OUTCOMES
    assert "traffic_collision" in OUTCOMES


def test_background_contact_is_void_with_pair_and_time_in_summary():
    fleet = TrafficFleet([car("a", 1, 100.0), car("b", 1, 103.0)],
                         mode="non_reactive")
    log = run(ROAD, Start(s0=40.0, d0=-3.5, v0=18.0),
              LoopConfig(t_max=0.0), traffic=fleet)
    summary = log.summary()

    assert log.outcome == "invalid_background_collision"
    assert log.void
    assert log.background_collision_pair == ("a", "b")
    assert log.background_collision_time_s == pytest.approx(0.0)
    assert summary["background_collision"] is True
    assert summary["background_collision_pair"] == ("a", "b")
    assert summary["minimum_background_clearance_m"] == pytest.approx(-1.5)
    assert summary["collision"] is False
    assert fleet.vehicles[0].s_m == 100.0  # run owns a clone


def test_reactive_background_contact_is_observed_without_voiding_the_scene():
    fleet = TrafficFleet([car("a", 1, 100.0), car("b", 1, 103.0)],
                         mode="reactive")
    log = run(ROAD, Start(s0=40.0, d0=-3.5, v0=18.0),
              LoopConfig(t_max=0.0), traffic=fleet)

    assert log.outcome == "traffic_collision"
    assert not log.void
    assert log.background_collision_pair == ("a", "b")
    assert log.summary()["background_collision"] is True


@pytest.mark.parametrize("mode,expected_void", [
    ("non_reactive", True), ("reactive", False),
])
def test_ego_collision_has_precedence_but_simultaneous_background_contact_is_not_hidden(
    mode: str, expected_void: bool,
):
    fleet = TrafficFleet([car("ego_contact", 0, 40.0),
                          car("a", 1, 100.0), car("b", 1, 103.0)],
                         mode=mode)
    log = run(ROAD, Start(s0=40.0, d0=0.0, v0=18.0),
              LoopConfig(t_max=0.0), traffic=fleet)
    summary = log.summary()

    assert log.outcome == "collision"
    assert log.void is expected_void
    assert log.collision_actor_id == "ego_contact"
    assert log.background_collision_pair == ("a", "b")
    assert log.collision_time_s == log.background_collision_time_s == pytest.approx(0.0)
    assert summary["collision"] is True
    assert summary["background_collision"] is True


def test_separated_traffic_has_positive_minimum_and_no_background_contact():
    fleet = TrafficFleet([car("a", 1, 100.0), car("b", 1, 110.0)])
    log = run(ROAD, Start(s0=40.0, d0=-3.5, v0=18.0),
              LoopConfig(t_max=0.0), traffic=fleet)

    assert log.outcome == "timeout"
    assert not log.void
    assert log.background_collision_pair is None
    assert log.summary()["background_collision"] is False
    assert log.minimum_background_clearance_m == pytest.approx(5.5)
