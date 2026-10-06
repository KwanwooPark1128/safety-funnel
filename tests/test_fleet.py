"""Mainline traffic: IDM in lane, the two visibility modes, and the yielding layer."""
from __future__ import annotations

from pathlib import Path

import pytest
import yaml

from src.model.params import REFERENCE_CAR
from src.road import MergeRoad
from src.traffic.fleet import Car, EgoView, TrafficFleet, YieldRule, courtesy_probability
from src.traffic.idm import IDMParams

ROAD = MergeRoad()
DRIVER = IDMParams(v0=30.0, T=0.76, s0=2.0, a=0.70, b=2.29)   # exiD medians
MU_G = REFERENCE_CAR.mu * REFERENCE_CAR.g
RULE = YieldRule(decel=0.6, max_gap=30.0, body_to_line=0.6)


def car(i, lane, s, v, courteous=False, driver=DRIVER):
    return Car(id=i, lane=lane, s=s, v=v, length=4.5, driver=driver, courteous=courteous)


def ego(s, d, v=20.0):
    return EgoView(s=s, d=d, v=v, fore=2.1, aft=2.4, half_lat=0.9)


IN_DROPPING_LANE = ROAD.dropping.d_center           # body 0.85 m from the line
DRIFTING = ROAD.dropping.d_center + 0.4             # body 0.45 m from the line
STRADDLING = ROAD.dropping.d_center + 1.2           # body across the line


def test_a_lone_car_heads_for_its_desired_speed():
    slow = TrafficFleet(ROAD, [car(0, 0, 100.0, 20.0)])
    assert slow.accelerations(None)[0] > 0.0
    cruising = TrafficFleet(ROAD, [car(0, 0, 100.0, 30.0)])
    assert cruising.accelerations(None)[0] == pytest.approx(0.0, abs=1e-12)


def test_followers_keep_their_distance_without_colliding():
    fleet = TrafficFleet(ROAD, [car(0, 0, 100.0, 25.0), car(1, 0, 130.0, 15.0,
                                driver=IDMParams(v0=15.0, T=0.76, s0=2.0, a=0.7, b=2.29))])
    for _ in range(int(30.0 / 0.02)):
        fleet.step(0.02, None)
        follower, leader = fleet.cars
        assert leader.rear - follower.front > 0.0
    assert follower.v == pytest.approx(15.0, abs=0.2)


def test_braking_is_capped_at_the_friction_limit():
    stopped = IDMParams(v0=30.0, T=0.76, s0=2.0, a=0.7, b=2.29)
    fleet = TrafficFleet(ROAD, [car(0, 0, 100.0, 30.0), car(1, 0, 110.0, 0.0, driver=stopped)])
    assert fleet.accelerations(None)[0] == pytest.approx(-MU_G)


def test_speed_never_goes_negative():
    fleet = TrafficFleet(ROAD, [car(0, 0, 100.0, 0.5), car(1, 0, 106.0, 0.0)])
    for _ in range(100):
        fleet.step(0.02, None)
        assert all(c.v >= 0.0 for c in fleet.cars)


def test_non_reactive_traffic_ignores_the_ego_even_in_its_lane():
    alone = TrafficFleet(ROAD, [car(0, 0, 100.0, 25.0)], mode="non_reactive")
    a_alone = alone.accelerations(None)[0]
    a_with_ego = alone.accelerations(ego(115.0, ROAD.through[0].d_center))[0]
    assert a_with_ego == a_alone


def test_reactive_traffic_follows_the_ego_once_its_body_reaches_the_lane():
    fleet = TrafficFleet(ROAD, [car(0, 0, 100.0, 25.0)], mode="reactive")
    free = fleet.accelerations(None)[0]
    assert fleet.accelerations(ego(115.0, IN_DROPPING_LANE))[0] == free
    assert fleet.accelerations(ego(115.0, DRIFTING))[0] == free     # not yet over the line
    assert fleet.accelerations(ego(115.0, STRADDLING))[0] < free    # now it is a leader


def test_a_courteous_car_eases_off_only_when_the_exid_trigger_holds():
    def accel(courteous, ego_view, mode="reactive"):
        fleet = TrafficFleet(ROAD, [car(0, 0, 100.0, 25.0, courteous)], mode=mode,
                             yield_rule=RULE)
        return fleet.accelerations(ego_view)[0]

    near_and_drifting = ego(100.0 + 2.25 + 2.4 + 20.0, DRIFTING)    # 20 m ahead, bumper to bumper
    assert accel(True, near_and_drifting) == pytest.approx(-RULE.decel)
    assert accel(False, near_and_drifting) > 0.0                      # an ordinary driver does not
    assert accel(True, ego(100.0 + 2.25 + 2.4 + 40.0, DRIFTING)) > 0.0       # too far ahead
    assert accel(True, ego(100.0 + 2.25 + 2.4 + 20.0, IN_DROPPING_LANE)) > 0.0  # not drifting yet
    assert accel(True, ego(90.0, DRIFTING)) > 0.0                     # ego behind it
    assert accel(True, near_and_drifting, mode="non_reactive") > 0.0  # cannot see the ego


def test_the_yielding_layer_is_read_from_exid_not_chosen():
    """Every number in the yielding layer comes from config/exid_merge.yaml."""
    with open(Path(__file__).resolve().parents[1] / "config" / "exid_merge.yaml") as fh:
        y = yaml.safe_load(fh)["yielding"]
    rule = YieldRule.from_exid()
    assert rule.decel == -y["yielders"]["min_acc_mps2"]["p50"]
    assert rule.max_gap == y["yielders"]["gap_to_merging_car_at_onset_m"]["p95"]
    assert rule.body_to_line == y["yielders"]["merging_car_body_to_line_at_onset_m"]["p50"]
    # Net of ordinary wobble: above zero (yielding is real in exiD), below the raw rate.
    raw = y["braked_while_own_leader_did_not"]["fraction"]
    assert 0.0 < courtesy_probability() < raw


def test_modes_and_ids_are_checked():
    with pytest.raises(ValueError):
        TrafficFleet(ROAD, [], mode="sometimes")
    with pytest.raises(ValueError):
        TrafficFleet(ROAD, [car(0, 0, 100.0, 25.0), car(0, 1, 50.0, 25.0)])
