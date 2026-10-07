"""Traffic in the loop. The planner does not see it yet (week 6), so these
scenes are built to show what the loop itself must get right: traffic does not
disturb the ego until it touches it, contact ends the run, and the two modes
differ only in whether traffic reacts."""
from __future__ import annotations

import numpy as np
import pytest

from src.road import MergeRoad
from src.sim.loop import LoopConfig, Start, run
from src.traffic.fleet import Car, TrafficFleet
from src.traffic.idm import IDMParams

ROAD = MergeRoad()
START = Start(s0=40.0, d0=ROAD.dropping.d_center, v0=21.0)


def driver(v0):
    return IDMParams(v0=v0, T=0.76, s0=2.0, a=0.70, b=2.29)


def fleet(cars, mode="reactive"):
    return TrafficFleet(ROAD, cars, mode=mode)


@pytest.mark.parametrize("mode", ["reactive", "non_reactive"])
def test_an_empty_fleet_changes_nothing(mode):
    """An earlier draft switched stitching off whenever a fleet was passed, and
    merges failed with zero cars on the road."""
    alone = run(ROAD, START)
    with_fleet = run(ROAD, START, traffic=fleet([], mode))
    assert with_fleet.outcome == alone.outcome == "merged"
    for k in alone.frames:
        np.testing.assert_array_equal(alone.frames[k], with_fleet.frames[k], err_msg=k)


def test_a_car_far_away_in_lane_two_changes_nothing():
    alone = run(ROAD, START)
    far = run(ROAD, START, traffic=fleet([Car(1, 2, 300.0, 25.0, 4.5, driver(25.0))]))
    np.testing.assert_array_equal(alone.frames["X"], far.frames["X"])
    assert far.outcome == "merged" and far.collision is None
    assert far.traffic["s"].shape == (far.frames["t"].size, 1)


def test_driving_into_a_slow_car_ends_the_run_as_a_collision():
    """The blind ego merges into lane 0 behind a car doing 10 m/s and runs into it."""
    slow = Car(1, 0, 160.0, 10.0, 4.5, driver(10.0))
    log = run(ROAD, START, traffic=fleet([slow]))
    assert log.outcome == "collision"
    assert log.collision["car"] == 1 and not log.collision["induced"]
    assert log.collision["ego_part"] in ("front", "side")
    assert log.t_end < LoopConfig().t_max


def test_a_follower_brakes_for_the_ego_only_when_it_can_see_it():
    """A 30 m/s car 80 m behind in lane 0. Reactive: once the ego's body is in
    its lane, IDM brakes it and nobody touches. Non-reactive: it drives into the
    ego from behind -- logged, and for the evaluation to attribute."""
    def follower():
        return Car(1, 0, -40.0, 30.0, 4.5, driver(30.0))

    seen = run(ROAD, START, traffic=fleet([follower()], "reactive"))
    unseen = run(ROAD, START, traffic=fleet([follower()], "non_reactive"))
    assert seen.outcome == "merged" and seen.collision is None
    assert seen.traffic["a"].min() < -1.0                 # it did brake for the ego
    assert unseen.outcome == "collision"
    assert unseen.collision["ego_part"] in ("rear", "side")
    assert unseen.traffic["a"].min() >= 0.0               # it never saw the ego


@pytest.mark.parametrize("mode, outcome, induced", [("reactive", "collision", True),
                                                    ("non_reactive", "invalid_scene", None)])
def test_traffic_crashing_into_traffic_depends_on_the_mode(mode, outcome, induced):
    """Two cars already overlapping in lane 2. Reactive: the ego is in the world
    they reacted to, so it counts against the ego (the scene generator removes
    scenes that crash without it). Non-reactive: the ego-free world crashed --
    a bad scene, not an ego result."""
    pileup = [Car(1, 2, 200.0, 25.0, 4.5, driver(25.0)), Car(2, 2, 203.0, 25.0, 4.5, driver(25.0))]
    log = run(ROAD, START, traffic=fleet(pileup, mode))
    assert log.outcome == outcome
    assert log.t_end == 0.0
    if induced is None:
        assert log.collision is None
    else:
        assert log.collision["induced"] is induced and log.collision["pair"] == (1, 2)
