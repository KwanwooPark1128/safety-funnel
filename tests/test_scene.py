"""The scene generator: one seed, one scene, drawn from exiD and nothing else.

What has to hold for the comparison to mean anything: the same seed gives the
same world to every arm and both traffic modes; every drawn value lies in the
exiD range the manifest declares; no car opens the scene braking for a leader
it was placed too close to; the ego can merge at all; and the traffic does not
crash on its own (sim/scene.py).
"""
from __future__ import annotations

from pathlib import Path

import numpy as np
import pytest
import yaml

import src.sim.scene as scene_mod
from src.road import MergeRoad
from src.sim.loop import LoopConfig, Start
from src.sim.scene import (QUANTILES, Distributions, crashes_alone, draw, drivable_merge,
                           generate)
from src.traffic.fleet import Car
from src.traffic.idm import IDMParams

ROAD = MergeRoad()
SEEDS = range(20)
EXID = Distributions.from_exid()


@pytest.fixture(scope="module")
def scenes():
    return [generate(s, ROAD) for s in SEEDS]


def test_the_same_seed_gives_the_same_scene():
    assert generate(7, ROAD) == generate(7, ROAD)
    assert generate(7, ROAD) != generate(8, ROAD)


def test_both_traffic_modes_meet_the_same_cars():
    sc = generate(3, ROAD)
    seen, unseen = sc.fleet(ROAD, "reactive"), sc.fleet(ROAD, "non_reactive")
    assert seen.cars == unseen.cars == list(sc.cars)
    assert (seen.mode, unseen.mode) == ("reactive", "non_reactive")
    assert seen.yield_rule is not None


class _FixedU:
    def __init__(self, u):
        self.u = u

    def uniform(self, lo, hi):
        assert (lo, hi) == (QUANTILES[0], QUANTILES[-1])
        return self.u


def test_a_draw_reads_the_quantile_function():
    q = EXID.entry_speed
    assert draw(q, _FixedU(0.05)) == pytest.approx(q[0])
    assert draw(q, _FixedU(0.50)) == pytest.approx(q[2])
    assert draw(q, _FixedU(0.95)) == pytest.approx(q[4])
    assert draw(q, _FixedU(0.15)) == pytest.approx(0.5 * (q[0] + q[1]))


def test_the_manifest_ranges_are_the_exid_quantiles_it_cites():
    with open(Path(__file__).resolve().parents[1] / "scenarios" / "manifest.yaml") as fh:
        r = yaml.safe_load(fh)["randomise"]
    for key, q in (("ego_initial_speed", EXID.entry_speed),
                   ("lane_remaining_at_start", EXID.lane_left),
                   ("mainline_speed", EXID.target_lane_speed)):
        assert r[key]["min"] == pytest.approx(q[0], abs=0.6), key
        assert r[key]["max"] == pytest.approx(q[-1], abs=0.6), key


def test_every_drawn_value_lies_in_its_exid_range(scenes):
    span = ROAD.curve.length
    for sc in scenes:
        assert EXID.entry_speed[0] <= sc.start.v0 <= EXID.entry_speed[-1]
        assert EXID.lane_left[0] <= sc.lane_left <= EXID.lane_left[-1]
        assert sc.start.s0 == pytest.approx(ROAD.drop_at - sc.lane_left)
        assert sc.start.d0 == ROAD.dropping.d_center
        assert EXID.target_lane_speed[0] <= sc.lane_speed[0] <= EXID.target_lane_speed[-1]
        for v in sc.lane_speed[1:]:
            assert EXID.mainline_speed[0] <= v <= EXID.mainline_speed[-1]
        for i, rho in enumerate(sc.lane_density):
            assert EXID.density[0] <= rho <= EXID.density[-1]
            assert sum(c.lane == i for c in sc.cars) == round(rho * span / 1000.0)


def test_the_reference_speed_is_the_target_lanes(scenes):
    """The grid's speed offsets are measured against the target lane's speed
    (planner/candidates.py), so the reference has to be that speed."""
    for sc in scenes:
        assert sc.start.v_ref == sc.lane_speed[0]


def test_no_car_starts_inside_its_desired_gap(scenes):
    """Closer than s0 + v*T, IDM would brake at t = 0: a transient no road shows."""
    for sc in scenes:
        for lane in range(len(ROAD.through)):
            cars = sorted((c for c in sc.cars if c.lane == lane), key=lambda c: -c.s)
            for leader, follower in zip(cars, cars[1:]):
                assert follower.v == leader.v == sc.lane_speed[lane]
                desired = follower.driver.s0 + follower.v * follower.driver.T
                assert leader.rear - follower.front >= desired - 1e-9


def test_traffic_is_centred_on_the_ego(scenes):
    half = 0.5 * ROAD.curve.length
    for sc in scenes:
        for c in sc.cars:
            assert sc.start.s0 - half - 1e-9 <= c.rear
            assert c.front <= sc.start.s0 + half + 1e-9
        assert len({c.id for c in sc.cars}) == len(sc.cars)


def test_only_target_lane_drivers_can_be_courteous(scenes):
    assert all(c.lane == 0 for sc in scenes for c in sc.cars if c.courteous)


def test_every_scene_has_a_drivable_merge_and_a_crash_free_traffic(scenes):
    cfg = LoopConfig()
    for sc in scenes[:5]:
        assert drivable_merge(ROAD, sc.start)
        assert not crashes_alone(ROAD, sc.cars, cfg.t_max, 1.0 / cfg.tracker_hz)


def test_a_start_with_no_room_to_change_lane_is_infeasible():
    """10 m before the lane ends no lane change fits (the shortest rung, 2.5 s,
    is 36 m at 14.4 m/s)."""
    assert not drivable_merge(ROAD, Start(s0=ROAD.drop_at - 10.0, d0=ROAD.dropping.d_center,
                                          v0=14.4, v_ref=20.1))


def test_traffic_that_crashes_alone_is_detected():
    driver = IDMParams(v0=25.0, T=0.76, s0=2.0, a=0.70, b=2.29)
    pileup = (Car(1, 2, 200.0, 25.0, 4.5, driver), Car(2, 2, 203.0, 25.0, 4.5, driver))
    assert crashes_alone(ROAD, pileup, 1.0, 0.02)


def test_a_rejected_draw_is_counted_and_redrawn(monkeypatch):
    calls = []

    def first_infeasible(road, start, grid=None):
        calls.append(start)
        return len(calls) > 1

    monkeypatch.setattr(scene_mod, "drivable_merge", first_infeasible)
    sc = generate(11, ROAD)
    assert sc.redraws == {"infeasible": 1, "no_room": 0, "crashes": 0}
    assert sc.start == calls[1] != calls[0]
    assert np.isfinite(sc.start.v0)
