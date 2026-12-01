"""The scene generator: one seed, one scene, drawn from what exiD measured.

What has to hold for the comparison to mean anything: the same seed gives the
same world to every arm and both traffic modes; the ego's neighbours are the
measured ones, drawn jointly with their measured correlations; nothing is
placed where exiD saw nobody; no car the generator places opens the scene
braking for a leader it was put too close to; the ego can merge at all; and
the traffic does not crash on its own (sim/scene.py).
"""
from __future__ import annotations

from pathlib import Path

import numpy as np
import pytest
import yaml
from scipy.stats import spearmanr

import src.sim.scene as scene_mod
from src.model.frames import body_extents
from src.model.params import REFERENCE_CAR
from src.road import MergeRoad
from src.sim.loop import LoopConfig, Start
from src.sim.scene import (STRETCH, Distributions, copula, crashes_alone, draw, drivable_merge,
                           generate, quantile)
from src.traffic.fleet import Car
from src.traffic.idm import IDMParams

ROAD = MergeRoad()
SEEDS = range(30)
EXID = Distributions.from_exid()
FORE, AFT, _ = body_extents(REFERENCE_CAR)
REPO = Path(__file__).resolve().parents[1]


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
        assert (lo, hi) == (0.0, 1.0)
        return self.u


def test_a_draw_reads_the_quantile_function_over_p1_to_p99():
    q = EXID.entry["v_entry"]
    assert draw(q, _FixedU(0.0)) == pytest.approx(q[0])          # p1
    assert draw(q, _FixedU(0.5)) == pytest.approx(q[4])          # p50
    assert draw(q, _FixedU(1.0)) == pytest.approx(q[-1])         # p99
    # Halfway between p1 and p5 in probability is halfway between them in value.
    assert float(quantile(q, 0.02 / 0.98)) == pytest.approx(0.5 * (q[0] + q[1]))


def test_the_lane_length_from_17_lanes_stays_within_p5_to_p95():
    lanes = yaml.safe_load((REPO / "config" / "exid_merge.yaml").read_text())
    q = lanes["acceleration_lanes"]["length_m_ending"]
    assert EXID.lane_left == tuple(float(q[k]) for k in ("p5", "p25", "p50", "p75", "p95"))


def test_the_copula_carries_the_measured_rank_correlations():
    rng = np.random.default_rng(0)
    u = np.array([copula(EXID.entry_rho, rng) for _ in range(4000)])
    got = spearmanr(u).statistic
    np.testing.assert_allclose(got, EXID.entry_rho, atol=0.05)


def test_the_manifest_ranges_are_the_exid_quantiles_it_cites():
    """The contract states what the generator draws: traffic over exiD p1-p99
    of the training recordings, the lane length over p5-p95 of its 17 lanes."""
    m = yaml.safe_load((REPO / "scenarios" / "manifest.yaml").read_text())
    r = m["randomise"]
    s = yaml.safe_load((REPO / "config" / "exid_scenes.yaml").read_text())["training"]
    x = yaml.safe_load((REPO / "config" / "exid_merge.yaml").read_text())
    for key, q, lo, hi in (
            ("ego_initial_speed", s["entry"]["v_entry_mps"], "p1", "p99"),
            ("target_lane_speed", s["following"]["target_lane"]["speed_mps"], "p1", "p99"),
            ("other_lanes_speed", s["following"]["other_lanes"]["speed_mps"], "p1", "p99"),
            ("lane_remaining_at_start", x["acceleration_lanes"]["length_m_ending"], "p5", "p95")):
        assert r[key]["min"] == pytest.approx(q[lo], abs=0.6), key
        assert r[key]["max"] == pytest.approx(q[hi], abs=0.6), key
    for cls in ("target_lane", "other_lanes"):
        q = s["following"][cls]["density_veh_per_km_per_lane"]
        got = m["traffic"]["lane_density_veh_per_km"][cls]
        assert (got["min"], got["max"]) == (pytest.approx(q["p1"]), pytest.approx(q["p99"]))


def test_the_ego_and_its_neighbours_are_the_drawn_measured_ones(scenes):
    e = EXID.entry
    for sc in scenes:
        assert e["v_entry"][0] <= sc.start.v0 <= e["v_entry"][-1]
        assert EXID.lane_left[0] <= sc.lane_left <= EXID.lane_left[-1]
        assert sc.start.s0 == pytest.approx(ROAD.drop_at - sc.lane_left)
        assert sc.start.d0 == ROAD.dropping.d_center
        lane0 = [c for c in sc.cars if c.lane == 0]
        ahead = [c for c in lane0 if c.s > sc.start.s0]
        behind = [c for c in lane0 if c.s < sc.start.s0]
        if sc.entry["lead_gap"] is None:
            assert not ahead                      # exiD saw nobody there: nobody is placed
        else:
            lead = min(ahead, key=lambda c: c.s)
            assert e["lead_gap"][0] <= sc.entry["lead_gap"] <= e["lead_gap"][-1]
            assert lead.rear - (sc.start.s0 + FORE) == pytest.approx(sc.entry["lead_gap"])
            assert lead.v == pytest.approx(sc.start.v0 + sc.entry["lead_dv"])
        if sc.entry["rear_gap"] is None:
            assert not behind
        else:
            rear = max(behind, key=lambda c: c.s)
            assert (sc.start.s0 - AFT) - rear.front == pytest.approx(sc.entry["rear_gap"])
            assert rear.v == pytest.approx(sc.start.v0 + sc.entry["rear_dv"])


def test_the_reference_speed_is_the_target_lane_leaders(scenes):
    """The grid's speed offsets are measured against the target-lane leader
    (planner/candidates.py); without one, the follower; with neither, the ego."""
    for sc in scenes:
        if sc.entry["lead_dv"] is not None:
            expected = sc.start.v0 + sc.entry["lead_dv"]
        elif sc.entry["rear_dv"] is not None:
            expected = sc.start.v0 + sc.entry["rear_dv"]
        else:
            expected = sc.start.v0
        assert sc.start.v_ref == pytest.approx(expected)


def test_densities_and_speeds_lie_in_their_exid_ranges(scenes):
    for sc in scenes:
        for i, rho in enumerate(sc.lane_density):
            stats = EXID.target if i == 0 else EXID.other
            assert stats.density[0] <= rho <= stats.density[-1]
        neighbours = {sc.start.v0 + x for x in (sc.entry["lead_dv"], sc.entry["rear_dv"])
                      if x is not None}
        for c in sc.cars:
            stats = EXID.target if c.lane == 0 else EXID.other
            if not any(np.isclose(c.v, v) for v in neighbours if c.lane == 0):
                assert stats.speed[0] - 1e-9 <= c.v <= stats.speed[-1] + 1e-9


def test_no_placed_car_starts_inside_its_desired_gap(scenes):
    """Closer than s0 + v*T, IDM would brake at t = 0: a transient no road shows.
    The measured neighbours are the exception: the ego is between them."""
    for sc in scenes:
        for lane in range(len(ROAD.through)):
            cars = sorted((c for c in sc.cars if c.lane == lane), key=lambda c: -c.s)
            for leader, follower in zip(cars, cars[1:]):
                if lane == 0 and leader.s > sc.start.s0 > follower.s:
                    continue
                desired = follower.driver.s0 + follower.v * follower.driver.T
                assert leader.rear - follower.front >= desired - 1e-9


def test_the_density_fills_the_stretch_centred_on_the_ego(scenes):
    """The measured neighbours sit where they were measured, inside it or not.
    Lane 0 reaches back as far as the fastest drawn closer comes from in t_max."""
    half = 0.5 * STRETCH
    back0 = max(half, LoopConfig().t_max * EXID.entry["rear_dv"][-1])
    assert back0 > half                       # exiD's p99 closer: ~25 m/s x 19.6 s
    for sc in scenes:
        lane0 = [c for c in sc.cars if c.lane == 0]
        measured = set()
        if sc.entry["lead_gap"] is not None:
            measured.add(min((c for c in lane0 if c.s > sc.start.s0), key=lambda c: c.s).id)
        if sc.entry["rear_gap"] is not None:
            measured.add(max((c for c in lane0 if c.s < sc.start.s0), key=lambda c: c.s).id)
        for c in sc.cars:
            if c.id not in measured:
                assert sc.start.s0 - (back0 if c.lane == 0 else half) - 1e-9 <= c.rear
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
    assert sc.redraws["infeasible"] == 1 and sc.redraws["crashes"] == 0
    assert sc.start == calls[1] != calls[0]


def test_no_run_can_reach_the_end_of_the_road():
    """The ego starts before the drop and covers at most v_max_abs * t_max: the
    road is that long, and the traffic stays drawn over its own stretch."""
    road = MergeRoad()
    assert road.curve.length >= road.drop_at + REFERENCE_CAR.v_max_abs * LoopConfig().t_max
    assert STRETCH < road.curve.length
