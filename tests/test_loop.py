"""The closed loop: it closes, it is reproducible, and the policies declared in
advance actually happen.

Week 8 gate wording: "the loop closes, however badly it drives". These tests
ask a little more -- that it merges from the speeds exiD says merging cars
actually enter at -- and they pin the three behaviours a report will lean on:
latency is applied from the observation, a deadline miss holds the old plan
and then falls back, and stitching is what keeps the planner feasible.
"""
from __future__ import annotations

from pathlib import Path

import numpy as np
import pytest
import yaml

from src.model.frames import lateral_half_extent
from src.model.params import REFERENCE_CAR
from src.road import MergeRoad
from src.sim.latency import LatencyModel
from src.sim.loop import LoopConfig, Start, run
from src.sim.sensor import NOISE_LEVELS
from src.tracker.stanley import wrap

ROAD = MergeRoad()
H = 1.0 / 200.0


def test_rates_must_nest():
    with pytest.raises(ValueError):
        LoopConfig(tracker_hz=60.0).ratios()
    with pytest.raises(ValueError):   # both divide the plant, but 5 ticks is not 4k
        LoopConfig(planner_hz=40.0, tracker_hz=50.0, plant_hz=200.0).ratios()
    assert LoopConfig().ratios() == (4, 20)


# exiD entry speed at the start of the acceleration lane: p5 14.4, p50 21.3,
# p95 26.5 m/s (config/exid_merge.yaml).
@pytest.mark.parametrize("v0", [14.0, 21.0, 26.0])
def test_the_loop_merges_from_real_entry_speeds(v0):
    log = run(ROAD, Start(s0=40.0, d0=ROAD.dropping.d_center, v0=v0))
    s = log.summary()
    assert log.outcome == "merged"
    assert not log.void
    assert s["planner_fallbacks"] == 0 and s["fallbacks"] == 0
    assert log.s_merged < ROAD.drop_at
    # Never off the plan by more than the room between the car's side and the
    # lane line: (lane width - car width) / 2. Geometry, not a tuned bound.
    assert s["e_lat_max"] < 0.5 * (ROAD.lane_width - 1.8)


def test_merged_means_the_whole_body_stayed_in_a_through_lane():
    """Merged is judged on the true body, and only after watching it for
    `observe_after_merge`: the cut-in-then-rear-ended accident happens after the
    lane change, not during it."""
    cfg = LoopConfig()
    log = run(ROAD, Start(s0=40.0, d0=ROAD.dropping.d_center, v0=21.0), cfg)
    assert log.outcome == "merged"
    # Ends one tracker step (4 plant ticks) after the observation window closes, at most.
    held = log.t_end - log.t_merged
    assert cfg.observe_after_merge - 1e-9 <= held <= cfg.observe_after_merge + 4 * H + 1e-9

    f = log.frames
    lane = ROAD.through[0]
    psi_rel = np.array([wrap(a - float(ROAD.lane_heading(s))) for a, s in zip(f["psi"], f["s"])])
    spill = np.abs(f["d"] - lane.d_center) + lateral_half_extent(psi_rel, REFERENCE_CAR) \
        - 0.5 * lane.width
    after = f["t"] >= log.t_merged
    assert np.all(spill[after] <= 1e-9)
    assert np.any(spill[~after] > 0.0)       # it was not already inside before


def test_the_time_limit_is_the_slow_tail_of_real_merges_plus_the_observation():
    """t_max = exiD p99 of lane entry -> end of the lane change, + 7 s observation.
    A run still going then is slower than 99% of human merges."""
    with open(Path(__file__).resolve().parents[1] / "config" / "exid_merge.yaml") as fh:
        p99 = yaml.safe_load(fh)["merges"]["time_entry_to_lane_change_end_s"]["p99"]
    cfg = LoopConfig()
    assert cfg.t_max == pytest.approx(p99 + cfg.observe_after_merge)


def test_same_seed_same_run_even_with_noise():
    cfg = LoopConfig(noise=NOISE_LEVELS["large"], seed=11, t_max=4.0)
    a = run(ROAD, Start(40.0, -3.5, 20.0), cfg)
    b = run(ROAD, Start(40.0, -3.5, 20.0), cfg)
    for k in a.frames:
        np.testing.assert_array_equal(a.frames[k], b.frames[k], err_msg=k)
    c = run(ROAD, Start(40.0, -3.5, 20.0), LoopConfig(noise=NOISE_LEVELS["large"], seed=12,
                                                         t_max=4.0))
    assert not np.array_equal(a.frames["delta_cmd"], c.frames["delta_cmd"])


def test_latency_is_counted_from_the_observation():
    log = run(ROAD, Start(40.0, -3.5, 20.0), LoopConfig(t_max=3.0))
    later = log.plans[1:]
    assert later, "no replanning happened"
    for pl in later:
        assert pl["latency_ticks"] >= 1
        assert pl["t_release"] - pl["t_obs"] == pytest.approx(pl["latency_ticks"] * H)
        assert pl["latency_s"] >= LatencyModel().seconds(pl["work_units"]) - 1e-12


def test_zero_latency_mode_releases_immediately():
    log = run(ROAD, Start(40.0, -3.5, 20.0),
              LoopConfig(t_max=2.0, latency=LatencyModel(mode="zero")))
    assert all(pl["latency_ticks"] == 0 for pl in log.plans)


def test_a_slow_planner_misses_deadlines_then_falls_back():
    """The deadline-miss policy declared in advance: hold, then fall back."""
    slow = LatencyModel(seconds_per_unit=1e-3)       # seconds per plan
    log = run(ROAD, Start(40.0, -3.5, 20.0), LoopConfig(t_max=8.0, latency=slow))
    assert log.deadline_misses > 0
    assert log.fallbacks >= 1
    assert log.frames["fallback"].any()
    # The fallback drove on: a planner in trouble does not end the run.
    assert log.t_end == pytest.approx(8.0)
    assert log.outcome == "timeout"


def test_stitching_is_what_keeps_the_planner_feasible():
    """Measured before it was built (sim/loop.py docstring).

    Re-initialising every 0.1 s from the measured state hands the quintic the
    curvature the lagging car has; at low speed nothing then passes the envelope
    often enough that fallbacks bleed the speed away. Measured with the 7 s
    horizon and the 0.2 s actuator: at 10 m/s 0 planner fallbacks stitched, 12
    restarted; at 8 m/s 0 against 58.
    """
    start = Start(40.0, -3.5, 10.0)
    stitched = run(ROAD, start, LoopConfig(t_max=25.0))
    restarted = run(ROAD, start, LoopConfig(t_max=25.0, stitch=False))
    assert stitched.summary()["planner_fallbacks"] == 0
    assert restarted.summary()["planner_fallbacks"] > 0


@pytest.mark.parametrize("v0", [14.4, 26.5])
def test_the_shortest_real_acceleration_lane_is_mergeable(v0):
    """exiD p5 acceleration lane, 71 m, at the p5 and p95 entry speeds.

    Before the finish-what-you-started candidate (and the u >= 0 fix in
    candidates.py) every one of these ran off the end of the lane.
    """
    log = run(ROAD, Start(ROAD.drop_at - 71.0, -3.5, v0))
    assert log.outcome == "merged"
    assert log.summary()["planner_fallbacks"] == 0


def test_stitched_replanning_can_finish_the_lane_change_it_started():
    """The carried candidate: from a state stitched off a plan mid-lane-change,
    finishing that lane change at the same end point is on offer."""
    from src.planner.candidates import generate

    first = run(ROAD, Start(40.0, -3.5, 20.0), LoopConfig(t_max=0.0)).plans[0]
    assert first["target_lane"] == 0
    # A state partway along some lane change into lane 0 ...
    cands = generate(ROAD, s0=60.0, d0=-2.5, v0=20.0, acc0=0.0, dd0=0.05, ddd0=0.0,
                     v_ref=20.0, carry=(ROAD.through[0], 37.0))
    carried = [c for c in cands if c.path.L == pytest.approx(37.0)]
    assert carried and all(c.path.target_lane == ROAD.through[0] for c in carried)
