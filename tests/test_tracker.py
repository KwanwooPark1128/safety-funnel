"""The tracker: sign conventions, the gain-selection rule, and the reference.

The Stanley gain was picked by a rule written down before looking: the largest
gain on a fixed grid whose recovery from a 1 m offset overshoots by at most 5%
at every speed, through the plant. These tests pin the PROPERTY, so retuning
can move the number but cannot quietly break the rule.
"""
from __future__ import annotations

import math

import numpy as np
import pytest

from src.model.params import REFERENCE_CAR as P
from src.planner.candidates import Candidate, make_path, make_speed
from src.road import MergeRoad, Segment
from src.sim.plant import Plant
from src.tracker import Reference, SpeedController, SpeedGains, StanleyGains, stanley

ROAD = MergeRoad(segments=[Segment(900.0)], drop_at=260.0)
LANE = ROAD.through[0]


def straight_reference(v: float, T: float = 12.0, v_end: float | None = None) -> Reference:
    cand = Candidate(make_path(ROAD, LANE, 0.0, 0.0, 0.0, 0.0, 50.0),
                     make_speed(0.0, v, 0.0, v if v_end is None else v_end, T))
    return Reference.from_sampled(cand.sample(ROAD, dt=0.02, T=T), t0=0.0)


# --------------------------------------------------------------------- #
# 1. Stanley's conventions
# --------------------------------------------------------------------- #
def test_a_car_right_of_the_path_steers_left():
    ref = straight_reference(15.0)
    out = stanley(np.array([10.0, -1.0, 0.0, 15.0, 0.0, 0.0]), ref, ROAD)
    assert out.e_front > 0.0 and out.delta_cmd > 0.0


def test_a_car_left_of_the_path_steers_right():
    ref = straight_reference(15.0)
    out = stanley(np.array([10.0, 1.0, 0.0, 15.0, 0.0, 0.0]), ref, ROAD)
    assert out.e_front < 0.0 and out.delta_cmd < 0.0


def test_on_the_path_but_yawed_it_steers_back_by_the_heading_error():
    ref = straight_reference(15.0)
    # Yawed 0.05 rad left with the FRONT AXLE on the path.
    psi = 0.05
    X, Y = 10.0 - P.lf * math.cos(psi), -P.lf * math.sin(psi)
    out = stanley(np.array([X, Y, psi, 15.0, 0.0, 0.0]), ref, ROAD)
    assert out.delta_cmd == pytest.approx(-psi, abs=1e-3)


def test_the_command_never_exceeds_the_steering_stop():
    ref = straight_reference(15.0)
    out = stanley(np.array([10.0, -30.0, 0.0, 1.0, 0.0, 0.0]), ref, ROAD)
    assert abs(out.delta_cmd) <= P.delta_max


# --------------------------------------------------------------------- #
# 2. The selection rule, through the plant
# --------------------------------------------------------------------- #
def recover_from_offset(v: float, gains: StanleyGains, offset: float = 1.0,
                        seconds: float = 8.0) -> np.ndarray:
    ref = straight_reference(v)
    plant = Plant(P)
    plant.reset([0.0, -offset, 0.0, v, 0.0, 0.0])
    speed = SpeedController(P)
    d, a, delta = [], 0.0, 0.0
    for n in range(round(seconds * 200)):
        if n % 4 == 0:
            delta = stanley(plant.x, ref, ROAD, P, gains).delta_cmd
            a, _ = speed(plant.x[3], ref, n / 200.0, 0.02)
            d.append(plant.x[1])
        plant.step(a, delta)
    return np.array(d)


@pytest.mark.parametrize("v", [8.0, 16.0, 24.0])
def test_the_chosen_gain_meets_the_rule_at_every_speed(v):
    d = recover_from_offset(v, StanleyGains())
    assert d.max() <= 0.05, f"overshoot {100 * d.max():.1f}% at {v} m/s"
    # Not part of the rule, only a sanity check that it does get there.
    assert abs(d[-1]) < 0.01, "must converge"


GRID = (0.5, 1.0, 1.5, 2.0, 2.25, 2.5, 3.0)


def test_the_next_gain_up_the_grid_breaks_the_rule():
    """Otherwise the rule would have picked it: the default is the LARGEST that passes."""
    k_next = GRID[GRID.index(StanleyGains().k) + 1]
    worst = max(recover_from_offset(v, StanleyGains(k=k_next)).max() for v in (8.0, 16.0, 24.0))
    assert worst > 0.05


# --------------------------------------------------------------------- #
# 3. Speed
# --------------------------------------------------------------------- #
def test_speed_controller_follows_a_speed_change():
    ref = straight_reference(15.0, T=12.0, v_end=20.0)
    plant = Plant(P)
    plant.reset([0.0, 0.0, 0.0, 15.0, 0.0, 0.0])
    ctl = SpeedController(P)
    for n in range(round(12.0 * 200)):
        if n % 4 == 0:
            a, _ = ctl(plant.x[3], ref, n / 200.0, 0.02)
        plant.step(a, 0.0)
    assert plant.x[3] == pytest.approx(20.0, abs=0.05)


def test_the_integrator_holds_while_the_output_is_saturated():
    ref = straight_reference(30.0)
    ctl = SpeedController(P, SpeedGains(kp=1.0, ki=0.5))
    for n in range(100):
        a, err = ctl(10.0, ref, n * 0.02, 0.02)   # 20 m/s short: saturates at a_max
        assert a == pytest.approx(P.a_max)
    assert ctl.integral == 0.0


# --------------------------------------------------------------------- #
# 4. Reference
# --------------------------------------------------------------------- #
def test_a_late_plan_is_read_further_along():
    """Time is absolute: a plan released at t0 + latency starts mid-way."""
    ref = straight_reference(20.0)
    s_at_release, _, _ = Reference.from_sampled(
        Candidate(make_path(ROAD, LANE, 0.0, 0.0, 0.0, 0.0, 50.0),
                  make_speed(0.0, 20.0, 0.0, 20.0, 4.0)).sample(ROAD, dt=0.02), t0=1.0
    ).at_time(1.3)
    assert s_at_release == pytest.approx(20.0 * 0.3, abs=1e-6)
    assert ref.remaining(1.0) == pytest.approx(ref.t[-1] - 1.0)


def test_a_plan_that_stops_can_still_be_looked_up_by_arc_length():
    cand = Candidate(make_path(ROAD, LANE, 0.0, 0.0, 0.0, 0.0, 30.0),
                     make_speed(0.0, 6.0, 0.0, 0.0, 4.0))
    ref = Reference.from_sampled(cand.sample(ROAD, dt=0.02, T=6.0), t0=0.0)
    d, psi, kappa = ref.at_s(float(ref.s[-1]) + 5.0)
    assert np.isfinite([d, psi, kappa]).all()
