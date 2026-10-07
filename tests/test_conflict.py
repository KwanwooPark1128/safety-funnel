"""The planner's traffic check: geometry, the margin, and responsibility."""
from __future__ import annotations

import numpy as np
import pytest

from src.model.frames import body_extents
from src.model.params import REFERENCE_CAR as P
from src.planner.candidates import Candidate, make_path, make_speed
from src.planner.conflict import Actor, MarginProfile, conflicts, responsible_for
from src.planner.search import plan
from src.road import MergeRoad

ROAD = MergeRoad()
FORE, AFT, HALF_W = body_extents(P)
LANE0 = ROAD.through[0]


def cruise(s0=100.0, d0=0.0, v=20.0, lane=LANE0, T=7.0):
    """A straight candidate along `lane` at constant speed."""
    path = make_path(ROAD, lane, s0=s0, d0=d0, dd0=0.0, ddd0=0.0, L=v * T)
    return Candidate(path=path, speed=make_speed(s0=s0, v0=v, acc0=0.0, v_target=v, T=T)
                     ).sample(ROAD, dt=0.02, T=T)


def actor(i, lane, s, v):
    return Actor(id=i, lane=lane, s=s, v=v, length=4.5, width=1.8)


def lon_only(m):
    return MarginProfile(tau=(0.0,), lon=(m,), lat=(0.0,))


def test_a_car_ahead_at_the_same_speed_is_clear_until_the_margin_covers_the_gap():
    gap = 5.0                                     # bumper to bumper, held: same speed
    ahead = actor(1, 0, 100.0 + FORE + gap + 2.25, 20.0)
    sam = cruise()
    assert conflicts(sam, [ahead], ROAD, P, MarginProfile.zero()) == []
    assert conflicts(sam, [ahead], ROAD, P, lon_only(gap - 0.1)) == []
    assert conflicts(sam, [ahead], ROAD, P, lon_only(gap + 0.1)) == [1]


def test_a_slower_car_ahead_is_a_conflict_once_constant_velocity_brings_it_close():
    slower = actor(1, 0, 150.0, 10.0)             # the ego closes 10 m/s over 7 s
    assert conflicts(cruise(), [slower], ROAD, P, MarginProfile.zero()) == [1]


def test_a_car_in_the_next_lane_is_clear_by_its_real_width_not_its_lane():
    """Centred in adjacent lanes the bodies are 3.5 - 1.8 = 1.7 m apart. An earlier
    draft treated a car as filling its whole lane, so any lateral margin above
    0.85 m blocked the ego beside any car."""
    beside = actor(1, 0, 100.0, 20.0)
    in_dropping_lane = cruise(d0=ROAD.dropping.d_center, lane=ROAD.dropping, T=3.0)
    lat = lambda m: MarginProfile(tau=(0.0,), lon=(0.0,), lat=(m,))   # noqa: E731
    assert conflicts(in_dropping_lane, [beside], ROAD, P, lat(1.6)) == []
    assert conflicts(in_dropping_lane, [beside], ROAD, P, lat(1.8)) == [1]


def test_the_margin_grows_with_look_ahead():
    m = MarginProfile(tau=(0.0, 1.0, 5.0), lon=(0.5, 1.0, 9.0), lat=(0.1, 0.2, 0.3))
    lon, lat = m.at(np.array([0.0, 0.5, 3.0, 7.0]))
    np.testing.assert_allclose(lon, [0.5, 0.75, 5.0, 9.0])
    np.testing.assert_allclose(lat, [0.1, 0.15, 0.25, 0.3])
    with pytest.raises(ValueError):
        MarginProfile(tau=(0.0, 1.0), lon=(1.0, -0.1), lat=(0.0, 0.0))


def test_a_car_behind_in_the_egos_own_lane_is_its_own_responsibility():
    """RSS: once the ego's whole body is in a lane, the car behind it there keeps
    the distance. While the ego is still cutting in, that car is the ego's to
    respect."""
    behind = actor(1, 0, 80.0, 30.0)
    assert responsible_for([behind], ROAD, 100.0, 0.0, 0.0, P) == []
    straddling = LANE0.d_center - 0.5 * LANE0.width       # CoG on the line
    assert responsible_for([behind], ROAD, 100.0, straddling, 0.0, P) == [behind]
    ahead = actor(2, 0, 130.0, 15.0)
    assert responsible_for([ahead], ROAD, 100.0, 0.0, 0.0, P) == [ahead]


def test_with_no_traffic_the_plan_is_what_it_was():
    kw = dict(v_ref=21.0)
    alone = plan(ROAD, 40.0, ROAD.dropping.d_center, 21.0, 0.0, **kw)
    empty = plan(ROAD, 40.0, ROAD.dropping.d_center, 21.0, 0.0, actors=(), **kw)
    np.testing.assert_array_equal(alone.trajectory.d, empty.trajectory.d)
    assert empty.diagnostics.rejections["traffic"] == 0


def test_a_car_beside_the_merge_point_is_planned_around():
    blocker = actor(1, 0, 100.0, 21.0)            # in lane 0, level with where it would merge
    p = plan(ROAD, 90.0, ROAD.dropping.d_center, 21.0, 0.0, v_ref=21.0, actors=(blocker,))
    assert p.diagnostics.rejections["traffic"] > 0
    assert not p.is_fallback
    assert conflicts(p.trajectory, [blocker], ROAD, P, MarginProfile.zero()) == []
