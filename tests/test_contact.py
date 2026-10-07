"""Contact between true bodies: the definition of a collision."""
from __future__ import annotations

from src.model.frames import body_extents
from src.model.params import REFERENCE_CAR as P
from src.sim.contact import ego_hits, ego_view, side_hit
from src.traffic.fleet import Car
from src.traffic.idm import IDMParams

DRIVER = IDMParams(v0=30.0, T=0.76, s0=2.0, a=0.70, b=2.29)
FORE, AFT, HALF_W = body_extents(P)


def car(s, length=4.5):
    return Car(id=1, lane=0, s=s, v=20.0, length=length, driver=DRIVER)


def test_a_car_just_ahead_touches_only_when_the_bumpers_meet():
    ego_s = 100.0
    nose = ego_s + FORE
    assert not ego_hits(ego_s, 0.0, 0.0, P, car(nose + 2.25 + 0.05), 0.0)
    assert ego_hits(ego_s, 0.0, 0.0, P, car(nose + 2.25 - 0.05), 0.0)
    assert side_hit(ego_s, car(nose + 2.25 - 0.05)) == "front"
    assert side_hit(ego_s, car(ego_s - AFT - 2.25 + 0.05)) == "rear"


def test_neighbouring_lanes_do_not_touch():
    assert not ego_hits(100.0, -3.5, 0.0, P, car(100.0), 0.0)


def test_a_turned_body_reaches_further_sideways():
    """Mid lane change the front corner swings out: 0.2 m clear when straight,
    touching at 0.2 rad. The check the road-bounds fix needed, for cars."""
    ego_d = -2.0                      # left edge at -1.1; the car's right edge at -0.9
    beside_the_nose = car(100.0 + 2.0)
    assert not ego_hits(100.0, ego_d, 0.0, P, beside_the_nose, 0.0)
    assert ego_hits(100.0, ego_d, 0.2, P, beside_the_nose, 0.0)
    assert side_hit(100.0, beside_the_nose) == "side"


def test_what_traffic_sees_of_a_straight_ego_is_its_body():
    v = ego_view(100.0, -3.5, 20.0, 0.0, P)
    assert (v.fore, v.aft, v.half_lat) == (FORE, AFT, HALF_W)
    turned = ego_view(100.0, -3.5, 20.0, 0.2, P)
    assert turned.half_lat > HALF_W and turned.fore > FORE * 0.97
