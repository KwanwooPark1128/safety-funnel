"""The delay a plan pays: counted work, the traffic check included (sim/latency.py).

The first calibration left the traffic check out, so a run with traffic was
charged the delay of one without. Pinned here: the traffic term is counted,
and the loop applies it.
"""
from __future__ import annotations

import pytest

from src.road import MergeRoad
from src.sim.latency import (SECONDS_FIXED, SECONDS_PER_TRAFFIC_UNIT, SECONDS_PER_WORK_UNIT,
                             LatencyModel)
from src.sim.loop import LoopConfig, Start, run
from src.traffic.fleet import Car, TrafficFleet
from src.traffic.idm import IDMParams

ROAD = MergeRoad()


def test_the_delay_is_the_fitted_sum_of_its_three_terms():
    m = LatencyModel()
    assert m.seconds(10_000, 50_000) == pytest.approx(
        SECONDS_FIXED + 10_000 * SECONDS_PER_WORK_UNIT + 50_000 * SECONDS_PER_TRAFFIC_UNIT)
    assert m.seconds(10_000, 50_000) > m.seconds(10_000)
    assert LatencyModel(mode="zero").seconds(10_000, 50_000) == 0.0


def test_an_uncalibrated_traffic_term_refuses_rather_than_undercounts():
    m = LatencyModel(seconds_per_traffic_unit=None)
    assert m.seconds(10_000) == pytest.approx(SECONDS_FIXED + 10_000 * SECONDS_PER_WORK_UNIT)
    with pytest.raises(RuntimeError, match="not calibrated"):
        m.seconds(10_000, 1)


def test_the_loop_charges_the_traffic_check():
    driver = IDMParams(v0=25.0, T=0.76, s0=2.0, a=0.70, b=2.29)
    fleet = TrafficFleet(ROAD, [Car(1, 0, 160.0, 21.0, 4.5, driver)], mode="reactive")
    log = run(ROAD, Start(s0=40.0, d0=ROAD.dropping.d_center, v0=21.0),
              LoopConfig(t_max=3.0), traffic=fleet)
    model = LatencyModel()
    charged = [pl for pl in log.plans[1:] if pl["traffic_work"] > 0]
    assert charged
    for pl in charged:
        assert pl["latency_s"] >= model.seconds(pl["work_units"], pl["traffic_work"]) - 1e-12
