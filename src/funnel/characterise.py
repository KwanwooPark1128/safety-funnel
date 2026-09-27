"""Open-loop tracking of ONE plan over its whole horizon: the raw material of the margin.

In the closed loop the plan is replaced every 0.1 s, so deviation from any one
plan never gets to grow. The gap check, though, asks a question about the
WHOLE horizon: if I commit to this plan, where could the car actually be in 3 s?
That is answered by tracking one plan to its end with the same plant, tracker
and sensor the loop uses, and recording

    e_lat(t) = d(t) - d_plan(s(t))    geometric: off the path, at the s reached
    e_lon(t) = s(t) - s_plan(t)       lateness: behind or ahead of schedule

Both CoG (src/model/frames.py). The quantile fit that turns these into a
margin is fit.py (week 7); this module only measures.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from ..model.params import REFERENCE_CAR, VehicleParams
from ..planner.candidates import Sampled
from ..road.road import MergeRoad
from ..sim.plant import Plant, PlantConfig
from ..sim.sensor import NoiseLevel, Sensor
from ..tracker import Reference, SpeedController, StanleyGains, stanley


@dataclass(frozen=True)
class Deviation:
    t: np.ndarray
    e_lat: np.ndarray
    e_lon: np.ndarray

    @property
    def max_lat(self) -> float:
        return float(np.max(np.abs(self.e_lat)))

    @property
    def max_lon(self) -> float:
        return float(np.max(np.abs(self.e_lon)))


def track_plan(road: MergeRoad, sam: Sampled, noise: NoiseLevel, seed: int,
               p: VehicleParams = REFERENCE_CAR, plant_cfg: PlantConfig = PlantConfig(),
               gains: StanleyGains = StanleyGains(), plant_hz: float = 200.0,
               tracker_hz: float = 50.0) -> Deviation:
    """Follow `sam` from its first state to its end. No replanning, no latency."""
    ref = Reference.from_sampled(sam, t0=0.0)
    plant = Plant(p, plant_cfg)
    # Start exactly on the plan: position, heading along the path, its speed,
    # and the yaw rate its initial curvature implies.
    v0 = float(sam.v[0])
    plant.reset([float(sam.x[0]), float(sam.y[0]), float(sam.psi[0]), v0, 0.0,
                 v0 * float(sam.kappa[0])],
                delta0=float(np.arctan(p.L * sam.kappa[0])))
    every = int(round(plant_hz / tracker_hz))
    h = 1.0 / plant_hz
    sensor = Sensor(noise, seed, every * h)
    speed = SpeedController(p)

    n = int(round(float(sam.t[-1]) * plant_hz))
    t_log, lat, lon = [], [], []
    a_cmd = delta_cmd = 0.0
    for k in range(n + 1):
        if k % every == 0:
            t = k * h
            obs = sensor.measure(plant.x)
            delta_cmd = stanley(obs, ref, road, p, gains).delta_cmd
            a_cmd, _ = speed(obs[3], ref, t, every * h)
            s, d = road.to_frenet(float(plant.x[0]), float(plant.x[1]))
            s_plan, _, _ = ref.at_time(t)
            d_plan, _, _ = ref.at_s(s)
            t_log.append(t)
            lat.append(d - d_plan)
            lon.append(s - s_plan)
        plant.step(a_cmd, delta_cmd)
    return Deviation(t=np.array(t_log), e_lat=np.array(lat), e_lon=np.array(lon))
