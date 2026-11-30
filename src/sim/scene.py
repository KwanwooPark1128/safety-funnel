"""Scenes: one seed -> the ego's start and the mainline traffic around it.

Every value drawn here is read from config/exid_merge.yaml (summary statistics
of 6,263 exiD merges into lanes that end) or, for the drivers, from
config/idm_params.yaml through traffic/population.py. scenarios/manifest.yaml
states the contract; DESIGN.md section 4 the reasons.

What one seed draws:
  ego      entry speed, and the length of lane left (the length of an exiD
           acceleration lane that ends). The planner's reference speed is the
           target lane's, which is what the candidate grid's speed offsets are
           measured against (planner/candidates.py, CandidateGrid).
  traffic  per through lane, a density and a speed: lane 0 from the target-lane
           cars at the crossing, lanes 1 and 2 from the whole mainline (outer
           lanes run faster). Each car gets its own exiD driver; lane-0 drivers
           are courteous with exiD's net yielding share (traffic/fleet.py).

How a value is drawn from a distribution exiD summarises by p5/p25/p50/p75/p95:
uniformly in probability between p5 and p95, read off the quantile function
linearly between the recorded quantiles. The manifest's ranges are exactly
those p5-p95; outside them the summary has nothing to interpolate.

Where the cars are. The manifest counts cars on 0.4 km of road, the road's
length; that stretch is centred on the ego. On the road's own [0, 400 m] the
ego, which starts 10-190 m in, would have almost nobody behind it, while in
exiD the merging car had a target-lane follower in 70% of merges. A lane holds
round(density x 0.4 km) cars, all at the lane's speed, none closer to its
leader than its own IDM desired gap at that speed (s0 + v*T). Closer, and the
scene would open with braking no real road shows -- the reason population.py
draws v0 above the starting speed. Subject to that, positions are uniform.

A drawn scene is thrown away and redrawn, and the reason counted, when
  infeasible  no drivable lane change into lane 0 exists from the start: the
              common candidate set through the common envelope, no traffic
              (DESIGN.md section 5.2 found such states within 30 m of the lane
              end). Arm-independent, so no arm is favoured by the selection.
  no_room     a lane's cars do not fit at their desired gaps
  crashes     the traffic run alone for t_max has two cars collide. A reactive
              run would otherwise blame the ego for a crash that happens
              without it (sim/loop.py).
The counts travel with the scene, so the sampler's bias is visible.

The same seed gives the same scene in both traffic modes: the mode is applied
only when the fleet is built.
"""
from __future__ import annotations

from dataclasses import dataclass
from functools import lru_cache
from pathlib import Path

import numpy as np
import yaml

from ..model.params import REFERENCE_CAR, VehicleParams
from ..planner.candidates import CandidateGrid
from ..planner.candidates import generate as candidates
from ..planner.envelope import Envelope
from ..road.road import MergeRoad
from ..traffic.fleet import Car, TrafficFleet, YieldRule, courtesy_probability
from ..traffic.population import sample_driver
from .loop import LoopConfig, Start

CONFIG = Path(__file__).resolve().parents[2] / "config"
QUANTILES = (0.05, 0.25, 0.50, 0.75, 0.95)
KEYS = ("p5", "p25", "p50", "p75", "p95")
REDRAW_REASONS = ("infeasible", "no_room", "crashes")
# The planner's own sampling step (planner/search.py, plan(dt=...)).
SAMPLE_DT = 0.02
# A guard against a bug, not a model value: at the measured rates a scene is
# accepted within a few draws, and hitting this raises instead of looping.
MAX_DRAWS = 1000


@lru_cache(maxsize=1)
def _exid() -> dict:
    with open(CONFIG / "exid_merge.yaml") as fh:
        return yaml.safe_load(fh)


def _q(entry: dict) -> tuple[float, ...]:
    return tuple(float(entry[k]) for k in KEYS)


@dataclass(frozen=True)
class Distributions:
    """The exiD quantiles a scene is drawn from (config/exid_merge.yaml)."""

    entry_speed: tuple[float, ...]        # merges.entry_speed_mps
    lane_left: tuple[float, ...]          # acceleration_lanes.length_m_ending
    density: tuple[float, ...]            # mainline.density_veh_per_km_per_lane
    target_lane_speed: tuple[float, ...]  # accepted_gap.target_lane_speed_mps
    mainline_speed: tuple[float, ...]     # mainline.speed_mps

    @classmethod
    def from_exid(cls) -> "Distributions":
        x = _exid()
        return cls(entry_speed=_q(x["merges"]["entry_speed_mps"]),
                   lane_left=_q(x["acceleration_lanes"]["length_m_ending"]),
                   density=_q(x["mainline"]["density_veh_per_km_per_lane"]),
                   target_lane_speed=_q(x["accepted_gap"]["target_lane_speed_mps"]),
                   mainline_speed=_q(x["mainline"]["speed_mps"]))


def draw(quantiles: tuple[float, ...], rng: np.random.Generator) -> float:
    """One value, uniform in probability over p5-p95, linear between quantiles."""
    return float(np.interp(rng.uniform(QUANTILES[0], QUANTILES[-1]), QUANTILES, quantiles))


def drivable_merge(road: MergeRoad, start: Start, grid: CandidateGrid | None = None,
                   p: VehicleParams = REFERENCE_CAR) -> bool:
    """Whether any candidate into a through lane passes the envelope from `start`."""
    grid = grid or CandidateGrid()
    into = [c for c in candidates(road, s0=start.s0, d0=start.d0, v0=start.v0, acc0=0.0,
                                  v_ref=start.v_ref if start.v_ref is not None else start.v0,
                                  grid=grid)
            if not c.path.target_lane.is_dropping]
    survivors, _ = Envelope(p, road).filter([c.sample(road, dt=SAMPLE_DT, T=grid.horizon)
                                             for c in into])
    return bool(survivors)


def _lane(lane: int, n: int, v: float, window: tuple[float, float], first_id: int,
          courtesy: float, rng: np.random.Generator,
          length: float = REFERENCE_CAR.length) -> list[Car] | None:
    """n cars at speed v inside `window`, front to back, each at least its own
    desired gap behind its leader; None if they do not fit."""
    drivers = [sample_driver(v, rng) for _ in range(n)]
    gaps = [0.0] + [d.s0 + v * d.T for d in drivers[1:]]
    free = (window[1] - window[0]) - n * length - sum(gaps)
    if free < 0.0:
        return None
    # Uniform positions subject to the gaps: the free length cut at n uniform
    # points gives n + 1 slack pieces, one ahead of each car and one at the back.
    slack = np.diff(np.concatenate(([0.0], np.sort(rng.uniform(0.0, free, n)), [free])))
    cars, front = [], window[1]
    for k, driver in enumerate(drivers):
        front -= slack[k] + gaps[k]
        courteous = lane == 0 and bool(rng.random() < courtesy)
        cars.append(Car(id=first_id + k, lane=lane, s=front - 0.5 * length, v=v, length=length,
                        driver=driver, courteous=courteous))
        front -= length
    return cars


def crashes_alone(road: MergeRoad, cars: tuple[Car, ...], t_max: float, dt: float) -> bool:
    """Whether the traffic, with no ego anywhere, has two cars collide within t_max."""
    fleet = TrafficFleet(road, list(cars), mode="non_reactive", yield_rule=YieldRule.from_exid())
    for _ in range(int(round(t_max / dt))):
        if fleet.collisions():
            return True
        fleet.step(dt, None)
    return bool(fleet.collisions())


@dataclass(frozen=True)
class Scene:
    seed: int
    start: Start
    lane_left: float                   # [m] of ending lane ahead of the ego at t = 0
    lane_speed: tuple[float, ...]      # [m/s] per through lane
    lane_density: tuple[float, ...]    # [veh/km] per through lane, as drawn
    cars: tuple[Car, ...]
    redraws: dict

    def fleet(self, road: MergeRoad, mode: str) -> TrafficFleet:
        """A fresh fleet for one run; the loop advances it in place."""
        return TrafficFleet(road, list(self.cars), mode=mode, yield_rule=YieldRule.from_exid())

    def as_row(self) -> dict:
        return {"seed": self.seed, "s0": round(self.start.s0, 2), "v0": round(self.start.v0, 3),
                "v_ref": round(self.start.v_ref, 3), "lane_left": round(self.lane_left, 2),
                "lane_speed": [round(v, 3) for v in self.lane_speed],
                "lane_density": [round(r, 3) for r in self.lane_density],
                "cars_per_lane": [sum(c.lane == i for c in self.cars)
                                  for i in range(len(self.lane_speed))],
                "courteous": sum(c.courteous for c in self.cars),
                "redraws": dict(self.redraws)}


def generate(seed: int, road: MergeRoad | None = None, cfg: LoopConfig | None = None) -> Scene:
    """The scene for `seed`. Deterministic: same seed, same scene, any mode or arm."""
    road = road or MergeRoad()
    cfg = cfg or LoopConfig()
    dist = Distributions.from_exid()
    rng = np.random.default_rng(seed)
    courtesy = courtesy_probability()
    redraws = dict.fromkeys(REDRAW_REASONS, 0)
    n_lanes, span = len(road.through), road.curve.length

    for _ in range(MAX_DRAWS):
        lane_left = draw(dist.lane_left, rng)
        v0 = draw(dist.entry_speed, rng)
        speeds = tuple(draw(dist.target_lane_speed if i == 0 else dist.mainline_speed, rng)
                       for i in range(n_lanes))
        densities = tuple(draw(dist.density, rng) for _ in range(n_lanes))
        s0 = road.drop_at - lane_left
        start = Start(s0=s0, d0=road.dropping.d_center, v0=v0, v_ref=speeds[0])
        window = (s0 - 0.5 * span, s0 + 0.5 * span)

        cars = _traffic(speeds, densities, window, span, courtesy, rng)
        if cars is None:
            redraws["no_room"] += 1
        elif not drivable_merge(road, start, cfg.grid):
            redraws["infeasible"] += 1
        elif crashes_alone(road, cars, cfg.t_max, 1.0 / cfg.tracker_hz):
            redraws["crashes"] += 1
        else:
            return Scene(seed=seed, start=start, lane_left=lane_left, lane_speed=speeds,
                         lane_density=densities, cars=cars, redraws=redraws)
    raise RuntimeError(f"seed {seed}: no valid scene in {MAX_DRAWS} draws ({redraws})")


def _traffic(speeds: tuple[float, ...], densities: tuple[float, ...],
             window: tuple[float, float], span: float, courtesy: float,
             rng: np.random.Generator) -> tuple[Car, ...] | None:
    """Every lane's cars, ids counted from 1; None if any lane does not fit."""
    cars: list[Car] = []
    for i, (v, rho) in enumerate(zip(speeds, densities)):
        lane = _lane(i, int(round(rho * span / 1000.0)), v, window, len(cars) + 1, courtesy, rng)
        if lane is None:
            return None
        cars += lane
    return tuple(cars)
