"""Scenes: one seed -> the ego's start and the mainline traffic around it.

Every value is drawn from what exiD measured. config/exid_scenes.yaml is
written by tools/exid_scene_stats.py from the TRAINING recordings; the length
of lane left comes from config/exid_merge.yaml. scenarios/manifest.yaml states
the contract, DESIGN.md section 4 the reasons, and tools/scene_validation.py
checks the result against the held-out recordings.

Only what exiD measures without bias is used, each for what it measures:
  the ego's neighbours  measured once per merge, where a merging car first
          appears near the start of its lane: its entry speed and the target-
          lane car just ahead and just behind it (gap, speed difference),
          drawn JOINTLY with their measured rank correlations. Each is present
          with the share of merges in which exiD saw one; where it saw none,
          that side of lane 0 stays empty.
  how many other cars   the lane's time-weighted density (every 1 Hz frame,
          empty ones too), drawn per lane: round(density x length) cars on each
          stretch still open. Consecutive-vehicle gaps are NOT used to place
          cars: exiD has them only where a leader is in view and weighted by
          vehicles, so chaining them packed lanes two to three times too densely.
  where they are        no closer to their leader than their own IDM desired gap
          (s0 + v*T), otherwise uniform. Closer, and the scene would open with
          braking no real road shows, the reason population.py draws v0 above
          the starting speed.
  how fast              outward from a car whose speed is drawn, each next car's
          speed differs from its neighbour's by a measured consecutive-vehicle
          speed difference (Spearman with the gap ~0 in exiD, so the in-view
          bias does not reach it), kept inside its lane's measured p1-p99. How
          often that binds is counted with the scene.
  drivers               each car its own exiD driver (traffic/population.py);
          lane-0 drivers yield with exiD's net share (traffic/fleet.py)

The stretch the density fills is the road's length, 0.4 km, centred on the
ego, so there is traffic behind as well as ahead. Lane 0 reaches farther back:
as far as a car closing at the largest speed difference drawn behind a merging
car (exiD p99) can come from within t_max, since no car enters during a run.
The two measured neighbours are placed where they were measured, inside the
stretch or not: a leader 300 m ahead is still the leader whose speed the
planner refers to.

How a value is drawn: a Gaussian copula carries the measured Spearman
correlations (Pearson 2*sin(pi*rho/6) on the normal scale); each margin is then
read off its quantile function, linear between the recorded quantiles and
uniform in probability over p1-p99 (decided 2026-11-30; within p5-p95 only, the
hardest tenth of each margin never appeared). Outside p1-p99 the summary has
nothing to interpolate. The length of lane left comes from 17 lanes, where p1
and p99 mean nothing, and stays within p5-p95.

The planner's reference speed is the target-lane leader's, the speed the grid's
offsets are measured against (planner/candidates.py); without a leader, the
follower's; with neither, the ego's own.

A drawn scene is thrown away and redrawn, and the reason counted, when
  infeasible  no drivable lane change into lane 0 exists from the start: the
              common candidate set through the common envelope, no traffic.
              Arm-independent, so no arm is favoured by the selection.
  no_room     a stretch's cars do not fit at their desired gaps
  crashes     the traffic run alone for t_max has two cars collide: a reactive
              run would otherwise blame the ego for a crash that happens
              without it (sim/loop.py)

The same seed gives the same scene in both traffic modes: the mode is applied
only when the fleet is built.
"""
from __future__ import annotations

from dataclasses import dataclass
from functools import lru_cache
from pathlib import Path

import numpy as np
import yaml
from scipy.stats import norm

from ..model.frames import body_extents
from ..model.params import REFERENCE_CAR, VehicleParams
from ..planner.candidates import CandidateGrid
from ..planner.candidates import generate as candidates
from ..planner.envelope import Envelope
from ..road.road import MergeRoad
from ..traffic.fleet import Car, TrafficFleet, YieldRule, courtesy_probability
from ..traffic.idm import IDMParams
from ..traffic.population import sample_driver
from .loop import LoopConfig, Start

CONFIG = Path(__file__).resolve().parents[2] / "config"
LEVELS = (0.01, 0.05, 0.10, 0.25, 0.50, 0.75, 0.90, 0.95, 0.99)
KEYS = ("p1", "p5", "p10", "p25", "p50", "p75", "p90", "p95", "p99")
ENTRY = ("v_entry", "lead_gap", "lead_dv", "rear_gap", "rear_dv")
REDRAW_REASONS = ("infeasible", "no_room", "crashes")
# The planner's own sampling step (planner/search.py, plan(dt=...)).
SAMPLE_DT = 0.02
# The stretch the traffic is drawn over, centred on the ego (config/constants.md
# section 4a). It was the road's length, 400 m; the road was lengthened so that
# no run reaches its end (road/road.py, LENGTH), and the scenes are kept as drawn.
STRETCH = 400.0
# A guard against a bug, not a model value: at the measured rates a scene is
# accepted within a few draws, and hitting this raises instead of looping.
MAX_DRAWS = 1000


@lru_cache(maxsize=None)
def _yaml(name: str) -> dict:
    with open(CONFIG / name) as fh:
        return yaml.safe_load(fh)


def _q(entry: dict, keys=KEYS) -> tuple[float, ...]:
    return tuple(float(entry[k]) for k in keys)


def quantile(q: tuple[float, ...], u, levels=LEVELS):
    """The quantile function at u in [0, 1], squeezed onto the outermost recorded levels."""
    return np.interp(levels[0] + (levels[-1] - levels[0]) * np.asarray(u, dtype=float), levels, q)


def draw(q: tuple[float, ...], rng: np.random.Generator, levels=LEVELS) -> float:
    """One value, uniform in probability between the outermost levels, linear between."""
    return float(quantile(q, rng.uniform(0.0, 1.0), levels))


def copula(spearman, rng: np.random.Generator) -> np.ndarray:
    """Uniforms on (0, 1) with the given Spearman rank correlations."""
    r = 2.0 * np.sin(np.pi * np.asarray(spearman, dtype=float) / 6.0)
    w, v = np.linalg.eigh(r)                   # nearest correlation matrix, if needed
    r = (v * np.maximum(w, 1e-9)) @ v.T
    d = np.sqrt(np.diag(r))
    r = r / np.outer(d, d)
    return norm.cdf(np.linalg.cholesky(r) @ rng.standard_normal(r.shape[0]))


@dataclass(frozen=True)
class LaneStats:
    """One lane class (config/exid_scenes.yaml, following.*)."""

    density: tuple[float, ...]       # veh/km/lane, time-weighted
    dv: tuple[float, ...]            # follower speed - leader speed, consecutive vehicles
    speed: tuple[float, ...]

    @classmethod
    def read(cls, f: dict) -> "LaneStats":
        return cls(density=_q(f["density_veh_per_km_per_lane"]), dv=_q(f["dv_mps"]),
                   speed=_q(f["speed_mps"]))


@dataclass(frozen=True)
class Distributions:
    """Everything a scene is drawn from."""

    lane_left: tuple[float, ...]     # exid_merge: acceleration_lanes.length_m_ending
    entry: dict                      # name -> quantiles, in ENTRY order
    entry_rho: np.ndarray            # Spearman matrix, ENTRY order
    lead_present: float
    rear_present: float
    target: LaneStats
    other: LaneStats

    @classmethod
    def from_exid(cls) -> "Distributions":
        s = _yaml("exid_scenes.yaml")["training"]
        e = s["entry"]
        if tuple(e["spearman"]["order"]) != ENTRY:
            raise ValueError("config/exid_scenes.yaml: entry correlations in an unexpected order")
        lanes = _yaml("exid_merge.yaml")["acceleration_lanes"]["length_m_ending"]
        return cls(lane_left=_q(lanes, ("p5", "p25", "p50", "p75", "p95")),
                   entry={"v_entry": _q(e["v_entry_mps"]), "lead_gap": _q(e["lead_gap_m"]),
                          "lead_dv": _q(e["lead_dv_mps"]), "rear_gap": _q(e["rear_gap_m"]),
                          "rear_dv": _q(e["rear_dv_mps"])},
                   entry_rho=np.array(e["spearman"]["matrix"], dtype=float),
                   lead_present=float(e["lead_present"]), rear_present=float(e["rear_present"]),
                   target=LaneStats.read(s["following"]["target_lane"]),
                   other=LaneStats.read(s["following"]["other_lanes"]))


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


def crashes_alone(road: MergeRoad, cars: tuple[Car, ...], t_max: float, dt: float) -> bool:
    """Whether the traffic, with no ego anywhere, has two cars collide within t_max."""
    fleet = TrafficFleet(road, list(cars), mode="non_reactive", yield_rule=YieldRule.from_exid())
    for _ in range(int(round(t_max / dt))):
        if fleet.collisions():
            return True
        fleet.step(dt, None)
    return bool(fleet.collisions())


def _desired_gap(driver: IDMParams, v: float) -> float:
    return driver.s0 + v * driver.T


class _Draws:
    """The seed's random stream, plus the count of speeds held inside their range."""

    def __init__(self, rng: np.random.Generator):
        self.rng, self.clipped = rng, 0

    def speeds(self, v_from: float, n: int, stats: LaneStats, sign: float) -> list[float]:
        """n speeds outward from v_from: each the last one plus sign x a measured
        follower-minus-leader difference (+1 going back, -1 going forward)."""
        out, v = [], v_from
        lo, hi = stats.speed[0], stats.speed[-1]
        for _ in range(n):
            v = v + sign * draw(stats.dv, self.rng)
            if not lo <= v <= hi:
                self.clipped += 1
                v = min(max(v, lo), hi)
            out.append(v)
        return out


def _stretch(lo: float, hi: float, speeds: list[float], drivers: list[IDMParams],
             gap_to: float, length: float, rng: np.random.Generator) -> list[float] | None:
    """Centres for cars ordered from `hi` down to `lo`, uniform subject to each
    follower's desired gap; `gap_to` is the desired gap the car just past `lo`
    keeps to the last of them (0 if nobody is there). None if they do not fit."""
    n = len(speeds)
    gaps = [0.0] + [_desired_gap(d, v) for d, v in zip(drivers[1:], speeds[1:])] + [gap_to]
    free = (hi - lo) - n * length - sum(gaps)
    if free < 0.0:
        return None
    slack = np.diff(np.concatenate(([0.0], np.sort(rng.uniform(0.0, free, n)), [free])))
    centres, front = [], hi
    for k in range(n):
        front -= slack[k] + gaps[k]
        centres.append(front - 0.5 * length)
        front -= length
    return centres


@dataclass(frozen=True)
class Scene:
    seed: int
    start: Start
    lane_left: float                 # [m] of ending lane ahead of the ego at t = 0
    entry: dict                      # the drawn lead/rear gaps and speed differences
    lane_density: tuple[float, ...]  # [veh/km] per through lane, as drawn
    cars: tuple[Car, ...]
    clipped_speeds: int              # speeds held inside their lane's p1-p99
    redraws: dict

    def fleet(self, road: MergeRoad, mode: str) -> TrafficFleet:
        """A fresh fleet for one run; the loop advances it in place."""
        return TrafficFleet(road, list(self.cars), mode=mode, yield_rule=YieldRule.from_exid())

    def as_row(self) -> dict:
        return {"seed": self.seed, "s0": round(self.start.s0, 2), "v0": round(self.start.v0, 3),
                "v_ref": round(self.start.v_ref, 3), "lane_left": round(self.lane_left, 2),
                "entry": {k: (None if x is None else round(x, 3)) for k, x in self.entry.items()},
                "lane_density": [round(r, 2) for r in self.lane_density],
                "cars_per_lane": [sum(c.lane == i for c in self.cars)
                                  for i in range(len(self.lane_density))],
                "courteous": sum(c.courteous for c in self.cars),
                "clipped_speeds": self.clipped_speeds, "redraws": dict(self.redraws)}


def _lane_zero(x: dict, has_lead: bool, has_rear: bool, rho: float, s0: float,
               window: tuple[float, float], stats: LaneStats, draws: _Draws,
               fore: float, aft: float, length: float):
    """(centre, speed, driver) of every lane-0 car, or None if they do not fit."""
    rng, v0 = draws.rng, x["v_entry"]
    cars = []
    if has_lead:
        v_lead = v0 + x["lead_dv"]
        lead_rear = s0 + fore + x["lead_gap"]
        d_lead = sample_driver(v_lead, rng)
        cars.append((lead_rear + 0.5 * length, v_lead, d_lead))
        # Ahead of the leader, its leaders, the frontmost first.
        lo = lead_rear + length
        n = int(round(rho * max(window[1] - lo, 0.0) / 1000.0))
        v = draws.speeds(v_lead, n, stats, -1.0)[::-1]
        d = [sample_driver(a, rng) for a in v]
        if v:
            c = _stretch(lo, window[1], v, d, _desired_gap(d_lead, v_lead), length, rng)
            if c is None:
                return None
            cars += list(zip(c, v, d))
    if has_rear:
        v_rear = v0 + x["rear_dv"]
        rear_front = s0 - aft - x["rear_gap"]
        d_rear = sample_driver(v_rear, rng)
        cars.append((rear_front - 0.5 * length, v_rear, d_rear))
        # Behind the follower, its followers, the nearest first.
        hi = rear_front - length
        n = int(round(rho * max(hi - window[0], 0.0) / 1000.0))
        v = draws.speeds(v_rear, n, stats, +1.0)
        d = [sample_driver(a, rng) for a in v]
        if v:
            # The nearest follower keeps its own desired gap behind the rear car.
            c = _stretch(window[0], hi - _desired_gap(d[0], v[0]), v, d, 0.0, length, rng)
            if c is None:
                return None
            cars += list(zip(c, v, d))
    return cars


def _other_lane(rho: float, window: tuple[float, float], stats: LaneStats, draws: _Draws,
                length: float):
    rng = draws.rng
    n = int(round(rho * (window[1] - window[0]) / 1000.0))
    if n == 0:
        return []
    v = [draw(stats.speed, rng)]
    v += draws.speeds(v[0], n - 1, stats, +1.0)            # front to back
    d = [sample_driver(a, rng) for a in v]
    c = _stretch(window[0], window[1], v, d, 0.0, length, rng)
    return None if c is None else list(zip(c, v, d))


def generate(seed: int, road: MergeRoad | None = None, cfg: LoopConfig | None = None,
             p: VehicleParams = REFERENCE_CAR) -> Scene:
    """The scene for `seed`. Deterministic: same seed, same scene, any mode or arm."""
    road = road or MergeRoad()
    cfg = cfg or LoopConfig()
    dist = Distributions.from_exid()
    draws = _Draws(np.random.default_rng(seed))
    rng = draws.rng
    courtesy = courtesy_probability()
    redraws = dict.fromkeys(REDRAW_REASONS, 0)
    fore, aft, _ = body_extents(p)
    length, span = REFERENCE_CAR.length, STRETCH

    for _ in range(MAX_DRAWS):
        lane_left = draw(dist.lane_left, rng, levels=(0.05, 0.25, 0.50, 0.75, 0.95))
        u = copula(dist.entry_rho, rng)
        x = {k: float(quantile(dist.entry[k], u[i])) for i, k in enumerate(ENTRY)}
        has_lead = bool(rng.random() < dist.lead_present)
        has_rear = bool(rng.random() < dist.rear_present)
        densities = tuple(draw(dist.target.density if i == 0 else dist.other.density, rng)
                          for i in range(len(road.through)))
        s0, v0 = road.drop_at - lane_left, x["v_entry"]
        window = (s0 - 0.5 * span, s0 + 0.5 * span)
        # Lane 0 reaches back as far as a car closing at the largest speed
        # difference drawn behind a merging car can come from within t_max.
        window0 = (s0 - max(0.5 * span, cfg.t_max * dist.entry["rear_dv"][-1]), window[1])

        lanes = [_lane_zero(x, has_lead, has_rear, densities[0], s0, window0, dist.target,
                            draws, fore, aft, length)]
        lanes += [_other_lane(rho, window, dist.other, draws, length) for rho in densities[1:]]
        if any(lane is None for lane in lanes):
            redraws["no_room"] += 1
            continue

        v_ref = v0 + x["lead_dv"] if has_lead else v0 + x["rear_dv"] if has_rear else v0
        start = Start(s0=s0, d0=road.dropping.d_center, v0=v0, v_ref=v_ref)
        cars, k = [], 1
        for i, lane in enumerate(lanes):
            for s, v, driver in sorted(lane, key=lambda c: -c[0]):
                cars.append(Car(id=k, lane=i, s=s, v=v, length=length, driver=driver,
                                courteous=i == 0 and bool(rng.random() < courtesy)))
                k += 1
        cars = tuple(cars)
        if not drivable_merge(road, start, cfg.grid):
            redraws["infeasible"] += 1
        elif crashes_alone(road, cars, cfg.t_max, 1.0 / cfg.tracker_hz):
            redraws["crashes"] += 1
        else:
            entry = {"lead_gap": x["lead_gap"] if has_lead else None,
                     "lead_dv": x["lead_dv"] if has_lead else None,
                     "rear_gap": x["rear_gap"] if has_rear else None,
                     "rear_dv": x["rear_dv"] if has_rear else None}
            return Scene(seed=seed, start=start, lane_left=lane_left, entry=entry,
                         lane_density=densities, cars=cars, clipped_speeds=draws.clipped,
                         redraws=redraws)
    raise RuntimeError(f"seed {seed}: no valid scene in {MAX_DRAWS} draws ({redraws})")
