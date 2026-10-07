"""Mainline traffic: IDM cars in the through lanes, stepped alongside the ego.

Each car follows the nearest car ahead in its own lane under IDM
(src/traffic/idm.py) with its own exiD-drawn driver (population.py). Cars never
change lane (scenarios/manifest.yaml: all three lanes are occupied, so moving
over is not on offer).

Two modes, differing ONLY in whether traffic can see the ego:
  reactive      a car treats the ego as its leader once the ego's body reaches
                into its lane and is ahead of it -- the reflex the exiD-fitted
                IDM describes. A courteous car (yielding layer, below) also
                eases off before that, as exiD's yielding drivers did.
  non_reactive  the ego is invisible: traffic evolves as if it were not there,
                so a car can drive into it.

Braking is capped at mu*g, the same friction limit the ego lives under
(src/model/params.py); IDM alone can ask for more when a gap collapses.

Positions are lane-aligned: `s` is the centre of the car, which spans
s +- length/2. The ego is passed in as an EgoView of its TRUE body.
"""
from __future__ import annotations

from dataclasses import dataclass, replace
from functools import lru_cache
from pathlib import Path

import numpy as np
import yaml

from ..model.params import REFERENCE_CAR
from ..road.road import MergeRoad
from .idm import IDMParams, idm_accel

MODES = ("reactive", "non_reactive")
CONFIG = Path(__file__).resolve().parents[2] / "config"


@dataclass(frozen=True)
class Car:
    id: int
    lane: int              # through-lane index
    s: float               # centre [m]
    v: float               # [m/s]
    length: float          # [m]
    driver: IDMParams
    courteous: bool = False  # hidden from the ego: it sees behaviour, not intent
    a: float = 0.0         # acceleration applied over the last step [m/s^2]
    width: float = REFERENCE_CAR.width   # [m]

    @property
    def front(self) -> float:
        return self.s + 0.5 * self.length

    @property
    def rear(self) -> float:
        return self.s - 0.5 * self.length


@dataclass(frozen=True)
class EgoView:
    """The ego's true body, as traffic would see it."""

    s: float          # CoG along the road [m]
    d: float          # CoG lateral offset [m]
    v: float          # [m/s]
    fore: float       # CoG to the front of the body, along the lane [m]
    aft: float        # CoG to the back of the body, along the lane [m]
    half_lat: float   # half the body's extent across the lane [m]


@dataclass(frozen=True)
class Actor:
    """What the ego's planner may know about a car: where it is and how fast."""

    id: int
    lane: int
    s: float
    v: float
    length: float


@lru_cache(maxsize=1)
def _exid_yielding() -> dict:
    with open(CONFIG / "exid_merge.yaml") as fh:
        return yaml.safe_load(fh)["yielding"]


def courtesy_probability() -> float:
    """Share of target-lane drivers who yield, net of ordinary speed wobble.

    exiD: the follower braked while its own leader did not in 2.0% of merges;
    the same test on cars with nobody beside them gives 0.5%. IDM traffic has
    no wobble, so only the difference, 1.5%, is yielding to add.
    """
    y = _exid_yielding()
    return (y["braked_while_own_leader_did_not"]["fraction"]
            - y["background_braked_while_own_leader_did_not"]["fraction"])


@dataclass(frozen=True)
class YieldRule:
    """exiD's yielding drivers (config/exid_merge.yaml, yielding.yielders).

    A courteous car in the lane next to the ending lane eases off at `decel`
    while the ego is ahead of it by at most `max_gap` and the ego's body has
    come within `body_to_line` of the line between them. Once the body crosses
    the line the car is following the ego under IDM anyway.

    From the 71 exiD yielders, at the moment each started braking:
      decel         median of their deepest deceleration (0.61 m/s^2: easing
                    off, not braking hard)
      max_gap       95th percentile of how far ahead the merging car was
      body_to_line  median of how close its body was to the line. Over half of
                    them were already braking when the 3 s window opened, so
                    exiD cannot say how EARLY yielding starts; the median is
                    where half had begun.
    """

    decel: float          # [m/s^2], positive
    max_gap: float        # [m] bumper to bumper, ego ahead
    body_to_line: float   # [m]

    @classmethod
    def from_exid(cls) -> "YieldRule":
        y = _exid_yielding()["yielders"]
        return cls(decel=-float(y["min_acc_mps2"]["p50"]),
                   max_gap=float(y["gap_to_merging_car_at_onset_m"]["p95"]),
                   body_to_line=float(y["merging_car_body_to_line_at_onset_m"]["p50"]))


class TrafficFleet:
    def __init__(self, road: MergeRoad, cars: list[Car], mode: str = "reactive",
                 yield_rule: YieldRule | None = None,
                 brake_cap: float = REFERENCE_CAR.mu * REFERENCE_CAR.g):
        if mode not in MODES:
            raise ValueError(f"mode must be one of {MODES}, got {mode!r}")
        if len({c.id for c in cars}) != len(cars):
            raise ValueError("car ids must be unique")
        self.road, self.mode, self.yield_rule, self.brake_cap = road, mode, yield_rule, brake_cap
        self.cars = list(cars)

    # ------------------------------------------------------------------ #
    def observe(self) -> tuple[Actor, ...]:
        return tuple(Actor(c.id, c.lane, c.s, c.v, c.length) for c in self.cars)

    def _ego_in_lane(self, ego: EgoView, lane: int) -> bool:
        d = self.road.through[lane].d_center
        return abs(ego.d - d) < 0.5 * self.road.lane_width + ego.half_lat

    def _ego_body_to_line(self, ego: EgoView) -> float:
        """Gap between the ego's left body edge and lane 0's right line [m]."""
        line = self.road.through[0].d_center - 0.5 * self.road.lane_width
        return line - (ego.d + ego.half_lat)

    def accelerations(self, ego: EgoView | None) -> np.ndarray:
        out = np.empty(len(self.cars))
        sees_ego = ego is not None and self.mode == "reactive"
        for i, car in enumerate(self.cars):
            gap, v_lead = np.inf, car.v
            for other in self.cars:
                if other.lane == car.lane and other.s > car.s and other.rear - car.front < gap:
                    gap, v_lead = other.rear - car.front, other.v
            if sees_ego and self._ego_in_lane(ego, car.lane):
                ego_gap = (ego.s - ego.aft) - car.front
                ego_ahead = ego.s > car.s
                # Alongside and overlapping is a collision the loop will end;
                # until then IDM sees no room at all.
                if ego_ahead and ego_gap < gap:
                    gap, v_lead = max(ego_gap, 0.0), ego.v
            a = float(idm_accel(car.v, gap, car.v - v_lead, car.driver))
            if (sees_ego and car.courteous and self.yield_rule is not None and car.lane == 0
                    and ego.s > car.s
                    and (ego.s - ego.aft) - car.front <= self.yield_rule.max_gap
                    and self._ego_body_to_line(ego) <= self.yield_rule.body_to_line):
                a = min(a, -self.yield_rule.decel)
            out[i] = max(a, -self.brake_cap)
        return out

    def collisions(self) -> list[tuple[int, int]]:
        """(follower id, leader id) for every pair of traffic cars that overlap.

        Cars never leave their lane, so only same-lane pairs can touch.
        """
        out = []
        by_lane: dict[int, list[Car]] = {}
        for car in self.cars:
            by_lane.setdefault(car.lane, []).append(car)
        for cars in by_lane.values():
            cars.sort(key=lambda c: c.s)
            for back, front in zip(cars, cars[1:]):
                if front.rear < back.front:
                    out.append((back.id, front.id))
        return out

    def step(self, dt: float, ego: EgoView | None) -> None:
        """Advance every car by dt from the current state (synchronous update).

        Ballistic, with speed floored at zero: a car that would stop within the
        step stops where it stops, instead of reversing.
        """
        acc = self.accelerations(ego)
        new = []
        for car, a in zip(self.cars, acc):
            v1 = car.v + a * dt
            if v1 >= 0.0:
                ds = car.v * dt + 0.5 * a * dt * dt
            else:
                v1, ds = 0.0, -car.v * car.v / (2.0 * a)
            new.append(replace(car, s=car.s + ds, v=v1, a=float(a)))
        self.cars = new
