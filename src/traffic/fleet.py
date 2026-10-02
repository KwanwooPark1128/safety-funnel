"""Closed-loop mainline fleet, separate from the ego's CV prediction model.

Every vehicle follows the nearest mainline leader using ``idm_accel``.  In
reactive mode only, the ego can become a leader after its footprint overlaps
the vehicle's lane area.  A deliberately simple, optional anticipatory rule represents
the rare exiD pre-crossing brake; its conditional trigger and magnitude are
scenario assumptions, not a fit to individual exiD yielding trajectories.

All accelerations are computed from one old-state snapshot before any vehicle
is advanced.  ``clone`` lets every arm and mode start from identical traffic.
"""
from __future__ import annotations

from dataclasses import dataclass, replace
import math
from numbers import Integral
from typing import Literal, Sequence

from ..road.road import MergeRoad
from .actors import TrafficActor
from .idm import IDMParams, idm_accel

TrafficMode = Literal["reactive", "non_reactive"]
COURTESY_PROXY_VERSION = "provisional_indicator_drift_drop_window_v1"


def _finite(name: str, value: float) -> float:
    try:
        result = float(value)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"{name} must be finite.") from exc
    if not math.isfinite(result):
        raise ValueError(f"{name} must be finite.")
    return result


@dataclass(frozen=True)
class TrafficVehicle:
    """True traffic state and hidden driver properties, never passed to planner.

    ``s_m`` is the geometric-centre lane arc length.  Mainline actors stay in
    their lane: no MOBIL or courtesy lane changes are modelled.  Width defaults
    to the project's assumed reference-car width, not an exiD width fit.
    """

    actor_id: str
    lane_index: int
    s_m: float
    v_mps: float
    length_m: float
    params: IDMParams
    courteous: bool = False
    width_m: float = 1.8

    def __post_init__(self) -> None:
        if not isinstance(self.actor_id, str) or not self.actor_id.strip():
            raise ValueError("actor_id must be a non-empty string.")
        if isinstance(self.lane_index, bool) or not isinstance(self.lane_index, Integral):
            raise ValueError("lane_index must be an integer.")
        object.__setattr__(self, "lane_index", int(self.lane_index))
        if not isinstance(self.params, IDMParams):
            raise TypeError("params must be IDMParams.")
        if not isinstance(self.courteous, bool):
            raise ValueError("courteous must be a bool.")
        for name in ("s_m", "v_mps", "length_m", "width_m"):
            object.__setattr__(self, name, _finite(name, getattr(self, name)))
        if self.v_mps < 0.0 or self.length_m <= 0.0 or self.width_m <= 0.0:
            raise ValueError("speed must be non-negative and body dimensions positive.")
        for name, value in self.params.as_dict().items():
            if not math.isfinite(value) or value <= 0.0:
                raise ValueError(f"IDM parameter {name} must be finite and positive.")


def minimum_same_lane_clearance(
    vehicles: Sequence[TrafficVehicle],
) -> tuple[float, tuple[str, str]] | None:
    """Closest bumper gap among pairs of mainline actors, or None for no pair.

    A gap of zero is contact. Negative lane indices are off the mainline and
    excluded. Every same-lane pair is checked because actors may have different
    lengths. This is a state-sample check, not a continuous-time collision
    guarantee.
    """
    values = tuple(vehicles)
    minimum: tuple[float, tuple[str, str]] | None = None
    for i, first in enumerate(values):
        if first.lane_index < 0:
            continue
        for second in values[i + 1:]:
            if second.lane_index != first.lane_index:
                continue
            clearance = (abs(first.s_m - second.s_m)
                         - 0.5 * (first.length_m + second.length_m))
            pair = tuple(sorted((first.actor_id, second.actor_id)))
            if minimum is None or (clearance, pair) < minimum:
                minimum = (clearance, pair)
    return minimum


def first_vehicle_contact(
    vehicles: Sequence[TrafficVehicle],
) -> tuple[str, str] | None:
    """Return the most overlapped mainline pair at this sampled instant."""
    closest = minimum_same_lane_clearance(vehicles)
    return None if closest is None or closest[0] > 0.0 else closest[1]


@dataclass(frozen=True)
class TrafficUpdate:
    actor_id: str
    leader_id: str | None
    baseline_accel_mps2: float
    idm_accel_mps2: float
    applied_accel_mps2: float
    ego_as_leader: bool
    anticipatory_yield: bool
    ego_induced_decel_mps2: float
    bumper_gap_m: float | None
    courtesy_eligible: bool = False
    courtesy_blockers: tuple[str, ...] = ()


@dataclass(frozen=True)
class FleetStep:
    updates: tuple[TrafficUpdate, ...]

    @property
    def induced_deceleration_mps2(self) -> float:
        """Sum of positive instantaneous ego-induced deceleration differences."""
        return sum(update.ego_induced_decel_mps2 for update in self.updates)


class TrafficFleet:
    """Mutable fleet that advances mainline actors synchronously under IDM."""

    def __init__(self, vehicles: Sequence[TrafficVehicle],
                 mode: TrafficMode = "reactive", *,
                 brake_limit_mps2: float = 8.0,
                 courtesy_decel_mps2: float = 0.5,
                 yield_window_s: float = 3.0,
                 courtesy_enabled: bool = True) -> None:
        if mode not in ("reactive", "non_reactive"):
            raise ValueError("mode must be 'reactive' or 'non_reactive'.")
        values = tuple(vehicles)
        if any(not isinstance(vehicle, TrafficVehicle) for vehicle in values):
            raise TypeError("vehicles must contain TrafficVehicle values.")
        if len({v.actor_id for v in values}) != len(values):
            raise ValueError("traffic actor IDs must be unique.")
        if not isinstance(courtesy_enabled, bool):
            raise ValueError("courtesy_enabled must be a bool.")
        self.courtesy_enabled = courtesy_enabled
        self.vehicles = values
        self.mode = mode
        self.brake_limit_mps2 = _finite("brake_limit_mps2", brake_limit_mps2)
        self.courtesy_decel_mps2 = _finite("courtesy_decel_mps2", courtesy_decel_mps2)
        self.yield_window_s = _finite("yield_window_s", yield_window_s)
        if min(self.brake_limit_mps2, self.courtesy_decel_mps2, self.yield_window_s) <= 0.0:
            raise ValueError("fleet braking and yielding parameters must be positive.")

    def clone(self, *, mode: TrafficMode | None = None) -> TrafficFleet:
        """Independent mutable state with the same vehicles and hidden drivers."""
        return TrafficFleet(
            self.vehicles, self.mode if mode is None else mode,
            brake_limit_mps2=self.brake_limit_mps2,
            courtesy_decel_mps2=self.courtesy_decel_mps2,
            yield_window_s=self.yield_window_s,
            courtesy_enabled=self.courtesy_enabled,
        )

    def snapshot(self) -> tuple[TrafficActor, ...]:
        """Observable states only; true IDM parameters and courtesy stay hidden."""
        return tuple(TrafficActor(v.actor_id, v.lane_index, v.s_m, v.v_mps,
                                  v.length_m) for v in self.vehicles)

    def step(self, dt_s: float, *, ego_s_m: float, ego_d_m: float,
             ego_v_mps: float, ego_length_m: float, road: MergeRoad,
             ego_indicator_on: bool = False,
             ego_d_rate_mps: float = 0.0,
             ego_width_m: float = 1.8,
             ego_aft_m: float | None = None) -> FleetStep:
        """Advance a fleet from one synchronized state snapshot.

        ``ego_s_m`` is the ego CoG coordinate.  Pass its projected rear body
        extent as ``ego_aft_m`` for the reactive follower's bumper gap; the
        half-length default supports a generic centred vehicle caller.
        ``ego_indicator_on`` and ``ego_d_rate_mps`` are observable intention
        cues.  Without both, the anticipatory layer is inactive.  Its 3 s
        window and 0.5 m/s² brake are explicit proxies based on the exiD event
        definition, not a validated conditional driver response model.
        """
        dt = _finite("dt_s", dt_s)
        ego_s = _finite("ego_s_m", ego_s_m)
        ego_d = _finite("ego_d_m", ego_d_m)
        ego_v = _finite("ego_v_mps", ego_v_mps)
        ego_length = _finite("ego_length_m", ego_length_m)
        ego_width = _finite("ego_width_m", ego_width_m)
        ego_aft = (0.5 * ego_length if ego_aft_m is None
                   else _finite("ego_aft_m", ego_aft_m))
        ego_d_rate = _finite("ego_d_rate_mps", ego_d_rate_mps)
        if (dt <= 0.0 or ego_v < 0.0 or ego_length <= 0.0
                or ego_width <= 0.0 or ego_aft <= 0.0):
            raise ValueError("step, ego speed, and ego dimensions are invalid.")
        if not isinstance(ego_indicator_on, bool):
            raise ValueError("ego_indicator_on must be a bool.")
        if not isinstance(road, MergeRoad):
            raise TypeError("road must be MergeRoad.")

        lanes = {lane.index: lane for lane in road.through}
        for vehicle in self.vehicles:
            if vehicle.lane_index not in lanes:
                raise ValueError(f"traffic lane {vehicle.lane_index} is not a through lane.")

        # Decide every acceleration from the OLD state.  In particular a
        # follower must not see its leader already moved one time step ahead.
        updates: list[TrafficUpdate] = []
        next_vehicles: list[TrafficVehicle] = []
        for vehicle in self.vehicles:
            ahead = (other for other in self.vehicles
                     if other.lane_index == vehicle.lane_index
                     and other.actor_id != vehicle.actor_id
                     and other.s_m > vehicle.s_m)
            leader = min(ahead, key=lambda other: other.s_m, default=None)
            if leader is None:
                baseline_gap, baseline_dv = math.inf, 0.0
            else:
                baseline_gap = (leader.s_m - 0.5 * leader.length_m
                                - vehicle.s_m - 0.5 * vehicle.length_m)
                baseline_dv = vehicle.v_mps - leader.v_mps
            baseline_a = float(idm_accel(vehicle.v_mps, baseline_gap,
                                         baseline_dv, vehicle.params))

            lane = lanes[vehicle.lane_index]
            # This is lane-area occupancy, not literal body-to-body contact.
            # Drivers can react as soon as the ego commits into their lane;
            # the earlier cue remains in the provisional intent layer.
            lateral_overlap = (abs(ego_d - lane.d_center)
                               <= 0.5 * (ego_width + lane.width))
            ego_ahead = ego_s > vehicle.s_m
            ego_as_leader = False
            chosen_gap, chosen_dv = baseline_gap, baseline_dv
            leader_id = None if leader is None else leader.actor_id
            if self.mode == "reactive" and lateral_overlap and ego_ahead:
                ego_gap = (ego_s - ego_aft
                           - vehicle.s_m - 0.5 * vehicle.length_m)
                if ego_gap < baseline_gap:
                    chosen_gap, chosen_dv = ego_gap, vehicle.v_mps - ego_v
                    leader_id = "ego"
                    ego_as_leader = True
            idm_a = float(idm_accel(vehicle.v_mps, chosen_gap,
                                    chosen_dv, vehicle.params))

            # This event selector is deliberately narrow.  The measured 2.0%
            # aggregate is a proposed Bernoulli prior for ``courteous`` at
            # scenario creation; it does not identify conditional triggers.
            remaining = road.drop_at - ego_s
            relative_s = ego_s - vehicle.s_m
            if self.mode != "reactive":
                courtesy_blockers = ("ego_invisible_mode",)
            elif not self.courtesy_enabled:
                courtesy_blockers = ("courtesy_disabled",)
            elif not vehicle.courteous:
                courtesy_blockers = ("not_courteous",)
            else:
                courtesy_blockers = tuple(name for name, passed in (
                    ("not_target_lane", vehicle.lane_index == 0),
                    ("already_overlapping", not lateral_overlap),
                    ("no_indicator", ego_indicator_on),
                    ("no_positive_lateral_motion", ego_d_rate > 0.0),
                    ("ego_not_ahead", ego_ahead),
                    ("ego_not_right_of_lane", ego_d < lane.d_center),
                    ("outside_drop_window", 0.0 < remaining <= ego_v * self.yield_window_s),
                    ("outside_relative_window", 0.0 < relative_s <= max(vehicle.v_mps, ego_v) * self.yield_window_s),
                ) if not passed)
            courtesy_eligible = not courtesy_blockers
            requested_a = min(idm_a, -self.courtesy_decel_mps2) if courtesy_eligible else idm_a
            anticipatory = courtesy_eligible and requested_a < idm_a - 1e-12
            applied_a = max(-self.brake_limit_mps2, requested_a)
            v_next = max(0.0, vehicle.v_mps + applied_a * dt)
            # If the vehicle reaches rest during this tick, displacement uses
            # the stopping time rather than a full tick at half its old speed.
            moving_dt = min(dt, vehicle.v_mps / -applied_a) if applied_a < 0.0 else dt
            s_next = vehicle.s_m + vehicle.v_mps * moving_dt + 0.5 * applied_a * moving_dt**2
            actual_a = (v_next - vehicle.v_mps) / dt
            baseline_applied_a = max(-self.brake_limit_mps2, baseline_a)
            baseline_v_next = max(0.0, vehicle.v_mps + baseline_applied_a * dt)
            baseline_actual_a = (baseline_v_next - vehicle.v_mps) / dt
            induced = (max(0.0, baseline_actual_a - actual_a)
                       if ego_as_leader or anticipatory else 0.0)
            next_vehicles.append(replace(vehicle, s_m=s_next, v_mps=v_next))
            updates.append(TrafficUpdate(
                actor_id=vehicle.actor_id, leader_id=leader_id,
                baseline_accel_mps2=baseline_a, idm_accel_mps2=idm_a,
                applied_accel_mps2=actual_a, ego_as_leader=ego_as_leader,
                anticipatory_yield=anticipatory,
                ego_induced_decel_mps2=induced,
                bumper_gap_m=None if math.isinf(chosen_gap) else chosen_gap,
                courtesy_eligible=courtesy_eligible,
                courtesy_blockers=courtesy_blockers,
            ))
        self.vehicles = tuple(next_vehicles)
        return FleetStep(tuple(updates))
