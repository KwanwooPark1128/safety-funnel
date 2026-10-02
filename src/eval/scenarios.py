"""Reproducible, manifest-limited design scenarios for the lane-drop pilot.

The published exiD file contains *marginal summary quantiles*, not joint tracks.
Piecewise inverse-CDF sampling below is therefore a transparent approximation.
Accepted-merge gaps are defined at crossing.  A no-traffic reference defines
that crossing, and target actors are projected backward at constant velocity
to t=0.  Negative actor s is retained as a 1D upstream through-lane buffer;
the rendered road segment itself begins at s=0.  IDM can change the realized gap.
Named target-lane actors are conditionally resampled until their CV crossing
speeds lie inside the declared exiD target-lane p5--p95 range.  This changes
the relative-speed distribution, so rejections are recorded; it does not
recover the unavailable joint distribution.  This provisional generator must
not be called an exiD replay or used for a final population-level inference.
"""
from __future__ import annotations

from dataclasses import dataclass, replace
from functools import lru_cache
from pathlib import Path

import numpy as np
import yaml

from ..model.frames import longitudinal_extents
from ..model.params import REFERENCE_CAR
from ..planner.search import plan
from ..road.curve import Segment
from ..road.road import MergeRoad
from ..sim.loop import Start
from ..traffic.fleet import TrafficFleet, TrafficVehicle, first_vehicle_contact
from ..traffic.population import sample_idm_params


ROOT = Path(__file__).resolve().parents[2]
MANIFEST_PATH = ROOT / "scenarios" / "manifest.yaml"
EXID_SUMMARY_PATH = ROOT / "config" / "exid_merge.yaml"
TRAFFIC_BASELINE_HORIZON_S = 40.0
TRAFFIC_BASELINE_DT_S = 0.02  # same 50 Hz contact sampling as sim.loop


@lru_cache(maxsize=1)
def _sources() -> tuple[dict, dict]:
    with MANIFEST_PATH.open(encoding="utf-8") as stream:
        manifest = yaml.safe_load(stream)
    with EXID_SUMMARY_PATH.open(encoding="utf-8") as stream:
        exid = yaml.safe_load(stream)
    if manifest["splits"]["design"]["seeds"] != [0, 249]:
        raise ValueError("design seed contract has changed; review the generator.")
    if manifest["prediction"]["model"] != "constant_velocity":
        raise ValueError("unexpected prediction model in manifest.")
    if manifest["road"]["shape"] != "straight":
        raise ValueError("this generator implements straight roads only.")
    return manifest, exid


def _draw_quantiles(rng: np.random.Generator, stats: dict) -> float:
    q = ("p5", "p25", "p50", "p75", "p95")
    return float(np.interp(rng.uniform(0.05, 0.95),
                           (0.05, 0.25, 0.50, 0.75, 0.95),
                           [float(stats[name]) for name in q]))


def design_road() -> MergeRoad:
    """Build the exact straight-road geometry declared in the manifest."""
    manifest, _ = _sources()
    values = manifest["road"]
    lanes = values["lanes"]
    return MergeRoad(n_through=int(lanes["through"]),
                     lane_width=float(lanes["width_m"]),
                     drop_at=float(values["drop_at_m"]),
                     segments=[Segment(float(values["length_m"]))])


def _first_crossing(trajectory, boundary_d: float) -> tuple[float, float, float, float]:
    """Interpolate the first upward crossing of a lane boundary in a plan."""
    indices = np.flatnonzero(trajectory.d >= boundary_d)
    if not len(indices) or indices[0] == 0:
        raise ValueError("reference plan has no forward lane-boundary crossing.")
    index = int(indices[0])
    lo, hi = index - 1, index
    d0, d1 = float(trajectory.d[lo]), float(trajectory.d[hi])
    if d1 <= d0:
        raise ValueError("reference lane-boundary crossing is non-monotone.")
    fraction = (boundary_d - d0) / (d1 - d0)
    values = []
    for key in ("t", "s", "v", "psi_rel"):
        series = getattr(trajectory, key)
        values.append(float(series[lo] + fraction * (series[hi] - series[lo])))
    return tuple(values)


def _nearest_target_lane_gaps(
    vehicles: tuple[TrafficVehicle, ...], ego_s: float,
    ego_fore: float, ego_aft: float, *, time_s: float = 0.0,
) -> tuple[float | None, float | None]:
    """Nearest bumper gaps using CV actor positions at an indicated time."""
    lane_zero = [(vehicle, vehicle.s_m + vehicle.v_mps * time_s)
                 for vehicle in vehicles if vehicle.lane_index == 0]
    ahead = [(vehicle, s) for vehicle, s in lane_zero if s >= ego_s]
    behind = [(vehicle, s) for vehicle, s in lane_zero if s < ego_s]
    lead_gap = (None if not ahead else
                min(s - 0.5 * vehicle.length_m - ego_s - ego_fore
                    for vehicle, s in ahead))
    rear_gap = (None if not behind else
                min(ego_s - ego_aft - s - 0.5 * vehicle.length_m
                    for vehicle, s in behind))
    return lead_gap, rear_gap


def _sample_traffic(
    rng: np.random.Generator, road: MergeRoad, manifest: dict, exid: dict,
    start: Start, crossing: tuple[float, float, float, float],
) -> tuple[tuple[TrafficVehicle, ...], float | None, float | None, int, int]:
    """Draw one CV-initialized traffic population for baseline qualification."""
    t_cross, s_cross, v_cross, psi_cross = crossing
    density = _draw_quantiles(rng, exid["mainline"]["density_veh_per_km_per_lane"])
    n_mainline = int(np.clip(round(density * len(road.through)
                                   * road.curve.length / 1000.0), 3, 13))
    target_speed_stats = exid["accepted_gap"]["target_lane_speed_mps"]
    mainline_speed_stats = exid["mainline"]["speed_mps"]
    target_speed_declared = manifest["randomise"]["mainline_speed"]
    target_speed_bounds = (float(target_speed_declared["min"]),
                           float(target_speed_declared["max"]))
    if not (float(target_speed_stats["p5"]) <= target_speed_bounds[0]
            < target_speed_bounds[1] <= float(target_speed_stats["p95"])):
        raise ValueError("declared target-lane speed bounds must lie inside exiD p5--p95")
    mainline_speed_bounds = (float(mainline_speed_stats["p5"]),
                             float(mainline_speed_stats["p95"]))
    car_len = REFERENCE_CAR.length  # lecture reference car, not exiD length fit

    def vehicle(actor_id: str, lane: int, s_m: float, v_mps: float,
                courteous: bool = False,
                speed_bounds: tuple[float, float] | None = None) -> TrafficVehicle:
        speed = (float(v_mps) if speed_bounds is None
                 else float(np.clip(v_mps, *speed_bounds)))
        return TrafficVehicle(actor_id=actor_id, lane_index=lane,
                              s_m=s_m, v_mps=speed, length_m=car_len,
                              params=sample_idm_params(rng), courteous=courteous)

    ego_fore = REFERENCE_CAR.lf + REFERENCE_CAR.overhang_front
    ego_aft = REFERENCE_CAR.lr + REFERENCE_CAR.overhang_rear
    ego_fore_cross, ego_aft_cross = (
        float(value) for value in longitudinal_extents(psi_cross, REFERENCE_CAR)
    )
    half_other = car_len / 2.0
    lead_present = rng.random() >= float(exid["accepted_gap"]["no_leader"]["fraction"])
    rear_present = rng.random() >= float(exid["accepted_gap"]["no_follower"]["fraction"])
    speed_rejections = 0
    overlap_rejections = 0
    for _ in range(1000):
        lead_gap = _draw_quantiles(rng, exid["accepted_gap"]["lead_gap_m"])
        rear_gap = _draw_quantiles(rng, exid["accepted_gap"]["rear_gap_m"])
        lead_delta = _draw_quantiles(rng, exid["accepted_gap"]["ego_minus_lead_speed_mps"])
        rear_delta = _draw_quantiles(rng, exid["accepted_gap"]["rear_minus_ego_speed_mps"])
        lead_speed = v_cross - lead_delta
        rear_speed = v_cross + rear_delta
        # The manifest's target-lane speed interval is a crossing-frame
        # p5--p95 design bound.  CV back-projection preserves these speeds.
        # Clipping here would silently change the sampled relative speeds.
        if ((lead_present and not target_speed_bounds[0] <= lead_speed <= target_speed_bounds[1])
                or (rear_present and not target_speed_bounds[0] <= rear_speed <= target_speed_bounds[1])):
            speed_rejections += 1
            continue
        lead_s0 = s_cross + ego_fore_cross + half_other + lead_gap - lead_speed * t_cross
        rear_s0 = s_cross - ego_aft_cross - half_other - rear_gap - rear_speed * t_cross
        lead_initial_gap = lead_s0 - half_other - start.s0 - ego_fore
        rear_initial_gap = start.s0 - ego_aft - rear_s0 - half_other
        if ((lead_present and lead_initial_gap < 2.0)
                or (rear_present and rear_initial_gap < 2.0)):
            overlap_rejections += 1
            continue
        break
    else:
        raise RuntimeError(
            "no speed-bounded, non-overlapping CV back-projection in 1000 draws"
        )

    cars: list[TrafficVehicle] = []
    if lead_present:
        cars.append(vehicle("target_lead", 0, lead_s0, lead_speed))
    if rear_present:
        cars.append(vehicle("target_rear", 0, rear_s0, rear_speed,
                            courteous=bool(rng.random() < 0.02)))

    # Retain named target anchors as nearest at t=0 and at reference crossing.
    # Other through lanes use the overall mainline speed marginal; lane 0 uses
    # the target-lane speed marginal.
    for index in range(n_mainline - len(cars)):
        for _ in range(1000):
            lane = int(rng.integers(0, len(road.through)))
            s_m = float(rng.uniform(0.0, road.curve.length))
            speed_stats = target_speed_stats if lane == 0 else mainline_speed_stats
            bounds = target_speed_bounds if lane == 0 else mainline_speed_bounds
            # Apply the declared speed bound before checking crossing order;
            # the same speed must determine placement and the stored actor.
            v_mps = float(np.clip(_draw_quantiles(rng, speed_stats), *bounds))
            if lane == 0 and (
                start.s0 - ego_aft - half_other - 2.0
                <= s_m <= start.s0 + ego_fore + half_other + 2.0
            ):
                continue
            if lane == 0:
                s_at_cross = s_m + v_mps * t_cross
                if s_m >= start.s0:
                    if (not lead_present or s_m <= lead_s0
                            or s_at_cross <= lead_s0 + lead_speed * t_cross):
                        continue
                elif (not rear_present or s_m >= rear_s0
                      or s_at_cross >= rear_s0 + rear_speed * t_cross):
                    continue
            if all(other.lane_index != lane
                   or abs(other.s_m - s_m) >= 2.0 * car_len + 2.0 for other in cars):
                break
        else:
            raise RuntimeError("could not place non-overlapping background car")
        cars.append(vehicle(f"background_{index:02d}", lane, s_m, v_mps,
                            speed_bounds=bounds))

    actual_lead, actual_rear = _nearest_target_lane_gaps(
        tuple(cars), s_cross, ego_fore_cross, ego_aft_cross, time_s=t_cross,
    )
    if ((lead_present and not np.isclose(actual_lead, lead_gap, atol=1e-7))
            or (rear_present and not np.isclose(actual_rear, rear_gap, atol=1e-7))
            or (not lead_present and actual_lead is not None)
            or (not rear_present and actual_rear is not None)):
        raise AssertionError("target anchors are not nearest at CV crossing")
    return (tuple(cars), lead_gap if lead_present else None,
            rear_gap if rear_present else None, overlap_rejections, speed_rejections)


def _baseline_traffic_contact(
    vehicles: tuple[TrafficVehicle, ...], road: MergeRoad,
) -> tuple[float, tuple[str, str]] | None:
    """Replay ego-invisible IDM for 40 s with the loop's shared contact rule."""
    fleet = TrafficFleet(vehicles, mode="non_reactive")
    n_steps = int(round(TRAFFIC_BASELINE_HORIZON_S / TRAFFIC_BASELINE_DT_S))
    for step in range(n_steps + 1):
        pair = first_vehicle_contact(fleet.vehicles)
        if pair is not None:
            return step * TRAFFIC_BASELINE_DT_S, pair
        if step < n_steps:
            fleet.step(
                TRAFFIC_BASELINE_DT_S,
                ego_s_m=-1_000_000.0, ego_d_m=-1_000_000.0,
                ego_v_mps=0.0, ego_length_m=REFERENCE_CAR.length,
                road=road,
            )
    return None


@dataclass(frozen=True)
class Scenario:
    seed: int
    split: str
    start: Start
    lane_remaining_m: float
    vehicles: tuple[TrafficVehicle, ...]
    reference_crossing_time_s: float
    reference_crossing_s_m: float
    reference_crossing_speed_mps: float
    reference_crossing_psi_rel_rad: float
    requested_crossing_lead_gap_m: float | None
    requested_crossing_rear_gap_m: float | None
    backprojection_rejections: int
    speed_condition_rejections: int
    traffic_baseline_attempts: int
    traffic_baseline_rejections: int
    traffic_baseline_first_rejection_time_s: float | None
    traffic_baseline_first_rejection_pair: tuple[str, str] | None
    sample_attempts: int
    reference_rejections: int
    sampling_status: str = (
        "provisional_accepted_merge_marginals_cv_backprojection_speed_conditioned"
    )

    def fleet(self, mode: str) -> TrafficFleet:
        if mode not in ("reactive", "non_reactive"):
            raise ValueError("mode must be reactive or non_reactive.")
        # Fresh fleet and vehicle objects make the paired t=0 state explicit;
        # TrafficFleet.step replaces its own tuple and never mutates this spec.
        return TrafficFleet(tuple(replace(v) for v in self.vehicles), mode=mode)

    def audit_row(self) -> dict[str, object]:
        by_id = {actor.actor_id: actor for actor in self.vehicles}
        ego_fore = REFERENCE_CAR.lf + REFERENCE_CAR.overhang_front
        ego_aft = REFERENCE_CAR.lr + REFERENCE_CAR.overhang_rear
        lead = by_id.get("target_lead")
        rear = by_id.get("target_rear")
        crossing_fore, crossing_aft = (
            float(value) for value in longitudinal_extents(
                self.reference_crossing_psi_rel_rad, REFERENCE_CAR
            )
        )
        initial_lead, initial_rear = _nearest_target_lane_gaps(
            self.vehicles, self.start.s0, ego_fore, ego_aft
        )
        crossing_lead, crossing_rear = _nearest_target_lane_gaps(
            self.vehicles, self.reference_crossing_s_m, crossing_fore,
            crossing_aft, time_s=self.reference_crossing_time_s,
        )
        road_length = float(_sources()[0]["road"]["length_m"])
        return {
            "seed": self.seed, "split": self.split,
            "start_s_m": self.start.s0, "start_d_m": self.start.d0,
            "ego_initial_speed_mps": self.start.v0,
            "v_ref_mps": self.start.v_ref,
            "lane_remaining_m": self.lane_remaining_m,
            "reference_crossing_time_s": self.reference_crossing_time_s,
            "reference_crossing_s_m": self.reference_crossing_s_m,
            "reference_crossing_speed_mps": self.reference_crossing_speed_mps,
            "reference_crossing_psi_rel_rad": self.reference_crossing_psi_rel_rad,
            "requested_crossing_lead_gap_m": self.requested_crossing_lead_gap_m,
            "requested_crossing_rear_gap_m": self.requested_crossing_rear_gap_m,
            "backprojection_rejections": self.backprojection_rejections,
            "speed_condition_rejections": self.speed_condition_rejections,
            "traffic_baseline_attempts": self.traffic_baseline_attempts,
            "traffic_baseline_rejections": self.traffic_baseline_rejections,
            "traffic_baseline_first_rejection_time_s": (
                self.traffic_baseline_first_rejection_time_s
            ),
            "traffic_baseline_first_rejection_pair": (
                self.traffic_baseline_first_rejection_pair
            ),
            "traffic_baseline_rule": "no_ego_idm_40s_50hz_same_lane_body_contact",
            "n_mainline": len(self.vehicles),
            "upstream_actor_count": sum(actor.s_m < 0.0 for actor in self.vehicles),
            "minimum_actor_initial_s_m": min(actor.s_m for actor in self.vehicles),
            "outside_road_segment_count": sum(
                actor.s_m < 0.0 or actor.s_m > road_length
                for actor in self.vehicles
            ),
            "n_courteous_hidden": sum(actor.courteous for actor in self.vehicles),
            "target_initial_lead_gap_m": (
                None if lead is None else
                lead.s_m - 0.5 * lead.length_m - self.start.s0 - ego_fore
            ),
            "target_initial_rear_gap_m": (
                None if rear is None else
                self.start.s0 - ego_aft - rear.s_m - 0.5 * rear.length_m
            ),
            "actual_initial_nearest_lead_gap_m": initial_lead,
            "actual_initial_nearest_rear_gap_m": initial_rear,
            "cv_crossing_nearest_lead_gap_m": crossing_lead,
            "cv_crossing_nearest_rear_gap_m": crossing_rear,
            "sample_attempts": self.sample_attempts,
            "reference_rejections": self.reference_rejections,
            "sampling_status": self.sampling_status,
        }


@lru_cache(maxsize=512, typed=True)
def design_scenario(seed: int, *, max_attempts: int = 100,
                    max_traffic_attempts: int = 100) -> Scenario:
    """Sample one design seed and reject initially infeasible ego starts.

    The reference check uses the no-traffic point-mass planner and tests the
    initial merge candidate only.  It does not prove closed-loop completion.
    The rejection count makes this conditioning visible to the evaluation.
    """
    manifest, exid = _sources()
    lo, hi = manifest["splits"]["design"]["seeds"]
    if isinstance(seed, bool) or not isinstance(seed, int) or not lo <= seed <= hi:
        raise ValueError(f"design scenario seed must be in [{lo}, {hi}].")
    if max_attempts < 1:
        raise ValueError("max_attempts must be positive.")
    if max_traffic_attempts < 1:
        raise ValueError("max_traffic_attempts must be positive.")

    rng = np.random.default_rng(seed)
    road = design_road()
    speed_stats = exid["merges"]["entry_speed_mps"]
    remaining_stats = exid["acceleration_lanes"]["length_m_ending"]
    traffic_speed_stats = exid["accepted_gap"]["target_lane_speed_mps"]
    sampled_start: Start | None = None
    crossing: tuple[float, float, float, float] | None = None
    lane_remaining = 0.0
    for attempt in range(1, max_attempts + 1):
        v0 = _draw_quantiles(rng, speed_stats)
        lane_remaining = _draw_quantiles(rng, remaining_stats)
        s0 = road.drop_at - lane_remaining
        v_ref = _draw_quantiles(rng, traffic_speed_stats)
        candidate_start = Start(s0=s0, d0=road.dropping.d_center,
                                v0=v0, v_ref=v_ref)
        reference = plan(road, s0=s0, d0=candidate_start.d0, v0=v0,
                         acc0=0.0, v_ref=v_ref)
        if (reference.is_fallback or reference.trajectory.candidate is None
                or reference.trajectory.candidate.path.target_lane.is_dropping):
            continue
        try:
            crossing = _first_crossing(reference.trajectory, -0.5 * road.lane_width)
        except ValueError:
            continue
        sampled_start = candidate_start
        break
    if sampled_start is None or crossing is None:
        raise RuntimeError(f"seed {seed} had no crossing reference in {max_attempts} draws")
    t_cross, s_cross, v_cross, psi_cross = crossing

    first_rejection: tuple[float, tuple[str, str]] | None = None
    total_overlap_rejections = 0
    total_speed_rejections = 0
    for traffic_attempt in range(1, max_traffic_attempts + 1):
        cars, lead_gap, rear_gap, back_rejections, speed_rejections = _sample_traffic(
            rng, road, manifest, exid, sampled_start, crossing
        )
        total_overlap_rejections += back_rejections
        total_speed_rejections += speed_rejections
        baseline_contact = _baseline_traffic_contact(cars, road)
        if baseline_contact is None:
            break
        if first_rejection is None:
            first_rejection = baseline_contact
    else:
        raise RuntimeError(
            f"seed {seed} had no contact-free no-ego traffic baseline in "
            f"{max_traffic_attempts} draws; last contact={baseline_contact!r}"
        )

    return Scenario(seed=seed, split="design", start=sampled_start,
                    lane_remaining_m=lane_remaining, vehicles=cars,
                    reference_crossing_time_s=t_cross,
                    reference_crossing_s_m=s_cross,
                    reference_crossing_speed_mps=v_cross,
                    reference_crossing_psi_rel_rad=psi_cross,
                    requested_crossing_lead_gap_m=lead_gap,
                    requested_crossing_rear_gap_m=rear_gap,
                    backprojection_rejections=total_overlap_rejections,
                    speed_condition_rejections=total_speed_rejections,
                    traffic_baseline_attempts=traffic_attempt,
                    traffic_baseline_rejections=traffic_attempt - 1,
                    traffic_baseline_first_rejection_time_s=(
                        None if first_rejection is None else first_rejection[0]
                    ),
                    traffic_baseline_first_rejection_pair=(
                        None if first_rejection is None else first_rejection[1]
                    ),
                    sample_attempts=attempt, reference_rejections=attempt - 1)
