"""Descriptive, paired traffic-gap events at an observed lane-boundary crossing.

The counterfactual traffic state must be advanced from the same initial fleet at
the same 50 Hz ticks with the ego invisible.  Both gap measurements use the
*same observed ego pose* from the reactive run.  This module does not infer a
driver's intention from braking and does not certify trajectory safety.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
from typing import TYPE_CHECKING, Literal, Sequence

from ..traffic.actors import TrafficActor
from ..traffic.fleet import TrafficVehicle
from ..road.road import MergeRoad

if TYPE_CHECKING:
    from ..sim.loop import LoopLog


TakeGapCategory = Literal[
    "preexisting_gap_taken", "opened_by_anticipatory_response",
    "taken_without_nominal_clearance", "unclassified",
]


def _finite(name: str, value: float, *, nonnegative: bool = False) -> float:
    try:
        result = float(value)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"{name} must be finite.") from exc
    if not math.isfinite(result) or (nonnegative and result < 0.0):
        raise ValueError(f"{name} must be finite"
                         + (" and non-negative." if nonnegative else "."))
    return result


@dataclass(frozen=True)
class TargetLaneGap:
    """Nearest target-lane actor on each side of one actual ego pose.

    ``None`` means that no actor bounds that side; it is not a measured gap of
    infinite size.  Clearance is bumper to bumper and may be negative.
    """

    front_actor_id: str | None
    rear_actor_id: str | None
    front_clearance_m: float | None
    rear_clearance_m: float | None


@dataclass(frozen=True)
class AvailableGap:
    """Finite bumper gap between adjacent observed target-lane actors."""

    follower_actor_id: str
    leader_actor_id: str
    bumper_gap_m: float
    signed_ego_to_gap_midpoint_m: float

    def as_row(self) -> dict[str, object]:
        return {
            "follower_actor_id": self.follower_actor_id,
            "leader_actor_id": self.leader_actor_id,
            "available_gap_m": self.bumper_gap_m,
            "signed_ego_to_gap_midpoint_m": self.signed_ego_to_gap_midpoint_m,
        }


def available_target_lane_gaps(
    actors: Sequence[TrafficActor], *, lane_index: int, ego_s_m: float,
) -> tuple[AvailableGap, ...]:
    """List every adjacent finite gap in the observed replan snapshot.

    The list says which gaps were *available*, not which a candidate checked.
    A one-sided road end is omitted rather than treated as an infinite gap.
    """
    if isinstance(lane_index, bool) or not isinstance(lane_index, int):
        raise ValueError("lane_index must be an integer.")
    ego_s = _finite("ego_s_m", ego_s_m)
    if any(not isinstance(actor, TrafficActor) for actor in actors):
        raise TypeError("actors must contain TrafficActor values.")
    target = sorted((actor for actor in actors if actor.lane_index == lane_index),
                    key=lambda actor: (actor.s0_m, actor.actor_id))
    if len({actor.actor_id for actor in target}) != len(target):
        raise ValueError("target-lane actor IDs must be unique.")
    gaps: list[AvailableGap] = []
    for follower, leader in zip(target, target[1:]):
        follower_front = follower.s0_m + 0.5 * follower.length_m
        leader_rear = leader.s0_m - 0.5 * leader.length_m
        gaps.append(AvailableGap(
            follower_actor_id=follower.actor_id,
            leader_actor_id=leader.actor_id,
            bumper_gap_m=leader_rear - follower_front,
            signed_ego_to_gap_midpoint_m=(0.5 * (leader_rear + follower_front)
                                          - ego_s),
        ))
    return tuple(gaps)


def target_lane_gap(
    vehicles: Sequence[TrafficVehicle | TrafficActor], *, lane_index: int,
    ego_s_m: float, ego_fore_m: float, ego_aft_m: float,
) -> TargetLaneGap:
    """Measure nearest front/rear bumper gaps from synchronized true states."""
    if isinstance(lane_index, bool) or not isinstance(lane_index, int):
        raise ValueError("lane_index must be an integer.")
    s = _finite("ego_s_m", ego_s_m)
    fore = _finite("ego_fore_m", ego_fore_m, nonnegative=True)
    aft = _finite("ego_aft_m", ego_aft_m, nonnegative=True)
    if any(not isinstance(actor, (TrafficVehicle, TrafficActor)) for actor in vehicles):
        raise TypeError("vehicles must contain TrafficVehicle or TrafficActor values.")
    actors = tuple(vehicle for vehicle in vehicles
                   if vehicle.lane_index == lane_index)
    if len({actor.actor_id for actor in actors}) != len(actors):
        raise ValueError("target-lane actor IDs must be unique.")
    def position(actor: TrafficVehicle | TrafficActor) -> float:
        return actor.s_m if isinstance(actor, TrafficVehicle) else actor.s0_m

    ahead = [actor for actor in actors if position(actor) >= s]
    behind = [actor for actor in actors if position(actor) < s]
    front = min(ahead, key=lambda actor: (position(actor), actor.actor_id), default=None)
    rear = max(behind, key=lambda actor: (position(actor), actor.actor_id), default=None)
    return TargetLaneGap(
        front_actor_id=None if front is None else front.actor_id,
        rear_actor_id=None if rear is None else rear.actor_id,
        front_clearance_m=(None if front is None else
                           position(front) - 0.5 * front.length_m - s - fore),
        rear_clearance_m=(None if rear is None else
                          s - aft - position(rear) - 0.5 * rear.length_m),
    )


@dataclass(frozen=True)
class TakeGapDecision:
    """Snapshot classification, with enough raw data to audit the decision."""

    category: TakeGapCategory
    reason: str
    time_s: float
    required_clearance_m: float | None
    reactive: TargetLaneGap
    shadow: TargetLaneGap
    same_bounding_pair: bool
    reactive_gate_pass: bool | None
    shadow_gate_pass: bool | None
    rear_gap_delta_m: float | None
    front_gap_delta_m: float | None
    eligible_cue: bool
    negotiation_success: bool

    def as_row(self) -> dict[str, object]:
        return {
            "take_gap_category": self.category,
            "take_gap_reason": self.reason,
            "take_time_s": self.time_s,
            "take_required_clearance_m": self.required_clearance_m,
            "take_same_bounding_pair": self.same_bounding_pair,
            "take_reactive_gate_pass": self.reactive_gate_pass,
            "take_shadow_gate_pass": self.shadow_gate_pass,
            "take_reactive_front_actor_id": self.reactive.front_actor_id,
            "take_reactive_rear_actor_id": self.reactive.rear_actor_id,
            "take_shadow_front_actor_id": self.shadow.front_actor_id,
            "take_shadow_rear_actor_id": self.shadow.rear_actor_id,
            "take_reactive_front_gap_m": self.reactive.front_clearance_m,
            "take_reactive_rear_gap_m": self.reactive.rear_clearance_m,
            "take_shadow_front_gap_m": self.shadow.front_clearance_m,
            "take_shadow_rear_gap_m": self.shadow.rear_clearance_m,
            "take_front_gap_delta_m": self.front_gap_delta_m,
            "take_rear_gap_delta_m": self.rear_gap_delta_m,
            "eligible_cue": self.eligible_cue,
            "negotiation_success": self.negotiation_success,
        }


def classify_take_gap(
    reactive: TargetLaneGap, shadow: TargetLaneGap, *,
    take_time_s: float, required_clearance_m: float | None,
    cue_time_s: float | None, overlap_time_s: float | None,
    anticipatory_actor_events: Sequence[tuple[float, str]] = (),
) -> TakeGapDecision:
    """Classify one actual take against the no-ego shadow at the same ego pose.

    The scalar clearance gate matches the bumper-gap helper at this instant;
    it is not the planner's full-horizon interval verdict.  A gap is credited
    as opened only when the same bounding follower responded before lane
    overlap and the reactive gap passes while the shadow gap fails.
    """
    if not isinstance(reactive, TargetLaneGap) or not isinstance(shadow, TargetLaneGap):
        raise TypeError("reactive and shadow must be TargetLaneGap values.")
    take = _finite("take_time_s", take_time_s, nonnegative=True)
    required = (None if required_clearance_m is None else
                _finite("required_clearance_m", required_clearance_m,
                        nonnegative=True))
    cue = None if cue_time_s is None else _finite("cue_time_s", cue_time_s,
                                                  nonnegative=True)
    overlap = (None if overlap_time_s is None else
               _finite("overlap_time_s", overlap_time_s, nonnegative=True))
    events = tuple(anticipatory_actor_events)
    if any(not isinstance(actor_id, str) or not actor_id for _, actor_id in events):
        raise ValueError("anticipatory event actor IDs must be non-empty strings.")
    event_times = tuple(_finite("anticipatory event time_s", time_s,
                                nonnegative=True) for time_s, _ in events)

    pair_present = (reactive.front_actor_id is not None
                    and reactive.rear_actor_id is not None
                    and shadow.front_actor_id is not None
                    and shadow.rear_actor_id is not None)
    same_pair = (pair_present
                 and reactive.front_actor_id == shadow.front_actor_id
                 and reactive.rear_actor_id == shadow.rear_actor_id)
    reactive_pass: bool | None = None
    shadow_pass: bool | None = None
    front_delta: float | None = None
    rear_delta: float | None = None
    category: TakeGapCategory = "unclassified"
    if required is None:
        reason = "missing_policy_clearance"
    elif not pair_present:
        reason = "one_sided_or_unbounded_gap"
    elif not same_pair:
        reason = "bounding_actor_changed"
    else:
        for name, gap in (("reactive", reactive), ("shadow", shadow)):
            _finite(f"{name}.front_clearance_m", gap.front_clearance_m)
            _finite(f"{name}.rear_clearance_m", gap.rear_clearance_m)
        # The nominal margin accepts equality, but the simulator labels zero
        # bumper separation as contact. Contact is never a usable taken gap.
        reactive_pass = (reactive.front_clearance_m > 0.0
                         and reactive.rear_clearance_m > 0.0
                         and reactive.front_clearance_m >= required
                         and reactive.rear_clearance_m >= required)
        shadow_pass = (shadow.front_clearance_m > 0.0
                       and shadow.rear_clearance_m > 0.0
                       and shadow.front_clearance_m >= required
                       and shadow.rear_clearance_m >= required)
        front_delta = reactive.front_clearance_m - shadow.front_clearance_m
        rear_delta = reactive.rear_clearance_m - shadow.rear_clearance_m
        if not reactive_pass:
            category, reason = ("taken_without_nominal_clearance",
                                "reactive_gap_failed_gate")
        elif cue is None:
            reason = "no_observed_cue"
        elif overlap is None or not cue <= overlap <= take:
            reason = "cue_overlap_take_order_unavailable"
        elif shadow_pass:
            category, reason = "preexisting_gap_taken", "shadow_gap_passed_gate"
        elif any(cue <= event_time < overlap
                 and event_time < take
                 and actor_id == reactive.rear_actor_id
                 for event_time, (_, actor_id) in zip(event_times, events)):
            category = "opened_by_anticipatory_response"
            reason = "reactive_pass_shadow_fail_follower_preoverlap_response"
        else:
            reason = "no_preoverlap_response_from_bounding_follower"
    return TakeGapDecision(
        category=category, reason=reason, time_s=take,
        required_clearance_m=required, reactive=reactive, shadow=shadow,
        same_bounding_pair=same_pair, reactive_gate_pass=reactive_pass,
        shadow_gate_pass=shadow_pass, rear_gap_delta_m=rear_delta,
        front_gap_delta_m=front_delta, eligible_cue=cue is not None,
        negotiation_success=category == "opened_by_anticipatory_response",
    )


def _actors_from_logged_tick(rows: Sequence[dict], *, shadow: bool
                             ) -> tuple[TrafficActor, ...]:
    position_key = "counterfactual_no_ego_s_m" if shadow else "s_m"
    speed_key = "counterfactual_no_ego_v_mps" if shadow else "v_mps"
    return tuple(TrafficActor(
        actor_id=str(row["actor_id"]), lane_index=int(row["lane_index"]),
        s0_m=float(row[position_key]), v0_mps=float(row[speed_key]),
        length_m=float(row["length_m"]),
    ) for row in rows)


def summarize_checked_pairs(candidate_events: Sequence[dict]) -> dict:
    """Count unique candidate/pair evaluations; preserve ambiguous intervals.

    A pair rejection means its sampled or conservative interval check failed.
    Candidate rejection by another lane/actor is a separate field. A selected
    but unreleased plan is not counted as an executed lane-change selection.
    """
    pairs: dict[tuple, dict] = {}
    one_sided = {"sample": 0, "interval": 0}
    ambiguous_intervals = 0
    rejected_without_finite_pair = 0
    for candidate in candidate_events:
        has_rejected_finite_pair = False
        audit = candidate.get("checked_gaps") or {}
        for check in audit.get("pair_checks", ()):
            if check["pair_status"] == "one_sided":
                one_sided[check["method"]] += check["check_count"]
                continue
            if check["pair_status"] == "ambiguous_interval_pair":
                ambiguous_intervals += check["check_count"]
                continue
            rejected = check["rejected_check_count"] > 0
            has_rejected_finite_pair |= rejected
            key = (candidate["plan_id"], candidate["candidate_index"],
                   check["rear_actor_id"], check["front_actor_id"])
            if key not in pairs:
                pairs[key] = {
                    "plan_id": key[0], "candidate_index": key[1],
                    "rear_actor_id": key[2], "front_actor_id": key[3],
                    "minimum_checked_gap_m": check["minimum_gap_m"],
                    "maximum_checked_gap_m": check["maximum_gap_m"],
                    "pair_check_rejected": False,
                    "candidate_accepted": bool(candidate["accepted"]),
                    "selected_lane_change": bool(candidate.get("selected_lane_change", False)),
                    "plan_release_status": candidate.get("plan_release_status", "unknown"),
                    "sample_check_count": 0, "interval_check_count": 0,
                }
            row = pairs[key]
            row["pair_check_rejected"] |= rejected
            row[f"{check['method']}_check_count"] += check["check_count"]
            row["minimum_checked_gap_m"] = min(row["minimum_checked_gap_m"], check["minimum_gap_m"])
            row["maximum_checked_gap_m"] = max(row["maximum_checked_gap_m"], check["maximum_gap_m"])
        rejected_without_finite_pair += int(
            not candidate["accepted"] and not has_rejected_finite_pair
        )
    rows = list(pairs.values())
    return {
        "interaction_evaluated_finite_pairs": rows,
        "interaction_evaluated_finite_pair_candidate_count": len(rows),
        "interaction_unique_evaluated_replan_pair_count": len({
            (row["plan_id"], row["rear_actor_id"], row["front_actor_id"]) for row in rows
        }),
        "interaction_rejected_finite_pair_candidate_count": sum(row["pair_check_rejected"] for row in rows),
        "interaction_selected_released_lane_change_pair_count": sum(
            row["selected_lane_change"] and row["plan_release_status"] == "released"
            for row in rows
        ),
        "interaction_one_sided_sample_checks": one_sided["sample"],
        "interaction_one_sided_interval_checks": one_sided["interval"],
        "interaction_ambiguous_pair_interval_checks": ambiguous_intervals,
        "interaction_rejected_candidates_without_rejected_finite_pair": rejected_without_finite_pair,
    }


def summarize_run_interaction(log: LoopLog, road: MergeRoad) -> dict[str, object]:
    """Recompute one run's Stage 6 interaction events from synchronized logs.

    This is postprocessing: the traffic/planner did not read this function's
    shadow gap, hidden courtesy, or event labels.  The returned raw rows permit
    auditing the descriptive categories independently of the short counts.
    """
    if not isinstance(road, MergeRoad):
        raise TypeError("road must be MergeRoad.")
    if log.traffic_mode not in ("reactive", "non_reactive"):
        return {"interaction_status": "no_traffic",
                "interaction_eligible_cue": False,
                "interaction_negotiation_success": False}
    by_time: dict[float, list[dict]] = {}
    for row in log.traffic_frames:
        by_time.setdefault(float(row["t"]), []).append(row)
    if not by_time:
        if getattr(log, "traffic_actor_count", None) != 0:
            raise ValueError("nonempty/unknown traffic fleet has no traffic frames")
        return {
            "interaction_status": "no_target_actors",
            "interaction_eligible_cue": False,
            "interaction_negotiation_success": False,
            "interaction_available_gap_events": [],
            "interaction_available_gap_event_count": 0,
            "interaction_candidate_gap_events": [],
            "interaction_candidate_gap_event_count": 0,
            "take_gap_category": "unclassified",
            "take_gap_reason": "no_target_actors",
            "interaction_outcome": log.outcome,
            "interaction_void": bool(log.void),
        }
    times = sorted(by_time)
    for t, rows in by_time.items():
        if len({row["actor_id"] for row in rows}) != len(rows):
            raise ValueError(f"duplicate actor at traffic tick {t}.")
    tick_rows = [(t, by_time[t][0]) for t in times]
    cue = next((t for t, row in tick_rows
                if row["ego_indicator_on"] and row["ego_d_rate_mps"] > 0.0),
               None)
    overlap = next((t for t, row in tick_rows
                    if row["target_lane_lateral_overlap"]), None)

    anticipatory_ticks: list[tuple[float, float, str, float]] = []
    reflexive_ticks = 0
    reflexive_delta_v_mps = 0.0
    courtesy_blocker_ticks: dict[str, int] = {}
    courtesy_eligible_ticks = 0
    for t in times:
        for row in by_time[t]:
            update_start = row["update_start_t_s"]
            if update_start is None:
                continue
            start = _finite("update_start_t_s", update_start, nonnegative=True)
            duration = _finite("traffic update duration_s", t - start,
                               nonnegative=True)
            induced = _finite("ego_induced_decel_mps2",
                              row["ego_induced_decel_mps2"], nonnegative=True)
            courtesy_eligible_ticks += int(row.get("courtesy_eligible", False))
            for blocker in row.get("courtesy_blockers", ()):
                courtesy_blocker_ticks[blocker] = courtesy_blocker_ticks.get(blocker, 0) + 1
            if row["ego_as_leader"] and induced > 0.0:
                reflexive_ticks += 1
                reflexive_delta_v_mps += induced * duration
            if (row["anticipatory_yield"] and induced > 0.0
                    and row["update_ego_indicator_on"]
                    and row["update_ego_d_rate_mps"] > 0.0
                    and not row["update_target_lane_lateral_overlap"]
                    and cue is not None and cue <= start
                    and (overlap is None or start < overlap)):
                anticipatory_ticks.append((start, t, str(row["actor_id"]),
                                           induced * duration))

    episodes: list[dict[str, object]] = []
    for start, end, actor_id, delta_v in sorted(
        anticipatory_ticks, key=lambda event: (event[2], event[0])
    ):
        if (episodes and episodes[-1]["actor_id"] == actor_id
                and episodes[-1]["end_t_s"] == start):
            episodes[-1]["end_t_s"] = end
            episodes[-1]["induced_delta_v_mps"] += delta_v
            episodes[-1]["tick_count"] += 1
        else:
            episodes.append({
                "actor_id": actor_id, "start_t_s": start, "end_t_s": end,
                "induced_delta_v_mps": delta_v, "tick_count": 1,
            })

    ego_s_by_time = {float(t): float(s) for t, s in zip(
        log.frames["t"], log.frames["s"]
    )}
    offered: list[dict[str, object]] = []
    availability_regions: list[dict] = []
    candidate_events: list[dict[str, object]] = []
    unreleased_plans = getattr(log, "unreleased_plans", ())
    all_evaluations = [*log.plans, *unreleased_plans]
    for plan in all_evaluations:
        plan_id = int(plan["id"])
        t_obs = float(plan["t_obs"])
        if t_obs in by_time and t_obs in ego_s_by_time:
            snapshot = _actors_from_logged_tick(by_time[t_obs], shadow=False)
            n_target = sum(actor.lane_index == road.through[0].index for actor in snapshot)
            availability_regions.append({
                "plan_id": plan_id, "t_obs_s": t_obs,
                "finite_region_count": max(0, n_target - 1),
                "unbounded_region_count": 2 if n_target else 1,
                "target_actor_count": n_target,
            })
            for gap in available_target_lane_gaps(
                snapshot, lane_index=road.through[0].index,
                ego_s_m=ego_s_by_time[t_obs],
            ):
                offered.append({"plan_id": plan_id, "t_obs_s": t_obs,
                                "plan_release_status": plan.get("release_status", "unknown"),
                                **gap.as_row()})
        for event in plan.get("gap_candidate_events", ()):
            candidate_events.append({"plan_id": plan_id, "t_obs_s": t_obs,
                                     "plan_release_status": plan.get("release_status", "unknown"),
                                     "selected_lane_change": (
                                         plan.get("selected_gap_candidate_index") == event["candidate_index"]
                                         and event.get("lane_change_candidate", False)
                                         and event.get("target_lane_index") == road.through[0].index
                                         and bool(event["accepted"])
                                     ),
                                     **event})

    take = log.first_target_lane_entry
    take_decision: TakeGapDecision | None = None
    if take is not None:
        take_time = float(take["t_s"])
        if take_time not in by_time:
            raise ValueError("target-lane entry has no synchronized traffic tick.")
        rows = by_time[take_time]
        actual = target_lane_gap(
            _actors_from_logged_tick(rows, shadow=False),
            lane_index=road.through[0].index,
            ego_s_m=float(take["ego_s_m"]),
            ego_fore_m=float(take["ego_fore_m"]),
            ego_aft_m=float(take["ego_aft_m"]),
        )
        shadow = target_lane_gap(
            _actors_from_logged_tick(rows, shadow=True),
            lane_index=road.through[0].index,
            ego_s_m=float(take["ego_s_m"]),
            ego_fore_m=float(take["ego_fore_m"]),
            ego_aft_m=float(take["ego_aft_m"]),
        )
        take_decision = classify_take_gap(
            actual, shadow, take_time_s=take_time,
            required_clearance_m=take.get("required_clearance_m"),
            cue_time_s=cue, overlap_time_s=overlap,
            anticipatory_actor_events=[(start, actor_id) for start, _, actor_id, _
                                       in anticipatory_ticks],
        )

    contact_or_invalid = (
        bool(log.void) or log.outcome in
        ("collision", "traffic_collision", "invalid_background_collision")
    )
    result: dict[str, object] = {
        "interaction_status": ("take_observed" if take_decision is not None
                               else "no_take"),
        "interaction_cue_time_s": cue,
        "interaction_overlap_time_s": overlap,
        "interaction_take_time_s": None if take is None else float(take["t_s"]),
        "interaction_eligible_cue": cue is not None,
        "interaction_anticipatory_episodes": episodes,
        "interaction_anticipatory_episode_count": len(episodes),
        "interaction_anticipatory_response_ticks": len(anticipatory_ticks),
        "interaction_reflexive_response_ticks": reflexive_ticks,
        "interaction_reflexive_induced_delta_v_mps": reflexive_delta_v_mps,
        "interaction_courtesy_eligible_actor_ticks": courtesy_eligible_ticks,
        "interaction_courtesy_blocker_actor_ticks": courtesy_blocker_ticks,
        "interaction_available_gap_events": offered,
        "interaction_available_gap_event_count": len(offered),
        "interaction_available_regions": availability_regions,
        "interaction_candidate_gap_events": candidate_events,
        "interaction_candidate_gap_event_count": len(candidate_events),
        "interaction_through_lane_finite_entry_pair_candidate_count": sum(
            event.get("target_lane_index") == road.through[0].index
            and event.get("predicted_entry_pair", {}).get("status") == "finite_pair"
            for event in candidate_events
        ),
        "interaction_unique_predicted_entry_pair_count": len({
            (event["plan_id"],
             event.get("predicted_entry_pair", {}).get("rear_actor_id"),
             event.get("predicted_entry_pair", {}).get("front_actor_id"))
            for event in candidate_events
            if event.get("target_lane_index") == road.through[0].index
            and event.get("predicted_entry_pair", {}).get("status") == "finite_pair"
        }),
        "interaction_candidate_gap_rejected_count": sum(
            not bool(event.get("accepted", False)) for event in candidate_events
        ),
        "interaction_gap_not_evaluated_count": sum(
            int(plan.get("gap_not_evaluated_count", 0)) for plan in all_evaluations
        ),
        "interaction_candidate_pair_attribution_status": (
            "checker_samples_and_stable_intervals_with_explicit_ambiguity"
            if candidate_events else "no_candidate_events"
        ),
        "interaction_unreleased_plan_evaluation_count": len(unreleased_plans),
        "interaction_negotiation_success": (
            take_decision is not None and take_decision.negotiation_success
            and not contact_or_invalid
        ),
        "interaction_outcome": log.outcome,
        "interaction_void": bool(log.void),
        "interaction_take_plan_id": None if take is None else take.get("plan_id"),
        "interaction_take_plan_relative_time_s": (
            None if take is None else take.get("plan_relative_time_s")
        ),
        "interaction_take_policy_source": (
            None if take is None else take.get("policy_source")
        ),
        "interaction_take_policy_status": (
            None if take is None else take.get("policy_status")
        ),
        "interaction_take_policy_budget_sha256": (
            None if take is None else take.get("policy_budget_sha256")
        ),
        "interaction_take_policy_prediction_budget_sha256": (
            None if take is None else take.get("policy_prediction_budget_sha256")
        ),
    }
    if take_decision is None:
        result["take_gap_category"] = "unclassified"
        result["take_gap_reason"] = "no_take"
    else:
        result.update(take_decision.as_row())
    result.update(summarize_checked_pairs(candidate_events))
    # Keep the unprefixed convenience field consistent with the run-level
    # contact/void filter, rather than leaking the local snapshot verdict.
    result["negotiation_success"] = result["interaction_negotiation_success"]
    return result
