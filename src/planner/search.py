"""Candidate search: generate -> envelope -> traffic gaps -> cost -> argmin.

No solver and no iteration. Traffic-gap filtering is enabled when callers pass
observed actors; it does not create or evolve the traffic fleet. The fallback
holds the current lateral position and sheds speed; when traffic is supplied,
its predicted clearance is reported but not guaranteed. Diagnostics are
returned on every call.
"""
from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass, field

import numpy as np
from numpy.typing import ArrayLike

from ..funnel.margin import (
    ConstantMargin,
    MarginPolicy,
    MarginProfile,
    MeasuredMargin,
    NoMargin,
)
from ..funnel.situation_margin import SituationMargin
from ..model.params import REFERENCE_CAR, VehicleParams
from ..road.road import MergeRoad
from ..traffic.actors import TrafficActor
from .candidates import Candidate, CandidateGrid, Sampled, generate, make_path, make_speed
from .cost import CostBreakdown, CostWeights, evaluate
from .envelope import Envelope, Verdict, rejection_histogram
from .gap_events import candidate_target_lane_gap
from .interactions import InteractionVerdict, check_candidate_clearance

# Fallback deceleration. Comfortable maximum rather than emergency braking: the
# fallback means "no plan is available", not "something is about to hit us".
FALLBACK_DECEL = -4.0


@dataclass(frozen=True)
class Diagnostics:
    """What happened during one planning call. Logged every cycle."""

    n_candidates: int
    n_survivors: int
    rejections: dict[str, int]
    cost: CostBreakdown | None
    fallback: bool
    method: str
    # Deterministic compute proxy: candidates actually sampled and checked.
    # Wall-clock is logged separately by the loop; this is what stays identical
    # on another machine, which the reproducibility criterion needs.
    work_units: int
    gap_rejections: int = 0
    interaction_work_units: int = 0
    interval_work_units: int = 0
    gap_rejections_interval_only: int = 0
    gap_candidate_events: tuple[dict, ...] = ()
    selected_gap_candidate_index: int | str | None = None
    gap_not_evaluated_count: int = 0
    minimum_predicted_clearance_m: float | None = None
    minimum_predicted_slack_m: float | None = None
    limiting_actor_id: str | None = None
    limiting_time_s: float | None = None
    limiting_lane_index: int | None = None
    predicted_clearance_at_limit_m: float | None = None
    required_clearance_at_limit_m: float | None = None
    fallback_gap_safe: bool | None = None
    fallback_envelope_safe: bool | None = None
    fallback_envelope_binding: str | None = None
    traffic_emergency_required: bool = False
    margin_policy: str = "A"
    margin_constant_m: float | None = None
    margin_epsilon: float | None = None
    margin_source: str | None = None
    margin_status: str | None = None
    margin_budget_path: str | None = None
    margin_budget_sha256: str | None = None
    margin_prediction_budget_path: str | None = None
    margin_prediction_budget_sha256: str | None = None
    margin_coverage_scope: str | None = None
    margin_out_of_support_candidates: int = 0
    margin_selected_out_of_support: bool = False
    margin_selected_out_of_support_features: tuple[str, ...] = ()
    required_clearance_peak_m: float = 0.0
    lateral_margin_peak_m: float = 0.0
    # Unlike the sampled minima above, this is an interval enclosure lower
    # bound. A negative value can be conservative over-rejection.
    minimum_interval_clearance_lower_bound_m: float | None = None
    minimum_interval_slack_lower_bound_m: float | None = None
    limiting_interval_actor_id: str | None = None
    limiting_interval_start_s: float | None = None
    limiting_interval_end_s: float | None = None
    limiting_interval_lane_index: int | None = None

    def as_row(self) -> dict:
        row = {"n_candidates": self.n_candidates, "n_survivors": self.n_survivors,
               "fallback": self.fallback, "method": self.method,
               "work_units": self.work_units,
               "gap_rejections": self.gap_rejections,
               "interaction_work_units": self.interaction_work_units,
               "interval_work_units": self.interval_work_units,
               "gap_rejections_interval_only": self.gap_rejections_interval_only,
               "gap_candidate_events": list(self.gap_candidate_events),
               "gap_candidate_index_basis": "envelope_survivor_order_within_plan",
               "selected_gap_candidate_index": self.selected_gap_candidate_index,
               "gap_not_evaluated_count": self.gap_not_evaluated_count,
               "traffic_emergency_required": self.traffic_emergency_required,
               "fallback_envelope_safe": self.fallback_envelope_safe,
               "fallback_envelope_binding": self.fallback_envelope_binding,
               "margin_policy": self.margin_policy,
               "margin_out_of_support_candidates": self.margin_out_of_support_candidates,
               "margin_selected_out_of_support": self.margin_selected_out_of_support,
               "margin_selected_out_of_support_features": (
                   self.margin_selected_out_of_support_features
               ),
               "required_clearance_peak_m": self.required_clearance_peak_m,
               "lateral_margin_peak_m": self.lateral_margin_peak_m}
        row.update({f"rej_{k}": v for k, v in self.rejections.items()})
        if self.cost is not None:
            row.update({f"cost_{k}": v for k, v in self.cost.as_dict().items()})
        if self.minimum_predicted_clearance_m is not None:
            row["minimum_predicted_clearance_m"] = self.minimum_predicted_clearance_m
        if self.minimum_predicted_slack_m is not None:
            row["minimum_predicted_slack_m"] = self.minimum_predicted_slack_m
        if self.limiting_actor_id is not None:
            row["limiting_actor_id"] = self.limiting_actor_id
        if self.limiting_time_s is not None:
            row["limiting_time_s"] = self.limiting_time_s
        if self.limiting_lane_index is not None:
            row["limiting_lane_index"] = self.limiting_lane_index
        if self.predicted_clearance_at_limit_m is not None:
            row["predicted_clearance_at_limit_m"] = self.predicted_clearance_at_limit_m
        if self.required_clearance_at_limit_m is not None:
            row["required_clearance_at_limit_m"] = self.required_clearance_at_limit_m
        if self.margin_constant_m is not None:
            row["margin_constant_m"] = self.margin_constant_m
        if self.margin_epsilon is not None:
            row["margin_epsilon"] = self.margin_epsilon
        if self.margin_source is not None:
            row["margin_source"] = self.margin_source
        if self.margin_status is not None:
            row["margin_status"] = self.margin_status
        if self.margin_budget_path is not None:
            row["margin_budget_path"] = self.margin_budget_path
        if self.margin_budget_sha256 is not None:
            row["margin_budget_sha256"] = self.margin_budget_sha256
        if self.margin_prediction_budget_path is not None:
            row["margin_prediction_budget_path"] = self.margin_prediction_budget_path
        if self.margin_prediction_budget_sha256 is not None:
            row["margin_prediction_budget_sha256"] = self.margin_prediction_budget_sha256
        if self.margin_coverage_scope is not None:
            row["margin_coverage_scope"] = self.margin_coverage_scope
        if self.fallback_gap_safe is not None:
            row["fallback_gap_safe"] = self.fallback_gap_safe
        for key in ("minimum_interval_clearance_lower_bound_m",
                    "minimum_interval_slack_lower_bound_m",
                    "limiting_interval_actor_id", "limiting_interval_start_s",
                    "limiting_interval_end_s", "limiting_interval_lane_index"):
            value = getattr(self, key)
            if value is not None:
                row[key] = value
        return row


@dataclass(frozen=True)
class Plan:
    """The chosen trajectory and how it was chosen. `trajectory` is never None."""

    trajectory: Sampled
    diagnostics: Diagnostics = field(repr=False)

    @property
    def is_fallback(self) -> bool:
        return self.diagnostics.fallback

    @property
    def requires_traffic_emergency_action(self) -> bool:
        """Whether the fallback also violates predicted traffic clearance."""
        return self.diagnostics.traffic_emergency_required


def fallback_plan(road: MergeRoad, s0: float, d0: float, v0: float, acc0: float,
                  horizon: float, dt: float) -> Sampled:
    """Hold the current lateral position and shed speed."""
    here = min(road.lanes, key=lambda lane: abs(lane.d_center - d0))
    v_end = max(0.0, v0 + FALLBACK_DECEL * horizon)

    # A long transition to the current lane centre: the path barely moves
    # laterally, which is what "hold position" means in this parameterisation.
    path = make_path(road, here, s0=s0, d0=d0, dd0=0.0, ddd0=0.0,
                     L=max(horizon * max(v0, 1.0), 1.0))
    speed = make_speed(s0=s0, v0=v0, acc0=acc0, v_target=v_end, T=horizon)
    return Candidate(path=path, speed=speed).sample(road, dt=dt, T=horizon)


def plan(
    road: MergeRoad,
    s0: float,
    d0: float,
    v0: float,
    acc0: float,
    *,
    v_ref: float,
    envelope: Envelope | None = None,
    grid: CandidateGrid | None = None,
    weights: CostWeights | None = None,
    params: VehicleParams = REFERENCE_CAR,
    dd0: float = 0.0,
    ddd0: float = 0.0,
    dt: float = 0.02,
    method: str = "grid",
    carry: tuple | None = None,
    traffic: Sequence[TrafficActor] = (),
    required_clearance_m: ArrayLike | None = None,
    lateral_margin_m: ArrayLike | None = None,
    margin_policy: MarginPolicy | None = None,
    record_gap_candidate_events: bool = True,
) -> Plan:
    """One planning cycle. Lower cost wins; nothing survives means fallback.

    `carry` is the lane change under way, if any (candidates.generate).
    """
    if method != "grid":
        raise NotImplementedError(f"search method {method!r} lands in week 7")
    if not isinstance(record_gap_candidate_events, bool):
        raise TypeError("record_gap_candidate_events must be bool.")
    traffic = tuple(traffic)
    if any(not isinstance(actor, TrafficActor) for actor in traffic):
        raise TypeError("traffic must contain TrafficActor values.")
    if margin_policy is not None and (required_clearance_m is not None
                                      or lateral_margin_m is not None):
        raise ValueError(
            "pass either margin_policy or explicit clearance arrays, not both."
        )
    if margin_policy is not None and not isinstance(margin_policy, MarginPolicy):
        raise TypeError("margin_policy must implement the MarginPolicy protocol.")
    if margin_policy is None and required_clearance_m is None and lateral_margin_m is None:
        margin_policy = NoMargin()

    grid = grid or CandidateGrid()
    envelope = envelope or Envelope(params, road)

    candidates = generate(road, s0=s0, d0=d0, v0=v0, acc0=acc0,
                          dd0=dd0, ddd0=ddd0, v_ref=v_ref, grid=grid, carry=carry)
    sampled = [c.sample(road, dt=dt, T=grid.horizon) for c in candidates]
    survivors, verdicts = envelope.filter(sampled)

    def expanded(values: ArrayLike | None, candidate: Sampled, name: str) -> np.ndarray:
        if values is None:
            return np.zeros_like(candidate.t, dtype=np.float64)
        try:
            array = np.asarray(values, dtype=np.float64)
        except (TypeError, ValueError) as exc:
            raise ValueError(f"{name} must be numeric.") from exc
        if array.ndim == 0:
            array = np.full_like(candidate.t, float(array), dtype=np.float64)
        elif array.ndim != 1 or array.size != candidate.t.size:
            raise ValueError(f"{name} must be scalar or match candidate time samples.")
        if not np.all(np.isfinite(array)) or np.any(array < 0.0):
            raise ValueError(f"{name} must contain finite non-negative values.")
        return array

    def profile(candidate: Sampled) -> MarginProfile:
        if margin_policy is not None:
            return margin_policy.profile(candidate)
        return MarginProfile(
            longitudinal_m=expanded(required_clearance_m, candidate, "required_clearance_m"),
            lateral_m=expanded(lateral_margin_m, candidate, "lateral_margin_m"),
        )

    policy_metadata: dict[str, object] = {
        "margin_policy": "custom",
        "margin_constant_m": None,
        "margin_epsilon": None,
        "margin_source": None,
        "margin_status": None,
        "margin_budget_path": None,
        "margin_budget_sha256": None,
        "margin_prediction_budget_path": None,
        "margin_prediction_budget_sha256": None,
        "margin_coverage_scope": None,
    }
    if isinstance(margin_policy, NoMargin):
        policy_metadata["margin_policy"] = "A"
    elif isinstance(margin_policy, ConstantMargin):
        policy_metadata["margin_policy"] = "B"
        policy_metadata["margin_constant_m"] = margin_policy.clearance_m
    elif isinstance(margin_policy, MeasuredMargin):
        policy_metadata.update({
            "margin_policy": "C",
            "margin_epsilon": margin_policy.epsilon,
            "margin_source": margin_policy.source,
            "margin_status": margin_policy.status,
            "margin_budget_path": margin_policy.budget_path,
            "margin_budget_sha256": margin_policy.budget_sha256,
            "margin_coverage_scope": margin_policy.coverage_scope,
        })
    elif isinstance(margin_policy, SituationMargin):
        policy_metadata.update({
            "margin_policy": "C",
            "margin_epsilon": margin_policy.epsilon,
            "margin_source": margin_policy.source,
            "margin_status": margin_policy.status,
            "margin_budget_path": margin_policy.budget_path,
            "margin_budget_sha256": margin_policy.budget_sha256,
            "margin_prediction_budget_path": margin_policy.prediction_budget_path,
            "margin_prediction_budget_sha256": margin_policy.prediction_budget_sha256,
            "margin_coverage_scope": margin_policy.coverage_scope,
        })

    elif margin_policy is not None:
        # Only registered implementations can claim the measured C label.
        # A third-party policy with an arm='C' attribute remains custom.
        from ..funnel.stage7_residual import Stage7ResidualMargin
        from ..funnel.stage7_global_margin import Stage7GlobalTrackingMargin
        if isinstance(margin_policy, (Stage7ResidualMargin, Stage7GlobalTrackingMargin)):
            policy_metadata["margin_policy"] = "C"
            for attribute in ("epsilon", "source", "status", "budget_path", "budget_sha256",
                              "prediction_budget_path", "prediction_budget_sha256", "coverage_scope"):
                policy_metadata["margin_" + attribute] = getattr(margin_policy, attribute, None)

    # The interaction check is downstream of vehicle/road feasibility: an
    # infeasible trajectory has no reason to consume prediction work.
    safe_survivors: list[Sampled] = []
    survivor_interactions: list[tuple[InteractionVerdict, MarginProfile]] = []
    gap_rejections = interaction_work_units = interval_work_units = 0
    gap_rejections_interval_only = 0
    margin_out_of_support_candidates = 0
    gap_candidate_events: list[dict] = []
    safe_candidate_indices: list[int] = []
    gap_not_evaluated_count = len(sampled) - len(survivors)
    for candidate_index, candidate in enumerate(survivors):
        candidate_margin = profile(candidate)
        margin_out_of_support_candidates += int(candidate_margin.out_of_support)
        interaction = check_candidate_clearance(
            candidate, road, traffic,
            required_clearance_m=candidate_margin.longitudinal_m,
            lateral_margin_m=candidate_margin.lateral_m,
            params=params,
            margin_knots=candidate_margin.knots,
            record_gap_audit=bool(traffic) and record_gap_candidate_events,
        )
        interaction_work_units += interaction.checked_samples
        interval_work_units += interaction.checked_intervals
        sampled_failed = (interaction.minimum_slack_m is not None
                          and interaction.minimum_slack_m < 0.0)
        interval_failed = interaction.interval_rejections > 0
        rejection_kind = (
            "accepted" if interaction.accepted else
            "sampled_and_interval" if sampled_failed and interval_failed else
            "sampled" if sampled_failed else
            "interval" if interval_failed else "other_gap_rejection"
        )
        if traffic and record_gap_candidate_events:
            entry_pair = candidate_target_lane_gap(candidate, road, traffic, params=params)
            bounding_ids = (
                entry_pair["front_actor_id"], entry_pair["rear_actor_id"]
            )
            gap_candidate_events.append({
                "candidate_index": candidate_index,
                "candidate_index_basis": "envelope_survivor_order_within_plan",
                "target_lane_index": candidate.candidate.path.target_lane.index,
                "accepted": interaction.accepted,
                "reason": rejection_kind,
                "limiting_actor_id": interaction.limiting_actor_id,
                "limiting_time_s": interaction.limiting_time_s,
                "limiting_lane_index": interaction.limiting_lane_index,
                "clearance_at_limit_m": interaction.clearance_at_limit_m,
                "required_at_limit_m": interaction.required_at_limit_m,
                "minimum_slack_m": interaction.minimum_slack_m,
                "minimum_interval_slack_lower_bound_m": (
                    interaction.minimum_interval_slack_lower_bound_m
                ),
                "limiting_interval_actor_id": interaction.limiting_interval_actor_id,
                "limiting_interval_start_s": interaction.limiting_interval_start_s,
                "limiting_interval_end_s": interaction.limiting_interval_end_s,
                "checked_samples": interaction.checked_samples,
                "checked_intervals": interaction.checked_intervals,
                "predicted_entry_pair": entry_pair,
                "checked_gaps": interaction.gap_audit,
                "lane_change_candidate": (
                    road.lane_at(float(candidate.d[0]), float(candidate.s[0]))
                    != candidate.candidate.path.target_lane
                ),
                "limiting_actor_in_entry_pair": (
                    interaction.limiting_actor_id in bounding_ids
                    if interaction.limiting_actor_id is not None else None
                ),
            })
        if interaction.accepted:
            safe_survivors.append(candidate)
            survivor_interactions.append((interaction, candidate_margin))
            safe_candidate_indices.append(candidate_index)
        else:
            gap_rejections += 1
            if interaction.interval_rejections and (
                interaction.minimum_slack_m is None
                or interaction.minimum_slack_m >= 0.0
            ):
                gap_rejections_interval_only += 1
    survivors = safe_survivors

    # Work includes sample-by-actor and interval-by-actor comparisons. This is
    # a deterministic proxy; its wall-time calibration must be repeated after
    # adding the more expensive interval enclosure operations.
    work_units = len(sampled) * (len(sampled[0].t) if sampled else 0)
    work_units += interaction_work_units + interval_work_units
    rejections = rejection_histogram(verdicts)
    if traffic:
        rejections["gap_clearance"] = gap_rejections

    if not survivors:
        fallback = fallback_plan(road, s0, d0, v0, acc0, grid.horizon, dt)
        fallback_envelope = envelope.check(fallback)
        fallback_interaction = None
        fallback_margin = profile(fallback)
        margin_out_of_support_candidates += int(fallback_margin.out_of_support)
        if traffic:
            fallback_interaction = check_candidate_clearance(
                fallback, road, traffic,
                required_clearance_m=fallback_margin.longitudinal_m,
                lateral_margin_m=fallback_margin.lateral_m,
                params=params,
                margin_knots=fallback_margin.knots,
            )
            interaction_work_units += fallback_interaction.checked_samples
            interval_work_units += fallback_interaction.checked_intervals
            work_units += (fallback_interaction.checked_samples
                           + fallback_interaction.checked_intervals)
        return Plan(
            trajectory=fallback,
            diagnostics=Diagnostics(
                n_candidates=len(sampled), n_survivors=0,
                rejections=rejections, cost=None,
                fallback=True, method=method, work_units=work_units,
                fallback_envelope_safe=fallback_envelope.feasible,
                fallback_envelope_binding=fallback_envelope.binding,
                gap_rejections=gap_rejections,
                interaction_work_units=interaction_work_units,
                interval_work_units=interval_work_units,
                gap_rejections_interval_only=gap_rejections_interval_only,
                gap_candidate_events=tuple(gap_candidate_events),
                selected_gap_candidate_index="fallback" if traffic else None,
                gap_not_evaluated_count=gap_not_evaluated_count,
                margin_out_of_support_candidates=margin_out_of_support_candidates,
                margin_selected_out_of_support=fallback_margin.out_of_support,
                margin_selected_out_of_support_features=(
                    fallback_margin.out_of_support_features
                ),
                minimum_predicted_clearance_m=(
                    None if fallback_interaction is None
                    else fallback_interaction.minimum_clearance_m
                ),
                minimum_predicted_slack_m=(
                    None if fallback_interaction is None
                    else fallback_interaction.minimum_slack_m
                ),
                limiting_actor_id=(
                    None if fallback_interaction is None
                    else fallback_interaction.limiting_actor_id
                ),
                limiting_time_s=(
                    None if fallback_interaction is None
                    else fallback_interaction.limiting_time_s
                ),
                limiting_lane_index=(
                    None if fallback_interaction is None
                    else fallback_interaction.limiting_lane_index
                ),
                predicted_clearance_at_limit_m=(
                    None if fallback_interaction is None
                    else fallback_interaction.clearance_at_limit_m
                ),
                required_clearance_at_limit_m=(
                    None if fallback_interaction is None
                    else fallback_interaction.required_at_limit_m
                ),
                fallback_gap_safe=(
                    None if fallback_interaction is None
                    else fallback_interaction.accepted
                ),
                traffic_emergency_required=(
                    fallback_interaction is not None
                    and not fallback_interaction.accepted
                ),
                required_clearance_peak_m=float(np.max(fallback_margin.longitudinal_m)),
                lateral_margin_peak_m=float(np.max(fallback_margin.lateral_m)),
                minimum_interval_clearance_lower_bound_m=(
                    None if fallback_interaction is None
                    else fallback_interaction.minimum_interval_clearance_lower_bound_m
                ),
                minimum_interval_slack_lower_bound_m=(
                    None if fallback_interaction is None
                    else fallback_interaction.minimum_interval_slack_lower_bound_m
                ),
                limiting_interval_actor_id=(
                    None if fallback_interaction is None
                    else fallback_interaction.limiting_interval_actor_id
                ),
                limiting_interval_start_s=(
                    None if fallback_interaction is None
                    else fallback_interaction.limiting_interval_start_s
                ),
                limiting_interval_end_s=(
                    None if fallback_interaction is None
                    else fallback_interaction.limiting_interval_end_s
                ),
                limiting_interval_lane_index=(
                    None if fallback_interaction is None
                    else fallback_interaction.limiting_interval_lane_index
                ),
                **policy_metadata),
        )

    scored = [
        (evaluate(s, road, v_ref, params.a_lat_max, weights), s,
         interaction, candidate_margin, candidate_index)
        for s, (interaction, candidate_margin), candidate_index in zip(
            survivors, survivor_interactions, safe_candidate_indices
        )
    ]
    def selection_key(item):
        # Optional controlled-demo progress objective. Applied only AFTER all
        # dynamics, road and traffic checks; never rescues rejected paths.
        if grid.prefer_minimum_carry_extension and carry is not None:
            path = item[1].candidate.path
            if path.target_lane == carry[0]:
                return (0, path.L, item[0].total)
            return (1, 0.0, item[0].total)
        return (0, 0.0, item[0].total)

    best_cost, best, best_interaction, best_margin, best_candidate_index = min(
        scored, key=selection_key
    )

    return Plan(
        trajectory=best,
        diagnostics=Diagnostics(
            n_candidates=len(sampled), n_survivors=len(survivors),
            rejections=rejections, cost=best_cost,
            fallback=False, method=method, work_units=work_units,
            gap_rejections=gap_rejections,
            interaction_work_units=interaction_work_units,
            interval_work_units=interval_work_units,
            gap_rejections_interval_only=gap_rejections_interval_only,
            gap_candidate_events=tuple(gap_candidate_events),
            selected_gap_candidate_index=best_candidate_index if traffic else None,
            gap_not_evaluated_count=gap_not_evaluated_count,
            margin_out_of_support_candidates=margin_out_of_support_candidates,
            margin_selected_out_of_support=best_margin.out_of_support,
            margin_selected_out_of_support_features=(
                best_margin.out_of_support_features
            ),
            minimum_predicted_clearance_m=best_interaction.minimum_clearance_m,
            minimum_predicted_slack_m=best_interaction.minimum_slack_m,
            limiting_actor_id=best_interaction.limiting_actor_id,
            limiting_time_s=best_interaction.limiting_time_s,
            limiting_lane_index=best_interaction.limiting_lane_index,
            predicted_clearance_at_limit_m=best_interaction.clearance_at_limit_m,
            required_clearance_at_limit_m=best_interaction.required_at_limit_m,
            fallback_gap_safe=None,
            required_clearance_peak_m=float(np.max(best_margin.longitudinal_m)),
            lateral_margin_peak_m=float(np.max(best_margin.lateral_m)),
            minimum_interval_clearance_lower_bound_m=(
                best_interaction.minimum_interval_clearance_lower_bound_m
            ),
            minimum_interval_slack_lower_bound_m=(
                best_interaction.minimum_interval_slack_lower_bound_m
            ),
            limiting_interval_actor_id=best_interaction.limiting_interval_actor_id,
            limiting_interval_start_s=best_interaction.limiting_interval_start_s,
            limiting_interval_end_s=best_interaction.limiting_interval_end_s,
            limiting_interval_lane_index=best_interaction.limiting_interval_lane_index,
            **policy_metadata),
    )
