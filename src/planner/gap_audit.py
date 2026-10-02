"""Attribute the checker's actual sample/interval evaluations to traffic gaps.

This module consumes the masks and clearances used by the checker. It does not
decide candidate feasibility. A finite interval pair is named only when the
checker's relative-position bounds prove the same actors bound ego throughout
that interval. Ambiguous intervals remain explicit and keep their actor checks.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from ..traffic.actors import TrafficActor
from .candidates import Sampled


@dataclass
class ActorCheckTrace:
    actor: TrafficActor
    positions: np.ndarray
    sample_active: np.ndarray
    sample_clearance: np.ndarray
    interval_active: np.ndarray
    interval_clearance_lower: np.ndarray
    centre_delta_low: np.ndarray
    centre_delta_high: np.ndarray


def summarize_gap_checks(
    sampled: Sampled, traces: list[ActorCheckTrace],
    required: np.ndarray, required_upper: np.ndarray, *, lane_index: int,
) -> dict:
    """Compress actual checker results, retaining denominators and provenance.

    Sample and interval counts are different units and are never added into a
    success rate. Gap sizes are between the bounding actors' bumpers, whereas
    clearance and slack are measured between ego and each actor.
    """
    actors = []
    for trace in traces:
        row = {"actor_id": trace.actor.actor_id,
               "lane_index": trace.actor.lane_index}
        for kind, active, clearance, gate in (
            ("sample", trace.sample_active, trace.sample_clearance, required),
            ("interval", trace.interval_active, trace.interval_clearance_lower,
             required_upper),
        ):
            indices = np.flatnonzero(active)
            slack = clearance[indices] - gate[indices]
            row[f"{kind}_check_count"] = int(len(indices))
            row[f"{kind}_rejection_count"] = int(np.count_nonzero(slack < 0.0))
            if len(indices):
                index = int(indices[np.argmin(slack)])
                row[f"{kind}_minimum_slack_m"] = float(clearance[index] - gate[index])
                row[f"{kind}_clearance_at_limit_m"] = float(clearance[index])
                row[f"{kind}_required_at_limit_m"] = float(gate[index])
                row[f"{kind}_limit_start_s"] = float(sampled.t[index])
                row[f"{kind}_limit_end_s"] = float(sampled.t[index + (kind == 'interval')])
        actors.append(row)

    target = [trace for trace in traces if trace.actor.lane_index == lane_index]
    midpoint_s = sampled.candidate.speed.s_of(0.5 * (sampled.t[:-1] + sampled.t[1:]))
    events: list[dict] = []
    for kind in ("sample", "interval"):
        previous_key = None
        previous_index = -2
        for index in range(len(sampled.t) - (kind == "interval")):
            interval = kind == "interval"
            active = [trace for trace in target if (
                trace.interval_active[index] if interval else trace.sample_active[index]
            )]
            if not active:
                previous_key = None
                continue
            t0 = float(sampled.t[index])
            t1 = float(sampled.t[index + interval])
            midpoint = 0.5 * (t0 + t1)
            ego_s = (float(midpoint_s[index]) if interval
                     else float(sampled.s[index]))
            positions = {trace.actor.actor_id: (
                float(0.5 * (trace.positions[index] + trace.positions[index + 1])) if interval
                else float(trace.positions[index])
            ) for trace in active}
            front = min((trace for trace in active
                         if positions[trace.actor.actor_id] >= ego_s),
                        key=lambda trace: (positions[trace.actor.actor_id], trace.actor.actor_id),
                        default=None)
            rear = max((trace for trace in active
                        if positions[trace.actor.actor_id] < ego_s),
                       key=lambda trace: (positions[trace.actor.actor_id], trace.actor.actor_id),
                       default=None)
            stable = True
            if interval:
                # Side bounds come directly from the checker's conservative
                # relative polynomial enclosure. CV actor ordering is linear,
                # so checking both endpoints excludes crossings between them.
                stable = ((front is None or front.centre_delta_low[index] >= 0.0)
                          and (rear is None or rear.centre_delta_high[index] < 0.0))
                for trace in active:
                    if trace is front or trace is rear:
                        continue
                    at_ends = trace.positions[index:index + 2]
                    outside_front = front is not None and np.all(
                        at_ends > front.positions[index:index + 2]
                    )
                    outside_rear = rear is not None and np.all(
                        at_ends < rear.positions[index:index + 2]
                    )
                    stable = stable and bool(outside_front or outside_rear)
            pair_status = ("ambiguous_interval_pair" if not stable else
                           "finite_pair" if front is not None and rear is not None
                           else "one_sided")
            bounded = [trace for trace in (front, rear) if trace is not None]
            evaluated = bounded if stable else active
            gate = float(required_upper[index] if interval else required[index])
            def clearance(trace: ActorCheckTrace) -> float:
                return float(trace.interval_clearance_lower[index] if interval
                             else trace.sample_clearance[index])
            limiting = min(evaluated, key=lambda trace: (clearance(trace), trace.actor.actor_id))
            value = clearance(limiting)
            slack = value - gate
            front_id = front.actor.actor_id if stable and front is not None else None
            rear_id = rear.actor.actor_id if stable and rear is not None else None
            gap_low = gap_high = None
            if pair_status == "finite_pair":
                lengths = 0.5 * (front.actor.length_m + rear.actor.length_m)
                gap = (front.positions[index:index + 2] - rear.positions[index:index + 2]
                       - lengths) if interval else np.array([
                           positions[front_id] - positions[rear_id] - lengths
                       ])
                gap_low, gap_high = float(np.min(gap)), float(np.max(gap))
            key = (kind, pair_status, front_id, rear_id)
            if key == previous_key and previous_index + 1 == index:
                event = events[-1]
                event["end_time_s"] = t1
                event["check_count"] += 1
                event["rejected_check_count"] += int(slack < 0.0)
                if gap_low is not None:
                    event["minimum_gap_m"] = min(event["minimum_gap_m"], gap_low)
                    event["maximum_gap_m"] = max(event["maximum_gap_m"], gap_high)
            else:
                event = {
                    "method": kind, "lane_index": lane_index,
                    "pair_status": pair_status,
                    "front_actor_id": front_id, "rear_actor_id": rear_id,
                    "start_time_s": t0, "end_time_s": t1,
                    "check_count": 1, "rejected_check_count": int(slack < 0.0),
                    "minimum_gap_m": gap_low, "maximum_gap_m": gap_high,
                    "minimum_slack_m": None,
                    "value_kind": "interval_lower_bound" if interval else "sampled_clearance",
                }
                events.append(event)
            if event["minimum_slack_m"] is None or slack < event["minimum_slack_m"]:
                event.update(minimum_slack_m=slack, limiting_actor_id=limiting.actor.actor_id,
                             clearance_at_limit_m=value, required_at_limit_m=gate,
                             limit_start_s=t0, limit_end_s=t1)
            previous_key, previous_index = key, index
    return {"version": "checker_gap_audit_v1", "target_lane_index": lane_index,
            "actor_checks": actors, "pair_checks": events}
