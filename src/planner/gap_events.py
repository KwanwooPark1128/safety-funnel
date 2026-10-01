"""Describe the finite target-lane gap offered to one sampled candidate.

The pair is selected at the candidate's *first predicted CoG entry* into its
target lane.  It is a descriptive CV snapshot.  The pair at that instant is
not necessarily the actor responsible for rejection over the whole horizon;
``check_candidate_clearance`` remains the whole-trajectory decision.
"""
from __future__ import annotations

from collections.abc import Sequence

import numpy as np

from ..model.frames import longitudinal_extents
from ..model.params import REFERENCE_CAR, VehicleParams
from ..road.road import MergeRoad
from ..traffic.actors import TrafficActor
from .candidates import Sampled


def _first_entry_time(sampled: Sampled, road: MergeRoad) -> float | None:
    """Find the first target-lane sample, refining its preceding time bracket."""
    target = sampled.candidate.path.target_lane
    times = np.asarray(sampled.t, dtype=float)
    s = np.asarray(sampled.s, dtype=float)
    d = np.asarray(sampled.d, dtype=float)
    if (times.ndim != 1 or not len(times) or s.shape != times.shape
            or d.shape != times.shape or not np.all(np.isfinite(times))
            or not np.all(np.isfinite(s)) or not np.all(np.isfinite(d))
            or times[0] < 0.0 or np.any(np.diff(times) <= 0.0)):
        raise ValueError("sampled t, s, d must be finite, aligned, increasing samples.")

    def entered(t: float) -> bool:
        ego_s = float(sampled.candidate.speed.s_of(t))
        ego_d = float(sampled.candidate.path.d_of(ego_s))
        if not np.isfinite(ego_s) or not np.isfinite(ego_d):
            raise ValueError("candidate position is non-finite at entry search time.")
        return road.lane_at(ego_d, ego_s) == target

    # The sampled geometry identifies a bracket; the candidate polynomials
    # refine the crossing.  An entirely between-sample visit is not detected.
    index = next((i for i, (ego_s, ego_d) in enumerate(zip(s, d))
                  if road.lane_at(float(ego_d), float(ego_s)) == target), None)
    if index is None:
        return None
    if index == 0:
        return float(times[0])
    low, high = float(times[index - 1]), float(times[index])
    if entered(low):
        # A hand-built Sampled can disagree with its candidate.  Keep the
        # reported time tied to the actual sampled bracket in that case.
        raise ValueError("sampled positions disagree with the candidate polynomial.")
    if not entered(high):
        raise ValueError("sampled positions disagree with the candidate polynomial.")
    # 32 splits put a typical <=0.1 s planning sample below nanoseconds.
    for _ in range(32):
        middle = 0.5 * (low + high)
        if middle == low or middle == high:
            break
        if entered(middle):
            high = middle
        else:
            low = middle
    return high


def candidate_target_lane_gap(
    sampled: Sampled,
    road: MergeRoad,
    actors: Sequence[TrafficActor],
    *,
    params: VehicleParams = REFERENCE_CAR,
) -> dict[str, object]:
    """Return a JSON-serializable predicted entry pair and bumper clearances.

    ``None`` means an unbounded/missing side, never an infinite measurement.
    Actors retain their observed lane and use constant-velocity centre motion.
    The sampled time grid brackets first entry; a visit wholly between samples
    is outside this helper's detection scope.  This entry pair need not be the
    actor pair that limits or rejects the candidate elsewhere in the horizon.
    """
    if not isinstance(sampled, Sampled):
        raise TypeError("sampled must be a Sampled candidate trajectory.")
    if not isinstance(road, MergeRoad):
        raise TypeError("road must be a MergeRoad.")
    if not isinstance(params, VehicleParams):
        raise TypeError("params must be VehicleParams.")
    target = sampled.candidate.path.target_lane
    if target not in road.lanes:
        raise ValueError("candidate target lane is not on this road.")
    actors = tuple(actors)
    if any(not isinstance(actor, TrafficActor) for actor in actors):
        raise TypeError("actors must contain TrafficActor values.")
    actor_ids = [actor.actor_id for actor in actors]
    if len(set(actor_ids)) != len(actor_ids):
        raise ValueError("actor_id values must be unique within a planning snapshot.")
    valid_lane_indices = {lane.index for lane in road.lanes}
    if any(actor.lane_index not in valid_lane_indices for actor in actors):
        raise ValueError("actor lane_index is not on this road.")

    entry_time = _first_entry_time(sampled, road)
    result: dict[str, object] = {
        "target_lane_index": int(target.index),
        "entry_time_s": entry_time,
        "entry_ego_s_m": None,
        "entry_ego_d_m": None,
        "entry_ego_fore_m": None,
        "entry_ego_aft_m": None,
        "front_actor_id": None,
        "rear_actor_id": None,
        "front_clearance_m": None,
        "rear_clearance_m": None,
        "pair_gap_m": None,
        "one_sided_reason": None,
        "status": "no_sampled_target_lane_entry",
    }
    if entry_time is None:
        return result

    ego_s = float(sampled.candidate.speed.s_of(entry_time))
    ego_d = float(sampled.candidate.path.d_of(ego_s))
    psi_rel = float(np.arctan2(sampled.candidate.path.slope_of(ego_s), 1.0))
    if getattr(sampled.candidate, "representation", None) == "bicycle_nlp_rk4":
        psi_rel = float(np.interp(entry_time, sampled.t, sampled.candidate.body_heading))
    ego_fore, ego_aft = longitudinal_extents(psi_rel, params)
    fore, aft = float(ego_fore), float(ego_aft)
    if not all(np.isfinite(value) for value in (ego_s, ego_d, psi_rel, fore, aft)):
        raise ValueError("candidate entry pose or body extents are non-finite.")
    result.update(entry_ego_s_m=ego_s, entry_ego_d_m=ego_d,
                  entry_ego_fore_m=fore, entry_ego_aft_m=aft)

    predicted: list[tuple[float, TrafficActor]] = []
    for actor in actors:
        if actor.lane_index != target.index:
            continue
        actor_s = float(actor.predict_s([entry_time])[0])
        if not np.isfinite(actor_s):
            raise ValueError("actor CV position is non-finite at entry time.")
        if bool(target.exists_at(actor_s)):
            predicted.append((actor_s, actor))
    front = min(((position, actor) for position, actor in predicted
                 if position >= ego_s),
                key=lambda item: (item[0], item[1].actor_id), default=None)
    rear = max(((position, actor) for position, actor in predicted
                if position < ego_s),
               key=lambda item: (item[0], item[1].actor_id), default=None)

    if front is not None:
        front_s, front_actor = front
        result["front_actor_id"] = front_actor.actor_id
        result["front_clearance_m"] = float(
            front_s - 0.5 * front_actor.length_m - ego_s - fore
        )
    if rear is not None:
        rear_s, rear_actor = rear
        result["rear_actor_id"] = rear_actor.actor_id
        result["rear_clearance_m"] = float(
            ego_s - aft - rear_s - 0.5 * rear_actor.length_m
        )
    if front is not None and rear is not None:
        result["pair_gap_m"] = float(
            front[0] - 0.5 * front[1].length_m
            - rear[0] - 0.5 * rear[1].length_m
        )
        result["status"] = "finite_pair"
    else:
        result["status"] = "one_sided"
        result["one_sided_reason"] = (
            "no_target_lane_actors" if front is None and rear is None else
            "no_front_actor" if front is None else "no_rear_actor"
        )
    if any(isinstance(value, float) and not np.isfinite(value)
           for value in result.values()):
        raise ValueError("entry bumper gap or clearance is non-finite.")
    return result
