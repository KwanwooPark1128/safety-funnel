"""Pairwise longitudinal clearance checks for a candidate merge trajectory.

This module consumes synchronized lane-relative vehicle-centre positions. It
does not choose which traffic actors bound the gap, predict their motion, or
set a safety margin; callers supply those decisions explicitly.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from numpy.typing import ArrayLike, NDArray


@dataclass(frozen=True)
class GapClearance:
    """Per-sample bumper clearances and the caller-defined acceptance result."""

    lead_clearance_m: NDArray[np.float64]
    rear_clearance_m: NDArray[np.float64]
    accepted: NDArray[np.bool_]


@dataclass(frozen=True)
class PairwiseClearance:
    """Unsigned bumper clearance between two actors at synchronized samples."""

    clearance_m: NDArray[np.float64]
    accepted: NDArray[np.bool_]


def _nonnegative_samples(values: ArrayLike, name: str) -> NDArray[np.float64]:
    result = _positions(values, name)
    if np.any(result < 0.0):
        raise ValueError(f"{name} must contain finite non-negative values.")
    return result


def _positions(values: ArrayLike, name: str) -> NDArray[np.float64]:
    try:
        result = np.asarray(values, dtype=np.float64)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"{name} must be numeric.") from exc
    if result.ndim > 1:
        raise ValueError(f"{name} must be a scalar or one-dimensional samples.")
    if result.size == 0:
        raise ValueError(f"{name} must contain at least one sample.")
    if not np.all(np.isfinite(result)):
        raise ValueError(f"{name} must contain only finite positions.")
    if result.ndim == 0:
        result = result.reshape(1)
    return result


def _length(value: float | None, name: str) -> float:
    if value is None:
        raise ValueError(f"{name} is required when that vehicle is present.")
    try:
        result = float(value)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"{name} must be a finite positive length in metres.") from exc
    if not np.isfinite(result) or result <= 0.0:
        raise ValueError(f"{name} must be a finite positive length in metres.")
    return result


def check_pairwise_clearance(
    ego_s_m: ArrayLike,
    *,
    ego_length_m: float,
    other_s_m: ArrayLike,
    other_length_m: float,
    required_clearance_m: ArrayLike,
) -> PairwiseClearance:
    """Check unsigned bumper separation for one other actor over synchronized samples.

    Positions are vehicle-centre arc lengths on the same lane-relative axis.
    The absolute centre separation makes this check valid if the other actor
    changes from ahead to behind during the prediction horizon. Vehicle lengths
    account for footprints; ``required_clearance_m`` is the caller-supplied
    additional gap and may vary by sample.
    """
    ego_half = 0.5 * _length(ego_length_m, "ego_length_m")
    other_half = 0.5 * _length(other_length_m, "other_length_m")
    return check_directional_clearance(
        ego_s_m,
        ego_fore_m=ego_half,
        ego_aft_m=ego_half,
        other_s_m=other_s_m,
        other_fore_m=other_half,
        other_aft_m=other_half,
        required_clearance_m=required_clearance_m,
    )


def check_directional_clearance(
    ego_s_m: ArrayLike,
    *,
    ego_fore_m: ArrayLike,
    ego_aft_m: ArrayLike,
    other_s_m: ArrayLike,
    other_fore_m: ArrayLike,
    other_aft_m: ArrayLike,
    required_clearance_m: ArrayLike,
) -> PairwiseClearance:
    """Check bumper separation with CoG-referenced directional body extents.

    Positions and fore/aft extents share the lane-tangent axis.  This avoids
    treating a CoG as the geometric centre and permits the ego extents to vary
    as its body heading changes relative to the lane.
    """
    ego = _positions(ego_s_m, "ego_s_m")
    other = _positions(other_s_m, "other_s_m")
    ego_fore = _nonnegative_samples(ego_fore_m, "ego_fore_m")
    ego_aft = _nonnegative_samples(ego_aft_m, "ego_aft_m")
    other_fore = _nonnegative_samples(other_fore_m, "other_fore_m")
    other_aft = _nonnegative_samples(other_aft_m, "other_aft_m")
    required = _nonnegative_samples(required_clearance_m, "required_clearance_m")

    try:
        (ego_samples, other_samples, ego_fore_samples, ego_aft_samples,
         other_fore_samples, other_aft_samples, required_samples) = np.broadcast_arrays(
            ego, other, ego_fore, ego_aft, other_fore, other_aft, required
        )
    except ValueError as exc:
        raise ValueError("position, extent, and clearance samples must be broadcast-compatible.") from exc

    other_is_ahead = other_samples >= ego_samples
    with np.errstate(over="ignore", invalid="ignore"):
        clearance = np.where(
            other_is_ahead,
            (other_samples - other_aft_samples) - (ego_samples + ego_fore_samples),
            (ego_samples - ego_aft_samples) - (other_samples + other_fore_samples),
        )
    if not np.all(np.isfinite(clearance)):
        raise ValueError("directional clearance overflowed to a non-finite value.")
    return PairwiseClearance(
        clearance_m=np.asarray(clearance, dtype=np.float64),
        accepted=np.asarray(clearance >= required_samples, dtype=np.bool_),
    )


def check_gap_clearance(
    ego_s_m: ArrayLike,
    *,
    ego_length_m: float,
    required_clearance_m: ArrayLike,
    leader_s_m: ArrayLike | None = None,
    leader_length_m: float | None = None,
    follower_s_m: ArrayLike | None = None,
    follower_length_m: float | None = None,
) -> GapClearance:
    """Check front/rear bumper separation at synchronized trajectory samples.

    All longitudinal positions are vehicle-centre positions along the same
    lane-relative axis, in metres. Position arrays may be scalars or 1-D sample
    vectors and must broadcast together. A missing leader/follower means that
    side is open and its clearance is ``+inf``.

    ``required_clearance_m`` is the additional bumper-to-bumper separation
    required after vehicle footprints have been accounted for. It is mandatory
    so the caller cannot accidentally inherit an undocumented safety margin.
    A value of zero checks geometric non-overlap only; that alone is not a
    safety guarantee. The project must derive the value from its declared
    margin policy before using this helper in the planner.

    Acceptance is true only when both clearances meet the supplied requirement
    at every broadcast sample. Negative clearance represents footprint overlap.
    The caller is responsible for selecting the nearest relevant actors in the
    target lane and for predicting their positions consistently with the ego
    trajectory.
    """
    ego_length = _length(ego_length_m, "ego_length_m")
    ego = _positions(ego_s_m, "ego_s_m")
    required = _positions(required_clearance_m, "required_clearance_m")
    if np.any(required < 0.0):
        raise ValueError("required_clearance_m must be non-negative.")

    if leader_s_m is None:
        if leader_length_m is not None:
            raise ValueError("leader_length_m requires leader_s_m.")
        leader = None
        leader_length = None
    else:
        leader = _positions(leader_s_m, "leader_s_m")
        leader_length = _length(leader_length_m, "leader_length_m")

    if follower_s_m is None:
        if follower_length_m is not None:
            raise ValueError("follower_length_m requires follower_s_m.")
        follower = None
        follower_length = None
    else:
        follower = _positions(follower_s_m, "follower_s_m")
        follower_length = _length(follower_length_m, "follower_length_m")

    arrays = [ego, required]
    if leader is not None:
        arrays.append(leader)
    if follower is not None:
        arrays.append(follower)
    try:
        broadcast = np.broadcast_arrays(*arrays)
    except ValueError as exc:
        raise ValueError("position and clearance samples must be broadcast-compatible.") from exc

    ego_samples, required_samples = broadcast[:2]
    cursor = 2
    if leader is None:
        lead_clearance = np.full(ego_samples.shape, np.inf, dtype=np.float64)
    else:
        leader_samples = broadcast[cursor]
        cursor += 1
        with np.errstate(over="ignore", invalid="ignore"):
            lead_clearance = leader_samples - ego_samples - (leader_length + ego_length) / 2.0
        if not np.all(np.isfinite(lead_clearance)):
            raise ValueError("lead clearance overflowed to a non-finite value.")

    if follower is None:
        rear_clearance = np.full(ego_samples.shape, np.inf, dtype=np.float64)
    else:
        follower_samples = broadcast[cursor]
        with np.errstate(over="ignore", invalid="ignore"):
            rear_clearance = ego_samples - follower_samples - (follower_length + ego_length) / 2.0
        if not np.all(np.isfinite(rear_clearance)):
            raise ValueError("rear clearance overflowed to a non-finite value.")

    accepted = (lead_clearance >= required_samples) & (rear_clearance >= required_samples)
    return GapClearance(
        lead_clearance_m=np.asarray(lead_clearance, dtype=np.float64),
        rear_clearance_m=np.asarray(rear_clearance, dtype=np.float64),
        accepted=np.asarray(accepted, dtype=np.bool_),
    )
