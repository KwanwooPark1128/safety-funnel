"""Gap acceptance between sampled ego candidates and observed traffic actors."""
from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass
from math import atan, comb

import numpy as np
from numpy.typing import ArrayLike

from ..model.frames import lateral_half_extent, longitudinal_extents
from ..model.params import REFERENCE_CAR, VehicleParams
from ..road.road import MergeRoad
from ..traffic.actors import TrafficActor
from .candidates import Sampled
from .gap import check_directional_clearance
from .gap_audit import ActorCheckTrace, summarize_gap_checks


@dataclass(frozen=True)
class InteractionVerdict:
    """Traffic-gap result for one candidate and the work it required."""

    accepted: bool
    minimum_clearance_m: float | None
    minimum_slack_m: float | None
    limiting_actor_id: str | None
    limiting_time_s: float | None
    limiting_lane_index: int | None
    clearance_at_limit_m: float | None
    required_at_limit_m: float | None
    checked_samples: int
    # These are conservative interval enclosures, separate from the sampled
    # minima above.  A negative lower bound can be a false alarm.
    checked_intervals: int = 0
    interval_rejections: int = 0
    minimum_interval_clearance_lower_bound_m: float | None = None
    minimum_interval_slack_lower_bound_m: float | None = None
    limiting_interval_actor_id: str | None = None
    limiting_interval_start_s: float | None = None
    limiting_interval_end_s: float | None = None
    limiting_interval_lane_index: int | None = None
    gap_audit: dict | None = None


@dataclass(frozen=True)
class _EgoIntervals:
    s_low: np.ndarray
    s_high: np.ndarray
    d_low: np.ndarray
    d_high: np.ndarray
    fore_upper: np.ndarray
    aft_upper: np.ndarray
    lateral_upper: np.ndarray
    velocity_controls: np.ndarray


def _bernstein_controls(coefficients: np.ndarray, scale: float) -> np.ndarray:
    """Power polynomial p(scale*z), z in [0,1], as Bernstein controls."""
    degree = len(coefficients) - 1
    power = np.asarray(coefficients, dtype=float) * scale ** np.arange(degree + 1)
    controls = np.array([
        sum(power[j] * comb(k, j) / comb(degree, j) for j in range(k + 1))
        for k in range(degree + 1)
    ], dtype=float)
    if not np.all(np.isfinite(controls)):
        raise ValueError("non-finite polynomial interval control point.")
    return controls


def _split_controls(controls: np.ndarray, u: float) -> tuple[np.ndarray, np.ndarray]:
    """de Casteljau split; each returned control polygon bounds its subcurve."""
    layers = [np.asarray(controls, dtype=float)]
    for _ in range(len(controls) - 1):
        layers.append((1.0 - u) * layers[-1][:-1] + u * layers[-1][1:])
    n = len(controls) - 1
    left = np.array([layers[k][0] for k in range(n + 1)])
    right = np.array([layers[n - k][k] for k in range(n + 1)])
    return left, right


def _polynomial_bounds(controls: np.ndarray, low: float, high: float) -> tuple[float, float]:
    """Convex-hull enclosure on a normalised subinterval, outward padded."""
    if not (0.0 <= low <= high <= 1.0):
        raise ValueError("polynomial subinterval must lie in [0, 1].")
    if low == high:
        segment = _split_controls(controls, low)[0][-1:]
    else:
        segment = controls if low == 0.0 else _split_controls(controls, low)[1]
        if high < 1.0:
            segment = _split_controls(segment, (high - low) / (1.0 - low))[0]
    # de Casteljau is stable but Python floats are not directed-rounding
    # intervals.  This explicit guard is numerical, not a formal proof.
    pad = 1e-10 * max(1.0, float(np.max(np.abs(controls))))
    return (float(np.nextafter(np.min(segment) - pad, -np.inf)),
            float(np.nextafter(np.max(segment) + pad, np.inf)))


def _body_upper_extents(psi_low: np.ndarray, psi_high: np.ndarray,
                        params: VehicleParams) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Safe rectangular projection bounds, preserving fore/aft CoG asymmetry."""
    fore = params.lf + params.overhang_front
    aft = params.lr + params.overhang_rear
    half_width = 0.5 * params.width
    # atan(slope) is in (-pi/2, pi/2), where sin is monotone and cos >= 0.
    # Maxima of the separate positive terms are an enclosure of every corner
    # projection (slightly wider than maximising their sum jointly).
    sin_abs_upper = np.maximum(np.abs(np.sin(psi_low)), np.abs(np.sin(psi_high)))
    cos_upper = np.where((psi_low <= 0.0) & (psi_high >= 0.0), 1.0,
                         np.maximum(np.cos(psi_low), np.cos(psi_high)))
    pad = 1e-10 * max(1.0, fore + aft + half_width)
    return (fore * cos_upper + half_width * sin_abs_upper + pad,
            aft * cos_upper + half_width * sin_abs_upper + pad,
            max(fore, aft) * sin_abs_upper + half_width * cos_upper + pad)


def _ego_intervals(sampled: Sampled, params: VehicleParams) -> _EgoIntervals:
    """Enclose analytic quartic/quintic candidates using global Bernstein rates."""
    candidate = sampled.candidate
    speed, path = candidate.speed, candidate.path
    if speed.T <= 0.0 or path.L <= 0.0:
        raise ValueError("candidate polynomial domains must be positive.")
    t = np.asarray(sampled.t, dtype=float)
    if (t.ndim != 1 or t.size < 2 or not np.all(np.isfinite(t))
            or t[0] < 0.0 or np.any(np.diff(t) <= 0.0)):
        raise ValueError("candidate times must be finite, increasing, and non-negative.")

    # Convex hull of the derivative polynomial bounds the rate everywhere, not
    # only at its sampled values. Nearest-endpoint integration then encloses
    # the trajectory on each interval of width dt with radius rate*dt/2.
    speed_coeffs = speed.coeffs[1:] * np.arange(1, len(speed.coeffs))
    speed_controls = _bernstein_controls(speed_coeffs, speed.T)
    slope_coeffs = path.coeffs[1:] * np.arange(1, len(path.coeffs))
    slope_controls = _bernstein_controls(slope_coeffs, path.L)
    second_coeffs = slope_coeffs[1:] * np.arange(1, len(slope_coeffs))
    second_controls = _bernstein_controls(second_coeffs, path.L)
    numerical_pad = 1e-9
    v_max = float(np.max(np.abs(speed_controls))) + numerical_pad
    slope_max = float(np.max(np.abs(slope_controls))) + numerical_pad
    second_max = float(np.max(np.abs(second_controls))) + numerical_pad
    half_dt = 0.5 * np.diff(t)

    s_low = np.minimum(sampled.s[:-1], sampled.s[1:]) - v_max * half_dt - numerical_pad
    s_high = np.maximum(sampled.s[:-1], sampled.s[1:]) + v_max * half_dt + numerical_pad
    d_rate = slope_max * v_max
    d_low = np.minimum(sampled.d[:-1], sampled.d[1:]) - d_rate * half_dt - numerical_pad
    d_high = np.maximum(sampled.d[:-1], sampled.d[1:]) + d_rate * half_dt + numerical_pad
    psi_rate = second_max * v_max
    psi_low = np.minimum(sampled.psi_rel[:-1], sampled.psi_rel[1:]) - psi_rate * half_dt
    psi_high = np.maximum(sampled.psi_rel[:-1], sampled.psi_rel[1:]) + psi_rate * half_dt

    # slope_of(s) is zero before the clipped path starts, while at s0 its
    # derivative can be non-zero for a carried trajectory. Where an interval
    # could cross s0, enclose the slope polynomial directly and include zero.
    crosses_start = np.flatnonzero((s_low < path.s0) & (s_high >= path.s0))
    for i in crosses_start:
        u_high = float(np.clip((s_high[i] - path.s0) / path.L, 0.0, 1.0))
        slope_low, slope_high = _polynomial_bounds(slope_controls, 0.0, u_high)
        psi_low[i] = min(psi_low[i], atan(min(slope_low, 0.0)))
        psi_high[i] = max(psi_high[i], atan(max(slope_high, 0.0)))
    psi_low = np.maximum(psi_low - numerical_pad, -0.5 * np.pi)
    psi_high = np.minimum(psi_high + numerical_pad, 0.5 * np.pi)
    fore, aft, lateral = _body_upper_extents(psi_low, psi_high, params)
    return _EgoIntervals(s_low, s_high, d_low, d_high, fore, aft, lateral,
                         speed_controls)


def _clearance_profile(values: ArrayLike, n_samples: int, name: str) -> np.ndarray:
    try:
        values = np.asarray(values, dtype=np.float64)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"{name} must be numeric.") from exc
    if values.ndim == 0:
        values = np.full(n_samples, float(values), dtype=np.float64)
    elif values.ndim != 1 or values.size != n_samples:
        raise ValueError(f"{name} must be scalar or match the candidate time samples.")
    if not np.all(np.isfinite(values)) or np.any(values < 0.0):
        raise ValueError(f"{name} must contain finite non-negative values.")
    return values


def _margin_knots(
    values: tuple[ArrayLike, ArrayLike, ArrayLike] | None,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Extra anchors of the piecewise-linear applied margin, if provided."""
    if values is None:
        empty = np.empty(0, dtype=float)
        return empty, empty, empty
    if not isinstance(values, tuple) or len(values) != 3:
        raise ValueError("margin_knots must be (time, longitudinal, lateral).")
    try:
        times, longitudinal, lateral = (np.asarray(item, dtype=float) for item in values)
    except (TypeError, ValueError) as exc:
        raise ValueError("margin_knots must be numeric arrays.") from exc
    if any(item.ndim != 1 for item in (times, longitudinal, lateral)) or not (
        len(times) == len(longitudinal) == len(lateral)
    ):
        raise ValueError("margin_knots arrays must be one-dimensional and equal length.")
    if (not np.all(np.isfinite(times)) or np.any(times < 0.0)
            or np.any(np.diff(times) <= 0.0)
            or not np.all(np.isfinite(longitudinal)) or np.any(longitudinal < 0.0)
            or not np.all(np.isfinite(lateral)) or np.any(lateral < 0.0)):
        raise ValueError("margin_knots need increasing non-negative times and finite non-negative margins.")
    return times, longitudinal, lateral


def check_candidate_clearance(
    sampled: Sampled,
    road: MergeRoad,
    actors: Sequence[TrafficActor],
    *,
    required_clearance_m: ArrayLike = 0.0,
    lateral_margin_m: ArrayLike = 0.0,
    params: VehicleParams = REFERENCE_CAR,
    margin_knots: tuple[ArrayLike, ArrayLike, ArrayLike] | None = None,
    record_gap_audit: bool = False,
) -> InteractionVerdict:
    """Reject a candidate that overlaps any occupied lane without enough clearance.

    Lane occupancy uses the projected ego-body half-width plus the supplied
    lateral margin, not only the CoG centre. Actors are predicted from their
    observed state with constant velocity and stay in their observed lane.
    Their bumper clearance is checked while the inflated ego body overlaps that
    actor's lane and the lane exists at both vehicle positions. This covers the
    departure and target lanes during a lane change. The existing sampled
    diagnostics retain their meaning. Each interval between samples is also
    enclosed using candidate polynomials and the actor's CV prediction.
    Applied margin arrays are piecewise-linear between samples; optional
    ``margin_knots`` add internal breakpoints such as arm C's YAML time knots.
    A failed lower bound may reject a truly safe plan. This is a model-relative
    geometric check, not a physical or statistical safety guarantee.
    """
    actors = tuple(actors)
    if any(not isinstance(actor, TrafficActor) for actor in actors):
        raise TypeError("actors must contain TrafficActor values.")
    actor_ids = [actor.actor_id for actor in actors]
    if len(set(actor_ids)) != len(actor_ids):
        raise ValueError("actor_id values must be unique within a planning snapshot.")
    if len(sampled.t) == 0:
        raise ValueError("candidate must have at least one time sample.")
    if actors and (
        len(sampled.t) < 2
        or not np.isclose(float(sampled.t[0]), 0.0, rtol=0.0, atol=1e-9)
        or float(sampled.t[-1]) < sampled.candidate.speed.T - 1e-9
    ):
        raise ValueError(
            "traffic clearance requires samples covering [0, speed.T]."
        )

    required = _clearance_profile(
        required_clearance_m, len(sampled.t), "required_clearance_m"
    )
    lateral = _clearance_profile(lateral_margin_m, len(sampled.t), "lateral_margin_m")
    knot_t, knot_longitudinal, knot_lateral = _margin_knots(margin_knots)
    half = lateral_half_extent(sampled.psi_rel, params) + lateral
    ego_fore, ego_aft = longitudinal_extents(sampled.psi_rel, params)
    intervals = _ego_intervals(sampled, params) if actors else None
    required_upper = np.maximum(required[:-1], required[1:]).copy()
    lateral_upper = np.maximum(lateral[:-1], lateral[1:]).copy()
    for knot_time, knot_long, knot_lat in zip(knot_t, knot_longitudinal, knot_lateral):
        inside = (sampled.t[:-1] <= knot_time) & (knot_time <= sampled.t[1:])
        required_upper[inside] = np.maximum(required_upper[inside], knot_long)
        lateral_upper[inside] = np.maximum(lateral_upper[inside], knot_lat)

    accepted = True
    minimum: float | None = None
    minimum_slack: float | None = None
    limiting_actor: str | None = None
    limiting_time: float | None = None
    limiting_lane: int | None = None
    clearance_at_limit: float | None = None
    required_at_limit: float | None = None
    checked_samples = 0
    checked_intervals = interval_rejections = 0
    interval_clearance_lower: float | None = None
    interval_slack_lower: float | None = None
    interval_actor: str | None = None
    interval_start: float | None = None
    interval_end: float | None = None
    interval_lane: int | None = None
    audit_traces: list[ActorCheckTrace] = []

    # Sorting makes tie-breaking and logs deterministic if a caller changes the
    # input ordering of an otherwise identical actor set.
    for actor in sorted(actors, key=lambda value: value.actor_id):
        lane = next((candidate for candidate in road.lanes
                     if candidate.index == actor.lane_index), None)
        if lane is None:
            raise ValueError(
                f"actor {actor.actor_id!r} has lane_index={actor.lane_index}, "
                "which is not on this road."
            )
        actor_s = actor.predict_s(sampled.t)
        lane_low = lane.d_center - 0.5 * lane.width
        lane_high = lane.d_center + 0.5 * lane.width
        ego_overlaps_lane = (sampled.d + half >= lane_low) & (sampled.d - half <= lane_high)
        active = ego_overlaps_lane & np.asarray(lane.exists_at(sampled.s), dtype=bool)
        active &= np.asarray(lane.exists_at(actor_s), dtype=bool)
        audit = None
        if record_gap_audit:
            audit = ActorCheckTrace(
                actor, actor_s, active.copy(), np.full(len(sampled.t), np.nan),
                np.zeros(len(sampled.t) - 1, dtype=bool),
                np.full(len(sampled.t) - 1, np.nan),
                np.full(len(sampled.t) - 1, np.nan),
                np.full(len(sampled.t) - 1, np.nan),
            )
            audit_traces.append(audit)
        if np.any(active):
            pair = check_directional_clearance(
                sampled.s[active],
                ego_fore_m=ego_fore[active],
                ego_aft_m=ego_aft[active],
                other_s_m=actor_s[active],
                other_fore_m=0.5 * actor.length_m,
                other_aft_m=0.5 * actor.length_m,
                required_clearance_m=required[active],
            )
            checked_samples += int(np.count_nonzero(active))
            if audit is not None:
                audit.sample_clearance[active] = pair.clearance_m
            local_minimum = float(np.min(pair.clearance_m))
            if minimum is None or local_minimum < minimum:
                minimum = local_minimum
            active_indices = np.flatnonzero(active)
            slack = pair.clearance_m - required[active]
            local_limit = int(np.argmin(slack))
            local_slack = float(slack[local_limit])
            if minimum_slack is None or local_slack < minimum_slack:
                minimum_slack = local_slack
                limiting_actor = actor.actor_id
                sample_index = int(active_indices[local_limit])
                limiting_time = float(sampled.t[sample_index])
                limiting_lane = actor.lane_index
                clearance_at_limit = float(pair.clearance_m[local_limit])
                required_at_limit = float(required[sample_index])
            accepted = accepted and bool(np.all(pair.accepted))

        if intervals is None:
            continue
        actor_half = 0.5 * actor.length_m
        actor_low = np.minimum(actor_s[:-1], actor_s[1:])
        actor_high = np.maximum(actor_s[:-1], actor_s[1:])
        interval_active = (
            (intervals.d_high + intervals.lateral_upper + lateral_upper >= lane_low)
            & (intervals.d_low - intervals.lateral_upper - lateral_upper <= lane_high)
        )
        if lane.s_end is not None:
            # Include bodies straddling the disappearing lane after CoG exit.
            interval_active &= (intervals.s_low - intervals.aft_upper < lane.s_end)
            interval_active &= (actor_low - actor_half < lane.s_end)
        if not np.any(interval_active):
            continue
        checked_intervals += int(np.count_nonzero(interval_active))
        # The two centre positions share time. Bound their relative polynomial
        # directly via its derivative, rather than independently combining
        # actor-low with ego-high (which greatly overstates a 20 ms gap change).
        relative_samples = actor_s - sampled.s
        # SpeedProfile.s_of clips at speed.T, so its position derivative is
        # zero after T even though v_of(t) reports the terminal polynomial
        # value. Include that plateau only in intervals extending past T.
        relative_rate = float(np.max(np.abs(
            actor.v0_mps - intervals.velocity_controls
        ))) + 1e-9
        interval_relative_rate = np.where(
            sampled.t[1:] > sampled.candidate.speed.T,
            max(relative_rate, abs(actor.v0_mps) + 1e-9),
            relative_rate,
        )
        relative_radius = interval_relative_rate * (0.5 * np.diff(sampled.t))
        centre_delta_low = (np.minimum(relative_samples[:-1], relative_samples[1:])
                            - relative_radius - 1e-9)
        centre_delta_high = (np.maximum(relative_samples[:-1], relative_samples[1:])
                             + relative_radius + 1e-9)
        front_lower = centre_delta_low - actor_half - intervals.fore_upper
        rear_lower = -centre_delta_high - intervals.aft_upper - actor_half
        clearance_lower = np.where(
            centre_delta_low >= 0.0, front_lower,
            np.where(centre_delta_high < 0.0, rear_lower,
                     np.minimum(front_lower, rear_lower)),
        )
        slack_lower = clearance_lower - required_upper
        if audit is not None:
            audit.interval_active = interval_active.copy()
            audit.interval_clearance_lower = clearance_lower
            audit.centre_delta_low = centre_delta_low
            audit.centre_delta_high = centre_delta_high
        local_clearance = float(np.min(clearance_lower[interval_active]))
        interval_clearance_lower = (
            local_clearance if interval_clearance_lower is None
            else min(interval_clearance_lower, local_clearance)
        )
        active_indices = np.flatnonzero(interval_active)
        local_index = int(active_indices[np.argmin(slack_lower[interval_active])])
        local_slack = float(slack_lower[local_index])
        if interval_slack_lower is None or local_slack < interval_slack_lower:
            interval_slack_lower = local_slack
            interval_actor = actor.actor_id
            interval_start = float(sampled.t[local_index])
            interval_end = float(sampled.t[local_index + 1])
            interval_lane = actor.lane_index
        failures = interval_active & (slack_lower < 0.0)
        if np.any(failures):
            accepted = False
            interval_rejections += int(np.count_nonzero(failures))

    return InteractionVerdict(
        accepted=accepted,
        minimum_clearance_m=minimum,
        minimum_slack_m=minimum_slack,
        limiting_actor_id=limiting_actor,
        limiting_time_s=limiting_time,
        limiting_lane_index=limiting_lane,
        clearance_at_limit_m=clearance_at_limit,
        required_at_limit_m=required_at_limit,
        checked_samples=checked_samples,
        checked_intervals=checked_intervals,
        interval_rejections=interval_rejections,
        minimum_interval_clearance_lower_bound_m=interval_clearance_lower,
        minimum_interval_slack_lower_bound_m=interval_slack_lower,
        limiting_interval_actor_id=interval_actor,
        limiting_interval_start_s=interval_start,
        limiting_interval_end_s=interval_end,
        limiting_interval_lane_index=interval_lane,
        gap_audit=(summarize_gap_checks(sampled, audit_traces, required, required_upper,
                                       lane_index=road.through[0].index)
                   if record_gap_audit else None),
    )
