"""Diagnostic constraints on sampled plant truth, never a safety certificate.

Body acceleration uses rotating-frame terms. Numerical derivatives (including
endpoints) use numpy.gradient(edge_order=2). No intersample motion is inferred.
Road footprint logic extends tools/audit_stage7_yield_motion.py using global
poses and the actual supplied road, with curved footprint geometry unavailable.
"""
from __future__ import annotations

from collections.abc import Mapping

import numpy as np

from ..model.frames import footprint_corners
from ..model.params import REFERENCE_CAR

REQUIRED_FIELDS = ("t", "X", "Y", "psi", "vx", "vy", "r", "delta", "a")


def audit_actual_constraints(frames, road, params=REFERENCE_CAR, *, tolerance=1e-8):
    """Return JSON-safe sampled diagnostics from ``LoopLog.frames``.

    Missing/nonfinite/mismatched data, non-increasing time, and fewer than three
    samples yield NOT_EVALUATED. Low speed is a model-validity limitation,
    separately reported from observed constraint violations. Curvature is
    undefined at speed <= params.v_eps; its derivative excludes adjacent
    undefined samples. Limits are planning/actuator reference limits, not
    measured tire friction or validated hardware performance.
    """
    if not np.isfinite(tolerance) or tolerance < 0:
        raise ValueError("tolerance must be finite and nonnegative")
    result = {
        "status": "NOT_EVALUATED", "n_samples": 0, "failed_checks": [],
        "metrics": {}, "threshold_source": "supplied VehicleParams (default REFERENCE_CAR)",
        "scope": "sampled plant truth; finite-difference derivatives; no continuous-time or physical safety guarantee",
        "derivative_method": "numpy.gradient edge_order=2 on actual timestamps, including endpoints",
        "tolerance": float(tolerance),
    }
    if not isinstance(frames, Mapping):
        return {**result, "reason": "frames_not_mapping"}
    missing = [key for key in REQUIRED_FIELDS if key not in frames]
    if missing:
        return {**result, "reason": "missing_fields", "missing_fields": missing}
    try:
        x = {key: np.asarray(frames[key], dtype=float) for key in REQUIRED_FIELDS}
    except (ValueError, TypeError):
        return {**result, "reason": "nonnumeric_frames"}
    t = x["t"]
    if t.ndim != 1:
        return {**result, "reason": "invalid_time_shape"}
    result["n_samples"] = len(t)
    if len(t) < 3:
        return {**result, "reason": "insufficient_samples"}
    if any(a.shape != t.shape for a in x.values()):
        return {**result, "reason": "mismatched_frame_shapes"}
    if any(not np.all(np.isfinite(a)) for a in x.values()):
        return {**result, "reason": "nonfinite_frames"}
    if np.any(np.diff(t) <= 0):
        return {**result, "reason": "non_increasing_time"}
    p = params
    result["sample_interval_s_min"] = float(np.min(np.diff(t)))
    result["sample_interval_s_max"] = float(np.max(np.diff(t)))
    metrics = result["metrics"]

    def metric(name, values, lower=None, upper=None, unit="", available=None):
        values = np.asarray(values)
        valid = np.isfinite(values) if available is None else available & np.isfinite(values)
        if not np.any(valid):
            metrics[name] = {"status": "NOT_EVALUATED", "reason": "no_defined_samples",
                             "evaluated_samples": 0, "unavailable_samples": len(t), "unit": unit}
            return
        violations = np.zeros(len(t))
        if lower is not None:
            violations = np.maximum(violations, lower - values)
        if upper is not None:
            violations = np.maximum(violations, values - upper)
        bad = valid & (violations > tolerance)
        metrics[name] = {
            "status": "VIOLATIONS_OBSERVED" if np.any(bad) else "NO_VIOLATION_OBSERVED",
            "evaluated_samples": int(valid.sum()), "unavailable_samples": int((~valid).sum()),
            "minimum": float(np.min(values[valid])), "maximum": float(np.max(values[valid])),
            "lower_limit": lower, "upper_limit": upper, "unit": unit,
            "violation_samples": int(bad.sum()), "maximum_violation": float(np.max(violations[valid])),
            "first_violation_s": float(t[np.flatnonzero(bad)[0]]) if np.any(bad) else None,
        }

    grad = lambda a: np.gradient(a, t, edge_order=2)
    speed = np.hypot(x["vx"], x["vy"])
    ax = grad(x["vx"]) - x["r"] * x["vy"]
    ay = grad(x["vy"]) + x["r"] * x["vx"]
    metric("speed_mps", speed, 0., p.v_max_abs, "m/s")
    metric("abs_steering_rad", np.abs(x["delta"]), upper=p.delta_max, unit="rad")
    metric("abs_steering_rate_radps", np.abs(grad(x["delta"])), upper=p.delta_rate_max, unit="rad/s")
    metric("actuator_acceleration_mps2", x["a"], p.a_min, p.a_max, "m/s^2")
    metric("inertial_body_longitudinal_acceleration_mps2", ax, p.a_min, p.a_max, "m/s^2")
    metric("abs_inertial_body_lateral_acceleration_mps2", np.abs(ay), upper=p.a_lat_max, unit="m/s^2")
    metric("inertial_acceleration_norm_mps2", np.hypot(ax, ay), upper=p.mu*p.g, unit="m/s^2")
    low = speed < 5.
    result["plant_validity"] = {
        "status": "LOW_SPEED_LIMITATION_OBSERVED" if np.any(low) else "NO_LOW_SPEED_LIMITATION_OBSERVED",
        "speed_floor_mps": 5., "below_floor_samples": int(low.sum()),
        "first_below_floor_s": float(t[np.flatnonzero(low)[0]]) if np.any(low) else None,
        "scope": "linear-tire dynamic plant low-speed applicability diagnostic, not a safety constraint",
    }
    # Course is undefined near zero speed; do not unwrap/derive through a stop.
    defined = speed > p.v_eps
    curvature = np.full(len(t), np.nan)
    curvature_rate = np.full(len(t), np.nan)
    indices = np.flatnonzero(defined)
    groups = np.split(indices, np.flatnonzero(np.diff(indices) > 1) + 1)
    for group in groups:
        if len(group) < 3:
            continue
        course = np.unwrap(x["psi"][group] + np.arctan2(x["vy"][group], x["vx"][group]))
        curvature[group] = np.gradient(course, t[group], edge_order=2) / speed[group]
        curvature_rate[group] = np.gradient(curvature[group], t[group], edge_order=2)
    metric("abs_course_curvature_per_m", np.abs(curvature), upper=p.kappa_max, unit="1/m")
    metric("abs_course_curvature_rate_per_m_s", np.abs(curvature_rate), upper=p.kappa_rate_max, unit="1/(m*s)")

    if road.curve.max_abs_kappa > 1e-12:
        metrics["road_footprint_clearance_m"] = {
            "status": "NOT_EVALUATED", "reason": "unsupported_curved_road_geometry",
            "evaluated_samples": 0, "unavailable_samples": len(t), "unit": "m"}
    else:
        corners = footprint_corners(x["X"], x["Y"], x["psi"], p)
        origin_x, origin_y, heading, _ = road.curve.pose_at(0.)
        dx, dy = corners[:, :, 0]-origin_x, corners[:, :, 1]-origin_y
        s = dx*np.cos(heading) + dy*np.sin(heading)
        d = -dx*np.sin(heading) + dy*np.cos(heading)
        clearance = np.minimum(road.d_left_edge-d, d-road.right_edge_at(s)).min(axis=1)
        # The drop creates a concave road corner: all four vertices may be
        # inside while a body edge intersects the forbidden cut-out.
        for j in range(4):
            jj = (j+1) % 4
            ds = s[:, jj]-s[:, j]
            q = np.divide(road.drop_at-s[:, j], ds, out=np.full(len(t), np.nan), where=np.abs(ds)>1e-12)
            crossing = (q >= 0.) & (q <= 1.)
            cross_d = d[:, j] + q*(d[:, jj]-d[:, j])
            clearance[crossing] = np.minimum(clearance[crossing], cross_d[crossing]-road.d_right_edge_through)
        metric("road_footprint_clearance_m", clearance, lower=0., unit="m")
    result["failed_checks"] = [name for name, item in metrics.items() if item.get("violation_samples", 0)]
    result["unavailable_checks"] = [name for name, item in metrics.items() if item["status"] == "NOT_EVALUATED"]
    result["status"] = "VIOLATIONS_OBSERVED" if result["failed_checks"] else "NO_VIOLATION_OBSERVED"
    result["all_checks_evaluated"] = not result["unavailable_checks"] and all(item.get("unavailable_samples", 0) == 0 for item in metrics.values())
    return result
