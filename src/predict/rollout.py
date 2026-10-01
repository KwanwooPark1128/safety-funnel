"""Longitudinal prediction of mainline traffic."""

from __future__ import annotations

import numpy as np
from numpy.typing import ArrayLike, NDArray


def rollout_constant_velocity(
    s0: ArrayLike,
    v0: ArrayLike,
    times_s: ArrayLike,
) -> NDArray[np.float64]:
    """Predict lane-relative positions under constant longitudinal velocity.

    Args:
        s0: Initial longitudinal position(s) along a lane, in metres.
        v0: Initial forward speed(s), in metres per second. Values must be
            non-negative.
        times_s: One-dimensional, non-negative prediction times, in seconds.
            A scalar is accepted and returned as a one-element time axis.

    Returns:
        Positions in metres. The result shape is broadcast(s0, v0).shape
        followed by the time dimension. For one vehicle this is (n_times,);
        for N vehicles and H times this is (N, H).

    This is the predictor selected in DESIGN_NOTES.md section 8: exiD results
    in config/prediction_error.yaml show lower held-out longitudinal error than
    IDM over the measured horizons. This function only rolls vehicles already
    selected by the caller; it does not model lane changes, acceleration,
    courtesy intent, or uncertainty bounds.
    """
    try:
        position = np.asarray(s0, dtype=np.float64)
        speed = np.asarray(v0, dtype=np.float64)
        times = np.asarray(times_s, dtype=np.float64)
    except (TypeError, ValueError) as exc:
        raise ValueError("s0, v0, and times_s must be numeric.") from exc

    if not np.all(np.isfinite(position)):
        raise ValueError("s0 must contain only finite positions.")
    if not np.all(np.isfinite(speed)):
        raise ValueError("v0 must contain only finite speeds.")
    if np.any(speed < 0.0):
        raise ValueError("v0 must be non-negative.")
    if not np.all(np.isfinite(times)):
        raise ValueError("times_s must contain only finite times.")
    if times.ndim == 0:
        times = times.reshape(1)
    if times.ndim != 1:
        raise ValueError("times_s must be a scalar or one-dimensional array.")
    if np.any(times < 0.0):
        raise ValueError("times_s must be non-negative.")

    try:
        position, speed = np.broadcast_arrays(position, speed)
    except ValueError as exc:
        raise ValueError("s0 and v0 must have broadcast-compatible shapes.") from exc

    # Suppress NumPy's overflow warning so the function can report a stable,
    # explicit validation error to callers.
    with np.errstate(over="ignore", invalid="ignore"):
        predicted = position[..., np.newaxis] + speed[..., np.newaxis] * times

    if not np.all(np.isfinite(predicted)):
        raise ValueError("Prediction overflowed to a non-finite position.")
    return np.asarray(predicted, dtype=np.float64)

