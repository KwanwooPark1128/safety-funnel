"""Exact SE(2) constant-twist flow, and explicit Euler on the same twist.

    theta(t) = theta0 + omega*t
    p(t)     = p0 + R(theta0) * V(omega*t) * (v*t, 0)
    V(phi)   = 1/phi * [[sin phi, -(1-cos phi)], [1-cos phi, sin phi]]

Comparing the two isolates discretisation error. V -> I as phi -> 0.
"""
from __future__ import annotations

import numpy as np


def se2_exact(p0, theta0: float, v: float, omega: float, t: float):
    """Exact pose after holding twist (v, omega) for time t. Returns (position, heading)."""
    p0 = np.asarray(p0, dtype=float)
    phi = omega * t

    if abs(phi) < 1e-9:
        # Series limit: V -> I - phi/2 * skew, and the phi^2 terms are below
        # double precision here, so the straight-line form is exact enough.
        s, c = 1.0, 0.0
    else:
        s = np.sin(phi) / phi
        c = (1.0 - np.cos(phi)) / phi

    V = np.array([[s, -c], [c, s]])
    R0 = np.array(
        [[np.cos(theta0), -np.sin(theta0)], [np.sin(theta0), np.cos(theta0)]]
    )
    p = p0 + R0 @ V @ np.array([v * t, 0.0])
    return p, theta0 + phi


def se2_euler(p0, theta0: float, v: float, omega: float, t_end: float, h: float):
    """Explicit Euler on (x, y, theta) with constant twist. Returns (p, theta)."""
    p = np.asarray(p0, dtype=float).copy()
    theta = float(theta0)
    n = int(round(t_end / h))
    if not np.isclose(n * h, t_end):
        raise ValueError(f"t_end={t_end} is not an integer multiple of h={h}")
    for _ in range(n):
        p = p + h * v * np.array([np.cos(theta), np.sin(theta)])
        theta = theta + h * omega
    return p, theta


def euler_drift(v: float, omega: float, t_end: float, h: float) -> float:
    """Position error of Euler vs the exact SE(2) flow. Metres."""
    p_e, _ = se2_euler([0.0, 0.0], 0.0, v, omega, t_end, h)
    p_x, _ = se2_exact([0.0, 0.0], 0.0, v, omega, t_end)
    return float(np.linalg.norm(p_e - p_x))


def euler_radius_inflation(v: float, omega: float, h: float) -> float:
    """Euler's polygon radius minus the true arc radius [m]: (v*h/2)/sin(w*h/2) - v/w."""
    R_true = v / omega
    R_euler = (v * h / 2.0) / np.sin(omega * h / 2.0)
    return float(R_euler - R_true)
