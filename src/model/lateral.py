"""Linear single-track lateral error dynamics A(V). Rajamani Ch. 2.

    x = (e1, e1_dot, e2, e2_dot)   e1 = lateral offset [m], e2 = yaw error [rad]
    u = delta [rad]

`tau_slow` is the closed-loop dominant mode and moves with the LQR weights;
`open_loop_tau_fast` is where the 1/V terms bite. DESIGN_NOTES.md section 10.
"""
from __future__ import annotations

import numpy as np


def A_lateral(p, V: float) -> np.ndarray:
    """Continuous-time A(V). Singular as V -> 0 by construction."""
    if V <= 0:
        raise ValueError("V must be positive; the linear model is undefined at rest")
    Cf, Cr, m, Iz, lf, lr = p.Cf, p.Cr, p.m, p.Iz, p.lf, p.lr
    return np.array(
        [
            [0.0, 1.0, 0.0, 0.0],
            [
                0.0,
                -(2 * Cf + 2 * Cr) / (m * V),
                (2 * Cf + 2 * Cr) / m,
                (-2 * Cf * lf + 2 * Cr * lr) / (m * V),
            ],
            [0.0, 0.0, 0.0, 1.0],
            [
                0.0,
                -(2 * Cf * lf - 2 * Cr * lr) / (Iz * V),
                (2 * Cf * lf - 2 * Cr * lr) / Iz,
                -(2 * Cf * lf**2 + 2 * Cr * lr**2) / (Iz * V),
            ],
        ]
    )


def B_lateral(p) -> np.ndarray:
    """Steering input column. Independent of V."""
    return np.array([[0.0], [2 * p.Cf / p.m], [0.0], [2 * p.Cf * p.lf / p.Iz]])


def A_sideslip_yaw(p, vx: float, Cf: float | None = None, Cr: float | None = None):
    """The (vy, r) subsystem the lecture tabulates. Cf/Cr overridable for calibration."""
    Cf = p.Cf if Cf is None else Cf
    Cr = p.Cr if Cr is None else Cr
    m, Iz, lf, lr = p.m, p.Iz, p.lf, p.lr
    return np.array(
        [
            [
                -(2 * Cf + 2 * Cr) / (m * vx),
                -(2 * lf * Cf - 2 * lr * Cr) / (m * vx) - vx,
            ],
            [
                -(2 * lf * Cf - 2 * lr * Cr) / (Iz * vx),
                -(2 * lf**2 * Cf + 2 * lr**2 * Cr) / (Iz * vx),
            ],
        ]
    )


def lqr_gain(A: np.ndarray, B: np.ndarray, Q: np.ndarray, R: np.ndarray) -> np.ndarray:
    """Continuous-time LQR gain K solving the ARE. Requires scipy."""
    from scipy.linalg import solve_continuous_are

    P = solve_continuous_are(A, B, Q, R)
    return np.linalg.solve(R, B.T @ P)


def closed_loop_eigs(p, V: float, Q: np.ndarray, R: np.ndarray) -> np.ndarray:
    A, B = A_lateral(p, V), B_lateral(p)
    K = lqr_gain(A, B, Q, R)
    return np.linalg.eigvals(A - B @ K)


def tau_slow(eigs: np.ndarray) -> float:
    """Slowest mode time constant, tau = 1 / |Re(lambda)|_min."""
    re = np.abs(np.real(eigs))
    re = re[re > 1e-12]
    if re.size == 0:
        return np.inf
    return float(1.0 / re.min())


def tau_fast(eigs: np.ndarray) -> float:
    """Fastest mode time constant, tau = 1 / |Re(lambda)|_max."""
    re = np.abs(np.real(eigs))
    re = re[re > 1e-12]
    if re.size == 0:
        return np.inf
    return float(1.0 / re.max())


def open_loop_tau_fast(p, V: float) -> float:
    """Fastest OPEN-loop mode of A(V) [s]. Plant stiffness; independent of Q and R."""
    return tau_fast(np.linalg.eigvals(A_lateral(p, V)))


def required_rate_hz(tau: float, factor: float = 10.0) -> float:
    """Sampling rate from a time constant: f >= factor / tau (factor 5-10)."""
    return factor / tau


def tau_slow_sweep(p, speeds, Q: np.ndarray, R: np.ndarray):
    """tau_slow(V) across a speed range. Returns (speeds, taus, rates_at_10x)."""
    speeds = np.asarray(speeds, dtype=float)
    taus = np.array([tau_slow(closed_loop_eigs(p, float(V), Q, R)) for V in speeds])
    return speeds, taus, required_rate_hz(taus)


def _stability_limit(eigs: np.ndarray, amplification) -> float:
    """Largest h for which every eigenvalue stays inside the stability region."""

    def stable(h: float) -> bool:
        return bool(np.all(np.abs(amplification(h * eigs)) <= 1.0 + 1e-12))

    lo, hi = 0.0, 1.0
    while stable(hi) and hi < 1e6:
        hi *= 2.0
    for _ in range(200):
        mid = 0.5 * (lo + hi)
        if stable(mid):
            lo = mid
        else:
            hi = mid
    return lo


def min_speed_for_step(p, h: float, limit_fn, v_lo: float = 1.0, v_hi: float = 40.0):
    """Lowest speed at which an explicit step of size h is still stable."""
    from scipy.optimize import brentq

    def excess(v: float) -> float:
        return limit_fn(np.linalg.eigvals(A_lateral(p, v))) - h

    return float(brentq(excess, v_lo, v_hi))


def euler_stability_limit(eigs: np.ndarray) -> float:
    """Largest stable h for explicit Euler: |1 + h*lambda| <= 1."""
    return _stability_limit(eigs, lambda z: 1.0 + z)


def rk4_stability_limit(eigs: np.ndarray) -> float:
    """Largest stable h for classical RK4 (its region reaches z = -2.785 on the real axis)."""
    return _stability_limit(
        eigs, lambda z: 1.0 + z + z**2 / 2.0 + z**3 / 6.0 + z**4 / 24.0
    )
