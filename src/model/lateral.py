"""Linear single-track lateral error dynamics A(V) (design doc v2.0 Section 1.2e).

Rajamani, Vehicle Dynamics and Control, Ch. 2. State is the tracking error:

    x = (e1, e1_dot, e2, e2_dot)      e1 = lateral offset, e2 = yaw error
    u = delta

This is the model the tracker rate is derived from. Section 1.2e of the design
doc is explicit that the v1.0 justification -- eigenvalues at V = 15 m/s only --
does not defend a rate across the operating envelope.

Two separate things depend on speed here, and v1.0 conflated them:

  * The CLOSED-LOOP dominant mode (`tau_slow`) sets the tracker rate. Measured,
    it peaks near V = 8 m/s, not at either end -- and it moves a lot with the
    LQR weights, so it is a design choice that must be declared, not a physical
    constant. `tau_slow_sweep` produces the curve we select the worst case from.

  * The OPEN-LOOP fastest mode (`open_loop_tau_fast`) is where the 1/V terms
    really bite: it accelerates about 14x between 25 and 2 m/s, independent of
    any weighting. That is Lecture 2's "low speed is the stiff case", and it
    constrains the explicit integrator step of the 200 Hz plant, not the tracker.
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
    """The (vy, r) subsystem -- the 2x2 model the lecture tabulates on p.28.

    Same physics as the (vy, r) block of A_lateral; the error model just adds the
    kinematic integrators for e1 and e2, which contribute two zero eigenvalues
    and leave the nonzero ones untouched. Kept separate because the lecture's
    table is stated for this form, and because tools/calibrate_lecture.py has to
    evaluate it at CANDIDATE stiffnesses while recovering Cf and Cr -- hence the
    overrides.
    """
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
    """Fastest OPEN-loop mode of A(V). Plant stiffness, independent of Q and R.

    This is where the 1/V terms actually show up: as V falls the sideslip mode
    accelerates, which is Lecture 2's "low speed is the stiff case". It sets the
    explicit-integrator step for the 200 Hz plant -- NOT the tracker rate, which
    follows the closed-loop dominant mode instead.
    """
    return tau_fast(np.linalg.eigvals(A_lateral(p, V)))


def required_rate_hz(tau: float, factor: float = 10.0) -> float:
    """Sampling rate from a time constant: f >= factor / tau (factor 5-10)."""
    return factor / tau


def tau_slow_sweep(p, speeds, Q: np.ndarray, R: np.ndarray):
    """tau_slow(V) across a speed range. Returns (speeds, taus, rates_at_10x).

    This is the curve that replaces the single-point V = 15 m/s justification.
    Pick the tracker rate from the worst case over the operating envelope, not
    from one convenient speed.
    """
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
    """Lowest speed at which an explicit step of size h is still stable.

    Lecture 2/3 p.29 puts it the other way round: "There is a speed below which
    10 Hz is simply not available: Euler needs 6.6 m/s, RK4 needs 5.3 m/s."
    Below the returned speed the fastest mode is too fast for that step and the
    integration diverges -- which is the same failure as the top rows of the p.28
    table, read along the speed axis instead of the step axis.
    """
    from scipy.optimize import brentq

    def excess(v: float) -> float:
        return limit_fn(np.linalg.eigvals(A_lateral(p, v))) - h

    return float(brentq(excess, v_lo, v_hi))


def euler_stability_limit(eigs: np.ndarray) -> float:
    """Largest stable h for explicit Euler: |1 + h*lambda| <= 1."""
    return _stability_limit(eigs, lambda z: 1.0 + z)


def rk4_stability_limit(eigs: np.ndarray) -> float:
    """Largest stable h for classical RK4.

    R(z) = 1 + z + z^2/2 + z^3/6 + z^4/24; on the negative real axis the region
    reaches z = -2.785, so h <= 2.785 / |lambda| there.
    """
    return _stability_limit(
        eigs, lambda z: 1.0 + z + z**2 / 2.0 + z**3 / 6.0 + z**4 / 24.0
    )
