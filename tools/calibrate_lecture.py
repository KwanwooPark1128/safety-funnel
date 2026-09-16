"""Recover the lecture's cornering stiffnesses from its own eigenvalue table.

Lecture 2/3 publishes two things that must agree:

  * "A Failure You Will Meet" -- open-loop eigenvalues of the linear single-track
    model (the 2-state vy/r subsystem) for the reference car at six speeds.
  * "Feedback: One Gain, and What Replaces It" -- the LQR closed-loop poles of
    the 4-state lateral *error* model at V = 15 m/s with Q = diag(1,0,1,0), R = 1.

Cf and Cr are not printed. We fit them to the first table, then use the second as
a held-out check: if the recovered stiffnesses reproduce the closed-loop poles we
never fitted to, we have the lecture's parameters rather than a curve fit.

Run:  python tools/calibrate_lecture.py
"""
from __future__ import annotations

import sys
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from src.model import REFERENCE_CAR  # noqa: E402
from src.model.lateral import A_lateral, B_lateral, lqr_gain  # noqa: E402
from src.model.se2 import euler_drift  # noqa: E402

# --- Lecture 2/3, open-loop eigenvalues of A(vx), 2-state vy/r subsystem ---
# The vx = 20 and 30 rows are assigned by the trace, which must scale exactly as
# 1/vx: sum(-6.5 +/- 4.5i) = -13.0 = -130.9 * 2/20, and
#       sum(-4.4 +/- 4.6i) =  -8.8 ~ -130.9 * 2/30.
LECTURE_OPEN_LOOP = {
    2.0: [-79.9 + 0j, -51.0 + 0j],
    3.0: [-52.6 + 0j, -34.6 + 0j],
    5.0: [-30.0 + 0j, -22.4 + 0j],
    10.0: [-13.1 + 3.6j, -13.1 - 3.6j],
    20.0: [-6.5 + 4.5j, -6.5 - 4.5j],
    30.0: [-4.4 + 4.6j, -4.4 - 4.6j],
}

# --- Lecture 2/3, LQR closed loop. Held out from the fit. ---
LECTURE_V = 15.0
LECTURE_Q = np.diag([1.0, 0.0, 1.0, 0.0])
LECTURE_R = np.array([[1.0]])
LECTURE_CL = np.array([-9.92 + 5.07j, -9.92 - 5.07j, -4.09 + 5.63j, -4.09 - 5.63j])

# --- Lecture 2/3, SE(2) constant-twist example ---
SE2 = dict(v=10.0, omega=0.5, t_end=4.0, h=0.1)
SE2_DRIFT = 0.84
SE2_ONE_STEP = 0.025


def A_lateral_2state(p, Cf: float, Cr: float, vx: float) -> np.ndarray:
    """(vy, r) subsystem. Same 2*C convention as src/model/lateral.py."""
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


def _residuals(theta, p):
    """Match trace and determinant at every speed -- basis-independent."""
    Cf, Cr = theta
    res = []
    for vx, eigs in LECTURE_OPEN_LOOP.items():
        A = A_lateral_2state(p, Cf, Cr, vx)
        want = np.array(eigs)
        res.append((np.trace(A) - want.sum().real) / 10.0)
        res.append((np.linalg.det(A) - np.prod(want).real) / 1000.0)
    return np.array(res)


def main() -> None:
    p = REFERENCE_CAR

    print("=" * 74)
    print("1. SE(2) constant-twist drift -- direct check, nothing to fit")
    print("=" * 74)
    drift = euler_drift(**SE2)
    one_step = euler_drift(SE2["v"], SE2["omega"], SE2["h"], SE2["h"])
    print(f"  lecture: vx={SE2['v']} m/s  omega={SE2['omega']} rad/s  "
          f"Ts={SE2['h']} s  T={SE2['t_end']} s  (radius {SE2['v']/SE2['omega']:.0f} m)")
    print(f"  drift over T   : ours {drift:.4f} m   lecture {SE2_DRIFT} m")
    print(f"  one step       : ours {one_step*100:.2f} cm  lecture {SE2_ONE_STEP*100:.1f} cm")

    print()
    print("=" * 74)
    print("2. Fit Cf, Cr to the open-loop eigenvalue table")
    print("=" * 74)
    sol = least_squares(_residuals, x0=[45_000.0, 45_000.0], args=(p,))
    Cf, Cr = sol.x
    print(f"  recovered: Cf = {Cf:,.0f} N/rad   Cr = {Cr:,.0f} N/rad   "
          f"(per tyre; axle = 2C)")
    print(f"  cost = {sol.cost:.4e}")
    print()
    print(f"  {'vx':>5} {'lecture eigs':>28} {'fitted eigs':>28}")
    for vx, eigs in LECTURE_OPEN_LOOP.items():
        got = np.linalg.eigvals(A_lateral_2state(p, Cf, Cr, vx))
        got = got[np.argsort(-got.real)]
        want = np.array(eigs)
        want = want[np.argsort(-want.real)]
        fmt = lambda z: ", ".join(f"{v.real:+.1f}{v.imag:+.1f}i" for v in z)
        print(f"  {vx:5.0f} {fmt(want):>28} {fmt(got):>28}")

    print()
    print("=" * 74)
    print("3. HELD-OUT check: LQR closed-loop poles at V = 15, Q = diag(1,0,1,0)")
    print("=" * 74)
    from dataclasses import replace

    p2 = replace(p, Cf=Cf, Cr=Cr)
    A, B = A_lateral(p2, LECTURE_V), B_lateral(p2)
    K = lqr_gain(A, B, LECTURE_Q, LECTURE_R)
    got = np.linalg.eigvals(A - B @ K)
    got = got[np.lexsort((got.imag, got.real))]
    want = LECTURE_CL[np.lexsort((LECTURE_CL.imag, LECTURE_CL.real))]
    print(f"  lecture : {', '.join(f'{z.real:+.2f}{z.imag:+.2f}i' for z in want)}")
    print(f"  ours    : {', '.join(f'{z.real:+.2f}{z.imag:+.2f}i' for z in got)}")
    err = np.max(np.abs(got - want))
    print(f"  max |diff| = {err:.4f}")
    print()
    print("  VERDICT:", "MATCH" if err < 0.25 else "NO MATCH -- do not write to config")


if __name__ == "__main__":
    main()
