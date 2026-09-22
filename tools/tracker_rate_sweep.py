"""Tracker rate selection: time constants across the speed envelope.

Design doc v6.0; DESIGN_NOTES.md section 10. The v1.0 justification quoted the closed-loop
eigenvalues at V = 15 m/s and stopped there. This produces the whole curve, so
the rate can be picked from the worst case rather than from one convenient
speed, and so the choice is robust to the LQR weights rather than an artefact
of them.

Reports three quantities per speed:
  tau_slow     slowest closed-loop mode  -> sets the rate needed to track the
                                            dominant response at all
  tau_fast     fastest closed-loop mode  -> the mode a sampled controller must
                                            not alias
  tau_fast_ol  fastest open-loop mode    -> plant stiffness, sets the explicit
                                            integrator step (Lecture 2: "low
                                            speed is the stiff case")

Run:  python tools/tracker_rate_sweep.py
"""
from __future__ import annotations

import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from src.model import REFERENCE_CAR  # noqa: E402
from src.model.lateral import A_lateral, B_lateral, lqr_gain  # noqa: E402

WEIGHTINGS = {
    # The lecture's own choice, for reference (Lecture 2/3, "Feedback: One Gain").
    "Q=diag(1,0,1,0)   R=1  [lecture]": (
        np.diag([1.0, 0.0, 1.0, 0.0]),
        np.array([[1.0]]),
    ),
    "Q=diag(1,.1,1,.1)  R=1": (np.diag([1.0, 0.1, 1.0, 0.1]), np.array([[1.0]])),
    "Q=I               R=1": (np.eye(4), np.array([[1.0]])),
    "Q=diag(10,1,10,1)  R=1": (np.diag([10.0, 1.0, 10.0, 1.0]), np.array([[1.0]])),
}

SPEEDS = [2.0, 3.0, 5.0, 8.0, 10.0, 15.0, 20.0, 25.0]

# Rates the project commits to (config/frozen_v1.yaml).
TRACKER_HZ = 50.0
PLANT_HZ = 200.0


def _taus(p, V: float, Q, R):
    A, B = A_lateral(p, V), B_lateral(p)
    K = lqr_gain(A, B, Q, R)
    cl = np.linalg.eigvals(A - B @ K)
    ol = np.linalg.eigvals(A)

    re_cl = np.abs(np.real(cl))
    re_cl = re_cl[re_cl > 1e-9]
    re_ol = np.abs(np.real(ol))
    re_ol = re_ol[re_ol > 1e-9]
    return 1.0 / re_cl.min(), 1.0 / re_cl.max(), 1.0 / re_ol.max()


def main() -> None:
    p = REFERENCE_CAR
    print(f"reference car: m={p.m} Iz={p.Iz} lf={p.lf} lr={p.lr} Cf={p.Cf} Cr={p.Cr}")

    for name, (Q, R) in WEIGHTINGS.items():
        print(f"\n=== {name} ===")
        print(
            f"{'V [m/s]':>8} {'tau_slow':>9} {'10/tau_s':>9} "
            f"{'tau_fast':>9} {'10/tau_f':>9} {'tau_ol_fast':>12}"
        )
        rows = []
        for V in SPEEDS:
            ts, tf, tol = _taus(p, V, Q, R)
            rows.append((V, ts, tf, tol))
            print(
                f"{V:8.1f} {ts:9.4f} {10/ts:9.1f} {tf:9.5f} {10/tf:9.1f} {tol:12.5f}"
            )

        f_slow = np.array([10.0 / r[1] for r in rows])
        f_fast = np.array([10.0 / r[2] for r in rows])
        v_arr = np.array([r[0] for r in rows])
        i_s, i_f = int(np.argmax(f_slow)), int(np.argmax(f_fast))
        print(
            f"  worst case by tau_slow: {f_slow[i_s]:.1f} Hz at V={v_arr[i_s]:.0f}"
            f"   |  by tau_fast: {f_fast[i_f]:.1f} Hz at V={v_arr[i_f]:.0f}"
        )
        at15 = f_slow[int(np.argmin(np.abs(v_arr - 15.0)))]
        print(
            f"  vs the single point v1.0 quoted (V=15): {at15:.1f} Hz "
            f"-> understated by {100 * (f_slow[i_s] / at15 - 1):.1f}%"
        )
        print(f"  margin of a {TRACKER_HZ:.0f} Hz tracker: {TRACKER_HZ / f_slow[i_s]:.2f}x")

    # --- what the plant rate must clear: explicit-integrator stability --- #
    from src.model.lateral import euler_stability_limit, rk4_stability_limit

    print("\n=== plant integrator: stability limit on the OPEN loop ===")
    print(f"{'V [m/s]':>8} {'h_Euler [ms]':>13} {'h_RK4 [ms]':>11} {'RK4 margin @200Hz':>19}")
    for V in (2.0, 5.0, 15.0, 25.0):
        eigs = np.linalg.eigvals(A_lateral(REFERENCE_CAR, V))
        h_e = euler_stability_limit(eigs)
        h_r = rk4_stability_limit(eigs)
        print(f"{V:8.1f} {h_e * 1e3:13.2f} {h_r * 1e3:11.2f} {h_r * PLANT_HZ:19.2f}x")


if __name__ == "__main__":
    main()
